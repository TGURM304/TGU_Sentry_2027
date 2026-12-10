#include "host_packets.hpp"
#include "host_serial.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <interfaces/msg/connection_state.hpp>
#include <interfaces/msg/motion_request.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace host_comm {
    using SteadyClock = std::chrono::steady_clock;
    using Milliseconds = std::chrono::milliseconds;
    using ImuMessage = sensor_msgs::msg::Imu;
    using JointMessage = sensor_msgs::msg::JointState;
    using DiagnosticArray = diagnostic_msgs::msg::DiagnosticArray;
    using DiagnosticStatus = diagnostic_msgs::msg::DiagnosticStatus;
    using ConnectionState = interfaces::msg::ConnectionState;
    using MotionRequest = interfaces::msg::MotionRequest;

    // 下位机协议和保护机制确认后再开放实际发送
    constexpr bool motion_tx_enabled = false;
    constexpr std::uint16_t max_motion_validity_ms = 200;

    class HostCommNode final : public rclcpp::Node {
    public:
        HostCommNode() : Node("host_comm") {
            load_parameters();
            // 在此添加遥测发布者与对应的数据包处理函数
            imu_publisher_ = create_publisher<ImuMessage>("~/imu", rclcpp::SensorDataQoS());
            joint_publisher_ = create_publisher<JointMessage>("~/joint_states", rclcpp::SensorDataQoS().keep_last(1));
            status_publisher_ = create_publisher<DiagnosticArray>("~/status", 5);
            connection_publisher_ = create_publisher<ConnectionState>("~/connection", 5);
            motion_subscription_ = create_subscription<MotionRequest>(
                "/motion_control/request", rclcpp::SensorDataQoS().keep_last(1),
                [this](const MotionRequest &message) { receive_motion(message); });
            add_receiver(&HostCommNode::publish_imu);
            add_receiver(&HostCommNode::publish_joints);
            poll_serial();

            io_timer_ = create_wall_timer(poll_period_, [this] { poll_serial(); });
            status_timer_ = create_wall_timer(status_period_, [this] { publish_status(); });
        }

        ~HostCommNode() override {
            host_serial::close();
        }

    private:
        void load_parameters() {
            rcl_interfaces::msg::ParameterDescriptor startup_only;
            startup_only.read_only = true;

            device_ = declare_parameter("device", std::string("/dev/ttyACM0"), startup_only);
            baud_rate_ = declare_parameter<int>("baud_rate", 115200, startup_only);

            auto period = [this, &startup_only](const char *name, int default_ms) {
                const auto value = declare_parameter<int>(name, default_ms, startup_only);
                if (value <= 0) {
                    throw std::invalid_argument(std::string(name) + " must be positive");
                }
                return Milliseconds(value);
            };
            poll_period_ = period("poll_period_ms", 5);
            reconnect_period_ = period("reconnect_period_ms", 1000);
            status_period_ = period("status_period_ms", 500);
            imu_timeout_ = period("imu_timeout_ms", 500);

            imu_frame_id_ = declare_parameter("imu_frame_id", std::string("imu_link"), startup_only);
            big_yaw_feedback_available_ = declare_parameter("big_yaw_feedback_available", false, startup_only);

            if (device_.empty() || imu_frame_id_.empty()) {
                throw std::invalid_argument("device and imu_frame_id must be nonempty");
            }
        }

        template<typename Packet>
        void add_receiver(void (HostCommNode::*publish)(const Packet &)) {
            Packet packet{};
            host_serial::receive(packet);
            receivers_.emplace_back([this, packet, publish]() mutable {
                if (host_serial::receive(packet)) {
                    (this->*publish)(packet);
                }
            });
        }

        void connection_failed(std::string error) {
            if (connection_error_ != error) {
                RCLCPP_WARN(get_logger(), "%s", error.c_str());
            }
            connection_error_ = std::move(error);
            last_mcu_timestamp_.reset();
            last_gimbal_timestamp_.reset();
            next_open_ = SteadyClock::now() + reconnect_period_;
            publish_connection(false);
        }

        void publish_connection(bool connected) {
            ConnectionState message;
            message.header.stamp = now();
            message.connected = connected;
            message.session_id = session_id_;
            connection_publisher_->publish(message);
        }

        void poll_serial() {
            if (!host_serial::is_open()) {
                if (SteadyClock::now() < next_open_) return;
                try {
                    host_serial::init(device_, baud_rate_);
                    last_imu_at_ = SteadyClock::now();
                    last_mcu_timestamp_.reset();
                    last_gimbal_timestamp_.reset();
                    connection_error_.clear();
                    ++sessions_;
                    session_id_ = static_cast<std::uint64_t>(
                        std::chrono::duration_cast<std::chrono::nanoseconds>(
                            SteadyClock::now().time_since_epoch()).count());
                    publish_connection(true);
                    RCLCPP_INFO(get_logger(), "Serial input connected: %s", device_.c_str());
                } catch (const std::system_error &error) {
                    connection_failed(error.what());
                }
                return;
            }
            if (!host_serial::process_rx()) {
                connection_failed("Serial input disconnected");
                return;
            }
            for (auto &receive : receivers_) {
                receive();
            }
        }

        void publish_imu(const host_packets::Imu &packet) {
            ImuMessage message;
            message.header.stamp = now();
            message.header.frame_id = imu_frame_id_;
            message.orientation_covariance[0] = -1.0;

            message.linear_acceleration.x = packet.accel[0];
            message.linear_acceleration.y = packet.accel[1];
            message.linear_acceleration.z = packet.accel[2];
            message.angular_velocity.x = packet.gyro[0];
            message.angular_velocity.y = packet.gyro[1];
            message.angular_velocity.z = packet.gyro[2];

            const auto finite = [](const auto &v) {
                return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
            };
            if (!finite(message.linear_acceleration) || !finite(message.angular_velocity)) {
                ++invalid_imu_;
                return;
            }
            // 下位机四元数顺序为 w、x、y、z，ROS 按字段名赋值
            const double w = packet.quaternion[0];
            const double x = packet.quaternion[1];
            const double y = packet.quaternion[2];
            const double z = packet.quaternion[3];
            const double norm = std::sqrt(w * w + x * x + y * y + z * z);
            if (std::isfinite(norm) && norm > 0.0) {
                message.orientation.w = w / norm;
                message.orientation.x = x / norm;
                message.orientation.y = y / norm;
                message.orientation.z = z / norm;
                message.orientation_covariance[0] = 0.0;
            }
            imu_publisher_->publish(message);
            last_imu_at_ = SteadyClock::now();
            last_mcu_timestamp_ = packet.timestamp;
            ++published_imu_;
        }

        void publish_joints(const host_packets::GimbalState &packet) {
            JointMessage message;
            message.header.stamp = now();
            constexpr std::array names{"chassis_joint", "small_yaw_joint", "pitch_joint"};
            const std::array angles{packet.big_yaw_relative_angle, packet.small_yaw_relative_angle,
                                    packet.pitch_relative_angle};
            for (std::size_t index = 0; index < names.size(); ++index) {
                if (index == 0 && !big_yaw_feedback_available_) continue;
                if (!std::isfinite(angles[index])) {
                    ++invalid_joint_values_;
                    continue;
                }
                message.name.emplace_back(names[index]);
                message.position.emplace_back(angles[index]);
            }
            if (message.name.empty()) {
                ++invalid_joint_states_;
                return;
            }
            // 当前报文未提供关节速度和力矩，保留对应数组为空
            joint_publisher_->publish(message);
            last_gimbal_timestamp_ = packet.timestamp;
            ++published_joint_states_;
        }

        void receive_motion(const MotionRequest &message) {
            const auto current_time = now();
            const auto header_stamp = rclcpp::Time(message.header.stamp);
            if (message.header.frame_id != "base_link" || !host_serial::is_open() ||
                message.session_id == 0 || message.session_id != session_id_ ||
                header_stamp.nanoseconds() <= 0 || header_stamp > current_time ||
                current_time - header_stamp > rclcpp::Duration::from_nanoseconds(200'000'000)) {
                rejected_motion_ += message.chassis_valid +
                    (message.gimbal_kind != MotionRequest::GIMBAL_NONE);
                return;
            }

            const auto expires_in_ms = [current_time](const builtin_interfaces::msg::Time &stamp) {
                if (stamp.sec <= 0 || stamp.nanosec >= 1'000'000'000U) return std::int64_t{0};
                return (rclcpp::Time(stamp) - current_time).nanoseconds() / 1'000'000;
            };
            const auto finite_float = [](double value) {
                return std::isfinite(value) &&
                    std::abs(value) <= static_cast<double>(std::numeric_limits<float>::max());
            };

            if (message.chassis_valid) {
                const auto &linear = message.chassis_velocity.linear;
                const auto &angular = message.chassis_velocity.angular;
                const auto remaining = expires_in_ms(message.chassis_expires_at);
                if (remaining <= 0 || !finite_float(linear.x) || !finite_float(linear.y) ||
                    !finite_float(angular.z) || linear.z != 0.0 || angular.x != 0.0 || angular.y != 0.0) {
                    ++rejected_motion_;
                } else {
                    host_packets::ChassisCommand packet{};
                    packet.sequence = ++chassis_sequence_;
                    packet.valid_for_ms = static_cast<std::uint16_t>(
                        std::min<std::int64_t>(remaining, max_motion_validity_ms));
                    packet.forward_mps = static_cast<float>(linear.x);
                    packet.left_mps = static_cast<float>(linear.y);
                    packet.yaw_rate_radps = static_cast<float>(angular.z);
                    ++prepared_chassis_;
                    if constexpr (motion_tx_enabled) {
                        if (!host_serial::send(packet)) connection_failed("Chassis command send failed");
                    }
                }
            }

            if (message.gimbal_kind != MotionRequest::GIMBAL_NONE) {
                const auto remaining = expires_in_ms(message.gimbal_expires_at);
                const auto &reference = message.gimbal_reference_time;
                const bool valid_reference = reference.sec > 0 && reference.nanosec < 1'000'000'000U &&
                    message.gimbal_reference_frame_id == "base_link" &&
                    rclcpp::Time(reference) <= header_stamp + rclcpp::Duration::from_nanoseconds(50'000'000);
                if (message.gimbal_kind == MotionRequest::GIMBAL_RELATIVE_ANGLE) {
                    const bool valid = valid_reference && remaining > 0 &&
                        (message.yaw_valid || message.pitch_valid) && message.gimbal_joint_valid_axes == 0 &&
                        (!message.yaw_valid || finite_float(message.yaw_delta_rad)) &&
                        (!message.pitch_valid || finite_float(message.pitch_delta_rad));
                    if (valid) ++pending_relative_gimbal_;
                    else ++rejected_motion_;
                    return;
                }
                if (message.gimbal_kind != MotionRequest::GIMBAL_JOINT_POSITION) {
                    ++rejected_motion_;
                    return;
                }
                bool valid = valid_reference && remaining > 0 &&
                    message.gimbal_joint_valid_axes != 0 &&
                    (message.gimbal_joint_valid_axes & ~std::uint8_t{7}) == 0 &&
                    !message.yaw_valid && !message.pitch_valid;
                for (std::size_t index = 0; index < 3; ++index)
                    if (message.gimbal_joint_valid_axes & (std::uint8_t{1} << index))
                        valid = valid && finite_float(message.gimbal_joint_target_angle_rad[index]);
                if (!valid) {
                    ++rejected_motion_;
                } else {
                    host_packets::GimbalCommand packet{};
                    packet.sequence = ++gimbal_sequence_;
                    packet.valid_for_ms = static_cast<std::uint16_t>(
                        std::min<std::int64_t>(remaining, max_motion_validity_ms));
                    packet.valid_axes = message.gimbal_joint_valid_axes;
                    if (packet.valid_axes & 1)
                        packet.big_yaw_target_angle = static_cast<float>(message.gimbal_joint_target_angle_rad[0]);
                    if (packet.valid_axes & 2)
                        packet.small_yaw_target_angle = static_cast<float>(message.gimbal_joint_target_angle_rad[1]);
                    if (packet.valid_axes & 4)
                        packet.pitch_target_angle = static_cast<float>(message.gimbal_joint_target_angle_rad[2]);
                    ++prepared_gimbal_;
                    if constexpr (motion_tx_enabled) {
                        if (!host_serial::send(packet)) connection_failed("Gimbal command send failed");
                    }
                }
            }
        }

        void publish_status() {
            publish_connection(host_serial::is_open());
            DiagnosticArray message;
            message.header.stamp = now();
            auto &status = message.status.emplace_back();
            status.name = std::string(get_fully_qualified_name()) + "/serial";
            status.hardware_id = device_;
            const auto time = SteadyClock::now();

            const bool connected = host_serial::is_open();
            if (!connected) {
                status.level = DiagnosticStatus::ERROR;
                status.message = connection_error_;
            } else if (!last_mcu_timestamp_) {
                status.level = DiagnosticStatus::WARN;
                status.message = "Waiting for first valid IMU";
            } else if (time - last_imu_at_ >= imu_timeout_) {
                status.level = DiagnosticStatus::STALE;
                status.message = "IMU timeout";
            } else {
                status.level = DiagnosticStatus::OK;
                status.message = "Receiving IMU";
            }

            const auto add = [&status](const char *key, const auto &value) {
                auto &item = status.values.emplace_back();
                item.key = key;
                item.value = std::to_string(value);
            };
            const auto counters = host_serial::stats();
            add("connected", connected);
            add("sessions", sessions_);
            add("session_id", session_id_);
            add("rx_bytes", counters.rx_bytes);
            add("received", counters.received);
            add("overwritten", counters.overwritten);
            add("unknown_id", counters.unknown_id);
            add("bad_length", counters.bad_length);
            add("bad_crc", counters.bad_crc);
            add("incomplete", counters.incomplete);
            add("registration_failed", counters.registration_failed);
            add("tx_frames", counters.tx_frames);
            add("tx_bytes", counters.tx_bytes);
            add("tx_failed", counters.tx_failed);
            add("motion_tx_enabled", motion_tx_enabled);
            add("prepared_chassis", prepared_chassis_);
            add("prepared_gimbal", prepared_gimbal_);
            add("pending_relative_gimbal", pending_relative_gimbal_);
            add("rejected_motion", rejected_motion_);
            add("published_imu", published_imu_);
            add("invalid_imu", invalid_imu_);
            add("published_joint_states", published_joint_states_);
            add("invalid_joint_states", invalid_joint_states_);
            add("invalid_joint_values", invalid_joint_values_);
            add("big_yaw_feedback_available", big_yaw_feedback_available_);
            if (last_gimbal_timestamp_)
                add("last_gimbal_timestamp_ms", *last_gimbal_timestamp_);
            if (last_mcu_timestamp_) {
                add("imu_age_ms", std::chrono::duration_cast<Milliseconds>(time - last_imu_at_).count());
                add("last_mcu_timestamp_ms", *last_mcu_timestamp_);
            }
            auto &time_source = status.values.emplace_back();
            time_source.key = "imu_stamp_source";
            time_source.value = "host_receive_time";
            auto &joint_time_source = status.values.emplace_back();
            joint_time_source.key = "joint_stamp_source";
            joint_time_source.value = "host_receive_time";
            status_publisher_->publish(message);
        }

        std::string device_, imu_frame_id_, connection_error_;
        int baud_rate_{};
        Milliseconds poll_period_{}, status_period_{}, reconnect_period_{}, imu_timeout_{};
        SteadyClock::time_point last_imu_at_{}, next_open_{};
        std::optional<std::uint32_t> last_mcu_timestamp_, last_gimbal_timestamp_;
        std::uint64_t sessions_{}, session_id_{}, published_imu_{}, invalid_imu_{};
        std::uint64_t published_joint_states_{}, invalid_joint_states_{}, invalid_joint_values_{};
        bool big_yaw_feedback_available_ = false;
        std::uint32_t chassis_sequence_{}, gimbal_sequence_{};
        std::uint64_t prepared_chassis_{}, prepared_gimbal_{}, pending_relative_gimbal_{}, rejected_motion_{};

        std::vector<std::function<void()> > receivers_;
        rclcpp::Publisher<ImuMessage>::SharedPtr imu_publisher_;
        rclcpp::Publisher<JointMessage>::SharedPtr joint_publisher_;
        rclcpp::Publisher<DiagnosticArray>::SharedPtr status_publisher_;
        rclcpp::Publisher<ConnectionState>::SharedPtr connection_publisher_;
        rclcpp::Subscription<MotionRequest>::SharedPtr motion_subscription_;
        rclcpp::TimerBase::SharedPtr io_timer_, status_timer_;
    };
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    int exit_code = 0;
    try {
        rclcpp::spin(std::make_shared<host_comm::HostCommNode>());
    } catch (const std::exception &error) {
        RCLCPP_ERROR(rclcpp::get_logger("host_comm"), "%s", error.what());
        exit_code = 1;
    }
    rclcpp::shutdown();
    return exit_code;
}

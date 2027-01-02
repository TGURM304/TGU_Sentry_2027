#include "host_packets.hpp"
#include "host_serial.hpp"
#include "imu_transform.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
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

    bool valid_stamp(const builtin_interfaces::msg::Time &stamp) {
        return stamp.sec >= 0 && stamp.nanosec < 1'000'000'000U;
    }

    bool finite_float(double value) {
        return std::isfinite(value) &&
               std::abs(value) <= static_cast<double>(std::numeric_limits<float>::max());
    }

    std::int64_t expires_in_ms(const builtin_interfaces::msg::Time &stamp,
                               const rclcpp::Time &current_time) {
        if (!valid_stamp(stamp) || stamp.sec == 0) return 0;
        return (rclcpp::Time(stamp) - current_time).nanoseconds() / 1'000'000;
    }

    void add_diagnostic(DiagnosticStatus &status, std::string key, std::string value) {
        auto &item = status.values.emplace_back();
        item.key = std::move(key);
        item.value = std::move(value);
    }

    template<typename T>
    void add_diagnostic_number(DiagnosticStatus &status, std::string key, T value) {
        add_diagnostic(status, std::move(key), std::to_string(value));
    }

    // 开启底盘与云台控制报文串口发送
    constexpr bool motion_tx_enabled = true;

    class HostCommNode final : public rclcpp::Node {
    public:
        HostCommNode() : Node("host_comm") {
            load_parameters();
            // 在此添加遥测发布者与对应的数据包处理函数
            imu_publisher_ = create_publisher<ImuMessage>("~/imu", rclcpp::SensorDataQoS());
            joint_publisher_ = create_publisher<JointMessage>("/joint_states",
                                                              rclcpp::SensorDataQoS().keep_last(1));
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
            joint_timeout_ = period("joint_timeout_ms", 500);

            const auto imu_frame_id =
                    declare_parameter("imu_frame_id", std::string("imu_link"), startup_only);
            big_yaw_feedback_available_ =
                    declare_parameter("big_yaw_feedback_available", false, startup_only);

            if (device_.empty() || imu_frame_id.empty()) {
                throw std::invalid_argument("device and imu_frame_id must be nonempty");
            }
            imu_transform_.emplace(declare_parameter<std::vector<double>>(
                "imu_rotation_matrix", {1., 0., 0., 0., 1., 0., 0., 0., 1.}, startup_only), imu_frame_id);
        }

        template<typename Packet>
        void add_receiver(void (HostCommNode::*publish)(const Packet &)) {
            Packet packet{};
            receiver_.receive(packet);
            receivers_.emplace_back([this, packet, publish]() mutable {
                if (receiver_.receive(packet)) {
                    (this->*publish)(packet);
                }
            });
        }

        void connection_failed(std::string error) {
            gimbal_active_ = false;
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
            if (!serial_.is_open()) {
                if (SteadyClock::now() < next_open_) return;
                try {
                    serial_.init(device_, baud_rate_);
                    last_imu_at_ = SteadyClock::now();
                    last_mcu_timestamp_.reset();
                    last_gimbal_timestamp_.reset();
                    connection_error_.clear();
                    ++sessions_;
                    session_id_ = static_cast<std::uint64_t>(
                        std::chrono::duration_cast<std::chrono::nanoseconds>(
                            SteadyClock::now().time_since_epoch())
                        .count());
                    publish_connection(true);
                    RCLCPP_INFO(get_logger(), "Serial input connected: %s", device_.c_str());
                } catch (const std::system_error &error) {
                    connection_failed(error.what());
                }
                return;
            }
            if (!serial_.process_rx()) {
                connection_failed("Serial input disconnected");
                return;
            }
            for (auto &receive: receivers_) {
                receive();
            }
        }

        void publish_imu(const host_packets::Imu &packet) {
            ImuMessage message;
            message.header.stamp = now();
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
            const auto stamp_ns = rclcpp::Time(message.header.stamp).nanoseconds();
            if (stamp_ns <= imu_stamp_ns_) {
                ++invalid_imu_;
                return;
            }
            imu_stamp_ns_ = stamp_ns;
            imu_publisher_->publish(imu_transform_->apply(message));
            last_imu_at_ = SteadyClock::now();
            last_mcu_timestamp_ = packet.timestamp;
            ++published_imu_;
        }

        void publish_joints(const host_packets::GimbalState &packet) {
            JointMessage message;
            message.header.stamp = now();
            constexpr std::array names{"chassis_joint", "small_yaw_joint", "pitch_joint"};
            const std::array angles{
                packet.big_yaw_relative_angle, packet.small_yaw_relative_angle,
                packet.pitch_relative_angle
            };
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
            const auto stamp_ns = rclcpp::Time(message.header.stamp).nanoseconds();
            if (stamp_ns <= joint_stamp_ns_) {
                ++invalid_joint_states_;
                return;
            }
            joint_stamp_ns_ = stamp_ns;
            joint_publisher_->publish(message);
            last_joint_at_ = SteadyClock::now();
            last_gimbal_timestamp_ = packet.timestamp;
            ++published_joint_states_;
        }

        bool handle_chassis_request(const MotionRequest &message,
                                    const rclcpp::Time &current_time) {
            if (!message.chassis_valid) return true;
            const auto &linear = message.chassis_velocity.linear;
            const auto &angular = message.chassis_velocity.angular;
            const auto remaining = expires_in_ms(message.chassis_expires_at, current_time);
            if (remaining <= 0 || !finite_float(linear.x) || !finite_float(linear.y) ||
                !finite_float(angular.z) || linear.z != 0.0 || angular.x != 0.0 ||
                angular.y != 0.0) {
                ++rejected_motion_;
                return true;
            }
            host_packets::ChassisCommand packet{};
            packet.sequence = ++chassis_sequence_;
            packet.valid_for_ms = static_cast<std::uint16_t>(
                std::min<std::int64_t>(remaining, std::numeric_limits<std::uint16_t>::max()));
            packet.forward_mps = static_cast<float>(linear.x);
            packet.left_mps = static_cast<float>(linear.y);
            packet.yaw_rate_radps = static_cast<float>(angular.z);
            ++prepared_chassis_;
            if constexpr (motion_tx_enabled) {
                if (!serial_.send(packet)) {
                    connection_failed("Chassis command send failed");
                    return false;
                }
            }
            return true;
        }

        void handle_gimbal_request(const MotionRequest &message, const rclcpp::Time &current_time,
                                   bool gimbal_valid) {
            host_packets::GimbalCommand packet{};
            if (gimbal_valid) {
                const auto &gimbal = message.gimbal;
                const auto remaining = expires_in_ms(message.gimbal_expires_at, current_time);
                const bool valid_ref_time =
                    valid_stamp(gimbal.header.stamp) &&
                    rclcpp::Time(gimbal.header.stamp).nanoseconds() > 0;
                if (remaining <= 0 || gimbal.header.frame_id != "imu_reference" ||
                    !valid_ref_time ||
                    (gimbal.yaw_valid && !finite_float(gimbal.yaw_delta_rad)) ||
                    (gimbal.pitch_valid && !finite_float(gimbal.pitch_delta_rad)) ||
                    (gimbal.reference_attitude_valid &&
                     (!finite_float(gimbal.reference_yaw_rad) ||
                      !finite_float(gimbal.reference_pitch_rad)))) {
                    ++rejected_motion_;
                    return;
                }
                packet.reference_timestamp_ms = static_cast<std::uint32_t>(
                    rclcpp::Time(gimbal.header.stamp).nanoseconds() / 1'000'000);
                const auto fire_remaining = gimbal.fire_permitted
                    ? expires_in_ms(gimbal.fire_expires_at, current_time) : 0;
                // 含发射许可的包不能超过火控截止时间 到期后仍可继续云台控制
                const auto valid_for_ms =
                    fire_remaining > 0 ? std::min(remaining, fire_remaining) : remaining;
                packet.valid_for_ms = static_cast<std::uint16_t>(
                    std::min<std::int64_t>(valid_for_ms, std::numeric_limits<std::uint16_t>::max()));
                if (gimbal.yaw_valid) {
                    packet.flags |= host_packets::GimbalCommand::FLAG_YAW_VALID;
                    packet.yaw_delta_rad = static_cast<float>(gimbal.yaw_delta_rad);
                }
                if (gimbal.pitch_valid) {
                    packet.flags |= host_packets::GimbalCommand::FLAG_PITCH_VALID;
                    packet.pitch_delta_rad = static_cast<float>(gimbal.pitch_delta_rad);
                }
                if (fire_remaining > 0)
                    packet.flags |= host_packets::GimbalCommand::FLAG_FIRE_PERMITTED;
                if (gimbal.reference_attitude_valid) {
                    packet.flags |= host_packets::GimbalCommand::FLAG_REFERENCE_ATTITUDE_VALID;
                    packet.reference_yaw_rad = static_cast<float>(gimbal.reference_yaw_rad);
                    packet.reference_pitch_rad = static_cast<float>(gimbal.reference_pitch_rad);
                }
                ++prepared_gimbal_;
            } else if (!gimbal_active_) {
                return;
            }
            // 活动请求失效时只发送一次清除包 空闲期间不重复发送
            packet.sequence = ++gimbal_sequence_;
            gimbal_active_ = gimbal_valid;
            if constexpr (motion_tx_enabled) {
                if (!serial_.send(packet))
                    connection_failed("Gimbal command send failed");
            }
        }

        void receive_motion(const MotionRequest &message) {
            const auto current_time = now();
            const bool gimbal_valid = message.gimbal.yaw_valid || message.gimbal.pitch_valid;
            const auto header_ok =
                message.header.frame_id == "base_link" && serial_.is_open() &&
                message.session_id != 0 && message.session_id == session_id_ &&
                valid_stamp(message.header.stamp);
            if (!header_ok) {
                rejected_motion_ += message.chassis_valid + gimbal_valid;
                return;
            }
            const auto header_stamp = rclcpp::Time(message.header.stamp);
            if (header_stamp.nanoseconds() <= 0 || header_stamp > current_time) {
                rejected_motion_ += message.chassis_valid + gimbal_valid;
                return;
            }
            if (!handle_chassis_request(message, current_time)) return;
            handle_gimbal_request(message, current_time, gimbal_valid);
        }

        void publish_status() {
            publish_connection(serial_.is_open());
            DiagnosticArray message;
            message.header.stamp = now();
            auto &status = message.status.emplace_back();
            status.name = std::string(get_fully_qualified_name()) + "/serial";
            status.hardware_id = device_;
            const auto time = SteadyClock::now();

            const bool connected = serial_.is_open();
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

            const auto counters = receiver_.stats();
            add_diagnostic_number(status, "connected", connected);
            add_diagnostic_number(status, "sessions", sessions_);
            add_diagnostic_number(status, "session_id", session_id_);
            add_diagnostic_number(status, "rx_bytes", counters.rx_bytes);
            add_diagnostic_number(status, "received", counters.received);
            add_diagnostic_number(status, "overwritten", counters.overwritten);
            add_diagnostic_number(status, "unknown_id", counters.unknown_id);
            add_diagnostic_number(status, "bad_length", counters.bad_length);
            add_diagnostic_number(status, "bad_crc", counters.bad_crc);
            add_diagnostic_number(status, "incomplete", counters.incomplete);
            add_diagnostic_number(status, "registration_failed", counters.registration_failed);
            add_diagnostic_number(status, "tx_frames", counters.tx_frames);
            add_diagnostic_number(status, "tx_bytes", counters.tx_bytes);
            add_diagnostic_number(status, "tx_failed", counters.tx_failed);
            add_diagnostic_number(status, "motion_tx_enabled", motion_tx_enabled);
            add_diagnostic_number(status, "prepared_chassis", prepared_chassis_);
            add_diagnostic_number(status, "prepared_gimbal", prepared_gimbal_);
            add_diagnostic_number(status, "rejected_motion", rejected_motion_);
            add_diagnostic_number(status, "published_imu", published_imu_);
            add_diagnostic_number(status, "invalid_imu", invalid_imu_);
            add_diagnostic_number(status, "published_joint_states", published_joint_states_);
            add_diagnostic_number(status, "invalid_joint_states", invalid_joint_states_);
            add_diagnostic_number(status, "invalid_joint_values", invalid_joint_values_);
            add_diagnostic_number(status, "big_yaw_feedback_available",
                                  big_yaw_feedback_available_);
            add_diagnostic_number(status, "joint_timed_out",
                                  !last_gimbal_timestamp_ || time - last_joint_at_ >= joint_timeout_);
            if (last_gimbal_timestamp_) {
                add_diagnostic_number(status, "last_gimbal_timestamp_ms", *last_gimbal_timestamp_);
                add_diagnostic_number(status, "joint_age_ms",
                                      std::chrono::duration_cast<Milliseconds>(time - last_joint_at_).count());
            }
            if (last_mcu_timestamp_) {
                add_diagnostic_number(
                    status, "imu_age_ms",
                    std::chrono::duration_cast<Milliseconds>(time - last_imu_at_).count());
                add_diagnostic_number(status, "last_mcu_timestamp_ms", *last_mcu_timestamp_);
            }
            add_diagnostic(status, "imu_stamp_source", "host_receive_time");
            add_diagnostic(status, "joint_stamp_source", "host_receive_time");
            status_publisher_->publish(message);
        }

        std::string device_, connection_error_;
        std::optional<ImuTransform> imu_transform_;
        std::int64_t imu_stamp_ns_{}, joint_stamp_ns_{};
        int baud_rate_{};
        Milliseconds poll_period_{}, status_period_{}, reconnect_period_{}, imu_timeout_{}, joint_timeout_{};
        SteadyClock::time_point last_imu_at_{}, last_joint_at_{}, next_open_{};
        std::optional<std::uint32_t> last_mcu_timestamp_, last_gimbal_timestamp_;
        std::uint64_t sessions_{}, session_id_{}, published_imu_{}, invalid_imu_{};
        std::uint64_t published_joint_states_{}, invalid_joint_states_{}, invalid_joint_values_{};
        bool big_yaw_feedback_available_ = false;
        bool gimbal_active_ = false;
        std::uint32_t chassis_sequence_{}, gimbal_sequence_{};
        std::uint64_t prepared_chassis_{}, prepared_gimbal_{}, rejected_motion_{};

        Receiver receiver_;
        Serial serial_{receiver_};
        std::vector<std::function<void()> > receivers_;
        rclcpp::Publisher<ImuMessage>::SharedPtr imu_publisher_;
        rclcpp::Publisher<JointMessage>::SharedPtr joint_publisher_;
        rclcpp::Publisher<DiagnosticArray>::SharedPtr status_publisher_;
        rclcpp::Publisher<ConnectionState>::SharedPtr connection_publisher_;
        rclcpp::Subscription<MotionRequest>::SharedPtr motion_subscription_;
        rclcpp::TimerBase::SharedPtr io_timer_, status_timer_;
    };
} // namespace host_comm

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

#include "host_packets.hpp"
#include "host_serial.hpp"

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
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

    class HostCommNode final : public rclcpp::Node {
    public:
        HostCommNode() : Node("host_comm") {
            load_parameters();
            // 在此添加遥测发布者与对应的数据包处理函数
            imu_publisher_ = create_publisher<ImuMessage>("~/imu", rclcpp::SensorDataQoS());
            joint_publisher_ = create_publisher<JointMessage>("~/joint_states", rclcpp::SensorDataQoS().keep_last(1));
            status_publisher_ = create_publisher<DiagnosticArray>("~/status", 5);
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
            if (!std::isfinite(packet.big_yaw_relative_angle) ||
                !std::isfinite(packet.small_yaw_relative_angle) || !std::isfinite(packet.pitch_relative_angle)) {
                ++invalid_joint_states_;
                return;
            }
            JointMessage message;
            message.header.stamp = now();
            // chassis_joint 的轴为负 Z，直接使用大 Yaw 相对底盘角表达逆向机械关系
            message.name = {"chassis_joint", "small_yaw_joint", "pitch_joint"};
            message.position = {packet.big_yaw_relative_angle, packet.small_yaw_relative_angle,
                                packet.pitch_relative_angle};
            // 当前报文未提供关节速度和力矩，保留对应数组为空
            joint_publisher_->publish(message);
            last_gimbal_timestamp_ = packet.timestamp;
            ++published_joint_states_;
        }

        void publish_status() {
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
            add("published_imu", published_imu_);
            add("invalid_imu", invalid_imu_);
            add("published_joint_states", published_joint_states_);
            add("invalid_joint_states", invalid_joint_states_);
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
        std::uint64_t published_joint_states_{}, invalid_joint_states_{};

        std::vector<std::function<void()> > receivers_;
        rclcpp::Publisher<ImuMessage>::SharedPtr imu_publisher_;
        rclcpp::Publisher<JointMessage>::SharedPtr joint_publisher_;
        rclcpp::Publisher<DiagnosticArray>::SharedPtr status_publisher_;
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

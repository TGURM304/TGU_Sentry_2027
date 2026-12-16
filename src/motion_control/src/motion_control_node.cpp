#include "motion_control/motion_control.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include <builtin_interfaces/msg/time.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <interfaces/msg/connection_state.hpp>
#include <interfaces/msg/gimbal_angle_request.hpp>
#include <interfaces/msg/motion_request.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>

namespace motion_control {
    using DiagnosticArray = diagnostic_msgs::msg::DiagnosticArray;
    using DiagnosticStatus = diagnostic_msgs::msg::DiagnosticStatus;
    using ConnectionState = interfaces::msg::ConnectionState;
    using MotionRequest = interfaces::msg::MotionRequest;
    using GimbalAngleRequest = interfaces::msg::GimbalAngleRequest;

    bool valid_stamp(const builtin_interfaces::msg::Time &stamp) {
        return stamp.sec >= 0 && stamp.nanosec < 1'000'000'000U;
    }

    builtin_interfaces::msg::Time to_ros_time(std::int64_t time_ns) {
        builtin_interfaces::msg::Time result;
        result.sec = static_cast<std::int32_t>(time_ns / 1'000'000'000);
        result.nanosec = static_cast<std::uint32_t>(time_ns % 1'000'000'000);
        return result;
    }

    void add_diagnostic(DiagnosticStatus &status, std::string key, std::string value) {
        auto &item = status.values.emplace_back();
        item.key = std::move(key);
        item.value = std::move(value);
    }

    struct ChannelStats {
        std::uint64_t accepted = 0;
        std::uint64_t rejected = 0;
        std::string last_rejection;

        void accept() {
            ++accepted;
            last_rejection.clear();
        }

        void reject(std::string reason) {
            ++rejected;
            last_rejection = std::move(reason);
        }
    };

    class MotionControlNode final : public rclcpp::Node {
    public:
        MotionControlNode() : Node("motion_control") {
            rcl_interfaces::msg::ParameterDescriptor startup_only;
            startup_only.read_only = true;
            const auto request_ms = declare_parameter<int>("request_timeout_ms", 200, startup_only);
            const auto host_ms = declare_parameter<int>("host_timeout_ms", 1000, startup_only);
            const auto processing_hz =
                    declare_parameter<double>("processing_hz", 100.0, startup_only);
            const auto status_ms = declare_parameter<int>("status_period_ms", 200, startup_only);
            if (request_ms <= 0 || host_ms <= 0 || status_ms <= 0 ||
                !std::isfinite(processing_hz) || processing_hz <= 0.0)
                throw std::invalid_argument("Motion periods must be positive");
            request_timeout_ = Milliseconds(request_ms);
            host_timeout_ = Milliseconds(host_ms);
            control_ =
                    std::make_unique<MotionControl>(MotionConfig{request_timeout_, host_timeout_});

            const auto sensor_qos = rclcpp::SensorDataQoS().keep_last(1);
            chassis_subscription_ = create_subscription<geometry_msgs::msg::TwistStamped>(
                "~/cmd_vel", sensor_qos, [this](const geometry_msgs::msg::TwistStamped &message) {
                    receive_chassis(message);
                });
            gimbal_angle_subscription_ = create_subscription<GimbalAngleRequest>(
                "~/gimbal_delta", sensor_qos,
                [this](const GimbalAngleRequest &message) { receive_gimbal_delta(message); });
            host_subscription_ = create_subscription<ConnectionState>(
                "/host_comm/connection", 5,
                [this](const ConnectionState &message) { receive_host(message); });
            status_publisher_ = create_publisher<DiagnosticArray>("~/status", 5);
            request_publisher_ = create_publisher<MotionRequest>("~/request", sensor_qos);

            const auto processing_period = std::chrono::nanoseconds(
                static_cast<std::int64_t>(1'000'000'000.0 / processing_hz));
            processing_timer_ = create_wall_timer(processing_period, [this] {
                state_ = control_->update(std::chrono::steady_clock::now());
                publish_request();
            });
            status_timer_ =
                    create_wall_timer(Milliseconds(status_ms), [this] { publish_status(); });
        }

    private:
        std::optional<TimePoint> source_time(const builtin_interfaces::msg::Time &stamp,
                                             Milliseconds timeout) const {
            if (!valid_stamp(stamp)) return std::nullopt;
            const rclcpp::Time source(stamp);
            const auto age_ns = (now() - source).nanoseconds();
            if (source.nanoseconds() <= 0 || age_ns < -50'000'000LL ||
                age_ns >= std::chrono::duration_cast<std::chrono::nanoseconds>(timeout).count())
                return std::nullopt;
            // 使用原始消息时间映射单调时钟，避免排队后延长有效期
            return std::chrono::steady_clock::now() -
                   std::chrono::nanoseconds(std::max<std::int64_t>(0, age_ns));
        }

        void receive_host(const ConnectionState &message) {
            if (const auto sampled_at = source_time(message.header.stamp, host_timeout_))
                control_->update_host(message.connected, message.session_id, *sampled_at);
        }

        void receive_chassis(const geometry_msgs::msg::TwistStamped &message) {
            const auto sampled_at = source_time(message.header.stamp, request_timeout_);
            const auto &linear = message.twist.linear;
            const auto &angular = message.twist.angular;
            const bool valid = sampled_at && message.header.frame_id == "base_link" &&
                               std::isfinite(linear.x) && std::isfinite(linear.y) &&
                               std::isfinite(linear.z) && std::isfinite(angular.x) &&
                               std::isfinite(angular.y) && std::isfinite(angular.z) &&
                               linear.z == 0.0 && angular.x == 0.0 && angular.y == 0.0;
            if (valid && control_->request_chassis(
                    VelocityRequest{
                        linear.x, linear.y, angular.z, *sampled_at,
                        rclcpp::Time(message.header.stamp).nanoseconds()
                    },
                    std::chrono::steady_clock::now())) {
                chassis_stats_.accept();
            } else {
                chassis_stats_.reject(
                    valid ? "Expired or out-of-order chassis request"
                          : "Invalid, stale or unsupported base_link velocity request");
            }
        }

        void receive_gimbal_delta(const GimbalAngleRequest &message) {
            const auto sampled_at = source_time(message.header.stamp, request_timeout_);
            const bool valid =
                sampled_at && message.header.frame_id == "imu_reference" &&
                (!message.yaw_valid || std::isfinite(message.yaw_delta_rad)) &&
                (!message.pitch_valid || std::isfinite(message.pitch_delta_rad)) &&
                (!message.reference_attitude_valid ||
                 (std::isfinite(message.reference_yaw_rad) &&
                  std::isfinite(message.reference_pitch_rad)));
            if (!valid) {
                gimbal_stats_.reject("Invalid, expired or out-of-order gimbal request");
                return;
            }
            GimbalRequest request;
            request.reference_frame_id = message.header.frame_id;
            if (message.yaw_valid) request.yaw_delta_rad = message.yaw_delta_rad;
            if (message.pitch_valid) request.pitch_delta_rad = message.pitch_delta_rad;
            request.reference_attitude_valid = message.reference_attitude_valid;
            if (message.reference_attitude_valid) {
                request.reference_yaw_rad = message.reference_yaw_rad;
                request.reference_pitch_rad = message.reference_pitch_rad;
            }
            request.fire_permitted = message.fire_permitted;
            if (message.fire_permitted && valid_stamp(message.fire_expires_at))
                request.fire_expires_at_ns = rclcpp::Time(message.fire_expires_at).nanoseconds();
            request.generated_at = *sampled_at;
            request.stamp_ns = rclcpp::Time(message.header.stamp).nanoseconds();
            if (control_->request_gimbal(std::move(request), std::chrono::steady_clock::now())) {
                gimbal_stats_.accept();
            } else {
                gimbal_stats_.reject("Invalid, expired or out-of-order gimbal request");
            }
        }

        void publish_request() {
            MotionRequest message;
            message.header.stamp = now();
            message.header.frame_id = "base_link";
            message.session_id = state_.session.value_or(0);
            const auto current_steady = std::chrono::steady_clock::now();
            const auto header_ns = rclcpp::Time(message.header.stamp).nanoseconds();
            const auto remaining_ns = [this, current_steady](TimePoint generated_at) {
                return std::chrono::duration_cast<std::chrono::nanoseconds>(
                            request_timeout_ - (current_steady - generated_at))
                        .count();
            };

            if (state_.chassis_request) {
                const auto &request = *state_.chassis_request;
                if (const auto remaining = remaining_ns(request.generated_at); remaining > 0) {
                    message.chassis_valid = true;
                    message.chassis_expires_at = to_ros_time(header_ns + remaining);
                    message.chassis_velocity.linear.x = request.forward_mps;
                    message.chassis_velocity.linear.y = request.left_mps;
                    message.chassis_velocity.angular.z = request.yaw_rate_radps;
                }
            }
            if (state_.gimbal_request) {
                const auto &request = *state_.gimbal_request;
                if (const auto remaining = remaining_ns(request.generated_at); remaining > 0) {
                    message.gimbal_expires_at = to_ros_time(header_ns + remaining);
                    message.gimbal.header.stamp = to_ros_time(request.stamp_ns);
                    message.gimbal.header.frame_id = request.reference_frame_id;
                    message.gimbal.yaw_valid = request.yaw_delta_rad.has_value();
                    message.gimbal.pitch_valid = request.pitch_delta_rad.has_value();
                    if (request.yaw_delta_rad) message.gimbal.yaw_delta_rad = *request.yaw_delta_rad;
                    if (request.pitch_delta_rad)
                        message.gimbal.pitch_delta_rad = *request.pitch_delta_rad;
                    message.gimbal.reference_attitude_valid = request.reference_attitude_valid;
                    if (request.reference_attitude_valid) {
                        message.gimbal.reference_yaw_rad = request.reference_yaw_rad;
                        message.gimbal.reference_pitch_rad = request.reference_pitch_rad;
                    }
                    message.gimbal.fire_permitted =
                        request.fire_permitted && header_ns < request.fire_expires_at_ns;
                    message.gimbal.fire_expires_at = to_ros_time(request.fire_expires_at_ns);
                }
            }
            request_publisher_->publish(message);
        }

        void append_channel_status(DiagnosticArray &array, const char *suffix,
                                   const char *hardware_id, bool active,
                                   const char *active_msg, const char *idle_msg,
                                   const ChannelStats &stats) const {
            auto &status = array.status.emplace_back();
            status.name = std::string(get_fully_qualified_name()) + suffix;
            status.hardware_id = hardware_id;
            status.level = state_.session ? DiagnosticStatus::OK : DiagnosticStatus::WARN;
            status.message = !state_.session ? "Communication unavailable"
                                             : (active ? active_msg : idle_msg);
            add_diagnostic(status, "request_active", active ? "1" : "0");
            add_diagnostic(status, "accepted_requests", std::to_string(stats.accepted));
            add_diagnostic(status, "rejected_requests", std::to_string(stats.rejected));
            add_diagnostic(status, "last_rejection",
                           stats.last_rejection.empty() ? "N/A" : stats.last_rejection);
        }

        void publish_status() {
            DiagnosticArray message;
            message.header.stamp = now();
            append_channel_status(message, "/chassis", "base_link",
                                  state_.chassis_request.has_value(), "Chassis request active",
                                  "Waiting for chassis request", chassis_stats_);
            append_channel_status(message, "/gimbal", "imu_reference",
                                  state_.gimbal_request.has_value(),
                                  "Relative angle request active", "Waiting for gimbal request",
                                  gimbal_stats_);

            auto &inputs = message.status.emplace_back();
            inputs.name = std::string(get_fully_qualified_name()) + "/inputs";
            inputs.level = state_.session ? DiagnosticStatus::OK : DiagnosticStatus::WARN;
            inputs.message =
                    state_.session ? "Communication connected" : "Communication unavailable";
            add_diagnostic(inputs, "host_connected", state_.session ? "1" : "0");
            add_diagnostic(inputs, "host_session",
                           state_.session ? std::to_string(*state_.session) : "N/A");
            status_publisher_->publish(message);
        }

        Milliseconds request_timeout_{200}, host_timeout_{1000};
        std::unique_ptr<MotionControl> control_;
        MotionStatus state_;
        ChannelStats chassis_stats_, gimbal_stats_;
        rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr chassis_subscription_;
        rclcpp::Subscription<GimbalAngleRequest>::SharedPtr gimbal_angle_subscription_;
        rclcpp::Subscription<ConnectionState>::SharedPtr host_subscription_;
        rclcpp::Publisher<DiagnosticArray>::SharedPtr status_publisher_;
        rclcpp::Publisher<MotionRequest>::SharedPtr request_publisher_;
        rclcpp::TimerBase::SharedPtr processing_timer_, status_timer_;
    };
} // namespace motion_control

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    int exit_code = 0;
    try {
        rclcpp::spin(std::make_shared<motion_control::MotionControlNode>());
    } catch (const std::exception &error) {
        RCLCPP_ERROR(rclcpp::get_logger("motion_control"), "%s", error.what());
        exit_code = 1;
    }
    rclcpp::shutdown();
    return exit_code;
}

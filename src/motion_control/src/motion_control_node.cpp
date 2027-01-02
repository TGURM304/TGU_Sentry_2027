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
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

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

    const char *mode_name(GimbalMode mode) {
        switch (mode) {
            case GimbalMode::HOLD: return "HOLD";
            case GimbalMode::TRACK: return "TRACK";
            case GimbalMode::SEARCH: return "SEARCH";
            case GimbalMode::TURN: return "TURN";
        }
        return "UNKNOWN";
    }

    std::optional<GimbalMode> parse_mode(std::uint8_t value) {
        switch (value) {
            case GimbalAngleRequest::MODE_HOLD: return GimbalMode::HOLD;
            case GimbalAngleRequest::MODE_TRACK: return GimbalMode::TRACK;
            case GimbalAngleRequest::MODE_SEARCH: return GimbalMode::SEARCH;
            case GimbalAngleRequest::MODE_TURN: return GimbalMode::TURN;
            default: return std::nullopt;
        }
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

            const auto imu_topic =
                    declare_parameter("imu_topic", std::string("/host_comm/imu"), startup_only);
            const auto joint_states_topic =
                    declare_parameter("joint_states_topic", std::string("/joint_states"), startup_only);
            small_yaw_joint_name_ =
                    declare_parameter("small_yaw_joint_name", std::string("small_yaw_joint"), startup_only);

            const auto request_ms = declare_parameter<int>("request_timeout_ms", 200, startup_only);
            const auto host_ms = declare_parameter<int>("host_timeout_ms", 1000, startup_only);
            const auto imu_ms = declare_parameter<int>("imu_timeout_ms", 500, startup_only);
            const auto joint_ms = declare_parameter<int>("joint_timeout_ms", 500, startup_only);
            const auto processing_hz =
                    declare_parameter<double>("processing_hz", 100.0, startup_only);
            const auto status_ms = declare_parameter<int>("status_period_ms", 200, startup_only);
            const auto chassis_max_linear_speed_mps =
                    declare_parameter<double>("chassis_max_linear_speed_mps", 3.0, startup_only);
            const auto chassis_max_yaw_rate_radps =
                    declare_parameter<double>("chassis_max_yaw_rate_radps", 8.0, startup_only);
            if (imu_topic.empty() || joint_states_topic.empty() || small_yaw_joint_name_.empty() ||
                request_ms <= 0 || host_ms <= 0 || imu_ms <= 0 || joint_ms <= 0 ||
                status_ms <= 0 || !std::isfinite(processing_hz) || processing_hz <= 0.0 ||
                !std::isfinite(chassis_max_linear_speed_mps) || chassis_max_linear_speed_mps <= 0.0 ||
                !std::isfinite(chassis_max_yaw_rate_radps) || chassis_max_yaw_rate_radps <= 0.0)
                throw std::invalid_argument("Motion control startup parameters are invalid");

            DualYawConfig dual_yaw{};
            dual_yaw.deadband_enter_rad =
                    declare_parameter<double>("deadband_enter_rad", dual_yaw.deadband_enter_rad, startup_only);
            dual_yaw.deadband_exit_rad =
                    declare_parameter<double>("deadband_exit_rad", dual_yaw.deadband_exit_rad, startup_only);
            dual_yaw.big_yaw_max_vel_radps =
                    declare_parameter<double>("big_yaw_max_vel_radps", dual_yaw.big_yaw_max_vel_radps, startup_only);
            dual_yaw.big_yaw_max_accel_radps2 =
                    declare_parameter<double>("big_yaw_max_accel_radps2", dual_yaw.big_yaw_max_accel_radps2, startup_only);
            dual_yaw.big_yaw_follow_kp =
                    declare_parameter<double>("big_yaw_follow_kp", dual_yaw.big_yaw_follow_kp, startup_only);
            dual_yaw.small_yaw_soft_min_rad =
                    declare_parameter<double>("small_yaw_soft_min_rad", dual_yaw.small_yaw_soft_min_rad, startup_only);
            dual_yaw.small_yaw_soft_max_rad =
                    declare_parameter<double>("small_yaw_soft_max_rad", dual_yaw.small_yaw_soft_max_rad, startup_only);
            dual_yaw.small_yaw_hard_min_rad =
                    declare_parameter<double>("small_yaw_hard_min_rad", dual_yaw.small_yaw_hard_min_rad, startup_only);
            dual_yaw.small_yaw_hard_max_rad =
                    declare_parameter<double>("small_yaw_hard_max_rad", dual_yaw.small_yaw_hard_max_rad, startup_only);
            dual_yaw.pitch_min_rad =
                    declare_parameter<double>("pitch_min_rad", dual_yaw.pitch_min_rad, startup_only);
            dual_yaw.pitch_max_rad =
                    declare_parameter<double>("pitch_max_rad", dual_yaw.pitch_max_rad, startup_only);
            dual_yaw.search_big_yaw_speed_radps =
                    declare_parameter<double>("search_big_yaw_speed_radps", dual_yaw.search_big_yaw_speed_radps, startup_only);
            dual_yaw.search_small_yaw_amplitude_rad =
                    declare_parameter<double>("search_small_yaw_amplitude_rad", dual_yaw.search_small_yaw_amplitude_rad, startup_only);
            dual_yaw.search_small_yaw_period_s =
                    declare_parameter<double>("search_small_yaw_period_s", dual_yaw.search_small_yaw_period_s, startup_only);
            dual_yaw.search_pitch_min_rad =
                    declare_parameter<double>("search_pitch_min_rad", dual_yaw.search_pitch_min_rad, startup_only);
            dual_yaw.search_pitch_max_rad =
                    declare_parameter<double>("search_pitch_max_rad", dual_yaw.search_pitch_max_rad, startup_only);
            dual_yaw.search_pitch_period_s =
                    declare_parameter<double>("search_pitch_period_s", dual_yaw.search_pitch_period_s, startup_only);
            dual_yaw.small_yaw_recenter_max_vel_radps =
                    declare_parameter<double>("small_yaw_recenter_max_vel_radps", dual_yaw.small_yaw_recenter_max_vel_radps, startup_only);
            dual_yaw.pitch_transition_max_vel_radps =
                    declare_parameter<double>("pitch_transition_max_vel_radps", dual_yaw.pitch_transition_max_vel_radps, startup_only);

            request_timeout_ = Milliseconds(request_ms);
            host_timeout_ = Milliseconds(host_ms);
            imu_timeout_ = Milliseconds(imu_ms);
            joint_timeout_ = Milliseconds(joint_ms);
            control_ = std::make_unique<MotionControl>(
                MotionConfig{
                    request_timeout_, host_timeout_, imu_timeout_, joint_timeout_,
                    chassis_max_linear_speed_mps, chassis_max_yaw_rate_radps, dual_yaw
                });

            const auto sensor_qos = rclcpp::SensorDataQoS().keep_last(1);
            const auto feedback_qos = rclcpp::QoS(32).best_effort();
            chassis_subscription_ = create_subscription<geometry_msgs::msg::TwistStamped>(
                "~/cmd_vel", sensor_qos, [this](const geometry_msgs::msg::TwistStamped &message) {
                    receive_chassis(message);
                });
            gimbal_angle_subscription_ = create_subscription<GimbalAngleRequest>(
                "~/gimbal_delta", sensor_qos,
                [this](const GimbalAngleRequest &message) { receive_gimbal(message, false); });
            gimbal_command_subscription_ = create_subscription<GimbalAngleRequest>(
                "~/gimbal_command", sensor_qos,
                [this](const GimbalAngleRequest &message) { receive_gimbal(message, true); });
            host_subscription_ = create_subscription<ConnectionState>(
                "/host_comm/connection", 5,
                [this](const ConnectionState &message) { receive_host(message); });
            imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
                imu_topic, feedback_qos,
                [this](const sensor_msgs::msg::Imu &message) { receive_imu(message); });
            joint_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
                joint_states_topic, feedback_qos,
                [this](const sensor_msgs::msg::JointState &message) { receive_joints(message); });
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

        void receive_imu(const sensor_msgs::msg::Imu &message) {
            const auto sampled_at = source_time(message.header.stamp, imu_timeout_);
            if (!sampled_at || message.orientation_covariance[0] == -1.0) return;
            const auto &q = message.orientation;
            if (!std::isfinite(q.w) || !std::isfinite(q.x) || !std::isfinite(q.y) ||
                !std::isfinite(q.z))
                return;
            const double norm = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
            if (!std::isfinite(norm) || norm <= 1e-6) return;
            const double w = q.w / norm;
            const double x = q.x / norm;
            const double y = q.y / norm;
            const double z = q.z / norm;
            // 从四元数前向轴提取前左上系 yaw 与 pitch，与自瞄及下位机俯仰符号一致
            const double fx = 1.0 - 2.0 * (y * y + z * z);
            const double fy = 2.0 * (x * y + w * z);
            const double fz = 2.0 * (x * z - w * y);
            const double yaw = std::atan2(fy, fx);
            const double pitch = std::atan2(fz, std::hypot(fx, fy));
            control_->update_imu(yaw, pitch, *sampled_at);
        }

        void receive_joints(const sensor_msgs::msg::JointState &message) {
            const auto sampled_at = source_time(message.header.stamp, joint_timeout_);
            if (!sampled_at) return;
            const auto count = std::min(message.name.size(), message.position.size());
            for (std::size_t i = 0; i < count; ++i) {
                if (message.name[i] == small_yaw_joint_name_ &&
                    std::isfinite(message.position[i])) {
                    control_->update_joint(message.position[i], *sampled_at);
                    return;
                }
            }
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

        void receive_gimbal(const GimbalAngleRequest &message, bool from_command_topic) {
            const auto sampled_at = source_time(message.header.stamp, request_timeout_);
            const auto parsed_mode = parse_mode(message.mode);
            const bool valid =
                sampled_at && parsed_mode && message.header.frame_id == "imu_reference" &&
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
            request.mode = *parsed_mode;
            request.turn_relative = message.turn_relative;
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
            const bool accepted = from_command_topic
                ? control_->request_gimbal_command(std::move(request), std::chrono::steady_clock::now())
                : control_->request_gimbal(std::move(request), std::chrono::steady_clock::now());
            if (accepted) {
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
            if (state_.gimbal_command) {
                const auto &cmd = *state_.gimbal_command;
                if (const auto remaining = remaining_ns(cmd.source_generated_at); remaining > 0) {
                    message.gimbal_expires_at = to_ros_time(header_ns + remaining);
                    message.gimbal_mode = static_cast<std::uint8_t>(cmd.mode);
                    message.big_yaw_valid = cmd.big_yaw_valid;
                    message.small_yaw_valid = cmd.small_yaw_valid;
                    message.pitch_valid = cmd.pitch_valid;
                    message.big_yaw_target_rad = cmd.big_yaw_target_rad;
                    message.big_yaw_vel_ff_radps = cmd.big_yaw_vel_ff_radps;
                    message.small_yaw_target_rad = cmd.small_yaw_target_rad;
                    message.small_yaw_vel_ff_radps = cmd.small_yaw_vel_ff_radps;
                    message.pitch_target_rad = cmd.pitch_target_rad;
                    message.pitch_vel_ff_radps = cmd.pitch_vel_ff_radps;
                    message.fire_permitted =
                        cmd.fire_permitted && header_ns < cmd.fire_expires_at_ns;
                    message.fire_expires_at = to_ros_time(cmd.fire_expires_at_ns);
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
                                  state_.gimbal_command.has_value(),
                                  "Dual-yaw gimbal command active", "Waiting for gimbal request",
                                  gimbal_stats_);
            auto &gimbal_status = message.status.back();
            add_diagnostic(gimbal_status, "gimbal_mode",
                           state_.gimbal_command ? mode_name(state_.gimbal_command->mode) : "HOLD");
            add_diagnostic(gimbal_status, "big_yaw_following",
                           state_.gimbal_command && state_.gimbal_command->big_yaw_following ? "1" : "0");

            auto &inputs = message.status.emplace_back();
            inputs.name = std::string(get_fully_qualified_name()) + "/inputs";
            inputs.level = state_.session && state_.imu_fresh && state_.joint_fresh
                ? DiagnosticStatus::OK : DiagnosticStatus::WARN;
            inputs.message = !state_.session
                ? "Communication unavailable"
                : ((state_.imu_fresh && state_.joint_fresh) ? "Communication and feedback ready"
                                                            : "Waiting for IMU or joint feedback");
            add_diagnostic(inputs, "host_connected", state_.session ? "1" : "0");
            add_diagnostic(inputs, "host_session",
                           state_.session ? std::to_string(*state_.session) : "N/A");
            add_diagnostic(inputs, "imu_fresh", state_.imu_fresh ? "1" : "0");
            add_diagnostic(inputs, "joint_fresh", state_.joint_fresh ? "1" : "0");
            status_publisher_->publish(message);
        }

        std::string small_yaw_joint_name_{"small_yaw_joint"};
        Milliseconds request_timeout_{200}, host_timeout_{1000}, imu_timeout_{500}, joint_timeout_{500};
        std::unique_ptr<MotionControl> control_;
        MotionStatus state_;
        ChannelStats chassis_stats_, gimbal_stats_;
        rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr chassis_subscription_;
        rclcpp::Subscription<GimbalAngleRequest>::SharedPtr gimbal_angle_subscription_;
        rclcpp::Subscription<GimbalAngleRequest>::SharedPtr gimbal_command_subscription_;
        rclcpp::Subscription<ConnectionState>::SharedPtr host_subscription_;
        rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
        rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_subscription_;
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

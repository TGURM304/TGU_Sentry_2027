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
#include <std_srvs/srv/set_bool.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

namespace motion_control {
    using DiagnosticArray = diagnostic_msgs::msg::DiagnosticArray;
    using DiagnosticStatus = diagnostic_msgs::msg::DiagnosticStatus;
    using JointTrajectory = trajectory_msgs::msg::JointTrajectory;
    using ConnectionState = interfaces::msg::ConnectionState;
    using MotionRequest = interfaces::msg::MotionRequest;
    using GimbalAngleRequest = interfaces::msg::GimbalAngleRequest;

    class MotionControlNode final : public rclcpp::Node {
    public:
        MotionControlNode() : Node("motion_control") {
            rcl_interfaces::msg::ParameterDescriptor startup_only;
            startup_only.read_only = true;
            const auto request_ms = declare_parameter<int>("request_timeout_ms", 200, startup_only);
            const auto host_ms = declare_parameter<int>("host_timeout_ms", 1000, startup_only);
            const auto joint_ms = declare_parameter<int>("joint_timeout_ms", 500, startup_only);
            const auto imu_ms = declare_parameter<int>("imu_timeout_ms", 500, startup_only);
            const auto processing_hz = declare_parameter<double>("processing_hz", 100.0, startup_only);
            const auto status_ms = declare_parameter<int>("status_period_ms", 200, startup_only);
            const auto description = declare_parameter<std::string>("robot_description", "", startup_only);
            if (request_ms <= 0 || host_ms <= 0 || joint_ms <= 0 || imu_ms <= 0 ||
                status_ms <= 0 || !std::isfinite(processing_hz) || processing_hz <= 0.0)
                throw std::invalid_argument("Motion periods must be positive");
            request_timeout_ = Milliseconds(request_ms);
            host_timeout_ = Milliseconds(host_ms);
            joint_timeout_ = Milliseconds(joint_ms);
            imu_timeout_ = Milliseconds(imu_ms);
            control_ = std::make_unique<MotionControl>(
                MotionConfig{request_timeout_, host_timeout_, joint_timeout_, imu_timeout_},
                load_joint_limits(description));

            const auto sensor_qos = rclcpp::SensorDataQoS().keep_last(1);
            chassis_subscription_ = create_subscription<geometry_msgs::msg::TwistStamped>(
                "~/cmd_vel", sensor_qos,
                [this](const geometry_msgs::msg::TwistStamped &message) { receive_chassis(message); });
            joint_target_subscription_ = create_subscription<JointTrajectory>(
                "~/joint_targets", sensor_qos,
                [this](const JointTrajectory &message) { receive_joint_targets(message); });
            gimbal_angle_subscription_ = create_subscription<GimbalAngleRequest>(
                "~/gimbal_delta", sensor_qos,
                [this](const GimbalAngleRequest &message) { receive_gimbal_delta(message); });
            joint_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
                "/joint_states", sensor_qos,
                [this](const sensor_msgs::msg::JointState &message) { receive_joints(message); });
            imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
                "/robot_state/imu", sensor_qos,
                [this](const sensor_msgs::msg::Imu &message) { receive_imu(message); });
            host_subscription_ = create_subscription<ConnectionState>(
                "/host_comm/connection", 5,
                [this](const ConnectionState &message) { receive_host(message); });
            status_publisher_ = create_publisher<DiagnosticArray>("~/status", 5);
            request_publisher_ = create_publisher<MotionRequest>("~/request", rclcpp::SensorDataQoS().keep_last(1));
            // 固件权限和失效保护未验证前保留旧服务，任何启用请求都会被拒绝
            authorization_service_ = create_service<std_srvs::srv::SetBool>(
                "~/authorize", [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                                   std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
                    response->success = !request->data;
                    if (!request->data) control_->clear_requests();
                    response->message = request->data
                        ? "Firmware authorization and protection not confirmed"
                        : "Cached motion requests cleared";
                });
            const auto processing_period = std::chrono::nanoseconds(
                static_cast<std::int64_t>(1'000'000'000.0 / processing_hz));
            processing_timer_ = create_wall_timer(processing_period, [this] {
                state_ = control_->update(Clock::now());
                publish_request();
            });
            status_timer_ = create_wall_timer(Milliseconds(status_ms), [this] { publish_status(); });
        }

    private:
        std::optional<TimePoint> source_time(const builtin_interfaces::msg::Time &stamp,
                                             Milliseconds timeout) const {
            if (stamp.sec < 0 || stamp.nanosec >= 1'000'000'000U) return std::nullopt;
            const rclcpp::Time source(stamp);
            const auto age_ns = (now() - source).nanoseconds();
            if (source.nanoseconds() <= 0 || age_ns < -50'000'000LL ||
                age_ns >= std::chrono::duration_cast<std::chrono::nanoseconds>(timeout).count())
                return std::nullopt;
            // 使用原始消息时间映射单调时钟，避免排队后延长有效期
            return Clock::now() - std::chrono::nanoseconds(std::max<std::int64_t>(0, age_ns));
        }

        void receive_host(const ConnectionState &message) {
            const auto sampled_at = source_time(message.header.stamp, host_timeout_);
            if (!sampled_at) return;
            control_->update_host(message.connected, message.session_id, *sampled_at);
        }

        void receive_joints(const sensor_msgs::msg::JointState &message) {
            const auto sampled_at = source_time(message.header.stamp, joint_timeout_);
            if (!sampled_at || message.name.size() != message.position.size()) return;
            const auto &limits = control_->joint_limits();
            for (std::size_t index = 0; index < limits.size(); ++index) {
                const auto it = std::find(message.name.begin(), message.name.end(), limits[index].name);
                if (it == message.name.end()) continue;
                const auto position = message.position[std::distance(message.name.begin(), it)];
                control_->update_joint(index, position, *sampled_at);
            }
        }

        void receive_imu(const sensor_msgs::msg::Imu &message) {
            if (message.header.frame_id.empty()) return;
            const auto sampled_at = source_time(message.header.stamp, imu_timeout_);
            if (sampled_at) control_->update_imu(*sampled_at);
        }

        void receive_chassis(const geometry_msgs::msg::TwistStamped &message) {
            const auto sampled_at = source_time(message.header.stamp, request_timeout_);
            const auto &linear = message.twist.linear;
            const auto &angular = message.twist.angular;
            const bool valid = sampled_at && message.header.frame_id == "base_link" &&
                std::isfinite(linear.x) && std::isfinite(linear.y) && std::isfinite(linear.z) &&
                std::isfinite(angular.x) && std::isfinite(angular.y) && std::isfinite(angular.z) &&
                linear.z == 0.0 && angular.x == 0.0 && angular.y == 0.0;
            if (valid && control_->request_chassis(
                VelocityRequest{linear.x, linear.y, angular.z, *sampled_at,
                    rclcpp::Time(message.header.stamp).nanoseconds()}, Clock::now())) {
                ++accepted_chassis_;
                chassis_rejection_.clear();
            } else {
                ++rejected_chassis_;
                chassis_rejection_ = valid ? "Expired or out-of-order chassis request"
                                           : "Invalid, stale or unsupported base_link velocity request";
            }
        }

        void receive_joint_targets(const JointTrajectory &message) {
            const auto sampled_at = source_time(message.header.stamp, request_timeout_);
            if (!sampled_at || message.header.frame_id != "base_link" ||
                message.points.size() != 1 || message.joint_names.empty() ||
                message.joint_names.size() > 3) {
                reject_gimbal();
                return;
            }
            const auto &point = message.points.front();
            if (point.positions.size() != message.joint_names.size() ||
                !point.velocities.empty() || !point.accelerations.empty() || !point.effort.empty() ||
                point.time_from_start.sec != 0 || point.time_from_start.nanosec != 0) {
                reject_gimbal();
                return;
            }
            GimbalRequest request;
            request.target = JointPositionRequest{};
            request.generated_at = *sampled_at;
            request.stamp_ns = rclcpp::Time(message.header.stamp).nanoseconds();
            auto &positions = std::get<JointPositionRequest>(request.target).positions_rad;
            const auto &limits = control_->joint_limits();
            for (std::size_t input = 0; input < message.joint_names.size(); ++input) {
                const auto it = std::find_if(limits.begin(), limits.end(), [&](const JointLimit &limit) {
                    return limit.name == message.joint_names[input];
                });
                if (it == limits.end()) {
                    reject_gimbal();
                    return;
                }
                const auto index = std::distance(limits.begin(), it);
                if (positions[index]) {
                    reject_gimbal();
                    return;
                }
                positions[index] = point.positions[input];
            }
            if (control_->request_gimbal(std::move(request), Clock::now())) {
                ++accepted_gimbal_;
                gimbal_rejection_.clear();
            } else {
                reject_gimbal();
            }
        }

        void receive_gimbal_delta(const GimbalAngleRequest &message) {
            const auto sampled_at = source_time(message.header.stamp, request_timeout_);
            if (!sampled_at) {
                reject_gimbal();
                return;
            }
            RelativeAngleRequest angle;
            angle.reference_frame_id = message.header.frame_id;
            if (message.yaw_valid) angle.yaw_delta_rad = message.yaw_delta_rad;
            if (message.pitch_valid) angle.pitch_delta_rad = message.pitch_delta_rad;
            GimbalRequest request;
            request.target = std::move(angle);
            request.generated_at = *sampled_at;
            request.stamp_ns = rclcpp::Time(message.header.stamp).nanoseconds();
            if (control_->request_gimbal(std::move(request), Clock::now())) {
                ++accepted_gimbal_;
                gimbal_rejection_.clear();
            } else {
                reject_gimbal();
            }
        }

        void reject_gimbal() {
            ++rejected_gimbal_;
            gimbal_rejection_ = "Invalid, expired, out-of-order or out-of-range gimbal request";
        }

        static void add(DiagnosticStatus &status, std::string key, std::string value) {
            auto &entry = status.values.emplace_back();
            entry.key = std::move(key);
            entry.value = std::move(value);
        }

        void publish_request() {
            MotionRequest message;
            message.header.stamp = now();
            message.header.frame_id = "base_link";
            message.session_id = state_.host_connected ? state_.session.value_or(0) : 0;
            const auto current_steady = Clock::now();
            const auto remaining_ns = [this, current_steady](TimePoint generated_at) {
                return std::chrono::duration_cast<std::chrono::nanoseconds>(
                    request_timeout_ - (current_steady - generated_at)).count();
            };
            const auto to_ros_time = [](std::int64_t time_ns) {
                builtin_interfaces::msg::Time result;
                result.sec = static_cast<std::int32_t>(time_ns / 1'000'000'000);
                result.nanosec = static_cast<std::uint32_t>(time_ns % 1'000'000'000);
                return result;
            };
            const auto expiration = [&message, &to_ros_time](std::int64_t remaining) {
                return to_ros_time(rclcpp::Time(message.header.stamp).nanoseconds() + remaining);
            };
            if (state_.chassis_mode == RequestMode::request_active && state_.chassis_request) {
                const auto &request = *state_.chassis_request;
                const auto remaining = remaining_ns(request.generated_at);
                if (remaining > 0) {
                    message.chassis_valid = true;
                    message.chassis_expires_at = expiration(remaining);
                    message.chassis_velocity.linear.x = request.forward_mps;
                    message.chassis_velocity.linear.y = request.left_mps;
                    message.chassis_velocity.angular.z = request.yaw_rate_radps;
                }
            }
            if (state_.gimbal_mode == RequestMode::request_active && state_.gimbal_request) {
                const auto &request = *state_.gimbal_request;
                const auto remaining = remaining_ns(request.generated_at);
                if (remaining > 0) {
                    message.gimbal_expires_at = expiration(remaining);
                    message.gimbal_reference_time = to_ros_time(request.stamp_ns);
                    message.gimbal_reference_frame_id = "base_link";
                    if (const auto *angle = std::get_if<RelativeAngleRequest>(&request.target)) {
                        message.gimbal_kind = MotionRequest::GIMBAL_RELATIVE_ANGLE;
                        message.gimbal_reference_frame_id = angle->reference_frame_id;
                        message.yaw_valid = angle->yaw_delta_rad.has_value();
                        message.pitch_valid = angle->pitch_delta_rad.has_value();
                        if (angle->yaw_delta_rad) message.yaw_delta_rad = *angle->yaw_delta_rad;
                        if (angle->pitch_delta_rad) message.pitch_delta_rad = *angle->pitch_delta_rad;
                    } else {
                        message.gimbal_kind = MotionRequest::GIMBAL_JOINT_POSITION;
                        const auto &positions = std::get<JointPositionRequest>(request.target).positions_rad;
                        for (std::size_t index = 0; index < positions.size(); ++index) {
                            if (!positions[index]) continue;
                            message.gimbal_joint_valid_axes |= std::uint8_t{1} << index;
                            message.gimbal_joint_target_angle_rad[index] = *positions[index];
                        }
                    }
                }
            }
            request_publisher_->publish(message);
        }

        void publish_status() {
            DiagnosticArray message;
            message.header.stamp = now();
            auto &chassis = message.status.emplace_back();
            chassis.name = std::string(get_fully_qualified_name()) + "/chassis";
            chassis.hardware_id = "base_link";
            chassis.level = DiagnosticStatus::WARN;
            chassis.message = state_.chassis_reason;
            add(chassis, "mode", state_.chassis_mode == RequestMode::request_active
                ? "request_active" : "idle");
            add(chassis, "request_fresh", state_.chassis_request ? "1" : "0");
            add(chassis, "output_available", "0");
            add(chassis, "accepted_requests", std::to_string(accepted_chassis_));
            add(chassis, "rejected_requests", std::to_string(rejected_chassis_));
            add(chassis, "last_rejection", chassis_rejection_.empty() ? "N/A" : chassis_rejection_);

            auto &gimbal = message.status.emplace_back();
            gimbal.name = std::string(get_fully_qualified_name()) + "/gimbal";
            gimbal.hardware_id = "base_link";
            gimbal.level = DiagnosticStatus::WARN;
            gimbal.message = state_.gimbal_reason;
            add(gimbal, "mode", state_.gimbal_mode == RequestMode::request_active ? "request_active" : "idle");
            add(gimbal, "request_fresh", state_.gimbal_request ? "1" : "0");
            add(gimbal, "request_kind", !state_.gimbal_request ? "N/A" :
                std::holds_alternative<RelativeAngleRequest>(state_.gimbal_request->target)
                    ? "relative_angle" : "joint_position");
            add(gimbal, "output_available", "0");
            add(gimbal, "accepted_requests", std::to_string(accepted_gimbal_));
            add(gimbal, "rejected_requests", std::to_string(rejected_gimbal_));
            add(gimbal, "last_rejection", gimbal_rejection_.empty() ? "N/A" : gimbal_rejection_);
            const auto &limits = control_->joint_limits();
            for (std::size_t index = 0; index < limits.size(); ++index) {
                const auto &joint = limits[index];
                add(gimbal, joint.name + ".type", joint.continuous ? "continuous" : "revolute");
                add(gimbal, joint.name + ".lower_rad", joint.continuous ? "N/A" :
                    std::to_string(joint.lower_rad));
                add(gimbal, joint.name + ".upper_rad", joint.continuous ? "N/A" :
                    std::to_string(joint.upper_rad));
                add(gimbal, joint.name + ".feedback_fresh", state_.joint_feedback_fresh[index] ? "1" : "0");
                add(gimbal, joint.name + ".position_rad", state_.joint_feedback_fresh[index]
                    && state_.joint_positions_rad[index] ? std::to_string(*state_.joint_positions_rad[index]) : "N/A");
            }

            auto &inputs = message.status.emplace_back();
            inputs.name = std::string(get_fully_qualified_name()) + "/inputs";
            inputs.level = state_.host_connected ? DiagnosticStatus::OK : DiagnosticStatus::WARN;
            inputs.message = state_.host_connected ? "Communication connected" : "Communication unavailable";
            add(inputs, "host_connected", state_.host_connected ? "1" : "0");
            add(inputs, "host_session", state_.session ? std::to_string(*state_.session) : "N/A");
            add(inputs, "imu_available", state_.imu_available ? "1" : "0");
            add(inputs, "authorization_available", "0");
            status_publisher_->publish(message);
        }

        Milliseconds request_timeout_{200}, host_timeout_{1000}, joint_timeout_{500}, imu_timeout_{500};
        std::unique_ptr<MotionControl> control_;
        MotionStatus state_;
        std::uint64_t accepted_chassis_ = 0, rejected_chassis_ = 0;
        std::uint64_t accepted_gimbal_ = 0, rejected_gimbal_ = 0;
        std::string chassis_rejection_, gimbal_rejection_;
        rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr chassis_subscription_;
        rclcpp::Subscription<JointTrajectory>::SharedPtr joint_target_subscription_;
        rclcpp::Subscription<GimbalAngleRequest>::SharedPtr gimbal_angle_subscription_;
        rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_subscription_;
        rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
        rclcpp::Subscription<ConnectionState>::SharedPtr host_subscription_;
        rclcpp::Publisher<DiagnosticArray>::SharedPtr status_publisher_;
        rclcpp::Publisher<MotionRequest>::SharedPtr request_publisher_;
        rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr authorization_service_;
        rclcpp::TimerBase::SharedPtr processing_timer_, status_timer_;
    };
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<motion_control::MotionControlNode>());
    rclcpp::shutdown();
    return 0;
}

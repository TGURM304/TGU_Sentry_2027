#include "motion_control/motion_control.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>
#include <string>
#include <string_view>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/set_bool.hpp>

namespace motion_control {
    using Clock = std::chrono::steady_clock;
    using Milliseconds = std::chrono::milliseconds;
    using DiagnosticArray = diagnostic_msgs::msg::DiagnosticArray;
    using DiagnosticStatus = diagnostic_msgs::msg::DiagnosticStatus;

    std::optional<std::string> value_of(const DiagnosticStatus &status, std::string_view key) {
        for (const auto &value: status.values)
            if (value.key == key) return value.value;
        return std::nullopt;
    }

    class MotionControlNode final : public rclcpp::Node {
    public:
        MotionControlNode() : Node("motion_control") {
            rcl_interfaces::msg::ParameterDescriptor startup_only;
            startup_only.read_only = true;
            const auto request_ms = declare_parameter<int>("request_timeout_ms", 200, startup_only);
            const auto status_ms = declare_parameter<int>("status_timeout_ms", 1000, startup_only);
            const auto period_ms = declare_parameter<int>("status_period_ms", 200, startup_only);
            if (request_ms <= 0 || status_ms <= 0 || period_ms <= 0)
                throw std::invalid_argument("MotionControl periods must be positive");
            request_timeout_ = Milliseconds(request_ms);
            status_timeout_ = Milliseconds(status_ms);
            control_ = std::make_unique<MotionControl>(
                MotionConfig{request_timeout_, Milliseconds(status_ms), false});

            status_publisher_ = create_publisher<DiagnosticArray>("~/status", 5);
            host_subscription_ = create_subscription<DiagnosticArray>(
                "/host_comm/status", 5, [this](const DiagnosticArray &message) { receive_host(message); });
            robot_subscription_ = create_subscription<DiagnosticArray>(
                "/robot_state/status", 5, [this](const DiagnosticArray &message) { receive_robot(message); });
            request_subscription_ = create_subscription<geometry_msgs::msg::TwistStamped>(
                "~/cmd_vel", rclcpp::SensorDataQoS().keep_last(1),
                [this](const geometry_msgs::msg::TwistStamped &message) { receive_request(message); });
            authorization_service_ = create_service<std_srvs::srv::SetBool>(
                "~/authorize", [this](
            const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
            std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
                    response->success = control_->authorize(request->data, Clock::now());
                    response->message = request->data
                                            ? "Chassis command protocol unavailable"
                                            : "Motion authorization revoked";
                });
            status_timer_ = create_wall_timer(Milliseconds(period_ms), [this] { publish_status(); });
        }

    private:
        std::optional<Clock::time_point> status_sample_time(const DiagnosticArray &message) const {
            if (message.header.stamp.sec < 0 || message.header.stamp.nanosec >= 1000000000U)
                return std::nullopt;
            const rclcpp::Time stamp(message.header.stamp);
            const auto age_ns = (now() - stamp).nanoseconds();
            if (stamp.nanoseconds() <= 0 || age_ns < 0 ||
                age_ns >= std::chrono::duration_cast<std::chrono::nanoseconds>(status_timeout_).count())
                return std::nullopt;
            // 保留消息已消耗的有效期，将源时间映射到单调时钟
            return Clock::now() - std::chrono::nanoseconds(age_ns);
        }

        void receive_host(const DiagnosticArray &message) {
            for (const auto &status: message.status) {
                if (!status.name.ends_with("/serial")) continue;
                const auto connected = value_of(status, "connected");
                const auto session = value_of(status, "session_id");
                if (!session) return;
                try {
                    const auto number = std::stoull(*session);
                    const auto sample_at = status_sample_time(message);
                    control_->update_host(sample_at && status.level == DiagnosticStatus::OK &&
                                          connected && *connected == "1", number,
                                          sample_at.value_or(Clock::now()));
                } catch (const std::exception &) {
                    control_->update_host(false, 0, Clock::now());
                }
                return;
            }
        }

        void receive_robot(const DiagnosticArray &message) {
            bool imu = false, joints = false, communication = false;
            bool have_imu = false, have_joints = false, have_communication = false;
            for (const auto &status: message.status) {
                if (status.name.ends_with("/imu")) {
                    imu = status.level == DiagnosticStatus::OK;
                    have_imu = true;
                } else if (status.name.ends_with("/joints")) {
                    joints = status.level == DiagnosticStatus::OK;
                    have_joints = true;
                } else if (status.name.ends_with("/communication")) {
                    communication = status.level == DiagnosticStatus::OK;
                    have_communication = true;
                }
            }
            const auto sample_at = status_sample_time(message);
            control_->update_robot(sample_at && have_imu && have_joints &&
                                   have_communication && imu && joints && communication,
                                   sample_at.value_or(Clock::now()));
        }

        void receive_request(const geometry_msgs::msg::TwistStamped &message) {
            if (message.header.stamp.sec < 0 || message.header.stamp.nanosec >= 1000000000U) {
                ++rejected_requests_;
                last_rejection_ = "Invalid motion request timestamp";
                return;
            }
            const auto clock_now = now();
            const rclcpp::Time stamp(message.header.stamp);
            const auto age_ns = (clock_now - stamp).nanoseconds();
            const auto &linear = message.twist.linear;
            const auto &angular = message.twist.angular;
            const bool valid = message.header.frame_id == "base_link" &&
                               stamp.nanoseconds() > 0 &&
                               age_ns >= -50000000LL &&
                               age_ns < std::chrono::duration_cast<std::chrono::nanoseconds>(request_timeout_).count()
                               &&
                               std::isfinite(linear.x) && std::isfinite(linear.y) && std::isfinite(linear.z) &&
                               std::isfinite(angular.x) && std::isfinite(angular.y) && std::isfinite(angular.z) &&
                               linear.z == 0.0 && angular.x == 0.0 && angular.y == 0.0;
            const auto received_at = Clock::now();
            if (valid && control_->request(
                    VelocityRequest{linear.x, linear.y, angular.z,
                        received_at - std::chrono::nanoseconds(std::max<std::int64_t>(0, age_ns))},
                    received_at)) {
                ++accepted_requests_;
                last_rejection_.clear();
            } else {
                ++rejected_requests_;
                last_rejection_ = valid
                                      ? "Motion output unavailable or not authorized"
                                      : "Invalid, stale or unsupported base_link velocity request";
            }
        }

        void publish_status() {
            const auto state = control_->update(Clock::now());
            DiagnosticArray message;
            message.header.stamp = now();
            auto &status = message.status.emplace_back();
            status.name = std::string(get_fully_qualified_name()) + "/motion";
            status.hardware_id = "base_link";
            status.level = state.mode == Mode::fault
                               ? DiagnosticStatus::ERROR
                               : state.mode == Mode::running
                                     ? DiagnosticStatus::OK
                                     : DiagnosticStatus::WARN;
            status.message = state.reason;
            const auto add = [&status](std::string key, std::string value) {
                auto &entry = status.values.emplace_back();
                entry.key = std::move(key);
                entry.value = std::move(value);
            };
            const auto mode = state.mode == Mode::initializing
                                  ? "initializing"
                                  : state.mode == Mode::standby
                                        ? "standby"
                                        : state.mode == Mode::running
                                              ? "running"
                                              : "fault";
            add("mode", mode);
            add("authorized", state.authorized ? "1" : "0");
            add("host_healthy", state.host_healthy ? "1" : "0");
            add("robot_healthy", state.robot_healthy ? "1" : "0");
            add("request_fresh", state.request_fresh ? "1" : "0");
            add("motion_output_available", state.output_available ? "1" : "0");
            add("host_session", state.session ? std::to_string(*state.session) : "N/A");
            add("accepted_requests", std::to_string(accepted_requests_));
            add("rejected_requests", std::to_string(rejected_requests_));
            add("last_rejection", last_rejection_.empty() ? "N/A" : last_rejection_);
            status_publisher_->publish(message);
        }

        Milliseconds request_timeout_{200};
        Milliseconds status_timeout_{1000};
        std::unique_ptr<MotionControl> control_;
        std::uint64_t accepted_requests_ = 0;
        std::uint64_t rejected_requests_ = 0;
        std::string last_rejection_;
        rclcpp::Publisher<DiagnosticArray>::SharedPtr status_publisher_;
        rclcpp::Subscription<DiagnosticArray>::SharedPtr host_subscription_;
        rclcpp::Subscription<DiagnosticArray>::SharedPtr robot_subscription_;
        rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr request_subscription_;
        rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr authorization_service_;
        rclcpp::TimerBase::SharedPtr status_timer_;
    };
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<motion_control::MotionControlNode>());
    rclcpp::shutdown();
    return 0;
}

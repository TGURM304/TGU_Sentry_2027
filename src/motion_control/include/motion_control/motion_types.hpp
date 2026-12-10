#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <variant>

namespace motion_control {
    using Clock = std::chrono::steady_clock;
    using TimePoint = Clock::time_point;
    using Milliseconds = std::chrono::milliseconds;

    enum class RequestMode { idle, request_active };

    struct JointLimit {
        std::string name;
        bool continuous = false;
        double lower_rad = 0.0;
        double upper_rad = 0.0;
    };

    struct VelocityRequest {
        double forward_mps = 0.0;
        double left_mps = 0.0;
        double yaw_rate_radps = 0.0;
        TimePoint generated_at{};
        std::int64_t stamp_ns = 0;
    };

    struct RelativeAngleRequest {
        // 以采集时刻的 base_link 轴表达瞄准方向的相对变化量
        // yaw 正值绕 +Z 向左，pitch 正值绕 -Y 向上
        std::string reference_frame_id = "base_link";
        std::optional<double> yaw_delta_rad;
        std::optional<double> pitch_delta_rad;
    };

    struct JointPositionRequest {
        // 机械调试目标，顺序对应 chassis_joint、small_yaw_joint、pitch_joint
        std::array<std::optional<double>, 3> positions_rad{};
    };

    struct GimbalRequest {
        std::variant<RelativeAngleRequest, JointPositionRequest> target;
        TimePoint generated_at{};
        std::int64_t stamp_ns = 0;
    };

    struct MotionStatus {
        bool host_connected = false;
        bool imu_available = false;
        std::array<bool, 3> joint_feedback_fresh{};
        std::array<std::optional<double>, 3> joint_positions_rad{};
        std::optional<std::uint64_t> session;
        std::optional<VelocityRequest> chassis_request;
        std::optional<GimbalRequest> gimbal_request;
        RequestMode chassis_mode = RequestMode::idle;
        RequestMode gimbal_mode = RequestMode::idle;
        std::string chassis_reason;
        std::string gimbal_reason;
    };
}

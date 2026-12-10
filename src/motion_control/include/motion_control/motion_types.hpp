#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

namespace motion_control {
    using Clock = std::chrono::steady_clock;
    using TimePoint = Clock::time_point;
    using Milliseconds = std::chrono::milliseconds;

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

    struct GimbalRequest {
        // 以参考时刻的 base_link 轴表达一次性空间方向变化
        // 与相机系观测偏差、机械关节位置和 IMU 惯性姿态目标分别使用不同语义
        // yaw 正值绕 +Z 向左，pitch 正值绕 -Y 向上，单位 rad
        std::string reference_frame_id = "base_link";
        std::optional<double> yaw_delta_rad;
        std::optional<double> pitch_delta_rad;
        TimePoint generated_at{};
        std::int64_t stamp_ns = 0;
    };

    struct MotionStatus {
        std::optional<std::uint64_t> session;
        std::optional<VelocityRequest> chassis_request;
        std::optional<GimbalRequest> gimbal_request;
    };
}

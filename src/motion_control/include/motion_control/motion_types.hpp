#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

namespace motion_control {
    using TimePoint = std::chrono::steady_clock::time_point;
    using Milliseconds = std::chrono::milliseconds;

    struct VelocityRequest {
        double forward_mps = 0.0;
        double left_mps = 0.0;
        double yaw_rate_radps = 0.0;
        TimePoint generated_at{};
        std::int64_t stamp_ns = 0;
    };

    struct GimbalRequest {
        // 以参考时刻的 imu_reference 表达一次性空间方向变化
        // 与相机系观测偏差、机械关节位置和 IMU 惯性姿态目标分别使用不同语义
        // yaw 正值绕 +Z 向左，pitch 正值绕 -Y 向上，单位 rad
        std::string reference_frame_id = "imu_reference";
        std::optional<double> yaw_delta_rad;
        std::optional<double> pitch_delta_rad;
        bool reference_attitude_valid = false;
        double reference_yaw_rad = 0.0;
        double reference_pitch_rad = 0.0;
        bool fire_permitted = false;
        TimePoint generated_at{};
        std::int64_t stamp_ns = 0;
        std::int64_t fire_expires_at_ns = 0;
    };

    struct MotionStatus {
        std::optional<std::uint64_t> session;
        std::optional<VelocityRequest> chassis_request;
        std::optional<GimbalRequest> gimbal_request;
    };
} // namespace motion_control

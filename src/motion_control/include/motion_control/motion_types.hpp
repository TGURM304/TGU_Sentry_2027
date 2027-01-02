#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

namespace motion_control {
    using TimePoint = std::chrono::steady_clock::time_point;
    using Milliseconds = std::chrono::milliseconds;

    enum class GimbalMode : std::uint8_t {
        HOLD = 0,
        TRACK = 1,
        SEARCH = 2,
        TURN = 3,
    };

    struct VelocityRequest {
        double forward_mps = 0.0;
        double left_mps = 0.0;
        double yaw_rate_radps = 0.0;
        TimePoint generated_at{};
        std::int64_t stamp_ns = 0;
    };

    struct GimbalRequest {
        // 坐标系固定为 imu_reference，yaw 绕正 Z 向左为正，pitch 绕负 Y 向上为正，单位 rad
        std::string reference_frame_id = "imu_reference";
        GimbalMode mode = GimbalMode::HOLD;
        bool turn_relative = false;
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

    struct GimbalFeedback {
        // 小 yaw 惯性航向角（imu_reference，绕正 Z 向左为正，rad）
        double small_yaw_inertial_rad = 0.0;
        // 枪口惯性俯仰角（imu_reference，绕负 Y 向上为正，rad）
        double pitch_inertial_rad = 0.0;
        // 小 yaw 相对大 yaw 的机械关节角（左正右负，rad）
        double small_yaw_joint_rad = 0.0;
        // 由惯性角与机械关节角解耦得到的大 yaw 空间惯性航向角（rad）
        double big_yaw_inertial_rad = 0.0;
    };

    struct GimbalCommandOutput {
        GimbalMode mode = GimbalMode::HOLD;
        bool big_yaw_valid = false;
        bool small_yaw_valid = false;
        bool pitch_valid = false;
        double big_yaw_target_rad = 0.0;
        double big_yaw_vel_ff_radps = 0.0;
        double small_yaw_target_rad = 0.0;
        double small_yaw_vel_ff_radps = 0.0;
        double pitch_target_rad = 0.0;
        double pitch_vel_ff_radps = 0.0;
        bool big_yaw_following = false;
        bool fire_permitted = false;
        TimePoint source_generated_at{};
        std::int64_t fire_expires_at_ns = 0;
    };

    struct MotionStatus {
        std::optional<std::uint64_t> session;
        std::optional<VelocityRequest> chassis_request;
        std::optional<GimbalRequest> active_gimbal_request;
        std::optional<GimbalCommandOutput> gimbal_command;
        bool imu_fresh = false;
        bool joint_fresh = false;
    };
} // namespace motion_control

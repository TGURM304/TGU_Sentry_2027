#pragma once

#include "motion_control/motion_types.hpp"

#include <cstdint>
#include <optional>

namespace motion_control {
    struct DualYawConfig {
        // 大 yaw 不动区间滞回阈值（进入保持阈值必须小于退出保持阈值，单位 rad）
        double deadband_enter_rad = 0.10;
        double deadband_exit_rad = 0.24;

        // 大 yaw 轨迹速度与加速度限幅及跟踪收敛增益
        double big_yaw_max_vel_radps = 3.0;
        double big_yaw_max_accel_radps2 = 8.0;
        double big_yaw_follow_kp = 4.0;

        // 小 yaw 相对大 yaw 的软限位与机械硬限位（单位 rad）
        double small_yaw_soft_min_rad = -0.80;
        double small_yaw_soft_max_rad = 0.80;
        double small_yaw_hard_min_rad = -0.872664626;
        double small_yaw_hard_max_rad = 0.872664626;

        // Pitch 惯性俯仰限位（单位 rad）
        double pitch_min_rad = -0.35;
        double pitch_max_rad = 0.37;

        // 无目标搜索模式三轴独立可配参数
        double search_big_yaw_speed_radps = 1.2;
        double search_small_yaw_amplitude_rad = 0.35;
        double search_small_yaw_period_s = 2.4;
        double search_pitch_min_rad = -0.30;
        double search_pitch_max_rad = 0.0;
        double search_pitch_period_s = 3.0;

        // 模式切换与回中平滑速率上限（单位 rad/s）
        double small_yaw_recenter_max_vel_radps = 4.0;
        double pitch_transition_max_vel_radps = 3.0;
    };

    // 双 Yaw 协同控制器，独立于视觉、导航与通信协议，负责区分三类角度、滞回跟随、轨迹限幅与无扰动切换
    class DualYawCoordinator {
    public:
        explicit DualYawCoordinator(DualYawConfig config = {});

        void reset();

        GimbalCommandOutput step(const std::optional<GimbalRequest> &request,
                                 const GimbalFeedback &feedback,
                                 double dt_s);

        const DualYawConfig &config() const { return config_; }

    private:
        void enter_mode(GimbalMode next_mode, const GimbalFeedback &feedback);

        void step_big_yaw_toward(double goal_rad, double dt_s);

        void step_big_yaw_velocity(double target_vel_radps, double dt_s);

        void clamp_small_yaw_and_pitch(const GimbalFeedback &feedback);

        DualYawConfig config_{};
        bool initialized_ = false;
        GimbalMode mode_ = GimbalMode::HOLD;
        bool big_yaw_following_ = false;

        double big_yaw_cmd_rad_ = 0.0;
        double big_yaw_vel_cmd_radps_ = 0.0;
        double small_yaw_cmd_rad_ = 0.0;
        double small_yaw_vel_cmd_radps_ = 0.0;
        double pitch_cmd_rad_ = 0.0;
        double pitch_vel_cmd_radps_ = 0.0;

        double search_small_yaw_phase_rad_ = 0.0;
        double search_pitch_phase_rad_ = 0.0;

        std::int64_t last_track_stamp_ns_ = 0;
        double track_yaw_goal_rad_ = 0.0;
        double track_pitch_goal_rad_ = 0.0;

        std::int64_t last_turn_stamp_ns_ = 0;
        double turn_big_yaw_goal_rad_ = 0.0;
        std::optional<double> turn_pitch_goal_rad_;
    };
} // namespace motion_control

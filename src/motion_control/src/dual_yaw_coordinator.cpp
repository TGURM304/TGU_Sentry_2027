#include "motion_control/dual_yaw_coordinator.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace motion_control {
    namespace {
        constexpr double kTwoPi = 2.0 * std::numbers::pi;
        constexpr double kEps = 1e-6;

        double wrap_angle(double angle) {
            return std::remainder(angle, kTwoPi);
        }

        double unwrap_near(double angle, double reference) {
            return reference + wrap_angle(angle - reference);
        }

        double sign_of(double value) {
            if (value > 0.0) return 1.0;
            if (value < 0.0) return -1.0;
            return 0.0;
        }

        double step_rate_limited(double current, double target, double max_vel, double dt_s,
                                 double &out_vel) {
            const double diff = target - current;
            const double max_step = max_vel * dt_s;
            if (std::abs(diff) <= max_step) {
                out_vel = dt_s > kEps ? diff / dt_s : 0.0;
                return target;
            }
            out_vel = sign_of(diff) * max_vel;
            return current + out_vel * dt_s;
        }

        void validate_config(const DualYawConfig &cfg) {
            const auto finite_all = std::isfinite(cfg.deadband_enter_rad) &&
                                    std::isfinite(cfg.deadband_exit_rad) &&
                                    std::isfinite(cfg.big_yaw_max_vel_radps) &&
                                    std::isfinite(cfg.big_yaw_max_accel_radps2) &&
                                    std::isfinite(cfg.big_yaw_follow_kp) &&
                                    std::isfinite(cfg.small_yaw_soft_min_rad) &&
                                    std::isfinite(cfg.small_yaw_soft_max_rad) &&
                                    std::isfinite(cfg.small_yaw_hard_min_rad) &&
                                    std::isfinite(cfg.small_yaw_hard_max_rad) &&
                                    std::isfinite(cfg.pitch_min_rad) &&
                                    std::isfinite(cfg.pitch_max_rad) &&
                                    std::isfinite(cfg.search_big_yaw_speed_radps) &&
                                    std::isfinite(cfg.search_small_yaw_amplitude_rad) &&
                                    std::isfinite(cfg.search_small_yaw_period_s) &&
                                    std::isfinite(cfg.search_pitch_min_rad) &&
                                    std::isfinite(cfg.search_pitch_max_rad) &&
                                    std::isfinite(cfg.search_pitch_period_s) &&
                                    std::isfinite(cfg.small_yaw_recenter_max_vel_radps) &&
                                    std::isfinite(cfg.pitch_transition_max_vel_radps);
            if (!finite_all)
                throw std::invalid_argument("DualYawConfig contains nonfinite values");
            if (cfg.deadband_enter_rad < 0.0 || cfg.deadband_exit_rad <= cfg.deadband_enter_rad)
                throw std::invalid_argument("DualYawConfig requires 0 <= deadband_enter < deadband_exit");
            if (cfg.big_yaw_max_vel_radps <= 0.0 || cfg.big_yaw_max_accel_radps2 <= 0.0 ||
                cfg.big_yaw_follow_kp <= 0.0)
                throw std::invalid_argument("DualYawConfig big yaw limits and gain must be positive");
            if (cfg.small_yaw_hard_min_rad > cfg.small_yaw_soft_min_rad ||
                cfg.small_yaw_soft_min_rad >= 0.0 || cfg.small_yaw_soft_max_rad <= 0.0 ||
                cfg.small_yaw_soft_max_rad > cfg.small_yaw_hard_max_rad)
                throw std::invalid_argument("DualYawConfig small yaw limits are invalid");
            if (cfg.deadband_exit_rad >
                std::min(-cfg.small_yaw_soft_min_rad, cfg.small_yaw_soft_max_rad))
                throw std::invalid_argument("DualYawConfig deadband_exit exceeds small yaw soft limit");
            if (cfg.pitch_min_rad >= cfg.pitch_max_rad)
                throw std::invalid_argument("DualYawConfig requires pitch_min < pitch_max");
            if (cfg.search_small_yaw_amplitude_rad < 0.0 ||
                cfg.search_small_yaw_amplitude_rad >
                    std::min(-cfg.small_yaw_soft_min_rad, cfg.small_yaw_soft_max_rad))
                throw std::invalid_argument("DualYawConfig search small yaw amplitude exceeds soft limit");
            if (cfg.search_small_yaw_period_s <= 0.0 || cfg.search_pitch_period_s <= 0.0)
                throw std::invalid_argument("DualYawConfig search periods must be positive");
            if (cfg.search_pitch_min_rad > cfg.search_pitch_max_rad)
                throw std::invalid_argument("DualYawConfig requires search_pitch_min <= search_pitch_max");
            if (cfg.small_yaw_recenter_max_vel_radps <= 0.0 ||
                cfg.pitch_transition_max_vel_radps <= 0.0)
                throw std::invalid_argument("DualYawConfig transition velocities must be positive");
        }
    } // namespace

    DualYawCoordinator::DualYawCoordinator(DualYawConfig config) : config_(config) {
        validate_config(config_);
    }

    void DualYawCoordinator::reset() {
        initialized_ = false;
        mode_ = GimbalMode::HOLD;
        big_yaw_following_ = false;
        big_yaw_cmd_rad_ = 0.0;
        big_yaw_vel_cmd_radps_ = 0.0;
        small_yaw_cmd_rad_ = 0.0;
        small_yaw_vel_cmd_radps_ = 0.0;
        pitch_cmd_rad_ = 0.0;
        pitch_vel_cmd_radps_ = 0.0;
        search_small_yaw_phase_rad_ = 0.0;
        search_pitch_phase_rad_ = 0.0;
        last_track_stamp_ns_ = 0;
        track_yaw_goal_rad_ = 0.0;
        track_pitch_goal_rad_ = 0.0;
        last_turn_stamp_ns_ = 0;
        turn_big_yaw_goal_rad_ = 0.0;
        turn_pitch_goal_rad_.reset();
    }

    void DualYawCoordinator::enter_mode(GimbalMode next_mode, const GimbalFeedback &feedback) {
        mode_ = next_mode;
        big_yaw_following_ = false;
        if (next_mode == GimbalMode::TRACK) {
            last_track_stamp_ns_ = 0;
            track_yaw_goal_rad_ = small_yaw_cmd_rad_;
            track_pitch_goal_rad_ = pitch_cmd_rad_;
        } else if (next_mode == GimbalMode::SEARCH) {
            // 按当前相对设定值反推正弦初相，保证切入搜索时设定值连续无跳变
            const double rel_now = small_yaw_cmd_rad_ - big_yaw_cmd_rad_;
            const double amp_y = config_.search_small_yaw_amplitude_rad;
            if (amp_y > kEps) {
                const double ratio = std::clamp(rel_now / amp_y, -1.0, 1.0);
                search_small_yaw_phase_rad_ = std::asin(ratio);
            } else {
                search_small_yaw_phase_rad_ = 0.0;
            }
            const double p_lo =
                std::clamp(config_.search_pitch_min_rad, config_.pitch_min_rad, config_.pitch_max_rad);
            const double p_hi =
                std::clamp(config_.search_pitch_max_rad, p_lo, config_.pitch_max_rad);
            const double p_center = 0.5 * (p_lo + p_hi);
            const double amp_p = 0.5 * (p_hi - p_lo);
            if (amp_p > kEps) {
                const double ratio = std::clamp((pitch_cmd_rad_ - p_center) / amp_p, -1.0, 1.0);
                search_pitch_phase_rad_ = std::asin(ratio);
            } else {
                search_pitch_phase_rad_ = 0.0;
            }
        } else if (next_mode == GimbalMode::TURN) {
            last_turn_stamp_ns_ = 0;
            turn_big_yaw_goal_rad_ = big_yaw_cmd_rad_;
            turn_pitch_goal_rad_.reset();
        } else {
            (void)feedback;
        }
    }

    void DualYawCoordinator::step_big_yaw_velocity(double target_vel_radps, double dt_s) {
        const double clamped_target =
            std::clamp(target_vel_radps, -config_.big_yaw_max_vel_radps, config_.big_yaw_max_vel_radps);
        const double max_dv = config_.big_yaw_max_accel_radps2 * dt_s;
        const double prev_vel = big_yaw_vel_cmd_radps_;
        const double next_vel = std::clamp(
            prev_vel + std::clamp(clamped_target - prev_vel, -max_dv, max_dv),
            -config_.big_yaw_max_vel_radps, config_.big_yaw_max_vel_radps);
        big_yaw_cmd_rad_ += 0.5 * (prev_vel + next_vel) * dt_s;
        big_yaw_vel_cmd_radps_ = next_vel;
    }

    void DualYawCoordinator::step_big_yaw_toward(double goal_rad, double dt_s) {
        const double error = goal_rad - big_yaw_cmd_rad_;
        const double abs_err = std::abs(error);
        const double max_dv = config_.big_yaw_max_accel_radps2 * dt_s;
        if (abs_err <= 1e-5 && std::abs(big_yaw_vel_cmd_radps_) <= max_dv) {
            big_yaw_cmd_rad_ = goal_rad;
            big_yaw_vel_cmd_radps_ = 0.0;
            return;
        }
        // 结合比例收敛与制动距离上限，满足角速度与角加速度约束且避免超调
        const double brake_speed = std::sqrt(2.0 * config_.big_yaw_max_accel_radps2 * abs_err);
        const double prop_speed = config_.big_yaw_follow_kp * abs_err;
        const double desired_vel = sign_of(error) *
            std::min({brake_speed, prop_speed, config_.big_yaw_max_vel_radps});
        step_big_yaw_velocity(desired_vel, dt_s);
        // 若单步越过目标且接近静止，直接收敛到目标避免微幅抖动
        if ((goal_rad - big_yaw_cmd_rad_) * error < 0.0 &&
            std::abs(big_yaw_vel_cmd_radps_) <= 2.0 * max_dv) {
            big_yaw_cmd_rad_ = goal_rad;
            big_yaw_vel_cmd_radps_ = 0.0;
        }
    }

    void DualYawCoordinator::clamp_small_yaw_and_pitch(const GimbalFeedback &feedback) {
        // 小 yaw 软限位始终相对实测大 yaw 空间航向角约束，防止大 yaw 滞后时撞击机械限位
        const double low_bound = feedback.big_yaw_inertial_rad + config_.small_yaw_soft_min_rad;
        const double high_bound = feedback.big_yaw_inertial_rad + config_.small_yaw_soft_max_rad;
        if (small_yaw_cmd_rad_ > high_bound) {
            small_yaw_cmd_rad_ = high_bound;
            small_yaw_vel_cmd_radps_ = std::min(small_yaw_vel_cmd_radps_, big_yaw_vel_cmd_radps_);
        } else if (small_yaw_cmd_rad_ < low_bound) {
            small_yaw_cmd_rad_ = low_bound;
            small_yaw_vel_cmd_radps_ = std::max(small_yaw_vel_cmd_radps_, big_yaw_vel_cmd_radps_);
        }

        if (pitch_cmd_rad_ > config_.pitch_max_rad) {
            pitch_cmd_rad_ = config_.pitch_max_rad;
            pitch_vel_cmd_radps_ = std::min(pitch_vel_cmd_radps_, 0.0);
        } else if (pitch_cmd_rad_ < config_.pitch_min_rad) {
            pitch_cmd_rad_ = config_.pitch_min_rad;
            pitch_vel_cmd_radps_ = std::max(pitch_vel_cmd_radps_, 0.0);
        }
    }

    GimbalCommandOutput DualYawCoordinator::step(const std::optional<GimbalRequest> &request,
                                                 const GimbalFeedback &feedback, double dt_s) {
        if (!std::isfinite(dt_s) || dt_s <= 0.0) dt_s = 0.01;
        dt_s = std::clamp(dt_s, 1e-4, 0.1);

        if (!initialized_) {
            big_yaw_cmd_rad_ = feedback.big_yaw_inertial_rad;
            big_yaw_vel_cmd_radps_ = 0.0;
            small_yaw_cmd_rad_ = feedback.small_yaw_inertial_rad;
            small_yaw_vel_cmd_radps_ = 0.0;
            pitch_cmd_rad_ =
                std::clamp(feedback.pitch_inertial_rad, config_.pitch_min_rad, config_.pitch_max_rad);
            pitch_vel_cmd_radps_ = 0.0;
            initialized_ = true;
            mode_ = GimbalMode::HOLD;
        }

        const GimbalMode next_mode = request ? request->mode : GimbalMode::HOLD;
        if (next_mode != mode_) {
            enter_mode(next_mode, feedback);
        }

        GimbalCommandOutput output{};
        output.mode = mode_;

        switch (mode_) {
            case GimbalMode::HOLD: {
                step_big_yaw_velocity(0.0, dt_s);
                small_yaw_vel_cmd_radps_ = 0.0;
                pitch_vel_cmd_radps_ = 0.0;
                break;
            }
            case GimbalMode::TRACK: {
                const auto &req = *request;
                if (req.yaw_delta_rad) {
                    if (req.reference_attitude_valid) {
                        const double ref_yaw =
                            unwrap_near(req.reference_yaw_rad, feedback.small_yaw_inertial_rad);
                        track_yaw_goal_rad_ = ref_yaw + *req.yaw_delta_rad;
                    } else if (req.stamp_ns != last_track_stamp_ns_) {
                        track_yaw_goal_rad_ = feedback.small_yaw_inertial_rad + *req.yaw_delta_rad;
                    }
                }
                if (req.pitch_delta_rad) {
                    if (req.reference_attitude_valid) {
                        track_pitch_goal_rad_ = req.reference_pitch_rad + *req.pitch_delta_rad;
                    } else if (req.stamp_ns != last_track_stamp_ns_) {
                        track_pitch_goal_rad_ = feedback.pitch_inertial_rad + *req.pitch_delta_rad;
                    }
                }
                last_track_stamp_ns_ = req.stamp_ns;

                // 滞回不动区间判定：结合小 yaw 机械关节角与目标相对偏移，避免边界频繁启停
                const double desired_rel = track_yaw_goal_rad_ - big_yaw_cmd_rad_;
                const double measured_rel = feedback.small_yaw_joint_rad;
                if (!big_yaw_following_) {
                    if (std::abs(measured_rel) > config_.deadband_exit_rad ||
                        std::abs(desired_rel) > config_.deadband_exit_rad) {
                        big_yaw_following_ = true;
                    }
                } else {
                    if (std::abs(measured_rel) <= config_.deadband_enter_rad &&
                        std::abs(desired_rel) <= config_.deadband_enter_rad) {
                        big_yaw_following_ = false;
                    }
                }

                if (big_yaw_following_) {
                    step_big_yaw_toward(track_yaw_goal_rad_, dt_s);
                } else {
                    step_big_yaw_velocity(0.0, dt_s);
                }

                small_yaw_cmd_rad_ = track_yaw_goal_rad_;
                small_yaw_vel_cmd_radps_ = 0.0;
                pitch_cmd_rad_ = track_pitch_goal_rad_;
                pitch_vel_cmd_radps_ = 0.0;
                output.fire_permitted = req.fire_permitted;
                output.fire_expires_at_ns = req.fire_expires_at_ns;
                output.source_generated_at = req.generated_at;
                break;
            }
            case GimbalMode::SEARCH: {
                // 大 yaw 连续匀速旋转（经加速度限幅平滑切入）
                step_big_yaw_velocity(config_.search_big_yaw_speed_radps, dt_s);

                // 小 yaw 相对大 yaw 周期性左右摆动，再合成独立惯性目标
                const double omega_y = kTwoPi / config_.search_small_yaw_period_s;
                search_small_yaw_phase_rad_ =
                    std::fmod(search_small_yaw_phase_rad_ + omega_y * dt_s, kTwoPi);
                const double target_rel =
                    config_.search_small_yaw_amplitude_rad * std::sin(search_small_yaw_phase_rad_);
                const double target_rel_vel = config_.search_small_yaw_amplitude_rad * omega_y *
                                              std::cos(search_small_yaw_phase_rad_);
                const double prev_rel = small_yaw_cmd_rad_ - big_yaw_cmd_rad_;
                const double rel_gap = target_rel - prev_rel;
                const double max_rel_step =
                    std::max(config_.small_yaw_recenter_max_vel_radps, std::abs(target_rel_vel)) *
                    dt_s;
                if (std::abs(rel_gap) <= max_rel_step + 1e-4) {
                    small_yaw_cmd_rad_ = big_yaw_cmd_rad_ + target_rel;
                    small_yaw_vel_cmd_radps_ = big_yaw_vel_cmd_radps_ + target_rel_vel;
                } else {
                    double rel_vel = 0.0;
                    const double next_rel = step_rate_limited(
                        prev_rel, target_rel, config_.small_yaw_recenter_max_vel_radps, dt_s,
                        rel_vel);
                    small_yaw_cmd_rad_ = big_yaw_cmd_rad_ + next_rel;
                    small_yaw_vel_cmd_radps_ = big_yaw_vel_cmd_radps_ + rel_vel;
                }

                // Pitch 在配置的最低限位与上限（默认零位）之间往复摆动
                const double p_lo = std::clamp(config_.search_pitch_min_rad, config_.pitch_min_rad,
                                               config_.pitch_max_rad);
                const double p_hi =
                    std::clamp(config_.search_pitch_max_rad, p_lo, config_.pitch_max_rad);
                const double p_center = 0.5 * (p_lo + p_hi);
                const double amp_p = 0.5 * (p_hi - p_lo);
                const double omega_p = kTwoPi / config_.search_pitch_period_s;
                search_pitch_phase_rad_ =
                    std::fmod(search_pitch_phase_rad_ + omega_p * dt_s, kTwoPi);
                const double target_pitch = p_center + amp_p * std::sin(search_pitch_phase_rad_);
                const double target_pitch_vel =
                    amp_p * omega_p * std::cos(search_pitch_phase_rad_);
                const double max_p_step =
                    std::max(config_.pitch_transition_max_vel_radps, std::abs(target_pitch_vel)) *
                    dt_s;
                if (std::abs(target_pitch - pitch_cmd_rad_) <= max_p_step + 1e-4) {
                    pitch_cmd_rad_ = target_pitch;
                    pitch_vel_cmd_radps_ = target_pitch_vel;
                } else {
                    pitch_cmd_rad_ = step_rate_limited(
                        pitch_cmd_rad_, target_pitch, config_.pitch_transition_max_vel_radps, dt_s,
                        pitch_vel_cmd_radps_);
                }

                output.fire_permitted = false;
                output.source_generated_at = request->generated_at;
                break;
            }
            case GimbalMode::TURN: {
                const auto &req = *request;
                if (req.stamp_ns != last_turn_stamp_ns_) {
                    if (req.yaw_delta_rad) {
                        if (req.turn_relative) {
                            const double base = req.reference_attitude_valid
                                ? unwrap_near(req.reference_yaw_rad, feedback.big_yaw_inertial_rad)
                                : feedback.big_yaw_inertial_rad;
                            turn_big_yaw_goal_rad_ = base + *req.yaw_delta_rad;
                        } else {
                            turn_big_yaw_goal_rad_ =
                                unwrap_near(*req.yaw_delta_rad, big_yaw_cmd_rad_);
                        }
                    }
                    if (req.pitch_delta_rad) {
                        const double raw_pitch = req.turn_relative
                            ? (req.reference_attitude_valid ? req.reference_pitch_rad
                                                            : feedback.pitch_inertial_rad) +
                                  *req.pitch_delta_rad
                            : *req.pitch_delta_rad;
                        turn_pitch_goal_rad_ =
                            std::clamp(raw_pitch, config_.pitch_min_rad, config_.pitch_max_rad);
                    } else {
                        turn_pitch_goal_rad_.reset();
                    }
                    last_turn_stamp_ns_ = req.stamp_ns;
                }

                const double prev_big = big_yaw_cmd_rad_;
                step_big_yaw_toward(turn_big_yaw_goal_rad_, dt_s);
                // 小 yaw 相对大 yaw 平滑回中，同时叠加独立的大 yaw 惯性轨迹避免冲突
                const double prev_rel = small_yaw_cmd_rad_ - prev_big;
                double rel_vel = 0.0;
                const double next_rel = step_rate_limited(
                    prev_rel, 0.0, config_.small_yaw_recenter_max_vel_radps, dt_s, rel_vel);
                small_yaw_cmd_rad_ = big_yaw_cmd_rad_ + next_rel;
                small_yaw_vel_cmd_radps_ = big_yaw_vel_cmd_radps_ + rel_vel;

                if (turn_pitch_goal_rad_) {
                    pitch_cmd_rad_ = step_rate_limited(
                        pitch_cmd_rad_, *turn_pitch_goal_rad_,
                        config_.pitch_transition_max_vel_radps, dt_s, pitch_vel_cmd_radps_);
                } else {
                    pitch_vel_cmd_radps_ = 0.0;
                }

                output.fire_permitted = false;
                output.source_generated_at = req.generated_at;
                break;
            }
        }

        clamp_small_yaw_and_pitch(feedback);

        output.big_yaw_valid = true;
        output.small_yaw_valid = true;
        output.pitch_valid = true;
        output.big_yaw_target_rad = big_yaw_cmd_rad_;
        output.big_yaw_vel_ff_radps = big_yaw_vel_cmd_radps_;
        output.small_yaw_target_rad = small_yaw_cmd_rad_;
        output.small_yaw_vel_ff_radps = small_yaw_vel_cmd_radps_;
        output.pitch_target_rad = pitch_cmd_rad_;
        output.pitch_vel_ff_radps = pitch_vel_cmd_radps_;
        output.big_yaw_following = big_yaw_following_;
        return output;
    }
} // namespace motion_control

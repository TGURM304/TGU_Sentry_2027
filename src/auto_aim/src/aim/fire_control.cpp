#include "aim/fire_control.hpp"

#include <cmath>
#include <numbers>
#include <stdexcept>

namespace auto_aim {
    namespace {
        double wrap_pi(double angle) {
            return std::remainder(angle, 2.0 * std::numbers::pi);
        }

        bool finite_vec2(const cv::Vec2d &value) {
            return std::isfinite(value[0]) && std::isfinite(value[1]);
        }
    } // namespace

    FireController::FireController(FireControlConfig config) : config_(config) {
        if (!std::isfinite(config_.judge_distance_m) || config_.judge_distance_m <= 0.0 ||
            !std::isfinite(config_.near_tolerance_rad) || config_.near_tolerance_rad <= 0.0 ||
            !std::isfinite(config_.far_tolerance_rad) || config_.far_tolerance_rad <= 0.0 ||
            !std::isfinite(config_.max_image_age_s) || config_.max_image_age_s <= 0.0)
            throw std::invalid_argument("Invalid fire control configuration");
        reset();
    }

    void FireController::reset() {
        last_track_id_.reset();
        last_command_rad_.reset();
        missed_frames_ = 0;
        observed_ready_ = false;
        status_ = FireControlStatus{};
        status_.enabled = config_.enabled;
        status_.reason = config_.enabled ? "NO SOLUTION" : "DISABLED";
    }

    bool FireController::evaluate(const FireControlInput &input) {
        if (!config_.enabled) {
            reset();
            status_.reason = "DISABLED";
            return false;
        }
        if (!input.solution_valid) {
            reset();
            status_.reason = "NO SOLUTION";
            return false;
        }
        if (!std::isfinite(input.image_age_s) || input.image_age_s < 0.0 ||
            input.image_age_s > config_.max_image_age_s) {
            reset();
            status_.reason = "IMAGE STALE";
            return false;
        }
        if (!std::isfinite(input.target_distance_m) || input.target_distance_m <= 0.0 ||
            !finite_vec2(input.ballistic_yaw_pitch_rad)) {
            reset();
            status_.reason = "INVALID INPUT";
            return false;
        }
        if (!input.current_yaw_pitch_rad || !finite_vec2(*input.current_yaw_pitch_rad)) {
            reset();
            status_.reason = "NO IMU";
            return false;
        }

        const double tolerance = input.target_distance_m > config_.judge_distance_m
            ? config_.far_tolerance_rad
            : config_.near_tolerance_rad;
        const cv::Vec2d error{
            wrap_pi(input.ballistic_yaw_pitch_rad[0] - (*input.current_yaw_pitch_rad)[0]),
            input.ballistic_yaw_pitch_rad[1] - (*input.current_yaw_pitch_rad)[1]};

        status_.enabled = true;
        status_.permitted = false;
        status_.tolerance_rad = tolerance;
        status_.error_yaw_pitch_rad = error;

        // 连续帧指令跳变过大或切换目标时不发射
        const bool same_track =
            last_track_id_ && *last_track_id_ == input.track_id && last_command_rad_;
        bool stable = false;
        if (same_track) {
            const double yaw_step = std::abs(
                wrap_pi(input.ballistic_yaw_pitch_rad[0] - (*last_command_rad_)[0]));
            const double pitch_step = std::abs(
                input.ballistic_yaw_pitch_rad[1] - (*last_command_rad_)[1]);
            stable = yaw_step <= 2.0 * tolerance && pitch_step <= 2.0 * tolerance;
        }

        if (input.observed) {
            missed_frames_ = 0;
            status_.missed_frames = 0;
            last_track_id_ = input.track_id;
            last_command_rad_ = input.ballistic_yaw_pitch_rad;
            if (!stable) {
                observed_ready_ = false;
                status_.reason = same_track ? "UNSTABLE" : "WARMUP";
                return false;
            }
            observed_ready_ = true;
        } else {
            // 新目标尚未观测时不建立历史 已有同一目标时保留历史并在单帧漏检内宽限
            if (!same_track) {
                reset();
                status_.reason = "UNOBSERVED";
                status_.tolerance_rad = tolerance;
                status_.error_yaw_pitch_rad = error;
                return false;
            }
            ++missed_frames_;
            status_.missed_frames = missed_frames_;
            last_command_rad_ = input.ballistic_yaw_pitch_rad;
            if (!observed_ready_) {
                status_.reason = "WARMUP";
                return false;
            }
            if (missed_frames_ > kMaxMissedFrames) {
                status_.reason = "MISSED LIMIT";
                return false;
            }
            if (!stable) {
                status_.reason = "UNSTABLE";
                return false;
            }
        }

        if (std::abs(error[0]) > tolerance || std::abs(error[1]) > tolerance) {
            status_.reason = "OFF TARGET";
            return false;
        }
        status_.permitted = true;
        status_.reason = input.observed ? "READY" : "PRED GRACE";
        return true;
    }
} // namespace auto_aim

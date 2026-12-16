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
    }

    void FireController::reset() {
        last_track_id_.reset();
        last_command_rad_.reset();
    }

    bool FireController::evaluate(const FireControlInput &input) {
        if (!config_.enabled || !input.observed || !input.solution_valid ||
            !std::isfinite(input.image_age_s) || input.image_age_s < 0.0 ||
            input.image_age_s > config_.max_image_age_s ||
            !std::isfinite(input.target_distance_m) || input.target_distance_m <= 0.0 ||
            !finite_vec2(input.ballistic_yaw_pitch_rad) ||
            !input.current_yaw_pitch_rad || !finite_vec2(*input.current_yaw_pitch_rad)) {
            reset();
            return false;
        }

        const double tolerance = input.target_distance_m > config_.judge_distance_m
            ? config_.far_tolerance_rad
            : config_.near_tolerance_rad;

        // 连续帧指令跳变过大或切换目标时不发射
        bool stable = false;
        if (last_track_id_ && *last_track_id_ == input.track_id && last_command_rad_) {
            const double yaw_step = std::abs(
                wrap_pi(input.ballistic_yaw_pitch_rad[0] - (*last_command_rad_)[0]));
            const double pitch_step = std::abs(
                input.ballistic_yaw_pitch_rad[1] - (*last_command_rad_)[1]);
            stable = yaw_step <= 2.0 * tolerance && pitch_step <= 2.0 * tolerance;
        }
        last_track_id_ = input.track_id;
        last_command_rad_ = input.ballistic_yaw_pitch_rad;
        if (!stable) return false;

        return std::abs(wrap_pi(input.ballistic_yaw_pitch_rad[0] -
                               (*input.current_yaw_pitch_rad)[0])) <= tolerance &&
               std::abs(input.ballistic_yaw_pitch_rad[1] -
                        (*input.current_yaw_pitch_rad)[1]) <= tolerance;
    }
} // namespace auto_aim

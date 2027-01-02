#include "motion_control/motion_control.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace motion_control {
    namespace {
        constexpr double kTwoPi = 2.0 * std::numbers::pi;
    }

    MotionControl::MotionControl(MotionConfig config)
        : config_(config), coordinator_(config.dual_yaw) {
        if (config_.request_timeout <= Milliseconds::zero() ||
            config_.host_timeout <= Milliseconds::zero() ||
            config_.imu_timeout <= Milliseconds::zero() ||
            config_.joint_timeout <= Milliseconds::zero())
            throw std::invalid_argument("Motion timeouts must be positive");
        if (!std::isfinite(config_.chassis_max_linear_speed_mps) ||
            config_.chassis_max_linear_speed_mps <= 0.0 ||
            !std::isfinite(config_.chassis_max_yaw_rate_radps) ||
            config_.chassis_max_yaw_rate_radps <= 0.0)
            throw std::invalid_argument("Chassis velocity limits must be positive");
    }

    void MotionControl::update_host(bool connected, std::uint64_t session, TimePoint sampled_at) {
        if (host_at_ && sampled_at < *host_at_) return;
        const auto next_session =
                !connected || session == 0 ? std::nullopt : std::optional<std::uint64_t>{session};
        if (session_ != next_session) {
            last_chassis_stamp_ns_ = 0;
            last_track_stamp_ns_ = 0;
            last_turn_stamp_ns_ = 0;
            last_search_stamp_ns_ = 0;
            last_command_stamp_ns_ = 0;
        }
        if (session_ != next_session || !connected) {
            clear_requests();
            reset_feedback();
            session_started_at_ = sampled_at;
        }
        session_ = next_session;
        host_at_ = sampled_at;
    }

    void MotionControl::update_imu(double yaw_rad, double pitch_rad, TimePoint sampled_at) {
        if (!std::isfinite(yaw_rad) || !std::isfinite(pitch_rad)) return;
        if (imu_at_ && sampled_at < *imu_at_) return;
        if (session_started_at_ && sampled_at < *session_started_at_) return;
        if (!has_unwrapped_yaw_) {
            unwrapped_small_yaw_rad_ = yaw_rad;
            has_unwrapped_yaw_ = true;
        } else {
            unwrapped_small_yaw_rad_ += std::remainder(yaw_rad - unwrapped_small_yaw_rad_, kTwoPi);
        }
        pitch_inertial_rad_ = pitch_rad;
        imu_at_ = sampled_at;
    }

    void MotionControl::update_joint(double small_yaw_joint_rad, TimePoint sampled_at) {
        if (!std::isfinite(small_yaw_joint_rad)) return;
        if (joint_at_ && sampled_at < *joint_at_) return;
        if (session_started_at_ && sampled_at < *session_started_at_) return;
        small_yaw_joint_rad_ = small_yaw_joint_rad;
        joint_at_ = sampled_at;
    }

    void MotionControl::clear_requests() {
        chassis_request_.reset();
        track_request_.reset();
        turn_request_.reset();
        search_request_.reset();
    }

    void MotionControl::reset_feedback() {
        imu_at_.reset();
        joint_at_.reset();
        last_update_at_.reset();
        has_unwrapped_yaw_ = false;
        unwrapped_small_yaw_rad_ = 0.0;
        pitch_inertial_rad_ = 0.0;
        small_yaw_joint_rad_ = 0.0;
        coordinator_.reset();
    }

    bool MotionControl::valid_request_time(std::int64_t stamp_ns, TimePoint generated_at,
                                           TimePoint now, std::int64_t last_stamp_ns) const {
        return stamp_ns > last_stamp_ns && generated_at <= now &&
               now - generated_at < config_.request_timeout &&
               (!session_started_at_ || generated_at >= *session_started_at_);
    }

    bool MotionControl::request_chassis(VelocityRequest request, TimePoint now) {
        assert(std::isfinite(request.forward_mps) && std::isfinite(request.left_mps) &&
               std::isfinite(request.yaw_rate_radps));
        if (!valid_request_time(request.stamp_ns, request.generated_at, now,
                                last_chassis_stamp_ns_))
            return false;
        // 按平面合成线速度和角速度限幅，保持平移方向不变
        const double linear_speed = std::hypot(request.forward_mps, request.left_mps);
        if (linear_speed > config_.chassis_max_linear_speed_mps) {
            const double scale = config_.chassis_max_linear_speed_mps / linear_speed;
            request.forward_mps *= scale;
            request.left_mps *= scale;
        }
        request.yaw_rate_radps = std::clamp(
            request.yaw_rate_radps,
            -config_.chassis_max_yaw_rate_radps,
            config_.chassis_max_yaw_rate_radps);
        last_chassis_stamp_ns_ = request.stamp_ns;
        chassis_request_ = request;
        return true;
    }

    bool MotionControl::request_gimbal(GimbalRequest request, TimePoint now) {
        assert(request.reference_frame_id == "imu_reference");
        assert(!request.yaw_delta_rad || std::isfinite(*request.yaw_delta_rad));
        assert(!request.pitch_delta_rad || std::isfinite(*request.pitch_delta_rad));
        assert(!request.reference_attitude_valid ||
               (std::isfinite(request.reference_yaw_rad) &&
                std::isfinite(request.reference_pitch_rad)));
        if (request.mode == GimbalMode::TURN) {
            if (!valid_request_time(request.stamp_ns, request.generated_at, now,
                                    last_turn_stamp_ns_))
                return false;
            last_turn_stamp_ns_ = request.stamp_ns;
            if (request.yaw_delta_rad || request.pitch_delta_rad)
                turn_request_ = std::move(request);
            else
                turn_request_.reset();
            return true;
        }
        if (request.mode == GimbalMode::SEARCH) {
            if (!valid_request_time(request.stamp_ns, request.generated_at, now,
                                    last_search_stamp_ns_))
                return false;
            last_search_stamp_ns_ = request.stamp_ns;
            search_request_ = std::move(request);
            return true;
        }
        // 兼容未显式填写 mode 的跟踪增量请求：含有效轴时按 TRACK 处理，空轴或 HOLD 取消跟踪
        if (!valid_request_time(request.stamp_ns, request.generated_at, now, last_track_stamp_ns_))
            return false;
        last_track_stamp_ns_ = request.stamp_ns;
        if (request.mode == GimbalMode::HOLD && !request.yaw_delta_rad && !request.pitch_delta_rad) {
            track_request_.reset();
            return true;
        }
        if (request.yaw_delta_rad || request.pitch_delta_rad) {
            request.mode = GimbalMode::TRACK;
            track_request_ = std::move(request);
        } else {
            track_request_.reset();
        }
        return true;
    }

    bool MotionControl::request_gimbal_command(GimbalRequest request, TimePoint now) {
        if (request.mode == GimbalMode::HOLD) {
            if (!valid_request_time(request.stamp_ns, request.generated_at, now,
                                    last_command_stamp_ns_))
                return false;
            last_command_stamp_ns_ = request.stamp_ns;
            last_turn_stamp_ns_ = std::max(last_turn_stamp_ns_, request.stamp_ns);
            last_search_stamp_ns_ = std::max(last_search_stamp_ns_, request.stamp_ns);
            turn_request_.reset();
            search_request_.reset();
            return true;
        }
        const auto stamp_ns = request.stamp_ns;
        if (request_gimbal(std::move(request), now)) {
            last_command_stamp_ns_ = std::max(last_command_stamp_ns_, stamp_ns);
            return true;
        }
        return false;
    }

    MotionStatus MotionControl::update(TimePoint now) {
        MotionStatus result;
        const auto fresh = [now](const std::optional<TimePoint> &sample, Milliseconds timeout) {
            return sample && now >= *sample && now - *sample < timeout;
        };
        const bool connected = session_ && fresh(host_at_, config_.host_timeout);
        if (!connected) {
            clear_requests();
            reset_feedback();
        }
        if (chassis_request_ &&
            !fresh(std::optional{chassis_request_->generated_at}, config_.request_timeout))
            chassis_request_.reset();
        if (track_request_ &&
            !fresh(std::optional{track_request_->generated_at}, config_.request_timeout))
            track_request_.reset();
        if (turn_request_ &&
            !fresh(std::optional{turn_request_->generated_at}, config_.request_timeout))
            turn_request_.reset();
        if (search_request_ &&
            !fresh(std::optional{search_request_->generated_at}, config_.request_timeout))
            search_request_.reset();

        // 模式优先级仲裁：TRACK > TURN > SEARCH > HOLD
        std::optional<GimbalRequest> active_gimbal;
        if (track_request_)
            active_gimbal = track_request_;
        else if (turn_request_)
            active_gimbal = turn_request_;
        else if (search_request_)
            active_gimbal = search_request_;

        const bool imu_fresh = connected && fresh(imu_at_, config_.imu_timeout);
        const bool joint_fresh = connected && fresh(joint_at_, config_.joint_timeout);

        double dt_s = 0.01;
        if (last_update_at_ && now > *last_update_at_) {
            dt_s = std::chrono::duration<double>(now - *last_update_at_).count();
        }
        last_update_at_ = now;

        if (connected && imu_fresh && joint_fresh) {
            if (active_gimbal) {
                const GimbalFeedback feedback{
                    unwrapped_small_yaw_rad_,
                    pitch_inertial_rad_,
                    small_yaw_joint_rad_,
                    unwrapped_small_yaw_rad_ - small_yaw_joint_rad_,
                };
                result.gimbal_command = coordinator_.step(active_gimbal, feedback, dt_s);
            } else {
                coordinator_.reset();
            }
        } else {
            coordinator_.reset();
        }

        result.session = connected ? session_ : std::nullopt;
        result.chassis_request = chassis_request_;
        result.active_gimbal_request = active_gimbal;
        result.imu_fresh = imu_fresh;
        result.joint_fresh = joint_fresh;
        return result;
    }
} // namespace motion_control

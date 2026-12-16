#include "motion_control/motion_control.hpp"

#include <cmath>
#include <cassert>
#include <stdexcept>
#include <utility>

namespace motion_control {
    MotionControl::MotionControl(MotionConfig config) : config_(config) {
        if (config_.request_timeout <= Milliseconds::zero() ||
            config_.host_timeout <= Milliseconds::zero())
            throw std::invalid_argument("Motion timeouts must be positive");
    }

    void MotionControl::update_host(bool connected, std::uint64_t session, TimePoint sampled_at) {
        if (host_at_ &&sampled_at<*host_at_) return;
        const auto next_session =
                !connected || session == 0 ? std::nullopt : std::optional<std::uint64_t>{session};
        if (session_ != next_session) {
            last_chassis_stamp_ns_ = 0;
            last_gimbal_stamp_ns_ = 0;
        }
        if (session_ != next_session || !connected) {
            clear_requests();
            session_started_at_ = sampled_at;
        }
        session_ = next_session;
        host_at_ = sampled_at;
    }

    void MotionControl::clear_requests() {
        chassis_request_.reset();
        gimbal_request_.reset();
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
        if (!valid_request_time(request.stamp_ns, request.generated_at, now, last_gimbal_stamp_ns_))
            return false;
        last_gimbal_stamp_ns_ = request.stamp_ns;
        if (request.yaw_delta_rad || request.pitch_delta_rad)
            gimbal_request_ = std::move(request);
        else
            gimbal_request_.reset();
        return true;
    }

    MotionStatus MotionControl::update(TimePoint now) {
        MotionStatus result;
        const auto fresh = [now](const std::optional<TimePoint> &sample, Milliseconds timeout) {
            return sample && now >= *sample && now - *sample < timeout;
        };
        const bool connected = session_ && fresh(host_at_, config_.host_timeout);
        if (!connected) clear_requests();
        if (chassis_request_ &&
            !fresh(std::optional{chassis_request_->generated_at}, config_.request_timeout))
            chassis_request_.reset();
        if (gimbal_request_ &&
            !fresh(std::optional{gimbal_request_->generated_at}, config_.request_timeout))
            gimbal_request_.reset();

        result.session = connected ? session_ : std::nullopt;
        result.chassis_request = chassis_request_;
        result.gimbal_request = gimbal_request_;
        return result;
    }
} // namespace motion_control

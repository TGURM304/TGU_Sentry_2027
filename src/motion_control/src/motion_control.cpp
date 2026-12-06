#include "motion_control/motion_control.hpp"

#include <cmath>
#include <stdexcept>

namespace motion_control {
    MotionControl::MotionControl(MotionConfig config) : config_(config) {
        if (config_.request_timeout.count() <= 0 || config_.status_timeout.count() <= 0)
            throw std::invalid_argument("Motion timeouts must be positive");
    }

    void MotionControl::disarm() {
        authorized_ = false;
        request_.reset();
    }

    void MotionControl::update_host(bool healthy, std::uint64_t session, TimePoint now) {
        if (session_ && *session_ != session) disarm();
        session_ = session == 0 ? std::nullopt : std::optional<std::uint64_t>{session};
        host_at_ = now;
        host_healthy_ = healthy;
        if (!healthy) disarm();
    }

    void MotionControl::update_robot(bool healthy, TimePoint now) {
        robot_at_ = now;
        robot_healthy_ = healthy;
        if (!healthy) disarm();
    }

    bool MotionControl::authorize(bool allow, TimePoint now) {
        if (!allow) {
            disarm();
            return true;
        }
        const auto state = update(now);
        if (state.mode != Mode::standby || !config_.output_available) return false;
        authorized_ = true;
        request_.reset();
        return true;
    }

    bool MotionControl::request(VelocityRequest value, TimePoint now) {
        const auto state = update(now);
        if (!authorized_ || !config_.output_available ||
            state.mode == Mode::fault || state.mode == Mode::initializing ||
            !std::isfinite(value.forward_mps) || !std::isfinite(value.left_mps) ||
            !std::isfinite(value.yaw_rate_radps) || value.received_at > now ||
            now - value.received_at >= config_.request_timeout)
            return false;
        request_ = value;
        return true;
    }

    MotionStatus MotionControl::update(TimePoint now) {
        MotionStatus result;
        result.output_available = config_.output_available;
        result.session = session_;
        if (!host_at_ || !robot_at_) {
            disarm();
            result.reason = "Waiting for host_comm and robot_state";
            return result;
        }
        const bool host_fresh = now >= *host_at_ && now - *host_at_ < config_.status_timeout;
        const bool robot_fresh = now >= *robot_at_ && now - *robot_at_ < config_.status_timeout;
        result.host_healthy = host_fresh && host_healthy_;
        result.robot_healthy = robot_fresh && robot_healthy_;
        if (!result.host_healthy || !result.robot_healthy) {
            disarm();
            result.mode = Mode::fault;
            result.reason = !result.host_healthy
                                ? "HostComm unhealthy or stale"
                                : "RobotState invalid or stale";
            return result;
        }
        result.mode = Mode::standby;
        if (!config_.output_available) {
            disarm();
            result.reason = "Chassis command protocol unavailable";
            return result;
        }
        if (request_ && (now < request_->received_at ||
                         now - request_->received_at >= config_.request_timeout))
            disarm();
        result.authorized = authorized_;
        if (!authorized_) {
            result.reason = "Manual authorization required";
        } else if (!request_) {
            result.reason = "Waiting for fresh motion request";
        } else {
            result.mode = Mode::running;
            result.request_fresh = true;
            result.active_request = request_;
            result.reason = "Motion request active";
        }
        return result;
    }
}

#include "motion_control/motion_control.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

#include <urdf/model.h>

namespace motion_control {
    std::array<JointLimit, 3> load_joint_limits(const std::string &robot_description) {
        urdf::Model model;
        if (!model.initString(robot_description))
            throw std::invalid_argument("Invalid robot_description URDF");

        std::array<JointLimit, 3> result;
        constexpr std::array names{"chassis_joint", "small_yaw_joint", "pitch_joint"};
        for (std::size_t index = 0; index < names.size(); ++index) {
            const auto joint = model.getJoint(names[index]);
            if (!joint || (joint->type != urdf::Joint::CONTINUOUS && joint->type != urdf::Joint::REVOLUTE))
                throw std::invalid_argument(std::string("Unsupported or missing joint: ") + names[index]);
            auto &limit = result[index];
            limit.name = names[index];
            limit.continuous = joint->type == urdf::Joint::CONTINUOUS;
            if (limit.continuous) continue;
            if (!joint->limits || !std::isfinite(joint->limits->lower) ||
                !std::isfinite(joint->limits->upper) || joint->limits->lower > joint->limits->upper)
                throw std::invalid_argument(std::string("Invalid joint limits: ") + names[index]);
            limit.lower_rad = joint->limits->lower;
            limit.upper_rad = joint->limits->upper;
        }
        return result;
    }

    MotionControl::MotionControl(MotionConfig config, std::array<JointLimit, 3> limits)
        : config_(config), limits_(std::move(limits)) {
        if (config_.request_timeout <= Milliseconds::zero() ||
            config_.host_timeout <= Milliseconds::zero() ||
            config_.joint_timeout <= Milliseconds::zero() ||
            config_.imu_timeout <= Milliseconds::zero())
            throw std::invalid_argument("Motion timeouts must be positive");
    }

    void MotionControl::update_host(bool connected, std::uint64_t session, TimePoint sampled_at) {
        if (host_at_ && sampled_at < *host_at_) return;
        const auto next_session = session == 0 ? std::nullopt : std::optional<std::uint64_t>{session};
        if (session_ != next_session || !connected) {
            clear_requests();
            session_started_at_ = sampled_at;
            joint_at_ = {};
            joint_positions_rad_ = {};
            imu_at_.reset();
        }
        session_ = next_session;
        host_at_ = sampled_at;
        host_connected_ = connected && session_;
    }

    void MotionControl::update_joint(std::size_t index, double position_rad, TimePoint sampled_at) {
        if (index >= limits_.size() || !std::isfinite(position_rad) ||
            (joint_at_[index] && sampled_at <= *joint_at_[index])) return;
        joint_at_[index] = sampled_at;
        joint_positions_rad_[index] = position_rad;
    }

    void MotionControl::update_imu(TimePoint sampled_at) {
        if (!imu_at_ || sampled_at > *imu_at_) imu_at_ = sampled_at;
    }

    void MotionControl::clear_requests() {
        chassis_request_.reset();
        gimbal_request_.reset();
    }

    bool MotionControl::request_chassis(VelocityRequest request, TimePoint now) {
        if (!std::isfinite(request.forward_mps) || !std::isfinite(request.left_mps) ||
            !std::isfinite(request.yaw_rate_radps) || request.stamp_ns <= 0 ||
            request.generated_at > now || now - request.generated_at >= config_.request_timeout ||
            (session_started_at_ && request.generated_at < *session_started_at_) ||
            (chassis_request_ && request.stamp_ns <= chassis_request_->stamp_ns)) return false;
        chassis_request_ = request;
        return true;
    }

    bool MotionControl::request_gimbal(GimbalRequest request, TimePoint now) {
        if (request.stamp_ns <= 0 || request.generated_at > now ||
            now - request.generated_at >= config_.request_timeout ||
            (session_started_at_ && request.generated_at < *session_started_at_) ||
            (gimbal_request_ && request.stamp_ns <= gimbal_request_->stamp_ns)) return false;
        if (const auto *relative = std::get_if<RelativeAngleRequest>(&request.target)) {
            if (relative->reference_frame_id != "base_link" ||
                (!relative->yaw_delta_rad && !relative->pitch_delta_rad) ||
                (relative->yaw_delta_rad && !std::isfinite(*relative->yaw_delta_rad)) ||
                (relative->pitch_delta_rad && !std::isfinite(*relative->pitch_delta_rad))) return false;
        } else {
            const auto &positions = std::get<JointPositionRequest>(request.target).positions_rad;
            bool any = false;
            for (std::size_t index = 0; index < limits_.size(); ++index) {
                const auto position = positions[index];
                if (!position) continue;
                any = true;
                const auto &limit = limits_[index];
                if (!std::isfinite(*position) ||
                    (!limit.continuous && (*position < limit.lower_rad || *position > limit.upper_rad)))
                    return false;
            }
            if (!any) return false;
        }
        gimbal_request_ = std::move(request);
        return true;
    }

    MotionStatus MotionControl::update(TimePoint now) {
        MotionStatus result;
        const auto fresh = [now](const std::optional<TimePoint> &sample, Milliseconds timeout) {
            return sample && now >= *sample && now - *sample < timeout;
        };
        result.host_connected = host_connected_ && session_ && fresh(host_at_, config_.host_timeout);
        result.imu_available = fresh(imu_at_, config_.imu_timeout);
        result.session = session_;
        for (std::size_t index = 0; index < joint_at_.size(); ++index)
            result.joint_feedback_fresh[index] = fresh(joint_at_[index], config_.joint_timeout);
        result.joint_positions_rad = joint_positions_rad_;

        if (!result.host_connected) {
            clear_requests();
        }
        if (chassis_request_ && !fresh(std::optional{chassis_request_->generated_at}, config_.request_timeout))
            chassis_request_.reset();
        if (gimbal_request_ && !fresh(std::optional{gimbal_request_->generated_at}, config_.request_timeout))
            gimbal_request_.reset();

        result.chassis_request = chassis_request_;
        result.gimbal_request = gimbal_request_;
        if (chassis_request_) result.chassis_mode = RequestMode::request_active;
        result.chassis_reason = !result.host_connected ? "Communication unavailable"
            : !chassis_request_ ? "Waiting for chassis request" : "Chassis protocol unavailable";
        result.gimbal_reason = !result.host_connected ? "Communication unavailable"
            : !gimbal_request_ ? "Waiting for gimbal request" : "Gimbal protocol unavailable";
        if (gimbal_request_) {
            result.gimbal_mode = RequestMode::request_active;
            result.gimbal_reason = std::holds_alternative<RelativeAngleRequest>(gimbal_request_->target)
                ? "Relative angle request active; protocol pending"
                : "Joint position request active; protocol pending";
        }
        return result;
    }
}

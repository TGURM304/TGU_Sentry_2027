#pragma once

#include "motion_control/motion_types.hpp"

#include <cstddef>
#include <string>

namespace motion_control {
    struct MotionConfig {
        Milliseconds request_timeout{200};
        Milliseconds host_timeout{1000};
        Milliseconds joint_timeout{500};
        Milliseconds imu_timeout{500};
    };

    std::array<JointLimit, 3> load_joint_limits(const std::string &robot_description);

    class MotionControl {
    public:
        MotionControl(MotionConfig config, std::array<JointLimit, 3> limits);

        void update_host(bool connected, std::uint64_t session, TimePoint sampled_at);
        void update_joint(std::size_t index, double position_rad, TimePoint sampled_at);
        void update_imu(TimePoint sampled_at);
        void clear_requests();

        bool request_chassis(VelocityRequest request, TimePoint now);
        bool request_gimbal(GimbalRequest request, TimePoint now);
        MotionStatus update(TimePoint now);

        const std::array<JointLimit, 3> &joint_limits() const { return limits_; }

    private:
        MotionConfig config_;
        std::array<JointLimit, 3> limits_;
        std::optional<TimePoint> host_at_, session_started_at_, imu_at_;
        std::array<std::optional<TimePoint>, 3> joint_at_{};
        std::array<std::optional<double>, 3> joint_positions_rad_{};
        std::optional<std::uint64_t> session_;
        std::optional<VelocityRequest> chassis_request_;
        std::optional<GimbalRequest> gimbal_request_;
        bool host_connected_ = false;
    };
}

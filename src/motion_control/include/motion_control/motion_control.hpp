#pragma once

#include "motion_control/dual_yaw_coordinator.hpp"
#include "motion_control/motion_types.hpp"

namespace motion_control {
    struct MotionConfig {
        Milliseconds request_timeout{200};
        Milliseconds host_timeout{1000};
        Milliseconds imu_timeout{500};
        Milliseconds joint_timeout{500};
        double chassis_max_linear_speed_mps{3.0};
        double chassis_max_yaw_rate_radps{8.0};
        DualYawConfig dual_yaw{};
    };

    class MotionControl {
    public:
        explicit MotionControl(MotionConfig config);

        void update_host(bool connected, std::uint64_t session, TimePoint sampled_at);

        void update_imu(double yaw_rad, double pitch_rad, TimePoint sampled_at);

        void update_joint(double small_yaw_joint_rad, TimePoint sampled_at);

        bool request_chassis(VelocityRequest request, TimePoint now);

        bool request_gimbal(GimbalRequest request, TimePoint now);

        bool request_gimbal_command(GimbalRequest request, TimePoint now);

        MotionStatus update(TimePoint now);

    private:
        bool valid_request_time(std::int64_t stamp_ns, TimePoint generated_at, TimePoint now,
                                std::int64_t last_stamp_ns) const;

        void clear_requests();

        void reset_feedback();

        MotionConfig config_;
        DualYawCoordinator coordinator_;
        std::optional<TimePoint> host_at_, session_started_at_, last_update_at_;
        std::optional<TimePoint> imu_at_, joint_at_;
        std::optional<std::uint64_t> session_;
        std::optional<VelocityRequest> chassis_request_;
        std::optional<GimbalRequest> track_request_;
        std::optional<GimbalRequest> turn_request_;
        std::optional<GimbalRequest> search_request_;
        std::int64_t last_chassis_stamp_ns_ = 0;
        std::int64_t last_track_stamp_ns_ = 0;
        std::int64_t last_turn_stamp_ns_ = 0;
        std::int64_t last_search_stamp_ns_ = 0;
        std::int64_t last_command_stamp_ns_ = 0;

        bool has_unwrapped_yaw_ = false;
        double unwrapped_small_yaw_rad_ = 0.0;
        double pitch_inertial_rad_ = 0.0;
        double small_yaw_joint_rad_ = 0.0;
    };
} // namespace motion_control

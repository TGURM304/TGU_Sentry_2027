#pragma once

#include "motion_control/motion_types.hpp"

namespace motion_control {
    struct MotionConfig {
        Milliseconds request_timeout{200};
        Milliseconds host_timeout{1000};
    };

    class MotionControl {
    public:
        explicit MotionControl(MotionConfig config);

        void update_host(bool connected, std::uint64_t session, TimePoint sampled_at);

        bool request_chassis(VelocityRequest request, TimePoint now);

        bool request_gimbal(GimbalRequest request, TimePoint now);

        MotionStatus update(TimePoint now);

    private:
        bool valid_request_time(std::int64_t stamp_ns, TimePoint generated_at, TimePoint now,
                                std::int64_t last_stamp_ns) const;

        void clear_requests();

        MotionConfig config_;
        std::optional<TimePoint> host_at_, session_started_at_;
        std::optional<std::uint64_t> session_;
        std::optional<VelocityRequest> chassis_request_;
        std::optional<GimbalRequest> gimbal_request_;
        std::int64_t last_chassis_stamp_ns_ = 0;
        std::int64_t last_gimbal_stamp_ns_ = 0;
    };
} // namespace motion_control

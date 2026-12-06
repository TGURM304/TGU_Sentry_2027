#pragma once

#include "motion_control/motion_types.hpp"

namespace motion_control {
    struct MotionConfig {
        Milliseconds request_timeout{200};
        Milliseconds status_timeout{1000};
        bool output_available = false;
    };

    class MotionControl {
    public:
        explicit MotionControl(MotionConfig config);

        void update_host(bool healthy, std::uint64_t session, TimePoint now);

        void update_robot(bool healthy, TimePoint now);

        bool authorize(bool allow, TimePoint now);

        bool request(VelocityRequest value, TimePoint now);

        MotionStatus update(TimePoint now);

    private:
        void disarm();

        MotionConfig config_;
        std::optional<TimePoint> host_at_, robot_at_;
        std::optional<std::uint64_t> session_;
        std::optional<VelocityRequest> request_;
        bool host_healthy_ = false, robot_healthy_ = false, authorized_ = false;
    };
}

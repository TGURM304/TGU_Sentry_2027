#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

namespace motion_control {
    using Clock = std::chrono::steady_clock;
    using TimePoint = Clock::time_point;
    using Milliseconds = std::chrono::milliseconds;

    enum class Mode { initializing, standby, running, fault };

    struct VelocityRequest {
        double forward_mps = 0;
        double left_mps = 0;
        double yaw_rate_radps = 0;
        TimePoint received_at{};
    };

    struct MotionStatus {
        Mode mode = Mode::initializing;
        bool authorized = false;
        bool host_healthy = false;
        bool robot_healthy = false;
        bool request_fresh = false;
        bool output_available = false;
        std::optional<std::uint64_t> session;
        std::optional<VelocityRequest> active_request;
        std::string reason;
    };
}

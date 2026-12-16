#pragma once

#include "aim/aim_solver.hpp"
#include "debug/debug_renderer.hpp"
#include "tracker/tracker.hpp"
#include "tracker/vehicle_model.hpp"

#include <cstdint>
#include <optional>
#include <string>

namespace auto_aim {
    struct DebugMetrics {
        std::optional<double> camera_fps;
        std::optional<double> processing_fps;
        std::optional<double> debug_fps;
        std::uint64_t replaced_frames = 0;
        std::uint64_t failed_frames = 0;
        std::uint64_t read_timeouts = 0;
        std::uint64_t reconnects = 0;
        std::uint64_t encode_failures = 0;
        std::string last_error;
    };

    struct ActiveDebugInput {
        bool imu_available = false;
        std::string tracker_error;
        double processing_ms = 0;
        double detect_ms = 0;
        double pose_ms = 0;
        double track_and_aim_ms = 0;
        double image_age_ms = 0;
        std::string image_timestamp;
        const TrackerResult *tracking = nullptr;
        const TrackedTarget *selected_target = nullptr;
        const VehicleTrack *vehicle_track = nullptr;
        const TrackerFrameTransform *tracker_transform = nullptr;
        const AimSolution *solution = nullptr;
        std::optional<DebugFireControl> fire_control;
    };

    DebugSnapshot build_active_debug_snapshot(const ActiveDebugInput &input,
                                              const DebugMetrics &metrics);

    DebugSnapshot build_unavailable_debug_snapshot(bool camera_connected, bool no_data,
                                                   const std::string &camera_error,
                                                   const std::string &processing_error,
                                                   const DebugMetrics &metrics);
} // namespace auto_aim

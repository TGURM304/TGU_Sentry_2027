#pragma once
#include "detector/detector.hpp"
#include "solver/pose_solver.hpp"
#include <cstdint>
#include <optional>
#include <string>
#include <vector>
#include <opencv2/core.hpp>

namespace auto_aim {
    struct DebugSnapshot {
        bool camera_connected = false, stale = true;
        std::optional<bool> imu_available, tf_available;
        std::string processing_state = "NO DATA", current_error, last_error;
        std::optional<double> camera_fps, processing_fps, debug_fps, processing_ms, image_age_ms;
        std::uint64_t replaced_frames = 0, failed_frames = 0, read_timeouts = 0;
        std::uint64_t reconnects = 0, encode_failures = 0;
        int image_width = 0, image_height = 0;
        std::optional<std::uint32_t> sequence;
        std::string image_timestamp = "N/A", timestamp_source = "N/A";
        std::optional<std::uint64_t> connection_id;
    };

    struct DebugRendererConfig {
        int image_width = 960, panel_width = 320;
        bool show_status = true, show_performance = true;
        bool show_frame_info = true, show_diagnostics = true;
        cv::Matx33d camera_matrix = cv::Matx33d::eye();
        cv::Vec<double, 5> distortion = {};
        double small_armor_width_m = 0.140;
        double small_armor_height_m = 0.125;
        double big_armor_width_m = 0.235;
        double big_armor_height_m = 0.127;
        double armor_depth_m = 0.020;
    };

    class DebugRenderer {
    public:
        explicit DebugRenderer(DebugRendererConfig config);

        void render(const cv::Mat &image, const std::vector<ArmorDetection> &detections,
                    const std::vector<ArmorPose> &poses, const DebugSnapshot &snapshot,
                    cv::Mat &canvas) const;

    private:
        DebugRendererConfig config_;
    };
}

#pragma once

#include "camera_calibration/calibration.hpp"

#include <array>
#include <optional>
#include <string>

namespace tools {
    struct SampleView {
        cv::Point2f center;
        int region = 4;
        int size_bin = 0;
        double left_near = 0;
        double top_near = 0;
    };

    struct CaptureHint {
        std::string english;
        std::string chinese;
        int region = -1;
    };

    struct CalibrationCoverage {
        std::array<int, 9> regions{};
        std::array<int, 3> sizes{};
        std::array<int, 4> tilts{};

        void add(const SampleView &view);

        CaptureHint next_hint(int target_per_bin) const;

        double position_progress(int target_per_bin) const;

        double size_progress(int target_per_bin) const;

        double tilt_progress(int target_per_bin) const;
    };

    SampleView describe_view(const std::vector<cv::Point2f> &image_points, const BoardConfig &board,
                             cv::Size image_size);

    void draw_coverage(cv::Mat &preview, const CalibrationCoverage &coverage, int target_per_bin,
                       std::size_t saved_images, int minimum_views,
                       const std::optional<SampleView> &current);
} // namespace tools

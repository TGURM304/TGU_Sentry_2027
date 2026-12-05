#pragma once

#include <filesystem>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace tools {
    struct BoardConfig {
        int columns = 4;
        int rows = 11;
        double column_spacing_mm = 20.0;
        double row_spacing_mm = 10.0;
        bool white_circles = false;
        int minimum_views = 12;
    };

    struct CalibrationSamples {
        cv::Size image_size;
        std::vector<std::vector<cv::Point2f> > image_points;
        std::vector<std::filesystem::path> paths;
    };

    struct CalibrationResult {
        cv::Mat camera_matrix;
        cv::Mat distortion;
        double rms = 0;
        std::vector<double> view_errors;
    };

    std::vector<cv::Point3f> object_points(const BoardConfig &board);

    bool detect_points(const cv::Mat &image, const BoardConfig &board, std::vector<cv::Point2f> &image_points);

    CalibrationSamples load_samples(const std::filesystem::path &directory, const BoardConfig &board);

    CalibrationResult calibrate(const CalibrationSamples &samples, const BoardConfig &board);

    std::string format_calibration(const BoardConfig &board, const CalibrationSamples &samples,
                                   const CalibrationResult &result);
}

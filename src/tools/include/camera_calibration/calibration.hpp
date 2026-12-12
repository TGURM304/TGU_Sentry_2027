#pragma once

#include <array>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace tools {
    struct BoardConfig {
        int columns = 4;
        int rows = 11;
        double column_spacing_mm = 20.0;
        double row_spacing_mm = 10.0;
        bool asymmetric_grid = false;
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

    struct PoseEstimate {
        cv::Vec3d rotation_vector;
        cv::Vec3d translation_mm;
        cv::Vec3d center_mm;
        std::array<cv::Point2f, 4> axis_pixels;
        double reprojection_rms_px = 0;
    };

    std::vector<cv::Point3f> object_points(const BoardConfig &board);

    bool detect_points(const cv::Mat &image, const BoardConfig &board,
                       std::vector<cv::Point2f> &image_points);

    std::optional<PoseEstimate> estimate_pose(const std::vector<cv::Point2f> &image_points,
                                              const BoardConfig &board,
                                              const cv::Matx33d &camera_matrix,
                                              const cv::Vec<double, 5> &distortion);

    CalibrationSamples load_samples(const std::filesystem::path &directory,
                                    const BoardConfig &board);

    CalibrationResult calibrate(const CalibrationSamples &samples, const BoardConfig &board);

    std::string format_calibration(const BoardConfig &board, const CalibrationSamples &samples,
                                   const CalibrationResult &result);
} // namespace tools

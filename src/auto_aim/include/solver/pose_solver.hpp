#pragma once

#include <array>
#include <vector>

#include <opencv2/core.hpp>

#include "detector/detector.hpp"

namespace auto_aim {
    struct PoseSolverConfig {
        cv::Size image_size;
        cv::Matx33d camera_matrix;
        cv::Vec<double, 5> distortion;
        double small_armor_width_m = 0;
        double big_armor_width_m = 0;
        double lightbar_length_m = 0;
        double max_reprojection_rms_px = 0;
    };

    struct ArmorPose {
        ArmorDetection detection;
        cv::Vec3d position_camera_m;
        cv::Vec3d rotation_vector;
        std::array<cv::Point2f, 4> projected_corners;
        double reprojection_rms_px = 0;
    };

    // 输入角点位于图像坐标系，输出位姿位于相机机体坐标系 X 前 Y 左 Z 上，距离使用米
    class PoseSolver {
    public:
        explicit PoseSolver(PoseSolverConfig config);

        std::vector<ArmorPose> solve(
            const std::vector<ArmorDetection> &detections, cv::Size image_size) const;

    private:
        PoseSolverConfig config_;
        std::vector<cv::Point3f> small_points_;
        std::vector<cv::Point3f> big_points_;
    };
}

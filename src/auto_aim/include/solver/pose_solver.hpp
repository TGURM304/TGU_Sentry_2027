#pragma once

#include <array>
#include <optional>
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
        double max_reprojection_rms_ratio = 0.02;
    };

    struct PoseEstimate {
        cv::Vec3d position_camera_m;
        cv::Vec3d rotation_vector;
        std::array<cv::Point2f, 4> projected_corners;
        double reprojection_rms_px = 0;
        std::optional<double> yaw_camera_rad;
    };

    struct AlternativePose : PoseEstimate {
    };

    struct ArmorPose : PoseEstimate {
        ArmorDetection detection;
        std::optional<AlternativePose> alternative;
    };

    // 输入角点位于图像坐标系，输出位置位于相机机体系 X 前 Y 左 Z 上
    // 输出旋转表示装甲板坐标系 X 朝受击面外侧 Y 朝观察者右侧 Z 朝上，距离使用米
    class PoseSolver {
    public:
        explicit PoseSolver(PoseSolverConfig config);

        // 使用图像角点和相机标定在相机机体系求解装甲板位置与朝向
        // 传入参考系到相机的旋转时 按重力对齐先验与固定倾角优化非平衡步兵装甲板偏航角
        std::vector<ArmorPose> solve(
            const std::vector<ArmorDetection> &detections,
            cv::Size image_size,
            std::optional<cv::Matx33d> rotation_reference_camera = std::nullopt) const;

    private:
        PoseSolverConfig config_;
        std::vector<cv::Point3f> small_points_;
        std::vector<cv::Point3f> big_points_;
    };
} // namespace auto_aim

#pragma once

#include <optional>

#include <opencv2/core.hpp>

#include "tracker/tracker.hpp"

namespace auto_aim {
    struct AimSolverConfig {
        cv::Matx33d rotation_pitch_camera = cv::Matx33d::eye();
        cv::Vec3d position_pitch_camera_m{0, 0, 0};
        cv::Matx33d rotation_pitch_imu = cv::Matx33d::eye();
        cv::Vec3d position_pitch_imu_m{0, 0, 0};
        cv::Matx33d rotation_pitch_muzzle = cv::Matx33d::eye();
        cv::Vec3d position_pitch_muzzle_m{0, 0, 0};
        double projectile_speed_mps = 0;
        double gravity_mps2 = 9.81;
        double air_resistance_coefficient_per_m = 0.003;
    };

    struct AimSolution {
        cv::Vec3d position_pitch_m;
        cv::Vec2d observation_yaw_pitch_rad;
        std::optional<cv::Vec2d> ballistic_yaw_pitch_reference_rad;
        std::optional<double> flight_time_s;
    };

    // 输入位置在图像时刻的相机机体坐标系，X 前 Y 左 Z 上
    // 观测角在枪口轴系表达，弹道角在 IMU 姿态参考系表达，均为左转和抬头为正
    class AimSolver {
    public:
        explicit AimSolver(AimSolverConfig config);

        TrackerFrameTransform tracker_transform(const cv::Matx33d &rotation_reference_imu) const;

        std::optional<AimSolution> solve(
            const cv::Vec3d &position_camera_m,
            const std::optional<cv::Matx33d> &rotation_reference_imu) const;

    private:
        AimSolverConfig config_;
    };
} // namespace auto_aim

#pragma once

#include <optional>

#include <opencv2/core.hpp>

#include "tracker/tracker.hpp"
#include "tracker/vehicle_model.hpp"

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
        double delay_time_s = 0;
        double yaw_offset_rad = 0;
        double pitch_offset_rad = 0;
    };

    struct AimSolution {
        cv::Vec3d position_pitch_m;
        cv::Vec2d observation_yaw_pitch_rad;
        std::optional<cv::Vec3d> predicted_position_pitch_m;
        std::optional<cv::Vec2d> lead_yaw_pitch_muzzle_rad;
        std::optional<double> prediction_horizon_s;
        std::optional<cv::Vec2d> ballistic_yaw_pitch_reference_rad;
        std::optional<double> flight_time_s;
        std::optional<double> ballistic_pitch_offset_rad;
        // 参考时刻枪口在参考系中的 yaw/pitch 姿态及补偿后的相对云台误差角，单位 rad
        std::optional<cv::Vec2d> reference_yaw_pitch_rad;
        std::optional<cv::Vec2d> gimbal_delta_yaw_pitch_rad;
        // 预测时刻选中的整车板号 与当前观测板可能不同
        std::optional<std::size_t> predicted_armor_number;
        // 命中时刻所选板位置的协方差 与 predicted_position_pitch_m 同属 pitch 系 单位平方米
        // 仅包含运动状态不确定度 不包含固定几何 外参及弹道参数误差
        std::optional<cv::Matx33d> predicted_covariance;
    };

    // 输入位置在图像时刻的相机机体坐标系，X 前 Y 左 Z 上
    // 速度在图像时刻的相机机体轴表达，假定预测窗口内目标相对相机原点匀速
    // 观测角和提前角在枪口轴系表达 弹道角在重力对齐参考系表达
    class AimSolver {
    public:
        explicit AimSolver(AimSolverConfig config);

        // 将 IMU 姿态仅用于构造可选的运动补偿变换
        TrackerFrameTransform tracker_transform(const cv::Matx33d &rotation_reference_imu) const;

        // 未传入姿态的独立测试视 pitch 与重力参考系重合
        std::optional<AimSolution> solve(
            const cv::Vec3d &position_camera_m,
            const cv::Vec3d &velocity_camera_mps = {0, 0, 0},
            double image_age_s = 0,
            const cv::Matx33d &rotation_reference_pitch = cv::Matx33d::eye()) const;

        // 当前观测角来自所选装甲板位置 缺观测时使用整车模型当前板位
        // 提前角与弹道角来自整车状态预测到命中时刻后朝向枪口的板位
        std::optional<AimSolution> solve_vehicle(
            const std::optional<cv::Vec3d> &observed_position_camera_m,
            const VehicleTrack &vehicle, const TrackerFrameTransform &transform,
            double image_age_s) const;

    private:
        AimSolverConfig config_;
    };
} // namespace auto_aim

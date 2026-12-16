#pragma once
#include "detector/detector.hpp"
#include "solver/pose_solver.hpp"
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>
#include <opencv2/core.hpp>

namespace auto_aim {
    struct DebugModelArmor {
        cv::Vec3d center_camera_m;
        cv::Vec3d side_camera;
        cv::Vec3d up_camera;
        std::size_t number = 0;
        ArmorType type = ArmorType::small;
        bool selected = false;
    };

    struct DebugMotion {
        cv::Vec3d center_camera_m;
        cv::Vec3d velocity_camera_mps;
    };

    // 整车 IMM 当前主导模型 名称为 CV 或 CA 与对应概率
    struct DebugImmMode {
        std::string name;
        double probability = 0;
    };

    // 火控当前判定状态与误差信息
    struct DebugFireControl {
        bool enabled = false;
        bool permitted = false;
        std::string reason = "N/A";
        std::size_t missed_frames = 0;
        std::optional<double> tolerance_rad;
        std::optional<cv::Vec2d> error_yaw_pitch_rad;
    };

    struct DebugSnapshot {
        bool camera_connected = false, stale = true;
        std::optional<bool> imu_available, extrinsics_available;
        std::string processing_state = "NO DATA", current_error, last_error;
        std::optional<double> camera_fps, processing_fps, debug_fps, processing_ms, image_age_ms;
        std::optional<double> detect_ms, pose_ms, track_and_aim_ms;
        std::uint64_t replaced_frames = 0, failed_frames = 0, read_timeouts = 0;
        std::uint64_t reconnects = 0, encode_failures = 0;
        std::string image_timestamp = "N/A";
        std::optional<std::uint64_t> selected_track_id;
        std::optional<bool> selected_observed;
        std::optional<cv::Vec2d> observed_yaw_pitch_rad;
        std::vector<DebugModelArmor> model_armors;
        std::optional<DebugModelArmor> predicted_armor;
        std::optional<double> prediction_horizon_s;
        std::optional<double> model_radius_forward_m, model_radius_lateral_m;
        std::optional<double> model_yaw_rate_radps;
        std::optional<DebugImmMode> imm_mode;
        // 当前选中装甲板中心及瞬时速度 均为图像时刻相机机体系
        std::optional<DebugMotion> selected_motion;
        std::optional<DebugFireControl> fire_control;
    };

    // 输入为图像时刻的相机机体系位置 X 前 Y 左 Z 上
    // 返回相对相机正前方的 yaw 和 pitch，正值分别向左和向上，单位 rad
    std::optional<cv::Vec2d> observation_angles_camera(const cv::Vec3d &position_camera_m);

    struct DebugRendererConfig {
        int image_width = 960, panel_width = 320;
        bool show_status = true, show_performance = true;
        bool show_diagnostics = true;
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
} // namespace auto_aim

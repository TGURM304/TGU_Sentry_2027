#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <array>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "tracker/tracker.hpp"

namespace auto_aim {
    struct VehicleObservation;

    // 参考系 X 前 Y 左 Z 上
    // 参考系姿态由图像时刻的 IMU 四元数确定 云台转动通过 IMU 姿态与相机外参组合抵消
    // IMU 安装在 pitch 轴上 其自身姿态变化不会改变参考系朝向
    // 参考系原点取图像时刻本车 IMU 位置 随本车平移 因此速度是本车观测到的相对速度
    // 车辆默认四板共面 每块板固定倾斜 15 度 由整车中心 速度 yaw 和 yaw 角速度生成
    struct VehicleState {
        cv::Vec3d center_m{0, 0, 0};
        cv::Vec3d velocity_mps{0, 0, 0};
        double yaw_rad = 0;
        double pitch_rad = 0;
        double roll_rad = 0;
        double yaw_rate_radps = 0;
        // 前后板和左右板分别到整车中心的距离 从配置初值开始由多板观测在线估计
        double radius_forward_m = 0.2;
        double radius_lateral_m = 0.2;
        // 左右两组板相对前后两组板的高度差 单组板观测无法修正
        double height_offset_m = 0;
        std::size_t armor_count = 4;
        TrackerClock::time_point sampled_at{};
    };

    struct VehicleImmUkfConfig {
        double mode_transition_probability = 0.03;
        double translational_acceleration_noise_mps2 = 2.0;
        double angular_acceleration_noise_radps2 = 5.0;
        double position_measurement_sigma_m = 0.04;
        double attitude_measurement_sigma_rad = 0.12;
        // 底盘倾角随机游走强度 决定倾角跟随板面姿态的响应速度 过小会停在初值
        // 单板姿态在斜视和侧视时噪声很大 取秒级时间常数 只跟持续倾斜
        double attitude_random_walk_radps = 0.02;
        // 前后左右半径和高度差的随机游走强度 保证实车尺寸变化仍能被观测修正
        double geometry_random_walk_mps = 0.01;
        // 板面法向与视线夹角余弦的下限 侧视时倾角观测噪声按该值放大
        double min_attitude_alignment = 0.3;
        double max_velocity_mps = 8.0;
        double max_angular_rate_radps = 12.0;
    };

    class VehicleImmUkf {
    public:
        static constexpr std::size_t kModeCount = 4;
        static constexpr std::size_t kStateDimension = 17;

        using StateVector = cv::Vec<double, kStateDimension>;
        using StateMatrix = cv::Matx<double, kStateDimension, kStateDimension>;

        struct ModeProbability {
            double translation_acceleration;
            double angular_acceleration;
            double probability;
        };

        void initialize(const VehicleState &state,
                        const VehicleImmUkfConfig &config = {});
        void set_config(const VehicleImmUkfConfig &config);
        bool initialized() const;
        void predict_to(TrackerClock::time_point sampled_at);
        void update(const std::vector<VehicleObservation> &observations,
                    const std::vector<struct VehicleAssociation> &associations);
        VehicleState estimate() const;
        VehicleState predict(TrackerClock::time_point sampled_at) const;
        std::array<ModeProbability, kModeCount> mode_probabilities() const;
        // 概率最高的模型序号 供调试界面显示当前整车使用的运动模型
        std::size_t dominant_mode() const;

    private:
        struct Mode {
            StateVector mean{};
            StateMatrix covariance = StateMatrix::eye();
            double probability = 0;
        };

        std::array<Mode, kModeCount> modes_{};
        VehicleImmUkfConfig config_{};
        TrackerClock::time_point sampled_at_{};
        bool initialized_ = false;
    };

    // IMM 模型名称 序号 0 到 3 对应 CV-CW CA-CW CV-CA CA-CA
    // 前段表示平移是否使用加速度 后段表示 yaw 是否使用角加速度
    std::string vehicle_imm_mode_name(std::size_t mode);

    struct VehicleArmor {
        std::size_t number;
        cv::Vec3d position_m;
        double yaw_rad;
        cv::Matx33d rotation_reference_armor;
    };

    struct VehicleObservation {
        cv::Vec3d position_m;
        double yaw_rad;
        cv::Vec3d normal_reference;
        cv::Matx33d rotation_reference_armor;
        // PnP 重投影误差 用作观测噪声 误差越大对整车状态的修正权重越小
        double reprojection_rms_px = 0;
    };

    struct VehicleAssociation {
        std::size_t observation_index;
        std::size_t armor_number;
        bool center_update_accepted = true;
        double center_residual_m = 0;
        double yaw_error_rad = 0;
        double normal_error_rad = 0;
    };

    struct VehicleLayout {
        std::size_t armor_count = 4;
        // 前后和左右半径共用的初始值 单板观测无法修正 双板关联后开始估计
        double initial_radius_m = 0.2;
    };

    struct VehicleTrack {
        VehicleState state;
        VehicleImmUkf filter;
        std::uint64_t selected_track_id = 0;
        std::size_t armor_number = 0;
        std::string label;
        std::string color;
        TrackerClock::time_point last_observed_at{};
        bool observed = false;
        std::size_t association_count = 0;
        std::size_t associated_armor_number = 4;
        double association_center_residual_m = 0;
        double association_yaw_error_rad = 0;
        double association_normal_error_rad = 0;
        double center_innovation_gate_m = 0;
        bool center_update_accepted = false;
    };

    double unwrap_yaw(double measured_rad, double reference_rad);
    cv::Vec3d vehicle_body_attitude(const VehicleObservation &observation,
                                    std::size_t armor_number);
    VehicleObservation vehicle_observation(const ArmorPose &armor,
                                           const TrackerFrameTransform &transform);
    VehicleArmor generate_vehicle_armor(const VehicleState &state,
                                        std::size_t armor_number);
    std::vector<VehicleArmor> generate_vehicle_armors(const VehicleState &state);
    // 每帧先预测到观测时刻并关联 再用上一帧状态和关联结果更新
    VehicleState predict_vehicle(const VehicleState &state,
                                 TrackerClock::time_point sampled_at);
    std::vector<VehicleAssociation> associate_vehicle_armors(
        const VehicleState &state, const std::vector<VehicleObservation> &observations,
        double max_distance_m, double max_yaw_difference_rad);
    // 关联成功即更新同一整车状态 关联失败只做预测
    // 选中单板轨迹更换时先用模型验证是否同一整车 只有超过 lost_timeout 无任何观测才返回空
    std::optional<VehicleTrack> track_vehicle(
        const std::optional<VehicleTrack> &previous,
        const std::optional<TrackedTarget> &selected,
        const std::vector<ArmorPose> &armors, const TrackerFrameTransform &transform,
        VehicleLayout layout, TrackerClock::time_point sampled_at,
        double max_match_distance_m, std::chrono::milliseconds lost_timeout,
        double max_velocity_mps = 8.0,
        double max_angular_rate_radps = 12.0,
        double center_innovation_margin_m = 0.08,
        VehicleImmUkfConfig imm_config = {});
    // 位置按 position_gain 修正 速度和角速度按残差时间导数修正
    // 两块以上关联板同时解算前后和左右半径以及两组板的高度差 按 radius_smoothing 缓慢融合
    // yaw 残差按最大角速度限制 避免换板或解算跳变时整车模型跳动
    VehicleState update_vehicle(const VehicleState &previous,
                                const std::vector<VehicleObservation> &observations,
                                const std::vector<VehicleAssociation> &associations,
                                TrackerClock::time_point sampled_at,
                                double position_gain = 0.7,
                                double velocity_smoothing = 0.05,
                                double radius_smoothing = 0.3,
                                double max_velocity_mps = 8.0,
                                double max_angular_rate_radps = 12.0);
} // namespace auto_aim

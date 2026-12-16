#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <deque>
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
        // 前后板和左右板分别到整车中心的距离 使用配置中的标定值
        double radius_forward_m = 0.2;
        double radius_lateral_m = 0.2;
        // 左右两组板相对前后两组板的高度差 使用配置中的标定值
        double height_offset_m = 0;
        std::size_t armor_count = 4;
        TrackerClock::time_point sampled_at{};
    };

    struct VehicleImmUkfConfig {
        double mode_transition_probability = 0.03;
        double translational_acceleration_noise_mps2 = 2.0;
        double angular_acceleration_noise_radps2 = 5.0;
        // 方位与俯仰观测标准差 单位弧度
        double angle_measurement_sigma_rad = 0.040;
        // 距离观测标准差为该系数乘距离平方 单位每米
        double range_measurement_sigma_ratio = 0.024;
        double attitude_measurement_sigma_rad = 0.12;
        // 底盘倾角随机游走强度 决定倾角跟随板面姿态的响应速度 过小会停在初值
        // 单板姿态在斜视和侧视时噪声很大 取秒级时间常数 只跟持续倾斜
        double attitude_random_walk_radps = 0.02;
        // 整车几何由标定给出 不参与滤波 首次观测定义为前后组的 0 号板
        double radius_forward_m = 0.2;
        double radius_lateral_m = 0.2;
        double height_offset_m = 0;
        int nis_window = 100;
        double nis_failure_rate = 0.4;
        double max_velocity_mps = 8.0;
        double max_angular_rate_radps = 12.0;
    };

    class VehicleImmUkf {
    public:
        static constexpr std::size_t kModeCount = 2;
        static constexpr std::size_t kStateDimension = 13;

        using StateVector = cv::Vec<double, kStateDimension>;
        using StateMatrix = cv::Matx<double, kStateDimension, kStateDimension>;

        struct ModeProbability {
            double translation_acceleration;
            double probability;
        };

        void initialize(const VehicleState &state,
                        const VehicleImmUkfConfig &config = {});
        void set_config(const VehicleImmUkfConfig &config);
        // 目标级几何更新 半径变化对四块板对称 只有高度差会移动板组质心
        // 中心按平均板位移动反向补偿 预测轮廓不因几何修正而跳动
        void set_geometry(double radius_forward_m, double radius_lateral_m,
                          double height_offset_m);
        bool initialized() const;
        void predict_to(TrackerClock::time_point sampled_at);
        void update(const std::vector<VehicleObservation> &observations,
                    const std::vector<struct VehicleAssociation> &associations);
        VehicleState estimate() const;
        // 模式加权的平移加速度 供诊断与回放检查单板屏蔽效果
        cv::Vec3d acceleration_mps2() const;
        double last_nis() const;
        // 最近一次更新中所有关联和模式的创新协方差最大条件数 无有效关联时为零
        double last_innovation_condition_number() const;
        double nis_failure_rate() const;
        bool diverged() const;
        VehicleState predict(TrackerClock::time_point sampled_at) const;
        // 指定时刻板位置在参考系中的协方差 单位平方米 包含模式间差异
        // 仅传播运动状态不确定度 不包含固定几何 外参及弹道参数误差
        std::optional<cv::Matx33d> predict_armor_covariance(
            TrackerClock::time_point sampled_at, std::size_t armor_number) const;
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
        std::deque<bool> recent_nis_failures_{};
        double last_nis_ = 0;
        double last_innovation_condition_number_ = 0;
        bool initialized_ = false;
    };

    // IMM 模型名称 序号 0 和 1 对应平移 CV 和 CA yaw 均使用匀角速度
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
        // 相对参考系原点的方位 俯仰和距离
        double bearing_yaw_rad = 0;
        double bearing_pitch_rad = 0;
        double distance_m = 0;
        // 板面法向与视线的夹角余弦绝对值 越大越正视
        double alignment = 0;
    };

    struct VehicleAssociation {
        std::size_t observation_index;
        std::size_t armor_number;
        double center_residual_m = 0;
        double yaw_error_rad = 0;
        double normal_error_rad = 0;
    };

    struct VehicleLayout {
        std::size_t armor_count = 4;
    };

    // 目标级几何 按目标在线估计 换目标或重建轨迹时回到配置先验
    // 三个量只由关联板之间的相对位置约束 与整车中心无关
    struct VehicleGeometry {
        // 前后半径 左右半径 左右组高度差
        cv::Vec3d parameters{0.2, 0.2, 0.0};
        // 递推最小二乘的信息矩阵与信息向量
        cv::Matx33d information = cv::Matx33d::eye();
        cv::Vec3d information_vector{0, 0, 0};
        std::size_t sample_count = 0;
        int consecutive_rejects = 0;

        // 以配置值为先验重建估计器
        void reset(double radius_forward_m, double radius_lateral_m,
                   double height_offset_m);
    };

    struct VehicleTrack {
        VehicleState state;
        VehicleImmUkf filter;
        VehicleGeometry geometry;
        // 以首块装甲板轨迹 ID 初始化 同一整车换板时保持不变
        std::uint64_t vehicle_id = 0;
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
    // 用同一帧关联板之间的相对位置估计目标几何
    // 相对位置与整车中心无关 运动状态误差不进入几何方程
    // 接受估计或连续拒绝后回退先验时返回 true 调用方需同步滤波器几何
    // 没有可解板对或仅拒绝当前观测时保持原估计并返回 false
    bool accumulate_geometry(const std::vector<VehicleObservation> &observations,
                             const std::vector<VehicleAssociation> &associations,
                             const VehicleState &state,
                             const VehicleImmUkfConfig &config,
                             VehicleGeometry &geometry);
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
        VehicleImmUkfConfig imm_config = {});
} // namespace auto_aim

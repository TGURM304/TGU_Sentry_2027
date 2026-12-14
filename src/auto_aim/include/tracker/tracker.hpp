#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
#include <vector>

#include "solver/pose_solver.hpp"

namespace auto_aim {
    using TrackerClock = std::chrono::steady_clock;

    enum class TrackState : std::uint8_t { detecting = 0, tracking = 1, temporarily_lost = 2 };

    struct TrackerConfig {
        double max_match_distance_m = 0.4;
        std::chrono::milliseconds confirmation_duration{30};
        std::chrono::milliseconds lost_timeout{150};
        double position_gain = 0.7;
        double velocity_smoothing = 0.05;
        double radius_smoothing = 0.3;
        double center_innovation_margin_m = 0.08;
        double switch_margin_m = 0.4;
        std::chrono::milliseconds switch_hold{80};
        double max_angular_rate_radps = 12.0;
        double max_velocity_mps = 8.0;
        double switch_margin_rad = 0.08;
    };

    // 以 IMU 为原点做姿态稳定，原点仍随机器人平移
    // 相机到 IMU 的外参及 IMU 姿态须对应当前图像的采集时刻
    struct TrackerFrameTransform {
        cv::Matx33d rotation_reference_imu = cv::Matx33d::eye();
        cv::Matx33d rotation_imu_camera = cv::Matx33d::eye();
        cv::Vec3d position_imu_camera_m{0, 0, 0};
    };

    struct TrackedTarget {
        std::uint64_t track_id = 0;
        TrackState state = TrackState::detecting;
        ArmorPose last_armor;
        cv::Vec3d filtered_position_camera_m{0, 0, 0};
        cv::Vec3d velocity_camera_mps{0, 0, 0};
        TrackerClock::time_point last_observed_at{};
        bool observed = false;
    };

    struct TrackerResult {
        std::vector<TrackedTarget> targets;
        std::vector<ArmorPose> observed_armors;
        std::optional<std::uint64_t> selected_track_id;
    };

    // 输入位姿采用相机机体坐标系 X 前 Y 左 Z 上，时间使用相机帧的单调采集时刻
    // 同一实例由图像处理线程串行调用，断线时调用 reset，连接代次或时间戳倒退时自动丢弃旧轨迹
    class Tracker {
    public:
        explicit Tracker(TrackerConfig config = {});

        TrackerResult update(const std::vector<ArmorPose> &armors,
                             TrackerClock::time_point captured_at, std::uint64_t connection_id,
                             const TrackerFrameTransform &transform = {});

        void reset();

        void rebase(const TrackerFrameTransform &previous, const TrackerFrameTransform &current);

    private:
        struct Track {
            TrackedTarget target;
            cv::Matx33d rotation_reference_armor = cv::Matx33d::eye();
            bool has_rotation_reference_armor = false;
            TrackerClock::time_point first_observed_at{};
            TrackerClock::time_point last_updated_at{};
            cv::Vec3d position_reference_m{0, 0, 0};
            cv::Vec3d velocity_reference_mps{0, 0, 0};
            bool matched = false;
            std::optional<std::size_t> matched_armor_index;
        };

        TrackerConfig config_;
        std::vector<Track> tracks_;
        std::optional<std::uint64_t> selected_track_id_;
        std::optional<std::uint64_t> connection_id_;
        std::optional<std::uint64_t> pending_switch_id_;
        TrackerClock::time_point pending_switch_at_{};
        std::optional<TrackerClock::time_point> last_frame_at_;
        std::uint64_t next_track_id_ = 1;
    };
} // namespace auto_aim

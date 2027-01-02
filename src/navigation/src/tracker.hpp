#pragma once

#include <Eigen/Core>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace navigation {
enum class TrackingState {
    IDLE,
    TRACKING,
    RECOVERING,
    ARRIVED,
    BLOCKED,
};

const char *tracking_state_name(TrackingState state);

// 局部占据栅格视图，供前瞻避障与后续 MPPI 采样代价评估复用
struct LocalCostmap {
    double origin_x = 0.0;
    double origin_y = 0.0;
    double resolution = 0.05;
    int width = 0;
    int height = 0;
    int occupied_threshold = 50;
    const std::vector<std::int8_t> *data = nullptr;

    bool valid() const {
        return data != nullptr && width > 0 && height > 0 && resolution > 0.0 &&
               static_cast<std::size_t>(width) * static_cast<std::size_t>(height) == data->size();
    }

    bool is_occupied_cell(int gx, int gy) const {
        if (gx < 0 || gy < 0 || gx >= width || gy >= height) return false;
        const int value = (*data)[static_cast<std::size_t>(gy) * static_cast<std::size_t>(width) +
                                  static_cast<std::size_t>(gx)];
        return value >= occupied_threshold;
    }
};

struct TrackerConfig {
    double max_speed = 1.5;
    double recovery_max_speed = 0.6;
    double min_speed = 0.08;
    double max_accel = 2.0;
    double max_decel = 2.5;
    double lookahead_min_m = 0.35;
    double lookahead_max_m = 1.0;
    double lookahead_gain = 0.4;
    double goal_tolerance_m = 0.10;
    double goal_hysteresis_m = 0.18;
    double goal_approach_kp = 3.0;
    double curvature_slowdown_angle_rad = 0.7853981633974483;
    double min_corner_speed_ratio = 0.35;
    double max_path_deviation_m = 1.5;
    bool local_obstacle_check = true;
    double obstacle_check_distance_m = 0.6;
    double collision_radius_m = 0.05;
    int occupied_threshold = 50;
};

void validate_tracker_config(const TrackerConfig &config);

// 单周期跟踪输入，坐标系与字段同时满足纯跟踪与后续 MPPI 接入
struct TrackingInput {
    Eigen::Vector2d position = Eigen::Vector2d::Zero();
    double yaw = 0.0;
    Eigen::Vector2d velocity_map = Eigen::Vector2d::Zero();
    bool has_odometry_velocity = false;
    std::vector<Eigen::Vector2d> path;
    bool recovering = false;
    const LocalCostmap *local_map = nullptr;
    double dt = 0.02;
};

struct TrackingOutput {
    Eigen::Vector2d velocity_map = Eigen::Vector2d::Zero();
    Eigen::Vector2d velocity_base = Eigen::Vector2d::Zero();
    TrackingState state = TrackingState::IDLE;
    Eigen::Vector2d target_point = Eigen::Vector2d::Zero();
    bool has_target_point = false;
    std::vector<Eigen::Vector2d> predicted_trajectory;
    double distance_to_goal = 0.0;
    double cross_track_error = 0.0;
};

// 路径跟踪器抽象接口，后期新增 MPPI 仅需实现该接口并在工厂注册
class PathTracker {
public:
    virtual ~PathTracker() = default;

    virtual void reset() = 0;
    virtual TrackingOutput compute(const TrackingInput &input) = 0;
};

std::unique_ptr<PathTracker> create_tracker(const std::string &type, const TrackerConfig &config);
}  // namespace navigation

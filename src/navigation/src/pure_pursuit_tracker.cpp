#include "pure_pursuit_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace navigation {
namespace {
constexpr double kEpsilon = 1e-6;
constexpr int kPreviewSteps = 5;

bool finite_vec(const Eigen::Vector2d &v) {
    return std::isfinite(v.x()) && std::isfinite(v.y());
}

Eigen::Vector2d map_to_base(const Eigen::Vector2d &velocity_map, double yaw) {
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    return {
        c * velocity_map.x() + s * velocity_map.y(),
        -s * velocity_map.x() + c * velocity_map.y(),
    };
}

struct ClosestProjection {
    std::size_t segment_index = 0;
    double segment_t = 0.0;
    Eigen::Vector2d point = Eigen::Vector2d::Zero();
    double distance = 0.0;
    double remaining_length = 0.0;
};

ClosestProjection project_onto_path(const std::vector<Eigen::Vector2d> &path,
                                    const Eigen::Vector2d &position) {
    ClosestProjection best;
    if (path.size() == 1) {
        best.point = path.front();
        best.distance = (position - path.front()).norm();
        best.remaining_length = best.distance;
        return best;
    }

    double best_dist_sq = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        const Eigen::Vector2d ab = path[i + 1] - path[i];
        const double ab_len_sq = ab.squaredNorm();
        double t = 0.0;
        if (ab_len_sq > kEpsilon * kEpsilon) {
            t = std::clamp((position - path[i]).dot(ab) / ab_len_sq, 0.0, 1.0);
        }
        const Eigen::Vector2d proj = path[i] + t * ab;
        const double dist_sq = (position - proj).squaredNorm();
        if (dist_sq < best_dist_sq) {
            best_dist_sq = dist_sq;
            best.segment_index = i;
            best.segment_t = t;
            best.point = proj;
        }
    }
    best.distance = std::sqrt(best_dist_sq);

    double rem = (path[best.segment_index + 1] - best.point).norm();
    for (std::size_t i = best.segment_index + 1; i + 1 < path.size(); ++i) {
        rem += (path[i + 1] - path[i]).norm();
    }
    best.remaining_length = rem;
    return best;
}

Eigen::Vector2d sample_lookahead(const std::vector<Eigen::Vector2d> &path,
                                 const ClosestProjection &proj, double lookahead) {
    if (path.size() == 1) return path.front();

    double accumulated = 0.0;
    Eigen::Vector2d current = proj.point;
    for (std::size_t i = proj.segment_index; i + 1 < path.size(); ++i) {
        const Eigen::Vector2d next = path[i + 1];
        const Eigen::Vector2d seg = next - current;
        const double seg_len = seg.norm();
        if (accumulated + seg_len >= lookahead && seg_len > kEpsilon) {
            const double ratio = (lookahead - accumulated) / seg_len;
            return current + ratio * seg;
        }
        accumulated += seg_len;
        current = next;
    }
    return path.back();
}

double max_upcoming_bend_angle(const std::vector<Eigen::Vector2d> &path,
                               const ClosestProjection &proj,
                               const Eigen::Vector2d &travel_dir,
                               double horizon_m) {
    if (path.size() < 2) return 0.0;

    double max_angle = 0.0;
    double accumulated = 0.0;
    Eigen::Vector2d current = proj.point;
    for (std::size_t i = proj.segment_index; i + 1 < path.size(); ++i) {
        const Eigen::Vector2d next = path[i + 1];
        const Eigen::Vector2d seg = next - current;
        const double seg_len = seg.norm();
        if (seg_len > 1e-4) {
            const Eigen::Vector2d seg_dir = seg / seg_len;
            const double cos_val = std::clamp(travel_dir.dot(seg_dir), -1.0, 1.0);
            max_angle = std::max(max_angle, std::acos(cos_val));
        }
        accumulated += seg_len;
        if (accumulated >= horizon_m) break;
        current = next;
    }
    return max_angle;
}
}  // namespace

const char *tracking_state_name(TrackingState state) {
    switch (state) {
        case TrackingState::IDLE: return "idle";
        case TrackingState::TRACKING: return "tracking";
        case TrackingState::RECOVERING: return "recovering";
        case TrackingState::ARRIVED: return "arrived";
        case TrackingState::BLOCKED: return "blocked";
    }
    return "idle";
}

void validate_tracker_config(const TrackerConfig &config) {
    const bool ok =
        std::isfinite(config.max_speed) && config.max_speed > 0.0 &&
        std::isfinite(config.recovery_max_speed) && config.recovery_max_speed > 0.0 &&
        std::isfinite(config.min_speed) && config.min_speed >= 0.0 &&
        config.min_speed <= config.max_speed &&
        std::isfinite(config.max_accel) && config.max_accel > 0.0 &&
        std::isfinite(config.max_decel) && config.max_decel > 0.0 &&
        std::isfinite(config.lookahead_min_m) && config.lookahead_min_m > 0.0 &&
        std::isfinite(config.lookahead_max_m) && config.lookahead_max_m >= config.lookahead_min_m &&
        std::isfinite(config.lookahead_gain) && config.lookahead_gain >= 0.0 &&
        std::isfinite(config.goal_tolerance_m) && config.goal_tolerance_m > 0.0 &&
        std::isfinite(config.goal_hysteresis_m) && config.goal_hysteresis_m >= config.goal_tolerance_m &&
        std::isfinite(config.goal_approach_kp) && config.goal_approach_kp > 0.0 &&
        std::isfinite(config.curvature_slowdown_angle_rad) &&
        config.curvature_slowdown_angle_rad > 0.0 &&
        std::isfinite(config.min_corner_speed_ratio) &&
        config.min_corner_speed_ratio > 0.0 && config.min_corner_speed_ratio <= 1.0 &&
        std::isfinite(config.max_path_deviation_m) && config.max_path_deviation_m >= 0.0 &&
        std::isfinite(config.obstacle_check_distance_m) && config.obstacle_check_distance_m > 0.0 &&
        std::isfinite(config.collision_radius_m) && config.collision_radius_m >= 0.0 &&
        config.occupied_threshold >= 1 && config.occupied_threshold <= 100;
    if (!ok) throw std::invalid_argument("路径跟踪器参数无效");
}

PurePursuitTracker::PurePursuitTracker(TrackerConfig config) : config_(config) {
    validate_tracker_config(config_);
}

void PurePursuitTracker::reset() {
    prev_velocity_map_.setZero();
    last_goal_.setZero();
    has_last_goal_ = false;
    arrived_ = false;
}

bool PurePursuitTracker::forward_path_blocked(const Eigen::Vector2d &position,
                                              const Eigen::Vector2d &direction,
                                              double check_distance,
                                              const LocalCostmap &local_map) const {
    if (!local_map.valid() || check_distance <= kEpsilon) return false;

    const double res = local_map.resolution;
    const double step = std::max(0.02, 0.5 * res);
    const int radius_cells = static_cast<int>(std::ceil(config_.collision_radius_m / res));
    const double radius_sq = config_.collision_radius_m * config_.collision_radius_m;

    for (double s = step; s <= check_distance + 1e-9; s += step) {
        const Eigen::Vector2d probe = position + std::min(s, check_distance) * direction;
        const int cx = static_cast<int>(std::floor((probe.x() - local_map.origin_x) / res));
        const int cy = static_cast<int>(std::floor((probe.y() - local_map.origin_y) / res));
        for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
            for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
                const int gx = cx + dx;
                const int gy = cy + dy;
                if (!local_map.is_occupied_cell(gx, gy)) continue;
                const Eigen::Vector2d cell_center(
                    local_map.origin_x + (static_cast<double>(gx) + 0.5) * res,
                    local_map.origin_y + (static_cast<double>(gy) + 0.5) * res);
                if ((cell_center - probe).squaredNorm() > radius_sq + kEpsilon) continue;
                // 仅拦截位于前进方向前方的障碍，避免离开障碍边缘时误死锁
                if ((cell_center - position).dot(direction) > 0.0) return true;
            }
        }
    }
    return false;
}

TrackingOutput PurePursuitTracker::compute(const TrackingInput &input) {
    TrackingOutput output;
    if (!finite_vec(input.position) || !std::isfinite(input.yaw) ||
        !std::isfinite(input.dt) || input.dt <= 0.0 || input.path.empty()) {
        reset();
        return output;
    }
    for (const auto &pt : input.path) {
        if (!finite_vec(pt)) {
            reset();
            return output;
        }
    }

    const Eigen::Vector2d &goal = input.path.back();
    if (!has_last_goal_ || (goal - last_goal_).norm() > config_.goal_tolerance_m * 0.5) {
        arrived_ = false;
        last_goal_ = goal;
        has_last_goal_ = true;
    }

    const ClosestProjection proj = project_onto_path(input.path, input.position);
    const double dist_to_goal = (goal - input.position).norm();
    output.distance_to_goal = dist_to_goal;
    output.cross_track_error = proj.distance;

    // 同时约束终点欧氏距离与剩余弧长，防止 U 形绕障路径误判提前到达
    const double arrival_arc_limit =
        std::max(config_.goal_hysteresis_m, config_.goal_tolerance_m * 2.5);
    if (!arrived_ && dist_to_goal <= config_.goal_tolerance_m &&
        proj.remaining_length <= arrival_arc_limit) {
        arrived_ = true;
    } else if (arrived_ && (dist_to_goal > config_.goal_hysteresis_m ||
                            proj.remaining_length > arrival_arc_limit * 1.5)) {
        arrived_ = false;
    }

    if (arrived_) {
        prev_velocity_map_.setZero();
        output.state = TrackingState::ARRIVED;
        output.target_point = goal;
        output.has_target_point = true;
        return output;
    }

    if (!input.recovering && config_.max_path_deviation_m > 0.0 &&
        proj.distance > config_.max_path_deviation_m) {
        prev_velocity_map_.setZero();
        output.state = TrackingState::BLOCKED;
        return output;
    }

    const double ref_speed = (input.has_odometry_velocity && finite_vec(input.velocity_map))
                                 ? input.velocity_map.norm()
                                 : prev_velocity_map_.norm();
    const double lookahead = std::clamp(
        config_.lookahead_min_m + config_.lookahead_gain * ref_speed,
        config_.lookahead_min_m, config_.lookahead_max_m);
    const Eigen::Vector2d target = sample_lookahead(input.path, proj, lookahead);
    output.target_point = target;
    output.has_target_point = true;

    Eigen::Vector2d delta = target - input.position;
    if (delta.norm() <= kEpsilon) delta = goal - input.position;
    const double delta_norm = delta.norm();
    if (delta_norm <= kEpsilon) {
        prev_velocity_map_.setZero();
        arrived_ = true;
        output.state = TrackingState::ARRIVED;
        return output;
    }
    const Eigen::Vector2d dir = delta / delta_norm;

    if (config_.local_obstacle_check && !input.recovering && input.local_map != nullptr) {
        const double check_dist = std::min(config_.obstacle_check_distance_m, delta_norm);
        if (forward_path_blocked(input.position, dir, check_dist, *input.local_map)) {
            prev_velocity_map_.setZero();
            output.state = TrackingState::BLOCKED;
            return output;
        }
    }

    const double speed_cap =
        input.recovering ? std::min(config_.max_speed, config_.recovery_max_speed)
                         : config_.max_speed;
    const double max_bend = max_upcoming_bend_angle(input.path, proj, dir, 1.5 * lookahead);
    const double bend_ratio = std::clamp(max_bend / config_.curvature_slowdown_angle_rad, 0.0, 1.0);
    const double corner_speed =
        speed_cap * (1.0 - bend_ratio * (1.0 - config_.min_corner_speed_ratio));

    const double brake_dist = std::max(0.0, proj.remaining_length);
    const double brake_speed = std::sqrt(2.0 * config_.max_decel * brake_dist);
    const double approach_speed = config_.goal_approach_kp * brake_dist;
    double desired_speed = std::min({speed_cap, corner_speed, brake_speed, approach_speed});
    if (proj.remaining_length > config_.goal_tolerance_m && desired_speed < config_.min_speed) {
        desired_speed = std::min(config_.min_speed, speed_cap);
    }

    const Eigen::Vector2d desired_vel = dir * desired_speed;
    Eigen::Vector2d dv = desired_vel - prev_velocity_map_;
    const bool decelerating =
        desired_vel.squaredNorm() < prev_velocity_map_.squaredNorm() ||
        desired_vel.dot(prev_velocity_map_) < 0.0;
    const double max_dv = (decelerating ? config_.max_decel : config_.max_accel) * input.dt;
    const double dv_norm = dv.norm();
    if (dv_norm > max_dv && dv_norm > kEpsilon) {
        dv *= (max_dv / dv_norm);
    }

    Eigen::Vector2d vel_map = prev_velocity_map_ + dv;
    const double vel_norm = vel_map.norm();
    if (vel_norm > speed_cap && vel_norm > kEpsilon) {
        vel_map *= (speed_cap / vel_norm);
    }
    prev_velocity_map_ = vel_map;

    output.velocity_map = vel_map;
    output.velocity_base = map_to_base(vel_map, input.yaw);
    output.state = input.recovering ? TrackingState::RECOVERING : TrackingState::TRACKING;

    output.predicted_trajectory.reserve(kPreviewSteps + 1);
    for (int i = 0; i <= kPreviewSteps; ++i) {
        const double ratio = static_cast<double>(i) / static_cast<double>(kPreviewSteps);
        output.predicted_trajectory.push_back(input.position + ratio * delta);
    }
    return output;
}

std::unique_ptr<PathTracker> create_tracker(const std::string &type, const TrackerConfig &config) {
    if (type == "pure_pursuit") {
        return std::make_unique<PurePursuitTracker>(config);
    }
    throw std::invalid_argument("不支持的跟踪器类型: " + type);
}
}  // namespace navigation

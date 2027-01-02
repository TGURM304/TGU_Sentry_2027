#pragma once

#include "tracker.hpp"

namespace navigation {
// 适配全向四舵轮底盘的前瞻路径跟踪器
class PurePursuitTracker final : public PathTracker {
public:
    explicit PurePursuitTracker(TrackerConfig config);

    void reset() override;
    TrackingOutput compute(const TrackingInput &input) override;

private:
    bool forward_path_blocked(const Eigen::Vector2d &position, const Eigen::Vector2d &direction,
                              double check_distance, const LocalCostmap &local_map) const;

    TrackerConfig config_;
    Eigen::Vector2d prev_velocity_map_ = Eigen::Vector2d::Zero();
    Eigen::Vector2d last_goal_ = Eigen::Vector2d::Zero();
    bool has_last_goal_ = false;
    bool arrived_ = false;
};
}  // namespace navigation

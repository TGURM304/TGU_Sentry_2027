#include "world_model/world_model.hpp"

#include <cmath>
#include <utility>

namespace world_model {

WorldModel::WorldModel(Sensor sensor, MapConfig local, MapConfig global)
    : filter_(sensor), local_(local, true), global_(global, false),
      min_height_(sensor.min_height), resolution_(global.resolution),
      radius_(global.size / std::sqrt(2.0)) {}

void WorldModel::pause() {
    local_.reset();
    global_.freeze();
    filter_.reset();
}

void WorldModel::reset() {
    pause();
    global_.reset();
    anchor_.reset();
}

// 短暂失效后仍以冻结前的 map 到 odom 为基准检查坐标连续性
bool WorldModel::align(const Transform &correction) {
    if (!anchor_) {
        anchor_ = correction;
        return true;
    }
    const Transform delta = correction * anchor_->inverse();
    if (delta.translation().norm() + radius_ * Eigen::AngleAxisd(delta.linear()).angle() <= resolution_)
        return true;
    reset();
    anchor_ = correction;
    return false;
}

std::optional<Observation> WorldModel::update(int64_t stamp, const Transform &pose, Points points) {
    auto frame = filter_.process(stamp, pose, std::move(points));
    if (!frame || !local_.update(*frame, min_height_)) return std::nullopt;
    global_.update(*frame, min_height_);
    return frame;
}

}  // namespace world_model

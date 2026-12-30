#include "world_model/occupancy.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace world_model {

Occupancy::Occupancy(MapConfig config, bool rolling) : config_(config), rolling_(rolling) {
    if (!(config.resolution > 0 && config.size >= config.resolution &&
          config.size / config.resolution <= 2048 && config.timeout > 0 &&
          std::isfinite(config.timeout + config.size) && config.min_hits >= 1))
        throw std::invalid_argument("障碍地图参数无效或单边超过 2048 格");
    map_.setFrameId("map");
    map_.setGeometry(grid_map::Length(config.size, config.size), config.resolution);
    cells_.resize(map_.getSize().prod());
}

void Occupancy::reset() {
    map_.clearAll();
    std::fill(cells_.begin(), cells_.end(), Cell{});
    valid_ = false;
    ++version_;
}

void Occupancy::freeze() {
    if (valid_) ++version_;
    valid_ = false;
}

std::shared_ptr<const Snapshot> Occupancy::snapshot() const {
    return std::make_shared<const Snapshot>(map_, version_, valid_);
}

void Occupancy::move(const grid_map::Position &center) {
    std::vector<grid_map::BufferRegion> regions;
    if (!map_.move(center, regions)) return;
    // GridMap 只清理图层，复用的缓冲区还需同步清理历史证据
    for (const auto &region : regions) {
        const auto &start = region.getStartIndex();
        const auto &size = region.getSize();
        for (int j = start.y(); j < start.y() + size.y(); ++j)
            std::fill_n(cells_.begin() + start.x() + j * map_.getSize().x(), size.x(), Cell{});
    }
}

bool Occupancy::update(const Observation &frame, double min_height) {
    if (rolling_) move(frame.center.head<2>());
    if (!map_.isInside(frame.origin.head<2>())) {
        freeze();
        return false;
    }

    const int side = map_.getSize().x();
    const auto &start = map_.getStartIndex();
    const grid_map::Position corner = map_.getPosition() + 0.5 * map_.getLength().matrix();
    const grid_map::Position from = (corner - frame.origin.head<2>()) / config_.resolution;
    const double z0 = frame.origin.z() - frame.floor;
    auto integrate = [&](const Point &p, bool obstacle) {
        const double z1 = p.z() - frame.floor;
        grid_map::Index to;
        if (map_.getIndex(p.head<2>(), to)) {
            auto &c = cells_[to.x() + to.y() * side];
            if (obstacle) {
                c.hit = std::max(c.hit, static_cast<float>(z1));
            } else {
                c.ground_sum += p.z();
                ++c.ground_count;
                c.clear = true;
            }
        }

        // 在未卷绕的坐标中沿光线采样，越界即停，访问时再换算为循环缓冲区下标
        const grid_map::Position delta = (frame.origin - p).head<2>() / config_.resolution;
        const int steps = std::ceil(delta.cwiseAbs().maxCoeff());
        for (int i = 1; i < steps; ++i) {
            const double t = static_cast<double>(i) / steps;
            const grid_map::Position xy = from + t * delta;
            if (xy.x() < 0 || xy.y() < 0 || xy.x() >= side || xy.y() >= side) break;
            const int row = (static_cast<int>(xy.x()) + start.x()) % side;
            const int col = (static_cast<int>(xy.y()) + start.y()) % side;
            auto &c = cells_[row + col * side];
            const double height = z0 + t * (z1 - z0);
            if (height >= -min_height && height <= std::max<double>(min_height, c.height))
                c.clear = true;
        }
    };
    for (const auto &p : frame.ground) integrate(p, false);
    for (const auto &p : frame.obstacles) integrate(p, true);
    fuse(frame.stamp, frame.floor);
    map_.setTimestamp(frame.stamp);
    valid_ = true;
    ++version_;
    return true;
}

void Occupancy::fuse(int64_t stamp, float floor) {
    auto &layer = map_.get("occupancy");
    auto &ground = map_.get("elevation");
    auto &height = map_.get("obstacle_height");
    auto &surface = map_.get("surface_z");
    for (size_t i = 0; i < cells_.size(); ++i) {
        auto &c = cells_[i];
        float &value = layer.data()[i];
        float &z = ground.data()[i];
        float &h = height.data()[i];
        float &top = surface.data()[i];
        if (c.seen && stamp - c.seen > config_.timeout * 1e9) {
            // 全局图仅丢弃过期的候选命中，稳定障碍和已观测空地保留
            c.hits = 0;
            c.seen = 0;
            if (rolling_) {
                c.height = c.odds = 0;
                value = z = h = top = NAN;
                c.estimated_ground = false;
            }
        }
        if (!c.hit && !c.clear) continue;
        c.seen = stamp;
        if (c.ground_count) {
            z = c.ground_sum / c.ground_count;
            c.ground_sum = 0;
            c.ground_count = 0;
            c.estimated_ground = false;
        }
        if (c.hit) {
            if (c.hits < config_.min_hits) ++c.hits;
            if (c.hits >= config_.min_hits || c.odds > 0) {
                c.odds = std::min(3.f, std::max(0.f, c.odds) + 1.5f);
                c.height = c.hit;
                top = floor + c.hit;
                // 被遮挡且无历史地面时才使用本帧地面估计，不改变实测顶面高度
                if (!std::isfinite(z) || c.estimated_ground) {
                    z = floor;
                    c.estimated_ground = true;
                }
            }
        } else {
            c.hits = 0;
            c.odds = std::max(-3.f, c.odds - (rolling_ ? 1.6f : 0.8f));
            if (c.odds <= 0) c.height = 0;
        }
        if (c.odds != 0) value = 1.f / (1.f + std::exp(-c.odds));
        if (c.odds > 0) {
            h = std::max(0.f, top - z);
        } else {
            if (c.estimated_ground) z = NAN;
            c.estimated_ground = false;
            h = std::isfinite(value) ? 0.f : NAN;
            // 空地只发布实测地面，射线穿过不能推断表面高度
            top = std::isfinite(value) ? z : NAN;
        }
        c.hit = 0;
        c.clear = false;
    }
}

}  // namespace world_model

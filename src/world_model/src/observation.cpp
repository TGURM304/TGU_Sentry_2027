#include "world_model/observation.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace world_model {

ObservationFilter::ObservationFilter(Sensor sensor) : sensor_(sensor) {
    if (!(sensor.range > 0 && sensor.min_height > 0 && sensor.max_height > sensor.min_height &&
          sensor.floor_timeout > 0 && std::isfinite(sensor.range + sensor.max_height + sensor.floor_timeout) &&
          (sensor.body_min.array() < sensor.body_max.array()).all()))
        throw std::invalid_argument("观测范围或车体包围盒无效");
}

// 在重力对齐的 map 系中寻找雷达下方的水平面，已有地面时只跟踪附近的峰
bool ObservationFilter::estimateFloor(int64_t stamp, const Point &origin, const Points &points) {
    // 地面跟踪超时后清空旧高度，允许坡道或 Z 轴跳变后重新初始化
    if (floor_ && stamp - floor_stamp_ > sensor_.floor_timeout * 1e9) floor_.reset();
    constexpr double bin = 0.02;
    std::array<int, 110> counts{};
    int candidates = 0;
    for (const auto &p : points) {
        const double depth = origin.z() - p.z();
        if (depth < 0.15 || depth >= bin * counts.size() ||
            (floor_ && std::abs(p.z() - *floor_) > 0.06)) continue;
        ++counts[static_cast<size_t>(depth / bin)];
        ++candidates;
    }
    int peak = 0, support = 0;
    for (int i = 1; i + 1 < static_cast<int>(counts.size()); ++i) {
        const int n = counts[i - 1] + counts[i] + counts[i + 1];
        if (n > support) {
            peak = i;
            support = n;
        }
    }
    // 初次建图只统计雷达下方的候选回波，中央三格的支持数应超过两侧各三格之和
    if (!floor_) {
        int neighbors = 0;
        for (int offset = 2; offset <= 4; ++offset) {
            if (peak >= offset) neighbors += counts[peak - offset];
            if (peak + offset < static_cast<int>(counts.size())) neighbors += counts[peak + offset];
        }
        if (support < 0.05 * candidates || support <= neighbors) return false;
    }
    if (support >= 30) {
        const double height = origin.z() - (peak + 0.5) * bin;
        double sum = 0;
        int n = 0;
        Eigen::Vector2d center = Eigen::Vector2d::Zero();
        Eigen::Matrix2d spread = Eigen::Matrix2d::Zero();
        for (const auto &p : points) {
            if (std::abs(p.z() - height) > 1.5 * bin) continue;
            center += p.head<2>();
            spread.noalias() += p.head<2>() * p.head<2>().transpose();
            sum += p.z();
            ++n;
        }
        // 水平切过墙面也会形成高度峰，要求候选地面沿两个主方向均有足够跨度
        if (n >= 30) {
            center /= n;
            spread = spread / n - center * center.transpose();
            spread.diagonal().array() -= 0.1 * 0.1;
            if (spread.trace() > 0 && spread.determinant() > 0) {
                floor_ = floor_ ? *floor_ * 0.9 + 0.1 * sum / n : sum / n;
                floor_stamp_ = stamp;
            }
        }
    }
    return floor_ && stamp - floor_stamp_ <= sensor_.floor_timeout * 1e9;
}

std::optional<Observation> ObservationFilter::process(int64_t stamp, const Transform &pose, Points points) {
    const Point origin = pose * sensor_.lidar_origin;
    const Point center = pose * sensor_.base_from_imu.inverse().translation();
    size_t count = 0;
    for (const auto &imu : points) {
        if (!imu.allFinite()) continue;
        const Point body = sensor_.base_from_imu * imu;
        if ((body.array() >= sensor_.body_min.array()).all() &&
            (body.array() <= sensor_.body_max.array()).all()) continue;
        const Point p = pose * imu;
        if ((p - origin).head<2>().squaredNorm() <= sensor_.range * sensor_.range)
            points[count++] = p;
    }
    points.resize(count);
    if (points.empty() || !estimateFloor(stamp, origin, points)) return std::nullopt;

    Observation frame{stamp, origin, center, *floor_, {}, {}};
    for (const auto &p : points) {
        const double h = p.z() - *floor_;
        if (h < -sensor_.min_height || h > sensor_.max_height) continue;
        (h < sensor_.min_height ? frame.ground : frame.obstacles).push_back(p);
    }
    if (frame.ground.empty() && frame.obstacles.empty()) return std::nullopt;
    return frame;
}

}  // namespace world_model

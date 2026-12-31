#pragma once

#include "planner.hpp"

#include <Eigen/Core>
#include <cmath>
#include <limits>

namespace navigation {
using XY = Eigen::Vector2d;
using Field = Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
constexpr double blocked = std::numeric_limits<double>::infinity();

// 坐标单位为栅格，过顶点时同时检查两侧，调用方保证端点在图内
template<class Visit>
bool trace(const XY &a, const XY &b, Visit visit) {
    int x = int(a.x()), y = int(a.y());
    const XY d = b - a;
    const int sx = d.x() > 0 ? 1 : -1, sy = d.y() > 0 ? 1 : -1;
    double t = 0;
    while (true) {
        const double tx = x == int(b.x()) ? blocked : (x + (sx > 0) - a.x()) / d.x();
        const double ty = y == int(b.y()) ? blocked : (y + (sy > 0) - a.y()) / d.y();
        const double next = std::min({tx, ty, 1.0});
        if (!visit(x, y, next - t)) return false;
        if (tx == blocked && ty == blocked) return true;
        if (std::abs(tx - ty) < 1e-10 &&
            (!visit(x + sx, y, 0) || !visit(x, y + sy, 0))) return false;
        if (tx <= ty) x += sx;
        if (ty <= tx) y += sy;
        t = next;
    }
}

// 叠加实时障碍，返回局部图是否在起点碰撞圆内观测到障碍
bool addLocalObstacles(Grid &grid, const Grid &local, const Point &start, const MapOptions &opt);
bool recover(const Grid &grid, const Field &cost, const Field &distance,
             const MapOptions &options, XY &start, XY &goal, const XY *preferred);
}  // namespace navigation

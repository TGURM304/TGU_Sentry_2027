// 摘自 T-DT-Algorithm-2026/tdt-nav-kit b85e90d，作者 SnifferCaptain，MIT 许可见包根目录
#include "sfc_square.hpp"
#include <algorithm>
#include <cmath>

// 沿用 _getBoundSquare2 的方形扩张，单侧受阻时向另一侧补齐，逐格检查补齐边及角点
SfcSquare::PointPair SfcSquare::getBound(float x, float y, float maxRange) const {
    int left = std::floor(x / mapping), top = std::floor(y / mapping);
    if (left < 0 || top < 0 || left >= map.cols() || top >= map.rows() || !map(top, left))
        return {x, y, x, y};
    int right = left, bottom = top;
    const int steps = int(std::round(maxRange / mapping)) / 2;
    for (int a = 1; a < steps; ++a) {
        auto row = [&](int i) {
            return i >= 0 && i < map.rows() && map.block(i, left, 1, right-left+1).all();
        };
        auto col = [&](int i) {
            return i >= 0 && i < map.cols() && map.block(top, i, bottom-top+1, 1).all();
        };
        for (int side : {-1, 1}) {
            if (side < 0 && row(top - 1)) --top;
            else if (row(bottom + 1)) ++bottom;
            else if (row(top - 1)) --top;
            else break;
        }
        for (int side : {-1, 1}) {
            if (side < 0 && col(left - 1)) --left;
            else if (col(right + 1)) ++right;
            else if (col(left - 1)) --left;
            else break;
        }
        if (right - left < 2*a || bottom - top < 2*a) break;
    }
    return {(left + 0.5f)*mapping, (top + 0.5f)*mapping,
            (right + 0.5f)*mapping, (bottom + 0.5f)*mapping};
}

SfcSquare::PointPair SfcSquare::shrink(PointPair bound, float shrink, const Eigen::Vector2f &point) {
    for (int i = 0; i < 2; ++i) {
        const float d = std::min(shrink, (bound[i+2] - bound[i]) * 0.5f);
        bound[i] = std::min(bound[i] + d, point[i]);
        bound[i+2] = std::max(bound[i+2] - d, point[i]);
    }
    return bound;
}

std::vector<SfcSquare::PointPair> SfcSquare::getCorridor(
    const std::vector<Eigen::Vector2f> &path, float range, float margin) const {
    std::vector<PointPair> result;
    for (size_t i = 0; i < path.size(); ++i) {
        const auto &p = path[i];
        if (i == 0 || i + 1 == path.size()) result.push_back({p.x(), p.y(), p.x(), p.y()});
        else result.push_back(shrink(getBound(p.x(), p.y(), range), margin, p));
    }
    return result;
}

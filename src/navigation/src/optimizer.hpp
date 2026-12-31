#pragma once

#include <Eigen/Core>
#include <array>
#include <vector>

namespace navigation {
using XY = Eigen::Vector2d;
using Field = Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
using Route = std::vector<XY>;

struct OptimizerOptions {
    bool enabled = false;
    double speed = 3, acceleration = 2, dt = 0.03, range = 0.6, shrink = 0.05;
    double max_cost_ratio = 1.10, budget_ms = 20;
    int iterations = 4;
};

struct Curve {
    Route knots, points;  // 栅格坐标，不含脱困段
    std::vector<std::array<float, 4>> boxes;  // 相对地图原点的米制坐标
    float resolution = 0;

    bool reusable(const Route &route, const Field &cost, float res) const;
};

Curve optimize(const Route &route, const Field &cost, float res, const OptimizerOptions &opt);
}  // namespace navigation

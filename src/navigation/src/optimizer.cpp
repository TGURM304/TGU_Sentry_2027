#include "optimizer.hpp"
#include "tdt/minimum_snap.hpp"

#include <chrono>
#include <cmath>

namespace navigation {
bool Curve::reusable(const Route &route, const Field &cost, float res) const {
    if (points.empty() || resolution != res || knots.size() != route.size()) return false;
    // 起点轻微抖动时只重接首段，其余控制点必须相同
    if ((knots.front() - route.front()).norm() > 0.5) return false;
    for (size_t i = 1; i < route.size(); ++i)
        if (!knots[i].isApprox(route[i])) return false;
    for (const auto &b : boxes) {
        int x = int(b[0] / res), y = int(b[1] / res);
        int u = int(b[2] / res), v = int(b[3] / res);
        if (x < 0 || y < 0 || u >= cost.cols() || v >= cost.rows() ||
            !cost.block(y, x, v-y+1, u-x+1).allFinite()) return false;
    }
    return true;
}

Curve optimize(const Route &route, const Field &cost, float res, const OptimizerOptions &opt) {
    using Clock = std::chrono::steady_clock;
    const auto begin = Clock::now();
    auto remaining = [&] {
        return opt.budget_ms * 0.001 - std::chrono::duration<double>(Clock::now() - begin).count();
    };

    std::vector<Eigen::Vector2f> path;
    for (size_t i = 0; i < route.size(); ++i) {
        const auto &p = route[i];
        // 去掉同向共线格心，减少短分段对求解器数值尺度的影响
        if (i && i + 1 < route.size()) {
            const XY a = p - route[i-1], b = route[i+1] - p;
            if (a.dot(b) > 0 && std::abs(a.x()*b.y() - a.y()*b.x()) < 1e-9) continue;
        }
        const Eigen::Vector2f q = p.cast<float>() * res;
        if (path.empty() || (path.back() - q).norm() > 1e-5f) path.push_back(q);
    }
    if (path.size() < 3 || path.size() > 64) return {};

    MinimumSnap solver;
    solver.setOrder(6);
    solver.setMaxDx(3);
    solver.setDt(opt.dt);
    solver.setStrictCollision(true);
    // 复用规划器的禁行区，避免二次膨胀
    solver.setMap(cost.unaryExpr([](float c) -> unsigned char { return std::isfinite(c) ? 255 : 0; }), res);
    MinimumSnap::SolveInput input;
    input.setPath(path);
    input.setMaxSpeed(opt.speed);
    input.setMaxAcc(opt.acceleration);
    input.setMaxCorridorRange(opt.range);
    input.setCorridorShrink(opt.shrink);
    input.setNormTime(true);
    input.setCollisionCheckIter(opt.iterations);
    const double budget = remaining();
    if (budget <= 0) return {};
    solver.setTL(budget);
    auto out = solver.solve(input);
    if (!out.success || out.path.size() < 2 || remaining() <= 0) return {};

    Curve curve;
    curve.knots = route;
    curve.resolution = res;
    curve.boxes = std::move(out.corridor);
    curve.points.reserve(out.path.size());
    for (const auto &p : out.path) curve.points.push_back(p.cast<double>() / res);
    curve.points.front() = route.front();
    curve.points.back() = route.back();
    return curve;
}
}  // namespace navigation

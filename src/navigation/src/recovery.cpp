#include "recovery.hpp"

#include <algorithm>
#include <numbers>

namespace navigation {
namespace {
bool inside(const Field &map, const XY &p) {
    return p.x() >= 0 && p.x() < map.cols() && p.y() >= 0 && p.y() < map.rows();
}

bool open(const Field &cost, const XY &p) {
    return std::isfinite(cost(int(p.y()), int(p.x())));
}

// 从栅格最近点指向查询点，坐标单位为格
XY separation(const XY &p, int x, int y) {
    const XY corner(x, y);
    return p - p.cwiseMax(corner).cwiseMin(corner + XY::Ones());
}

// 除起点已有重叠外，trace 已排除穿格，最近点必在端点或格角
bool clearSweep(const Grid &grid, const MapOptions &opt, const XY &a, const XY &b) {
    const double r = opt.collision_radius / grid.info.resolution;
    const XY lo = a.cwiseMin(b).array() - r, hi = a.cwiseMax(b).array() + r;
    if (lo.x() < 0 || lo.y() < 0 || hi.x() >= grid.info.width || hi.y() >= grid.info.height)
        return false;
    const XY d = b - a;
    for (int y = int(lo.y()); y <= int(hi.y()); ++y) {
        for (int x = int(lo.x()); x <= int(hi.x()); ++x) {
            if (grid.data[y * grid.info.width + x] < opt.threshold) continue;
            if (separation(b, x, y).squaredNorm() < r * r) return false;
            const XY offset = separation(a, x, y);
            if (offset.squaredNorm() < r * r) {
                // 仅允许远离原有接触面，格内起步也不能朝格心深入
                if (!opt.allow_start_overlap || offset.dot(d) < 0) return false;
                if (offset.isZero()) {
                    // 按实际退出的格面判断方向，容纳 float 分辨率累计的亚格误差
                    const XY delta = a - XY(x + 0.5, y + 0.5);
                    const double tx = 0.5 - std::copysign(1.0, d.x()) * delta.x();
                    const double ty = 0.5 - std::copysign(1.0, d.y()) * delta.y();
                    const int axis = tx * std::abs(d.y()) <= ty * std::abs(d.x()) ? 0 : 1;
                    if (std::copysign(1.0, d[axis]) * delta[axis] < -1e-4) return false;
                }
                continue;
            }
            for (int u : {x, x + 1}) {
                for (int v : {y, y + 1}) {
                    const XY q = XY(u, v) - a;
                    const double t = std::clamp(q.dot(d) / d.squaredNorm(), 0.0, 1.0);
                    if ((q - t * d).squaredNorm() < r * r) return false;
                }
            }
        }
    }
    return true;
}

// 借鉴 PolarBear BackUpFreeSpace 的环形扇区搜索，沿距离场向外退出
std::vector<XY> exits(const Grid &grid, const Field &cost, const Field &distance,
                      const MapOptions &opt, const XY &start) {
    if (open(cost, start)) return {start};
    const double res = grid.info.resolution;
    const int count = int(std::ceil(360 / opt.angle_step));
    const double initial = distance(int(start.y()), int(start.x()));
    if (initial > float(opt.radius)) return {};
    std::vector<XY> rays(count);
    std::vector<int> width(count);
    for (int i = 0; i < count; ++i) {
        const double angle = 2 * std::numbers::pi * i / count;
        const XY dir(std::cos(angle), std::sin(angle));
        for (double r = 0.5; r * res <= opt.search_radius; r += 0.5) {
            const XY p = start + r * dir;
            if (!inside(cost, p)) break;
            if (!open(cost, p)) continue;
            double last = initial;
            const bool safe = trace(start, p, [&](int x, int y, double length) {
                const double d = distance(y, x);
                const int value = grid.data[y * grid.info.width + x];
                if (value >= opt.threshold)
                    return opt.allow_start_overlap && x == int(start.x()) && y == int(start.y());
                if (value < 0 &&
                    (XY(x + 0.5, y + 0.5) - start).norm() * res >= opt.body) return false;
                if (length == 0) return true;
                if (d < last) return false;
                last = d;
                return true;
            });
            if (safe && clearSweep(grid, opt, start, p)) {
                rays[i] = p;
                width[i] = 1;
            }
            break;
        }
    }
    // 优先选连续安全扇区的中间方向，跨越零度时也视为同一扇区
    std::vector<int> order;
    for (int i = 0; i < count; ++i) {
        if (!width[i]) continue;
        for (int k = 1; k <= count / 2 && width[(i + k) % count] && width[(i - k + count) % count]; ++k)
            ++width[i];
        order.push_back(i);
    }
    std::ranges::sort(order, [&](int a, int b) {
        if (width[a] != width[b]) return width[a] > width[b];
        return (rays[a] - start).squaredNorm() < (rays[b] - start).squaredNorm();
    });
    std::vector<XY> result;
    for (int i : order) result.push_back(rays[i]);
    return result;
}

// 只允许从原目标所在格向外修正，沿途不得跨过另一格墙体或未知区
std::vector<XY> goals(const Grid &grid, const Field &cost, const MapOptions &opt,
                      const XY &start, const XY &goal, const XY *preferred) {
    const bool available = open(cost, goal);
    if (available && !preferred) return {goal};
    const int w = grid.info.width;
    const int target = int(goal.y()) * w + int(goal.x());
    std::vector<XY> result;
    if (available) result.push_back(goal);
    if (grid.data[target] < 0 || opt.goal_tolerance == 0) return result;
    const double range = std::min(opt.goal_tolerance / grid.info.resolution,
                                  std::hypot(cost.rows(), cost.cols()));
    for (int y = std::max(0, int(goal.y() - range)); y <= goal.y() + range && y < cost.rows(); ++y) {
        for (int x = std::max(0, int(goal.x() - range)); x <= goal.x() + range && x < cost.cols(); ++x) {
            const XY p(x + 0.5, y + 0.5);
            if (available && !p.isApprox(*preferred)) continue;
            if (!open(cost, p) || (p - goal).norm() > range) continue;
            if (grid.data[target] >= opt.threshold && (start - goal).dot(p - goal) <= 0) continue;
            if (trace(goal, p, [&](int u, int v, double) {
                const int i = v * w + u;
                return i == target || (grid.data[i] >= 0 && grid.data[i] < opt.threshold);
            })) result.push_back(p);
        }
    }
    return result;
}
}  // namespace

bool addLocalObstacles(Grid &grid, const Grid &local, const Point &start, const MapOptions &opt) {
    const auto &g = grid.info;
    const auto &l = local.info;
    const double dx = (l.origin.position.x - g.origin.position.x) / g.resolution;
    const double dy = (l.origin.position.y - g.origin.position.y) / g.resolution;
    const double scale = l.resolution / g.resolution;
    const XY origin((start.x - l.origin.position.x) / l.resolution,
                    (start.y - l.origin.position.y) / l.resolution);
    bool collision = false;
    for (size_t i = 0; i < local.data.size(); ++i) {
        if (local.data[i] < opt.threshold) continue;
        if (separation(origin, i % l.width, i / l.width).norm() * l.resolution < opt.collision_radius)
            collision = true;
        const double x = dx + (i % l.width) * scale, y = dy + (i / l.width) * scale;
        if (x >= g.width || y >= g.height || x + scale <= 0 || y + scale <= 0) continue;
        for (int v = std::max(0, int(y + 1e-5)); v < y + scale - 1e-5 && v < g.height; ++v)
            for (int u = std::max(0, int(x + 1e-5)); u < x + scale - 1e-5 && u < g.width; ++u)
                grid.data[v * g.width + u] = 100;
    }
    return collision;
}

bool recover(const Grid &grid, const Field &cost, const Field &distance,
             const MapOptions &opt, XY &start, XY &goal, const XY *preferred) {
    if (!inside(cost, start) || !inside(cost, goal)) return false;
    const auto starts = exits(grid, cost, distance, opt, start);
    if (starts.empty()) return false;
    const auto targets = goals(grid, cost, opt, start, goal, preferred);
    if (targets.empty()) return false;
    // 禁止斜穿墙角时，四邻域与八邻域连通性相同，每个连通区只搜一次
    const int w = grid.info.width;
    auto index = [w](const XY &p) { return int(p.y()) * w + int(p.x()); };
    std::vector<int> steps(grid.data.size(), -1), queue;
    for (const auto &p : starts) {
        const int seed = index(p);
        if (steps[seed] >= 0) continue;
        queue.assign(1, seed);
        steps[seed] = 0;
        for (size_t i = 0; i < queue.size(); ++i) {
            const int n = queue[i];
            for (int j : {n - 1, n + 1, n - w, n + w}) {
                if (j < 0 || j >= int(steps.size()) || std::abs(n % w - j % w) > 1 ||
                    steps[j] >= 0 || !std::isfinite(cost.data()[j])) continue;
                steps[j] = steps[n] + 1;
                queue.push_back(j);
            }
        }
        double best = blocked;
        XY selected;
        for (const auto &q : targets) {
            const int j = index(q);
            if (steps[j] < 0) continue;
            // 上次修正点仍满足本帧的距离、视线和连通性约束时不重新打分
            if (preferred && q.isApprox(*preferred)) {
                start = p;
                goal = q;
                return true;
            }
            const double score = (q - goal).norm() + cost.data()[j] + 0.1 * steps[j];
            if (score < best) {
                best = score;
                selected = q;
            }
        }
        if (std::isfinite(best)) {
            start = p;
            goal = selected;
            return true;
        }
    }
    return false;
}
}  // namespace navigation

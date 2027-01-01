#include "planner.hpp"
#include "recovery.hpp"
#include "tdt/yastar.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace navigation {
namespace {

// 只检查原始观测，超限立即停止，避免补洞结果向外扩展
bool smallHole(const Grid &grid, int start, int threshold, int limit) {
    const int w = grid.info.width, n = grid.data.size();
    int queue[16] = {start};
    int count = 1;
    for (int i = 0; i < count; ++i) {
        const int p = queue[i];
        if (p < w || p >= n - w || p % w == 0 || p % w == w - 1) return false;
        for (int q : {p - 1, p + 1, p - w, p + w}) {
            if (grid.data[q] >= threshold) return false;
            if (grid.data[q] >= 0 || std::find(queue, queue + count, q) != queue + count) continue;
            if (count >= limit) return false;
            queue[count++] = q;
        }
    }
    return true;
}

class Planner : public YAstar {
public:
    void prepare(const Grid &grid, Point start, MapOptions options, Grid &debug) {
        const double radius = options.radius, margin = options.margin, body = options.body;
        const int threshold = options.threshold, limit = options.max_hole;
        const auto &m = grid.info;
        const auto &o = m.origin.position;
        const double sx = start.x - o.x, sy = start.y - o.y;
        auto data = grid.data;
        for (auto &v : data) v = v >= threshold ? 100 : 0;
        setMap(m.width, m.height, m.resolution, 0, 0, data);
        // 距离场模式对整张图求值，软代价在禁行圈外平滑衰减到零
        setCostField(0.f, [radius, margin](float d) {
            if (d <= float(radius)) return std::numeric_limits<float>::infinity();
            if (margin == 0 || d >= radius + margin) return 0.f;
            const float t = 1 - (d - radius) / margin;
            return 2.f * t * t;
        });
        initCostMap(true);
        for (int y = 0; y < costMap.rows(); ++y) {
            for (int x = 0; x < costMap.cols(); ++x) {
                const size_t i = y * m.width + x;
                float &cost = costMap(y, x);
                const double edge = (0.5 + std::min({x, y, int(m.width)-1-x, int(m.height)-1-y})) * mapping;
                // 自滤包围盒内切圆内仅放行未知格，仍保留障碍膨胀代价
                const double dx = (x + 0.5) * mapping - sx, dy = (y + 0.5) * mapping - sy;
                const bool unknown = grid.data[i] < 0 && dx * dx + dy * dy >= body * body &&
                                     (!limit || !smallHole(grid, i, threshold, limit));
                if (unknown || edge < radius)
                    cost = std::numeric_limits<float>::infinity();
                if (!debug.data.empty() && !unknown)
                    debug.data[i] = std::isfinite(cost) ? std::min(99, int(50 * (cost - 1))) : 100;
            }
        }
    }

    bool free(const XY &p) const {
        return p.x() >= 0 && p.x() < costMap.cols() && p.y() >= 0 && p.y() < costMap.rows() &&
               std::isfinite(costMap(int(p.y()), int(p.x())));
    }

    bool resolve(const Grid &grid, const MapOptions &options, XY &a, XY &b, const XY *preferred) {
        return recover(grid, costMap, free(a) ? Field{} : getSDF(), options, a, b, preferred);
    }

    // 强制重算时倾向沿原路径附近绕行，只增加走廊外的代价，不降低障碍代价
    void preferCorridor(const Route &route, const MapOptions &options) {
        if (route.empty() || options.deviation_cost == 0) return;
        const int w = costMap.cols(), h = costMap.rows();
        const int r = int(std::min<double>(std::max(w, h), options.radius / mapping + 0.5));
        Field extra = Field::Constant(h, w, options.deviation_cost);
        for (size_t i = 1; i < route.size(); ++i) {
            const XY &p = route[i];
            if (p.x() < 0 || p.y() < 0 || p.x() >= w || p.y() >= h) return;
            trace(route[i - 1], p, [&](int x, int y, double) {
                const int left = std::max(0, x - r), top = std::max(0, y - r);
                extra.block(top, left, std::min(h, y + r + 1) - top,
                            std::min(w, x + r + 1) - left).setZero();
                return true;
            });
        }
        costMap += extra;
    }

    double segment(const XY &a, const XY &b) const {
        if (!free(a) || !free(b)) return blocked;
        double sum = 0;
        const bool safe = trace(a, b, [&](int x, int y, double fraction) {
            if (!std::isfinite(costMap(y, x))) return false;
            sum += fraction * costMap(y, x);
            return true;
        });
        return safe ? sum * (b - a).norm() : blocked;
    }

    double cost(const Route &route) const {
        if (route.empty()) return blocked;
        double sum = 0;
        for (size_t i = 1; i < route.size(); ++i)
            sum += segment(route[i - 1], route[i]);
        return sum;
    }

    Curve smooth(const Route &route, const OptimizerOptions &options, Curve cached) const {
        // 与原折线用同一张图逐段检查，包括跨越格角和重接起点的线段
        const double limit = cost(route) * options.max_cost_ratio;
        if (!std::isfinite(limit)) return {};
        if (cached.reusable(route, costMap, mapping)) {
            cached.points.front() = route.front();
            cached.points.back() = route.back();
            if (cost(cached.points) <= limit) return cached;
        }
        auto curve = optimize(route, costMap, mapping, options);
        if (cost(curve.points) <= limit) return curve;
        return {};
    }
};
}  // namespace

Result plan(const Grid &grid, Point start, const Point *goal, MapOptions options, bool debug,
            const Path &previous, Confirmation confirmed, Curve cached) {
    Result result;
    result.raw.header = result.path.header = grid.header;
    if (debug) result.cost = grid;
    const auto &m = grid.info;
    const auto &o = m.origin.position;
    Planner planner;
    planner.prepare(grid, start, options, result.cost);
    if (!goal) return result;
    auto cell = [&](const Point &p) {
        return XY((p.x - o.x) / m.resolution, (p.y - o.y) / m.resolution);
    };
    const XY origin = cell(start), requested = cell(*goal);
    XY a = origin, b = requested;
    const bool escape = !planner.free(a);
    const bool reuse = !previous.poses.empty() && previous.header.frame_id == grid.header.frame_id;
    const XY last = reuse ? cell(previous.poses.back().pose.position) : requested;
    const bool fresh = grid.header.stamp != previous.header.stamp;
    // 原目标短暂清空时仍优先验证上次修正点，同一帧重算不累加
    const bool available = planner.free(b);
    const bool adjusted = options.recovery && !last.isApprox(requested);
    if (adjusted && available) result.confirmed.free_goal = confirmed.free_goal + fresh;
    const bool hold = adjusted && result.confirmed.free_goal < options.switch_frames;
    if ((escape || !available || hold) &&
        (!options.recovery || !planner.resolve(grid, options, a, b, hold ? &last : nullptr))) {
        result.status = escape ? "start_blocked" : "goal_blocked";
        return result;
    }

    Route route;
    if (reuse && last.isApprox(b)) {
        for (const auto &pose : previous.poses) route.push_back(cell(pose.pose.position));
        // 只裁掉已走过的前缀，剩余路径用本帧代价图重新检查
        size_t first = 0;
        while (first + 2 < route.size() &&
               (a - route[first + 1]).dot(route[first + 1] - route[first]) >= 0)
            ++first;
        route.erase(route.begin(), route.begin() + first);
        route.front() = a;
        if (a == b) route.resize(1);
        else if (route.size() == 1) route.push_back(b);
    }
    const double old_cost = planner.cost(route);
    // 直线距离是加权代价下界，无法达到切换收益时直接复用
    const double threshold = old_cost * (1 - options.switch_gain);
    bool found = false;
    if ((b - a).norm() < threshold) {
        auto center = [&](const XY &p) -> Eigen::Vector2f {
            return (p.array().floor() + 0.5).cast<float>() * m.resolution;
        };
        if (!std::isfinite(old_cost)) planner.preferCorridor(route, options);
        auto path = planner.search(center(a), center(b));
        found = !path.empty();
        for (auto &p : path) p.array() += 0.5f * m.resolution;
        if (path.size() > 2) {
            path = planner.simplifyPath(path, 0.1f);
            path = planner.simplifyPathHypot(path);
        }
        Route candidate;
        if (!path.empty()) {
            candidate.push_back(a);
            for (size_t i = 1; i + 1 < path.size(); ++i)
                candidate.push_back((path[i] / m.resolution).array().floor().cast<double>() + 0.5);
            if (a != b) candidate.push_back(b);
            // 端点直接接入若切角，保留原格心作为过渡点
            if (!std::isfinite(planner.cost(candidate))) {
                candidate.insert(candidate.begin() + 1, a.array().floor() + 0.5);
                candidate.insert(candidate.end() - 1, b.array().floor() + 0.5);
            }
        }
        if (planner.cost(candidate) < threshold) {
            // 旧路径失效立即换路，仅对可选的代价优化做连续帧确认
            if (!std::isfinite(old_cost) || confirmed.better_path + fresh >= options.switch_frames)
                route = std::move(candidate);
            else
                result.confirmed.better_path = confirmed.better_path + fresh;
        } else if (!std::isfinite(old_cost)) route.clear();
    }
    if (!std::isfinite(planner.cost(route))) {
        result.status = "no_path";
        // 两端已可通行且不指定偏好点时，脱困搜索只检查当前代价图的四邻域连通性
        if (found)
            result.reason = "路径碰撞检查失败：补入端点格心后仍有禁行栅格";
        else if (planner.resolve(grid, options, a, b, nullptr))
            result.reason = "搜索失败：起终点连通但 YAstar 未返回路径";
        else
            result.reason = "地图不连通：起终点不在同一可通行区域";
        return result;
    }
    result.adjusted = b != requested;
    // 入膨胀层立即脱困，离开后只延迟状态切换，不保留过期的脱困段
    result.confirmed.recovery_left = escape ? options.release_frames :
        std::max(0, confirmed.recovery_left - fresh);
    result.status = result.confirmed.recovery_left ? "recovering" : result.adjusted ? "goal_adjusted" : "planned";
    if (options.optimizer.enabled && route.size() > 2) {
        try {
            result.curve = planner.smooth(route, options.optimizer, std::move(cached));
        } catch (const std::exception &) {
            result.curve = {};
        }
        result.fallback = result.curve.points.empty();
    }
    // 脱困段只由 recover 验证，原样拼回两条路径，不参与走廊求解
    auto write = [&](Path &path, const Route &points) {
        path.poses.reserve(points.size() + escape);
        auto append = [&](const XY &p) {
            auto &pose = path.poses.emplace_back();
            pose.header = grid.header;
            pose.pose.orientation.w = 1;
            pose.pose.position.x = o.x + p.x() * m.resolution;
            pose.pose.position.y = o.y + p.y() * m.resolution;
            pose.pose.position.z = o.z + 0.03;
        };
        if (escape) append(origin);
        for (const auto &p : points) append(p);
    };
    write(result.raw, route);
    if (!result.curve.points.empty()) write(result.path, result.curve.points);
    else result.path = result.raw;
    return result;
}
}  // namespace navigation

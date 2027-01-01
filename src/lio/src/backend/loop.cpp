// 提取自 Z-Localization 76e1263 的 scan_context/descriptor.cpp 与 loop_consistency.cpp
#include "backend/loop.hpp"

#include <algorithm>
#include <chrono>
#include <numbers>

namespace backend {
    namespace {
        constexpr int rings = 30, sectors = 90;
        constexpr double step = 2 * std::numbers::pi / sectors;
        constexpr size_t exclude_recent = 15;

        double yaw(const Eigen::Matrix3d &r) { return std::atan2(r(1, 0), r(0, 0)); }

        Eigen::Matrix3d heading(double angle) {
            return Eigen::AngleAxisd(angle, zlio::Vec3::UnitZ()).toRotationMatrix();
        }

        // 使用重力对齐的局部点，去除里程计偏航，保留极坐标格内最大高度
        Eigen::MatrixXf describe(const Keyframe &frame) {
            const auto r = frame.odom_pose.rotation.toRotationMatrix();
            const Eigen::Matrix3d level = heading(-yaw(r)) * r;
            Eigen::MatrixXf image = Eigen::MatrixXf::Constant(rings, sectors, -INFINITY);
            for (const auto &point : *frame.cloud) {
                const zlio::Vec3 p = level * point.cast<double>();
                const double radius = std::hypot(p.x(), p.y());
                if (radius <= 0 || radius >= 15) continue;
                double theta = std::atan2(p.y(), p.x());
                if (theta < 0) theta += sectors * step;
                float &cell = image(static_cast<int>(radius * 2),
                                    std::min(sectors - 1, static_cast<int>(theta / step)));
                cell = std::max(cell, static_cast<float>(p.z() + 0.35));
            }
            image = image.array().isFinite().select(image, 0.0f);
            // 预先归一化有效列，循环移位时直接计算余弦相似度
            for (int i = 0; i < sectors; ++i) image.col(i).normalize();
            return image;
        }

        struct Candidate {
            size_t index;
            double distance, angle;
        };

        Candidate compare(const Eigen::MatrixXf &query, const Eigen::MatrixXf &target, size_t index) {
            Candidate best{index, 1, 0};
            const Eigen::MatrixXf dots = query.transpose() * target;
            const auto q = query.colwise().squaredNorm().eval();
            const auto t = target.colwise().squaredNorm().eval();
            for (int shift = 0; shift < sectors; ++shift) {
                double sum = 0;
                int engaged = 0;
                for (int i = 0; i < sectors; ++i) {
                    const int j = (i + shift) % sectors;
                    if (q[j] == 0 || t[i] == 0) continue;
                    sum += dots(j, i);
                    ++engaged;
                }
                if (engaged >= 18 && 1 - sum / engaged < best.distance)
                    best = {index, 1 - sum / engaged, -shift * step};
            }
            return best;
        }

        bool consistent(const Transform &a, const Transform &b, double distance, double angle) {
            const Transform residual = a.inverse() * b;
            return residual.translation().norm() <= distance &&
                   Eigen::AngleAxisd(residual.linear()).angle() <= angle;
        }
    } // namespace

    bool LoopClosure::update(KeyframeMap &map, PoseGraph &graph, LoopTiming &timing) {
        auto lap = [start = std::chrono::steady_clock::now()]() mutable {
            const auto now = std::chrono::steady_clock::now();
            const std::chrono::duration<double, std::milli> elapsed = now - start;
            start = now;
            return elapsed.count();
        };
        const size_t n = map.size() - 1;
        if (n != descriptors_.size()) throw std::logic_error("回环描述子索引不连续");
        const auto &latest = map[n];
        descriptors_.push_back(describe(latest));
        // 用连续里程计中的大 Yaw 原点判断是否离开，冷却期间离开后再返回也允许回环
        const Eigen::Vector2d base = latest.odom_pose.apply(base_in_imu_).head<2>();
        if (loop_anchor_ && (base - *loop_anchor_).norm() >= min_travel_) loop_anchor_.reset();
        if (loop_anchor_ || n < exclude_recent || (!accepted_.empty() && n - accepted_.back().current < 10)) {
            timing.search_ms += lap();
            return false;
        }

        // 排除原地旋转和连续相邻扫描，要求轨迹先离开当前位置
        std::vector<Candidate> candidates;
        bool left = false;
        for (size_t i = n; i-- > 0;) {
            const double distance = (map[i].map_pose.position - latest.map_pose.position).norm();
            if (distance > 2.0) left = true;
            if (!left || distance > 1.5 || n - i < exclude_recent ||
                zlio::seconds(latest.stamp - map[i].stamp) < min_interval_) continue;
            const auto candidate = compare(descriptors_.back(), descriptors_[i], i);
            if (candidate.distance < 0.4) candidates.push_back(candidate);
        }
        const size_t limit = std::min<size_t>(4, candidates.size());
        std::partial_sort(candidates.begin(), candidates.begin() + limit, candidates.end(),
                          [](auto a, auto b) { return a.distance < b.distance; });

        timing.search_ms += lap();
        const auto odom = [&](size_t i) { return transform(map[i].odom_pose); };
        std::vector<Match> verified;
        for (size_t k = 0; k < limit; ++k) {
            const auto [i, distance, angle] = candidates[k];
            const Transform predicted = transform(map[i].map_pose).inverse() * transform(latest.map_pose);
            const auto a = odom(i), b = odom(n);
            Transform seed = predicted;
            seed.linear() = a.linear().transpose() *
                            heading(yaw(a.linear()) + angle - yaw(b.linear())) * b.linear();
            if (!consistent(predicted, seed, 0.01, 0.45)) continue;
            const auto measured = registerLoop(map, i, seed);
            if (!measured || !consistent(seed, *measured, 1.0, 0.22) ||
                measured->translation().norm() > 1.8) continue;
            const Transform world = a * *measured;
            if (std::abs(world.translation().z() - b.translation().z()) > 0.4 ||
                world.linear().col(2).dot(b.linear().col(2)) < std::cos(0.12)) continue;

            // PCM 只沿原始里程计闭合，避免已有优化结果为新回环自证
            const auto supports = [&](const Match &old) {
                const Transform expected = a.inverse() * odom(old.history) * old.relative *
                                           odom(old.current).inverse() * b;
                return consistent(expected, *measured, 0.5, 0.15);
            };
            if (!accepted_.empty() && !std::any_of(accepted_.begin(), accepted_.end(), supports))
                continue;
            verified.push_back({i, n, *measured});
        }

        timing.registration_ms += lap();
        // 至少两个不同历史帧导出相容的当前位姿，只提交其中一条边
        for (const auto &match : verified) {
            const auto agrees = [&](const Match &other) {
                return other.history != match.history &&
                       consistent(odom(match.history) * match.relative,
                                  odom(other.history) * other.relative, 0.15, 0.06);
            };
            if (!std::any_of(verified.begin(), verified.end(), agrees)) continue;
            const auto &t = match.relative;
            PoseGraph trial(graph);
            const auto poses = trial.closeLoop(match.history,
                {Eigen::Quaterniond(t.linear()), t.translation()}, 0.02, 0.05);
            const Transform optimized = transform(poses[match.history]).inverse() * transform(poses[n]);
            timing.optimization_ms += lap();
            if (!consistent(optimized, t, 0.12, 0.06)) continue;
            map.setPoses(poses);
            graph = std::move(trial);
            accepted_.push_back(match);
            loop_anchor_ = base;
            return true;
        }
        return false;
    }
} // namespace backend

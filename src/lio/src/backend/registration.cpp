// 提取自 Z-Localization 76e1263 的 registration.cpp 和 registration_solver.cpp
#include "backend/loop.hpp"

#include <Eigen/Eigenvalues>
#include <bitset>
#include <nanoflann.hpp>
#include <numbers>

namespace backend {
    namespace {
        using namespace zlio;
        struct Target {
            std::vector<Vec3> points;
            size_t kdtree_get_point_count() const { return points.size(); }
            double kdtree_get_pt(size_t i, size_t axis) const { return points[i][axis]; }
            template<class Box>
            bool kdtree_get_bbox(Box &) const { return false; }
        };
        using Tree = nanoflann::KDTreeSingleIndexAdaptor<
            nanoflann::L2_Simple_Adaptor<double, Target>, Target, 3, size_t>;

        struct Plane {
            Vec3 center = Vec3::Zero(), normal = Vec3::Zero();
        };

        // 从八近邻协方差拟合平面，拒绝离散邻域和线状支撑
        Plane fit(const Target &target, const Tree &tree, const Vec3 &point) {
            size_t ids[8];
            double distances[8];
            if (tree.knnSearch(point.data(), 8, ids, distances) != 8 || distances[7] > 0.36)
                return {};
            Plane plane;
            for (auto i : ids) plane.center += target.points[i];
            plane.center /= 8;
            Mat3 covariance = Mat3::Zero();
            for (auto i : ids) {
                const Vec3 d = target.points[i] - plane.center;
                covariance.noalias() += d * d.transpose();
            }
            const Eigen::SelfAdjointEigenSolver<Mat3> solver(covariance);
            const auto &v = solver.eigenvalues();
            if (solver.info() != Eigen::Success || v.z() <= 1e-12 ||
                v.x() > 0.2 * v.z() || v.y() < 0.08 * v.z()) return {};
            plane.normal = solver.eigenvectors().col(0);
            return plane;
        }

        // 左扰动顺序为平移、旋转，平移通过 SO(3) 左雅可比修正
        Transform se3Exp(const Vec6 &step) {
            const Vec3 w = step.tail<3>();
            const double a = w.norm();
            Mat3 skew;
            skew << 0, -w.z(), w.y(), w.z(), 0, -w.x(), -w.y(), w.x(), 0;
            const double b = a < 1e-5 ? 0.5 : (1 - std::cos(a)) / (a * a);
            const double c = a < 1e-5 ? 1.0 / 6 : (a - std::sin(a)) / (a * a * a);
            Transform delta = Transform::Identity();
            if (a > 0) delta.linear() = Eigen::AngleAxisd(a, w / a).toRotationMatrix();
            delta.translation() = (Mat3::Identity() + b * skew + c * skew * skew) * step.head<3>();
            return delta;
        }
    } // namespace

    std::optional<Transform> registerLoop(const KeyframeMap &map, size_t history, Transform pose) {
        const auto &source = *map[map.size() - 1].cloud;
        Target target;
        const Transform local = transform(map[history].odom_pose).inverse();
        // 在历史帧坐标下拼接相邻扫描，不使用全局地图或当前帧构造目标
        for (size_t i = history ? history - 1 : 0; i <= history + 1 && i + 1 < map.size(); ++i) {
            const Transform relative = local * transform(map[i].odom_pose);
            for (const auto &p : *map[i].cloud) target.points.push_back(relative * p.cast<double>());
        }
        if (source.size() < 80 || target.points.size() < 80) return {};
        Tree tree(3, target, {10});
        std::vector<Plane> planes;
        planes.reserve(target.points.size());
        for (const auto &p : target.points) planes.push_back(fit(target, tree, p));

        for (int iteration = 0; iteration < 15; ++iteration) {
            Mat6 h = Mat6::Zero();
            Vec6 g = Vec6::Zero();
            size_t count = 0, overlap = 0;
            double squared = 0;
            std::bitset<36> sectors;
            for (const auto &point : source) {
                const Vec3 p = pose * point.cast<double>();
                size_t id;
                double distance;
                if (!tree.knnSearch(p.data(), 1, &id, &distance) || distance > 0.36) continue;
                if (distance < 0.04) ++overlap;
                const auto &[center, normal] = planes[id];
                if (normal.isZero()) continue;
                const double error = normal.dot(p - center);
                if (std::abs(error) > 0.4) continue;
                Vec6 j;
                j << normal, p.cross(normal);
                const double weight = 0.1 / std::max(0.1, std::abs(error));
                h.noalias() += weight * j * j.transpose();
                g.noalias() -= weight * error * j;
                squared += error * error;
                ++count;
                const double angle = std::atan2(double(point.y()), double(point.x()));
                sectors.set(std::clamp(int(18 * (angle / std::numbers::pi + 1)), 0, 35));
            }
            if (count < 80 || count < source.size() * 0.3 || sectors.count() < 8) return {};
            const Eigen::SelfAdjointEigenSolver<Mat6> solver(h);
            const auto &v = solver.eigenvalues();
            // 回环提交完整六维约束，退化场景不能只沿部分可观方向求解
            if (solver.info() != Eigen::Success || v[0] <= 1e-5 * v[5]) return {};
            const auto &u = solver.eigenvectors();
            Vec6 step = u * (u.transpose() * g).cwiseQuotient(v);
            if (!step.allFinite()) return {};
            const double shift = step.head<3>().norm(), turn = step.tail<3>().norm();
            if (shift < 0.005 && turn < 0.00175) {
                if (overlap < 0.6 * source.size() || squared > count * 0.08 * 0.08) return {};
                return pose;
            }
            if (shift > 0.6) step.head<3>() *= 0.6 / shift;
            if (turn > 0.14) step.tail<3>() *= 0.14 / turn;
            pose = se3Exp(step) * pose;
        }
        return {};
    }
} // namespace backend

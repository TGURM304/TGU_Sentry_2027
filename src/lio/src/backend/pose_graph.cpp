// 参考 Z-Localization 76e1263 的 backend/src/pose_graph.cpp，保留全轨迹增量优化
#include "backend/pose_graph.hpp"

#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/geometry/Pose3.h>

namespace backend {
    namespace {
        gtsam::Pose3 toGraph(const zlio::Pose &pose) {
            if (!pose.position.allFinite() || !pose.rotation.coeffs().allFinite() ||
                std::abs(pose.rotation.norm() - 1.0) > 1e-4)
                throw std::invalid_argument("位姿图输入无效");
            return {gtsam::Rot3(pose.rotation.normalized()), pose.position};
        }

        zlio::Pose fromGraph(const gtsam::Pose3 &pose) {
            if (!pose.matrix().allFinite()) throw std::runtime_error("位姿图求解失败");
            return {pose.rotation().toQuaternion(), pose.translation()};
        }

        auto noise(double angle, double distance) {
            if (!std::isfinite(angle) || !std::isfinite(distance) || angle <= 0 || distance <= 0)
                throw std::invalid_argument("位姿图标准差无效");
            return gtsam::noiseModel::Diagonal::Sigmas(
                gtsam::Vector6(angle, angle, angle, distance, distance, distance));
        }
    } // namespace

    PoseGraph::PoseGraph() {
        gtsam::ISAM2Params params;
        params.relinearizeThreshold = 0.01;
        params.relinearizeSkip = 1;
        solver_ = std::make_unique<gtsam::ISAM2>(params);
    }

    PoseGraph::~PoseGraph() = default;

    PoseGraph::PoseGraph(const PoseGraph &other)
        : solver_(std::make_unique<gtsam::ISAM2>(*other.solver_)), size_(other.size_),
          last_odom_(other.last_odom_) {}

    PoseGraph::PoseGraph(PoseGraph &&other) noexcept = default;
    PoseGraph &PoseGraph::operator=(PoseGraph &&other) noexcept = default;

    zlio::Pose PoseGraph::append(const zlio::Pose &odom) {
        const auto current = toGraph(odom);
        gtsam::NonlinearFactorGraph factors;
        gtsam::Values initial;
        if (!size_) {
            factors.addPrior(size_, current, noise(1e-5, 1e-5));
            initial.insert(size_, current);
        } else {
            const auto delta = toGraph(last_odom_).between(current);
            factors.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
                size_ - 1, size_, delta, noise(0.01, 0.03));
            initial.insert(size_, solver_->calculateEstimate<gtsam::Pose3>(size_ - 1) * delta);
        }
        solver_->update(factors, initial);
        solver_->update();
        const auto result = fromGraph(solver_->calculateEstimate<gtsam::Pose3>(size_));
        last_odom_ = odom;
        ++size_;
        return result;
    }

    std::vector<zlio::Pose> PoseGraph::closeLoop(size_t history, const zlio::Pose &relative,
                                                  double angle, double distance) {
        if (size_ < 3 || history >= size_ - 2) throw std::invalid_argument("回环索引无效");
        gtsam::NonlinearFactorGraph factors;
        factors.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
            history, size_ - 1, toGraph(relative), noise(angle, distance));
        solver_->update(factors, gtsam::Values{});
        solver_->update();
        solver_->update();
        std::vector<zlio::Pose> poses;
        poses.reserve(size_);
        for (size_t i = 0; i < size_; ++i)
            poses.push_back(fromGraph(solver_->calculateEstimate<gtsam::Pose3>(i)));
        return poses;
    }

    zlio::Pose PoseGraph::mapFromOdom() const {
        if (!size_) return {};
        const auto latest = solver_->calculateEstimate<gtsam::Pose3>(size_ - 1);
        return fromGraph(latest * toGraph(last_odom_).inverse());
    }
} // namespace backend

#pragma once

#include <optional>
#include "backend/keyframe_map.hpp"
#include "backend/pose_graph.hpp"

namespace backend {
    using Transform = Eigen::Isometry3d;

    inline Transform transform(const zlio::Pose &pose) {
        return Eigen::Translation3d(pose.position) * pose.rotation;
    }

    // 输入和输出均为历史帧系下的当前帧位姿
    std::optional<Transform> registerLoop(const KeyframeMap &map, size_t history,
                                          Transform initial);

    struct LoopTiming {
        double search_ms = 0, registration_ms = 0, optimization_ms = 0;
    };

    class LoopClosure {
    public:
        LoopClosure(double min_interval, double min_travel, const zlio::Vec3 &base_in_imu = zlio::Vec3::Zero())
            : min_interval_(min_interval), min_travel_(min_travel), base_in_imu_(base_in_imu) {}
        bool update(KeyframeMap &map, PoseGraph &graph, LoopTiming &timing);
        size_t count() const { return accepted_.size(); }

    private:
        struct Match {
            size_t history, current;
            Transform relative;
        };
        double min_interval_, min_travel_;
        zlio::Vec3 base_in_imu_;
        std::optional<Eigen::Vector2d> loop_anchor_;
        std::vector<Eigen::MatrixXf> descriptors_;
        std::vector<Match> accepted_;
    };
} // namespace backend

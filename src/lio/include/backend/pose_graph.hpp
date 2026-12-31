#pragma once

#include <memory>
#include "zlio/types.hpp"

namespace gtsam {
    class ISAM2;
}

namespace backend {
    class PoseGraph {
    public:
        PoseGraph();
        PoseGraph(const PoseGraph &other);
        PoseGraph(PoseGraph &&other) noexcept;
        PoseGraph &operator=(PoseGraph &&other) noexcept;
        ~PoseGraph();
        zlio::Pose append(const zlio::Pose &odom);
        // 仅接收已通过几何验证的历史帧到当前帧的相对位姿
        std::vector<zlio::Pose> closeLoop(size_t history, const zlio::Pose &history_from_current,
                                          double rotation_sigma, double position_sigma);
        zlio::Pose mapFromOdom() const;

    private:
        std::unique_ptr<gtsam::ISAM2> solver_;
        size_t size_ = 0;
        zlio::Pose last_odom_;
    };
} // namespace backend

#pragma once

#include <array>
#include <filesystem>
#include <unordered_map>
#include "zlio/types.hpp"

namespace backend {
    struct Keyframe {
        zlio::Time stamp;
        zlio::Pose odom_pose;
        zlio::Pose map_pose;
        std::vector<Eigen::Vector3f> cloud;
    };

    struct MapSnapshot {
        std::vector<zlio::Vec3> points;
        std::vector<std::pair<zlio::Time, zlio::Pose>> trajectory;
        void save(const std::filesystem::path &directory) const;
    };

    bool shouldCreateKeyframe(const zlio::Pose &last, const zlio::Pose &current,
                              double distance, double angle_rad);

    class KeyframeMap {
    public:
        explicit KeyframeMap(double resolution) : inverse_leaf_(1.0f / resolution) {}
        void add(Keyframe frame);
        void rebuild(const std::vector<zlio::Pose> &poses);
        std::vector<zlio::Vec3> centroids() const;
        MapSnapshot snapshot() const;
        size_t size() const { return frames_.size(); }
        const Keyframe &operator[](size_t index) const { return frames_.at(index); }
        zlio::Time stamp() const { return frames_.back().stamp; }

    private:
        using Key = std::array<int64_t, 3>;
        struct Hash {
            size_t operator()(const Key &key) const;
        };
        struct Moment {
            zlio::Vec3 sum = zlio::Vec3::Zero();
            size_t count = 0;
        };
        float inverse_leaf_;
        std::vector<Keyframe> frames_;
        using Grid = std::unordered_map<Key, Moment, Hash>;
        void project(Grid &grid, const Keyframe &frame, const zlio::Pose &pose) const;
        Grid voxels_;
    };
} // namespace backend

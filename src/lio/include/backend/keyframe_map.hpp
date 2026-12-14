#pragma once

#include <array>
#include <filesystem>
#include <optional>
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
        explicit KeyframeMap(double resolution, int min_hits = 1, int clear_misses = 3,
                             double ray_range = 0, zlio::Vec3 origin = zlio::Vec3::Zero(),
                             std::optional<int> stable_hits = {}, double temporary_timeout = 1.5);
        void add(Keyframe frame);
        void observe(Keyframe frame);
        void rebuild(const std::vector<zlio::Pose> &poses);
        std::vector<zlio::Vec3> centroids(bool stable_only = false) const;
        MapSnapshot snapshot() const;
        size_t size() const { return keys_.size(); }
        const Keyframe &operator[](size_t index) const { return frames_.at(keys_.at(index)); }
        zlio::Time stamp() const { return frames_.back().stamp; }

    private:
        using Key = std::array<int64_t, 3>;
        struct Hash {
            size_t operator()(const Key &key) const;
        };
        struct Moment {
            zlio::Vec3 sum = zlio::Vec3::Zero();
            size_t count = 0;
            size_t last_seen = 0;
            zlio::Time last_hit = 0;
            int hits = 0, misses = 0;
        };
        float inverse_leaf_;
        int min_hits_, clear_misses_, stable_hits_;
        zlio::Time timeout_, last_cleanup_ = 0;
        double ray_cells_;
        zlio::Vec3 origin_;
        std::vector<Keyframe> frames_;
        std::vector<size_t> keys_;
        using Grid = std::unordered_map<Key, Moment, Hash>;
        bool expired(const Moment &moment, zlio::Time now) const;
        void cleanup(zlio::Time now);
        static Key keyOf(const zlio::Vec3 &cell);
        void project(Grid &grid, const Keyframe &frame, const zlio::Pose &pose, size_t id) const;
        void clearRay(Grid &grid, const zlio::Vec3 &start, const zlio::Vec3 &end, size_t id) const;
        Grid voxels_;
    };
} // namespace backend

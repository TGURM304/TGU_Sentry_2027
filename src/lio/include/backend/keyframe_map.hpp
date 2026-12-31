#pragma once

#include <array>
#include <filesystem>
#include <memory>
#include <optional>
#include <stop_token>
#include <unordered_map>
#include "zlio/types.hpp"

namespace backend {
    struct Keyframe {
        using Cloud = std::vector<Eigen::Vector3f>;
        Keyframe(zlio::Time time, zlio::Pose odom, zlio::Pose pose, Cloud points)
            : stamp(time), odom_pose(odom), map_pose(pose),
              cloud(std::make_shared<const Cloud>(std::move(points))) {}
        zlio::Time stamp;
        zlio::Pose odom_pose;
        zlio::Pose map_pose;
        std::shared_ptr<const Cloud> cloud;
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
        class ObservationGate;
        explicit KeyframeMap(double resolution, int min_hits = 1, int clear_misses = 3,
                             double ray_range = 0, zlio::Vec3 origin = zlio::Vec3::Zero(),
                             std::optional<int> stable_hits = {}, double temporary_timeout = 1.5);
        void add(Keyframe frame);
        void observe(Keyframe frame);
        void rebuild(const std::vector<zlio::Pose> &poses, std::stop_token stop = {});
        // 回环线程按原始顺序读取关键帧和补充观测，仅在回环通过后生成体素
        size_t frameCount() const { return frames_.size(); }
        std::pair<Keyframe, bool> frame(size_t index) const;
        void record(Keyframe frame, bool keyframe);
        void setPoses(const std::vector<zlio::Pose> &poses);
        KeyframeMap rebuilt(std::stop_token stop = {}) const;
        std::vector<zlio::Vec3> centroids(bool stable_only = false, zlio::Time now = 0) const;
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

    // 仅实时入口判断是否补帧，重建始终回放所有已接收的观测
    class KeyframeMap::ObservationGate {
    public:
        ObservationGate(const KeyframeMap &map, int frames);
        bool accept(const Keyframe &frame, bool keyframe);

    private:
        struct Hit { int last = 0, count = 0; };
        using Scan = std::unordered_map<Key, Hit, Hash>;
        bool changed(const Scan &from, const Scan &to) const;
        Scan reference_, current_;
        std::optional<zlio::Pose> anchor_;
        double inverse_leaf_;
        int window_, frames_, remaining_ = 0, scans_ = 0;
    };
} // namespace backend

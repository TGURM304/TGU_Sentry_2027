// 提取自 Z-Localization 76e1263 的 backend/src/keyframe_map.cpp，许可证见 lio/LICENSE
#include "backend/keyframe_map.hpp"

#include <algorithm>
#include <cstdlib>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <limits>
#include <stdexcept>

namespace backend {
    bool shouldCreateKeyframe(const zlio::Pose &last, const zlio::Pose &current,
                              double distance, double angle_rad) {
        if ((current.position - last.position).norm() >= distance) return true;
        const auto relative = last.rotation.conjugate() * current.rotation;
        const double cosine = (relative.toRotationMatrix().trace() - 1.0) * 0.5;
        return std::acos(std::clamp(cosine, -1.0, 1.0)) >= angle_rad;
    }

    size_t KeyframeMap::Hash::operator()(const Key &key) const {
        size_t hash = 0;
        for (auto value : key)
            hash ^= std::hash<int64_t>{}(value) + 0x9e3779b9U + (hash << 6U) + (hash >> 2U);
        return hash;
    }

    void KeyframeMap::add(Keyframe frame) {
        project(voxels_, frame, frame.map_pose);
        frames_.push_back(std::move(frame));
    }

    void KeyframeMap::rebuild(const std::vector<zlio::Pose> &poses) {
        if (poses.size() != frames_.size()) throw std::invalid_argument("关键帧数量不匹配");
        // 重投影全部成功后再替换，避免残留优化前的重影或半张地图
        Grid next;
        next.reserve(voxels_.size());
        for (size_t i = 0; i < frames_.size(); ++i)
            project(next, frames_[i], poses[i]);
        for (size_t i = 0; i < frames_.size(); ++i)
            frames_[i].map_pose = poses[i];
        voxels_.swap(next);
    }

    void KeyframeMap::project(Grid &grid, const Keyframe &frame, const zlio::Pose &pose) const {
        // 保留机体系几何，按上游单精度体素归属和双精度质心规则增量投影
        const auto rotation = pose.rotation.toRotationMatrix();
        for (const auto &point : frame.cloud) {
            const Eigen::Vector3f world =
                (rotation * point.cast<double>() + pose.position).cast<float>();
            const zlio::Vec3 cell = (world * inverse_leaf_).cast<double>();
            if (!cell.allFinite() || cell.cwiseAbs().maxCoeff() >=
                                         static_cast<double>(std::numeric_limits<int64_t>::max()))
                throw std::overflow_error("地图体素坐标溢出");
            const Key key{static_cast<int64_t>(std::floor(cell.z())),
                          static_cast<int64_t>(std::floor(cell.y())),
                          static_cast<int64_t>(std::floor(cell.x()))};
            auto &moment = grid[key];
            moment.sum += world.cast<double>();
            ++moment.count;
        }
    }

    std::vector<zlio::Vec3> KeyframeMap::centroids() const {
        std::vector<zlio::Vec3> points;
        points.reserve(voxels_.size());
        for (const auto &[key, moment] : voxels_)
            points.push_back(moment.sum / static_cast<double>(moment.count));
        return points;
    }

    MapSnapshot KeyframeMap::snapshot() const {
        MapSnapshot result{centroids(), {}};
        result.trajectory.reserve(frames_.size());
        for (const auto &frame : frames_)
            result.trajectory.emplace_back(frame.stamp, frame.map_pose);
        return result;
    }

    void MapSnapshot::save(const std::filesystem::path &directory) const {
        namespace fs = std::filesystem;
        if (points.empty() || trajectory.empty()) throw std::runtime_error("没有可保存的地图");
        if (!directory.is_absolute() || directory.native().find('\0') != std::string::npos)
            throw std::invalid_argument("请使用绝对路径");
        auto dest = directory.lexically_normal();
        if (!dest.has_filename()) dest = dest.parent_path();
        if (fs::exists(dest)) throw std::runtime_error("目标已存在，请指定新目录");
        fs::create_directories(dest.parent_path());
        // 同一文件系统内一次发布完整目录，并拒绝并发覆盖
        auto temp = (dest.parent_path() / ".lio-XXXXXX").string();
        if (!mkdtemp(temp.data())) throw std::system_error(errno, std::generic_category(), "创建临时目录");
        try {
            std::ofstream pcd, tum;
            for (auto *out : {&pcd, &tum}) {
                out->exceptions(std::ios::failbit | std::ios::badbit);
                out->imbue(std::locale::classic());
            }
            pcd.open(temp + "/map.pcd", std::ios::binary);
            pcd << "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH "
                << points.size() << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS "
                << points.size() << "\nDATA binary\n";
            for (const auto &point : points) {
                const Eigen::Vector3f xyz = point.cast<float>();
                if (!xyz.allFinite()) throw std::runtime_error("地图含无效坐标");
                pcd.write(reinterpret_cast<const char *>(xyz.data()), 3 * sizeof(float));
            }
            pcd.close();
            tum.open(temp + "/trajectory.txt");
            tum << std::setprecision(17) << std::setfill('0');
            for (const auto &[stamp, pose] : trajectory) {
                if (stamp <= 0 || !pose.position.allFinite() || !pose.rotation.coeffs().allFinite())
                    throw std::runtime_error("关键帧时间或位姿无效");
                // 直接拆分整数纳秒，避免绝对时间转 double 丢失精度
                tum << stamp / 1000000000 << '.' << std::setw(9) << stamp % 1000000000 << ' '
                    << pose.position.x() << ' ' << pose.position.y() << ' ' << pose.position.z()
                    << ' ' << pose.rotation.x() << ' ' << pose.rotation.y() << ' '
                    << pose.rotation.z() << ' ' << pose.rotation.w() << '\n';
            }
            tum.close();
            if (renameat2(AT_FDCWD, temp.c_str(), AT_FDCWD, dest.c_str(), RENAME_NOREPLACE))
                throw std::system_error(errno, std::generic_category(), "保存地图目录");
        } catch (...) {
            std::error_code ignored;
            fs::remove_all(temp, ignored);
            throw;
        }
    }
} // namespace backend

// 提取自 Z-Localization 76e1263 的 backend/src/keyframe_map.cpp，许可证见 lio/LICENSE
#include "backend/keyframe_map.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <limits>
#include <numbers>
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

    KeyframeMap::KeyframeMap(double resolution, int min_hits, int clear_misses,
                             double ray_range, zlio::Vec3 origin, std::optional<int> stable_hits,
                             double temporary_timeout)
        : inverse_leaf_(1.0f / resolution), min_hits_(min_hits), clear_misses_(clear_misses),
          stable_hits_(stable_hits.value_or(min_hits)),
          ray_cells_(ray_range * inverse_leaf_), origin_(origin) {
        if (stable_hits_ < min_hits ||
            !(temporary_timeout >= 1e-9 && temporary_timeout < zlio::seconds(std::numeric_limits<zlio::Time>::max())))
            throw std::invalid_argument("稳定命中帧数不能小于显示帧数，临时体素超时须为正且可表示");
        timeout_ = zlio::nanoseconds(temporary_timeout);
        if (!(inverse_leaf_ > 0 && std::isfinite(inverse_leaf_)) || min_hits < 1 ||
            clear_misses < 1 || !(ray_cells_ >= 0 && ray_cells_ <= 4096) || !origin.allFinite())
            throw std::invalid_argument("地图过滤参数无效，光线长度最多为 4096 个体素");
    }

    bool KeyframeMap::expired(const Moment &moment, zlio::Time now) const {
        return moment.hits < stable_hits_ && now - moment.last_hit >= timeout_;
    }

    KeyframeMap::ObservationGate::ObservationGate(const KeyframeMap &map, int frames)
        : inverse_leaf_(map.inverse_leaf_), window_(std::max(map.stable_hits_, map.clear_misses_)),
          frames_(frames == 0 ? 0 : std::max(frames, window_)) {
        if (frames < 0) throw std::invalid_argument("静止补帧数不能为负");
    }

    bool KeyframeMap::ObservationGate::changed(const Scan &from, const Scan &to) const {
        // 同一表面的小幅抖动可能跨格，只对持续出现且另一窗口邻域为空的回波响应
        for (const auto &[key, hit] : from) {
            if (hit.count < window_ || to.contains(key)) continue;
            bool nearby = false;
            for (int x = -1; x <= 1 && !nearby; ++x)
                for (int y = -1; y <= 1 && !nearby; ++y)
                    for (int z = -1; z <= 1 && !nearby; ++z)
                        nearby = to.contains({key[0] + x, key[1] + y, key[2] + z});
            if (!nearby) return true;
        }
        return false;
    }

    bool KeyframeMap::ObservationGate::accept(const Keyframe &frame, bool keyframe) {
        if (!frames_) return true;
        if (keyframe || !anchor_ || shouldCreateKeyframe(*anchor_, frame.odom_pose,
                                                        0.5 / inverse_leaf_, std::numbers::pi / 360)) {
            anchor_ = frame.odom_pose;
            remaining_ = frames_;
            scans_ = 0;
            current_.clear();
            reference_.clear();
        }
        const bool collecting = remaining_ > 0;
        if (collecting && --remaining_ >= window_) return true;

        // 在连续的 odom 系比较两个窗口，回环修正不会被当成场景变化
        ++scans_;
        for (const auto &point : *frame.cloud) {
            auto &hit = current_[keyOf(frame.odom_pose.apply(point.cast<double>()) * inverse_leaf_)];
            if (hit.last != scans_) {
                hit.last = scans_;
                ++hit.count;
            }
        }
        if (scans_ < window_) return collecting;
        scans_ = 0;
        if (collecting) {
            reference_.swap(current_);
        } else if (changed(current_, reference_) || changed(reference_, current_)) {
            remaining_ = frames_;
        }
        current_.clear();
        return collecting || remaining_ > 0;
    }

    // 读取和再次命中时即时判断过期，定期回收无人再访问的体素
    void KeyframeMap::cleanup(zlio::Time now) {
        if (now - last_cleanup_ < timeout_) return;
        std::erase_if(voxels_, [&](const auto &item) { return expired(item.second, now); });
        last_cleanup_ = now;
    }

    // 补充观测随前一个关键帧一起优化，不单独进入位姿图
    static zlio::Pose observationPose(const Keyframe &anchor, const zlio::Pose &optimized,
                                      const zlio::Pose &odom) {
        return {optimized.rotation * anchor.odom_pose.rotation.conjugate() * odom.rotation,
                optimized.apply(anchor.odom_pose.inverseApply(odom.position))};
    }

    void KeyframeMap::observe(Keyframe frame) {
        if (keys_.empty() || frame.stamp <= stamp())
            throw std::invalid_argument("补充观测缺少关键帧或时间未递增");
        const auto &anchor = frames_[keys_.back()];
        frame.map_pose = observationPose(anchor, anchor.map_pose, frame.odom_pose);
        cleanup(frame.stamp);
        project(voxels_, frame, frame.map_pose, frames_.size() + 1);
        frames_.push_back(std::move(frame));
    }

    void KeyframeMap::add(Keyframe frame) {
        cleanup(frame.stamp);
        project(voxels_, frame, frame.map_pose, frames_.size() + 1);
        record(std::move(frame), true);
    }

    std::pair<Keyframe, bool> KeyframeMap::frame(size_t index) const {
        return {frames_.at(index), std::binary_search(keys_.begin(), keys_.end(), index)};
    }

    void KeyframeMap::record(Keyframe frame, bool keyframe) {
        if (keyframe) keys_.push_back(frames_.size());
        frames_.push_back(std::move(frame));
    }

    void KeyframeMap::setPoses(const std::vector<zlio::Pose> &poses) {
        if (poses.size() != size()) throw std::invalid_argument("关键帧数量不匹配");
        for (size_t k = 0; k < size(); ++k)
            frames_[keys_[k]].map_pose = poses[k];
    }

    KeyframeMap KeyframeMap::rebuilt(std::stop_token stop) const {
        // 回环历史仅含位姿和只读点云引用，按本批最终位姿重投影一次
        if (!voxels_.empty()) throw std::logic_error("回环历史不应包含实时体素");
        KeyframeMap result(*this);
        std::vector<zlio::Pose> poses;
        poses.reserve(size());
        for (auto i : keys_) poses.push_back(frames_[i].map_pose);
        result.rebuild(poses, stop);
        return result;
    }

    void KeyframeMap::rebuild(const std::vector<zlio::Pose> &poses, std::stop_token stop) {
        if (poses.size() != size()) throw std::invalid_argument("关键帧数量不匹配");
        // 重投影全部成功后再替换，避免残留优化前的重影或半张地图
        Grid next;
        next.reserve(voxels_.size());
        for (size_t k = 0; k < size(); ++k) {
            if (stop.stop_requested()) throw std::runtime_error("取消地图重建");
            const size_t first = keys_[k], end = k + 1 < size() ? keys_[k + 1] : frames_.size();
            project(next, frames_[first], poses[k], first + 1);
            for (size_t i = first + 1; i < end; ++i) {
                if (stop.stop_requested()) throw std::runtime_error("取消地图重建");
                project(next, frames_[i], observationPose(frames_[first], poses[k], frames_[i].odom_pose), i + 1);
            }
        }
        setPoses(poses);
        if (!frames_.empty())
            std::erase_if(next, [&](const auto &item) { return expired(item.second, stamp()); });
        voxels_.swap(next);
    }

    KeyframeMap::Key KeyframeMap::keyOf(const zlio::Vec3 &cell) {
        if (!cell.allFinite() || cell.cwiseAbs().maxCoeff() >=
                                 static_cast<double>(std::numeric_limits<int64_t>::max()) - 8192)
            throw std::overflow_error("地图体素坐标溢出");
        return {static_cast<int64_t>(std::floor(cell.x())), static_cast<int64_t>(std::floor(cell.y())),
                static_cast<int64_t>(std::floor(cell.z()))};
    }

    // 三维 DDA 只检查已有体素，起点与回波前一格不作为自由空间证据
    void KeyframeMap::clearRay(Grid &grid, const zlio::Vec3 &start, const zlio::Vec3 &end,
                               size_t id) const {
        const zlio::Vec3 delta = end - start;
        const double length = delta.norm();
        if (length <= 1) return;
        const double limit = std::min(ray_cells_, length - 1) / length;
        auto key = keyOf(start);
        zlio::Vec3 next, stride;
        for (int i = 0; i < 3; ++i) {
            if (delta[i] == 0) {
                next[i] = stride[i] = std::numeric_limits<double>::infinity();
                continue;
            }
            stride[i] = 1 / std::abs(delta[i]);
            next[i] = (double(key[i]) - start[i] + (delta[i] > 0)) / delta[i];
        }
        while (next.minCoeff() < limit) {
            const double crossing = next.minCoeff();
            for (int i = 0; i < 3; ++i) {
                if (next[i] > crossing) continue;
                key[i] += delta[i] > 0 ? 1 : -1;
                next[i] += stride[i];
            }
            if (next.minCoeff() > limit) break;
            auto it = grid.find(key);
            if (it == grid.end() || it->second.last_seen == id) continue;
            it->second.last_seen = id;
            if (++it->second.misses >= clear_misses_) grid.erase(it);
        }
    }

    void KeyframeMap::project(Grid &grid, const Keyframe &frame, const zlio::Pose &pose,
                              size_t id) const {
        // 先登记所有端点，同帧命中优先于穿透，每个体素每帧最多投一票
        std::vector<zlio::Vec3> rays;
        if (ray_cells_ > 0 && id > 1) rays.reserve(frame.cloud->size());
        // 保留机体系几何，按上游单精度体素归属和双精度质心规则增量投影
        const auto rotation = pose.rotation.toRotationMatrix();
        for (const auto &point : *frame.cloud) {
            const Eigen::Vector3f world =
                (rotation * point.cast<double>() + pose.position).cast<float>();
            const zlio::Vec3 cell = (world * inverse_leaf_).cast<double>();
            auto &moment = grid[keyOf(cell)];
            if (moment.last_seen != id) {
                if (expired(moment, frame.stamp)) moment = {};
                moment.last_seen = id;
                moment.last_hit = frame.stamp;
                if (moment.hits < stable_hits_) ++moment.hits;
                moment.misses = 0;
                if (ray_cells_ > 0 && id > 1) rays.push_back(cell);
            }
            moment.sum += world.cast<double>();
            ++moment.count;
        }
        const zlio::Vec3 start = pose.apply(origin_) * inverse_leaf_;
        for (const auto &end : rays) clearRay(grid, start, end, id);
    }

    std::vector<zlio::Vec3> KeyframeMap::centroids(bool stable_only, zlio::Time now) const {
        std::vector<zlio::Vec3> points;
        points.reserve(voxels_.size());
        for (const auto &[key, moment] : voxels_)
            if (moment.hits >= (stable_only ? stable_hits_ : min_hits_) && !expired(moment, std::max(now, stamp())))
                points.push_back(moment.sum / static_cast<double>(moment.count));
        return points;
    }

    MapSnapshot KeyframeMap::snapshot() const {
        MapSnapshot result{centroids(true), {}};
        result.trajectory.reserve(size());
        for (const auto i : keys_)
            result.trajectory.emplace_back(frames_[i].stamp, frames_[i].map_pose);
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

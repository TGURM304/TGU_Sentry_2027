#pragma once

#include "world_model/observation.hpp"
#include "initial_alignment.hpp"
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <opencv2/imgcodecs.hpp>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <filesystem>
#include <stdexcept>

namespace world_model {
class StaticMap {
public:
    StaticMap(const std::filesystem::path &path, AlignmentConfig config) {
        const auto doc = YAML::LoadFile(path.string());
        const auto initial = doc["initial_pose"];
        const auto origin = doc["origin"].as<std::vector<double>>();
        resolution_ = doc["resolution"].as<double>();
        const double low = doc["free_thresh"].as<double>(), high = doc["occupied_thresh"].as<double>();
        if (origin.size() != 3 || origin[2] != 0 || initial["frame_id"].as<std::string>() != "map" ||
            initial["child_frame_id"].as<std::string>() != "base_link" ||
            doc["mode"].as<std::string>() != "trinary" || doc["negate"].as<int>() != 0 ||
            !(resolution_ > 0 && low >= 0 && low < high && high <= 1))
            throw std::runtime_error("静态地图格式与建图输出不符");
        origin_ = {origin[0], origin[1]};
        start_ = {initial["x"].as<double>(), initial["y"].as<double>()};
        yaw_ = initial["yaw"].as<double>();
        if (!origin_.allFinite() || !start_.allFinite() || !std::isfinite(yaw_ + resolution_))
            throw std::runtime_error("静态地图坐标无效");
        const auto file = path.parent_path() / doc["image"].as<std::string>();
        pixels_ = cv::imread(file.string(), cv::IMREAD_GRAYSCALE);
        if (pixels_.empty()) throw std::runtime_error("无法读取地图 " + file.string());
        for (auto &v : cv::Mat_<uchar>(pixels_)) {
            const double probability = 1 - v / 255.0;
            v = probability >= high ? 100 : probability <= low ? 0 : 255;
        }
        if (config.enabled) matcher.emplace(pixels_, resolution_, config);
    }

    // 只在新一轮 LIO 初始化时对齐，不随车体运动或回环重新锚定
    void begin(const Transform &base) {
        const double yaw = std::atan2(base.linear()(1, 0), base.linear()(0, 0));
        base_ = base.translation().head<2>();
        heading_ = yaw_ - yaw;
        if (matcher) matcher->reset();
        rotation_ = Eigen::Rotation2Dd(heading_).toRotationMatrix();
        offset_ = start_ - origin_ - rotation_ * base_;
        grid.data.clear();
    }

    bool calibrate(const nav_msgs::msg::OccupancyGrid &local) {
        const Eigen::Vector2d seed = start_ - origin_;
        if (!matcher->update(local, {base_.x(), base_.y()}, {seed.x(), seed.y()}, heading_)) return false;
        rotation_ = Eigen::Rotation2Dd(heading_ + matcher->yaw).toRotationMatrix();
        offset_ = seed + Eigen::Vector2d(matcher->shift.x, matcher->shift.y) - rotation_ * base_;
        return true;
    }

    std::optional<InitialAlignment> matcher;

    void project(const nav_msgs::msg::MapMetaData &info) {
        grid.info = info;
        if (!grid.data.empty()) return;
        grid.data.resize(size_t(info.width) * info.height, -1);
        const auto &o = info.origin.position;
        for (unsigned y = 0; y < info.height; ++y) {
            for (unsigned x = 0; x < info.width; ++x) {
                // 由实时栅格中心反查旧地图，PGM 行方向与地图纵轴相反
                const Eigen::Vector2d p(o.x + (x + 0.5) * info.resolution, o.y + (y + 0.5) * info.resolution);
                const Eigen::Vector2d q = (rotation_ * p + offset_) / resolution_;
                if (q.x() >= 0 && q.x() < pixels_.cols && q.y() >= 0 && q.y() < pixels_.rows) {
                    const auto v = pixels_.at<uchar>(pixels_.rows - 1 - int(q.y()), int(q.x()));
                    if (v != 255) grid.data[y * info.width + x] = v;
                }
            }
        }
    }

    nav_msgs::msg::OccupancyGrid grid;

private:
    cv::Mat pixels_;
    Eigen::Vector2d origin_, start_, offset_, base_;
    double heading_;
    Eigen::Matrix2d rotation_;
    double resolution_, yaw_;
};
}  // namespace world_model

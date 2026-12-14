#include "detector/corner_refiner.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include <opencv2/imgproc.hpp>

namespace auto_aim {
    namespace {
        // 光条搜索区域按装甲板外接框外扩的比例 覆盖网络框的少量偏移
        constexpr double kRoiMarginRatio = 0.15;

        struct Lightbar {
            cv::Point2f center;
            cv::Point2f top;
            cv::Point2f bottom;
            double length = 0;
            double width = 0;
        };

        // 灯条取旋转矩形的上下边中点 与装甲板角点顺序对应
        std::vector<Lightbar> find_lightbars(const cv::Mat &roi, const CornerRefinerConfig &config) {
            std::array<cv::Mat, 3> channels;
            cv::split(roi, channels);
            // 红蓝灯条的饱和颜色在单通道上仍然很亮 取三通道最大值再二值化
            cv::Mat brightness = channels[0].clone();
            for (std::size_t index = 1; index < channels.size(); ++index)
                cv::max(brightness, channels[index], brightness);
            cv::Mat binary;
            cv::threshold(brightness, binary, config.threshold, 255, cv::THRESH_BINARY);

            std::vector<std::vector<cv::Point>> contours;
            cv::findContours(binary, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
            std::vector<Lightbar> lightbars;
            for (const auto &contour: contours) {
                if (contour.size() < 4) continue;
                std::array<cv::Point2f, 4> points;
                cv::minAreaRect(contour).points(points.data());
                std::sort(points.begin(), points.end(),
                          [](const cv::Point2f &left, const cv::Point2f &right) {
                              return left.y < right.y;
                          });
                Lightbar lightbar;
                lightbar.top = (points[0] + points[1]) * 0.5F;
                lightbar.bottom = (points[2] + points[3]) * 0.5F;
                lightbar.center = (lightbar.top + lightbar.bottom) * 0.5F;
                lightbar.length = cv::norm(lightbar.bottom - lightbar.top);
                lightbar.width = cv::norm(points[0] - points[1]);
                if (lightbar.width <= 0 || lightbar.length < config.min_lightbar_length) continue;
                const double ratio = lightbar.length / lightbar.width;
                if (ratio <= config.min_lightbar_ratio || ratio >= config.max_lightbar_ratio)
                    continue;
                // 灯条长轴应接近图像竖直方向 上下点按 y 排序后夹角落在 ±π 内
                const double angle = std::atan2(lightbar.bottom.y - lightbar.top.y,
                                                lightbar.bottom.x - lightbar.top.x);
                const double angle_error = std::abs(
                    std::remainder(angle - CV_PI / 2, 2 * CV_PI));
                if (angle_error > config.max_angle_error_rad) continue;
                lightbars.push_back(lightbar);
            }
            return lightbars;
        }
    } // namespace

    std::array<cv::Point2f, 4> refine_corners(const cv::Mat &bgr_image,
                                              const std::array<cv::Point2f, 4> &corners,
                                              const CornerRefinerConfig &config) {
        if (!config.enabled || bgr_image.empty() || bgr_image.type() != CV_8UC3) return corners;
        for (const auto &corner: corners) {
            if (!std::isfinite(corner.x) || !std::isfinite(corner.y)) return corners;
            if (corner.x < 0 || corner.y < 0 || corner.x >= bgr_image.cols ||
                corner.y >= bgr_image.rows)
                return corners;
        }
        // 搜索区域由网络框外扩得到 固定大小的装甲板在该区域内只有两条灯条
        const auto box = cv::boundingRect(std::vector<cv::Point2f>(corners.begin(), corners.end()));
        const int margin = cvRound(kRoiMarginRatio * std::max(box.width, box.height)) + 2;
        const cv::Rect roi = (cv::Rect(box.x - margin, box.y - margin,
                                       box.width + 2 * margin, box.height + 2 * margin) &
                              cv::Rect(0, 0, bgr_image.cols, bgr_image.rows));
        if (roi.width < 4 || roi.height < 4) return corners;

        const auto lightbars = find_lightbars(bgr_image(roi), config);
        if (lightbars.size() < 2) return corners;

        // 灯条位于搜索区域内 比较前统一换算到区域坐标
        const cv::Point2f roi_origin(static_cast<float>(roi.x), static_cast<float>(roi.y));
        const cv::Point2f left_mid = (corners[0] + corners[3]) * 0.5F - roi_origin;
        const cv::Point2f right_mid = (corners[1] + corners[2]) * 0.5F - roi_origin;
        const double armor_width = cv::norm(corners[1] - corners[0]);
        if (armor_width <= 0) return corners;
        const double max_offset = config.max_center_offset_ratio * armor_width;
        const cv::Point2f top_edge = corners[1] - corners[0];
        const double edge_angle = std::atan2(top_edge.y, top_edge.x);

        double best_score = 0;
        const Lightbar *best_left = nullptr;
        const Lightbar *best_right = nullptr;
        for (const auto &left: lightbars) {
            for (const auto &right: lightbars) {
                if (left.center.x >= right.center.x) continue;
                const double left_distance = cv::norm(left.center - left_mid);
                const double right_distance = cv::norm(right.center - right_mid);
                if (left_distance > max_offset || right_distance > max_offset) continue;
                // 两条灯条长度接近且连线与装甲板顶边方向一致才算同一块板
                const double side_ratio = std::max(left.length, right.length) /
                                          std::min(left.length, right.length);
                if (side_ratio > config.max_side_ratio) continue;
                const cv::Point2f across = right.center - left.center;
                const double roll_error = std::abs(std::remainder(
                    std::atan2(across.y, across.x) - edge_angle, 2 * CV_PI));
                if (roll_error > config.max_roll_error_rad) continue;
                const double score = left_distance + right_distance;
                if (best_left && score >= best_score) continue;
                best_score = score;
                best_left = &left;
                best_right = &right;
            }
        }
        if (!best_left) return corners;
        // 灯条端点替代网络角点 只保留灯条图像上可直接观测的四个点
        return {
            best_left->top + roi_origin, best_right->top + roi_origin,
            best_right->bottom + roi_origin, best_left->bottom + roi_origin
        };
    }

    void refine_detections(const cv::Mat &bgr_image, std::vector<ArmorDetection> &detections,
                           const CornerRefinerConfig &config) {
        if (!config.enabled) return;
        for (auto &detection: detections)
            detection.corners = refine_corners(bgr_image, detection.corners, config);
    }
} // namespace auto_aim

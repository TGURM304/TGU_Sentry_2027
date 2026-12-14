#pragma once

#include <array>
#include <vector>

#include <opencv2/core.hpp>

#include "detector/detector.hpp"

namespace auto_aim {
    // 角点依次为左上 右上 右下 左下 与网络关键点含义一致
    // 找不到可信灯条时返回原角点 不做部分修正
    std::array<cv::Point2f, 4> refine_corners(const cv::Mat &bgr_image,
                                              const std::array<cv::Point2f, 4> &corners,
                                              const CornerRefinerConfig &config);

    // 逐块修正角点 原地改写检测结果
    void refine_detections(const cv::Mat &bgr_image, std::vector<ArmorDetection> &detections,
                           const CornerRefinerConfig &config);
} // namespace auto_aim

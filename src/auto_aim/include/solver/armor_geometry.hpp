#pragma once

#include <cmath>
#include <optional>

#include <opencv2/core.hpp>

namespace auto_aim {
    inline std::optional<double> face_yaw_camera(const cv::Matx33d &rotation_camera_armor) {
        const cv::Vec3d outward = rotation_camera_armor * cv::Vec3d(1, 0, 0);
        if (std::hypot(outward[0], outward[1]) <= 0.1) return std::nullopt;
        return std::atan2(outward[1], outward[0]);
    }
} // namespace auto_aim

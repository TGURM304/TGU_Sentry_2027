#include "solver/pose_solver.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace auto_aim {
    namespace {
        // 光学坐标 X 右 Y 下 Z 前，相机机体系 X 前 Y 左 Z 上
        const cv::Matx33d optical_to_camera(0, 0, 1, -1, 0, 0, 0, -1, 0);
        // PnP 矩形坐标 X 右 Y 下 Z 指向板内
        // 装甲板坐标 X 朝受击面外侧 Y 朝观察者右侧 Z 朝上
        const cv::Matx33d pnp_from_armor(0, 1, 0, 0, 0, -1, -1, 0, 0);

        std::vector<cv::Point3f> armor_points(double width, double height) {
            const float half_width = static_cast<float>(width / 2);
            const float half_height = static_cast<float>(height / 2);
            return {
                {-half_width, -half_height, 0}, {half_width, -half_height, 0},
                {half_width, half_height, 0}, {-half_width, half_height, 0}
            };
        }

        bool finite(const cv::Vec3d &value) {
            return std::all_of(std::begin(value.val), std::end(value.val),
                               [](double x) { return std::isfinite(x); });
        }

        std::optional<ArmorPose> evaluate_pose(
            const ArmorDetection &detection, const std::vector<cv::Point3f> &points,
            const std::vector<cv::Point2f> &observed, const PoseSolverConfig &config,
            const cv::Vec3d &rvec, const cv::Vec3d &tvec) {
            if (!finite(rvec) || !finite(tvec) || tvec[2] <= 0) return std::nullopt;
            cv::Matx33d rotation_optical;
            cv::Rodrigues(rvec, rotation_optical);
            if (!std::all_of(std::begin(rotation_optical.val), std::end(rotation_optical.val),
                             [](double value) { return std::isfinite(value); }))
                return std::nullopt;
            const cv::Matx33d rotation_camera_armor =
                    optical_to_camera * rotation_optical * pnp_from_armor;
            const cv::Vec3d position_camera_m = optical_to_camera * tvec;
            const cv::Vec3d outward = rotation_camera_armor * cv::Vec3d(1, 0, 0);
            if (outward.dot(-position_camera_m) <= 0) return std::nullopt;
            for (const auto &point: points) {
                const cv::Vec3d corner = rotation_optical * cv::Vec3d(point.x, point.y, 0) + tvec;
                if (corner[2] <= 0) return std::nullopt;
            }

            std::vector<cv::Point2f> projected;
            cv::projectPoints(points, rvec, tvec, config.camera_matrix, config.distortion, projected);
            ArmorPose pose;
            pose.detection = detection;
            pose.position_camera_m = position_camera_m;
            double squared_error = 0;
            for (std::size_t i = 0; i < projected.size(); ++i) {
                if (!std::isfinite(projected[i].x) || !std::isfinite(projected[i].y))
                    return std::nullopt;
                pose.projected_corners[i] = projected[i];
                const cv::Point2f difference = projected[i] - observed[i];
                squared_error += difference.dot(difference);
            }
            pose.reprojection_rms_px = std::sqrt(squared_error / projected.size());
            const double image_width_px = std::max(
                cv::norm(observed[1] - observed[0]),
                cv::norm(observed[2] - observed[3]));
            // 近距离角点误差随装甲板像素宽度放大
            const double allowed_rms_px = std::max(
                config.max_reprojection_rms_px, image_width_px * config.max_reprojection_rms_ratio);
            if (!std::isfinite(pose.reprojection_rms_px) ||
                pose.reprojection_rms_px > allowed_rms_px)
                return std::nullopt;
            cv::Rodrigues(rotation_camera_armor, pose.rotation_vector);
            if (std::hypot(outward[0], outward[1]) > 0.1)
                pose.yaw_camera_rad = std::atan2(outward[1], outward[0]);
            return pose;
        }
    }

    PoseSolver::PoseSolver(PoseSolverConfig config) : config_(config) {
        const auto finite_positive = [](double value) {
            return std::isfinite(value) && value > 0;
        };
        if (config_.image_size.width <= 0 || config_.image_size.height <= 0 ||
            !finite_positive(config_.camera_matrix(0, 0)) ||
            !finite_positive(config_.camera_matrix(1, 1)) ||
            !finite_positive(config_.small_armor_width_m) ||
            !finite_positive(config_.big_armor_width_m) ||
            !finite_positive(config_.lightbar_length_m) ||
            !finite_positive(config_.max_reprojection_rms_px) ||
            !std::isfinite(config_.max_reprojection_rms_ratio) ||
            config_.max_reprojection_rms_ratio < 0 ||
            config_.max_reprojection_rms_ratio > 1 ||
            !std::all_of(std::begin(config_.camera_matrix.val), std::end(config_.camera_matrix.val),
                         [](double value) { return std::isfinite(value); }) ||
            !std::all_of(std::begin(config_.distortion.val), std::end(config_.distortion.val),
                         [](double value) { return std::isfinite(value); }) ||
            config_.camera_matrix(2, 2) != 1.0)
            throw std::invalid_argument("Invalid pose solver calibration or armor dimensions");

        small_points_ = armor_points(config_.small_armor_width_m, config_.lightbar_length_m);
        big_points_ = armor_points(config_.big_armor_width_m, config_.lightbar_length_m);
    }

    std::vector<ArmorPose> PoseSolver::solve(
        const std::vector<ArmorDetection> &detections, cv::Size image_size) const {
        if (image_size != config_.image_size)
            throw std::invalid_argument("Camera image size does not match pose solver calibration");

        std::vector<ArmorPose> result;
        result.reserve(detections.size());
        for (const auto &detection: detections) {
            if (detection.type == ArmorType::unknown) continue;
            const auto &points = detection.type == ArmorType::big ? big_points_ : small_points_;
            const std::vector<cv::Point2f> observed(detection.corners.begin(), detection.corners.end());
            if (!std::all_of(observed.begin(), observed.end(), [](const auto &point) {
                return std::isfinite(point.x) && std::isfinite(point.y);
            }))
                continue;
            const cv::Mat contour(4, 1, CV_32FC2, const_cast<cv::Point2f *>(observed.data()));
            if (cv::contourArea(contour) <= 0 || !cv::isContourConvex(contour)) continue;

            try {
                // IPPE 的两个平面解分别优化，按正面朝向和重投影误差选择
                std::vector<cv::Mat> rotations, translations;
                if (cv::solvePnPGeneric(points, observed, config_.camera_matrix,
                                        config_.distortion, rotations, translations,
                                        false, cv::SOLVEPNP_IPPE) <= 0)
                    continue;
                std::optional<ArmorPose> best;
                std::optional<ArmorPose> alternative;
                for (std::size_t i = 0; i < rotations.size(); ++i) {
                    cv::Vec3d rvec = rotations[i], tvec = translations[i];
                    cv::Vec3d refined_rotation = rvec, refined_translation = tvec;
                    try {
                        cv::solvePnPRefineLM(points, observed, config_.camera_matrix,
                                             config_.distortion, refined_rotation, refined_translation);
                    } catch (const cv::Exception &) {
                        // 优化失败时评估 IPPE 初值
                    }
                    auto candidate = evaluate_pose(detection, points, observed, config_,
                                                   refined_rotation, refined_translation);
                    if (!candidate)
                        candidate = evaluate_pose(detection, points, observed, config_, rvec, tvec);
                    if (!candidate) continue;
                    if (!best || candidate->reprojection_rms_px < best->reprojection_rms_px) {
                        alternative = std::move(best);
                        best = std::move(candidate);
                    } else if (!alternative ||
                               candidate->reprojection_rms_px < alternative->reprojection_rms_px) {
                        alternative = std::move(candidate);
                    }
                }
                if (!best) continue;
                if (alternative) {
                    best->alternative = AlternativePose{
                        alternative->position_camera_m, alternative->rotation_vector,
                        alternative->projected_corners, alternative->reprojection_rms_px,
                        alternative->yaw_camera_rad
                    };
                }
                result.push_back(std::move(*best));
            } catch (const cv::Exception &) {
                // 单个装甲板失败不影响同帧其他目标
            }
        }
        return result;
    }
}

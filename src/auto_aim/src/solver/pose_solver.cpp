#include "solver/pose_solver.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace auto_aim {
    namespace {
        // 光学坐标 X 右 Y 下 Z 前转换为机体坐标 X 前 Y 左 Z 上
        const cv::Matx33d optical_to_camera{0, 0, 1,
                                             -1, 0, 0,
                                              0, -1, 0};

        std::vector<cv::Point3f> armor_points(double width, double height) {
            const float half_width = static_cast<float>(width / 2);
            const float half_height = static_cast<float>(height / 2);
            return {
                {
                    -half_width,
                    -half_height, 0
                },
                {half_width, -half_height, 0},
                {half_width, half_height, 0},
                {-half_width, half_height, 0}
            };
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
            const std::vector<cv::Point2f> image_points(detection.corners.begin(), detection.corners.end());
            if (!std::all_of(image_points.begin(), image_points.end(), [](const cv::Point2f &point) {
                return std::isfinite(point.x) && std::isfinite(point.y);
            }))
                continue;
            const cv::Mat contour(4, 1, CV_32FC2, const_cast<cv::Point2f *>(image_points.data()));
            if (cv::contourArea(contour) <= 0 || !cv::isContourConvex(contour)) continue;

            ArmorPose pose;
            pose.detection = detection;
            try {
                cv::Vec3d rotation_optical;
                cv::Vec3d position_optical_m;
                if (!cv::solvePnP(points, image_points, config_.camera_matrix, config_.distortion,
                                  rotation_optical, position_optical_m, false, cv::SOLVEPNP_IPPE))
                    continue;
                // 平面 PnP 给出初值后优化重投影误差，再按同一门限筛选
                cv::solvePnPRefineLM(points, image_points, config_.camera_matrix, config_.distortion,
                                     rotation_optical, position_optical_m);
                if (!std::all_of(std::begin(rotation_optical.val), std::end(rotation_optical.val),
                                 [](double value) { return std::isfinite(value); }) ||
                    !std::all_of(std::begin(position_optical_m.val), std::end(position_optical_m.val),
                                 [](double value) { return std::isfinite(value); }) ||
                    position_optical_m[2] <= 0)
                    continue;

                std::vector<cv::Point2f> projected;
                cv::projectPoints(points, rotation_optical, position_optical_m,
                                  config_.camera_matrix, config_.distortion, projected);
                double squared_error = 0;
                for (std::size_t index = 0; index < projected.size(); ++index) {
                    pose.projected_corners[index] = projected[index];
                    const cv::Point2f difference = projected[index] - image_points[index];
                    squared_error += difference.dot(difference);
                }
                pose.reprojection_rms_px = std::sqrt(squared_error / projected.size());
                if (!std::isfinite(pose.reprojection_rms_px) ||
                    pose.reprojection_rms_px > config_.max_reprojection_rms_px)
                    continue;
                pose.position_camera_m = optical_to_camera * position_optical_m;
                cv::Matx33d rotation_matrix_optical;
                cv::Rodrigues(rotation_optical, rotation_matrix_optical);
                cv::Rodrigues(optical_to_camera * rotation_matrix_optical, pose.rotation_vector);
                result.push_back(std::move(pose));
            } catch (const cv::Exception &) {
                // 单个装甲板的退化几何不影响同帧其他目标
                continue;
            }
        }
        return result;
    }
}

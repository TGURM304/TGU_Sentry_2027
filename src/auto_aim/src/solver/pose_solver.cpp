#include "solver/pose_solver.hpp"
#include "solver/armor_geometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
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
                {-half_width, -half_height, 0},
                {half_width, -half_height, 0},
                {half_width, half_height, 0},
                {-half_width, half_height, 0}
            };
        }

        bool finite(const cv::Vec3d &value) {
            return std::all_of(std::begin(value.val), std::end(value.val),
                               [](double x) { return std::isfinite(x); });
        }

        std::optional<ArmorPose> evaluate_pose(const ArmorDetection &detection,
                                               const std::vector<cv::Point3f> &points,
                                               const std::vector<cv::Point2f> &observed,
                                               const PoseSolverConfig &config,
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
            cv::projectPoints(points, rvec, tvec, config.camera_matrix, config.distortion,
                              projected);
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
            const double image_width_px =
                    std::max(cv::norm(observed[1] - observed[0]), cv::norm(observed[2] - observed[3]));
            // 近距离角点误差随装甲板像素宽度放大
            const double allowed_rms_px = std::max(
                config.max_reprojection_rms_px, image_width_px * config.max_reprojection_rms_ratio);
            if (!std::isfinite(pose.reprojection_rms_px) ||
                pose.reprojection_rms_px > allowed_rms_px)
                return std::nullopt;
            cv::Rodrigues(rotation_camera_armor, pose.rotation_vector);
            pose.yaw_camera_rad = face_yaw_camera(rotation_camera_armor);
            return pose;
        }

        constexpr double kArmorTiltRad = 15.0 * std::numbers::pi / 180.0;

        bool finite_matrix(const cv::Matx33d &matrix) {
            return std::all_of(std::begin(matrix.val), std::end(matrix.val),
                               [](double value) { return std::isfinite(value); });
        }

        double wrap_angle(double angle) {
            return std::remainder(angle, 2.0 * std::numbers::pi);
        }

        cv::Matx33d yaw_rotation(double yaw) {
            const double c = std::cos(yaw), s = std::sin(yaw);
            return {c, -s, 0, s, c, 0, 0, 0, 1};
        }

        cv::Matx33d pitch_rotation(double pitch) {
            const double c = std::cos(pitch), s = std::sin(pitch);
            return {c, 0, s, 0, 1, 0, -s, 0, c};
        }

        bool is_balance_infantry_armor(const ArmorDetection &detection) {
            return detection.type == ArmorType::big &&
                   (detection.label == "three" || detection.label == "four" ||
                    detection.label == "five");
        }

        cv::Point2f project_optical_point(const cv::Vec3d &point_optical,
                                          const cv::Matx33d &camera_matrix,
                                          const cv::Vec<double, 5> &distortion) {
            const double inv_z = 1.0 / point_optical[2];
            const double x = point_optical[0] * inv_z;
            const double y = point_optical[1] * inv_z;
            const double r2 = x * x + y * y;
            const double r4 = r2 * r2;
            const double r6 = r4 * r2;
            const double radial = 1.0 + distortion[0] * r2 + distortion[1] * r4 +
                                  distortion[4] * r6;
            const double xy2 = 2.0 * x * y;
            const double xd = x * radial + distortion[2] * xy2 +
                              distortion[3] * (r2 + 2.0 * x * x);
            const double yd = y * radial + distortion[2] * (r2 + 2.0 * y * y) +
                              distortion[3] * xy2;
            return {
                static_cast<float>(camera_matrix(0, 0) * xd + camera_matrix(0, 1) * yd +
                                   camera_matrix(0, 2)),
                static_cast<float>(camera_matrix(1, 1) * yd + camera_matrix(1, 2))
            };
        }

        // 固定 PnP 平移和重力参考系下的装甲板倾角 一维搜索使四角点重投影距离和最小的偏航角
        void optimize_yaw_with_reference(ArmorPose &pose,
                                         const std::vector<cv::Point3f> &points,
                                         const PoseSolverConfig &config,
                                         const cv::Matx33d &rotation_reference_camera) {
            if (!finite_matrix(rotation_reference_camera) ||
                is_balance_infantry_armor(pose.detection))
                return;

            const cv::Vec3d t_optical = optical_to_camera.t() * pose.position_camera_m;
            if (t_optical[2] <= 0) return;

            const cv::Vec3d to_camera_reference =
                rotation_reference_camera * (-pose.position_camera_m);
            const double center_yaw =
                std::atan2(to_camera_reference[1], to_camera_reference[0]);
            // 常规装甲板法向向上仰 15 度 前哨站装甲板法向向下倾 15 度
            const double pitch_rad =
                pose.detection.label == "outpost" ? kArmorTiltRad : -kArmorTiltRad;
            const cv::Matx33d rotation_optical_reference =
                optical_to_camera.t() * rotation_reference_camera.t();
            const cv::Matx33d rotation_tilt_pnp =
                pitch_rotation(pitch_rad) * pnp_from_armor.t();

            std::array<cv::Vec3d, 4> object_points{};
            for (std::size_t i = 0; i < 4; ++i)
                object_points[i] = {points[i].x, points[i].y, points[i].z};

            auto evaluate_yaw = [&](double yaw,
                                    std::array<cv::Point2f, 4> *projected_out = nullptr,
                                    double *rms_out = nullptr) {
                const cv::Matx33d rotation_optical =
                    rotation_optical_reference * yaw_rotation(yaw) * rotation_tilt_pnp;
                double l1_error = 0;
                double squared_error = 0;
                for (std::size_t i = 0; i < 4; ++i) {
                    const cv::Vec3d corner_optical =
                        rotation_optical * object_points[i] + t_optical;
                    if (corner_optical[2] <= 0)
                        return std::numeric_limits<double>::infinity();
                    const cv::Point2f projected = project_optical_point(
                        corner_optical, config.camera_matrix, config.distortion);
                    if (!std::isfinite(projected.x) || !std::isfinite(projected.y))
                        return std::numeric_limits<double>::infinity();
                    if (projected_out) (*projected_out)[i] = projected;
                    const cv::Point2f diff = projected - pose.detection.corners[i];
                    const double d2 = diff.dot(diff);
                    squared_error += d2;
                    l1_error += std::sqrt(d2);
                }
                if (rms_out) *rms_out = std::sqrt(squared_error / 4.0);
                return l1_error;
            };

            constexpr double kDegToRad = std::numbers::pi / 180.0;
            double best_yaw = center_yaw;
            double best_error = std::numeric_limits<double>::infinity();
            // 1 度粗搜覆盖正负 75 度可见区 再在最优点附近按 0.1 度细搜
            for (int deg = -75; deg <= 75; ++deg) {
                const double yaw = wrap_angle(center_yaw + deg * kDegToRad);
                const double error = evaluate_yaw(yaw);
                if (error < best_error) {
                    best_error = error;
                    best_yaw = yaw;
                }
            }
            if (!std::isfinite(best_error)) return;

            const double coarse_yaw = best_yaw;
            for (int step = -10; step <= 10; ++step) {
                const double yaw = wrap_angle(coarse_yaw + step * 0.1 * kDegToRad);
                const double error = evaluate_yaw(yaw);
                if (error < best_error) {
                    best_error = error;
                    best_yaw = yaw;
                }
            }

            const cv::Matx33d rotation_camera_armor =
                rotation_reference_camera.t() * yaw_rotation(best_yaw) * pitch_rotation(pitch_rad);
            const cv::Vec3d outward = rotation_camera_armor * cv::Vec3d(1, 0, 0);
            if (outward.dot(-pose.position_camera_m) <= 0) return;

            std::array<cv::Point2f, 4> projected_corners{};
            double rms_px = 0;
            if (!std::isfinite(evaluate_yaw(best_yaw, &projected_corners, &rms_px)) ||
                !std::isfinite(rms_px))
                return;

            cv::Rodrigues(rotation_camera_armor, pose.rotation_vector);
            pose.yaw_camera_rad = face_yaw_camera(rotation_camera_armor);
            pose.projected_corners = projected_corners;
            pose.reprojection_rms_px = rms_px;
            pose.alternative.reset();
        }
    } // namespace

    PoseSolver::PoseSolver(PoseSolverConfig config) : config_(config) {
        const auto finite_positive = [](double value) { return std::isfinite(value) && value > 0; };
        if (config_.image_size.width <= 0 || config_.image_size.height <= 0 ||
            !finite_positive(config_.camera_matrix(0, 0)) ||
            !finite_positive(config_.camera_matrix(1, 1)) ||
            !finite_positive(config_.small_armor_width_m) ||
            !finite_positive(config_.big_armor_width_m) ||
            !finite_positive(config_.lightbar_length_m) ||
            !finite_positive(config_.max_reprojection_rms_px) ||
            !std::isfinite(config_.max_reprojection_rms_ratio) ||
            config_.max_reprojection_rms_ratio < 0 || config_.max_reprojection_rms_ratio > 1 ||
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
        const std::vector<ArmorDetection> &detections,
        cv::Size image_size,
        std::optional<cv::Matx33d> rotation_reference_camera) const {
        if (image_size != config_.image_size)
            throw std::invalid_argument("Camera image size does not match pose solver calibration");

        std::vector<ArmorPose> result;
        result.reserve(detections.size());
        for (const auto &detection: detections) {
            if (detection.type == ArmorType::unknown) continue;
            const auto &points = detection.type == ArmorType::big ? big_points_ : small_points_;
            const std::vector<cv::Point2f> observed(detection.corners.begin(),
                                                    detection.corners.end());
            if (!std::all_of(observed.begin(), observed.end(), [](const auto &point) {
                return std::isfinite(point.x) && std::isfinite(point.y);
            }))
                continue;
            try {
                // IPPE 的两个平面解分别优化，按正面朝向和重投影误差选择
                std::vector<cv::Mat> rotations, translations;
                if (cv::solvePnPGeneric(points, observed, config_.camera_matrix, config_.distortion,
                                        rotations, translations, false, cv::SOLVEPNP_IPPE) <= 0)
                    continue;
                std::optional<ArmorPose> best;
                std::optional<ArmorPose> alternative;
                for (std::size_t i = 0; i < rotations.size(); ++i) {
                    cv::Vec3d rvec = rotations[i], tvec = translations[i];
                    cv::Vec3d refined_rotation = rvec, refined_translation = tvec;
                    try {
                        cv::solvePnPRefineLM(points, observed, config_.camera_matrix,
                                             config_.distortion, refined_rotation,
                                             refined_translation);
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
                    best->alternative.emplace();
                    static_cast<PoseEstimate &>(*best->alternative) =
                            static_cast<const PoseEstimate &>(*alternative);
                }
                if (rotation_reference_camera)
                    optimize_yaw_with_reference(*best, points, config_,
                                                *rotation_reference_camera);
                result.push_back(std::move(*best));
            } catch (const cv::Exception &) {
                // 单个装甲板失败不影响同帧其他目标
            }
        }
        return result;
    }
} // namespace auto_aim

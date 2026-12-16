#include "debug/debug_renderer.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <opencv2/imgproc.hpp>
#include <opencv2/calib3d.hpp>

namespace auto_aim {
    namespace {
        std::string show(const std::optional<double> &n, int digits, const char *unit) {
            return n && std::isfinite(*n) ? cv::format("%.*f %s", digits, *n, unit) : "N/A";
        }

        std::string show(const std::optional<bool> &v) {
            return !v ? "N/A" : *v ? "AVAILABLE" : "UNAVAILABLE";
        }

        std::string clip(const std::string &s) {
            return s.size() > 27 ? "..." + s.substr(s.size() - 24) : s.empty() ? "N/A" : s;
        }
    } // namespace

    std::optional<cv::Vec2d> observation_angles_camera(const cv::Vec3d &position_camera_m) {
        const double x = position_camera_m[0];
        const double y = position_camera_m[1];
        const double z = position_camera_m[2];
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || x <= 0)
            return std::nullopt;
        return cv::Vec2d{std::atan2(y, x), std::atan2(z, std::hypot(x, y))};
    }

    DebugRenderer::DebugRenderer(DebugRendererConfig config) : config_(config) {
        if (config_.image_width <= 0 || config_.panel_width <= 0 ||
            !std::isfinite(config_.small_armor_width_m) || config_.small_armor_width_m <= 0 ||
            !std::isfinite(config_.small_armor_height_m) || config_.small_armor_height_m <= 0 ||
            !std::isfinite(config_.big_armor_width_m) || config_.big_armor_width_m <= 0 ||
            !std::isfinite(config_.big_armor_height_m) || config_.big_armor_height_m <= 0 ||
            !std::isfinite(config_.armor_depth_m) || config_.armor_depth_m <= 0)
            throw std::invalid_argument("Invalid debug dimensions or armor geometry");
    }

    void DebugRenderer::render(const cv::Mat &image, const std::vector<ArmorDetection> &detections,
                               const std::vector<ArmorPose> &poses, const DebugSnapshot &snapshot,
                               cv::Mat &canvas) const {
        const int height =
                image.empty()
                    ? config_.image_width * 3 / 4
                    : std::max(1, static_cast<int>(std::lround(static_cast<double>(image.rows) *
                                                               config_.image_width / image.cols)));
        canvas.create(height, config_.image_width + config_.panel_width, CV_8UC3);
        canvas.setTo(cv::Scalar(19, 22, 27));
        if (!image.empty() && snapshot.camera_connected && !snapshot.stale) {
            cv::resize(image, canvas(cv::Rect(0, 0, config_.image_width, height)),
                       {config_.image_width, height}, 0, 0, cv::INTER_AREA);
            const double sx = static_cast<double>(config_.image_width) / image.cols;
            const double sy = static_cast<double>(height) / image.rows;
            for (const auto &armor: detections) {
                const cv::Scalar color = armor.color == "red"
                                             ? cv::Scalar(60, 90, 245)
                                             : armor.color == "blue"
                                                   ? cv::Scalar(245, 160, 70)
                                                   : cv::Scalar(100, 225, 120);
                std::array<cv::Point, 4> points;
                for (std::size_t i = 0; i < 4; ++i) {
                    points[i] = {
                        static_cast<int>(std::clamp(armor.corners[i].x * sx,
                                                    -static_cast<double>(config_.image_width),
                                                    2.0 * config_.image_width)),
                        static_cast<int>(std::clamp(armor.corners[i].y * sy,
                                                    -static_cast<double>(height), 2.0 * height))
                    };
                }
                for (std::size_t i = 0; i < 4; ++i)
                    cv::line(canvas, points[i], points[(i + 1) % 4], color, 2, cv::LINE_AA);
                cv::putText(canvas,
                            clip(armor.color + " " + armor.label + " " +
                                 cv::format("%.2f", armor.confidence)),
                            points[0], cv::FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv::LINE_AA);
            }
            cv::Mat image_canvas = canvas(cv::Rect(0, 0, config_.image_width, height));
            // 前表面 X 为零，背表面沿装甲板局部负 X 延伸
            std::vector<cv::Point3d> geometry(8);
            const cv::Matx33d camera_to_optical(0, -1, 0, 0, 0, -1, 1, 0, 0);
            const cv::Scalar front_color(0, 190, 255);
            const cv::Scalar back_color(190, 135, 75);
            const cv::Scalar depth_color(150, 170, 190);
            std::vector<cv::Point2d> projected_geometry;
            for (const auto &armor: poses) {
                const double width = armor.detection.type == ArmorType::big
                                         ? config_.big_armor_width_m
                                         : config_.small_armor_width_m;
                const double armor_height = armor.detection.type == ArmorType::big
                                                ? config_.big_armor_height_m
                                                : config_.small_armor_height_m;
                const double half_width = width / 2;
                const double half_height = armor_height / 2;
                const double back = -config_.armor_depth_m;
                geometry[0] = {0, -half_width, half_height};
                geometry[1] = {0, half_width, half_height};
                geometry[2] = {0, half_width, -half_height};
                geometry[3] = {0, -half_width, -half_height};
                geometry[4] = {back, -half_width, half_height};
                geometry[5] = {back, half_width, half_height};
                geometry[6] = {back, half_width, -half_height};
                geometry[7] = {back, -half_width, -half_height};

                // 位姿保存于前左上相机系，投影前转换回 OpenCV 光学坐标系
                cv::Matx33d rotation_camera;
                cv::Rodrigues(armor.rotation_vector, rotation_camera);
                const cv::Matx33d rotation_optical = camera_to_optical * rotation_camera;
                const cv::Vec3d translation_optical = camera_to_optical * armor.position_camera_m;
                const bool geometry_in_front =
                        std::all_of(geometry.begin(), geometry.end(), [&](const cv::Point3d &point) {
                            const cv::Vec3d optical =
                                    rotation_optical * cv::Vec3d(point.x, point.y, point.z) +
                                    translation_optical;
                            return std::isfinite(optical[2]) && optical[2] > 0;
                        });
                if (geometry_in_front) {
                    cv::Vec3d rotation_vector;
                    cv::Rodrigues(rotation_optical, rotation_vector);
                    cv::projectPoints(geometry, rotation_vector, translation_optical,
                                      config_.camera_matrix, config_.distortion,
                                      projected_geometry);
                    std::array<cv::Point, 8> pixels;
                    bool drawable = true;
                    for (std::size_t i = 0; i < pixels.size(); ++i) {
                        const double x = projected_geometry[i].x * sx;
                        const double y = projected_geometry[i].y * sy;
                        // 跳过极端投影，避免浮点转整数溢出
                        if (!std::isfinite(x) || !std::isfinite(y) || std::abs(x) > 1e6 ||
                            std::abs(y) > 1e6) {
                            drawable = false;
                            break;
                        }
                        pixels[i] = {cvRound(x), cvRound(y)};
                    }
                    if (drawable) {
                        for (int i = 0; i < 4; ++i) {
                            const int next = (i + 1) % 4;
                            cv::line(image_canvas, pixels[i + 4], pixels[next + 4], back_color, 1,
                                     cv::LINE_AA);
                            cv::line(image_canvas, pixels[i], pixels[i + 4], depth_color, 1,
                                     cv::LINE_AA);
                        }
                        for (int i = 0; i < 4; ++i)
                            cv::line(image_canvas, pixels[i], pixels[(i + 1) % 4], front_color, 2,
                                     cv::LINE_AA);
                    }
                }
                for (const auto &point: armor.projected_corners)
                    cv::circle(canvas,
                               {static_cast<int>(point.x * sx), static_cast<int>(point.y * sy)}, 3,
                               {255, 255, 255}, -1, cv::LINE_AA);
                const auto anchor = armor.detection.corners[3];
                std::string pose_label =
                        cv::format("X %.2f Y %.2f Z %.2f m RMS %.1f px", armor.position_camera_m[0],
                                   armor.position_camera_m[1], armor.position_camera_m[2],
                                   armor.reprojection_rms_px);
                if (armor.yaw_camera_rad)
                    pose_label +=
                            cv::format(" Face yaw %.1f deg", *armor.yaw_camera_rad * 180 / CV_PI);
                cv::putText(
                    canvas, pose_label,
                    {static_cast<int>(anchor.x * sx), static_cast<int>((anchor.y + 24) * sy)},
                    cv::FONT_HERSHEY_SIMPLEX, 0.45, {255, 255, 255}, 1, cv::LINE_AA);
            }
            if (snapshot.selected_motion) {
                const auto &motion = *snapshot.selected_motion;
                const double speed = cv::norm(motion.velocity_camera_mps);
                const cv::Vec3d end = motion.center_camera_m +
                    motion.velocity_camera_mps * 0.05;
                if (motion.center_camera_m[0] > 0 && end[0] > 0 &&
                    std::isfinite(speed) &&
                    std::all_of(motion.center_camera_m.val,
                                motion.center_camera_m.val + 3,
                                [](double value) { return std::isfinite(value); }) &&
                    std::all_of(end.val, end.val + 3,
                                [](double value) { return std::isfinite(value); })) {
                    const cv::Vec3d optical_center = camera_to_optical * motion.center_camera_m;
                    const cv::Vec3d optical_end = camera_to_optical * end;
                    std::vector<cv::Point3d> points{
                        cv::Point3d(optical_center), cv::Point3d(optical_end)};
                    std::vector<cv::Point2d> projected;
                    cv::projectPoints(points, cv::Vec3d{}, cv::Vec3d{},
                                      config_.camera_matrix, config_.distortion, projected);
                    const cv::Point2d origin(projected[0].x * sx, projected[0].y * sy);
                    const cv::Point2d direction(projected[1].x * sx - origin.x,
                                               projected[1].y * sy - origin.y);
                    if (std::isfinite(origin.x) && std::isfinite(origin.y) &&
                        std::abs(origin.x) < 1e6 && std::abs(origin.y) < 1e6 &&
                        std::isfinite(direction.x) && std::isfinite(direction.y)) {
                        const cv::Scalar color(50, 240, 250);
                        const cv::Point start(cvRound(origin.x), cvRound(origin.y));
                        cv::Point tip = start;
                        // 方向由相机投影给出 长度按三维速度固定比例换算
                        if (speed >= 0.05 && cv::norm(direction) > 1e-3) {
                            const double length = speed * 30.0 * config_.image_width / 960;
                            const cv::Point2d unit = direction * (length / cv::norm(direction));
                            if (std::abs(unit.x) < 1e6 && std::abs(unit.y) < 1e6) {
                                tip = {cvRound(origin.x + unit.x), cvRound(origin.y + unit.y)};
                                cv::arrowedLine(image_canvas, start, tip, color, 2,
                                                cv::LINE_AA, 0, 0.25);
                            }
                        }
                    }
                }
            }
            // 模型板位和未来瞄准板使用图像时刻相机坐标系投影
            const auto draw_model = [&](const DebugModelArmor &armor,
                                        const cv::Scalar &color, int thickness,
                                        const std::string &label) {
                const double width = armor.type == ArmorType::big
                    ? config_.big_armor_width_m : config_.small_armor_width_m;
                const double armor_height = armor.type == ArmorType::big
                    ? config_.big_armor_height_m : config_.small_armor_height_m;
                const cv::Vec3d side = armor.side_camera * (width / 2);
                const cv::Vec3d up = armor.up_camera * (armor_height / 2);
                const std::array<cv::Vec3d, 4> corners = {
                    armor.center_camera_m - side + up,
                    armor.center_camera_m + side + up,
                    armor.center_camera_m + side - up,
                    armor.center_camera_m - side - up
                };
                std::vector<cv::Point3d> optical;
                optical.reserve(corners.size());
                for (const auto &corner : corners) {
                    if (corner[0] <= 0) return;
                    const cv::Vec3d point = camera_to_optical * corner;
                    optical.emplace_back(point[0], point[1], point[2]);
                }
                std::vector<cv::Point2d> projected;
                cv::projectPoints(optical, cv::Vec3d{}, cv::Vec3d{},
                                  config_.camera_matrix, config_.distortion, projected);
                std::vector<cv::Point> pixels;
                for (const auto &point : projected) {
                    const double x = point.x * sx;
                    const double y = point.y * sy;
                    if (!std::isfinite(x) || !std::isfinite(y) ||
                        std::abs(x) > 1e6 || std::abs(y) > 1e6) return;
                    pixels.emplace_back(cvRound(x), cvRound(y));
                }
                cv::polylines(image_canvas, pixels, true, color, thickness, cv::LINE_AA);
                const cv::Point center = (pixels[0] + pixels[2]) / 2;
                cv::putText(image_canvas, label, center + cv::Point(5, -5),
                            cv::FONT_HERSHEY_SIMPLEX, 0.46, color, 1, cv::LINE_AA);
            };
            for (const auto &armor : snapshot.model_armors) {
                draw_model(armor,
                           armor.selected ? cv::Scalar(80, 245, 90) : cv::Scalar(220, 190, 40),
                           armor.selected ? 2 : 1, "#" + std::to_string(armor.number));
            }
            if (snapshot.predicted_armor)
                draw_model(*snapshot.predicted_armor, cv::Scalar(210, 70, 255), 2,
                           snapshot.prediction_horizon_s
                               ? cv::format("PRED +%.0fms",
                                            *snapshot.prediction_horizon_s * 1000)
                               : "PRED");
            if (!snapshot.model_armors.empty()) {
                cv::rectangle(image_canvas, cv::Rect(8, 8, 300, 59),
                              cv::Scalar(22, 24, 27), -1);
                cv::putText(image_canvas, "PNP orange   MODEL cyan   PRED magenta",
                            {15, 27}, cv::FONT_HERSHEY_SIMPLEX, 0.42,
                            cv::Scalar(235, 235, 235), 1, cv::LINE_AA);
                const std::string model_info = snapshot.model_radius_forward_m &&
                    snapshot.model_radius_lateral_m && snapshot.model_yaw_rate_radps
                    ? cv::format("%zu boards   Rf %.2fm   Rl %.2fm   yaw %.1fdeg/s",
                                 snapshot.model_armors.size(),
                                 *snapshot.model_radius_forward_m,
                                 *snapshot.model_radius_lateral_m,
                                 *snapshot.model_yaw_rate_radps * 180 / CV_PI)
                    : "MODEL N/A";
                cv::putText(image_canvas, model_info, {15, 52},
                            cv::FONT_HERSHEY_SIMPLEX, 0.48,
                            cv::Scalar(235, 235, 235), 1, cv::LINE_AA);
            }
        } else {
            cv::putText(canvas,
                        !snapshot.camera_connected
                            ? "CAMERA DISCONNECTED"
                            : snapshot.stale
                                  ? "IMAGE STALE"
                                  : "NO IMAGE",
                        {36, height / 2}, cv::FONT_HERSHEY_SIMPLEX, 1.0, {80, 170, 255}, 2,
                        cv::LINE_AA);
        }
        const int left = config_.image_width + 14;
        int y = 24;
        const int row_height = std::max(16, std::min(23, height / 38));
        const double font = std::max(0.30, std::min(0.42, config_.panel_width / 760.0));
        auto title = [&](const char *name) {
            y += 8;
            if (y <= height - 6)
                cv::putText(canvas, name, {left, y}, cv::FONT_HERSHEY_SIMPLEX, font + 0.10,
                            {245, 195, 100}, 1, cv::LINE_AA);
            y += row_height;
        };
        auto row = [&](const char *name, const std::string &data,
                       const cv::Scalar &value_color = {235, 240, 245}) {
            if (y <= height - 6) {
                cv::putText(canvas, name, {left, y}, cv::FONT_HERSHEY_SIMPLEX, font,
                            {170, 180, 190}, 1, cv::LINE_AA);
                cv::putText(canvas, clip(data), {left + config_.panel_width / 3, y},
                            cv::FONT_HERSHEY_SIMPLEX, font, value_color, 1, cv::LINE_AA);
            }
            y += row_height;
        };
        if (config_.show_status) {
            title("SYSTEM STATUS");
            row("Camera", snapshot.camera_connected ? "CONNECTED" : "DISCONNECTED");
            row("IMU", show(snapshot.imu_available));
            row("Extrinsics", show(snapshot.extrinsics_available));
            row("Processing", snapshot.processing_state);
            row("Error", snapshot.current_error);
        }
        title("OBSERVATION @ FRAME TIME");
        row("Track",
            snapshot.selected_track_id ? std::to_string(*snapshot.selected_track_id) : "N/A");
        row("Observed", !snapshot.selected_observed
                            ? "N/A"
                            : *snapshot.selected_observed
                                  ? "YES"
                                  : "NO");
        row("Speed", snapshot.selected_motion
                ? cv::format("%.2f m/s  yellow",
                             cv::norm(snapshot.selected_motion->velocity_camera_mps))
                : "N/A");
        const auto &angles = snapshot.observed_yaw_pitch_rad;
        // 整车 IMM 当前主导模型 名称为匀速或匀加速与匀速角速度或匀角加速度的组合
        row("IMM", snapshot.imm_mode
                ? cv::format("%s %.0f%%", snapshot.imm_mode->name.c_str(),
                             snapshot.imm_mode->probability * 100)
                : "N/A");
        row("Yaw +left", angles ? cv::format("%+.1f deg", (*angles)[0] * 180 / CV_PI) : "N/A");
        row("Pitch +up", angles ? cv::format("%+.1f deg", (*angles)[1] * 180 / CV_PI) : "N/A");
        row("Frame", "camera X forward");
        row("Stamp", snapshot.image_timestamp);
        title("FIRE CONTROL");
        if (snapshot.fire_control) {
            const auto &fire = *snapshot.fire_control;
            const std::string state = !fire.enabled
                ? "DISABLED"
                : fire.permitted
                      ? (fire.missed_frames > 0 ? "FIRE (PRED)" : "FIRE")
                      : "HOLD";
            const cv::Scalar state_color = !fire.enabled
                ? cv::Scalar(160, 165, 175)
                : fire.permitted
                      ? (fire.missed_frames > 0 ? cv::Scalar(80, 220, 250)
                                                : cv::Scalar(90, 235, 110))
                      : cv::Scalar(95, 145, 245);
            row("State", state, state_color);
            row("Reason", fire.reason);
            row("Err Y/P", fire.error_yaw_pitch_rad
                               ? cv::format("%+.1f / %+.1f deg",
                                            (*fire.error_yaw_pitch_rad)[0] * 180 / CV_PI,
                                            (*fire.error_yaw_pitch_rad)[1] * 180 / CV_PI)
                               : "N/A");
            row("Tol / Miss", fire.tolerance_rad
                                  ? cv::format("%.1f deg / %zu",
                                               *fire.tolerance_rad * 180 / CV_PI,
                                               fire.missed_frames)
                                  : cv::format("N/A / %zu", fire.missed_frames));
        } else {
            row("State", "N/A");
            row("Reason", "N/A");
            row("Err Y/P", "N/A");
            row("Tol / Miss", "N/A");
        }
        if (config_.show_performance) {
            title("PERFORMANCE");
            row("Camera FPS", show(snapshot.camera_fps, 1, "fps"));
            row("Process FPS", show(snapshot.processing_fps, 1, "fps"));
            row("Debug FPS", show(snapshot.debug_fps, 1, "fps"));
            row("Process time", show(snapshot.processing_ms, 2, "ms"));
            row("Detect", show(snapshot.detect_ms, 2, "ms"));
            row("Pose", show(snapshot.pose_ms, 2, "ms"));
            row("Track+aim", show(snapshot.track_and_aim_ms, 2, "ms"));
            row("Image age", show(snapshot.image_age_ms, 1, "ms"));
            row("Overwritten", std::to_string(snapshot.replaced_frames));
            row("Failures", std::to_string(snapshot.failed_frames));
        }
        if (config_.show_diagnostics) {
            title("DIAGNOSTICS");
            row("Read timeout", std::to_string(snapshot.read_timeouts));
            row("Reconnects", std::to_string(snapshot.reconnects));
            row("JPEG failures", std::to_string(snapshot.encode_failures));
            row("Stale", snapshot.stale ? "YES" : "NO");
            row("Last error", snapshot.last_error);
        }
    }
} // namespace auto_aim

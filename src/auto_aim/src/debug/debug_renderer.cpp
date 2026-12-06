#include "debug/debug_renderer.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <opencv2/imgproc.hpp>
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
}
DebugRenderer::DebugRenderer(DebugRendererConfig config) : config_(config) {
    if (config_.image_width <= 0 || config_.panel_width <= 0)
        throw std::invalid_argument("Debug dimensions must be positive");
}
void DebugRenderer::render(const cv::Mat &image, const std::vector<ArmorDetection> &detections,
                           const std::vector<ArmorPose> &poses, const DebugSnapshot &snapshot,
                           cv::Mat &canvas) const {
    const int height = image.empty() ? config_.image_width * 3 / 4 :
        std::max(1, static_cast<int>(std::lround(
            static_cast<double>(image.rows) * config_.image_width / image.cols)));
    canvas.create(height, config_.image_width + config_.panel_width, CV_8UC3);
    canvas.setTo(cv::Scalar(19, 22, 27));
    if (!image.empty() && snapshot.camera_connected && !snapshot.stale) {
        cv::resize(image, canvas(cv::Rect(0, 0, config_.image_width, height)),
                   {config_.image_width, height}, 0, 0, cv::INTER_AREA);
        const double sx = static_cast<double>(config_.image_width) / image.cols;
        const double sy = static_cast<double>(height) / image.rows;
        for (const auto &armor : detections) {
            const cv::Scalar color = armor.color == "red" ? cv::Scalar(60, 90, 245) :
                armor.color == "blue" ? cv::Scalar(245, 160, 70) : cv::Scalar(100, 225, 120);
            std::array<cv::Point, 4> points;
            for (std::size_t i = 0; i < 4; ++i) {
                points[i] = {static_cast<int>(std::clamp(armor.corners[i].x * sx,
                    -static_cast<double>(config_.image_width), 2.0 * config_.image_width)),
                    static_cast<int>(std::clamp(armor.corners[i].y * sy,
                    -static_cast<double>(height), 2.0 * height))};
            }
            for (std::size_t i = 0; i < 4; ++i)
                cv::line(canvas, points[i], points[(i + 1) % 4], color, 2, cv::LINE_AA);
            cv::putText(canvas, clip(armor.color + " " + armor.label + " " +
                cv::format("%.2f", armor.confidence)), points[0],
                cv::FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv::LINE_AA);
        }
        for (const auto &armor : poses) {
            for (const auto &point : armor.projected_corners)
                cv::circle(canvas, {static_cast<int>(point.x * sx),
                    static_cast<int>(point.y * sy)}, 3, {255, 255, 255}, -1, cv::LINE_AA);
            const auto anchor = armor.detection.corners[3];
            cv::putText(canvas, cv::format("X %.2f Y %.2f Z %.2f m RMS %.1f px",
                armor.position_camera_m[0], armor.position_camera_m[1],
                armor.position_camera_m[2], armor.reprojection_rms_px),
                {static_cast<int>(anchor.x * sx), static_cast<int>((anchor.y + 24) * sy)},
                cv::FONT_HERSHEY_SIMPLEX, 0.45, {255, 255, 255}, 1, cv::LINE_AA);
        }
    } else {
        cv::putText(canvas, !snapshot.camera_connected ? "CAMERA DISCONNECTED" :
                    snapshot.stale ? "IMAGE STALE" : "NO IMAGE", {36, height / 2},
                    cv::FONT_HERSHEY_SIMPLEX, 1.0, {80, 170, 255}, 2, cv::LINE_AA);
    }
    const int left = config_.image_width + 14;
    int y = 24;
    const int row_height = std::max(16, std::min(23, height / 31));
    const double font = std::max(0.30, std::min(0.42, config_.panel_width / 760.0));
    auto title = [&](const char *name) {
        y += 8;
        if (y <= height - 6) cv::putText(canvas, name, {left, y},
            cv::FONT_HERSHEY_SIMPLEX, font + 0.10, {245, 195, 100}, 1, cv::LINE_AA);
        y += row_height;
    };
    auto row = [&](const char *name, const std::string &data) {
        if (y <= height - 6) {
            cv::putText(canvas, name, {left, y}, cv::FONT_HERSHEY_SIMPLEX,
                        font, {170, 180, 190}, 1, cv::LINE_AA);
            cv::putText(canvas, clip(data), {left + config_.panel_width / 3, y},
                        cv::FONT_HERSHEY_SIMPLEX, font, {235, 240, 245}, 1, cv::LINE_AA);
        }
        y += row_height;
    };
    if (config_.show_status) {
        title("SYSTEM STATUS");
        row("Camera", snapshot.camera_connected ? "CONNECTED" : "DISCONNECTED");
        row("IMU", show(snapshot.imu_available));
        row("TF", show(snapshot.tf_available));
        row("Processing", snapshot.processing_state);
        row("Error", snapshot.current_error);
    }
    if (config_.show_performance) {
        title("PERFORMANCE");
        row("Camera FPS", show(snapshot.camera_fps, 1, "fps"));
        row("Process FPS", show(snapshot.processing_fps, 1, "fps"));
        row("Debug FPS", show(snapshot.debug_fps, 1, "fps"));
        row("Process time", show(snapshot.processing_ms, 2, "ms"));
        row("Image age", show(snapshot.image_age_ms, 1, "ms"));
        row("Overwritten", std::to_string(snapshot.replaced_frames));
        row("Failures", std::to_string(snapshot.failed_frames));
    }
    if (config_.show_frame_info) {
        title("FRAME INFO");
        row("Resolution", snapshot.image_width > 0 ?
            std::to_string(snapshot.image_width) + "x" +
            std::to_string(snapshot.image_height) : "N/A");
        row("Sequence", snapshot.sequence ? std::to_string(*snapshot.sequence) : "N/A");
        row("Timestamp", snapshot.image_timestamp);
        row("Time source", snapshot.timestamp_source);
        row("Connection", snapshot.connection_id ?
            std::to_string(*snapshot.connection_id) : "N/A");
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
}

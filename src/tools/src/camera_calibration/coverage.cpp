#include "camera_calibration/coverage.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <utility>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace tools {
    namespace {
        constexpr double kTiltThreshold = 0.12;
        const std::array<std::string, 9> kRegions{
            "TOP LEFT", "TOP", "TOP RIGHT",
            "LEFT", "CENTER", "RIGHT",
            "BOTTOM LEFT", "BOTTOM", "BOTTOM RIGHT"
        };
        const std::array<std::string, 9> kRegionsChinese{
            "左上", "上方", "右上", "左侧", "中央",
            "右侧", "左下", "下方", "右下"
        };
        const std::array<std::string, 3> kSizes{"SMALL", "MEDIUM", "LARGE"};
        const std::array<std::string, 4> kTilts{
            "LEFT NEAR", "RIGHT NEAR", "TOP NEAR",
            "BOTTOM NEAR"
        };
        const cv::Scalar kText(225, 230, 235);
        const cv::Scalar kGreen(120, 205, 90);
        const cv::Scalar kCyan(220, 195, 60);

        template<std::size_t Size>
        double progress(const std::array<int, Size> &bins, int target) {
            const int covered =
                    std::accumulate(bins.begin(), bins.end(), 0, [target](int total, int count) {
                        return total + std::min(count, target);
                    });
            return 100.0 * covered / (static_cast<double>(target) * Size);
        }

        void text(cv::Mat &image, const std::string &value, int x, int y, double scale = 0.45,
                  cv::Scalar color = kText) {
            cv::putText(image, value, {x, y}, cv::FONT_HERSHEY_SIMPLEX, scale, color, 1,
                        cv::LINE_AA);
        }

        void bar(cv::Mat &image, const std::string &label, int x, int y, int count, int target) {
            text(image, label, x, y);
            const auto counter = std::to_string(count) + "/" + std::to_string(target);
            const auto size = cv::getTextSize(counter, cv::FONT_HERSHEY_SIMPLEX, 0.45, 1, nullptr);
            text(image, counter, x + 280 - size.width, y);
            cv::rectangle(image, {x, y + 7, 280, 7}, cv::Scalar(60, 65, 72), cv::FILLED);
            const int width = static_cast<int>(280.0 * std::min(count, target) / target);
            if (width > 0) cv::rectangle(image, {x, y + 7, width, 7}, kGreen, cv::FILLED);
        }
    } // namespace

    SampleView describe_view(const std::vector<cv::Point2f> &image_points, const BoardConfig &board,
                             cv::Size image_size) {
        const auto physical_points = object_points(board);
        std::vector<cv::Point2f> plane;
        for (const auto &point: physical_points) plane.emplace_back(point.x, point.y);
        const auto homography = cv::findHomography(plane, image_points);
        const double extra_column = board.asymmetric_grid ? 0.5 : 0.0;
        const float width =
                static_cast<float>((board.columns - 1 + extra_column) * board.column_spacing_mm);
        const float height = static_cast<float>((board.rows - 1) * board.row_spacing_mm);
        const std::vector<cv::Point2f> bounds{{0, 0}, {width, 0}, {width, height}, {0, height}};
        // 按实际排列投影圆心包围矩形，避免排列方式影响覆盖统计
        std::vector<cv::Point2f> outer;
        cv::perspectiveTransform(bounds, outer, homography);
        SampleView view;
        for (const auto &point: outer) view.center += point;
        view.center.x = std::clamp(view.center.x / (4 * image_size.width), 0.0F, 1.0F);
        view.center.y = std::clamp(view.center.y / (4 * image_size.height), 0.0F, 1.0F);
        const int column = std::min(2, static_cast<int>(view.center.x * 3));
        const int row = std::min(2, static_cast<int>(view.center.y * 3));
        view.region = row * 3 + column;
        const double area = std::abs(cv::contourArea(outer)) /
                            (static_cast<double>(image_size.width) * image_size.height);
        view.size_bin = area < 0.08 ? 0 : area < 0.20 ? 1 : 2;

        // 按画面上下左右排列四角，消除检测圆心顺序翻转对提示方向的影响
        std::sort(outer.begin(), outer.end(),
                  [](const auto &first, const auto &second) { return first.y < second.y; });
        if (outer[0].x > outer[1].x) std::swap(outer[0], outer[1]);
        if (outer[2].x > outer[3].x) std::swap(outer[2], outer[3]);
        const double left = cv::norm(outer[0] - outer[2]);
        const double right = cv::norm(outer[1] - outer[3]);
        const double top = cv::norm(outer[0] - outer[1]);
        const double bottom = cv::norm(outer[2] - outer[3]);
        // 对边长度差作为透视倾斜的近似量，正值表示左边或上边更靠近镜头
        view.left_near = (left - right) / std::max({left, right, 1.0});
        view.top_near = (top - bottom) / std::max({top, bottom, 1.0});
        return view;
    }

    void CalibrationCoverage::add(const SampleView &view) {
        ++regions[view.region];
        ++sizes[view.size_bin];
        if (view.left_near >= kTiltThreshold) ++tilts[0];
        if (view.left_near <= -kTiltThreshold) ++tilts[1];
        if (view.top_near >= kTiltThreshold) ++tilts[2];
        if (view.top_near <= -kTiltThreshold) ++tilts[3];
    }

    CaptureHint CalibrationCoverage::next_hint(int target) const {
        const std::array<int, 9> order{4, 0, 2, 6, 8, 1, 3, 5, 7};
        const auto least =
                std::min_element(order.begin(), order.end(), [this](int first, int second) {
                    return regions[first] < regions[second];
                });
        if (regions[*least] < target)
            return {
                "Move board to " + kRegions[*least],
                "将圆点板移到画面" + kRegionsChinese[*least], *least
            };
        const std::array<std::string, 3> size_hints{
            "将圆点板移远一些，减小画面占比",
            "调整距离，使圆点板占据中等画面面积",
            "将圆点板移近一些，增大画面占比"
        };
        for (std::size_t index = 0; index < sizes.size(); ++index)
            if (sizes[index] < target)
                return {"Capture " + kSizes[index] + " board view", size_hints[index], -1};
        const std::array<std::string, 4> tilt_hints{
            "倾斜圆点板，让左边更靠近镜头", "倾斜圆点板，让右边更靠近镜头",
            "倾斜圆点板，让上边更靠近镜头", "倾斜圆点板，让下边更靠近镜头"
        };
        for (std::size_t index = 0; index < tilts.size(); ++index)
            if (tilts[index] < target)
                return {"Tilt board: " + kTilts[index], tilt_hints[index], -1};
        return {
            "Coverage reached; calibrate when ready",
            "采样覆盖目标已达到，可继续补拍或计算标定", -1
        };
    }

    double CalibrationCoverage::position_progress(int target) const {
        return progress(regions, target);
    }

    double CalibrationCoverage::size_progress(int target) const {
        return progress(sizes, target);
    }

    double CalibrationCoverage::tilt_progress(int target) const {
        return progress(tilts, target);
    }

    void draw_coverage(cv::Mat &preview, const CalibrationCoverage &coverage, int target,
                       std::size_t saved_images, int minimum_views,
                       const std::optional<SampleView> &current) {
        const auto hint = coverage.next_hint(target);
        if (current) {
            for (int index = 1; index < 3; ++index) {
                cv::line(preview, {preview.cols * index / 3, 0},
                         {preview.cols * index / 3, preview.rows - 1}, cv::Scalar(95, 105, 110), 1);
                cv::line(preview, {0, preview.rows * index / 3},
                         {preview.cols - 1, preview.rows * index / 3}, cv::Scalar(95, 105, 110), 1);
            }
            if (hint.region >= 0) {
                const cv::Rect region(
                    hint.region % 3 * preview.cols / 3 + 3, hint.region / 3 * preview.rows / 3 + 3,
                    std::max(1, preview.cols / 3 - 6), std::max(1, preview.rows / 3 - 6));
                cv::rectangle(preview, region, kGreen, 2);
            }
            cv::circle(preview,
                       {
                           static_cast<int>(current->center.x * (preview.cols - 1)),
                           static_cast<int>(current->center.y * (preview.rows - 1))
                       },
                       7, kCyan, 2);
        }
        const int panel_x = preview.cols;
        cv::Mat dashboard(std::max(680, preview.rows), preview.cols + 320, CV_8UC3,
                          cv::Scalar(25, 29, 34));
        preview.copyTo(dashboard(cv::Rect(0, 0, preview.cols, preview.rows)));
        const int x = panel_x + 20;
        text(dashboard, "CALIBRATION COVERAGE", x, 30, 0.55);
        bar(dashboard, "SAVED IMAGES", x, 60, static_cast<int>(saved_images), minimum_views);
        text(dashboard, "POSITION " + cv::format("%.0f%%", coverage.position_progress(target)), x,
             106);
        for (int index = 0; index < 9; ++index) {
            const int left = x + index % 3 * 94;
            const int top = 122 + index / 3 * 61;
            const bool complete = coverage.regions[index] >= target;
            cv::rectangle(dashboard, {left, top, 88, 55},
                          complete ? cv::Scalar(48, 85, 46) : cv::Scalar(48, 53, 60), cv::FILLED);
            if (index == hint.region) cv::rectangle(dashboard, {left, top, 88, 55}, kGreen, 2);
            if (current && index == current->region)
                cv::rectangle(dashboard, {left + 3, top + 3, 82, 49}, kCyan, 1);
            text(dashboard, kRegions[index], left + 4, top + 18, 0.32);
            text(dashboard, std::to_string(coverage.regions[index]) + "/" + std::to_string(target),
                 left + 4, top + 42, 0.5);
        }
        text(dashboard, "BOARD SIZE " + cv::format("%.0f%%", coverage.size_progress(target)), x,
             328);
        for (int index = 0; index < 3; ++index)
            bar(dashboard, kSizes[index], x, 355 + index * 30, coverage.sizes[index], target);
        text(dashboard, "TILT " + cv::format("%.0f%%", coverage.tilt_progress(target)), x, 460);
        for (int index = 0; index < 4; ++index)
            bar(dashboard, kTilts[index], x, 487 + index * 30, coverage.tilts[index], target);
        text(dashboard, "NEXT CAPTURE", x, 625, 0.45, kGreen);
        // 提示拆成两行，避免缩小字体影响阅读
        const auto split = hint.english.find(' ', 24);
        text(dashboard, hint.english.substr(0, split), x, 647, 0.40, kGreen);
        if (split != std::string::npos)
            text(dashboard, hint.english.substr(split + 1), x, 666, 0.40, kGreen);
        preview = std::move(dashboard);
    }
} // namespace tools

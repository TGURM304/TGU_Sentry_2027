#include "camera_calibration/calibration.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

#include <opencv2/calib3d.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace tools {
    namespace fs = std::filesystem;

    std::vector<cv::Point3f> object_points(const BoardConfig &board) {
        std::vector<cv::Point3f> points;
        points.reserve(board.columns * board.rows);
        for (int row = 0; row < board.rows; ++row) {
            const double offset = board.asymmetric_grid ? 0.5 * (row % 2) : 0.0;
            for (int column = 0; column < board.columns; ++column)
                points.emplace_back((column + offset) * board.column_spacing_mm,
                                    row * board.row_spacing_mm, 0.0);
        }
        return points;
    }

    bool detect_points(const cv::Mat &image, const BoardConfig &board,
                       std::vector<cv::Point2f> &image_points) {
        cv::Mat gray;
        cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
        if (board.white_circles) cv::bitwise_not(gray, gray);
        cv::SimpleBlobDetector::Params parameters;
        parameters.filterByColor = true;
        parameters.blobColor = 0;
        parameters.filterByArea = true;
        parameters.minArea = 5;
        parameters.maxArea = static_cast<float>(gray.total() * 0.05);
        parameters.filterByCircularity = true;
        parameters.minCircularity = 0.6F;
        parameters.filterByConvexity = true;
        parameters.minConvexity = 0.8F;
        parameters.filterByInertia = true;
        parameters.minInertiaRatio = 0.1F;
        const int grid_flag =
                board.asymmetric_grid ? cv::CALIB_CB_ASYMMETRIC_GRID : cv::CALIB_CB_SYMMETRIC_GRID;
        const auto detector = cv::SimpleBlobDetector::create(parameters);
        for (const int flags: {grid_flag | cv::CALIB_CB_CLUSTERING, grid_flag}) {
            if (!cv::findCirclesGrid(gray, {board.columns, board.rows}, image_points, flags,
                                     detector))
                continue;
            // 检测成功仍可能返回重复圆心，不能将其作为完整网格用于标定
            std::set<std::pair<float, float>> centers;
            for (const auto &point: image_points) centers.emplace(point.x, point.y);
            if (centers.size() == image_points.size() &&
                centers.size() == static_cast<std::size_t>(board.columns * board.rows))
                return true;
        }
        image_points.clear();
        return false;
    }

    std::optional<PoseEstimate> estimate_pose(const std::vector<cv::Point2f> &image_points,
                                              const BoardConfig &board,
                                              const cv::Matx33d &camera_matrix,
                                              const cv::Vec<double, 5> &distortion) {
        const auto points = object_points(board);
        if (image_points.size() != points.size()) return std::nullopt;

        PoseEstimate pose;
        if (!cv::solvePnP(points, image_points, camera_matrix, distortion, pose.rotation_vector,
                          pose.translation_mm, false, cv::SOLVEPNP_ITERATIVE))
            return std::nullopt;

        cv::Vec3d center_object{};
        for (const auto &point: points) center_object += cv::Vec3d{point.x, point.y, point.z};
        center_object *= 1.0 / points.size();
        cv::Matx33d rotation;
        cv::Rodrigues(pose.rotation_vector, rotation);
        pose.center_mm = rotation * center_object + pose.translation_mm;
        if (pose.center_mm[2] <= 0 || !std::isfinite(pose.center_mm[0]) ||
            !std::isfinite(pose.center_mm[1]) || !std::isfinite(pose.center_mm[2]))
            return std::nullopt;

        const float axis_length =
                static_cast<float>(2 * std::min(board.column_spacing_mm, board.row_spacing_mm));
        const cv::Point3f origin(center_object[0], center_object[1], center_object[2]);
        const std::vector<cv::Point3f> axes{
            origin, origin + cv::Point3f{axis_length, 0, 0},
            origin + cv::Point3f{0, axis_length, 0},
            origin + cv::Point3f{0, 0, axis_length}
        };
        std::vector<cv::Point2f> projected_axes;
        cv::projectPoints(axes, pose.rotation_vector, pose.translation_mm, camera_matrix,
                          distortion, projected_axes);
        std::copy_n(projected_axes.begin(), pose.axis_pixels.size(), pose.axis_pixels.begin());

        std::vector<cv::Point2f> projected_points;
        cv::projectPoints(points, pose.rotation_vector, pose.translation_mm, camera_matrix,
                          distortion, projected_points);
        pose.reprojection_rms_px = cv::norm(image_points, projected_points, cv::NORM_L2) /
                                   std::sqrt(static_cast<double>(points.size()));
        if (!std::isfinite(pose.reprojection_rms_px)) return std::nullopt;
        return pose;
    }

    CalibrationSamples load_samples(const fs::path &directory, const BoardConfig &board) {
        CalibrationSamples samples;
        if (!fs::exists(directory)) return samples;
        std::vector<fs::path> paths;
        for (const auto &entry: fs::directory_iterator(directory)) {
            if (!entry.is_regular_file() || entry.path().filename().string().ends_with(".tmp.png"))
                continue;
            auto extension = entry.path().extension().string();
            std::transform(
                extension.begin(), extension.end(), extension.begin(),
                [](unsigned char value) { return static_cast<char>(std::tolower(value)); });
            if (extension == ".png" || extension == ".jpg" || extension == ".jpeg" ||
                extension == ".bmp")
                paths.push_back(entry.path());
        }
        std::sort(paths.begin(), paths.end());
        for (const auto &path: paths) {
            const auto image = cv::imread(path.string(), cv::IMREAD_COLOR);
            if (image.empty()) throw std::runtime_error("图片读取失败 " + path.string());
            std::vector<cv::Point2f> image_points;
            if (!detect_points(image, board, image_points)) {
                std::cout << "跳过未检测到完整圆点板的图片 " << path.filename() << '\n';
                continue;
            }
            if (samples.image_size.empty()) samples.image_size = image.size();
            if (image.size() != samples.image_size)
                throw std::runtime_error("标定图片分辨率不一致 " + path.string());
            samples.image_points.push_back(std::move(image_points));
            samples.paths.push_back(path);
        }
        return samples;
    }

    CalibrationResult calibrate(const CalibrationSamples &samples, const BoardConfig &board) {
        if (samples.image_points.size() < static_cast<std::size_t>(board.minimum_views))
            throw std::runtime_error("至少需要 " + std::to_string(board.minimum_views) +
                                     " 张有效标定图片");
        const auto points = object_points(board);
        const std::vector<std::vector<cv::Point3f>> views(samples.image_points.size(), points);
        CalibrationResult result;
        std::vector<cv::Mat> rotations, translations;
        // 使用五参数 plumb_bob 模型，QR 分解减少多图片标定的求解耗时
        result.rms = cv::calibrateCamera(views, samples.image_points, samples.image_size,
                                         result.camera_matrix, result.distortion, rotations,
                                         translations, cv::CALIB_USE_QR);
        if (!std::isfinite(result.rms) || !cv::checkRange(result.camera_matrix) ||
            !cv::checkRange(result.distortion) || result.camera_matrix.at<double>(0, 0) <= 0 ||
            result.camera_matrix.at<double>(1, 1) <= 0)
            throw std::runtime_error("标定结果无效，请检查图片和圆点板规格");
        for (std::size_t index = 0; index < samples.image_points.size(); ++index) {
            std::vector<cv::Point2f> projected;
            cv::projectPoints(points, rotations[index], translations[index], result.camera_matrix,
                              result.distortion, projected);
            result.view_errors.push_back(
                cv::norm(samples.image_points[index], projected, cv::NORM_L2) /
                std::sqrt(static_cast<double>(points.size())));
        }
        return result;
    }

    std::string format_calibration(const BoardConfig &board, const CalibrationSamples &samples,
                                   const CalibrationResult &result) {
        std::ostringstream yaml;
        // 科学计数法确保零和单位元素也解析为 ROS 浮点数组
        yaml << std::scientific << std::setprecision(17) << "# "
                << (board.asymmetric_grid ? "交错圆点板 " : "规整圆点板 ") << board.columns << " x "
                << board.rows << "，水平圆心间距 " << board.column_spacing_mm << " mm，行间垂直间距 "
                << board.row_spacing_mm << " mm\n"
                << "# 有效图片 " << samples.image_points.size() << "，总体重投影 RMS " << result.rms
                << " px\n"
                << "/**:\n  ros__parameters:\n"
                << "    calibration_width: " << samples.image_size.width << '\n'
                << "    calibration_height: " << samples.image_size.height << '\n';
        auto write_array = [&yaml](const char *name, const cv::Mat &values) {
            yaml << "    " << name << ": [";
            for (std::size_t index = 0; index < values.total(); ++index)
                yaml << (index == 0 ? "" : ", ") << values.ptr<double>()[index];
            yaml << "]\n";
        };
        write_array("camera_matrix", result.camera_matrix);
        write_array("distortion_coefficients", result.distortion);
        for (std::size_t index = 0; index < samples.paths.size(); ++index)
            yaml << "# " << samples.paths[index].filename() << " RMS " << result.view_errors[index]
                    << " px\n";

        return yaml.str();
    }
} // namespace tools

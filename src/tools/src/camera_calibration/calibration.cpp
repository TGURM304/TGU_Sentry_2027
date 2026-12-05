#include "camera_calibration/calibration.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <iostream>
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
        // 相邻行沿水平方向错开半个列间距
        for (int row = 0; row < board.rows; ++row)
            for (int column = 0; column < board.columns; ++column)
                points.emplace_back((column + 0.5 * (row % 2)) * board.column_spacing_mm,
                                    row * board.row_spacing_mm, 0.0);
        return points;
    }

    bool detect_points(const cv::Mat &image, const BoardConfig &board, std::vector<cv::Point2f> &image_points) {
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
        return cv::findCirclesGrid(gray, {board.columns, board.rows}, image_points,
                                  cv::CALIB_CB_ASYMMETRIC_GRID | cv::CALIB_CB_CLUSTERING,
                                  cv::SimpleBlobDetector::create(parameters));
    }

    CalibrationSamples load_samples(const fs::path &directory, const BoardConfig &board) {
        CalibrationSamples samples;
        if (!fs::exists(directory)) return samples;
        std::vector<fs::path> paths;
        for (const auto &entry: fs::directory_iterator(directory)) {
            if (!entry.is_regular_file() || entry.path().filename().string().ends_with(".tmp.png")) continue;
            auto extension = entry.path().extension().string();
            std::transform(extension.begin(), extension.end(), extension.begin(),
                           [](unsigned char value) { return static_cast<char>(std::tolower(value)); });
            if (extension == ".png" || extension == ".jpg" || extension == ".jpeg" || extension == ".bmp")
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
            throw std::runtime_error("至少需要 " + std::to_string(board.minimum_views) + " 张有效标定图片");
        const auto points = object_points(board);
        const std::vector<std::vector<cv::Point3f> > views(samples.image_points.size(), points);
        CalibrationResult result;
        std::vector<cv::Mat> rotations, translations;
        // 使用五参数 plumb_bob 模型，与现有相机节点保持一致
        result.rms = cv::calibrateCamera(views, samples.image_points, samples.image_size,
                                         result.camera_matrix, result.distortion, rotations, translations);
        if (!std::isfinite(result.rms) || !cv::checkRange(result.camera_matrix) ||
            !cv::checkRange(result.distortion) || result.camera_matrix.at<double>(0, 0) <= 0 ||
            result.camera_matrix.at<double>(1, 1) <= 0)
            throw std::runtime_error("标定结果无效，请检查图片和圆点板规格");
        for (std::size_t index = 0; index < samples.image_points.size(); ++index) {
            std::vector<cv::Point2f> projected;
            cv::projectPoints(points, rotations[index], translations[index], result.camera_matrix,
                              result.distortion, projected);
            result.view_errors.push_back(cv::norm(samples.image_points[index], projected, cv::NORM_L2) /
                                         std::sqrt(static_cast<double>(points.size())));
        }
        return result;
    }

    std::string format_calibration(const BoardConfig &board, const CalibrationSamples &samples,
                                   const CalibrationResult &result) {
        std::ostringstream yaml;
        // 科学计数法确保零和单位元素也解析为 ROS 浮点数组
        yaml << std::scientific << std::setprecision(17)
                << "# 交错圆点板 " << board.columns << " x " << board.rows
                << "，水平圆心间距 " << board.column_spacing_mm
                << " mm，行间垂直间距 " << board.row_spacing_mm << " mm\n"
                << "# 有效图片 " << samples.image_points.size() << "，总体重投影 RMS " << result.rms << " px\n"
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
            yaml << "# " << samples.paths[index].filename() << " RMS " << result.view_errors[index] << " px\n";

        return yaml.str();
    }
}

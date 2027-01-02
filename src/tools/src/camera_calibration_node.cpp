#include "camera/camera.hpp"
#include "camera/capture.hpp"
#include "camera_calibration/calibration.hpp"
#include "camera_calibration/coverage.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <future>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace tools {
    namespace fs = std::filesystem;
    using Clock = std::chrono::steady_clock;

    void add_diagnostic(diagnostic_msgs::msg::DiagnosticStatus &status, std::string key,
                        std::string value) {
        auto &item = status.values.emplace_back();
        item.key = std::move(key);
        item.value = std::move(value);
    }

    class CameraCalibrationNode final : public rclcpp::Node {
    public:
        CameraCalibrationNode() : Node("camera_calibration") {
            cv::setNumThreads(1);
            rcl_interfaces::msg::ParameterDescriptor descriptor;
            descriptor.read_only = true;
            start_camera_ = declare_parameter("start_camera", true, descriptor);
            auto_aim::CameraConfig camera_config;
            camera_config.serial_number =
                    declare_parameter("serial_number", std::string{}, descriptor);
            camera_config.rotate_180 = declare_parameter("rotate_180", false, descriptor);
            camera_config.exposure_us = declare_parameter("exposure_us", 5000.0, descriptor);
            camera_config.gain = declare_parameter("gain", 1.0, descriptor);
            const double frame_rate = declare_parameter("frame_rate", 165.0, descriptor);
            if (frame_rate != 0) camera_config.frame_rate = frame_rate;
            const int quality = declare_parameter("bayer_conversion_quality", 0, descriptor);
            if (quality < -1 || quality > 3)
                throw std::invalid_argument("bayer_conversion_quality 必须为 -1 或 0 至 3");
            if (quality >= 0) camera_config.bayer_conversion_quality = quality;
            camera_frame_id_ = declare_parameter("camera_frame_id",
                                                 std::string("camera_optical_frame"), descriptor);
            const auto directory = declare_parameter(
                "image_directory", std::string("data/camera_calibration/circles"), descriptor);
            const int read_ms = declare_parameter("read_timeout_ms", 100, descriptor);
            const int timeout_ms = declare_parameter("frame_timeout_ms", 1000, descriptor);
            const int reconnect_ms = declare_parameter("reconnect_period_ms", 1000, descriptor);
            const int status_ms = declare_parameter("status_period_ms", 1000, descriptor);
            const double preview_fps = declare_parameter("preview_fps", 5.0, descriptor);
            preview_width_ = declare_parameter("preview_width", 960, descriptor);
            jpeg_quality_ = declare_parameter("jpeg_quality", 70, descriptor);
            board_.columns = declare_parameter("board_columns", 4, descriptor);
            board_.rows = declare_parameter("board_rows", 11, descriptor);
            board_.column_spacing_mm = declare_parameter("column_spacing_mm", 20.0, descriptor);
            board_.row_spacing_mm = declare_parameter("row_spacing_mm", 10.0, descriptor);
            const auto grid_type =
                    declare_parameter("grid_type", std::string("symmetric"), descriptor);
            if (grid_type != "symmetric" && grid_type != "asymmetric")
                throw std::invalid_argument("grid_type 只能填写 symmetric 或 asymmetric");
            board_.asymmetric_grid = grid_type == "asymmetric";
            const auto circle_color =
                    declare_parameter("circle_color", std::string("black"), descriptor);
            if (circle_color != "black" && circle_color != "white")
                throw std::invalid_argument("circle_color 只能填写 black 或 white");
            board_.white_circles = circle_color == "white";
            board_.minimum_views = declare_parameter("minimum_views", 12, descriptor);
            calibration_width_ = declare_parameter("calibration_width", 0, descriptor);
            calibration_height_ = declare_parameter("calibration_height", 0, descriptor);
            const auto matrix =
                    declare_parameter("camera_matrix", std::vector<double>{}, descriptor);
            const auto distortion =
                    declare_parameter("distortion_coefficients", std::vector<double>{}, descriptor);
            const auto finite = [](const std::vector<double> &values) {
                return std::all_of(values.begin(), values.end(),
                                   [](double value) { return std::isfinite(value); });
            };
            const bool no_calibration = calibration_width_ == 0 && calibration_height_ == 0 &&
                                        matrix.empty() && distortion.empty();
            if (!no_calibration) {
                if (calibration_width_ <= 0 || calibration_height_ <= 0 || matrix.size() != 9 ||
                    distortion.size() != 5 || !finite(matrix) || !finite(distortion) ||
                    matrix[0] <= 0 || matrix[4] <= 0 || matrix[8] != 1.0)
                    throw std::invalid_argument("标定内参必须全部留空或填写有效数据");
                std::copy(matrix.begin(), matrix.end(), camera_matrix_.val);
                std::copy(distortion.begin(), distortion.end(), distortion_.val);
                pnp_calibration_available_ = true;
            }
            coverage_target_ = declare_parameter("coverage_views_per_bin", 2, descriptor);
            const double preview_ns = 1e9 / preview_fps;
            if (camera_frame_id_.empty() || directory.empty() || read_ms <= 0 ||
                timeout_ms < read_ms || reconnect_ms <= 0 || status_ms <= 0 ||
                preview_width_ <= 0 || jpeg_quality_ < 1 || jpeg_quality_ > 100 ||
                board_.columns < 2 || board_.rows < 2 || board_.minimum_views < 3 ||
                coverage_target_ <= 0 || !std::isfinite(board_.column_spacing_mm) ||
                board_.column_spacing_mm <= 0 || !std::isfinite(board_.row_spacing_mm) ||
                board_.row_spacing_mm <= 0)
                throw std::invalid_argument("请检查标定路径、运行周期和圆点板参数");
            if (!std::isfinite(preview_fps) || preview_fps <= 0 || !std::isfinite(preview_ns) ||
                preview_ns < 1 ||
                preview_ns >= static_cast<double>(std::chrono::nanoseconds::max().count()))
                throw std::invalid_argument(
                    "preview_fps must produce a finite positive timer period");
            image_directory_ = fs::absolute(directory);
            read_timeout_ = std::chrono::milliseconds{read_ms};
            frame_timeout_ = std::chrono::milliseconds{timeout_ms};
            reconnect_period_ = std::chrono::milliseconds{reconnect_ms};
            samples_ = load_samples(image_directory_, board_);
            for (const auto &image_points: samples_.image_points)
                coverage_.add(describe_view(image_points, board_, samples_.image_size));

            const auto qos = rclcpp::SensorDataQoS().keep_last(1);
            preview_publisher_ =
                    create_publisher<sensor_msgs::msg::CompressedImage>("~/image/compressed", qos);
            pnp_publisher_ =
                    create_publisher<sensor_msgs::msg::CompressedImage>("~/pnp/image/compressed", qos);
            status_publisher_ =
                    create_publisher<diagnostic_msgs::msg::DiagnosticArray>("~/status", 5);
            capture_service_ = create_service<std_srvs::srv::Trigger>(
                "~/capture", [this](const std_srvs::srv::Trigger::Request::SharedPtr,
                                    std_srvs::srv::Trigger::Response::SharedPtr response) {
                    try {
                        save_sample();
                        response->success = true;
                        response->message = "已保存 " + std::to_string(samples_.image_size.width) +
                                            " x " + std::to_string(samples_.image_size.height) +
                                            " 无损 PNG，共 " +
                                            std::to_string(samples_.paths.size()) + " 张";
                    } catch (const std::exception &error) {
                        response->message = error.what();
                    }
                    last_action_ = response->message;
                    publish_status();
                });
            calibrate_service_ = create_service<std_srvs::srv::Trigger>(
                "~/calibrate", [this](const std_srvs::srv::Trigger::Request::SharedPtr,
                                      std_srvs::srv::Trigger::Response::SharedPtr response) {
                    try {
                        complete_calibration();
                        if (calibration_future_.valid())
                            throw std::runtime_error("正在计算标定，请等待当前任务完成");
                        if (samples_.image_points.size() <
                            static_cast<std::size_t>(board_.minimum_views))
                            throw std::runtime_error("至少需要 " +
                                                     std::to_string(board_.minimum_views) +
                                                     " 张有效标定图片");
                        // 后台任务使用独立快照，后续采图不会改变本次计算的数据
                        calibration_future_ =
                                std::async(std::launch::async, [samples = samples_, board = board_] {
                                    auto result = calibrate(samples, board);
                                    auto formatted = format_calibration(board, samples, result);
                                    return std::make_tuple(std::move(result), samples.image_size,
                                                           std::move(formatted));
                                });
                        calibration_rms_.reset();
                        calibration_error_.clear();
                        response->success = true;
                        response->message = "已开始后台标定，共 " +
                                            std::to_string(samples_.paths.size()) +
                                            " 张图片，完成后通过状态话题和终端输出结果";
                    } catch (const std::exception &error) {
                        response->message = error.what();
                    }
                    last_action_ = response->message;
                    publish_status();
                });
            preview_timer_ = create_wall_timer(
                std::chrono::nanoseconds{static_cast<std::chrono::nanoseconds::rep>(preview_ns)},
                [this] { publish_preview(); });
            status_timer_ = create_wall_timer(std::chrono::milliseconds{status_ms},
                                              [this] { publish_status(); });
            if (start_camera_) {
                camera_ = std::make_unique<auto_aim::Camera>(camera_config);
                capture_worker_ = std::thread([this] { capture(); });
            }
            RCLCPP_INFO(get_logger(), "Loaded %zu calibration images", samples_.paths.size());
        }

        ~CameraCalibrationNode() override {
            stopping_ = true;
            wake_.notify_all();
            if (capture_worker_.joinable()) capture_worker_.join();
            if (calibration_future_.valid()) calibration_future_.wait();
            complete_calibration();
        }

    private:
        struct Frame {
            std::vector<std::uint8_t> storage;
            auto_aim::CameraFrame camera;
            std_msgs::msg::Header header;
        };

        void capture() {
            auto_aim::CameraCapture<Frame, 3> capture(*camera_, read_timeout_, frame_timeout_,
                                                      reconnect_period_);
            while (!stopping_ && rclcpp::ok(get_node_base_interface()->get_context())) {
                const auto event = capture.poll();
                if (event.type == auto_aim::CaptureEventType::idle) {
                    std::this_thread::sleep_for(std::chrono::milliseconds{1});
                    continue;
                }
                if (event.type == auto_aim::CaptureEventType::connected) {
                    std::lock_guard lock(mutex_);
                    connected_ = true;
                    connected_at_ = Clock::now();
                    camera_error_.clear();
                    RCLCPP_INFO(get_logger(), "USB camera connected");
                    continue;
                }
                if (event.type == auto_aim::CaptureEventType::frame) {
                    auto frame = event.frame;
                    auto stamp = now();
                    if (!get_clock()->ros_time_is_active())
                        stamp = stamp - rclcpp::Duration::from_nanoseconds(
                                    std::chrono::duration_cast<std::chrono::nanoseconds>(
                                        Clock::now() - frame->camera.received_at)
                                    .count());
                    frame->header.stamp = stamp;
                    frame->header.frame_id = camera_frame_id_;
                    {
                        std::lock_guard lock(mutex_);
                        latest_frame_ = std::move(frame);
                        ++received_frames_;
                    }
                    continue;
                }
                if (event.type == auto_aim::CaptureEventType::disconnected) {
                    std::lock_guard lock(mutex_);
                    connected_ = false;
                    latest_frame_.reset();
                    if (camera_error_ != event.error)
                        RCLCPP_WARN(get_logger(), "%s", event.error.c_str());
                    camera_error_ = event.error;
                }
            }
        }

        std::shared_ptr<const Frame> fresh_frame() const {
            std::lock_guard lock(mutex_);
            if (!connected_ || !latest_frame_ ||
                Clock::now() - latest_frame_->camera.received_at >= frame_timeout_)
                return {};
            const auto age =
                    now() - rclcpp::Time(latest_frame_->header.stamp, get_clock()->get_clock_type());
            if (age.nanoseconds() < 0 ||
                age.nanoseconds() >=
                std::chrono::duration_cast<std::chrono::nanoseconds>(frame_timeout_).count())
                return {};
            return latest_frame_;
        }

        void draw_pose(cv::Mat &preview, const std::vector<cv::Point2f> &image_points,
                       cv::Size source_size, int image_height) {
            pnp_valid_ = false;
            pnp_error_.clear();
            std::string message;
            if (source_size.empty()) {
                message = "Waiting for fresh camera images";
            } else if (!pnp_calibration_available_) {
                message = "Calibrate camera to enable PnP";
            } else if (source_size.width != calibration_width_ ||
                       source_size.height != calibration_height_) {
                pnp_error_ = "相机分辨率与标定内参不一致";
                message = "Calibration resolution mismatch";
            } else if (image_points.empty()) {
                message = "Circle grid not detected";
            } else {
                try {
                    auto scaled_matrix = camera_matrix_;
                    const double scale_x = static_cast<double>(preview.cols) / source_size.width;
                    const double scale_y = static_cast<double>(image_height) / source_size.height;
                    for (int column = 0; column < 3; ++column) {
                        scaled_matrix(0, column) *= scale_x;
                        scaled_matrix(1, column) *= scale_y;
                    }
                    const auto pose =
                            estimate_pose(image_points, board_, scaled_matrix, distortion_);
                    if (!pose) {
                        pnp_error_ = "PnP 位姿解算失败";
                        message = "PnP pose estimation failed";
                    } else {
                        for (const auto &point: image_points)
                            cv::circle(preview, point, 3, cv::Scalar(0, 230, 230), 1, cv::LINE_AA);
                        const auto &axes = pose->axis_pixels;
                        cv::line(preview, axes[0], axes[1], cv::Scalar(0, 0, 255), 3, cv::LINE_AA);
                        cv::line(preview, axes[0], axes[2], cv::Scalar(0, 255, 0), 3, cv::LINE_AA);
                        cv::line(preview, axes[0], axes[3], cv::Scalar(255, 0, 0), 3, cv::LINE_AA);
                        cv::circle(preview, axes[0], 5, cv::Scalar(255, 255, 255), -1, cv::LINE_AA);
                        pnp_center_m_ = pose->center_mm * 0.001;
                        pnp_rms_px_ = pose->reprojection_rms_px;
                        pnp_valid_ = true;
                        cv::putText(preview,
                                    cv::format("Center X %.3f  Y %.3f  Z %.3f m", pnp_center_m_[0],
                                               pnp_center_m_[1], pnp_center_m_[2]),
                                    {16, image_height + 32}, cv::FONT_HERSHEY_SIMPLEX, 0.65,
                                    cv::Scalar(235, 235, 235), 2, cv::LINE_AA);
                        cv::putText(preview,
                                    cv::format("Range %.3f m  Reprojection RMS %.3f px",
                                               cv::norm(pnp_center_m_), pnp_rms_px_),
                                    {16, image_height + 64}, cv::FONT_HERSHEY_SIMPLEX, 0.6,
                                    cv::Scalar(235, 235, 235), 2, cv::LINE_AA);
                        message = "X red  Y green  Z blue  |  Camera frame";
                    }
                } catch (const std::exception &error) {
                    pnp_error_ = error.what();
                    message = "PnP pose estimation failed";
                }
            }
            cv::putText(preview, message, {16, image_height + 94}, cv::FONT_HERSHEY_SIMPLEX, 0.5,
                        pnp_valid_ ? cv::Scalar(120, 210, 120) : cv::Scalar(0, 185, 255), 1,
                        cv::LINE_AA);
        }

        void publish_preview() {
            const bool show_coverage = preview_publisher_->get_subscription_count() > 0;
            const bool show_pnp = pnp_publisher_->get_subscription_count() > 0;
            if (!show_pnp) {
                pnp_valid_ = false;
                pnp_error_.clear();
            }
            if (!show_coverage && !show_pnp) return;
            try {
                sensor_msgs::msg::CompressedImage message;
                message.header.stamp = now();
                message.format = "bgr8; jpeg compressed bgr8";
                cv::Mat preview;
                std::optional<SampleView> current;
                std::vector<cv::Point2f> image_points;
                const auto frame = fresh_frame();
                if (frame) {
                    message.header = frame->header;
                    const auto &image = frame->camera.image;
                    const double scale =
                            std::min(1.0, static_cast<double>(preview_width_) / image.cols);
                    cv::resize(image, preview, {}, scale, scale);
                    const bool found = detect_points(preview, board_, image_points);
                    if (found && show_coverage)
                        current = describe_view(image_points, board_, preview.size());
                    if (!found) image_points.clear();
                } else {
                    // 输入中断时覆盖旧画面，避免 Foxglove 把缓存当成实时图像
                    preview = cv::Mat(360, preview_width_, CV_8UC3, cv::Scalar(20, 20, 20));
                    cv::putText(preview, "Waiting for fresh camera images", {20, 50},
                                cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 180, 255), 2);
                }
                if (show_pnp) {
                    cv::Mat pnp_image(preview.rows + 110, preview.cols, CV_8UC3,
                                      cv::Scalar(25, 29, 34));
                    preview.copyTo(pnp_image(cv::Rect(0, 0, preview.cols, preview.rows)));
                    draw_pose(pnp_image, image_points,
                              frame ? frame->camera.image.size() : cv::Size{}, preview.rows);
                    if (pnp_valid_) pnp_frame_at_ = frame->camera.received_at;
                    if (!cv::imencode(".jpg", pnp_image, message.data,
                                      {cv::IMWRITE_JPEG_QUALITY, jpeg_quality_}))
                        throw std::runtime_error("PnP JPEG preview encoding failed");
                    pnp_publisher_->publish(message);
                } else {
                    pnp_valid_ = false;
                    pnp_error_.clear();
                }
                if (show_coverage) {
                    if (frame)
                        cv::drawChessboardCorners(preview, {board_.columns, board_.rows},
                                                  image_points, !image_points.empty());
                    draw_coverage(preview, coverage_, coverage_target_, samples_.paths.size(),
                                  board_.minimum_views, current);
                    message.data.clear();
                    if (!cv::imencode(".jpg", preview, message.data,
                                      {cv::IMWRITE_JPEG_QUALITY, jpeg_quality_}))
                        throw std::runtime_error("JPEG preview encoding failed");
                    preview_publisher_->publish(message);
                }
                preview_error_.clear();
            } catch (const std::exception &error) {
                pnp_valid_ = false;
                preview_error_ = error.what();
                RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
            }
        }

        void save_sample() {
            const auto frame = fresh_frame();
            if (!frame) throw std::runtime_error("暂无新鲜相机图像，请等待相机恢复取流");
            const auto &image = frame->camera.image;
            if (!samples_.image_size.empty() && image.size() != samples_.image_size)
                throw std::runtime_error("相机分辨率与已有图片不一致，请更换采集目录");
            std::vector<cv::Point2f> image_points;
            if (!detect_points(image, board_, image_points))
                throw std::runtime_error("未检测到完整圆点板，本帧未保存");
            fs::create_directories(image_directory_);
            const auto path = image_directory_ / ("frame_" + std::to_string(session_) + "_" +
                                                  std::to_string(++sequence_) + ".png");
            const fs::path temporary = path.string() + ".tmp.png";
            try {
                if (!cv::imwrite(temporary.string(), image))
                    throw std::runtime_error("图片保存失败 " + path.string());
                fs::rename(temporary, path);
            } catch (...) {
                std::error_code ignored;
                fs::remove(temporary, ignored);
                throw;
            }
            samples_.image_size = image.size();
            samples_.image_points.push_back(std::move(image_points));
            samples_.paths.push_back(path);
            // 仅计入实际保存成功的图片，预览不会累积进度
            coverage_.add(describe_view(samples_.image_points.back(), board_, samples_.image_size));
        }

        void complete_calibration() {
            if (!calibration_future_.valid() ||
                calibration_future_.wait_for(std::chrono::seconds{0}) != std::future_status::ready)
                return;
            try {
                const auto [result, image_size, yaml] = calibration_future_.get();
                calibration_rms_ = result.rms;
                std::copy_n(result.camera_matrix.ptr<double>(), 9, camera_matrix_.val);
                std::copy_n(result.distortion.ptr<double>(), 5, distortion_.val);
                calibration_width_ = image_size.width;
                calibration_height_ = image_size.height;
                pnp_valid_ = false;
                pnp_frame_at_ = {};
                pnp_calibration_available_ = true;
                pnp_from_current_calibration_ = true;
                last_action_ = "标定完成，RMS " + std::to_string(result.rms) +
                               " px，已启用实时 PnP，详细结果已输出到运行终端";
                std::cout << "\n标定结果\n" << yaml << std::flush;
            } catch (const std::exception &error) {
                calibration_error_ = error.what();
                last_action_ = "标定失败，" + calibration_error_;
                RCLCPP_ERROR(get_logger(), "%s", last_action_.c_str());
            }
        }

        void publish_status() {
            complete_calibration();
            diagnostic_msgs::msg::DiagnosticArray message;
            message.header.stamp = now();
            diagnostic_msgs::msg::DiagnosticStatus status;
            status.name = get_fully_qualified_name() + std::string("/calibration");
            const bool fresh = static_cast<bool>(fresh_frame());
            bool same_camera_session;
            {
                std::lock_guard lock(mutex_);
                same_camera_session = pnp_frame_at_ >= connected_at_;
            }
            if (!fresh || !same_camera_session || pnp_publisher_->get_subscription_count() == 0 ||
                Clock::now() - pnp_frame_at_ >= frame_timeout_)
                pnp_valid_ = false;
            bool connected;
            std::string camera_error;
            std::uint64_t received_frames;
            {
                std::lock_guard lock(mutex_);
                connected = connected_;
                camera_error = camera_error_;
                received_frames = received_frames_;
            }
            const auto sample_at = Clock::now();
            const double elapsed =
                    std::chrono::duration<double>(sample_at - frequency_sample_at_).count();
            const double capture_hz =
                    elapsed > 0 ? (received_frames - frequency_sample_count_) / elapsed : 0.0;
            frequency_sample_at_ = sample_at;
            frequency_sample_count_ = received_frames;
            const auto &error = camera_error.empty() ? calibration_error_ : camera_error;
            const bool no_data = received_frames == 0;
            const bool stale = !no_data && !fresh;
            if (!error.empty()) {
                status.level = status.ERROR;
                status.message = error;
            } else if (no_data) {
                status.level = status.WARN;
                status.message = "等待首帧相机图像";
            } else if (stale) {
                status.level = status.STALE;
                status.message = "相机图像过期";
            } else if (!preview_error_.empty() || !pnp_error_.empty()) {
                status.level = status.WARN;
                status.message = !preview_error_.empty() ? preview_error_ : pnp_error_;
            } else {
                status.level = status.OK;
                status.message = "相机图像正常";
            }
            add_diagnostic(status, "camera_connected", connected ? "1" : "0");
            add_diagnostic(status, "received_frames", std::to_string(received_frames));
            add_diagnostic(status, "camera_fps", std::to_string(capture_hz));
            add_diagnostic(status, "saved_images", std::to_string(samples_.paths.size()));
            add_diagnostic(status, "minimum_views", std::to_string(board_.minimum_views));
            add_diagnostic(status, "data_missing", no_data ? "1" : "0");
            add_diagnostic(status, "data_stale", stale ? "1" : "0");
            add_diagnostic(status, "pnp_calibration_available",
                           pnp_calibration_available_ ? "1" : "0");
            add_diagnostic(status, "pnp_calibration_source",
                           !pnp_calibration_available_
                               ? "N/A"
                               : pnp_from_current_calibration_
                                     ? "current_calibration"
                                     : "config");
            add_diagnostic(status, "pnp_valid", pnp_valid_ ? "1" : "0");
            add_diagnostic(status, "pnp_error", pnp_error_);
            if (pnp_valid_) {
                add_diagnostic(status, "pnp_center_x_m", std::to_string(pnp_center_m_[0]));
                add_diagnostic(status, "pnp_center_y_m", std::to_string(pnp_center_m_[1]));
                add_diagnostic(status, "pnp_center_z_m", std::to_string(pnp_center_m_[2]));
                add_diagnostic(status, "pnp_reprojection_rms_px", std::to_string(pnp_rms_px_));
            }
            add_diagnostic(status, "last_action", last_action_);
            add_diagnostic(status, "calibration_running", calibration_future_.valid() ? "1" : "0");
            add_diagnostic(status, "calibration_error", calibration_error_);
            if (calibration_rms_)
                add_diagnostic(status, "calibration_rms", std::to_string(*calibration_rms_));
            add_diagnostic(status, "image_directory", image_directory_.string());
            add_diagnostic(status, "coverage_position_percent",
                           std::to_string(coverage_.position_progress(coverage_target_)));
            add_diagnostic(status, "coverage_size_percent",
                           std::to_string(coverage_.size_progress(coverage_target_)));
            add_diagnostic(status, "coverage_tilt_percent",
                           std::to_string(coverage_.tilt_progress(coverage_target_)));
            add_diagnostic(status, "next_capture_hint",
                           coverage_.next_hint(coverage_target_).chinese);
            message.status.push_back(std::move(status));
            status_publisher_->publish(message);
        }

        BoardConfig board_;
        cv::Matx33d camera_matrix_;
        cv::Vec<double, 5> distortion_;
        int calibration_width_ = 0, calibration_height_ = 0;
        cv::Vec3d pnp_center_m_;
        double pnp_rms_px_ = 0;
        bool pnp_valid_ = false;
        bool pnp_calibration_available_ = false, pnp_from_current_calibration_ = false;
        Clock::time_point pnp_frame_at_{};
        std::string pnp_error_;
        CalibrationSamples samples_;
        CalibrationCoverage coverage_;
        std::future<std::tuple<CalibrationResult, cv::Size, std::string> > calibration_future_;
        std::optional<double> calibration_rms_;
        std::string calibration_error_;
        int coverage_target_ = 2;
        fs::path image_directory_;
        int preview_width_ = 960, jpeg_quality_ = 70;
        bool start_camera_ = true;
        std::string camera_frame_id_, camera_error_, preview_error_, last_action_;
        std::chrono::milliseconds read_timeout_{100}, frame_timeout_{1000}, reconnect_period_{1000};
        std::unique_ptr<auto_aim::Camera> camera_;
        std::thread capture_worker_;
        std::atomic<bool> stopping_{false};
        mutable std::mutex mutex_;
        std::condition_variable wake_;
        std::shared_ptr<const Frame> latest_frame_;
        bool connected_ = false;
        Clock::time_point connected_at_{};
        std::uint64_t received_frames_ = 0, frequency_sample_count_ = 0;
        Clock::time_point frequency_sample_at_ = Clock::now();
        std::size_t sequence_ = 0;
        const std::int64_t session_ = std::chrono::duration_cast<std::chrono::microseconds>(
                    std::chrono::system_clock::now().time_since_epoch())
                .count();
        rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr preview_publisher_;
        rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr pnp_publisher_;
        rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_publisher_;
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr capture_service_, calibrate_service_;
        rclcpp::TimerBase::SharedPtr preview_timer_, status_timer_;
    };
} // namespace tools

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    int exit_code = 0;
    try {
        rclcpp::spin(std::make_shared<tools::CameraCalibrationNode>());
    } catch (const std::exception &error) {
        RCLCPP_ERROR(rclcpp::get_logger("camera_calibration"), "%s", error.what());
        exit_code = 1;
    }
    rclcpp::shutdown();
    return exit_code;
}

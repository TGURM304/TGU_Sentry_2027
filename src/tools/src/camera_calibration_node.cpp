#include "camera_calibration/calibration.hpp"
#include "camera_calibration/coverage.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace tools {
    namespace fs = std::filesystem;
    using Clock = std::chrono::steady_clock;

    class CameraCalibrationNode final : public rclcpp::Node {
    public:
        CameraCalibrationNode() : Node("camera_calibration") {
            cv::setNumThreads(1);
            rcl_interfaces::msg::ParameterDescriptor descriptor;
            descriptor.read_only = true;
            const auto image_topic = declare_parameter("image_topic", std::string("/camera/image_raw"), descriptor);
            const auto directory = declare_parameter("image_directory", std::string("data/camera_calibration/circles"),
                                                     descriptor);
            const int timeout_ms = declare_parameter("image_timeout_ms", 1000, descriptor);
            const int status_ms = declare_parameter("status_period_ms", 1000, descriptor);
            const double preview_fps = declare_parameter("preview_fps", 5.0, descriptor);
            preview_width_ = declare_parameter("preview_width", 960, descriptor);
            jpeg_quality_ = declare_parameter("jpeg_quality", 70, descriptor);
            board_.columns = declare_parameter("board_columns", 4, descriptor);
            board_.rows = declare_parameter("board_rows", 11, descriptor);
            board_.column_spacing_mm = declare_parameter("column_spacing_mm", 20.0, descriptor);
            board_.row_spacing_mm = declare_parameter("row_spacing_mm", 10.0, descriptor);
            const auto circle_color = declare_parameter("circle_color", std::string("black"), descriptor);
            if (circle_color != "black" && circle_color != "white")
                throw std::invalid_argument("circle_color 只能填写 black 或 white");
            board_.white_circles = circle_color == "white";
            board_.minimum_views = declare_parameter("minimum_views", 12, descriptor);
            coverage_target_ = declare_parameter("coverage_views_per_bin", 2, descriptor);
            const double preview_ns = 1e9 / preview_fps;
            if (image_topic.empty() || directory.empty() || timeout_ms <= 0 || status_ms <= 0 ||
                preview_width_ <= 0 || jpeg_quality_ < 1 || jpeg_quality_ > 100 ||
                board_.columns < 2 || board_.rows < 2 || board_.minimum_views < 3 || coverage_target_ <= 0 ||
                !std::isfinite(board_.column_spacing_mm) || board_.column_spacing_mm <= 0 ||
                !std::isfinite(board_.row_spacing_mm) || board_.row_spacing_mm <= 0)
                throw std::invalid_argument("请检查标定路径、运行周期和圆点板参数");
            if (!std::isfinite(preview_fps) || preview_fps <= 0 || !std::isfinite(preview_ns) || preview_ns < 1 ||
                preview_ns >= static_cast<double>(std::chrono::nanoseconds::max().count()))
                throw std::invalid_argument("preview_fps must produce a finite positive timer period");
            image_directory_ = fs::absolute(directory);
            image_timeout_ = std::chrono::milliseconds{timeout_ms};
            samples_ = load_samples(image_directory_, board_);
            for (const auto &image_points: samples_.image_points)
                coverage_.add(describe_view(image_points, board_, samples_.image_size));

            const auto qos = rclcpp::SensorDataQoS().keep_last(1);
            image_subscription_ = create_subscription<sensor_msgs::msg::Image>(image_topic, qos,
                                                                               [this](
                                                                           sensor_msgs::msg::Image::ConstSharedPtr
                                                                           image) {
                                                                                   try {
                                                                                       image_view(*image);
                                                                                       latest_image_ = std::move(image);
                                                                                       received_at_ = Clock::now();
                                                                                       image_error_.clear();
                                                                                   } catch (const std::exception &
                                                                                       error) {
                                                                                       latest_image_.reset();
                                                                                       if (image_error_ != error.what())
                                                                                           RCLCPP_WARN(
                                                                                           get_logger(), "%s",
                                                                                           error.what());
                                                                                       image_error_ = error.what();
                                                                                   }
                                                                               });
            preview_publisher_ = create_publisher<sensor_msgs::msg::CompressedImage>("~/image/compressed", qos);
            status_publisher_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("~/status", 5);
            capture_service_ = create_service<std_srvs::srv::Trigger>("~/capture",
                                                                      [this](
                                                                  const std_srvs::srv::Trigger::Request::SharedPtr,
                                                                  std_srvs::srv::Trigger::Response::SharedPtr
                                                                  response) {
                                                                          try {
                                                                              save_sample();
                                                                              response->success = true;
                                                                              response->message =
                                                                                      "已保存图片，共 " + std::to_string(
                                                                                          samples_.paths.size()) + " 张";
                                                                          } catch (const std::exception &error) {
                                                                              response->message = error.what();
                                                                          }
                                                                          last_action_ = response->message;
                                                                          publish_status();
                                                                      });
            calibrate_service_ = create_service<std_srvs::srv::Trigger>("~/calibrate",
                                                                        [this](
                                                                    const std_srvs::srv::Trigger::Request::SharedPtr,
                                                                    std_srvs::srv::Trigger::Response::SharedPtr
                                                                    response) {
                                                                            try {
                                                                                const auto result = calibrate(
                                                                                    samples_, board_);
                                                                                std::cout << "\n标定结果\n" <<
                                                                                        format_calibration(
                                                                                            board_, samples_,
                                                                                            result) << std::flush;
                                                                                response->success = true;
                                                                                response->message =
                                                                                        "标定完成，RMS " + std::to_string(
                                                                                            result.rms) +
                                                                                        " px，详细结果已输出到运行终端";
                                                                            } catch (const std::exception &error) {
                                                                                response->message = error.what();
                                                                            }
                                                                            last_action_ = response->message;
                                                                            publish_status();
                                                                        });
            preview_timer_ = create_wall_timer(std::chrono::nanoseconds{
                                                   static_cast<std::chrono::nanoseconds::rep>(preview_ns)
                                               }, [this] { publish_preview(); });
            status_timer_ = create_wall_timer(std::chrono::milliseconds{status_ms}, [this] { publish_status(); });
            RCLCPP_INFO(get_logger(), "Loaded %zu calibration images, subscribing to %s",
                        samples_.paths.size(), image_topic.c_str());
        }

    private:
        static cv::Mat image_view(const sensor_msgs::msg::Image &image) {
            const auto row_bytes = static_cast<std::uint64_t>(image.width) * 3;
            if (image.encoding != "bgr8" || image.width == 0 || image.height == 0 ||
                image.width > static_cast<unsigned int>(std::numeric_limits<int>::max()) ||
                image.height > static_cast<unsigned int>(std::numeric_limits<int>::max()) ||
                image.step < row_bytes || image.data.size() < static_cast<std::uint64_t>(image.step) * image.height)
                throw std::runtime_error("需要具有完整缓冲区的 bgr8 原始图像");
            // 消息持有图像内存，预览与采图仅创建只读视图
            return cv::Mat(static_cast<int>(image.height), static_cast<int>(image.width), CV_8UC3,
                           const_cast<std::uint8_t *>(image.data.data()), image.step);
        }

        bool has_fresh_image() const {
            if (!latest_image_ || Clock::now() - received_at_ >= image_timeout_) return false;
            // 同时检查消息时间戳，避免阻塞回调后将 DDS 积压的旧帧当成新图像
            const auto age = now() - rclcpp::Time(latest_image_->header.stamp, get_clock()->get_clock_type());
            return age.nanoseconds() >= 0 && age.nanoseconds() <
                   std::chrono::duration_cast<std::chrono::nanoseconds>(image_timeout_).count();
        }

        void publish_preview() {
            if (preview_publisher_->get_subscription_count() == 0) return;
            try {
                sensor_msgs::msg::CompressedImage message;
                message.header.stamp = now();
                message.format = "bgr8; jpeg compressed bgr8";
                cv::Mat preview;
                std::optional<SampleView> current;
                if (has_fresh_image()) {
                    message.header = latest_image_->header;
                    const auto image = image_view(*latest_image_);
                    const double scale = std::min(1.0, static_cast<double>(preview_width_) / image.cols);
                    cv::resize(image, preview, {}, scale, scale);
                    std::vector<cv::Point2f> image_points;
                    const bool found = detect_points(preview, board_, image_points);
                    if (found) current = describe_view(image_points, board_, preview.size());
                    cv::drawChessboardCorners(preview, {board_.columns, board_.rows}, image_points, found);
                } else {
                    // 输入中断时覆盖旧画面，避免 Foxglove 把缓存当成实时图像
                    preview = cv::Mat(360, preview_width_, CV_8UC3, cv::Scalar(20, 20, 20));
                    cv::putText(preview, "Waiting for fresh camera images", {20, 50},
                                cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 180, 255), 2);
                }
                draw_coverage(preview, coverage_, coverage_target_, samples_.paths.size(), board_.minimum_views,
                              current);
                if (!cv::imencode(".jpg", preview, message.data, {cv::IMWRITE_JPEG_QUALITY, jpeg_quality_}))
                    throw std::runtime_error("JPEG preview encoding failed");
                preview_publisher_->publish(message);
                preview_error_.clear();
            } catch (const std::exception &error) {
                preview_error_ = error.what();
                RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
            }
        }

        void save_sample() {
            if (!image_error_.empty()) throw std::runtime_error(image_error_);
            if (!has_fresh_image()) throw std::runtime_error("暂无新鲜相机图像，请等待相机恢复取流");
            const auto image = image_view(*latest_image_);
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
                if (!cv::imwrite(temporary.string(), image)) throw std::runtime_error("图片保存失败 " + path.string());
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

        void publish_status() {
            diagnostic_msgs::msg::DiagnosticArray message;
            message.header.stamp = now();
            diagnostic_msgs::msg::DiagnosticStatus status;
            status.name = get_fully_qualified_name() + std::string("/calibration");
            const bool fresh = has_fresh_image();
            status.level = !image_error_.empty()
                               ? status.ERROR
                               : !fresh || !preview_error_.empty()
                                     ? status.WARN
                                     : status.OK;
            status.message = !image_error_.empty()
                                 ? image_error_
                                 : !fresh
                                       ? "等待新鲜相机图像"
                                       : !preview_error_.empty()
                                             ? preview_error_
                                             : "相机图像正常";
            auto add = [&status](const std::string &key, const std::string &value) {
                diagnostic_msgs::msg::KeyValue item;
                item.key = key;
                item.value = value;
                status.values.push_back(std::move(item));
            };
            add("saved_images", std::to_string(samples_.paths.size()));
            add("minimum_views", std::to_string(board_.minimum_views));
            add("image_fresh", fresh ? "1" : "0");
            add("last_action", last_action_);
            add("image_directory", image_directory_.string());
            add("coverage_position_percent", std::to_string(coverage_.position_progress(coverage_target_)));
            add("coverage_size_percent", std::to_string(coverage_.size_progress(coverage_target_)));
            add("coverage_tilt_percent", std::to_string(coverage_.tilt_progress(coverage_target_)));
            add("next_capture_hint", coverage_.next_hint(coverage_target_).chinese);
            message.status.push_back(std::move(status));
            status_publisher_->publish(message);
        }

        BoardConfig board_;
        CalibrationSamples samples_;
        CalibrationCoverage coverage_;
        int coverage_target_ = 2;
        fs::path image_directory_;
        int preview_width_ = 960, jpeg_quality_ = 70;
        std::chrono::milliseconds image_timeout_{1000};
        sensor_msgs::msg::Image::ConstSharedPtr latest_image_;
        Clock::time_point received_at_{};
        std::string image_error_, preview_error_, last_action_;
        std::size_t sequence_ = 0;
        const std::int64_t session_ = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_subscription_;
        rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr preview_publisher_;
        rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_publisher_;
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr capture_service_, calibrate_service_;
        rclcpp::TimerBase::SharedPtr preview_timer_, status_timer_;
    };
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<tools::CameraCalibrationNode>());
    } catch (const std::exception &error) {
        RCLCPP_ERROR(rclcpp::get_logger("camera_calibration"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}

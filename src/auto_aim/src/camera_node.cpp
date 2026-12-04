#include "camera/camera.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/image_encodings.hpp>

namespace auto_aim {
    using SteadyClock = std::chrono::steady_clock;
    using Milliseconds = std::chrono::milliseconds;

    class CameraNode final : public rclcpp::Node {
    public:
        CameraNode() : Node("camera") {
            load_parameters();
            camera_ = std::make_unique<Camera>(config_);
            auto qos = rclcpp::SensorDataQoS().keep_last(1);
            image_publisher_ = create_publisher<sensor_msgs::msg::Image>("~/image_raw", qos);
            info_publisher_ = create_publisher<sensor_msgs::msg::CameraInfo>("~/camera_info", qos);
            status_publisher_ =
                    create_publisher<diagnostic_msgs::msg::DiagnosticArray>("~/status", 5);
            preview_publisher_ = create_publisher<sensor_msgs::msg::CompressedImage>(
                "~/image_raw/compressed", qos);
            preview_message_.format = "bgr8; jpeg compressed bgr8";
            preview_timer_ = create_wall_timer(preview_period_, [this] { publish_preview(); });
            status_timer_ = create_wall_timer(status_period_, [this] { publish_status(); });
            worker_ = std::thread([this] { capture(); });
        }

        ~CameraNode() override {
            stopping_ = true;
            wake_.notify_all();
            if (worker_.joinable()) worker_.join();
        }

    private:
        void load_parameters() {
            rcl_interfaces::msg::ParameterDescriptor descriptor;
            descriptor.read_only = true;
            config_.serial_number = declare_parameter("serial_number", std::string{}, descriptor);

            auto period = [this, &descriptor](const char *name, int value) {
                const int result = declare_parameter(name, value, descriptor);
                if (result <= 0) throw std::invalid_argument(std::string(name) + " must be positive");
                return Milliseconds{result};
            };
            read_timeout_ = period("read_timeout_ms", 100);
            frame_timeout_ = period("frame_timeout_ms", 1000);
            reconnect_period_ = period("reconnect_period_ms", 1000);
            status_period_ = period("status_period_ms", 1000);
            const double preview_fps = declare_parameter("preview_fps", 15.0, descriptor);
            const double preview_ns = 1e9 / preview_fps;
            if (!std::isfinite(preview_fps) || preview_fps <= 0 ||
                !std::isfinite(preview_ns) || preview_ns < 1 ||
                preview_ns >= static_cast<double>(std::chrono::nanoseconds::max().count())) {
                throw std::invalid_argument("preview_fps must produce a finite positive timer period");
            }
            preview_period_ = std::chrono::nanoseconds{
                static_cast<std::chrono::nanoseconds::rep>(preview_ns)
            };
            const int jpeg_quality = declare_parameter("jpeg_quality", 80, descriptor);
            if (jpeg_quality < 1 || jpeg_quality > 100)
                throw std::invalid_argument("jpeg_quality must be between 1 and 100");
            jpeg_parameters_ = {cv::IMWRITE_JPEG_QUALITY, jpeg_quality};
            if (frame_timeout_ < read_timeout_)
                throw std::invalid_argument("frame_timeout_ms must be >= read_timeout_ms");

            config_.exposure_us = declare_parameter("exposure_us", 800.0, descriptor);
            config_.gain = declare_parameter("gain", 0.0, descriptor);
            const int quality = declare_parameter("bayer_conversion_quality", -1, descriptor);
            if (quality < -1)
                throw std::invalid_argument("bayer_conversion_quality must be -1 or between 0 and 3");
            if (quality >= 0) config_.bayer_conversion_quality = quality;
            const double rate = declare_parameter("frame_rate", 120.0, descriptor);
            if (rate != 0) config_.frame_rate = rate;

            frame_id_ = declare_parameter("camera_frame_id",
                                          std::string("camera_optical_frame"), descriptor);
            if (frame_id_.empty()) throw std::invalid_argument("camera_frame_id must be nonempty");
            const int width = declare_parameter("calibration_width", 0, descriptor);
            const int height = declare_parameter("calibration_height", 0, descriptor);
            const auto matrix = declare_parameter("camera_matrix", std::vector<double>{}, descriptor);
            const auto distortion = declare_parameter(
                "distortion_coefficients", std::vector<double>{}, descriptor);
            if (width < 0 || height < 0)
                throw std::invalid_argument("Calibration dimensions must be nonnegative");
            if (matrix.empty()) {
                if (width != 0 || height != 0 || !distortion.empty())
                    throw std::invalid_argument("Calibration requires camera_matrix and dimensions");
                RCLCPP_WARN(get_logger(), "No camera calibration configured, publishing uncalibrated CameraInfo");
                return;
            }
            const auto finite = [](const auto &values) {
                return std::all_of(values.begin(), values.end(),
                                   [](double value) { return std::isfinite(value); });
            };
            if (matrix.size() != 9 || width == 0 || height == 0 ||
                !finite(matrix) || !finite(distortion) ||
                matrix[0] <= 0 || matrix[4] <= 0 ||
                matrix[6] != 0 || matrix[7] != 0 || matrix[8] != 1 ||
                (!distortion.empty() && distortion.size() != 5)) {
                throw std::invalid_argument("Expected a valid 3x3 intrinsic matrix and 5 plumb_bob coefficients");
            }
            calibration_.width = width;
            calibration_.height = height;
            calibration_.distortion_model = "plumb_bob";
            calibration_.d = distortion.empty() ? std::vector<double>(5, 0.0) : distortion;
            std::copy(matrix.begin(), matrix.end(), calibration_.k.begin());
            calibration_.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
            calibration_.p = {
                matrix[0], matrix[1], matrix[2], 0,
                matrix[3], matrix[4], matrix[5], 0,
                matrix[6], matrix[7], matrix[8], 0
            };
        }

        void capture() {
            // One buffer may be encoded while another is queued for preview.
            std::array<sensor_msgs::msg::Image::SharedPtr, 3> image_buffers;
            for (auto &image: image_buffers)
                image = std::make_shared<sensor_msgs::msg::Image>();
            while (!stopping_ && rclcpp::ok(get_node_base_interface()->get_context())) {
                try {
                    camera_->open();
                    {
                        std::lock_guard lock(state_mutex_);
                        connected_ = true;
                        error_.clear();
                    }
                    RCLCPP_INFO(get_logger(), "USB camera connected");
                    auto last_frame = SteadyClock::now();
                    while (!stopping_ && rclcpp::ok(get_node_base_interface()->get_context())) {
                        const auto available = std::find_if(
                            image_buffers.begin(), image_buffers.end(),
                            [](const auto &image) { return image.use_count() == 1; });
                        if (available == image_buffers.end()) {
                            std::this_thread::sleep_for(Milliseconds{1});
                            continue;
                        }
                        auto image = *available;
                        auto frame = camera_->read(image->data, read_timeout_);
                        if (!frame) {
                            {
                                std::lock_guard lock(state_mutex_);
                                ++timeouts_;
                            }
                            if (SteadyClock::now() - last_frame >= frame_timeout_)
                                throw std::runtime_error("Camera frame timeout, reopening device");
                            continue;
                        }
                        last_frame = frame->received_at;
                        publish_frame(*frame, image);
                    }
                } catch (const std::exception &error) {
                    std::lock_guard lock(state_mutex_);
                    connected_ = false;
                    if (error_ != error.what())
                        RCLCPP_WARN(get_logger(), "%s", error.what());
                    error_ = error.what();
                }
                camera_->close();
                {
                    std::lock_guard lock(state_mutex_);
                    connected_ = false;
                }
                std::unique_lock lock(wait_mutex_);
                wake_.wait_for(lock, reconnect_period_, [this] { return stopping_.load(); });
            }
        }

        void publish_frame(const CameraFrame &frame,
                           const sensor_msgs::msg::Image::SharedPtr &image) {
            auto stamp = now();
            // Map the local receipt time into ROS time. Device ticks need separate synchronization.
            // With simulated time, use the current ROS time without subtracting wall-clock duration.
            if (!get_clock()->ros_time_is_active()) {
                const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(
                    SteadyClock::now() - frame.received_at);
                stamp = stamp - rclcpp::Duration::from_nanoseconds(elapsed.count());
            }
            std_msgs::msg::Header header;
            header.stamp = stamp;
            header.frame_id = frame_id_;
            image->header = header;
            image->height = frame.image.rows;
            image->width = frame.image.cols;
            image->encoding = sensor_msgs::image_encodings::BGR8;
            image->is_bigendian = false;
            image->step = image->width * 3;
            const bool calibrated = calibration_.k[0] != 0 &&
                                    calibration_.width == image->width && calibration_.height == image->height;
            auto info = calibrated ? calibration_ : sensor_msgs::msg::CameraInfo{};
            info.header = header;
            info.width = image->width;
            info.height = image->height;
            info_publisher_->publish(info);
            if (image_publisher_->get_subscription_count() > 0)
                image_publisher_->publish(*image);
            if (preview_publisher_->get_subscription_count() > 0) {
                std::lock_guard lock(preview_mutex_);
                preview_image_ = image;
                preview_received_at_ = frame.received_at;
            }

            std::lock_guard lock(state_mutex_);
            ++frames_;
            width_ = image->width;
            height_ = image->height;
            calibrated_ = calibrated;
            last_frame_at_ = frame.received_at;
            device_timestamp_ = frame.device_timestamp;
            sequence_ = frame.sequence;
        }

        void publish_preview() {
            sensor_msgs::msg::Image::ConstSharedPtr image;
            {
                std::lock_guard lock(preview_mutex_);
                if (!preview_image_) return;
                if (preview_publisher_->get_subscription_count() == 0 ||
                    SteadyClock::now() - preview_received_at_ >= frame_timeout_) {
                    preview_image_.reset();
                    return;
                }
                image = std::move(preview_image_);
            }
            preview_message_.header = image->header;
            try {
                // Read-only view. The shared message keeps its pool buffer alive.
                const cv::Mat view(image->height, image->width, CV_8UC3,
                                   const_cast<std::uint8_t *>(image->data.data()), image->step);
                if (!cv::imencode(".jpg", view, preview_message_.data, jpeg_parameters_)) {
                    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                                          "JPEG preview encoding failed");
                    return;
                }
                preview_publisher_->publish(preview_message_);
            } catch (const cv::Exception &error) {
                RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                                      "JPEG preview: %s", error.what());
            }
        }

        void publish_status() {
            diagnostic_msgs::msg::DiagnosticArray message;
            message.header.stamp = now();
            diagnostic_msgs::msg::DiagnosticStatus status;
            status.name = get_fully_qualified_name() + std::string("/camera");
            status.hardware_id = config_.serial_number.empty() ? "hikrobot_usb" : config_.serial_number;
            std::lock_guard lock(state_mutex_);
            const auto sample_time = SteadyClock::now();
            const double elapsed = std::chrono::duration<double>(
                sample_time - fps_sample_at_).count();
            const double fps = elapsed > 0
                                   ? static_cast<double>(frames_ - fps_sample_frames_) / elapsed
                                   : 0.0;
            fps_sample_at_ = sample_time;
            fps_sample_frames_ = frames_;
            const bool stale = frames_ == 0 ||
                               sample_time - last_frame_at_ >= frame_timeout_;
            status.level = !connected_ ? status.ERROR : (stale || !calibrated_ ? status.WARN : status.OK);
            status.message = !connected_
                                 ? (error_.empty() ? "Connecting" : error_)
                                 : (stale
                                        ? "Waiting for frames"
                                        : (calibrated_
                                               ? "Streaming"
                                               : "Streaming, calibration missing or resolution mismatch"));
            auto add = [&status](const char *key, auto value) {
                diagnostic_msgs::msg::KeyValue item;
                item.key = key;
                item.value = std::to_string(value);
                status.values.push_back(std::move(item));
            };
            add("connected", connected_);
            add("frames", frames_);
            add("fps", fps);
            add("read_timeouts", timeouts_);
            add("width", width_);
            add("height", height_);
            add("calibrated", calibrated_);
            add("device_timestamp_ticks", device_timestamp_);
            add("frame_sequence", sequence_);
            message.status.push_back(std::move(status));
            status_publisher_->publish(message);
        }

        CameraConfig config_;
        sensor_msgs::msg::CameraInfo calibration_;
        std::string frame_id_;
        Milliseconds read_timeout_{100}, frame_timeout_{1000};
        Milliseconds reconnect_period_{1000}, status_period_{1000};
        std::unique_ptr<Camera> camera_;
        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_publisher_;
        rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_publisher_;
        rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_publisher_;
        rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr preview_publisher_;
        rclcpp::TimerBase::SharedPtr preview_timer_;
        std::chrono::nanoseconds preview_period_{66666666};
        sensor_msgs::msg::CompressedImage preview_message_;
        std::vector<int> jpeg_parameters_;
        std::mutex preview_mutex_;
        sensor_msgs::msg::Image::ConstSharedPtr preview_image_;
        SteadyClock::time_point preview_received_at_{};
        rclcpp::TimerBase::SharedPtr status_timer_;
        std::atomic<bool> stopping_{false};
        std::mutex state_mutex_, wait_mutex_;
        std::condition_variable wake_;
        bool connected_ = false, calibrated_ = false;
        std::string error_;
        std::uint64_t frames_ = 0, timeouts_ = 0, device_timestamp_ = 0;
        std::uint32_t width_ = 0, height_ = 0, sequence_ = 0;
        SteadyClock::time_point last_frame_at_{};
        SteadyClock::time_point fps_sample_at_ = SteadyClock::now();
        std::uint64_t fps_sample_frames_ = 0;
        std::thread worker_;
    };
} // namespace auto_aim

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<auto_aim::CameraNode>());
    } catch (const std::exception &error) {
        RCLCPP_ERROR(rclcpp::get_logger("camera"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}

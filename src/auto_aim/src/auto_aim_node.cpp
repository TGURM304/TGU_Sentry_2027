#include "camera/camera.hpp"
#include "detector/detector.hpp"
#include "debug/debug_renderer.hpp"
#include "solver/pose_solver.hpp"
#include "tracker/tracker.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <iterator>
#include <limits>
#include <optional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <interfaces/msg/armor_pose_array.hpp>
#include <interfaces/msg/tracked_target_array.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/quaternion.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/header.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace auto_aim {
    using SteadyClock = std::chrono::steady_clock;
    using Milliseconds = std::chrono::milliseconds;

    class AutoAimNode final : public rclcpp::Node {
    public:
        AutoAimNode() : Node("auto_aim") {
            // 小尺寸预处理使用单线程，避免与相机和推理线程争抢 CPU
            cv::setNumThreads(1);
            rcl_interfaces::msg::ParameterDescriptor descriptor;
            descriptor.read_only = true;
            CameraConfig camera_config;
            camera_config.serial_number = declare_parameter("serial_number", std::string{}, descriptor);
            camera_config.exposure_us = declare_parameter("exposure_us", 5000.0, descriptor);
            camera_config.gain = declare_parameter("gain", 1.0, descriptor);
            const double frame_rate = declare_parameter("frame_rate", 165.0, descriptor);
            if (frame_rate != 0) camera_config.frame_rate = frame_rate;
            const int quality = declare_parameter("bayer_conversion_quality", 0, descriptor);
            if (quality < -1) throw std::invalid_argument("bayer_conversion_quality must be -1 or between 0 and 3");
            if (quality >= 0) camera_config.bayer_conversion_quality = quality;
            camera_ = std::make_unique<Camera>(camera_config);
            camera_frame_id_ = declare_parameter("camera_frame_id", std::string("camera_optical_frame"), descriptor);
            if (camera_frame_id_.empty()) throw std::invalid_argument("camera_frame_id must be nonempty");
            camera_body_frame_id_ = declare_parameter("camera_body_frame_id", std::string("camera"), descriptor);
            if (camera_body_frame_id_.empty()) throw std::invalid_argument("camera_body_frame_id must be nonempty");
            const auto config_path = declare_parameter("detector_config", std::string{}, descriptor);
            if (config_path.empty()) throw std::invalid_argument("detector_config must be nonempty");
            const auto config = load_detector_config(config_path);
            detector_ = make_detector(config);
            device_ = config.device;
            PoseSolverConfig pose_config;
            pose_config.image_size.width = declare_parameter("calibration_width", 0, descriptor);
            pose_config.image_size.height = declare_parameter("calibration_height", 0, descriptor);
            const auto matrix = declare_parameter("camera_matrix", std::vector<double>{}, descriptor);
            const auto distortion = declare_parameter("distortion_coefficients",
                                                      std::vector<double>{}, descriptor);
            if (matrix.size() != 9 || distortion.size() != 5)
                throw std::invalid_argument(
                    "Camera calibration requires nine matrix values and five distortion values");
            std::copy(matrix.begin(), matrix.end(), pose_config.camera_matrix.val);
            std::copy(distortion.begin(), distortion.end(), pose_config.distortion.val);
            pose_config.small_armor_width_m = declare_parameter("small_armor_width_m", 0.0, descriptor);
            pose_config.big_armor_width_m = declare_parameter("big_armor_width_m", 0.0, descriptor);
            pose_config.lightbar_length_m = declare_parameter("lightbar_length_m", 0.0, descriptor);
            pose_config.max_reprojection_rms_px =
                    declare_parameter("max_reprojection_rms_px", 0.0, descriptor);
            pose_config.max_reprojection_rms_ratio =
                    declare_parameter("max_reprojection_rms_ratio", 0.02, descriptor);
            pose_solver_ = std::make_unique<PoseSolver>(pose_config);
            TrackerConfig tracker_config;
            tracker_config.max_match_distance_m = declare_parameter("tracker_max_match_distance_m", 0.4, descriptor);
            tracker_config.confirmation_duration = Milliseconds{
                declare_parameter("tracker_confirmation_ms", 30, descriptor)
            };
            tracker_config.lost_timeout = Milliseconds{
                declare_parameter("tracker_lost_timeout_ms", 150, descriptor)
            };
            tracker_config.position_gain = declare_parameter("tracker_position_gain", 0.7, descriptor);
            tracker_config.velocity_gain = declare_parameter("tracker_velocity_gain", 0.05, descriptor);
            tracker_config.switch_margin_m = declare_parameter("tracker_switch_margin_m", 0.4, descriptor);
            tracker_config.switch_hold = Milliseconds{
                declare_parameter("tracker_switch_hold_ms", 80, descriptor)
            };
            tracker_config.max_angular_rate_radps =
                    declare_parameter("tracker_max_angular_rate_radps", 12.0, descriptor);
            tracker_ = std::make_unique<Tracker>(tracker_config);
            imu_topic_ = declare_parameter("imu_topic", std::string("/robot_state/imu"), descriptor);
            imu_frame_id_ = declare_parameter("imu_frame_id", std::string("imu_link"), descriptor);
            imu_max_skew_ = Milliseconds{declare_parameter("imu_max_skew_ms", 20, descriptor)};
            if (imu_topic_.empty() || imu_frame_id_.empty() || imu_max_skew_.count() <= 0)
                throw std::invalid_argument("Invalid IMU topic, frame or timestamp tolerance");
            tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
            tf_listener_ = std::make_unique<tf2_ros::TransformListener>(
                *tf_buffer_, get_node_base_interface(), get_node_logging_interface(),
                get_node_parameters_interface(), get_node_topics_interface(), false);
            const int timeout_ms = declare_parameter("frame_timeout_ms", 1000, descriptor);
            const int read_ms = declare_parameter("read_timeout_ms", 100, descriptor);
            const int reconnect_ms = declare_parameter("reconnect_period_ms", 1000, descriptor);
            const int status_ms = declare_parameter("status_period_ms", 1000, descriptor);
            debug_enabled_ = declare_parameter("debug_enabled", true, descriptor);
            publish_pose_array_ = declare_parameter("publish_pose_array", false, descriptor);
            const double debug_fps = declare_parameter("debug_fps", 30.0, descriptor);
            const int debug_jpeg_quality = declare_parameter("debug_jpeg_quality", 70, descriptor);
            DebugRendererConfig debug_config;
            debug_config.camera_matrix = pose_config.camera_matrix;
            debug_config.distortion = pose_config.distortion;
            debug_config.small_armor_width_m =
                    declare_parameter("debug_small_armor_width_m", 0.140, descriptor);
            debug_config.small_armor_height_m =
                    declare_parameter("debug_small_armor_height_m", 0.125, descriptor);
            debug_config.big_armor_width_m =
                    declare_parameter("debug_big_armor_width_m", 0.235, descriptor);
            debug_config.big_armor_height_m =
                    declare_parameter("debug_big_armor_height_m", 0.127, descriptor);
            debug_config.armor_depth_m =
                    declare_parameter("debug_armor_depth_m", 0.020, descriptor);
            debug_config.image_width = declare_parameter("debug_width", 960, descriptor);
            debug_config.panel_width = declare_parameter("debug_panel_width", 320, descriptor);
            debug_config.show_status = declare_parameter("debug_show_status", true, descriptor);
            debug_config.show_performance = declare_parameter("debug_show_performance", true, descriptor);
            debug_config.show_frame_info = declare_parameter("debug_show_frame_info", true, descriptor);
            debug_config.show_diagnostics = declare_parameter("debug_show_diagnostics", true, descriptor);
            const double debug_ns = 1e9 / debug_fps;
            if (read_ms <= 0 || timeout_ms < read_ms || status_ms <= 0 || reconnect_ms <= 0)
                throw std::invalid_argument("Periods must be positive and frame_timeout_ms must be >= read_timeout_ms");
            if (!std::isfinite(debug_fps) || debug_fps <= 0 ||
                !std::isfinite(debug_ns) || debug_ns < 1 ||
                debug_ns >= static_cast<double>(std::chrono::nanoseconds::max().count()))
                throw std::invalid_argument("debug_fps must produce a finite positive timer period");
            if (debug_jpeg_quality < 1 || debug_jpeg_quality > 100)
                throw std::invalid_argument("debug_jpeg_quality must be between 1 and 100");
            debug_renderer_ = std::make_unique<DebugRenderer>(debug_config);
            frame_timeout_ = Milliseconds{timeout_ms};
            read_timeout_ = Milliseconds{read_ms};
            reconnect_period_ = Milliseconds{reconnect_ms};
            jpeg_parameters_ = {cv::IMWRITE_JPEG_QUALITY, debug_jpeg_quality};
            preview_message_.format = "bgr8; jpeg compressed bgr8";
            const auto qos = rclcpp::SensorDataQoS().keep_last(1);
            preview_publisher_ = create_publisher<sensor_msgs::msg::CompressedImage>(
                "~/debug/image/compressed", qos);
            status_publisher_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("~/status", 5);
            if (publish_pose_array_)
                pose_publisher_ = create_publisher<geometry_msgs::msg::PoseArray>("~/poses", qos);
            armor_publisher_ = create_publisher<interfaces::msg::ArmorPoseArray>("~/armors", qos);
            tracked_publisher_ = create_publisher<interfaces::msg::TrackedTargetArray>("~/tracked", qos);
            imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
                imu_topic_, rclcpp::SensorDataQoS().keep_last(100),
                [this](sensor_msgs::msg::Imu::ConstSharedPtr message) { receive_imu(*message); });
            if (debug_enabled_)
                preview_timer_ = create_wall_timer(std::chrono::nanoseconds{
                                                       static_cast<std::chrono::nanoseconds::rep>(debug_ns)
                                                   }, [this] { publish_preview(); });
            status_timer_ = create_wall_timer(Milliseconds{status_ms}, [this] { publish_status(); });
            worker_ = std::thread([this] { process_images(); });
            try {
                capture_worker_ = std::thread([this] { capture(); });
            } catch (...) {
                {
                    std::lock_guard lock(mutex_);
                    stopping_ = true;
                }
                wake_.notify_all();
                worker_.join();
                throw;
            }
            RCLCPP_INFO(get_logger(), "Detector ready on %s", device_.c_str());
        }

        ~AutoAimNode() override {
            {
                std::lock_guard lock(mutex_);
                stopping_ = true;
            }
            wake_.notify_all();
            if (capture_worker_.joinable()) capture_worker_.join();
            if (worker_.joinable()) worker_.join();
        }

    private:
        struct ImuSample {
            std::int64_t stamp_ns = 0;
            cv::Quatd orientation;
        };

        struct Frame {
            std::vector<std::uint8_t> storage;
            CameraFrame camera;
            std_msgs::msg::Header header;
            std::uint64_t connection_id = 0;
        };

        void receive_imu(const sensor_msgs::msg::Imu &message) {
            if (message.header.frame_id != imu_frame_id_ ||
                message.orientation_covariance[0] == -1.0)
                return;
            if (message.header.stamp.sec < 0 || message.header.stamp.nanosec >= 1000000000U)
                return;
            const auto stamp_ns = rclcpp::Time(message.header.stamp).nanoseconds();
            const auto &q = message.orientation;
            const double squared_norm = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
            if (stamp_ns <= 0 || !std::isfinite(squared_norm) || squared_norm <= 0)
                return;
            ImuSample sample;
            sample.stamp_ns = stamp_ns;
            sample.orientation = cv::Quatd{q.w, q.x, q.y, q.z}.normalize();
            std::lock_guard lock(imu_mutex_);
            if (!imu_history_.empty() && stamp_ns <= imu_history_.back().stamp_ns) {
                if (imu_history_.back().stamp_ns - stamp_ns < 1000000000LL) return;
                imu_history_.clear();
            }
            imu_history_.push_back(sample);
            while (imu_history_.size() > 100) imu_history_.pop_front();
        }

        std::optional<cv::Quatd> imu_orientation_at(std::int64_t stamp_ns) {
            std::lock_guard lock(imu_mutex_);
            const auto later = std::lower_bound(
                imu_history_.begin(), imu_history_.end(), stamp_ns,
                [](const ImuSample &sample, std::int64_t value) { return sample.stamp_ns < value; });
            const auto max_skew_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                imu_max_skew_).count();
            if (later != imu_history_.end() && later->stamp_ns == stamp_ns)
                return later->orientation;
            if (later != imu_history_.begin() && later != imu_history_.end()) {
                const auto &before = *std::prev(later);
                if (stamp_ns - before.stamp_ns <= max_skew_ns &&
                    later->stamp_ns - stamp_ns <= max_skew_ns) {
                    const double fraction = static_cast<double>(stamp_ns - before.stamp_ns) /
                                            static_cast<double>(later->stamp_ns - before.stamp_ns);
                    return cv::Quatd::slerp(before.orientation, later->orientation, fraction);
                }
            }
            if (later != imu_history_.begin()) {
                const auto &before = *std::prev(later);
                if (stamp_ns - before.stamp_ns <= max_skew_ns)
                    return before.orientation;
            }
            if (later != imu_history_.end() && later->stamp_ns - stamp_ns <= max_skew_ns)
                return later->orientation;
            return std::nullopt;
        }

        bool tracker_transform_at(const Frame &image, TrackerFrameTransform &transform,
                                  std::string &reason, bool &imu_available, bool &tf_available) {
            const auto stamp = rclcpp::Time(image.header.stamp);
            const auto orientation = imu_orientation_at(stamp.nanoseconds());
            imu_available = orientation.has_value();
            tf_available = false;
            if (!orientation) {
                reason = "No IMU orientation near image timestamp";
                if (!debug_enabled_ || preview_publisher_->get_subscription_count() == 0)
                    return false;
            }
            try {
                const auto extrinsic = tf_buffer_->lookupTransform(
                    imu_frame_id_, camera_body_frame_id_, stamp);
                const auto &q = extrinsic.transform.rotation;
                const double squared_norm = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
                if (!std::isfinite(squared_norm) || squared_norm <= 0) {
                    reason = "Invalid camera extrinsic rotation";
                    return false;
                }
                const auto &offset = extrinsic.transform.translation;
                if (!std::isfinite(offset.x) || !std::isfinite(offset.y) || !std::isfinite(offset.z)) {
                    reason = "Invalid camera extrinsic translation";
                    return false;
                }
                tf_available = true;
                if (!orientation) return false;
                transform.rotation_reference_imu = orientation->toRotMat3x3();
                transform.rotation_imu_camera =
                        cv::Quatd{q.w, q.x, q.y, q.z}.normalize().toRotMat3x3();
                transform.position_imu_camera_m = {offset.x, offset.y, offset.z};
                return true;
            } catch (const tf2::TransformException &error) {
                reason = error.what();
                return false;
            }
        }

        // 调用方持有状态锁，保证失效结果与连接及处理状态同步发布
        void publish_empty_results(std_msgs::msg::Header header) {
            header.frame_id = camera_body_frame_id_;
            geometry_msgs::msg::PoseArray poses;
            poses.header = header;
            if (pose_publisher_) pose_publisher_->publish(poses);
            interfaces::msg::ArmorPoseArray armors;
            armors.header = header;
            armor_publisher_->publish(armors);
            interfaces::msg::TrackedTargetArray tracked;
            tracked.header = header;
            tracked_publisher_->publish(tracked);
        }

        void capture() {
            // 取流、等待推理、正在推理及预览各自持有缓冲区，空闲帧由 SDK 直接写入
            std::array<std::shared_ptr<Frame>, 5> buffers;
            for (auto &frame: buffers) frame = std::make_shared<Frame>();
            while (!stopping_ && rclcpp::ok(get_node_base_interface()->get_context())) {
                bool disconnected = false;
                try {
                    camera_->open();
                    auto last_frame = SteadyClock::now();
                    {
                        std::lock_guard lock(mutex_);
                        if (connection_id_ > 0) ++reconnects_;
                        ++connection_id_;
                        connected_ = true;
                        camera_error_.clear();
                        last_processed_at_ = {};
                        detection_count_ = 0;
                    }
                    RCLCPP_INFO(get_logger(), "USB camera connected");
                    while (!stopping_ && rclcpp::ok(get_node_base_interface()->get_context())) {
                        const auto free = std::find_if(buffers.begin(), buffers.end(),
                                                       [](const auto &frame) { return frame.use_count() == 1; });
                        if (free == buffers.end()) {
                            std::this_thread::sleep_for(Milliseconds{1});
                            continue;
                        }
                        auto frame = *free;
                        auto captured = camera_->read(frame->storage, read_timeout_);
                        if (!captured) {
                            {
                                std::lock_guard lock(mutex_);
                                ++read_timeouts_;
                            }
                            if (SteadyClock::now() - last_frame >= frame_timeout_)
                                throw std::runtime_error("Camera frame timeout, reopening device");
                            continue;
                        }
                        last_frame = captured->received_at;
                        frame->camera = *captured;
                        auto stamp = now();
                        // 将 SDK 收帧时刻映射到 ROS 时间，设备计数单独保留
                        if (!get_clock()->ros_time_is_active())
                            stamp = stamp - rclcpp::Duration::from_nanoseconds(
                                        std::chrono::duration_cast<std::chrono::nanoseconds>(
                                            SteadyClock::now() - captured->received_at).count());
                        frame->header.stamp = stamp;
                        frame->header.frame_id = camera_frame_id_;
                        {
                            std::lock_guard lock(mutex_);
                            frame->connection_id = connection_id_;
                            ++received_frames_;
                            if (pending_image_) ++replaced_frames_;
                            pending_image_ = std::move(frame);
                            last_received_at_ = last_frame;
                            device_timestamp_ = captured->device_timestamp;
                            sequence_ = captured->sequence;
                        }
                        wake_.notify_one();
                    }
                } catch (const std::exception &error) {
                    std::lock_guard lock(mutex_);
                    disconnected = connected_;
                    connected_ = false;
                    if (camera_error_ != error.what())
                        RCLCPP_WARN(get_logger(), "%s", error.what());
                    camera_error_ = error.what();
                    last_error_ = error.what();
                }
                camera_->close();
                std::unique_lock lock(mutex_);
                tracker_->reset();
                last_tracking_compensated_.reset();
                last_tracker_transform_.reset();
                connected_ = false;
                pending_image_.reset();
                preview_image_.reset();
                preview_poses_.clear();
                pose_count_ = 0;
                tracked_count_ = 0;
                selected_track_id_ = 0;
                selected_observed_ = false;
                imu_compensated_ = false;
                if (disconnected && rclcpp::ok(get_node_base_interface()->get_context())) {
                    std_msgs::msg::Header header;
                    header.stamp = now();
                    publish_empty_results(header);
                }
                wake_.wait_for(lock, reconnect_period_, [this] { return stopping_.load(); });
            }
        }

        void process_images() {
            while (true) {
                std::shared_ptr<const Frame> image;
                {
                    std::unique_lock lock(mutex_);
                    wake_.wait(lock, [this] { return stopping_ || pending_image_; });
                    if (stopping_) return;
                    // 推理期间到达的新帧覆盖等待帧，共享所有权保护 SDK 图像缓冲区
                    image = std::move(pending_image_);
                    if (!connected_ || image->connection_id != connection_id_ ||
                        SteadyClock::now() - image->camera.received_at >= frame_timeout_)
                        continue;
                }
                try {
                    const auto start = SteadyClock::now();
                    auto detections = detector_->detect(image->camera.image);
                    const auto detected = SteadyClock::now();
                    TrackerFrameTransform tracker_transform;
                    std::string tracker_error;
                    bool imu_available = false, tf_available = false;
                    const bool tracking_available =
                            tracker_transform_at(*image, tracker_transform, tracker_error,
                                                 imu_available, tf_available);
                    if (!tracking_available) tracker_transform = {};
                    auto poses = pose_solver_->solve(detections, image->camera.image.size());
                    const auto solved = SteadyClock::now();
                    geometry_msgs::msg::PoseArray pose_message;
                    pose_message.header = image->header;
                    pose_message.header.frame_id = camera_body_frame_id_;
                    interfaces::msg::ArmorPoseArray armor_message;
                    armor_message.header = pose_message.header;
                    std::lock_guard lock(mutex_);
                    // 只让仍属当前连接且未超时的图像更新轨迹
                    if (!connected_ || image->connection_id != connection_id_ ||
                        SteadyClock::now() - image->camera.received_at >= frame_timeout_)
                        continue;
                    const auto tracking_started = SteadyClock::now();
                    TrackerResult tracking;
                    if (last_tracking_compensated_ &&
                        *last_tracking_compensated_ != tracking_available)
                        tracker_->rebase(*last_tracker_transform_, tracker_transform);
                    tracking = tracker_->update(poses, image->camera.received_at,
                                                image->connection_id, tracker_transform);
                    last_tracking_compensated_ = tracking_available;
                    last_tracker_transform_ = tracker_transform;
                    poses = std::move(tracking.observed_armors);
                    const bool publish_poses = pose_publisher_ && pose_publisher_->get_subscription_count() > 0;
                    const bool publish_armors = armor_publisher_->get_subscription_count() > 0;
                    if (publish_poses || publish_armors) {
                        if (publish_poses) pose_message.poses.reserve(poses.size());
                        if (publish_armors) armor_message.armors.reserve(poses.size());
                        for (const auto &armor: poses) {
                            geometry_msgs::msg::Pose pose;
                            pose.position.x = armor.position_camera_m[0];
                            pose.position.y = armor.position_camera_m[1];
                            pose.position.z = armor.position_camera_m[2];
                            cv::Matx33d rotation;
                            cv::Rodrigues(armor.rotation_vector, rotation);
                            const auto quaternion = cv::Quatd::createFromRotMat(rotation);
                            pose.orientation.w = quaternion.w;
                            pose.orientation.x = quaternion.x;
                            pose.orientation.y = quaternion.y;
                            pose.orientation.z = quaternion.z;
                            if (publish_poses) pose_message.poses.push_back(pose);
                            if (publish_armors) {
                                interfaces::msg::ArmorPose armor_pose;
                                armor_pose.pose = pose;
                                armor_pose.label = armor.detection.label;
                                armor_pose.color = armor.detection.color;
                                armor_pose.confidence = armor.detection.confidence;
                                armor_pose.reprojection_rms_px = armor.reprojection_rms_px;
                                armor_pose.yaw_valid = armor.yaw_camera_rad.has_value();
                                armor_pose.yaw_camera_rad = armor.yaw_camera_rad.value_or(0);
                                switch (armor.detection.type) {
                                    case ArmorType::small:
                                        armor_pose.armor_type = interfaces::msg::ArmorPose::TYPE_SMALL;
                                        break;
                                    case ArmorType::big:
                                        armor_pose.armor_type = interfaces::msg::ArmorPose::TYPE_BIG;
                                        break;
                                    default:
                                        armor_pose.armor_type = interfaces::msg::ArmorPose::TYPE_UNKNOWN;
                                        break;
                                }
                                armor_message.armors.push_back(std::move(armor_pose));
                            }
                        }
                    }
                    interfaces::msg::TrackedTargetArray tracked_message;
                    tracked_message.header = pose_message.header;
                    tracked_message.imu_compensated = tracking_available;
                    tracked_message.has_selected_target = tracking.selected_track_id.has_value();
                    tracked_message.selected_track_id = tracking.selected_track_id.value_or(0);
                    tracked_message.targets.reserve(tracking.targets.size());
                    bool selected_observed = false;
                    for (const auto &target: tracking.targets) {
                        auto &output = tracked_message.targets.emplace_back();
                        output.track_id = target.track_id;
                        output.state = static_cast<std::uint8_t>(target.state);
                        output.observed = target.observed;
                        output.observation_age_ms = static_cast<float>(std::chrono::duration<double, std::milli>(
                            image->camera.received_at - target.last_observed_at).count());
                        output.label = target.last_armor.detection.label;
                        output.color = target.last_armor.detection.color;
                        output.armor_type = target.last_armor.detection.type == ArmorType::small
                                                ? interfaces::msg::ArmorPose::TYPE_SMALL
                                                : interfaces::msg::ArmorPose::TYPE_BIG;
                        output.position.x = target.filtered_position_camera_m[0];
                        output.position.y = target.filtered_position_camera_m[1];
                        output.position.z = target.filtered_position_camera_m[2];
                        output.velocity.x = target.velocity_camera_mps[0];
                        output.velocity.y = target.velocity_camera_mps[1];
                        output.velocity.z = target.velocity_camera_mps[2];
                        if (tracking.selected_track_id == target.track_id)
                            selected_observed = target.observed;
                    }
                    tracked_message.selected_observed = selected_observed;
                    const auto finished = SteadyClock::now();
                    const double detect_ms = std::chrono::duration<double, std::milli>(detected - start).count();
                    const double pose_ms = std::chrono::duration<double, std::milli>(solved - detected).count();
                    const double track_ms =
                            std::chrono::duration<double, std::milli>(finished - tracking_started).count();
                    const double latency_ms = std::chrono::duration<double, std::milli>(
                        finished - image->camera.received_at).count();
                    ++processed_frames_;
                    detection_count_ = detections.size();
                    pose_count_ = poses.size();
                    tracked_count_ = tracking.targets.size();
                    selected_track_id_ = tracking.selected_track_id.value_or(0);
                    selected_observed_ = selected_observed;
                    imu_compensated_ = tracking_available;
                    tracker_error_ = std::move(tracker_error);
                    detect_ms_ = detect_ms;
                    pose_ms_ = pose_ms;
                    track_ms_ = track_ms;
                    latency_ms_ = latency_ms;
                    last_processed_at_ = finished;
                    error_.clear();
                    if (publish_poses) pose_publisher_->publish(pose_message);
                    if (publish_armors) armor_publisher_->publish(armor_message);
                    if (tracked_publisher_->get_subscription_count() > 0)
                        tracked_publisher_->publish(tracked_message);
                    if (debug_enabled_ && preview_publisher_->get_subscription_count() > 0) {
                        DebugSnapshot snapshot;
                        snapshot.camera_connected = true;
                        snapshot.imu_available = imu_available;
                        snapshot.tf_available = tf_available;
                        snapshot.processing_state = "RUNNING";
                        snapshot.current_error = tracker_error_;
                        snapshot.camera_fps = sampled_camera_fps_;
                        snapshot.processing_fps = sampled_processing_fps_;
                        snapshot.debug_fps = sampled_debug_fps_;
                        snapshot.processing_ms = std::chrono::duration<double, std::milli>(
                            finished - start).count();
                        snapshot.image_age_ms = latency_ms;
                        snapshot.replaced_frames = replaced_frames_;
                        snapshot.failed_frames = failed_frames_;
                        snapshot.image_width = image->camera.image.cols;
                        snapshot.image_height = image->camera.image.rows;
                        snapshot.sequence = image->camera.sequence;
                        snapshot.image_timestamp = cv::format("%.6f",
                                                              rclcpp::Time(image->header.stamp).seconds());
                        snapshot.timestamp_source = get_clock()->ros_time_is_active()
                                                        ? "ROS CLOCK"
                                                        : "HOST RECEIVE";
                        snapshot.connection_id = image->connection_id;
                        snapshot.read_timeouts = read_timeouts_;
                        snapshot.reconnects = reconnects_;
                        snapshot.encode_failures = encode_failures_;
                        snapshot.stale = false;
                        snapshot.last_error = last_error_;
                        preview_snapshot_ = std::move(snapshot);
                        preview_image_ = std::move(image);
                        preview_detections_ = std::move(detections);
                        preview_poses_ = std::move(poses);
                    }
                } catch (const std::exception &error) {
                    {
                        std::lock_guard lock(mutex_);
                        if (!connected_ || image->connection_id != connection_id_) continue;
                        const bool entering_error = error_.empty();
                        ++failed_frames_;
                        error_ = error.what();
                        last_error_ = error.what();
                        preview_image_.reset();
                        preview_poses_.clear();
                        pose_count_ = 0;
                        tracked_count_ = 0;
                        selected_track_id_ = 0;
                        selected_observed_ = false;
                        detection_count_ = 0;
                        imu_compensated_ = false;
                        tracker_->reset();
                        last_tracking_compensated_.reset();
                        last_tracker_transform_.reset();
                        if (entering_error) publish_empty_results(image->header);
                    }
                    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                                          "Image processing failed: %s", error.what());
                }
            }
        }

        void publish_preview() {
            if (preview_publisher_->get_subscription_count() == 0) {
                std::lock_guard lock(mutex_);
                sampled_debug_fps_.reset();
                last_debug_published_at_ = {};
                preview_unavailable_published_ = false;
                preview_image_.reset();
                preview_detections_.clear();
                preview_poses_.clear();
                return;
            }
            std::shared_ptr<const Frame> image;
            std::vector<ArmorDetection> detections;
            std::vector<ArmorPose> poses;
            DebugSnapshot snapshot;
            bool unavailable = false;
            {
                std::lock_guard lock(mutex_);
                const auto current = SteadyClock::now();
                unavailable = !connected_ || !error_.empty() ||
                              current - last_processed_at_ >= frame_timeout_ ||
                              current - last_received_at_ >= frame_timeout_;
                if (preview_image_ && (unavailable ||
                                       preview_image_->connection_id != connection_id_ ||
                                       current - preview_image_->camera.received_at >= frame_timeout_))
                    preview_image_.reset();
                if (preview_image_) {
                    image = std::move(preview_image_);
                    detections = std::move(preview_detections_);
                    poses = std::move(preview_poses_);
                    snapshot = preview_snapshot_;
                    snapshot.image_age_ms = std::chrono::duration<double, std::milli>(
                        current - image->camera.received_at).count();
                } else {
                    if (!unavailable || (preview_unavailable_published_ &&
                                         current - last_debug_published_at_ < std::chrono::seconds{1}))
                        return;
                    snapshot.camera_connected = connected_;
                    const bool no_data = last_processed_at_ == SteadyClock::time_point{} ||
                                         last_received_at_ == SteadyClock::time_point{};
                    snapshot.processing_state = !connected_
                                                    ? "DISCONNECTED"
                                                    : !error_.empty()
                                                          ? "ERROR"
                                                          : no_data
                                                                ? "NO DATA"
                                                                : "STALE";
                    snapshot.stale = !no_data;
                    snapshot.current_error = !connected_ ? camera_error_ : error_;
                    snapshot.camera_fps = sampled_camera_fps_;
                    snapshot.processing_fps = sampled_processing_fps_;
                    snapshot.debug_fps = sampled_debug_fps_;
                    snapshot.replaced_frames = replaced_frames_;
                    snapshot.failed_frames = failed_frames_;
                    snapshot.read_timeouts = read_timeouts_;
                    snapshot.reconnects = reconnects_;
                    snapshot.encode_failures = encode_failures_;
                    snapshot.last_error = last_error_;
                }
            }
            bool encoding = false;
            try {
                // 绘制与编码只在订阅者存在时执行，原始图像保持只读
                debug_renderer_->render(image ? image->camera.image : cv::Mat{},
                                        detections, poses, snapshot, preview_canvas_);
                preview_message_.header = image ? image->header : std_msgs::msg::Header{};
                if (!image) {
                    preview_message_.header.stamp = now();
                    preview_message_.header.frame_id = camera_frame_id_;
                }
                encoding = true;
                if (!cv::imencode(".jpg", preview_canvas_, preview_message_.data, jpeg_parameters_))
                    throw std::runtime_error("JPEG debug image encoding failed");
                encoding = false;
                std::lock_guard lock(mutex_);
                // 编码期间再次检查连接批次与图像时效
                if (image && (!connected_ || image->connection_id != connection_id_ ||
                              SteadyClock::now() - image->camera.received_at >= frame_timeout_))
                    return;
                preview_publisher_->publish(preview_message_);
                preview_unavailable_published_ = !image;
                if (last_debug_published_at_ != SteadyClock::time_point{}) {
                    const double elapsed = std::chrono::duration<double>(
                        SteadyClock::now() - last_debug_published_at_).count();
                    if (elapsed > 0) sampled_debug_fps_ = 1.0 / elapsed;
                }
                last_debug_published_at_ = SteadyClock::now();
                preview_error_.clear();
            } catch (const std::exception &error) {
                {
                    std::lock_guard lock(mutex_);
                    ++preview_failed_frames_;
                    if (encoding) ++encode_failures_;
                    preview_error_ = error.what();
                    last_error_ = error.what();
                }
                RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                                      "Debug image failed: %s", error.what());
            }
        }

        void publish_status() {
            diagnostic_msgs::msg::DiagnosticArray message;
            message.header.stamp = now();
            diagnostic_msgs::msg::DiagnosticStatus status;
            status.name = get_fully_qualified_name() + std::string("/detector");
            status.hardware_id = device_;
            {
                std::lock_guard lock(mutex_);
                const auto sample_at = SteadyClock::now();
                const double elapsed = std::chrono::duration<double>(sample_at - fps_sample_at_).count();
                const double fps = elapsed > 0 ? (processed_frames_ - fps_sample_frames_) / elapsed : 0;
                const double camera_fps = elapsed > 0 ? (received_frames_ - fps_sample_received_) / elapsed : 0;
                sampled_processing_fps_ = fps;
                sampled_camera_fps_ = camera_fps;
                fps_sample_at_ = sample_at;
                fps_sample_frames_ = processed_frames_;
                fps_sample_received_ = received_frames_;
                const bool no_data = last_processed_at_ == SteadyClock::time_point{} ||
                                     last_received_at_ == SteadyClock::time_point{};
                const bool stale = !no_data &&
                                   (sample_at - last_processed_at_ >= frame_timeout_ ||
                                    sample_at - last_received_at_ >= frame_timeout_);
                if (!connected_) {
                    status.level = camera_error_.empty() ? status.WARN : status.ERROR;
                    status.message = camera_error_.empty() ? "Connecting camera" : camera_error_;
                } else if (!error_.empty()) {
                    status.level = status.ERROR;
                    status.message = error_;
                } else if (no_data) {
                    status.level = status.WARN;
                    status.message = "Waiting for first processed frame";
                } else if (stale) {
                    status.level = status.STALE;
                    status.message = "Image stale";
                } else if (!preview_error_.empty() || !tracker_error_.empty()) {
                    status.level = status.WARN;
                    status.message = !preview_error_.empty()
                                         ? "Debug image failed: " + preview_error_
                                         : "Tracking in camera frame: " + tracker_error_;
                } else {
                    status.level = status.OK;
                    status.message = "Detecting";
                }
                diagnostic_msgs::msg::KeyValue preview_error;
                preview_error.key = "debug_error";
                preview_error.value = preview_error_;
                status.values.push_back(std::move(preview_error));
                auto add = [&status](const char *key, auto value) {
                    diagnostic_msgs::msg::KeyValue item;
                    item.key = key;
                    item.value = std::to_string(value);
                    status.values.push_back(std::move(item));
                };
                add("received_frames", received_frames_);
                add("camera_connected", connected_);
                add("camera_fps", camera_fps);
                add("read_timeouts", read_timeouts_);
                add("device_timestamp_ticks", device_timestamp_);
                add("frame_sequence", sequence_);
                add("processed_frames", processed_frames_);
                add("replaced_frames", replaced_frames_);
                add("failed_frames", failed_frames_);
                add("debug_failed_frames", preview_failed_frames_);
                add("jpeg_encode_failures", encode_failures_);
                add("reconnects", reconnects_);
                diagnostic_msgs::msg::KeyValue debug_fps_value;
                debug_fps_value.key = "debug_fps";
                debug_fps_value.value = sampled_debug_fps_
                                            ? std::to_string(*sampled_debug_fps_)
                                            : "N/A";
                status.values.push_back(std::move(debug_fps_value));
                add("data_missing", no_data);
                add("data_stale", stale);
                add("connection_id", connection_id_);
                add("processing_fps", fps);
                add("detect_ms", detect_ms_);
                add("pose_ms", pose_ms_);
                add("track_ms", track_ms_);
                add("image_latency_ms", latency_ms_);
                add("detections", detection_count_);
                add("poses", pose_count_);
                add("tracked_targets", tracked_count_);
                add("imu_compensated", imu_compensated_);
                add("selected_track_id", selected_track_id_);
                add("selected_observed", selected_observed_);
            }
            message.status.push_back(std::move(status));
            status_publisher_->publish(message);
        }

        std::unique_ptr<Detector> detector_;
        std::unique_ptr<PoseSolver> pose_solver_;
        std::unique_ptr<Tracker> tracker_;
        std::unique_ptr<DebugRenderer> debug_renderer_;
        std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
        std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
        std::unique_ptr<Camera> camera_;
        std::string device_, camera_frame_id_, camera_body_frame_id_;
        std::string imu_topic_, imu_frame_id_;
        bool debug_enabled_ = true, publish_pose_array_ = false;
        Milliseconds imu_max_skew_{20};
        Milliseconds frame_timeout_{1000}, read_timeout_{100}, reconnect_period_{1000};
        rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr preview_publisher_;
        rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_publisher_;
        rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pose_publisher_;
        rclcpp::Publisher<interfaces::msg::ArmorPoseArray>::SharedPtr armor_publisher_;
        rclcpp::Publisher<interfaces::msg::TrackedTargetArray>::SharedPtr tracked_publisher_;
        rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
        rclcpp::TimerBase::SharedPtr preview_timer_, status_timer_;
        sensor_msgs::msg::CompressedImage preview_message_;
        cv::Mat preview_canvas_;
        std::vector<int> jpeg_parameters_;
        std::mutex mutex_;
        std::mutex imu_mutex_;
        std::deque<ImuSample> imu_history_;
        std::condition_variable wake_;
        std::atomic<bool> stopping_{false};
        bool connected_ = false;
        std::uint64_t connection_id_ = 0;
        std::shared_ptr<const Frame> pending_image_, preview_image_;
        std::vector<ArmorDetection> preview_detections_;
        std::vector<ArmorPose> preview_poses_;
        DebugSnapshot preview_snapshot_;
        bool preview_unavailable_published_ = false;
        SteadyClock::time_point last_debug_published_at_{};
        std::optional<double> sampled_camera_fps_, sampled_processing_fps_, sampled_debug_fps_;
        SteadyClock::time_point last_processed_at_{}, last_received_at_{};
        SteadyClock::time_point fps_sample_at_ = SteadyClock::now();
        std::uint64_t received_frames_ = 0, processed_frames_ = 0, replaced_frames_ = 0;
        std::uint64_t failed_frames_ = 0, fps_sample_frames_ = 0;
        std::uint64_t preview_failed_frames_ = 0, encode_failures_ = 0, reconnects_ = 0;
        std::uint64_t read_timeouts_ = 0, device_timestamp_ = 0, fps_sample_received_ = 0;
        std::uint32_t sequence_ = 0;
        std::size_t detection_count_ = 0, pose_count_ = 0, tracked_count_ = 0;
        std::uint64_t selected_track_id_ = 0;
        bool selected_observed_ = false;
        bool imu_compensated_ = false;
        std::optional<bool> last_tracking_compensated_;
        std::optional<TrackerFrameTransform> last_tracker_transform_;
        double detect_ms_ = 0, pose_ms_ = 0, track_ms_ = 0, latency_ms_ = 0;
        std::string error_, camera_error_, preview_error_, tracker_error_, last_error_;
        std::thread worker_, capture_worker_;
    };
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<auto_aim::AutoAimNode>());
    } catch (const std::exception &error) {
        RCLCPP_ERROR(rclcpp::get_logger("auto_aim"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}

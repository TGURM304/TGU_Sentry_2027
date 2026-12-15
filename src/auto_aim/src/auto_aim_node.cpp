#include "aim/aim_solver.hpp"
#include "camera/camera.hpp"
#include "camera/capture.hpp"
#include "detector/detector.hpp"
#include "debug/debug_renderer.hpp"
#include "perception_output.hpp"
#include "solver/pose_solver.hpp"
#include "tracker/tracker.hpp"
#include "tracker/vehicle_model.hpp"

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
#include <interfaces/msg/aim_solution.hpp>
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

namespace auto_aim {
    using SteadyClock = std::chrono::steady_clock;
    using Milliseconds = std::chrono::milliseconds;

    bool valid_stamp(const builtin_interfaces::msg::Time &stamp) {
        return stamp.sec >= 0 && stamp.nanosec < 1'000'000'000U;
    }

    void add_diagnostic(diagnostic_msgs::msg::DiagnosticStatus &status, std::string key,
                        std::string value) {
        auto &item = status.values.emplace_back();
        item.key = std::move(key);
        item.value = std::move(value);
    }

    template<typename T>
    void add_diagnostic_number(diagnostic_msgs::msg::DiagnosticStatus &status, std::string key,
                               T value) {
        add_diagnostic(status, std::move(key), std::to_string(value));
    }

    class AutoAimNode final : public rclcpp::Node {
    public:
        AutoAimNode() : Node("auto_aim") {
            // 小尺寸预处理使用单线程，避免与相机和推理线程争抢 CPU
            cv::setNumThreads(1);
            rcl_interfaces::msg::ParameterDescriptor descriptor;
            descriptor.read_only = true;
            CameraConfig camera_config;
            camera_config.serial_number =
                    declare_parameter("serial_number", std::string{}, descriptor);
            camera_config.exposure_us = declare_parameter("exposure_us", 5000.0, descriptor);
            camera_config.gain = declare_parameter("gain", 1.0, descriptor);
            const double frame_rate = declare_parameter("frame_rate", 165.0, descriptor);
            if (frame_rate != 0) camera_config.frame_rate = frame_rate;
            const int quality = declare_parameter("bayer_conversion_quality", 0, descriptor);
            if (quality < -1)
                throw std::invalid_argument(
                    "bayer_conversion_quality must be -1 or between 0 and 3");
            if (quality >= 0) camera_config.bayer_conversion_quality = quality;
            camera_ = std::make_unique<Camera>(camera_config);
            camera_frame_id_ = declare_parameter("camera_frame_id",
                                                 std::string("camera_optical_frame"), descriptor);
            if (camera_frame_id_.empty())
                throw std::invalid_argument("camera_frame_id must be nonempty");
            camera_body_frame_id_ =
                    declare_parameter("camera_body_frame_id", std::string("camera"), descriptor);
            if (camera_body_frame_id_.empty())
                throw std::invalid_argument("camera_body_frame_id must be nonempty");
            const auto config_path =
                    declare_parameter("detector_config", std::string{}, descriptor);
            if (config_path.empty())
                throw std::invalid_argument("detector_config must be nonempty");
            auto config = load_detector_config(config_path);
            config.device = declare_parameter("detector_device", config.device, descriptor);
            config.confidence_threshold = static_cast<float>(declare_parameter(
                "detector_confidence_threshold",
                static_cast<double>(config.confidence_threshold), descriptor));
            config.nms_threshold = static_cast<float>(declare_parameter(
                "detector_nms_threshold", static_cast<double>(config.nms_threshold),
                descriptor));
            // 灯条二次精修的开关和二值化阈值 灯条长短边比等固定判据由检测器内部给出
            config.corner_refine.enabled =
                    declare_parameter("detector_corner_refine_enabled",
                                      config.corner_refine.enabled, descriptor);
            config.corner_refine.threshold =
                    static_cast<int>(declare_parameter("detector_corner_refine_threshold",
                                                       config.corner_refine.threshold, descriptor));
            detector_ = make_detector(config);
            device_ = config.device;
            PoseSolverConfig pose_config;
            pose_config.image_size.width = declare_parameter("calibration_width", 0, descriptor);
            pose_config.image_size.height = declare_parameter("calibration_height", 0, descriptor);
            const auto matrix =
                    declare_parameter("camera_matrix", std::vector<double>{}, descriptor);
            const auto distortion =
                    declare_parameter("distortion_coefficients", std::vector<double>{}, descriptor);
            if (matrix.size() != 9 || distortion.size() != 5)
                throw std::invalid_argument(
                    "Camera calibration requires nine matrix values and five distortion values");
            std::copy(matrix.begin(), matrix.end(), pose_config.camera_matrix.val);
            std::copy(distortion.begin(), distortion.end(), pose_config.distortion.val);
            pose_config.small_armor_width_m =
                    declare_parameter("small_armor_width_m", 0.0, descriptor);
            pose_config.big_armor_width_m = declare_parameter("big_armor_width_m", 0.0, descriptor);
            pose_config.lightbar_length_m = declare_parameter("lightbar_length_m", 0.0, descriptor);
            pose_config.max_reprojection_rms_px =
                    declare_parameter("max_reprojection_rms_px", 0.0, descriptor);
            pose_config.max_reprojection_rms_ratio =
                    declare_parameter("max_reprojection_rms_ratio", 0.02, descriptor);
            pose_solver_ = std::make_unique<PoseSolver>(pose_config);
            TrackerConfig tracker_config;
            tracker_config.max_match_distance_m =
                    declare_parameter("tracker_max_match_distance_m", 0.4, descriptor);
            tracker_config.confirmation_duration =
                    Milliseconds{declare_parameter("tracker_confirmation_ms", 30, descriptor)};
            tracker_config.lost_timeout =
                    Milliseconds{declare_parameter("tracker_lost_timeout_ms", 150, descriptor)};
            tracker_config.max_velocity_mps =
                    declare_parameter("tracker_max_velocity_mps", 8.0, descriptor);
            tracker_config.switch_margin_m =
                    declare_parameter("tracker_switch_margin_m", 0.4, descriptor);
            tracker_config.switch_margin_rad =
                    declare_parameter("tracker_switch_margin_rad", 0.08, descriptor);
            tracker_config.switch_hold =
                    Milliseconds{declare_parameter("tracker_switch_hold_ms", 80, descriptor)};
            tracker_config.max_angular_rate_radps =
                    declare_parameter("tracker_max_angular_rate_radps", 12.0, descriptor);
            tracker_config_ = tracker_config;
            tracker_ = std::make_unique<Tracker>(tracker_config);
            vehicle_imm_config_.mode_transition_probability =
                    declare_parameter("vehicle_imm_mode_transition_probability", 0.03,
                                      descriptor);
            vehicle_imm_config_.translational_acceleration_noise_mps2 =
                    declare_parameter("vehicle_imm_translational_acceleration_noise_mps2",
                                      2.0, descriptor);
            vehicle_imm_config_.angular_acceleration_noise_radps2 =
                    declare_parameter("vehicle_imm_angular_acceleration_noise_radps2",
                                      5.0, descriptor);
            vehicle_imm_config_.angle_measurement_sigma_rad =
                    declare_parameter("vehicle_imm_angle_measurement_sigma_rad",
                                      0.040, descriptor);
            vehicle_imm_config_.range_measurement_sigma_ratio =
                    declare_parameter("vehicle_imm_range_measurement_sigma_ratio",
                                      0.024, descriptor);
            vehicle_imm_config_.attitude_measurement_sigma_rad =
                    declare_parameter("vehicle_imm_attitude_measurement_sigma_rad",
                                      0.12, descriptor);
            vehicle_imm_config_.attitude_random_walk_radps =
                    declare_parameter("vehicle_imm_attitude_random_walk_radps",
                                      0.02, descriptor);
            vehicle_imm_config_.geometry_random_walk_mps =
                    declare_parameter("vehicle_imm_geometry_random_walk_mps",
                                      0.01, descriptor);
            vehicle_imm_config_.nis_window =
                    declare_parameter("vehicle_nis_window", 100, descriptor);
            vehicle_imm_config_.nis_failure_rate =
                    declare_parameter("vehicle_nis_failure_rate", 0.4, descriptor);
            vehicle_radius_m_ = declare_parameter("vehicle_radius_m", 0.2, descriptor);
            vehicle_match_distance_m_ = tracker_config.max_match_distance_m;
            if (vehicle_radius_m_ <= 0)
                throw std::invalid_argument("Vehicle radius must be positive");
            imu_topic_ =
                    declare_parameter("imu_topic", std::string("/robot_state/imu"), descriptor);
            imu_frame_id_ = declare_parameter("imu_frame_id", std::string("imu_link"), descriptor);
            imu_max_skew_ = Milliseconds{declare_parameter("imu_max_skew_ms", 20, descriptor)};
            if (imu_topic_.empty() || imu_frame_id_.empty() || imu_max_skew_.count() <= 0)
                throw std::invalid_argument("Invalid IMU topic, frame or timestamp tolerance");
            const auto rotation_parameter = [this, &descriptor](const char *name) {
                const auto values = declare_parameter(name, std::vector<double>{}, descriptor);
                if (values.size() != 9)
                    throw std::invalid_argument(std::string(name) + " requires 9 values");
                cv::Matx33d rotation;
                std::copy(values.begin(), values.end(), rotation.val);
                return rotation;
            };
            const auto position_parameter = [this, &descriptor](const char *name) {
                const auto values = declare_parameter(name, std::vector<double>{}, descriptor);
                if (values.size() != 3)
                    throw std::invalid_argument(std::string(name) + " requires 3 values");
                return cv::Vec3d{values[0], values[1], values[2]};
            };
            pitch_frame_id_ = declare_parameter("pitch_frame_id", std::string("pitch"), descriptor);
            muzzle_frame_id_ =
                    declare_parameter("muzzle_frame_id", std::string("muzzle"), descriptor);
            imu_reference_frame_id_ = declare_parameter(
                "imu_reference_frame_id", std::string("imu_reference"), descriptor);
            if (pitch_frame_id_.empty() || muzzle_frame_id_.empty() ||
                imu_reference_frame_id_.empty())
                throw std::invalid_argument("Aim frame names must be nonempty");
            AimSolverConfig aim_config;
            aim_config.rotation_pitch_camera = rotation_parameter("rotation_pitch_camera");
            aim_config.position_pitch_camera_m = position_parameter("position_pitch_camera_m");
            aim_config.rotation_pitch_imu = rotation_parameter("rotation_pitch_imu");
            aim_config.position_pitch_imu_m = position_parameter("position_pitch_imu_m");
            aim_config.rotation_pitch_muzzle = rotation_parameter("rotation_pitch_muzzle");
            aim_config.position_pitch_muzzle_m = position_parameter("position_pitch_muzzle_m");
            aim_config.projectile_speed_mps =
                    declare_parameter("projectile_speed_mps", 0.0, descriptor);
            aim_config.gravity_mps2 = declare_parameter("gravity_mps2", 9.81, descriptor);
            aim_config.air_resistance_coefficient_per_m =
                    declare_parameter("air_resistance_coefficient_per_m", 0.003, descriptor);
            aim_solver_ = std::make_unique<AimSolver>(aim_config);
            projectile_speed_mps_ = aim_config.projectile_speed_mps;
            const int timeout_ms = declare_parameter("frame_timeout_ms", 1000, descriptor);
            const int read_ms = declare_parameter("read_timeout_ms", 100, descriptor);
            const int reconnect_ms = declare_parameter("reconnect_period_ms", 1000, descriptor);
            const int status_ms = declare_parameter("status_period_ms", 1000, descriptor);
            debug_enabled_ = declare_parameter("debug_enabled", true, descriptor);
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
            debug_config.show_performance =
                    declare_parameter("debug_show_performance", true, descriptor);
            debug_config.show_frame_info =
                    declare_parameter("debug_show_frame_info", true, descriptor);
            debug_config.show_diagnostics =
                    declare_parameter("debug_show_diagnostics", true, descriptor);
            if (read_ms <= 0 || timeout_ms < read_ms || status_ms <= 0 || reconnect_ms <= 0)
                throw std::invalid_argument(
                    "Periods must be positive and frame_timeout_ms must be >= read_timeout_ms");
            if (!std::isfinite(debug_fps) || debug_fps <= 0)
                throw std::invalid_argument("debug_fps must be positive");
            const double debug_ns = 1e9 / debug_fps;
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
            status_publisher_ =
                    create_publisher<diagnostic_msgs::msg::DiagnosticArray>("~/status", 5);
            armor_publisher_ =
                    create_publisher<interfaces::msg::ArmorPoseArray>("~/armors", qos);
            tracked_publisher_ =
                    create_publisher<interfaces::msg::TrackedTargetArray>("~/tracked", qos);
            aim_publisher_ = create_publisher<interfaces::msg::AimSolution>("~/aim", qos);
            imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
                imu_topic_, rclcpp::SensorDataQoS().keep_last(100),
                [this](sensor_msgs::msg::Imu::ConstSharedPtr message) { receive_imu(*message); });
            if (debug_enabled_)
                preview_timer_ = create_wall_timer(
                    std::chrono::nanoseconds{static_cast<std::chrono::nanoseconds::rep>(debug_ns)},
                    [this] { publish_preview(); });
            status_timer_ =
                    create_wall_timer(Milliseconds{status_ms}, [this] { publish_status(); });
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
            if (!valid_stamp(message.header.stamp)) return;
            const auto stamp_ns = rclcpp::Time(message.header.stamp).nanoseconds();
            const auto &q = message.orientation;
            const double squared_norm = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
            if (stamp_ns <= 0 || !std::isfinite(squared_norm) ||
                std::abs(squared_norm - 1.0) > 2e-3)
                return;
            ImuSample sample;
            sample.stamp_ns = stamp_ns;
            sample.orientation = cv::Quatd{q.w, q.x, q.y, q.z};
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
            const auto later = std::lower_bound(imu_history_.begin(), imu_history_.end(), stamp_ns,
                                                [](const ImuSample &sample, std::int64_t value) {
                                                    return sample.stamp_ns < value;
                                                });
            const auto max_skew_ns =
                    std::chrono::duration_cast<std::chrono::nanoseconds>(imu_max_skew_).count();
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
                if (stamp_ns - before.stamp_ns <= max_skew_ns) return before.orientation;
            }
            if (later != imu_history_.end() && later->stamp_ns - stamp_ns <= max_skew_ns)
                return later->orientation;
            return std::nullopt;
        }

        bool tracker_transform_at(const Frame &image, TrackerFrameTransform &transform,
                                  std::string &reason, bool &imu_available) {
            const auto stamp = rclcpp::Time(image.header.stamp);
            const auto orientation = imu_orientation_at(stamp.nanoseconds());
            imu_available = orientation.has_value();
            if (!orientation) {
                reason = "No IMU orientation near image timestamp";
                return false;
            }
            transform = aim_solver_->tracker_transform(orientation->toRotMat3x3());
            return true;
        }

        // 调用方持有状态锁，保证失效结果与连接及处理状态同步发布
        void publish_empty_results(std_msgs::msg::Header header) {
            header.stamp = now();
            header.frame_id = camera_body_frame_id_;
            if (armor_publisher_) {
                interfaces::msg::ArmorPoseArray armors;
                armors.header = header;
                armor_publisher_->publish(armors);
            }
            tracked_publisher_->publish(
                make_perception_output(TrackerResult{}, header, TrackerClock::time_point{}, false));
            interfaces::msg::AimSolution aim;
            aim.header = header;
            aim.header.frame_id = muzzle_frame_id_;
            aim.position_frame_id = pitch_frame_id_;
            aim.ballistic_reference_frame_id = pitch_frame_id_;
            aim_publisher_->publish(aim);
        }

        // 调用方持有状态锁
        void clear_tracking_state() {
            tracker_->reset();
            vehicle_track_.reset();
            last_tracking_compensated_.reset();
            last_tracker_transform_.reset();
            pending_image_.reset();
            preview_image_.reset();
            preview_detections_.clear();
            preview_poses_.clear();
            detection_count_ = 0;
            pose_count_ = 0;
            tracked_count_ = 0;
            selected_track_id_ = 0;
            selected_observed_ = false;
            imu_compensated_ = false;
        }

        void capture() {
            CameraCapture<Frame, 5> capture(*camera_, read_timeout_, frame_timeout_,
                                            reconnect_period_);
            while (!stopping_ && rclcpp::ok(get_node_base_interface()->get_context())) {
                const auto event = capture.poll();
                if (event.type == CaptureEventType::idle) {
                    std::this_thread::sleep_for(Milliseconds{1});
                    continue;
                }
                if (event.type == CaptureEventType::connected) {
                    std::lock_guard lock(mutex_);
                    if (connection_id_ > 0) ++reconnects_;
                    connection_id_ = event.connection_id;
                    connected_ = true;
                    camera_error_.clear();
                    last_processed_at_ = {};
                    detection_count_ = 0;
                    RCLCPP_INFO(get_logger(), "USB camera connected");
                    continue;
                }
                if (event.type == CaptureEventType::timeout) {
                    std::lock_guard lock(mutex_);
                    ++read_timeouts_;
                    continue;
                }
                if (event.type == CaptureEventType::frame) {
                    auto frame = event.frame;
                    const auto captured = frame->camera;
                    auto stamp = now();
                    if (!get_clock()->ros_time_is_active())
                        stamp = stamp - rclcpp::Duration::from_nanoseconds(
                                    std::chrono::duration_cast<std::chrono::nanoseconds>(
                                        SteadyClock::now() - captured.received_at)
                                    .count());
                    frame->header.stamp = stamp;
                    frame->header.frame_id = camera_frame_id_;
                    {
                        std::lock_guard lock(mutex_);
                        frame->connection_id = event.connection_id;
                        ++received_frames_;
                        if (pending_image_) ++replaced_frames_;
                        pending_image_ = std::move(frame);
                        last_received_at_ = captured.received_at;
                        device_timestamp_ = captured.device_timestamp;
                        sequence_ = captured.sequence;
                    }
                    wake_.notify_one();
                    continue;
                }

                std::lock_guard lock(mutex_);
                const bool disconnected = connected_;
                connected_ = false;
                if (camera_error_ != event.error)
                    RCLCPP_WARN(get_logger(), "%s", event.error.c_str());
                camera_error_ = event.error;
                last_error_ = event.error;
                clear_tracking_state();
                pending_image_.reset();
                if (disconnected && rclcpp::ok(get_node_base_interface()->get_context()))
                    publish_empty_results(std_msgs::msg::Header{});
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
                    if (!connected_ || image->connection_id != connection_id_) continue;
                }
                try {
                    const auto start = SteadyClock::now();
                    auto detections = detector_->detect(image->camera.image);
                    const auto detected = SteadyClock::now();
                    TrackerFrameTransform tracker_transform;
                    std::string tracker_error;
                    bool imu_available = false;
                    const bool tracking_available = tracker_transform_at(
                        *image, tracker_transform, tracker_error, imu_available);
                    if (!tracking_available)
                        tracker_transform = aim_solver_->tracker_transform(cv::Matx33d::eye());
                    auto poses = pose_solver_->solve(detections, image->camera.image.size());
                    const auto pnp_observations = poses;
                    const auto solved = SteadyClock::now();
                    auto observation_header = image->header;
                    observation_header.frame_id = camera_body_frame_id_;
                    std::lock_guard lock(mutex_);
                    // 只让仍属当前连接且未超时的图像更新轨迹
                    if (!connected_ || image->connection_id != connection_id_ ||
                        SteadyClock::now() - image->camera.received_at >= frame_timeout_)
                        continue;
                    const auto tracking_started = SteadyClock::now();
                    TrackerResult tracking;
                    if (last_tracking_compensated_ &&
                        *last_tracking_compensated_ != tracking_available) {
                        tracker_->rebase(*last_tracker_transform_, tracker_transform);
                        vehicle_track_.reset();
                    }
                    tracking = tracker_->update(poses, image->camera.received_at,
                                                image->connection_id, tracker_transform);
                    last_tracking_compensated_ = tracking_available;
                    last_tracker_transform_ = tracker_transform;
                    interfaces::msg::ArmorPoseArray armor_message;
                    armor_message.header = observation_header;
                    armor_message.armors.reserve(pnp_observations.size());
                    for (const auto &armor: pnp_observations) {
                        auto &armor_pose = armor_message.armors.emplace_back();
                        auto &pose = armor_pose.pose;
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
                        armor_pose.label = armor.detection.label;
                        armor_pose.color = armor.detection.color;
                        armor_pose.confidence = armor.detection.confidence;
                        armor_pose.reprojection_rms_px = armor.reprojection_rms_px;
                        armor_pose.armor_type = armor_type_message(armor.detection.type);
                    }
                    auto tracked_message =
                            make_perception_output(tracking, observation_header,
                                                   image->camera.received_at, tracking_available);
                    const bool selected_observed = tracked_message.selected_observed;
                    interfaces::msg::AimSolution aim_message;
                    aim_message.header = image->header;
                    aim_message.header.frame_id = muzzle_frame_id_;
                    aim_message.position_frame_id = pitch_frame_id_;
                    aim_message.ballistic_reference_frame_id = pitch_frame_id_;
                    aim_message.projectile_speed_mps = projectile_speed_mps_;
                    const auto selected = tracking.selected_track_id
                        ? std::find_if(tracking.targets.begin(), tracking.targets.end(),
                            [&tracking](const TrackedTarget &target) {
                                return target.track_id == *tracking.selected_track_id;
                            })
                        : tracking.targets.end();
                    const std::optional<TrackedTarget> selected_target =
                        selected != tracking.targets.end()
                            ? std::optional<TrackedTarget>{*selected}
                            : std::nullopt;
                    const double image_age_s = std::chrono::duration<double>(
                        SteadyClock::now() - image->camera.received_at).count();
                    VehicleLayout layout;
                    layout.initial_radius_m = vehicle_radius_m_;
                    // 选中的单板轨迹丢失时整车状态仍按模型预测到丢失超时
                    // 已匹配单板使用轨迹里选过候选解并限幅后的姿态 整车滤波在此基础上继续收敛
                    vehicle_track_ = track_vehicle(
                        vehicle_track_, selected_target, tracking.observed_armors,
                        tracker_transform, layout, image->camera.received_at,
                        vehicle_match_distance_m_, tracker_config_.lost_timeout,
                        tracker_config_.max_velocity_mps,
                        tracker_config_.max_angular_rate_radps,
                        vehicle_imm_config_);
                    std::optional<std::size_t> predicted_armor_number;
                    const auto solution = vehicle_track_
                        ? aim_solver_->solve_vehicle(
                            selected_target && selected_target->observed
                                ? std::optional<cv::Vec3d>{
                                    selected_target->filtered_position_camera_m}
                                : std::nullopt,
                            *vehicle_track_,
                            tracker_transform, image_age_s)
                        : std::nullopt;
                    if (solution) {
                        aim_message.valid = selected_target && selected_target->observed;
                        aim_message.track_id = selected_target
                            ? selected_target->track_id
                            : vehicle_track_->selected_track_id;
                        aim_message.observation_yaw_rad =
                                solution->observation_yaw_pitch_rad[0];
                        aim_message.observation_pitch_rad =
                                solution->observation_yaw_pitch_rad[1];
                        aim_message.position_pitch.x = solution->position_pitch_m[0];
                        aim_message.position_pitch.y = solution->position_pitch_m[1];
                        aim_message.position_pitch.z = solution->position_pitch_m[2];
                        if (solution->lead_yaw_pitch_muzzle_rad) {
                            aim_message.lead_valid = true;
                            aim_message.lead_yaw_rad =
                                (*solution->lead_yaw_pitch_muzzle_rad)[0];
                            aim_message.lead_pitch_rad =
                                (*solution->lead_yaw_pitch_muzzle_rad)[1];
                            aim_message.predicted_position_pitch.x =
                                (*solution->predicted_position_pitch_m)[0];
                            aim_message.predicted_position_pitch.y =
                                (*solution->predicted_position_pitch_m)[1];
                            aim_message.predicted_position_pitch.z =
                                (*solution->predicted_position_pitch_m)[2];
                            aim_message.prediction_horizon_s =
                                *solution->prediction_horizon_s;
                        }
                        if (solution->ballistic_yaw_pitch_reference_rad) {
                            aim_message.ballistic_valid = true;
                            aim_message.ballistic_yaw_rad =
                                    (*solution->ballistic_yaw_pitch_reference_rad)[0];
                            aim_message.ballistic_pitch_rad =
                                    (*solution->ballistic_yaw_pitch_reference_rad)[1];
                            aim_message.flight_time_s = *solution->flight_time_s;
                            aim_message.ballistic_pitch_offset_rad =
                                *solution->ballistic_pitch_offset_rad;
                        }
                        predicted_armor_number = solution->predicted_armor_number;
                    }
                    const auto finished = SteadyClock::now();
                    const double detect_ms =
                            std::chrono::duration<double, std::milli>(detected - start).count();
                    const double pose_ms =
                            std::chrono::duration<double, std::milli>(solved - detected).count();
                    const double track_ms =
                            std::chrono::duration<double, std::milli>(finished - tracking_started)
                            .count();
                    const double latency_ms = std::chrono::duration<double, std::milli>(
                                finished - image->camera.received_at)
                            .count();
                    ++processed_frames_;
                    detection_count_ = detections.size();
                    pose_count_ = pnp_observations.size();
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
                    armor_publisher_->publish(armor_message);
                    if (tracked_publisher_->get_subscription_count() > 0)
                        tracked_publisher_->publish(tracked_message);
                    if (aim_publisher_->get_subscription_count() > 0)
                        aim_publisher_->publish(aim_message);
                    if (debug_enabled_ && preview_publisher_->get_subscription_count() > 0) {
                        DebugSnapshot snapshot;
                        snapshot.camera_connected = true;
                        snapshot.imu_available = imu_available;
                        snapshot.extrinsics_available = true;
                        snapshot.processing_state = "RUNNING";
                        snapshot.current_error = tracker_error_;
                        snapshot.camera_fps = sampled_camera_fps_;
                        snapshot.processing_fps = sampled_processing_fps_;
                        snapshot.debug_fps = sampled_debug_fps_;
                        snapshot.processing_ms =
                                std::chrono::duration<double, std::milli>(finished - start).count();
                        snapshot.detect_ms = detect_ms;
                        snapshot.pose_ms = pose_ms;
                        snapshot.track_and_aim_ms = track_ms;
                        snapshot.image_age_ms = latency_ms;
                        snapshot.replaced_frames = replaced_frames_;
                        snapshot.failed_frames = failed_frames_;
                        snapshot.image_width = image->camera.image.cols;
                        snapshot.image_height = image->camera.image.rows;
                        snapshot.sequence = image->camera.sequence;
                        snapshot.image_timestamp =
                                cv::format("%.6f", rclcpp::Time(image->header.stamp).seconds());
                        snapshot.timestamp_source =
                                get_clock()->ros_time_is_active() ? "ROS CLOCK" : "HOST RECEIVE";
                        snapshot.connection_id = image->connection_id;
                        snapshot.selected_track_id = tracking.selected_track_id;
                        if (tracking.selected_track_id) {
                            const auto selected = std::find_if(
                                tracking.targets.begin(), tracking.targets.end(),
                                [&tracking](const TrackedTarget &target) {
                                    return target.track_id == *tracking.selected_track_id;
                                });
                            if (selected != tracking.targets.end()) {
                                snapshot.selected_observed = selected->observed;
                                if (selected->observed)
                                    snapshot.observed_yaw_pitch_rad = observation_angles_camera(
                                        selected->last_armor.position_camera_m);
                                if (vehicle_track_) {
                                    const cv::Matx33d rotation_reference_camera =
                                        tracker_transform.rotation_reference_imu *
                                        tracker_transform.rotation_imu_camera;
                                    const cv::Matx33d rotation_camera_reference =
                                        rotation_reference_camera.t();
                                    const cv::Vec3d camera_origin_reference =
                                        tracker_transform.rotation_reference_imu *
                                        tracker_transform.position_imu_camera_m;
                                    const auto make_overlay = [&](const VehicleArmor &armor) {
                                        DebugModelArmor overlay;
                                        overlay.center_camera_m = rotation_camera_reference *
                                            (armor.position_m - camera_origin_reference);
                                        overlay.side_camera = rotation_camera_reference *
                                            armor.rotation_reference_armor * cv::Vec3d(0, 1, 0);
                                        overlay.up_camera = rotation_camera_reference *
                                            armor.rotation_reference_armor * cv::Vec3d(0, 0, 1);
                                        overlay.number = armor.number;
                                        overlay.type = selected->last_armor.detection.type;
                                        overlay.selected =
                                            armor.number == vehicle_track_->armor_number;
                                        return overlay;
                                    };
                                    for (const auto &armor :
                                         generate_vehicle_armors(vehicle_track_->state)) {
                                        auto overlay = make_overlay(armor);
                                        if (armor.number == vehicle_track_->armor_number) {
                                            const cv::Vec3d offset = armor.position_m -
                                                vehicle_track_->state.center_m;
                                            const cv::Vec3d velocity_reference =
                                                vehicle_track_->state.velocity_mps +
                                                vehicle_track_->state.yaw_rate_radps *
                                                cv::Vec3d(-offset[1], offset[0], 0);
                                            snapshot.selected_motion = DebugMotion{
                                                selected->observed
                                                    ? selected->last_armor.position_camera_m
                                                    : overlay.center_camera_m,
                                                rotation_camera_reference * velocity_reference};
                                        }
                                        snapshot.model_armors.push_back(std::move(overlay));
                                    }
                                    snapshot.model_radius_forward_m =
                                        vehicle_track_->state.radius_forward_m;
                                    snapshot.model_radius_lateral_m =
                                        vehicle_track_->state.radius_lateral_m;
                                    snapshot.model_yaw_rate_radps =
                                        vehicle_track_->state.yaw_rate_radps;
                                    if (vehicle_track_->filter.initialized()) {
                                        const std::size_t dominant =
                                            vehicle_track_->filter.dominant_mode();
                                        snapshot.imm_mode = DebugImmMode{
                                            vehicle_imm_mode_name(dominant),
                                            vehicle_track_->filter
                                                .mode_probabilities()[dominant].probability};
                                    }
                                    if (aim_message.lead_valid &&
                                        aim_message.prediction_horizon_s > 0) {
                                        const auto horizon = std::chrono::duration_cast<
                                            SteadyClock::duration>(std::chrono::duration<double>(
                                                aim_message.prediction_horizon_s));
                                        const auto future =
                                            vehicle_track_->filter.predict(
                                                vehicle_track_->state.sampled_at + horizon);
                                        const auto future_armors = generate_vehicle_armors(future);
                                        snapshot.predicted_armor = make_overlay(future_armors[
                                            predicted_armor_number.value_or(
                                                vehicle_track_->armor_number)]);
                                        snapshot.prediction_horizon_s =
                                            aim_message.prediction_horizon_s;
                                    }
                                }
                            }
                        }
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
                        clear_tracking_state();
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
                if (preview_image_ &&
                    (unavailable || preview_image_->connection_id != connection_id_ ||
                     current - preview_image_->camera.received_at >= frame_timeout_))
                    preview_image_.reset();
                if (preview_image_) {
                    image = std::move(preview_image_);
                    detections = std::move(preview_detections_);
                    poses = std::move(preview_poses_);
                    snapshot = preview_snapshot_;
                    snapshot.image_age_ms = std::chrono::duration<double, std::milli>(
                                current - image->camera.received_at)
                            .count();
                } else {
                    if (!unavailable ||
                        (preview_unavailable_published_ &&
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
                debug_renderer_->render(image ? image->camera.image : cv::Mat{}, detections, poses,
                                        snapshot, preview_canvas_);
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
                    const double elapsed =
                            std::chrono::duration<double>(SteadyClock::now() - last_debug_published_at_)
                            .count();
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
                RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Debug image failed: %s",
                                      error.what());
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
                const double elapsed =
                        std::chrono::duration<double>(sample_at - fps_sample_at_).count();
                const double fps =
                        elapsed > 0 ? (processed_frames_ - fps_sample_frames_) / elapsed : 0;
                const double camera_fps =
                        elapsed > 0 ? (received_frames_ - fps_sample_received_) / elapsed : 0;
                sampled_processing_fps_ = fps;
                sampled_camera_fps_ = camera_fps;
                fps_sample_at_ = sample_at;
                fps_sample_frames_ = processed_frames_;
                fps_sample_received_ = received_frames_;
                const bool no_data = last_processed_at_ == SteadyClock::time_point{} ||
                                     last_received_at_ == SteadyClock::time_point{};
                const bool stale = !no_data && (sample_at - last_processed_at_ >= frame_timeout_ ||
                                                sample_at - last_received_at_ >= frame_timeout_);
                if (connected_ && error_.empty() && stale) {
                    // 处理持续超时期间清除旧轨迹，定期发布空结果
                    clear_tracking_state();
                    publish_empty_results(std_msgs::msg::Header{});
                }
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
                add_diagnostic_number(status, "received_frames", received_frames_);
                add_diagnostic_number(status, "camera_connected", connected_);
                add_diagnostic_number(status, "camera_fps", camera_fps);
                add_diagnostic_number(status, "read_timeouts", read_timeouts_);
                add_diagnostic_number(status, "device_timestamp_ticks", device_timestamp_);
                add_diagnostic_number(status, "frame_sequence", sequence_);
                add_diagnostic_number(status, "processed_frames", processed_frames_);
                add_diagnostic_number(status, "replaced_frames", replaced_frames_);
                add_diagnostic_number(status, "failed_frames", failed_frames_);
                add_diagnostic_number(status, "debug_failed_frames", preview_failed_frames_);
                add_diagnostic_number(status, "jpeg_encode_failures", encode_failures_);
                add_diagnostic_number(status, "reconnects", reconnects_);
                add_diagnostic(status, "debug_fps",
                               sampled_debug_fps_ ? std::to_string(*sampled_debug_fps_) : "N/A");
                add_diagnostic_number(status, "data_missing", no_data);
                add_diagnostic_number(status, "data_stale", stale);
                add_diagnostic_number(status, "connection_id", connection_id_);
                add_diagnostic_number(status, "processing_fps", fps);
                add_diagnostic_number(status, "detect_ms", detect_ms_);
                add_diagnostic_number(status, "pose_ms", pose_ms_);
                add_diagnostic_number(status, "track_ms", track_ms_);
                add_diagnostic_number(status, "image_latency_ms", latency_ms_);
                add_diagnostic_number(status, "detections", detection_count_);
                add_diagnostic_number(status, "poses", pose_count_);
                add_diagnostic_number(status, "tracked_targets", tracked_count_);
                add_diagnostic_number(status, "imu_compensated", imu_compensated_);
                add_diagnostic_number(status, "selected_track_id", selected_track_id_);
                add_diagnostic_number(status, "selected_observed", selected_observed_);
                if (vehicle_track_) {
                    add_diagnostic_number(status, "vehicle_association_count",
                                          vehicle_track_->association_count);
                    add_diagnostic_number(status, "vehicle_associated_armor",
                                          vehicle_track_->associated_armor_number);
                    add_diagnostic_number(status, "vehicle_center_residual_m",
                                          vehicle_track_->association_center_residual_m);
                    add_diagnostic_number(status, "vehicle_nis",
                                          vehicle_track_->filter.last_nis());
                    add_diagnostic_number(
                        status, "vehicle_innovation_condition_number",
                        vehicle_track_->filter.last_innovation_condition_number());
                    add_diagnostic_number(status, "vehicle_nis_failure_rate",
                                          vehicle_track_->filter.nis_failure_rate());
                    add_diagnostic_number(status, "vehicle_yaw_error_rad",
                                          vehicle_track_->association_yaw_error_rad);
                    add_diagnostic_number(status, "vehicle_normal_error_rad",
                                          vehicle_track_->association_normal_error_rad);
                    const auto mode_probabilities =
                        vehicle_track_->filter.mode_probabilities();
                    for (std::size_t mode = 0;
                         mode < mode_probabilities.size(); ++mode) {
                        const std::string prefix =
                            "vehicle_imm_mode_" + std::to_string(mode);
                        add_diagnostic_number(status, prefix + "_translation_acceleration",
                            mode_probabilities[mode].translation_acceleration);
                        add_diagnostic_number(status, prefix + "_angular_acceleration",
                            mode_probabilities[mode].angular_acceleration);
                        add_diagnostic_number(status, prefix + "_probability",
                            mode_probabilities[mode].probability);
                    }
                }
            }
            message.status.push_back(std::move(status));
            status_publisher_->publish(message);
        }

        std::unique_ptr<Detector> detector_;
        std::unique_ptr<PoseSolver> pose_solver_;
        std::unique_ptr<Tracker> tracker_;
        TrackerConfig tracker_config_;
        VehicleImmUkfConfig vehicle_imm_config_;
        std::unique_ptr<AimSolver> aim_solver_;
        std::unique_ptr<DebugRenderer> debug_renderer_;
        std::unique_ptr<Camera> camera_;
        std::string device_, camera_frame_id_, camera_body_frame_id_;
        std::string imu_topic_, imu_frame_id_, pitch_frame_id_, muzzle_frame_id_;
        std::string imu_reference_frame_id_;
        double projectile_speed_mps_ = 0;
        double vehicle_radius_m_ = 0.2, vehicle_match_distance_m_ = 0.4;
        std::optional<VehicleTrack> vehicle_track_;
        bool debug_enabled_ = true;
        Milliseconds imu_max_skew_{20};
        Milliseconds frame_timeout_{1000}, read_timeout_{100}, reconnect_period_{1000};
        rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr preview_publisher_;
        rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_publisher_;
        rclcpp::Publisher<interfaces::msg::ArmorPoseArray>::SharedPtr armor_publisher_;
        rclcpp::Publisher<interfaces::msg::TrackedTargetArray>::SharedPtr tracked_publisher_;
        rclcpp::Publisher<interfaces::msg::AimSolution>::SharedPtr aim_publisher_;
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
} // namespace auto_aim

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    int exit_code = 0;
    try {
        rclcpp::spin(std::make_shared<auto_aim::AutoAimNode>());
    } catch (const std::exception &error) {
        RCLCPP_ERROR(rclcpp::get_logger("auto_aim"), "%s", error.what());
        exit_code = 1;
    }
    rclcpp::shutdown();
    return exit_code;
}

#include "auto_aim_debug.hpp"
#include "aim/aim_solver.hpp"
#include "aim/fire_control.hpp"
#include "camera/camera.hpp"
#include "camera/capture.hpp"
#include "detector/detector.hpp"
#include "debug/debug_renderer.hpp"
#include "solver/pose_solver.hpp"
#include "tracker/tracker.hpp"
#include "tracker/vehicle_model.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <iterator>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <interfaces/msg/gimbal_angle_request.hpp>
#include <opencv2/core/quaternion.hpp>
#include <opencv2/imgcodecs.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/header.hpp>

namespace auto_aim {
    using SteadyClock = std::chrono::steady_clock;
    using Milliseconds = std::chrono::milliseconds;
    using DetectorOptions = std::decay_t<decltype(load_detector_config(std::string{}))>;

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

    struct NodeConfig {
        CameraConfig camera;
        DetectorOptions detector;
        PoseSolverConfig pose;
        TrackerConfig tracker;
        VehicleImmUkfConfig vehicle_imm;
        AimSolverConfig aim;
        FireControlConfig fire;
        DebugRendererConfig debug;
        std::string enemy_color;
        std::string camera_frame_id;
        std::string imu_topic;
        std::string imu_frame_id;
        std::string imu_reference_frame_id;
        Milliseconds imu_max_skew{20};
        Milliseconds frame_timeout{1000};
        Milliseconds read_timeout{100};
        Milliseconds reconnect_period{1000};
        Milliseconds status_period{1000};
        bool debug_enabled = true;
        double debug_fps = 30.0;
        int debug_jpeg_quality = 70;
    };

    class AutoAimNode final : public rclcpp::Node {
    public:
        AutoAimNode() : Node("auto_aim") {
            // 小尺寸预处理使用单线程 避免与相机和推理线程争抢 CPU
            cv::setNumThreads(1);
            config_ = load_config();
            camera_ = std::make_unique<Camera>(config_.camera);
            detector_ = make_detector(config_.detector);
            pose_solver_ = std::make_unique<PoseSolver>(config_.pose);
            tracker_ = std::make_unique<Tracker>(config_.tracker);
            VehicleImmUkf{}.initialize({}, config_.vehicle_imm);
            aim_solver_ = std::make_unique<AimSolver>(config_.aim);
            muzzle_forward_imu_ = config_.aim.rotation_pitch_imu.t() *
                                  config_.aim.rotation_pitch_muzzle * cv::Vec3d(1, 0, 0);
            fire_controller_ = std::make_unique<FireController>(config_.fire);
            debug_renderer_ = std::make_unique<DebugRenderer>(config_.debug);
            jpeg_parameters_ = {cv::IMWRITE_JPEG_QUALITY, config_.debug_jpeg_quality};
            preview_message_.format = "bgr8; jpeg compressed bgr8";

            const auto qos = rclcpp::SensorDataQoS().keep_last(1);
            preview_publisher_ = create_publisher<sensor_msgs::msg::CompressedImage>(
                "~/debug/image/compressed", qos);
            status_publisher_ =
                create_publisher<diagnostic_msgs::msg::DiagnosticArray>("~/status", 5);
            gimbal_delta_publisher_ = create_publisher<interfaces::msg::GimbalAngleRequest>(
                "/motion_control/gimbal_delta", qos);
            imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
                config_.imu_topic, rclcpp::SensorDataQoS().keep_last(100),
                [this](sensor_msgs::msg::Imu::ConstSharedPtr message) { receive_imu(*message); });
            if (config_.debug_enabled) {
                const auto debug_period = std::chrono::nanoseconds{
                    static_cast<std::chrono::nanoseconds::rep>(1e9 / config_.debug_fps)};
                preview_timer_ = create_wall_timer(debug_period, [this] { publish_preview(); });
            }
            status_timer_ =
                create_wall_timer(config_.status_period, [this] { publish_status(); });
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
            RCLCPP_INFO(get_logger(), "Detector ready on %s", config_.detector.device.c_str());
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

        NodeConfig load_config() {
            rcl_interfaces::msg::ParameterDescriptor desc;
            desc.read_only = true;
            const auto param = [this, &desc](const char *name, auto default_value) {
                return declare_parameter(name, std::move(default_value), desc);
            };
            const auto nonempty_string = [&](const char *name, std::string default_value,
                                             const char *error_message) {
                auto value = param(name, std::move(default_value));
                if (value.empty()) throw std::invalid_argument(error_message);
                return value;
            };
            const auto rotation_param = [&](const char *name) {
                const auto values = param(name, std::vector<double>{});
                if (values.size() != 9)
                    throw std::invalid_argument(std::string(name) + " requires 9 values");
                cv::Matx33d rotation;
                std::copy(values.begin(), values.end(), rotation.val);
                return rotation;
            };
            const auto position_param = [&](const char *name) {
                const auto values = param(name, std::vector<double>{});
                if (values.size() != 3)
                    throw std::invalid_argument(std::string(name) + " requires 3 values");
                return cv::Vec3d{values[0], values[1], values[2]};
            };

            NodeConfig cfg;
            cfg.enemy_color = param("enemy_color", std::string{"red"});
            if (cfg.enemy_color != "red" && cfg.enemy_color != "blue")
                throw std::invalid_argument("enemy_color must be red or blue");
            cfg.camera.serial_number = param("serial_number", std::string{});
            cfg.camera.rotate_180 = param("rotate_180", false);
            cfg.camera.exposure_us = param("exposure_us", 5000.0);
            cfg.camera.gain = param("gain", 1.0);
            const double frame_rate = param("frame_rate", 165.0);
            if (frame_rate != 0) cfg.camera.frame_rate = frame_rate;
            const int bayer_quality = param("bayer_conversion_quality", 0);
            if (bayer_quality < -1)
                throw std::invalid_argument(
                    "bayer_conversion_quality must be -1 or between 0 and 3");
            if (bayer_quality >= 0) cfg.camera.bayer_conversion_quality = bayer_quality;

            cfg.camera_frame_id = nonempty_string(
                "camera_frame_id", "camera_optical_frame", "camera_frame_id must be nonempty");
            (void)nonempty_string(
                "camera_body_frame_id", "camera", "camera_body_frame_id must be nonempty");

            const auto detector_path = nonempty_string(
                "detector_config", "", "detector_config must be nonempty");
            cfg.detector = load_detector_config(detector_path);
            cfg.detector.device = param("detector_device", cfg.detector.device);
            cfg.detector.confidence_threshold = static_cast<float>(param(
                "detector_confidence_threshold",
                static_cast<double>(cfg.detector.confidence_threshold)));
            cfg.detector.nms_threshold = static_cast<float>(param(
                "detector_nms_threshold", static_cast<double>(cfg.detector.nms_threshold)));
            // 灯条二次精修的开关和二值化阈值 其余判据由检测器内部给出
            cfg.detector.corner_refine.enabled =
                param("detector_corner_refine_enabled", cfg.detector.corner_refine.enabled);
            cfg.detector.corner_refine.threshold = static_cast<int>(
                param("detector_corner_refine_threshold", cfg.detector.corner_refine.threshold));

            cfg.pose.image_size.width = param("calibration_width", 0);
            cfg.pose.image_size.height = param("calibration_height", 0);
            const auto matrix = param("camera_matrix", std::vector<double>{});
            const auto distortion = param("distortion_coefficients", std::vector<double>{});
            if (matrix.size() != 9 || distortion.size() != 5)
                throw std::invalid_argument(
                    "Camera calibration requires nine matrix values and five distortion values");
            std::copy(matrix.begin(), matrix.end(), cfg.pose.camera_matrix.val);
            std::copy(distortion.begin(), distortion.end(), cfg.pose.distortion.val);
            cfg.pose.small_armor_width_m = param("small_armor_width_m", 0.0);
            cfg.pose.big_armor_width_m = param("big_armor_width_m", 0.0);
            cfg.pose.lightbar_length_m = param("lightbar_length_m", 0.0);
            cfg.pose.max_reprojection_rms_px = param("max_reprojection_rms_px", 0.0);
            cfg.pose.max_reprojection_rms_ratio = param("max_reprojection_rms_ratio", 0.02);

            cfg.tracker.max_match_distance_m = param("tracker_max_match_distance_m", 0.4);
            cfg.tracker.confirmation_duration =
                Milliseconds{param("tracker_confirmation_ms", 30)};
            cfg.tracker.lost_timeout = Milliseconds{param("tracker_lost_timeout_ms", 150)};
            cfg.tracker.max_velocity_mps = param("tracker_max_velocity_mps", 8.0);
            cfg.tracker.switch_margin_m = param("tracker_switch_margin_m", 0.4);
            cfg.tracker.switch_margin_rad = param("tracker_switch_margin_rad", 0.08);
            cfg.tracker.switch_hold = Milliseconds{param("tracker_switch_hold_ms", 80)};
            cfg.tracker.max_angular_rate_radps = param("tracker_max_angular_rate_radps", 12.0);

            cfg.vehicle_imm.mode_transition_probability =
                param("vehicle_imm_mode_transition_probability", 0.03);
            cfg.vehicle_imm.translational_acceleration_noise_mps2 =
                param("vehicle_imm_translational_acceleration_noise_mps2", 10.0);
            cfg.vehicle_imm.angular_acceleration_noise_radps2 =
                param("vehicle_imm_angular_acceleration_noise_radps2", 30.0);
            cfg.vehicle_imm.angle_measurement_sigma_rad =
                param("vehicle_imm_angle_measurement_sigma_rad", 0.040);
            cfg.vehicle_imm.range_measurement_sigma_ratio =
                param("vehicle_imm_range_measurement_sigma_ratio", 0.024);
            cfg.vehicle_imm.nis_window = param("vehicle_nis_window", 100);
            cfg.vehicle_imm.nis_failure_rate = param("vehicle_nis_failure_rate", 0.4);
            cfg.vehicle_imm.initial_radius_forward_m =
                param("vehicle_initial_radius_forward_m", 0.2);
            cfg.vehicle_imm.initial_radius_lateral_m =
                param("vehicle_initial_radius_lateral_m", 0.2);
            cfg.vehicle_imm.initial_height_offset_m =
                param("vehicle_initial_height_offset_m", 0.0);

            cfg.imu_topic = param("imu_topic", std::string("/host_comm/imu"));
            cfg.imu_frame_id = param("imu_frame_id", std::string("imu_link"));
            cfg.imu_max_skew = Milliseconds{param("imu_max_skew_ms", 20)};
            if (cfg.imu_topic.empty() || cfg.imu_frame_id.empty() || cfg.imu_max_skew.count() <= 0)
                throw std::invalid_argument("Invalid IMU topic, frame or timestamp tolerance");

            const auto pitch_frame = param("pitch_frame_id", std::string("pitch"));
            const auto muzzle_frame = param("muzzle_frame_id", std::string("muzzle"));
            cfg.imu_reference_frame_id =
                param("imu_reference_frame_id", std::string("imu_reference"));
            if (pitch_frame.empty() || muzzle_frame.empty() || cfg.imu_reference_frame_id.empty())
                throw std::invalid_argument("Aim frame names must be nonempty");

            cfg.aim.rotation_pitch_camera = rotation_param("rotation_pitch_camera");
            cfg.aim.position_pitch_camera_m = position_param("position_pitch_camera_m");
            cfg.aim.rotation_pitch_imu = rotation_param("rotation_pitch_imu");
            cfg.aim.position_pitch_imu_m = position_param("position_pitch_imu_m");
            cfg.aim.rotation_pitch_muzzle = rotation_param("rotation_pitch_muzzle");
            cfg.aim.position_pitch_muzzle_m = position_param("position_pitch_muzzle_m");
            cfg.aim.projectile_speed_mps = param("projectile_speed_mps", 0.0);
            cfg.aim.gravity_mps2 = param("gravity_mps2", 9.81);
            cfg.aim.air_resistance_coefficient_per_m =
                param("air_resistance_coefficient_per_m", 0.003);
            cfg.aim.delay_time_s = param("delay_time_s", 0.0);
            cfg.aim.yaw_offset_rad = param("yaw_offset_rad", 0.0);
            cfg.aim.pitch_offset_rad = param("pitch_offset_rad", 0.0);

            cfg.fire.enabled = param("fire_enabled", true);
            cfg.fire.judge_distance_m = param("fire_judge_distance_m", 3.0);
            cfg.fire.near_tolerance_rad = param("fire_near_tolerance_rad", 0.087);
            cfg.fire.far_tolerance_rad = param("fire_far_tolerance_rad", 0.035);
            cfg.fire.max_image_age_s = param("fire_max_image_age_s", 0.10);

            const int timeout_ms = param("frame_timeout_ms", 1000);
            const int read_ms = param("read_timeout_ms", 100);
            const int reconnect_ms = param("reconnect_period_ms", 1000);
            const int status_ms = param("status_period_ms", 1000);
            cfg.debug_enabled = param("debug_enabled", true);
            cfg.debug_fps = param("debug_fps", 30.0);
            cfg.debug_jpeg_quality = param("debug_jpeg_quality", 70);

            cfg.debug.camera_matrix = cfg.pose.camera_matrix;
            cfg.debug.distortion = cfg.pose.distortion;
            cfg.debug.small_armor_width_m = param("debug_small_armor_width_m", 0.140);
            cfg.debug.small_armor_height_m = param("debug_small_armor_height_m", 0.125);
            cfg.debug.big_armor_width_m = param("debug_big_armor_width_m", 0.235);
            cfg.debug.big_armor_height_m = param("debug_big_armor_height_m", 0.127);
            cfg.debug.armor_depth_m = param("debug_armor_depth_m", 0.020);
            cfg.debug.image_width = param("debug_width", 960);
            cfg.debug.panel_width = param("debug_panel_width", 320);
            cfg.debug.show_status = param("debug_show_status", true);
            cfg.debug.show_performance = param("debug_show_performance", true);
            cfg.debug.show_diagnostics = param("debug_show_diagnostics", true);

            if (read_ms <= 0 || timeout_ms < read_ms || status_ms <= 0 || reconnect_ms <= 0)
                throw std::invalid_argument(
                    "Periods must be positive and frame_timeout_ms must be >= read_timeout_ms");
            if (!std::isfinite(cfg.debug_fps) || cfg.debug_fps <= 0)
                throw std::invalid_argument("debug_fps must be positive");
            if (cfg.debug_jpeg_quality < 1 || cfg.debug_jpeg_quality > 100)
                throw std::invalid_argument("debug_jpeg_quality must be between 1 and 100");
            cfg.frame_timeout = Milliseconds{timeout_ms};
            cfg.read_timeout = Milliseconds{read_ms};
            cfg.reconnect_period = Milliseconds{reconnect_ms};
            cfg.status_period = Milliseconds{status_ms};
            return cfg;
        }

        // 调用方持有状态锁
        DebugMetrics collect_debug_metrics() const {
            return DebugMetrics{
                sampled_camera_fps_, sampled_processing_fps_, sampled_debug_fps_,
                replaced_frames_, failed_frames_, read_timeouts_, reconnects_,
                encode_failures_, last_error_};
        }

        void receive_imu(const sensor_msgs::msg::Imu &message) {
            if (message.header.frame_id != config_.imu_frame_id ||
                message.orientation_covariance[0] == -1.0 || !valid_stamp(message.header.stamp))
                return;
            const auto stamp_ns = rclcpp::Time(message.header.stamp).nanoseconds();
            const auto &q = message.orientation;
            const double squared_norm = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
            if (stamp_ns <= 0 || !std::isfinite(squared_norm) ||
                std::abs(squared_norm - 1.0) > 2e-3)
                return;
            ImuSample sample{stamp_ns, cv::Quatd{q.w, q.x, q.y, q.z}};
            std::lock_guard lock(imu_mutex_);
            if (!imu_history_.empty() && stamp_ns <= imu_history_.back().stamp_ns) {
                if (imu_history_.back().stamp_ns - stamp_ns < 1'000'000'000LL) return;
                imu_history_.clear();
            }
            imu_history_.push_back(sample);
            while (imu_history_.size() > 100) imu_history_.pop_front();
        }

        std::optional<cv::Quatd> imu_orientation_at(std::int64_t stamp_ns) {
            std::lock_guard lock(imu_mutex_);
            const auto later = std::lower_bound(
                imu_history_.begin(), imu_history_.end(), stamp_ns,
                [](const ImuSample &sample, std::int64_t value) {
                    return sample.stamp_ns < value;
                });
            const auto max_skew_ns =
                std::chrono::duration_cast<std::chrono::nanoseconds>(config_.imu_max_skew).count();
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
            const auto orientation =
                imu_orientation_at(rclcpp::Time(image.header.stamp).nanoseconds());
            imu_available = orientation.has_value();
            if (!orientation) {
                reason = "No IMU orientation near image timestamp";
                return false;
            }
            transform = aim_solver_->tracker_transform(orientation->toRotMat3x3());
            return true;
        }

        // 调用方持有状态锁 保证失效结果与连接及处理状态同步发布
        void publish_empty_results(std_msgs::msg::Header header) {
            header.stamp = now();
            interfaces::msg::GimbalAngleRequest request;
            request.header = header;
            request.header.frame_id = config_.imu_reference_frame_id;
            request.mode = interfaces::msg::GimbalAngleRequest::MODE_HOLD;
            gimbal_delta_publisher_->publish(request);
        }

        // 调用方持有状态锁
        void clear_tracking_state() {
            tracker_->reset();
            vehicle_track_.reset();
            fire_controller_->reset();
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
            CameraCapture<Frame, 5> capture(*camera_, config_.read_timeout, config_.frame_timeout,
                                            config_.reconnect_period);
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
                    frame->header.frame_id = config_.camera_frame_id;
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
                if (disconnected && rclcpp::ok(get_node_base_interface()->get_context()))
                    publish_empty_results(std_msgs::msg::Header{});
            }
        }

        FireControlInput build_fire_input(bool tracking_available, bool vehicle_observed,
                                          const std::optional<AimSolution> &solution,
                                          SteadyClock::time_point received_at) {
            FireControlInput fire_input;
            fire_input.observed = vehicle_observed;
            fire_input.solution_valid = tracking_available && solution &&
                                        solution->lead_yaw_pitch_muzzle_rad &&
                                        solution->ballistic_yaw_pitch_reference_rad &&
                                        solution->gimbal_delta_yaw_pitch_rad &&
                                        solution->predicted_position_pitch_m;
            fire_input.track_id = vehicle_track_ ? vehicle_track_->vehicle_id : 0;
            fire_input.image_age_s =
                std::chrono::duration<double>(SteadyClock::now() - received_at).count();
            if (fire_input.solution_valid) {
                fire_input.target_distance_m = cv::norm(*solution->predicted_position_pitch_m);
                fire_input.ballistic_yaw_pitch_rad = *solution->ballistic_yaw_pitch_reference_rad;
                if (const auto current_imu = imu_orientation_at(now().nanoseconds())) {
                    const cv::Vec3d forward = current_imu->toRotMat3x3() * muzzle_forward_imu_;
                    fire_input.current_yaw_pitch_rad = {
                        std::atan2(forward[1], forward[0]),
                        std::atan2(forward[2], std::hypot(forward[0], forward[1]))};
                }
            }
            return fire_input;
        }

        void process_images() {
            while (true) {
                std::shared_ptr<const Frame> image;
                {
                    std::unique_lock lock(mutex_);
                    wake_.wait(lock, [this] { return stopping_ || pending_image_; });
                    if (stopping_) return;
                    // 推理期间到达的新帧覆盖等待帧 共享所有权保护 SDK 图像缓冲区
                    image = std::move(pending_image_);
                    if (!connected_ || image->connection_id != connection_id_) continue;
                }
                try {
                    const auto start = SteadyClock::now();
                    auto detections = detector_->detect(image->camera.image);
                    // 仅保留配置指定的敌方颜色装甲板
                    std::erase_if(detections, [this](const ArmorDetection &detection) {
                        return detection.color != config_.enemy_color;
                    });
                    const auto detected = SteadyClock::now();
                    TrackerFrameTransform tracker_transform;
                    std::string tracker_error;
                    bool imu_available = false;
                    const bool tracking_available =
                        tracker_transform_at(*image, tracker_transform, tracker_error,
                                             imu_available);
                    if (!tracking_available)
                        tracker_transform = aim_solver_->tracker_transform(cv::Matx33d::eye());
                    const std::optional<cv::Matx33d> rotation_reference_camera = tracking_available
                        ? std::optional<cv::Matx33d>{tracker_transform.rotation_reference_imu *
                                                     tracker_transform.rotation_imu_camera}
                        : std::nullopt;
                    auto poses = pose_solver_->solve(detections, image->camera.image.size(),
                                                     rotation_reference_camera);
                    const auto solved = SteadyClock::now();

                    std::lock_guard lock(mutex_);
                    // 只让仍属当前连接且未超时的图像更新轨迹
                    if (!connected_ || image->connection_id != connection_id_ ||
                        SteadyClock::now() - image->camera.received_at >= config_.frame_timeout)
                        continue;
                    const auto tracking_started = SteadyClock::now();
                    if (last_tracking_compensated_ &&
                        *last_tracking_compensated_ != tracking_available) {
                        tracker_->rebase(*last_tracker_transform_, tracker_transform);
                        vehicle_track_.reset();
                    }
                    const auto tracking = tracker_->update(poses, image->camera.received_at,
                                                           image->connection_id, tracker_transform);
                    last_tracking_compensated_ = tracking_available;
                    last_tracker_transform_ = tracker_transform;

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
                    const bool selected_observed = selected_target && selected_target->observed;
                    const double image_age_s =
                        std::chrono::duration<double>(SteadyClock::now() - image->camera.received_at)
                            .count();
                    VehicleLayout layout;
                    // IMU 有效时整车滤波直接使用倾角约束优化后的朝向 避免单板角速度限幅引入滞后
                    std::optional<TrackedTarget> vehicle_selected = selected_target;
                    if (tracking_available && vehicle_selected && vehicle_selected->observed &&
                        !poses.empty()) {
                        const auto matched_pose = std::min_element(
                            poses.begin(), poses.end(),
                            [&](const ArmorPose &left, const ArmorPose &right) {
                                return cv::norm(left.position_camera_m -
                                                vehicle_selected->last_armor.position_camera_m) <
                                       cv::norm(right.position_camera_m -
                                                vehicle_selected->last_armor.position_camera_m);
                            });
                        if (cv::norm(matched_pose->position_camera_m -
                                     vehicle_selected->last_armor.position_camera_m) < 1e-3 &&
                            matched_pose->detection.label ==
                                vehicle_selected->last_armor.detection.label &&
                            matched_pose->detection.color ==
                                vehicle_selected->last_armor.detection.color)
                            vehicle_selected->last_armor = *matched_pose;
                    }
                    const auto &vehicle_armors =
                        tracking_available ? poses : tracking.observed_armors;
                    // 选中的单板轨迹丢失时整车状态仍按模型预测到丢失超时
                    vehicle_track_ = track_vehicle(
                        vehicle_track_, vehicle_selected, vehicle_armors,
                        tracker_transform, layout, image->camera.received_at,
                        config_.tracker.max_match_distance_m, config_.tracker.lost_timeout,
                        config_.tracker.max_velocity_mps, config_.tracker.max_angular_rate_radps,
                        config_.vehicle_imm);
                    const auto solution = vehicle_track_
                        ? aim_solver_->solve_vehicle(
                              selected_observed
                                  ? std::optional<cv::Vec3d>{
                                        selected_target->filtered_position_camera_m}
                                  : std::nullopt,
                              *vehicle_track_, tracker_transform, image_age_s)
                        : std::nullopt;
                    const bool vehicle_observed = vehicle_track_ && vehicle_track_->observed;
                    const bool fire_permitted = fire_controller_->evaluate(build_fire_input(
                        tracking_available, vehicle_observed, solution,
                        image->camera.received_at));

                    // 每帧都更新控制状态 双轴无效表示撤销上一请求
                    interfaces::msg::GimbalAngleRequest request;
                    request.header = image->header;
                    request.header.frame_id = config_.imu_reference_frame_id;
                    request.mode = interfaces::msg::GimbalAngleRequest::MODE_HOLD;
                    if (tracking_available && solution && solution->gimbal_delta_yaw_pitch_rad &&
                        solution->reference_yaw_pitch_rad) {
                        request.mode = interfaces::msg::GimbalAngleRequest::MODE_TRACK;
                        request.yaw_valid = true;
                        request.pitch_valid = true;
                        request.yaw_delta_rad = (*solution->gimbal_delta_yaw_pitch_rad)[0];
                        request.pitch_delta_rad = (*solution->gimbal_delta_yaw_pitch_rad)[1];
                        request.reference_attitude_valid = true;
                        request.reference_yaw_rad = (*solution->reference_yaw_pitch_rad)[0];
                        request.reference_pitch_rad = (*solution->reference_yaw_pitch_rad)[1];
                        request.fire_permitted = fire_permitted;
                        if (fire_permitted)
                            request.fire_expires_at =
                                rclcpp::Time(image->header.stamp) +
                                rclcpp::Duration::from_seconds(config_.fire.max_image_age_s);
                    }

                    const auto finished = SteadyClock::now();
                    const auto elapsed_ms = [](SteadyClock::time_point from,
                                               SteadyClock::time_point to) {
                        return std::chrono::duration<double, std::milli>(to - from).count();
                    };
                    detect_ms_ = elapsed_ms(start, detected);
                    pose_ms_ = elapsed_ms(detected, solved);
                    track_ms_ = elapsed_ms(tracking_started, finished);
                    latency_ms_ = elapsed_ms(image->camera.received_at, finished);
                    ++processed_frames_;
                    detection_count_ = detections.size();
                    pose_count_ = poses.size();
                    tracked_count_ = tracking.targets.size();
                    selected_track_id_ = tracking.selected_track_id.value_or(0);
                    selected_observed_ = selected_observed;
                    imu_compensated_ = tracking_available;
                    tracker_error_ = std::move(tracker_error);
                    last_processed_at_ = finished;
                    error_.clear();
                    gimbal_delta_publisher_->publish(request);

                    if (config_.debug_enabled &&
                        preview_publisher_->get_subscription_count() > 0) {
                        ActiveDebugInput debug_input;
                        debug_input.imu_available = imu_available;
                        debug_input.tracker_error = tracker_error_;
                        debug_input.processing_ms = elapsed_ms(start, finished);
                        debug_input.detect_ms = detect_ms_;
                        debug_input.pose_ms = pose_ms_;
                        debug_input.track_and_aim_ms = track_ms_;
                        debug_input.image_age_ms = latency_ms_;
                        debug_input.image_timestamp =
                            cv::format("%.6f", rclcpp::Time(image->header.stamp).seconds());
                        debug_input.tracking = &tracking;
                        debug_input.selected_target =
                            selected_target ? &*selected_target : nullptr;
                        debug_input.vehicle_track = vehicle_track_ ? &*vehicle_track_ : nullptr;
                        debug_input.tracker_transform = &tracker_transform;
                        debug_input.solution = solution ? &*solution : nullptr;
                        const auto &fire_status = fire_controller_->status();
                        debug_input.fire_control = DebugFireControl{
                            fire_status.enabled,
                            fire_status.permitted,
                            fire_status.reason,
                            fire_status.missed_frames,
                            fire_status.tolerance_rad,
                            fire_status.error_yaw_pitch_rad};
                        preview_snapshot_ =
                            build_active_debug_snapshot(debug_input, collect_debug_metrics());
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
            {
                std::lock_guard lock(mutex_);
                const auto current = SteadyClock::now();
                const bool unavailable = !connected_ || !error_.empty() ||
                                         current - last_processed_at_ >= config_.frame_timeout ||
                                         current - last_received_at_ >= config_.frame_timeout;
                if (preview_image_ &&
                    (unavailable || preview_image_->connection_id != connection_id_ ||
                     current - preview_image_->camera.received_at >= config_.frame_timeout))
                    preview_image_.reset();
                if (preview_image_) {
                    image = std::move(preview_image_);
                    detections = std::move(preview_detections_);
                    poses = std::move(preview_poses_);
                    snapshot = preview_snapshot_;
                    snapshot.image_age_ms =
                        std::chrono::duration<double, std::milli>(current - image->camera.received_at)
                            .count();
                } else {
                    if (!unavailable ||
                        (preview_unavailable_published_ &&
                         current - last_debug_published_at_ < std::chrono::seconds{1}))
                        return;
                    const bool no_data = last_processed_at_ == SteadyClock::time_point{} ||
                                         last_received_at_ == SteadyClock::time_point{};
                    snapshot = build_unavailable_debug_snapshot(
                        connected_, no_data, camera_error_, error_, collect_debug_metrics());
                }
            }
            bool encoding = false;
            try {
                // 绘制与编码只在订阅者存在时执行 原始图像保持只读
                debug_renderer_->render(image ? image->camera.image : cv::Mat{}, detections, poses,
                                        snapshot, preview_canvas_);
                preview_message_.header = image ? image->header : std_msgs::msg::Header{};
                if (!image) {
                    preview_message_.header.stamp = now();
                    preview_message_.header.frame_id = config_.camera_frame_id;
                }
                encoding = true;
                if (!cv::imencode(".jpg", preview_canvas_, preview_message_.data, jpeg_parameters_))
                    throw std::runtime_error("JPEG debug image encoding failed");
                encoding = false;
                std::lock_guard lock(mutex_);
                // 编码期间再次检查连接批次与图像时效
                if (image &&
                    (!connected_ || image->connection_id != connection_id_ ||
                     SteadyClock::now() - image->camera.received_at >= config_.frame_timeout))
                    return;
                preview_publisher_->publish(preview_message_);
                preview_unavailable_published_ = !image;
                const auto published_at = SteadyClock::now();
                if (last_debug_published_at_ != SteadyClock::time_point{}) {
                    const double elapsed =
                        std::chrono::duration<double>(published_at - last_debug_published_at_)
                            .count();
                    if (elapsed > 0) sampled_debug_fps_ = 1.0 / elapsed;
                }
                last_debug_published_at_ = published_at;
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
            status.hardware_id = config_.detector.device;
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
                const bool stale = !no_data &&
                                   (sample_at - last_processed_at_ >= config_.frame_timeout ||
                                    sample_at - last_received_at_ >= config_.frame_timeout);
                if (connected_ && error_.empty() && stale) {
                    // 处理持续超时期间清除旧轨迹 定期发布空结果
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

                add_diagnostic(status, "debug_error", preview_error_);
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
                    add_diagnostic_number(status, "vehicle_nis", vehicle_track_->filter.last_nis());
                    add_diagnostic_number(
                        status, "vehicle_innovation_condition_number",
                        vehicle_track_->filter.last_innovation_condition_number());
                    add_diagnostic_number(status, "vehicle_nis_failure_rate",
                                          vehicle_track_->filter.nis_failure_rate());
                    add_diagnostic_number(status, "vehicle_yaw_error_rad",
                                          vehicle_track_->association_yaw_error_rad);
                    add_diagnostic_number(status, "vehicle_normal_error_rad",
                                          vehicle_track_->association_normal_error_rad);
                    const auto mode_probabilities = vehicle_track_->filter.mode_probabilities();
                    for (std::size_t mode = 0; mode < mode_probabilities.size(); ++mode) {
                        const std::string prefix = "vehicle_imm_mode_" + std::to_string(mode);
                        add_diagnostic_number(status, prefix + "_translation_acceleration",
                                              mode_probabilities[mode].translation_acceleration);
                        add_diagnostic_number(status, prefix + "_probability",
                                              mode_probabilities[mode].probability);
                    }
                }
            }
            message.status.push_back(std::move(status));
            status_publisher_->publish(message);
        }

        NodeConfig config_;
        std::unique_ptr<Camera> camera_;
        std::unique_ptr<Detector> detector_;
        std::unique_ptr<PoseSolver> pose_solver_;
        std::unique_ptr<Tracker> tracker_;
        std::unique_ptr<AimSolver> aim_solver_;
        std::unique_ptr<FireController> fire_controller_;
        std::unique_ptr<DebugRenderer> debug_renderer_;
        cv::Vec3d muzzle_forward_imu_{1, 0, 0};
        std::optional<VehicleTrack> vehicle_track_;

        rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr preview_publisher_;
        rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_publisher_;
        rclcpp::Publisher<interfaces::msg::GimbalAngleRequest>::SharedPtr gimbal_delta_publisher_;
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

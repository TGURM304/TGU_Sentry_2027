#include "auto_aim_debug.hpp"

#include <chrono>
#include <utility>

namespace auto_aim {
    namespace {
        void fill_common_metrics(DebugSnapshot &snapshot, const DebugMetrics &metrics) {
            snapshot.camera_fps = metrics.camera_fps;
            snapshot.processing_fps = metrics.processing_fps;
            snapshot.debug_fps = metrics.debug_fps;
            snapshot.replaced_frames = metrics.replaced_frames;
            snapshot.failed_frames = metrics.failed_frames;
            snapshot.read_timeouts = metrics.read_timeouts;
            snapshot.reconnects = metrics.reconnects;
            snapshot.encode_failures = metrics.encode_failures;
            snapshot.last_error = metrics.last_error;
        }

        void append_vehicle_overlay(DebugSnapshot &snapshot, const TrackedTarget &selected,
                                    const VehicleTrack &vehicle_track,
                                    const TrackerFrameTransform &tracker_transform,
                                    const AimSolution *solution) {
            const cv::Matx33d rotation_reference_camera =
                tracker_transform.rotation_reference_imu * tracker_transform.rotation_imu_camera;
            const cv::Matx33d rotation_camera_reference = rotation_reference_camera.t();
            const cv::Vec3d camera_origin_reference =
                tracker_transform.rotation_reference_imu * tracker_transform.position_imu_camera_m;
            const auto make_overlay = [&](const VehicleArmor &armor) {
                DebugModelArmor overlay;
                overlay.center_camera_m =
                    rotation_camera_reference * (armor.position_m - camera_origin_reference);
                overlay.side_camera =
                    rotation_camera_reference * armor.rotation_reference_armor * cv::Vec3d(0, 1, 0);
                overlay.up_camera =
                    rotation_camera_reference * armor.rotation_reference_armor * cv::Vec3d(0, 0, 1);
                overlay.number = armor.number;
                overlay.type = selected.last_armor.detection.type;
                overlay.selected = armor.number == vehicle_track.armor_number;
                return overlay;
            };

            for (const auto &armor : generate_vehicle_armors(vehicle_track.state)) {
                auto overlay = make_overlay(armor);
                if (armor.number == vehicle_track.armor_number) {
                    const cv::Vec3d offset = armor.position_m - vehicle_track.state.center_m;
                    const cv::Vec3d velocity_reference =
                        vehicle_track.state.velocity_mps +
                        vehicle_track.state.yaw_rate_radps * cv::Vec3d(-offset[1], offset[0], 0);
                    snapshot.selected_motion = DebugMotion{
                        selected.observed ? selected.last_armor.position_camera_m
                                          : overlay.center_camera_m,
                        rotation_camera_reference * velocity_reference};
                }
                snapshot.model_armors.push_back(std::move(overlay));
            }
            snapshot.model_radius_forward_m = vehicle_track.state.radius_forward_m;
            snapshot.model_radius_lateral_m = vehicle_track.state.radius_lateral_m;
            snapshot.model_yaw_rate_radps = vehicle_track.state.yaw_rate_radps;
            if (vehicle_track.filter.initialized()) {
                const std::size_t dominant = vehicle_track.filter.dominant_mode();
                snapshot.imm_mode = DebugImmMode{
                    vehicle_imm_mode_name(dominant),
                    vehicle_track.filter.mode_probabilities()[dominant].probability};
            }
            if (solution && solution->lead_yaw_pitch_muzzle_rad &&
                solution->prediction_horizon_s && *solution->prediction_horizon_s > 0) {
                const auto horizon = std::chrono::duration_cast<TrackerClock::duration>(
                    std::chrono::duration<double>(*solution->prediction_horizon_s));
                const auto future =
                    vehicle_track.filter.predict(vehicle_track.state.sampled_at + horizon);
                const auto future_armors = generate_vehicle_armors(future);
                const std::size_t predicted_index = solution->predicted_armor_number
                    ? *solution->predicted_armor_number
                    : vehicle_track.armor_number;
                if (predicted_index < future_armors.size()) {
                    snapshot.predicted_armor = make_overlay(future_armors[predicted_index]);
                    snapshot.prediction_horizon_s = *solution->prediction_horizon_s;
                }
            }
        }
    } // namespace

    DebugSnapshot build_active_debug_snapshot(const ActiveDebugInput &input,
                                              const DebugMetrics &metrics) {
        DebugSnapshot snapshot;
        fill_common_metrics(snapshot, metrics);
        snapshot.camera_connected = true;
        snapshot.imu_available = input.imu_available;
        snapshot.extrinsics_available = true;
        snapshot.processing_state = "RUNNING";
        snapshot.current_error = input.tracker_error;
        snapshot.processing_ms = input.processing_ms;
        snapshot.detect_ms = input.detect_ms;
        snapshot.pose_ms = input.pose_ms;
        snapshot.track_and_aim_ms = input.track_and_aim_ms;
        snapshot.image_age_ms = input.image_age_ms;
        snapshot.image_width = input.image_width;
        snapshot.image_height = input.image_height;
        snapshot.sequence = input.sequence;
        snapshot.image_timestamp = input.image_timestamp;
        snapshot.timestamp_source = input.timestamp_source;
        snapshot.connection_id = input.connection_id;
        snapshot.stale = false;
        if (input.tracking) snapshot.selected_track_id = input.tracking->selected_track_id;
        if (input.selected_target) {
            snapshot.selected_observed = input.selected_target->observed;
            if (input.selected_target->observed) {
                snapshot.observed_yaw_pitch_rad = observation_angles_camera(
                    input.selected_target->last_armor.position_camera_m);
            }
            if (input.vehicle_track && input.tracker_transform) {
                append_vehicle_overlay(snapshot, *input.selected_target, *input.vehicle_track,
                                       *input.tracker_transform, input.solution);
            }
        }
        return snapshot;
    }

    DebugSnapshot build_unavailable_debug_snapshot(bool camera_connected, bool no_data,
                                                   const std::string &camera_error,
                                                   const std::string &processing_error,
                                                   const DebugMetrics &metrics) {
        DebugSnapshot snapshot;
        fill_common_metrics(snapshot, metrics);
        snapshot.camera_connected = camera_connected;
        snapshot.processing_state = !camera_connected
                                        ? "DISCONNECTED"
                                        : !processing_error.empty()
                                              ? "ERROR"
                                              : no_data ? "NO DATA" : "STALE";
        snapshot.stale = !no_data;
        snapshot.current_error = !camera_connected ? camera_error : processing_error;
        return snapshot;
    }
} // namespace auto_aim

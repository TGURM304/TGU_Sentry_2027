#include "tracker/vehicle_model.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

#include <opencv2/calib3d.hpp>

namespace auto_aim {
    namespace {
        constexpr double kArmorTiltRad = 15.0 * std::numbers::pi / 180.0;
        constexpr double kMaxYawGateRad = 1.4;

        cv::Matx33d yaw_rotation(double yaw) {
            const double c = std::cos(yaw);
            const double s = std::sin(yaw);
            return {c, -s, 0, s, c, 0, 0, 0, 1};
        }

        cv::Matx33d pitch_rotation(double pitch) {
            const double c = std::cos(pitch);
            const double s = std::sin(pitch);
            return {c, 0, s, 0, 1, 0, -s, 0, c};
        }

        cv::Matx33d roll_rotation(double roll) {
            const double c = std::cos(roll);
            const double s = std::sin(roll);
            return {1, 0, 0, 0, c, -s, 0, s, c};
        }

        cv::Matx33d body_rotation(const VehicleState &state) {
            return yaw_rotation(state.yaw_rad) * pitch_rotation(state.pitch_rad) *
                   roll_rotation(state.roll_rad);
        }

        cv::Vec3d euler_zyx(const cv::Matx33d &rotation) {
            const double pitch = std::asin(std::clamp(-rotation(2, 0), -1.0, 1.0));
            return {std::atan2(rotation(1, 0), rotation(0, 0)), pitch,
                    std::atan2(rotation(2, 1), rotation(2, 2))};
        }

        cv::Matx33d plate_tilt_rotation() {
            const double c = std::cos(kArmorTiltRad);
            const double s = std::sin(kArmorTiltRad);
            return {c, 0, -s, 0, 1, 0, s, 0, c};
        }

        double normal_angle(const cv::Vec3d &left, const cv::Vec3d &right) {
            const double denominator = cv::norm(left) * cv::norm(right);
            if (denominator <= 1e-12) return std::numbers::pi;
            return std::acos(std::clamp(left.dot(right) / denominator, -1.0, 1.0));
        }

        double wrap_angle(double angle) {
            return std::remainder(angle, 2 * std::numbers::pi);
        }

        cv::Vec3d local_armor_position(const VehicleState &state, std::size_t number) {
            const double offset = 2 * std::numbers::pi * static_cast<double>(number) /
                                  static_cast<double>(state.armor_count);
            return {state.radius_m * std::cos(offset), state.radius_m * std::sin(offset), 0};
        }

        // 选中板在模型中的板号 相邻板交界处保持上一帧板号避免来回切换
        std::size_t nearest_armor_number(const std::vector<VehicleArmor> &armors,
                                         const cv::Vec3d &position, std::size_t preferred) {
            std::size_t best = preferred < armors.size() ? preferred : 0;
            double best_distance = cv::norm(armors[best].position_m - position);
            for (const auto &armor : armors) {
                const double distance = cv::norm(armor.position_m - position);
                if (distance + 0.02 < best_distance) {
                    best = armor.number;
                    best_distance = distance;
                }
            }
            return best;
        }
    } // namespace

    double unwrap_yaw(double measured_rad, double reference_rad) {
        return reference_rad + wrap_angle(measured_rad - reference_rad);
    }

    VehicleObservation vehicle_observation(const ArmorPose &armor,
                                           const TrackerFrameTransform &transform) {
        const cv::Matx33d rotation_reference_camera =
            transform.rotation_reference_imu * transform.rotation_imu_camera;
        cv::Matx33d rotation_camera_armor;
        cv::Rodrigues(armor.rotation_vector, rotation_camera_armor);
        const cv::Matx33d rotation_reference_armor =
            rotation_reference_camera * rotation_camera_armor;
        const cv::Vec3d normal = rotation_reference_armor * cv::Vec3d(1, 0, 0);
        return {
            rotation_reference_camera * armor.position_camera_m +
                transform.rotation_reference_imu * transform.position_imu_camera_m,
            std::atan2(normal[1], normal[0]),
            normal,
            rotation_reference_armor
        };
    }

    std::vector<VehicleArmor> generate_vehicle_armors(const VehicleState &state) {
        if (state.armor_count != 4 || state.radius_m <= 0)
            throw std::invalid_argument("Vehicle must have four armors and a positive radius");
        std::vector<VehicleArmor> armors;
        armors.reserve(4);
        const cv::Matx33d vehicle_rotation = body_rotation(state);
        for (std::size_t number = 0; number < 4; ++number) {
            const double offset = 2 * std::numbers::pi * static_cast<double>(number) / 4;
            const cv::Matx33d rotation = vehicle_rotation * yaw_rotation(offset) *
                                         plate_tilt_rotation();
            const cv::Vec3d normal = rotation * cv::Vec3d(1, 0, 0);
            const cv::Vec3d local_position(state.radius_m * std::cos(offset),
                                           state.radius_m * std::sin(offset), 0);
            armors.push_back({number, state.center_m + vehicle_rotation * local_position,
                              std::atan2(normal[1], normal[0]), rotation});
        }
        return armors;
    }

    VehicleState predict_vehicle(const VehicleState &state,
                                 TrackerClock::time_point sampled_at) {
        VehicleState predicted = state;
        const double elapsed = std::chrono::duration<double>(sampled_at - state.sampled_at).count();
        if (elapsed <= 0) return predicted;
        predicted.center_m += predicted.velocity_mps * elapsed;
        predicted.yaw_rad += predicted.yaw_rate_radps * elapsed;
        predicted.sampled_at = sampled_at;
        return predicted;
    }

    std::vector<VehicleAssociation> associate_vehicle_armors(
        const VehicleState &state, const std::vector<VehicleObservation> &observations,
        double max_distance_m, double max_yaw_difference_rad) {
        struct Candidate {
            std::size_t observation;
            std::size_t armor;
            double score;
        };
        const auto armors = generate_vehicle_armors(state);
        std::vector<Candidate> candidates;
        for (std::size_t i = 0; i < observations.size(); ++i) {
            for (const auto &armor : armors) {
                const double distance = cv::norm(observations[i].position_m - armor.position_m);
                const double yaw_error = std::abs(wrap_angle(
                    observations[i].yaw_rad - armor.yaw_rad));
                const cv::Vec3d predicted_normal =
                    armor.rotation_reference_armor * cv::Vec3d(1, 0, 0);
                const double normal_error = normal_angle(
                    observations[i].normal_reference, predicted_normal);
                if (distance <= max_distance_m && yaw_error <= max_yaw_difference_rad &&
                    normal_error <= max_yaw_difference_rad)
                    candidates.push_back({i, armor.number,
                        distance + state.radius_m * (yaw_error + normal_error)});
            }
        }
        std::sort(candidates.begin(), candidates.end(), [](const auto &left, const auto &right) {
            return left.score < right.score;
        });
        std::vector<bool> observation_used(observations.size());
        std::vector<bool> armor_used(armors.size());
        std::vector<VehicleAssociation> result;
        for (const auto &candidate : candidates) {
            if (observation_used[candidate.observation] || armor_used[candidate.armor]) continue;
            observation_used[candidate.observation] = true;
            armor_used[candidate.armor] = true;
            result.push_back({candidate.observation, candidate.armor});
        }
        return result;
    }

    VehicleState update_vehicle(const VehicleState &previous,
                                const std::vector<VehicleObservation> &observations,
                                const std::vector<VehicleAssociation> &associations,
                                TrackerClock::time_point sampled_at,
                                double position_gain, double velocity_smoothing,
                                double max_velocity_mps, double max_angular_rate_radps) {
        const double elapsed = std::chrono::duration<double>(sampled_at - previous.sampled_at).count();
        if (elapsed <= 0) return previous;
        const VehicleState predicted = predict_vehicle(previous, sampled_at);
        VehicleState result = predicted;
        if (associations.empty()) return result;

        // 由关联板法向还原车身姿态 yaw 相对预测值展开以跨越 ±π
        cv::Vec3d measured_attitude{0, 0, 0};
        for (const auto &association : associations) {
            const double offset = 2 * std::numbers::pi *
                static_cast<double>(association.armor_number) / 4;
            const auto &observation = observations[association.observation_index];
            const cv::Matx33d local_armor_rotation =
                yaw_rotation(offset) * plate_tilt_rotation();
            const cv::Vec3d attitude = euler_zyx(
                observation.rotation_reference_armor * local_armor_rotation.t());
            measured_attitude[0] += unwrap_yaw(attitude[0], predicted.yaw_rad);
            measured_attitude[1] += attitude[1];
            measured_attitude[2] += attitude[2];
        }
        measured_attitude *= 1.0 / static_cast<double>(associations.size());
        const double gain = std::clamp(position_gain, 0.0, 1.0);
        const double yaw_limit = max_angular_rate_radps * elapsed;
        const double yaw_innovation = std::clamp(
            wrap_angle(measured_attitude[0] - predicted.yaw_rad), -yaw_limit, yaw_limit);
        result.yaw_rad = predicted.yaw_rad + gain * yaw_innovation;
        result.pitch_rad = predicted.pitch_rad + gain * (measured_attitude[1] - predicted.pitch_rad);
        result.roll_rad = predicted.roll_rad + gain * (measured_attitude[2] - predicted.roll_rad);

        // 由关联板位置和更新后的姿态反推车辆中心
        const cv::Matx33d updated_rotation = body_rotation(result);
        cv::Vec3d measured_center{0, 0, 0};
        for (const auto &association : associations)
            measured_center += observations[association.observation_index].position_m -
                updated_rotation * local_armor_position(result, association.armor_number);
        measured_center *= 1.0 / static_cast<double>(associations.size());
        const cv::Vec3d center_innovation = measured_center - predicted.center_m;
        result.center_m = predicted.center_m + gain * center_innovation;

        // 速度和角速度取位置与角度残差的时间导数 相当于 alpha-beta 滤波
        const double weight = std::clamp(velocity_smoothing, 0.0, 1.0);
        result.velocity_mps = previous.velocity_mps + weight * center_innovation / elapsed;
        result.yaw_rate_radps = std::clamp(
            previous.yaw_rate_radps + weight * yaw_innovation / elapsed,
            -max_angular_rate_radps, max_angular_rate_radps);
        const double speed = cv::norm(result.velocity_mps);
        if (speed > max_velocity_mps && speed > 0)
            result.velocity_mps *= max_velocity_mps / speed;
        result.sampled_at = sampled_at;
        return result;
    }

    std::optional<VehicleTrack> track_vehicle(
        const std::optional<VehicleTrack> &previous,
        const std::optional<TrackedTarget> &selected,
        const std::vector<ArmorPose> &armors, const TrackerFrameTransform &transform,
        VehicleLayout layout, TrackerClock::time_point sampled_at,
        double max_match_distance_m, std::chrono::milliseconds lost_timeout,
        double position_gain, double velocity_smoothing,
        double max_velocity_mps, double max_angular_rate_radps) {
        if (layout.armor_count != 4 || layout.radius_m <= 0)
            throw std::invalid_argument("Vehicle layout must contain four armors and a positive radius");
        if (lost_timeout.count() <= 0 || max_match_distance_m <= 0)
            throw std::invalid_argument("Vehicle track thresholds must be positive");

        const std::string label = selected ? selected->last_armor.detection.label :
                                             (previous ? previous->label : std::string{});
        const std::string color = selected ? selected->last_armor.detection.color :
                                             (previous ? previous->color : std::string{});

        // 换板后单板轨迹 id 会变化 只要类别一致就继续沿用整车状态
        const bool same_vehicle = previous && previous->label == label &&
                                  previous->color == color;
        const auto initialize = [&](const VehicleObservation &observation,
                                    std::uint64_t track_id) {
            VehicleTrack track;
            track.state.armor_count = 4;
            track.state.radius_m = layout.radius_m;
            const cv::Vec3d attitude = euler_zyx(
                observation.rotation_reference_armor * plate_tilt_rotation().t());
            track.state.yaw_rad = attitude[0];
            track.state.pitch_rad = attitude[1];
            track.state.roll_rad = attitude[2];
            // 首次观测板定义为 0 号板 整车 yaw 以该板朝向为零点
            track.state.center_m = observation.position_m -
                body_rotation(track.state) *
                    cv::Vec3d(layout.radius_m, 0, 0);
            track.state.sampled_at = sampled_at;
            track.selected_track_id = track_id;
            track.armor_number = 0;
            track.label = label;
            track.color = color;
            track.last_observed_at = sampled_at;
            track.observed = true;
            return track;
        };

        if (!previous || !same_vehicle) {
            if (selected && selected->observed)
                return initialize(vehicle_observation(selected->last_armor, transform),
                                  selected->track_id);
            return std::nullopt;
        }

        const double elapsed = std::chrono::duration<double>(
            sampled_at - previous->state.sampled_at).count();
        const VehicleState predicted = predict_vehicle(previous->state, sampled_at);
        const double gap = std::max(0.0, elapsed);
        const double distance_gate = max_match_distance_m +
                                     cv::norm(predicted.velocity_mps) * gap;
        const double yaw_gate = std::min(kMaxYawGateRad,
            0.6 + max_angular_rate_radps * gap);

        std::vector<VehicleObservation> observations;
        for (const auto &armor : armors) {
            if (armor.detection.label == label && armor.detection.color == color)
                observations.push_back(vehicle_observation(armor, transform));
        }
        auto associations = associate_vehicle_armors(
            predicted, observations, distance_gate, yaw_gate);

        std::optional<VehicleObservation> selected_observation;
        if (selected && selected->observed)
            selected_observation = vehicle_observation(selected->last_armor, transform);

        // 选中板有观测但角度门限内未关联时按最近位置补关联 避免单帧退化导致整车复位
        if (selected_observation) {
            bool covered = false;
            for (const auto &association : associations)
                if (cv::norm(observations[association.observation_index].position_m -
                             selected_observation->position_m) < 0.03)
                    covered = true;
            if (!covered) {
                const auto predicted_armors = generate_vehicle_armors(predicted);
                const auto nearest = std::min_element(
                    predicted_armors.begin(), predicted_armors.end(),
                    [&](const auto &left, const auto &right) {
                        return cv::norm(left.position_m - selected_observation->position_m) <
                               cv::norm(right.position_m - selected_observation->position_m);
                    });
                const double hard_gate = std::max(2 * max_match_distance_m, distance_gate) +
                                         predicted.radius_m;
                if (cv::norm(nearest->position_m - selected_observation->position_m) <= hard_gate) {
                    observations.push_back(*selected_observation);
                    associations.push_back({observations.size() - 1, nearest->number});
                }
            }
        }

        VehicleTrack result = *previous;
        result.selected_track_id = selected ? selected->track_id
                                            : result.selected_track_id;
        if (associations.empty()) {
            // 短暂漏检只做预测 超过丢失时间才丢弃整车状态
            result.state = predicted;
            result.observed = false;
            if (sampled_at - result.last_observed_at >= lost_timeout)
                return std::nullopt;
            return result;
        }

        result.state = update_vehicle(previous->state, observations, associations, sampled_at,
                                      position_gain, velocity_smoothing,
                                      max_velocity_mps, max_angular_rate_radps);
        result.last_observed_at = sampled_at;
        result.observed = true;
        const auto predicted_armors = generate_vehicle_armors(result.state);
        const cv::Vec3d reference_position = selected_observation
            ? selected_observation->position_m
            : observations[associations.front().observation_index].position_m;
        result.armor_number = nearest_armor_number(
            predicted_armors, reference_position, result.armor_number);
        return result;
    }
} // namespace auto_aim

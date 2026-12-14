#include "tracker/vehicle_model.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <numbers>
#include <stdexcept>
#include <utility>

#include <opencv2/calib3d.hpp>

namespace auto_aim {
    namespace {
        constexpr double kArmorTiltRad = 15.0 * std::numbers::pi / 180.0;
        constexpr double kMaxYawGateRad = 1.4;
        constexpr double kMinRadiusM = 0.05;
        constexpr double kMaxRadiusM = 0.5;
        constexpr double kMaxHeightOffsetM = 0.2;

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

        // 0 号和 2 号板在前后方向 1 号和 3 号板在左右方向
        double armor_radius(const VehicleState &state, std::size_t number) {
            return number % 2 == 0 ? state.radius_forward_m : state.radius_lateral_m;
        }

        cv::Vec3d local_armor_position(const VehicleState &state, std::size_t number) {
            const double offset = 2 * std::numbers::pi * static_cast<double>(number) /
                                  static_cast<double>(state.armor_count);
            const double radius = armor_radius(state, number);
            // 奇数组板在左后方向 与前后两组板存在固定高度差
            const double height = number % 2 == 1 ? state.height_offset_m : 0;
            return {radius * std::cos(offset), radius * std::sin(offset), height};
        }

        cv::Vec3d center_from_observation(const VehicleState &reference,
                                          const VehicleObservation &observation,
                                          std::size_t armor_number) {
            const cv::Vec3d attitude =
                vehicle_body_attitude(observation, armor_number);
            VehicleState inferred = reference;
            inferred.yaw_rad = unwrap_yaw(attitude[0], reference.yaw_rad);
            inferred.pitch_rad = attitude[1];
            inferred.roll_rad = attitude[2];
            return observation.position_m -
                   body_rotation(inferred) * local_armor_position(inferred, armor_number);
        }

        cv::Vec3d robust_weighted_center(
            const std::vector<std::pair<cv::Vec3d, double>> &measurements,
            const cv::Vec3d &reference) {
            if (measurements.empty()) return reference;

            std::vector<double> residuals;
            residuals.reserve(measurements.size());
            for (const auto &[center, weight] : measurements) {
                static_cast<void>(weight);
                residuals.push_back(cv::norm(center - reference));
            }
            auto median = residuals.begin() +
                          static_cast<std::ptrdiff_t>(residuals.size() / 2);
            std::nth_element(residuals.begin(), median, residuals.end());
            const double huber_limit = std::max(0.05, 2.5 * *median);

            cv::Vec3d weighted_sum{0, 0, 0};
            double weight_sum = 0;
            for (const auto &[center, base_weight] : measurements) {
                const double residual = cv::norm(center - reference);
                const double robust_weight =
                    std::min(1.0, huber_limit / std::max(residual, 1e-9));
                const double weight = base_weight * robust_weight;
                weighted_sum += weight * center;
                weight_sum += weight;
            }
            return weight_sum > 0 ? weighted_sum / weight_sum : reference;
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

    cv::Vec3d vehicle_body_attitude(const VehicleObservation &observation,
                                    std::size_t armor_number) {
        const double offset = 2 * std::numbers::pi *
                              static_cast<double>(armor_number) / 4;
        const cv::Matx33d local_rotation =
            yaw_rotation(offset) * plate_tilt_rotation();
        return euler_zyx(
            observation.rotation_reference_armor * local_rotation.t());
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
            rotation_reference_armor,
            armor.reprojection_rms_px
        };
    }

    VehicleArmor generate_vehicle_armor(const VehicleState &state,
                                        std::size_t armor_number) {
        if (state.armor_count != 4 || state.radius_forward_m <= 0 ||
            state.radius_lateral_m <= 0 || armor_number >= 4)
            throw std::invalid_argument(
                "Vehicle must have four armors and positive forward and lateral radii");
        const cv::Matx33d vehicle_rotation = body_rotation(state);
        const double offset = 2 * std::numbers::pi *
                              static_cast<double>(armor_number) / 4;
        const cv::Matx33d rotation = vehicle_rotation * yaw_rotation(offset) *
                                     plate_tilt_rotation();
        const cv::Vec3d normal = rotation * cv::Vec3d(1, 0, 0);
        const cv::Vec3d local_position = local_armor_position(state, armor_number);
        return {armor_number, state.center_m + vehicle_rotation * local_position,
                std::atan2(normal[1], normal[0]), rotation};
    }

    std::vector<VehicleArmor> generate_vehicle_armors(const VehicleState &state) {
        if (state.armor_count != 4)
            throw std::invalid_argument("Vehicle must have four armors");
        std::vector<VehicleArmor> armors;
        armors.reserve(4);
        for (std::size_t number = 0; number < 4; ++number)
            armors.push_back(generate_vehicle_armor(state, number));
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
            double center_residual;
            double yaw_error;
            double normal_error;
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
                    normal_error <= max_yaw_difference_rad) {
                    const double center_residual = cv::norm(
                        center_from_observation(state, observations[i], armor.number) -
                        state.center_m);
                    candidates.push_back({i, armor.number,
                        distance + std::max(state.radius_forward_m, state.radius_lateral_m) *
                                       (yaw_error + normal_error) + center_residual,
                        center_residual, yaw_error, normal_error});
                }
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
            result.push_back({candidate.observation, candidate.armor, true,
                              candidate.center_residual, candidate.yaw_error,
                              candidate.normal_error});
        }
        return result;
    }

    VehicleState update_vehicle(const VehicleState &previous,
                                const std::vector<VehicleObservation> &observations,
                                const std::vector<VehicleAssociation> &associations,
                                TrackerClock::time_point sampled_at,
                                double position_gain, double velocity_smoothing,
                                double radius_smoothing,
                                double max_velocity_mps, double max_angular_rate_radps) {
        const double elapsed = std::chrono::duration<double>(sampled_at - previous.sampled_at).count();
        if (elapsed <= 0) return previous;
        const VehicleState predicted = predict_vehicle(previous, sampled_at);
        VehicleState result = predicted;
        if (associations.empty()) return result;
        std::vector<VehicleAssociation> position_associations;
        std::copy_if(associations.begin(), associations.end(),
                     std::back_inserter(position_associations),
                     [](const auto &association) {
                         return association.center_update_accepted;
                     });

        // 观测噪声由 PnP 重投影误差给出 误差越大该板对整车状态的修正权重越小
        const auto observation_weight = [&](std::size_t observation_index) {
            const double sigma = std::clamp(
                observations[observation_index].reprojection_rms_px, 0.5, 6.0);
            return 1.0 / (sigma * sigma);
        };

        // 由关联板法向还原车身姿态 yaw 相对预测值展开以跨越 ±π 多板按噪声加权平均
        cv::Vec3d measured_attitude{0, 0, 0};
        double weight_sum = 0;
        for (const auto &association : associations) {
            const double offset = 2 * std::numbers::pi *
                static_cast<double>(association.armor_number) / 4;
            const auto &observation = observations[association.observation_index];
            const cv::Matx33d local_armor_rotation =
                yaw_rotation(offset) * plate_tilt_rotation();
            const cv::Vec3d attitude = euler_zyx(
                observation.rotation_reference_armor * local_armor_rotation.t());
            const double weight = observation_weight(association.observation_index);
            weight_sum += weight;
            measured_attitude[0] += weight * unwrap_yaw(attitude[0], predicted.yaw_rad);
            measured_attitude[1] += weight * attitude[1];
            measured_attitude[2] += weight * attitude[2];
        }
        measured_attitude *= 1.0 / weight_sum;
        const double gain = std::clamp(position_gain, 0.0, 1.0);
        const double yaw_limit = max_angular_rate_radps * elapsed;
        const double yaw_innovation = std::clamp(
            wrap_angle(measured_attitude[0] - predicted.yaw_rad), -yaw_limit, yaw_limit);
        result.yaw_rad = predicted.yaw_rad + gain * yaw_innovation;
        result.pitch_rad = predicted.pitch_rad + gain * (measured_attitude[1] - predicted.pitch_rad);
        result.roll_rad = predicted.roll_rad + gain * (measured_attitude[2] - predicted.roll_rad);

        // 由更新后的姿态生成板位方向 两块以上关联板可同时解出中心和对应半径
        const cv::Matx33d updated_rotation = body_rotation(result);
        bool forward_seen = false;
        bool lateral_seen = false;
        for (const auto &association : position_associations) {
            if (association.armor_number % 2 == 0) forward_seen = true;
            else lateral_seen = true;
        }
        if (position_associations.size() >= 2) {
            // 未知量为中心三个分量 可观测的半径和两组板的高度差 单板时这些量都不可观测
            const bool both_groups = forward_seen && lateral_seen;
            const int lateral_column = 3 + (forward_seen ? 1 : 0);
            const int height_column = lateral_column + (lateral_seen ? 1 : 0);
            const int columns = height_column + (both_groups ? 1 : 0);
            const int rows = 3 * static_cast<int>(position_associations.size());
            cv::Mat design(rows, columns, CV_64F, cv::Scalar(0));
            cv::Mat targets(rows, 1, CV_64F);
            for (std::size_t i = 0; i < position_associations.size(); ++i) {
                const auto &association = position_associations[i];
                const auto &observation = observations[association.observation_index];
                const double offset = 2 * std::numbers::pi *
                    static_cast<double>(association.armor_number) / 4;
                const cv::Vec3d radial = updated_rotation *
                    cv::Vec3d(std::cos(offset), std::sin(offset), 0);
                // 按观测噪声开方加权 等价于让重投影误差小的板主导解算
                const double weight =
                    std::sqrt(observation_weight(association.observation_index));
                for (int axis = 0; axis < 3; ++axis) {
                    const int row = 3 * static_cast<int>(i) + axis;
                    design.at<double>(row, axis) = weight;
                    if (association.armor_number % 2 == 0)
                        design.at<double>(row, 3) = weight * radial[axis];
                    else
                        design.at<double>(row, lateral_column) = weight * radial[axis];
                    targets.at<double>(row, 0) = weight * observation.position_m[axis];
                }
                // 左右两组板的 z 相差一个高度差 只有两组都出现时该列才有解
                if (both_groups && association.armor_number % 2 == 1)
                    design.at<double>(3 * static_cast<int>(i) + 2, height_column) = weight;
            }
            cv::Mat solution;
            if (cv::solve(design, targets, solution, cv::DECOMP_SVD)) {
                const double solved_forward = forward_seen
                    ? solution.at<double>(3, 0) : predicted.radius_forward_m;
                const double solved_lateral = lateral_seen
                    ? solution.at<double>(lateral_column, 0) : predicted.radius_lateral_m;
                const double solved_height = both_groups
                    ? solution.at<double>(height_column, 0) : predicted.height_offset_m;
                // 解算几何量超出物理范围时视为噪声 保留预测值
                if (solved_forward > kMinRadiusM && solved_forward < kMaxRadiusM &&
                    solved_lateral > kMinRadiusM && solved_lateral < kMaxRadiusM &&
                    std::abs(solved_height) < kMaxHeightOffsetM) {
                    const double radius_gain = std::clamp(radius_smoothing, 0.0, 1.0);
                    if (forward_seen)
                        result.radius_forward_m +=
                            radius_gain * (solved_forward - result.radius_forward_m);
                    if (lateral_seen)
                        result.radius_lateral_m +=
                            radius_gain * (solved_lateral - result.radius_lateral_m);
                    if (both_groups)
                        result.height_offset_m +=
                            radius_gain * (solved_height - result.height_offset_m);
                }
            }
        }

        cv::Vec3d center_innovation{0, 0, 0};
        if (!position_associations.empty()) {
            std::vector<std::pair<cv::Vec3d, double>> center_measurements;
            center_measurements.reserve(position_associations.size());
            for (const auto &association : position_associations) {
                const auto &observation = observations[association.observation_index];
                const cv::Vec3d center = observation.position_m -
                    updated_rotation * local_armor_position(result, association.armor_number);
                center_measurements.emplace_back(center,
                    observation_weight(association.observation_index));
            }
            const cv::Vec3d measured_center =
                robust_weighted_center(center_measurements, predicted.center_m);
            center_innovation = measured_center - predicted.center_m;
            result.center_m = predicted.center_m + gain * center_innovation;
        }

        // 中心位置被拒绝时仍保留可信的姿态相位更新
        const double weight = std::clamp(velocity_smoothing, 0.0, 1.0);
        if (!position_associations.empty())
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
        double max_velocity_mps, double max_angular_rate_radps,
        double center_innovation_margin_m, VehicleImmUkfConfig imm_config) {
        if (layout.armor_count != 4 || layout.initial_radius_m <= 0)
            throw std::invalid_argument("Vehicle layout must contain four armors and a positive radius");
        if (lost_timeout.count() <= 0 || max_match_distance_m <= 0 ||
            !std::isfinite(center_innovation_margin_m) || center_innovation_margin_m < 0)
            throw std::invalid_argument("Vehicle track thresholds must be positive");

        const std::string label = selected ? selected->last_armor.detection.label :
                                             (previous ? previous->label : std::string{});
        const std::string color = selected ? selected->last_armor.detection.color :
                                             (previous ? previous->color : std::string{});
        imm_config.max_velocity_mps = max_velocity_mps;
        imm_config.max_angular_rate_radps = max_angular_rate_radps;

        // 换板后单板轨迹 id 会变化 只要类别一致就继续沿用整车状态
        const bool same_vehicle = previous && previous->label == label &&
                                  previous->color == color;
        const auto initialize = [&](const VehicleObservation &observation,
                                    std::uint64_t track_id) {
            VehicleTrack track;
            track.state.armor_count = 4;
            track.state.radius_forward_m = layout.initial_radius_m;
            track.state.radius_lateral_m = layout.initial_radius_m;
            const cv::Vec3d attitude = vehicle_body_attitude(observation, 0);
            track.state.yaw_rad = attitude[0];
            track.state.pitch_rad = attitude[1];
            track.state.roll_rad = attitude[2];
            // 首次观测板定义为 0 号板 整车 yaw 以该板朝向为零点
            track.state.center_m = observation.position_m -
                body_rotation(track.state) *
                    cv::Vec3d(layout.initial_radius_m, 0, 0);
            track.state.sampled_at = sampled_at;
            track.selected_track_id = track_id;
            track.armor_number = 0;
            track.label = label;
            track.color = color;
            track.last_observed_at = sampled_at;
            track.observed = true;
            track.filter.initialize(track.state, imm_config);
            return track;
        };

        if (!previous || !same_vehicle) {
            if (selected && selected->observed)
                return initialize(vehicle_observation(selected->last_armor, transform),
                                  selected->track_id);
            return std::nullopt;
        }

        VehicleImmUkf filter = previous->filter;
        if (!filter.initialized())
            filter.initialize(previous->state, imm_config);
        else
            filter.set_config(imm_config);
        filter.predict_to(sampled_at);
        const VehicleState predicted = filter.estimate();
        const double elapsed = std::chrono::duration<double>(
            sampled_at - previous->state.sampled_at).count();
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
                                         std::max(predicted.radius_forward_m,
                                                  predicted.radius_lateral_m);
                if (cv::norm(nearest->position_m - selected_observation->position_m) <= hard_gate) {
                    observations.push_back(*selected_observation);
                    associations.push_back({observations.size() - 1, nearest->number});
                }
            }
        }

        const double observation_gap = std::max(
            0.0, std::chrono::duration<double>(
                     sampled_at - previous->last_observed_at).count());
        const double center_innovation_gate =
            max_velocity_mps * observation_gap + center_innovation_margin_m;
        const auto predicted_armors_before_update = generate_vehicle_armors(predicted);
        for (auto &association : associations) {
            const auto &observation = observations[association.observation_index];
            const auto &predicted_armor =
                predicted_armors_before_update[association.armor_number];
            association.center_residual_m = cv::norm(
                center_from_observation(predicted, observation, association.armor_number) -
                predicted.center_m);
            association.yaw_error_rad = std::abs(
                wrap_angle(observation.yaw_rad - predicted_armor.yaw_rad));
            association.normal_error_rad = normal_angle(
                observation.normal_reference,
                predicted_armor.rotation_reference_armor * cv::Vec3d(1, 0, 0));
            association.center_update_accepted =
                std::isfinite(association.center_residual_m) &&
                association.center_residual_m <= center_innovation_gate;
        }

        VehicleTrack result = *previous;
        result.selected_track_id = selected ? selected->track_id
                                            : result.selected_track_id;
        result.association_count = associations.size();
        result.center_innovation_gate_m = center_innovation_gate;
        result.center_update_accepted = false;
        if (!associations.empty()) {
            result.associated_armor_number = associations.front().armor_number;
            result.association_center_residual_m = 0;
            result.association_yaw_error_rad = 0;
            result.association_normal_error_rad = 0;
            for (const auto &association : associations) {
                result.association_center_residual_m = std::max(
                    result.association_center_residual_m, association.center_residual_m);
                result.association_yaw_error_rad = std::max(
                    result.association_yaw_error_rad, association.yaw_error_rad);
                result.association_normal_error_rad = std::max(
                    result.association_normal_error_rad, association.normal_error_rad);
                result.center_update_accepted |= association.center_update_accepted;
            }
        } else {
            result.associated_armor_number = 4;
            result.association_center_residual_m = 0;
            result.association_yaw_error_rad = 0;
            result.association_normal_error_rad = 0;
        }
        if (associations.empty()) {
            // 短暂漏检只做预测 超过丢失时间才丢弃整车状态
            result.state = predicted;
            result.filter = filter;
            result.observed = false;
            if (sampled_at - result.last_observed_at >= lost_timeout)
                return std::nullopt;
            return result;
        }

        filter.update(observations, associations);
        result.filter = filter;
        result.state = filter.estimate();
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

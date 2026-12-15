#include "tracker/vehicle_model.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <utility>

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
        const cv::Vec3d position =
            rotation_reference_camera * armor.position_camera_m +
            transform.rotation_reference_imu * transform.position_imu_camera_m;
        const double range_xy = std::hypot(position[0], position[1]);
        const double distance = cv::norm(position);
        return {
            position,
            std::atan2(normal[1], normal[0]),
            normal,
            rotation_reference_armor,
            armor.reprojection_rms_px,
            std::atan2(position[1], position[0]),
            std::atan2(position[2], range_xy),
            distance,
            distance > 1e-6 ? std::abs(normal.dot(position / distance)) : 0.0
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
        constexpr std::size_t kArmorCount = 4;
        constexpr std::size_t kAssignmentCount = 1 << kArmorCount;
        struct Candidate {
            std::size_t observation;
            std::size_t armor;
            double score;
            double center_residual;
            double yaw_error;
            double normal_error;
        };
        struct Assignment {
            double score = std::numeric_limits<double>::infinity();
            std::vector<Candidate> candidates;
        };

        const auto armors = generate_vehicle_armors(state);
        std::vector<std::array<std::optional<Candidate>, kArmorCount>> candidates(
            observations.size());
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
                    const double score =
                        distance + std::max(state.radius_forward_m, state.radius_lateral_m) *
                                       (yaw_error + normal_error) + center_residual;
                    candidates[i][armor.number] = Candidate{
                        i, armor.number, score, center_residual, yaw_error, normal_error};
                }
            }
        }

        // 四块板用位掩码动态规划 先最大化匹配数再比较总代价
        std::array<Assignment, kAssignmentCount> assignments;
        assignments[0].score = 0;
        for (std::size_t observation = 0; observation < observations.size(); ++observation) {
            auto next_assignments = assignments;
            for (std::size_t mask = 0; mask < kAssignmentCount; ++mask) {
                if (!std::isfinite(assignments[mask].score)) continue;
                for (std::size_t armor = 0; armor < kArmorCount; ++armor) {
                    const std::size_t armor_bit = 1 << armor;
                    if ((mask & armor_bit) != 0 || !candidates[observation][armor]) continue;

                    const std::size_t next_mask = mask | armor_bit;
                    const double score = assignments[mask].score +
                                         candidates[observation][armor]->score;
                    if (score < next_assignments[next_mask].score) {
                        next_assignments[next_mask] = assignments[mask];
                        next_assignments[next_mask].score = score;
                        next_assignments[next_mask].candidates.push_back(
                            *candidates[observation][armor]);
                    }
                }
            }
            assignments = std::move(next_assignments);
        }

        Assignment best;
        std::size_t best_match_count = 0;
        for (const auto &assignment : assignments) {
            const std::size_t match_count = assignment.candidates.size();
            if (match_count > best_match_count ||
                (match_count == best_match_count && assignment.score < best.score)) {
                best = assignment;
                best_match_count = match_count;
            }
        }
        std::sort(best.candidates.begin(), best.candidates.end(),
                  [](const auto &left, const auto &right) {
                      if (left.score != right.score) return left.score < right.score;
                      if (left.observation != right.observation)
                          return left.observation < right.observation;
                      return left.armor < right.armor;
                  });

        std::vector<VehicleAssociation> result;
        result.reserve(best.candidates.size());
        for (const auto &candidate : best.candidates) {
            result.push_back({candidate.observation, candidate.armor,
                              candidate.center_residual, candidate.yaw_error,
                              candidate.normal_error});
        }
        return result;
    }

    void VehicleGeometry::reset(double radius_forward_m, double radius_lateral_m,
                                double height_offset_m) {
        constexpr double kPriorSigma = 0.06;
        const double weight = 1.0 / (kPriorSigma * kPriorSigma);
        parameters = {radius_forward_m, radius_lateral_m, height_offset_m};
        information = cv::Matx33d::eye() * weight;
        information_vector = parameters * weight;
        sample_count = 0;
        consecutive_rejects = 0;
    }

    bool accumulate_geometry(const std::vector<VehicleObservation> &observations,
                             const std::vector<VehicleAssociation> &associations,
                             const VehicleState &state,
                             const VehicleImmUkfConfig &config,
                             VehicleGeometry &geometry) {
        constexpr double kForgetting = 0.99;
        constexpr double kMinRadiusM = 0.12, kMaxRadiusM = 0.30, kMaxHeightM = 0.10;
        constexpr int kMaxConsecutiveRejects = 30;
        // 板号到三个几何量的系数 偶数板用前后半径 奇数板用左右半径并带高度差
        const auto coefficients = [](std::size_t number) {
            const double offset = 2.0 * std::numbers::pi *
                                  static_cast<double>(number) / 4.0;
            const cv::Vec3d radial{std::cos(offset), std::sin(offset), 0};
            const cv::Vec3d height{0, 0, 1};
            const bool lateral = number % 2 == 1;
            return std::array<cv::Vec3d, 3>{
                lateral ? cv::Vec3d{0, 0, 0} : radial,
                lateral ? radial : cv::Vec3d{0, 0, 0},
                lateral ? height : cv::Vec3d{0, 0, 0}};
        };

        std::vector<VehicleAssociation> valid;
        std::array<bool, 4> seen{};
        for (const auto &association : associations) {
            if (association.observation_index >= observations.size() ||
                association.armor_number >= 4 || seen[association.armor_number])
                continue;
            seen[association.armor_number] = true;
            valid.push_back(association);
        }
        // 单板没有相对位置约束 保持原估计
        if (valid.size() < 2) return false;

        const cv::Matx33d rotation = body_rotation(state);
        cv::Matx33d information = geometry.information * kForgetting;
        cv::Vec3d information_vector = geometry.information_vector * kForgetting;
        const auto sigma = [&](const VehicleObservation &observation) {
            const double distance = std::max(observation.distance_m, 0.5);
            const double alignment = std::max(observation.alignment, 0.15);
            return std::hypot(
                config.angle_measurement_sigma_rad * distance / alignment,
                config.range_measurement_sigma_ratio * distance * distance);
        };
        for (std::size_t left = 0; left < valid.size(); ++left)
            for (std::size_t right = left + 1; right < valid.size(); ++right) {
                const auto &first = observations[valid[left].observation_index];
                const auto &second = observations[valid[right].observation_index];
                const auto first_coefficients = coefficients(valid[left].armor_number);
                const auto second_coefficients = coefficients(valid[right].armor_number);
                cv::Matx33d matrix;
                for (int column = 0; column < 3; ++column)
                    for (int row = 0; row < 3; ++row)
                        matrix(row, column) = second_coefficients[column][row] -
                                              first_coefficients[column][row];
                const cv::Vec3d value = rotation.t() * (second.position_m - first.position_m);
                const double variance = sigma(first) * sigma(first) +
                                        sigma(second) * sigma(second);
                information += matrix.t() * matrix / variance;
                information_vector += matrix.t() * value / variance;
            }

        const cv::Vec3d solution = information.inv(cv::DECOMP_SVD) * information_vector;
        const bool finite = std::isfinite(solution[0]) && std::isfinite(solution[1]) &&
                            std::isfinite(solution[2]);
        const bool physical = finite &&
                              solution[0] > kMinRadiusM && solution[0] < kMaxRadiusM &&
                              solution[1] > kMinRadiusM && solution[1] < kMaxRadiusM &&
                              std::abs(solution[2]) < kMaxHeightM;
        if (!physical) {
            // 标签或姿态异常时方程会把几何拖出物理范围 丢弃本帧
            if (++geometry.consecutive_rejects > kMaxConsecutiveRejects)
                geometry.reset(config.radius_forward_m, config.radius_lateral_m,
                               config.height_offset_m);
            return false;
        }
        geometry.parameters = solution;
        geometry.information = information;
        geometry.information_vector = information_vector;
        ++geometry.sample_count;
        geometry.consecutive_rejects = 0;
        return true;
    }

    std::optional<VehicleTrack> track_vehicle(
        const std::optional<VehicleTrack> &previous,
        const std::optional<TrackedTarget> &selected,
        const std::vector<ArmorPose> &armors, const TrackerFrameTransform &transform,
        VehicleLayout layout, TrackerClock::time_point sampled_at,
        double max_match_distance_m, std::chrono::milliseconds lost_timeout,
        double max_velocity_mps, double max_angular_rate_radps,
        VehicleImmUkfConfig imm_config) {
        if (layout.armor_count != 4)
            throw std::invalid_argument("Vehicle layout must contain four armors");
        if (lost_timeout.count() <= 0 || max_match_distance_m <= 0)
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
            track.state.radius_forward_m = imm_config.radius_forward_m;
            track.state.radius_lateral_m = imm_config.radius_lateral_m;
            track.state.height_offset_m = imm_config.height_offset_m;
            const cv::Vec3d attitude = vehicle_body_attitude(observation, 0);
            track.state.yaw_rad = attitude[0];
            track.state.pitch_rad = attitude[1];
            track.state.roll_rad = attitude[2];
            // 首次观测板定义为 0 号板 整车 yaw 以该板朝向为零点
            // 非等半径或高度差目标需保证首板属于标定前后组
            track.state.center_m = observation.position_m -
                body_rotation(track.state) *
                    cv::Vec3d(imm_config.radius_forward_m, 0, 0);
            track.state.sampled_at = sampled_at;
            track.selected_track_id = track_id;
            track.armor_number = 0;
            track.label = label;
            track.color = color;
            track.last_observed_at = sampled_at;
            track.observed = true;
            track.filter.initialize(track.state, imm_config);
            // 新目标从配置先验开始学习几何
            track.geometry.reset(imm_config.radius_forward_m,
                                 imm_config.radius_lateral_m,
                                 imm_config.height_offset_m);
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
        }

        VehicleTrack result = *previous;
        result.selected_track_id = selected ? selected->track_id
                                            : result.selected_track_id;
        result.association_count = associations.size();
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

        // 几何按目标在线估计 只用关联板之间的相对位置 与运动状态解耦
        // 估计有更新时同步到滤波器 半径变化对四块板对称 只有高度差会移动质心
        if (accumulate_geometry(observations, associations, predicted, imm_config,
                                result.geometry))
            filter.set_geometry(result.geometry.parameters[0],
                                result.geometry.parameters[1],
                                result.geometry.parameters[2]);
        filter.update(observations, associations);
        if (filter.diverged()) return std::nullopt;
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

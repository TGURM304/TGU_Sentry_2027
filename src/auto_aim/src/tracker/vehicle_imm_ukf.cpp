#include "tracker/vehicle_model.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>

#include <opencv2/core.hpp>

namespace auto_aim {
    namespace {
        constexpr std::size_t kCenterX = 0;
        constexpr std::size_t kVelocityX = 3;
        constexpr std::size_t kAccelerationX = 6;
        constexpr std::size_t kYaw = 9;
        constexpr std::size_t kYawRate = 10;
        constexpr std::size_t kPitch = 11;
        constexpr std::size_t kRoll = 12;
        // 底盘俯仰侧倾的物理上限 用于限制单帧姿态异常造成的整车轮廓倾斜
        constexpr double kMaxChassisTiltRad = 30.0 * std::numbers::pi / 180.0;
        constexpr double kAlpha = 0.7;
        constexpr double kBeta = 2.0;
        constexpr double kKappa = 0.0;

        using Filter = VehicleImmUkf;
        using StateVector = Filter::StateVector;
        using StateMatrix = Filter::StateMatrix;
        using MeasurementVector = cv::Vec<double, 6>;
        using MeasurementMatrix = cv::Matx<double, 6, 6>;
        using CrossCovariance = cv::Matx<double, Filter::kStateDimension, 6>;
        using SigmaPoints = std::array<StateVector, 2 * Filter::kStateDimension + 1>;
        using MeasurementSigmaPoints =
            std::array<MeasurementVector, 2 * Filter::kStateDimension + 1>;

        double wrap_angle(double angle) {
            return std::remainder(angle, 2.0 * std::numbers::pi);
        }

        double state_weight(std::size_t index, bool covariance_weight) {
            const double dimension = static_cast<double>(Filter::kStateDimension);
            const double scale = kAlpha * kAlpha * (dimension + kKappa);
            if (index == 0) {
                const double base = (scale - dimension) / scale;
                return covariance_weight ? base + 1.0 - kAlpha * kAlpha + kBeta : base;
            }
            return 1.0 / (2.0 * scale);
        }

        void validate_config(const VehicleImmUkfConfig &config) {
            if (!std::isfinite(config.mode_transition_probability) ||
                config.mode_transition_probability < 0 ||
                config.mode_transition_probability >= 1 ||
                !std::isfinite(config.translational_acceleration_noise_mps2) ||
                config.translational_acceleration_noise_mps2 <= 0 ||
                !std::isfinite(config.angular_acceleration_noise_radps2) ||
                config.angular_acceleration_noise_radps2 <= 0 ||
                !std::isfinite(config.angle_measurement_sigma_rad) ||
                config.angle_measurement_sigma_rad <= 0 ||
                !std::isfinite(config.range_measurement_sigma_ratio) ||
                config.range_measurement_sigma_ratio <= 0 ||
                !std::isfinite(config.attitude_measurement_sigma_rad) ||
                config.attitude_measurement_sigma_rad <= 0 ||
                !std::isfinite(config.attitude_random_walk_radps) ||
                config.attitude_random_walk_radps <= 0 ||
                !std::isfinite(config.radius_forward_m) ||
                config.radius_forward_m <= 0 ||
                !std::isfinite(config.radius_lateral_m) ||
                config.radius_lateral_m <= 0 ||
                !std::isfinite(config.height_offset_m) ||
                config.nis_window <= 0 ||
                !std::isfinite(config.nis_failure_rate) ||
                config.nis_failure_rate <= 0 || config.nis_failure_rate > 1 ||
                !std::isfinite(config.max_velocity_mps) ||
                config.max_velocity_mps <= 0 ||
                !std::isfinite(config.max_angular_rate_radps) ||
                config.max_angular_rate_radps <= 0)
                throw std::invalid_argument("Invalid vehicle IMM-UKF configuration");
        }

        StateVector state_vector(const VehicleState &state) {
            StateVector result{};
            for (int axis = 0; axis < 3; ++axis) {
                result[axis] = state.center_m[axis];
                result[kVelocityX + axis] = state.velocity_mps[axis];
                result[kAccelerationX + axis] = 0;
            }
            result[kYaw] = state.yaw_rad;
            result[kYawRate] = state.yaw_rate_radps;
            result[kPitch] = state.pitch_rad;
            result[kRoll] = state.roll_rad;
            return result;
        }

        VehicleState vehicle_state(const StateVector &vector,
                                   TrackerClock::time_point sampled_at,
                                   const VehicleImmUkfConfig &config) {
            VehicleState result;
            for (int axis = 0; axis < 3; ++axis) {
                result.center_m[axis] = vector[axis];
                result.velocity_mps[axis] = vector[kVelocityX + axis];
            }
            result.yaw_rad = vector[kYaw];
            result.yaw_rate_radps = vector[kYawRate];
            result.pitch_rad = vector[kPitch];
            result.roll_rad = vector[kRoll];
            result.radius_forward_m = config.radius_forward_m;
            result.radius_lateral_m = config.radius_lateral_m;
            result.height_offset_m = config.height_offset_m;
            result.sampled_at = sampled_at;
            return result;
        }

        StateMatrix covariance_from_diagonal(const StateVector &variance) {
            StateMatrix result = StateMatrix::zeros();
            for (int index = 0; index < static_cast<int>(Filter::kStateDimension); ++index)
                result(index, index) = variance[index];
            return result;
        }

        bool translation_uses_acceleration(std::size_t mode) {
            return mode == 1;
        }

        StateVector transition_state(const StateVector &input, double elapsed_s,
                                     std::size_t mode) {
            StateVector result = input;
            const bool translation_acceleration = translation_uses_acceleration(mode);
            for (int axis = 0; axis < 3; ++axis) {
                const std::size_t position = kCenterX + axis;
                const std::size_t velocity = kVelocityX + axis;
                const std::size_t acceleration = kAccelerationX + axis;
                result[position] += input[velocity] * elapsed_s;
                if (translation_acceleration) {
                    result[position] += 0.5 * input[acceleration] *
                                        elapsed_s * elapsed_s;
                    result[velocity] += input[acceleration] * elapsed_s;
                } else {
                    result[acceleration] = 0;
                }
            }

            result[kYaw] += input[kYawRate] * elapsed_s;
            return result;
        }

        StateMatrix process_noise(double elapsed_s, std::size_t mode,
                                  const VehicleImmUkfConfig &config) {
            StateMatrix result = StateMatrix::zeros();
            const double translation_noise =
                config.translational_acceleration_noise_mps2;
            const double angular_noise = config.angular_acceleration_noise_radps2;
            const double dt2 = elapsed_s * elapsed_s;
            const double dt3 = dt2 * elapsed_s;
            const double dt4 = dt2 * dt2;
            const double dt5 = dt4 * elapsed_s;
            const double dt6 = dt3 * dt3;
            for (int axis = 0; axis < 3; ++axis) {
                const int position = static_cast<int>(kCenterX) + axis;
                const int velocity = static_cast<int>(kVelocityX) + axis;
                const int acceleration = static_cast<int>(kAccelerationX) + axis;
                if (translation_uses_acceleration(mode)) {
                    const double variance = translation_noise * translation_noise;
                    result(position, position) = variance * dt6 / 36.0;
                    result(position, velocity) = result(velocity, position) =
                        variance * dt5 / 12.0;
                    result(position, acceleration) = result(acceleration, position) =
                        variance * dt4 / 6.0;
                    result(velocity, velocity) = variance * dt4 / 4.0;
                    result(velocity, acceleration) = result(acceleration, velocity) =
                        variance * dt3 / 2.0;
                    result(acceleration, acceleration) = variance * dt2;
                } else {
                    const double variance = translation_noise * translation_noise;
                    result(position, position) = variance * dt4 / 4.0;
                    result(position, velocity) = result(velocity, position) =
                        variance * dt3 / 2.0;
                    result(velocity, velocity) = variance * dt2;
                    result(acceleration, acceleration) = variance * 1e-4;
                }
            }

            const double angular_variance = angular_noise * angular_noise;
            result(kYaw, kYaw) = angular_variance * dt4 / 4.0;
            result(kYaw, kYawRate) = result(kYawRate, kYaw) =
                angular_variance * dt3 / 2.0;
            result(kYawRate, kYawRate) = angular_variance * dt2;

            result(kPitch, kPitch) =
                std::pow(config.attitude_random_walk_radps, 2) * elapsed_s;
            result(kRoll, kRoll) =
                std::pow(config.attitude_random_walk_radps, 2) * elapsed_s;
            return result;
        }

        // 各状态分量的方差上限 加速度等弱可观测量长时间不参与观测会持续累积
        StateVector variance_limits(const VehicleImmUkfConfig &config) {
            StateVector limits = StateVector::all(0);
            for (int axis = 0; axis < 3; ++axis) {
                limits[kCenterX + axis] = 100.0;
                limits[kVelocityX + axis] =
                    config.max_velocity_mps * config.max_velocity_mps;
                limits[kAccelerationX + axis] =
                    std::pow(4 * config.translational_acceleration_noise_mps2, 2);
            }
            limits[kYaw] = 10.0;
            limits[kYawRate] =
                config.max_angular_rate_radps * config.max_angular_rate_radps;
            limits[kPitch] = 2.5;
            limits[kRoll] = 2.5;
            return limits;
        }

        StateMatrix stabilize_covariance(StateMatrix covariance,
                                         const VehicleImmUkfConfig &config) {
            constexpr int dimension = static_cast<int>(Filter::kStateDimension);
            const StateVector limits = variance_limits(config);
            for (int row = 0; row < dimension; ++row) {
                for (int column = 0; column < dimension; ++column)
                    if (!std::isfinite(covariance(row, column)))
                        covariance(row, column) = 0;
                for (int column = row + 1; column < dimension; ++column) {
                    const double symmetric =
                        0.5 * (covariance(row, column) + covariance(column, row));
                    covariance(row, column) = symmetric;
                    covariance(column, row) = symmetric;
                }
                covariance(row, row) = std::clamp(
                    covariance(row, row), 1e-10, limits[row]);
            }
            return covariance;
        }

        bool cholesky(const StateMatrix &matrix, StateMatrix &lower) {
            lower = StateMatrix::zeros();
            for (int row = 0; row < static_cast<int>(Filter::kStateDimension); ++row) {
                for (int column = 0; column <= row; ++column) {
                    double value = matrix(row, column);
                    if (row == column) value += 1e-9;
                    for (int inner = 0; inner < column; ++inner)
                        value -= lower(row, inner) * lower(column, inner);
                    if (row == column) {
                        if (value <= 0 || !std::isfinite(value)) return false;
                        lower(row, column) = std::sqrt(value);
                    } else {
                        if (lower(column, column) <= 0) return false;
                        lower(row, column) = value / lower(column, column);
                    }
                }
            }
            return true;
        }

        // 分解失败时逐级加抖动 仍失败则退化为对角近似 滤波不因单帧数值问题中断
        bool cholesky_with_repair(const StateMatrix &matrix, StateMatrix &lower) {
            constexpr int dimension = static_cast<int>(Filter::kStateDimension);
            if (cholesky(matrix, lower)) return true;
            double scale = 0;
            for (int index = 0; index < dimension; ++index)
                scale = std::max(scale, matrix(index, index));
            double jitter = std::max(1e-8, scale * 1e-6);
            for (int attempt = 0; attempt < 5; ++attempt, jitter *= 10) {
                StateMatrix repaired = matrix;
                for (int index = 0; index < dimension; ++index)
                    repaired(index, index) += jitter;
                if (cholesky(repaired, lower)) return true;
            }
            lower = StateMatrix::zeros();
            for (int index = 0; index < dimension; ++index)
                lower(index, index) = std::sqrt(std::max(matrix(index, index), 1e-9));
            return false;
        }

        SigmaPoints make_sigma_points(const StateVector &mean,
                                      const StateMatrix &covariance) {
            constexpr int dimension = static_cast<int>(Filter::kStateDimension);
            const double scale = kAlpha * kAlpha *
                                 (static_cast<double>(dimension) + kKappa);
            StateMatrix lower;
            cholesky_with_repair(covariance, lower);

            SigmaPoints result{};
            result[0] = mean;
            const double spread = std::sqrt(scale);
            for (int column = 0; column < dimension; ++column) {
                StateVector offset{};
                for (int row = 0; row < dimension; ++row)
                    offset[row] = spread * lower(row, column);
                result[1 + column] = mean + offset;
                result[1 + dimension + column] = mean - offset;
            }
            return result;
        }

        StateVector weighted_state_mean(const SigmaPoints &points) {
            StateVector mean = StateVector::all(0);
            for (std::size_t index = 0; index < points.size(); ++index)
                mean += state_weight(index, false) * points[index];
            double sine = 0;
            double cosine = 0;
            for (std::size_t index = 0; index < points.size(); ++index) {
                const double weight = state_weight(index, false);
                sine += weight * std::sin(points[index][kYaw]);
                cosine += weight * std::cos(points[index][kYaw]);
            }
            mean[kYaw] = std::atan2(sine, cosine);
            return mean;
        }

        StateMatrix weighted_state_covariance(const SigmaPoints &points,
                                              const StateVector &mean,
                                              const VehicleImmUkfConfig &config) {
            StateMatrix covariance = StateMatrix::zeros();
            for (std::size_t index = 0; index < points.size(); ++index) {
                StateVector difference = points[index] - mean;
                difference[kYaw] = wrap_angle(difference[kYaw]);
                covariance += state_weight(index, true) * difference * difference.t();
            }
            return stabilize_covariance(covariance, config);
        }

        StateVector mix_means(const std::array<StateVector, Filter::kModeCount> &means,
                              const std::array<double, Filter::kModeCount> &weights) {
            StateVector result = StateVector::all(0);
            for (std::size_t mode = 0; mode < Filter::kModeCount; ++mode) {
                StateVector aligned = means[mode];
                aligned[kYaw] = means[0][kYaw] +
                                wrap_angle(aligned[kYaw] - means[0][kYaw]);
                result += weights[mode] * aligned;
            }
            result[kYaw] = means[0][kYaw] +
                           wrap_angle(result[kYaw] - means[0][kYaw]);
            return result;
        }

        MeasurementVector predict_measurement(const StateVector &vector,
                                               TrackerClock::time_point sampled_at,
                                               std::size_t armor_number,
                                               const VehicleImmUkfConfig &config) {
            const VehicleState state = vehicle_state(vector, sampled_at, config);
            const VehicleArmor armor = generate_vehicle_armor(state, armor_number);
            const cv::Vec3d &position = armor.position_m;
            return {std::atan2(position[1], position[0]),
                    std::atan2(position[2], std::hypot(position[0], position[1])),
                    cv::norm(position), state.yaw_rad, state.pitch_rad, state.roll_rad};
        }

        double observation_scale(const VehicleObservation &observation) {
            return std::clamp(observation.reprojection_rms_px / 1.5, 0.5, 3.0);
        }

        MeasurementVector observed_measurement(const VehicleObservation &observation,
                                              std::size_t armor_number) {
            const cv::Vec3d attitude = vehicle_body_attitude(observation, armor_number);
            return {observation.bearing_yaw_rad, observation.bearing_pitch_rad,
                    observation.distance_m, attitude[0], attitude[1], attitude[2]};
        }

        void constrain_mode(Filter::StateVector &mean,
                            const VehicleImmUkfConfig &config) {
            const cv::Vec3d velocity(mean[kVelocityX], mean[kVelocityX + 1],
                                     mean[kVelocityX + 2]);
            const double speed = cv::norm(velocity);
            if (speed > config.max_velocity_mps && speed > 0) {
                const cv::Vec3d limited = velocity * (config.max_velocity_mps / speed);
                for (int axis = 0; axis < 3; ++axis)
                    mean[kVelocityX + axis] = limited[axis];
            }
            mean[kYawRate] = std::clamp(mean[kYawRate],
                -config.max_angular_rate_radps, config.max_angular_rate_radps);
            mean[kYaw] = std::remainder(mean[kYaw], 2.0 * std::numbers::pi);
            // 底盘倾角不可能超过该值 单帧侧视姿态异常时限制整车轮廓倾斜
            mean[kPitch] = std::clamp(mean[kPitch], -kMaxChassisTiltRad, kMaxChassisTiltRad);
            mean[kRoll] = std::clamp(mean[kRoll], -kMaxChassisTiltRad, kMaxChassisTiltRad);
        }

        double measurement_update(Filter::StateVector &mean,
                                  Filter::StateMatrix &covariance,
                                  const VehicleObservation &observation,
                                  const VehicleAssociation &association,
                                  TrackerClock::time_point sampled_at,
                                  const VehicleImmUkfConfig &config,
                                  bool update_acceleration,
                                  double &position_nis,
                                  double &condition_number) {
            const SigmaPoints state_points = make_sigma_points(mean, covariance);
            MeasurementSigmaPoints measurement_points{};
            for (std::size_t index = 0; index < state_points.size(); ++index)
                measurement_points[index] = predict_measurement(
                    state_points[index], sampled_at, association.armor_number, config);

            MeasurementVector measurement_mean{};
            for (std::size_t index = 0; index < measurement_points.size(); ++index) {
                const double weight = state_weight(index, false);
                for (int component = 0; component < 6; ++component)
                    if (component != 0 && component != 3)
                        measurement_mean[component] +=
                            weight * measurement_points[index][component];
            }
            // 方位角与车身 yaw 都跨越正负 pi 均值与残差必须使用同一角度空间
            for (const int component : {0, 3}) {
                double sine = 0;
                double cosine = 0;
                for (std::size_t index = 0; index < measurement_points.size(); ++index) {
                    const double weight = state_weight(index, false);
                    sine += weight * std::sin(measurement_points[index][component]);
                    cosine += weight * std::cos(measurement_points[index][component]);
                }
                measurement_mean[component] = std::atan2(sine, cosine);
            }

            MeasurementVector innovation =
                observed_measurement(observation, association.armor_number) -
                measurement_mean;
            innovation[0] = wrap_angle(innovation[0]);
            for (int component = 3; component < 6; ++component)
                innovation[component] = wrap_angle(innovation[component]);

            MeasurementMatrix innovation_covariance = MeasurementMatrix::zeros();
            CrossCovariance cross_covariance = CrossCovariance::zeros();
            for (std::size_t index = 0; index < state_points.size(); ++index) {
                StateVector state_difference = state_points[index] - mean;
                state_difference[kYaw] = wrap_angle(state_difference[kYaw]);
                MeasurementVector measurement_difference =
                    measurement_points[index] - measurement_mean;
                measurement_difference[0] = wrap_angle(measurement_difference[0]);
                for (int component = 3; component < 6; ++component)
                    measurement_difference[component] =
                        wrap_angle(measurement_difference[component]);
                const double weight = state_weight(index, true);
                innovation_covariance += weight * measurement_difference *
                                         measurement_difference.t();
                cross_covariance += weight * state_difference *
                                   measurement_difference.t();
            }

            const double scale = observation_scale(observation);
            const double distance = std::max(observation.distance_m, 0.5);
            const double alignment = std::max(observation.alignment, 0.15);
            const double angle_variance =
                std::pow(config.angle_measurement_sigma_rad * scale / alignment, 2);
            const double range_variance =
                std::pow(config.range_measurement_sigma_ratio *
                         distance * distance * scale, 2);
            const double attitude_variance =
                std::pow(config.attitude_measurement_sigma_rad * scale / alignment, 2);
            for (int component = 0; component < 6; ++component)
                innovation_covariance(component, component) +=
                    component < 2 ? angle_variance :
                    component == 2 ? range_variance : attitude_variance;
            for (int row = 0; row < 6; ++row)
                for (int column = row + 1; column < 6; ++column) {
                    const double symmetric =
                        0.5 * (innovation_covariance(row, column) +
                               innovation_covariance(column, row));
                    innovation_covariance(row, column) = symmetric;
                    innovation_covariance(column, row) = symmetric;
                }
            for (int index = 0; index < 6; ++index)
                innovation_covariance(index, index) =
                    std::max(innovation_covariance(index, index), 1e-9);

            cv::Mat singular_values;
            cv::SVD::compute(cv::Mat(innovation_covariance), singular_values);
            const double smallest = singular_values.at<double>(5);
            condition_number = smallest > 0
                ? singular_values.at<double>(0) / smallest
                : std::numeric_limits<double>::infinity();

            const MeasurementMatrix inverse =
                innovation_covariance.inv(cv::DECOMP_SVD);
            const double determinant = std::max(
                cv::determinant(cv::Mat(innovation_covariance)), 1e-18);
            double mahalanobis = innovation.dot(inverse * innovation);
            mahalanobis = std::clamp(mahalanobis, 0.0, 1e6);

            const cv::Matx33d position_covariance(
                innovation_covariance(0, 0), innovation_covariance(0, 1),
                innovation_covariance(0, 2), innovation_covariance(1, 0),
                innovation_covariance(1, 1), innovation_covariance(1, 2),
                innovation_covariance(2, 0), innovation_covariance(2, 1),
                innovation_covariance(2, 2));
            const cv::Vec3d position_innovation(
                innovation[0], innovation[1], innovation[2]);
            position_nis = position_innovation.dot(
                position_covariance.inv(cv::DECOMP_SVD) * position_innovation);
            position_nis = std::clamp(position_nis, 0.0, 1e6);

            CrossCovariance gain = cross_covariance * inverse;
            if (!update_acceleration) {
                for (int row = static_cast<int>(kAccelerationX);
                     row < static_cast<int>(kYaw); ++row)
                    for (int column = 0; column < 6; ++column)
                        gain(row, column) = 0;
            }

            mean += gain * innovation;
            constrain_mode(mean, config);
            covariance = stabilize_covariance(
                covariance - gain * cross_covariance.t() -
                cross_covariance * gain.t() +
                gain * innovation_covariance * gain.t(), config);
            return -0.5 * (mahalanobis +
                           std::log(determinant) +
                           6.0 * std::log(2.0 * std::numbers::pi));
        }
    } // namespace

    void VehicleImmUkf::initialize(const VehicleState &state,
                                  const VehicleImmUkfConfig &config) {
        validate_config(config);
        config_ = config;
        sampled_at_ = state.sampled_at;
        recent_nis_failures_.clear();
        last_nis_ = 0;
        last_innovation_condition_number_ = 0;
        const StateVector initial_mean = state_vector(state);
        StateVector variance = StateVector::all(0);
        variance[0] = variance[1] = variance[2] = 0.04 * 0.04;
        variance[3] = variance[4] = variance[5] = 1.5 * 1.5;
        variance[6] = variance[7] = variance[8] = 6.0 * 6.0;
        variance[kYaw] = 0.15 * 0.15;
        variance[kYawRate] = 4.0 * 4.0;
        variance[kPitch] = variance[kRoll] = 0.12 * 0.12;
        const StateMatrix initial_covariance = covariance_from_diagonal(variance);
        for (auto &mode : modes_) {
            mode.mean = initial_mean;
            mode.covariance = initial_covariance;
            mode.probability = 1.0 / static_cast<double>(kModeCount);
        }
        initialized_ = true;
    }

    double VehicleImmUkf::last_nis() const {
        return last_nis_;
    }

    double VehicleImmUkf::last_innovation_condition_number() const {
        return last_innovation_condition_number_;
    }

    double VehicleImmUkf::nis_failure_rate() const {
        if (recent_nis_failures_.empty()) return 0;
        const auto failures = std::count(recent_nis_failures_.begin(),
                                         recent_nis_failures_.end(), true);
        return static_cast<double>(failures) /
               static_cast<double>(recent_nis_failures_.size());
    }

    bool VehicleImmUkf::diverged() const {
        return recent_nis_failures_.size() >= static_cast<std::size_t>(config_.nis_window) &&
               nis_failure_rate() > config_.nis_failure_rate;
    }

    void VehicleImmUkf::set_config(const VehicleImmUkfConfig &config) {
        validate_config(config);
        // 几何属于目标 配置只提供先验 已学习的几何不随参数刷新重置
        VehicleImmUkfConfig merged = config;
        merged.radius_forward_m = config_.radius_forward_m;
        merged.radius_lateral_m = config_.radius_lateral_m;
        merged.height_offset_m = config_.height_offset_m;
        config_ = merged;
    }

    void VehicleImmUkf::set_geometry(double radius_forward_m,
                                     double radius_lateral_m,
                                     double height_offset_m) {
        if (!initialized_) {
            config_.radius_forward_m = radius_forward_m;
            config_.radius_lateral_m = radius_lateral_m;
            config_.height_offset_m = height_offset_m;
            return;
        }
        // 四块板均匀分布 半径变化两两抵消 只有高度差会移动板组质心
        // 中心反向补偿后各板预测位置不变 避免几何修正把整车轮廓拽跳
        VehicleState before = estimate();
        VehicleState after = before;
        after.radius_forward_m = radius_forward_m;
        after.radius_lateral_m = radius_lateral_m;
        after.height_offset_m = height_offset_m;
        cv::Vec3d shift{0, 0, 0};
        for (std::size_t number = 0; number < 4; ++number)
            shift += generate_vehicle_armor(after, number).position_m -
                     generate_vehicle_armor(before, number).position_m;
        shift *= 0.25;
        config_.radius_forward_m = radius_forward_m;
        config_.radius_lateral_m = radius_lateral_m;
        config_.height_offset_m = height_offset_m;
        for (auto &mode : modes_)
            for (int axis = 0; axis < 3; ++axis)
                mode.mean[static_cast<int>(kCenterX) + axis] -= shift[axis];
    }

    bool VehicleImmUkf::initialized() const {
        return initialized_;
    }

    void VehicleImmUkf::predict_to(TrackerClock::time_point sampled_at) {
        if (!initialized_) return;
        const double elapsed = std::chrono::duration<double>(
            sampled_at - sampled_at_).count();
        if (elapsed <= 0) return;

        const double switch_probability = config_.mode_transition_probability;
        const double stay_probability = 1.0 - switch_probability;
        const double other_probability = switch_probability /
                                        static_cast<double>(kModeCount - 1);
        std::array<std::array<double, kModeCount>, kModeCount> transition{};
        for (std::size_t from = 0; from < kModeCount; ++from)
            for (std::size_t to = 0; to < kModeCount; ++to)
                transition[from][to] = from == to ? stay_probability : other_probability;

        std::array<double, kModeCount> predicted_probabilities{};
        std::array<StateVector, kModeCount> mixed_means{};
        std::array<StateMatrix, kModeCount> mixed_covariances{};
        for (std::size_t destination = 0; destination < kModeCount; ++destination) {
            double normalization = 0;
            std::array<double, kModeCount> mixing_weights{};
            for (std::size_t source = 0; source < kModeCount; ++source) {
                const double weight = modes_[source].probability *
                                      transition[source][destination];
                mixing_weights[source] = weight;
                normalization += weight;
            }
            predicted_probabilities[destination] = normalization;
            if (normalization <= 1e-15) {
                mixing_weights.fill(1.0 / static_cast<double>(kModeCount));
            } else {
                for (double &weight : mixing_weights) weight /= normalization;
            }

            std::array<StateVector, kModeCount> source_means{};
            for (std::size_t source = 0; source < kModeCount; ++source)
                source_means[source] = modes_[source].mean;
            mixed_means[destination] = mix_means(source_means, mixing_weights);
            StateMatrix covariance = StateMatrix::zeros();
            for (std::size_t source = 0; source < kModeCount; ++source) {
                StateVector difference =
                    modes_[source].mean - mixed_means[destination];
                difference[kYaw] = wrap_angle(difference[kYaw]);
                covariance += mixing_weights[source] *
                    (modes_[source].covariance + difference * difference.t());
            }
            mixed_covariances[destination] = stabilize_covariance(covariance, config_);
        }

        for (std::size_t mode_index = 0; mode_index < kModeCount; ++mode_index) {
            const SigmaPoints sigma_points =
                make_sigma_points(mixed_means[mode_index],
                                  mixed_covariances[mode_index]);
            SigmaPoints propagated{};
            for (std::size_t index = 0; index < sigma_points.size(); ++index)
                propagated[index] = transition_state(
                    sigma_points[index], elapsed, mode_index);
            modes_[mode_index].mean = weighted_state_mean(propagated);
            modes_[mode_index].covariance = stabilize_covariance(
                weighted_state_covariance(propagated, modes_[mode_index].mean, config_) +
                process_noise(elapsed, mode_index, config_), config_);
            constrain_mode(modes_[mode_index].mean, config_);
            modes_[mode_index].probability = predicted_probabilities[mode_index];
        }
        sampled_at_ = sampled_at;
    }

    void VehicleImmUkf::update(
        const std::vector<VehicleObservation> &observations,
        const std::vector<VehicleAssociation> &associations) {
        last_innovation_condition_number_ = 0;
        if (!initialized_ || associations.empty()) return;

        std::vector<VehicleAssociation> valid_associations;
        std::array<bool, 4> armor_seen{};
        std::vector<bool> observation_seen(observations.size(), false);
        for (const auto &association : associations) {
            if (association.observation_index >= observations.size() ||
                association.armor_number >= 4)
                continue;
            if (armor_seen[association.armor_number] ||
                observation_seen[association.observation_index])
                continue;
            armor_seen[association.armor_number] = true;
            observation_seen[association.observation_index] = true;
            valid_associations.push_back(association);
        }
        if (valid_associations.empty()) return;
        // 单板观测不足以约束位置二阶导 仅屏蔽加速度增益 模式概率照常更新
        constexpr std::size_t kAccelerationUpdateMinArmors = 2;
        const bool update_acceleration =
            valid_associations.size() >= kAccelerationUpdateMinArmors;
        std::array<double, kModeCount> log_probabilities{};
        std::vector<double> association_nis(valid_associations.size(), 0);
        const auto prior_probabilities = modes_;

        for (std::size_t mode = 0; mode < kModeCount; ++mode) {
            double log_likelihood = 0;
            for (std::size_t index = 0; index < valid_associations.size(); ++index) {
                const auto &association = valid_associations[index];
                double position_nis = 0;
                double condition_number = 0;
                log_likelihood += measurement_update(
                    modes_[mode].mean, modes_[mode].covariance,
                    observations[association.observation_index], association,
                    sampled_at_, config_, update_acceleration, position_nis,
                    condition_number);
                last_innovation_condition_number_ =
                    std::max(last_innovation_condition_number_, condition_number);
                association_nis[index] +=
                    prior_probabilities[mode].probability * position_nis;
            }
            log_probabilities[mode] =
                std::log(std::max(modes_[mode].probability, 1e-300)) +
                log_likelihood;
        }

        constexpr double kPositionNisThreshold = 7.815;
        double total_nis = 0;
        std::size_t valid_nis_count = 0;
        bool frame_failed = false;
        for (std::size_t index = 0; index < valid_associations.size(); ++index) {
            const double nis = association_nis[index];
            last_nis_ = nis;
            total_nis += nis;
            ++valid_nis_count;
            frame_failed |= !std::isfinite(nis) || nis > kPositionNisThreshold;
        }
        if (valid_nis_count != 0) {
            last_nis_ = total_nis / static_cast<double>(valid_nis_count);
            recent_nis_failures_.push_back(frame_failed);
            if (recent_nis_failures_.size() > static_cast<std::size_t>(config_.nis_window))
                recent_nis_failures_.pop_front();
        }

        const double maximum_log_probability =
            *std::max_element(log_probabilities.begin(), log_probabilities.end());
        double probability_sum = 0;
        for (std::size_t mode = 0; mode < kModeCount; ++mode) {
            modes_[mode].probability =
                std::exp(log_probabilities[mode] - maximum_log_probability);
            probability_sum += modes_[mode].probability;
        }
        if (probability_sum <= 1e-300) {
            for (auto &mode : modes_)
                mode.probability = 1.0 / static_cast<double>(kModeCount);
        } else {
            for (auto &mode : modes_) mode.probability /= probability_sum;
        }
    }

    VehicleState VehicleImmUkf::estimate() const {
        if (!initialized_) return {};
        std::array<StateVector, kModeCount> means{};
        std::array<double, kModeCount> probabilities{};
        for (std::size_t mode = 0; mode < kModeCount; ++mode) {
            means[mode] = modes_[mode].mean;
            probabilities[mode] = modes_[mode].probability;
        }
        return vehicle_state(mix_means(means, probabilities), sampled_at_, config_);
    }

    cv::Vec3d VehicleImmUkf::acceleration_mps2() const {
        cv::Vec3d result{};
        if (!initialized_) return result;
        for (const auto &mode : modes_)
            for (int axis = 0; axis < 3; ++axis)
                result[axis] += mode.probability * mode.mean[kAccelerationX + axis];
        return result;
    }

    VehicleState VehicleImmUkf::predict(
        TrackerClock::time_point sampled_at) const {
        VehicleImmUkf predicted = *this;
        predicted.predict_to(sampled_at);
        return predicted.estimate();
    }

    std::optional<cv::Matx33d> VehicleImmUkf::predict_armor_covariance(
        TrackerClock::time_point sampled_at, std::size_t armor_number) const {
        if (!initialized_ || armor_number >= 4 || sampled_at < sampled_at_)
            return std::nullopt;
        VehicleImmUkf predicted = *this;
        predicted.predict_to(sampled_at);
        std::array<StateVector, kModeCount> means{};
        std::array<double, kModeCount> probabilities{};
        for (std::size_t mode = 0; mode < kModeCount; ++mode) {
            means[mode] = predicted.modes_[mode].mean;
            probabilities[mode] = predicted.modes_[mode].probability;
        }
        const StateVector mean = mix_means(means, probabilities);
        StateMatrix covariance = StateMatrix::zeros();
        // 全概率协方差同时保留各模式内部误差和模式均值分歧
        for (std::size_t mode = 0; mode < kModeCount; ++mode) {
            StateVector difference = means[mode] - mean;
            difference[kYaw] = wrap_angle(difference[kYaw]);
            covariance += probabilities[mode] *
                (predicted.modes_[mode].covariance + difference * difference.t());
        }
        if (!cv::checkRange(cv::Mat(mean)) || !cv::checkRange(cv::Mat(covariance)))
            return std::nullopt;

        cv::Matx<double, 3, kStateDimension> jacobian =
            cv::Matx<double, 3, kStateDimension>::zeros();
        for (int axis = 0; axis < 3; ++axis) jacobian(axis, axis) = 1;
        // 复用整车几何计算姿态导数 避免半径 高度差和底盘倾角的公式出现分叉
        constexpr double kAngleStepRad = 1e-5;
        for (const std::size_t angle : {kYaw, kPitch, kRoll}) {
            StateVector plus = mean, minus = mean;
            plus[angle] += kAngleStepRad;
            minus[angle] -= kAngleStepRad;
            const auto upper = generate_vehicle_armor(
                vehicle_state(plus, sampled_at, config_), armor_number);
            const auto lower = generate_vehicle_armor(
                vehicle_state(minus, sampled_at, config_), armor_number);
            const cv::Vec3d derivative =
                (upper.position_m - lower.position_m) / (2 * kAngleStepRad);
            for (int axis = 0; axis < 3; ++axis)
                jacobian(axis, angle) = derivative[axis];
        }
        StateMatrix lower;
        cholesky_with_repair(covariance, lower);
        const auto projected = jacobian * lower;
        const cv::Matx33d result = projected * projected.t();
        if (!cv::checkRange(cv::Mat(result))) return std::nullopt;
        return result;
    }

    std::string vehicle_imm_mode_name(std::size_t mode) {
        return mode % VehicleImmUkf::kModeCount == 0 ? "CV" : "CA";
    }

    std::size_t VehicleImmUkf::dominant_mode() const {
        std::size_t best = 0;
        for (std::size_t mode = 1; mode < kModeCount; ++mode)
            if (modes_[mode].probability > modes_[best].probability) best = mode;
        return best;
    }

    std::array<VehicleImmUkf::ModeProbability, VehicleImmUkf::kModeCount>
    VehicleImmUkf::mode_probabilities() const {
        std::array<ModeProbability, kModeCount> result{};
        for (std::size_t mode = 0; mode < kModeCount; ++mode) {
            result[mode] = {
                translation_uses_acceleration(mode) ? 1.0 : 0.0,
                modes_[mode].probability
            };
        }
        return result;
    }
} // namespace auto_aim

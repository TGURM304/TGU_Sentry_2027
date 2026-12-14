#include "aim/aim_solver.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace auto_aim {
    namespace {
        void check_rotation(const cv::Matx33d &rotation) {
            const auto identity = rotation * rotation.t();
            for (int row = 0; row < 3; ++row)
                for (int column = 0; column < 3; ++column)
                    if (!std::isfinite(rotation(row, column)) ||
                        std::abs(identity(row, column) - (row == column ? 1.0 : 0.0)) > 1e-5)
                        throw std::invalid_argument("Aim extrinsic rotation must be orthonormal");
            if (std::abs(cv::determinant(rotation) - 1.0) > 1e-5)
                throw std::invalid_argument("Aim extrinsic rotation must have determinant +1");
        }

        bool finite(const cv::Vec3d &value) {
            return std::isfinite(value[0]) && std::isfinite(value[1]) &&
                   std::isfinite(value[2]);
        }

        struct FlightSample {
            double height_m;
            double time_s;
        };

        // 在目标水平距离处插值弹丸高度，阻力加速度为 -k |v| v
        std::optional<FlightSample> simulate_flight(double speed_mps, double pitch_rad,
                                                    double distance_m, double gravity_mps2,
                                                    double resistance_per_m) {
            constexpr double step_s = 0.005;
            constexpr int max_steps = 800;
            constexpr double min_horizontal_speed_mps = 0.1;
            double x = 0, z = 0;
            double vx = speed_mps * std::cos(pitch_rad);
            double vz = speed_mps * std::sin(pitch_rad);
            for (int step = 1; step <= max_steps; ++step) {
                const double previous_x = x;
                const double previous_z = z;
                const double speed = std::hypot(vx, vz);
                const double midpoint_vx =
                        vx - resistance_per_m * speed * vx * step_s / 2;
                const double midpoint_vz =
                        vz - (gravity_mps2 + resistance_per_m * speed * vz) * step_s / 2;
                const double midpoint_speed = std::hypot(midpoint_vx, midpoint_vz);
                vx -= resistance_per_m * midpoint_speed * midpoint_vx * step_s;
                vz -= (gravity_mps2 + resistance_per_m * midpoint_speed * midpoint_vz) * step_s;
                if (!std::isfinite(vx) || !std::isfinite(vz) ||
                    vx <= min_horizontal_speed_mps)
                    return std::nullopt;
                x += midpoint_vx * step_s;
                z += midpoint_vz * step_s;
                if (x >= distance_m) {
                    const double fraction = (distance_m - previous_x) / (x - previous_x);
                    return FlightSample{
                        previous_z + fraction * (z - previous_z),
                        (step - 1 + fraction) * step_s
                    };
                }
            }
            return std::nullopt;
        }
    } // namespace

    AimSolver::AimSolver(AimSolverConfig config) : config_(config) {
        check_rotation(config_.rotation_pitch_camera);
        check_rotation(config_.rotation_pitch_imu);
        check_rotation(config_.rotation_pitch_muzzle);
        if (!finite(config_.position_pitch_camera_m) ||
            !finite(config_.position_pitch_imu_m) ||
            !finite(config_.position_pitch_muzzle_m) ||
            !std::isfinite(config_.projectile_speed_mps) ||
            config_.projectile_speed_mps < 0 || !std::isfinite(config_.gravity_mps2) ||
            config_.gravity_mps2 <= 0 ||
            !std::isfinite(config_.air_resistance_coefficient_per_m) ||
            config_.air_resistance_coefficient_per_m < 0)
            throw std::invalid_argument("Invalid aim extrinsics or ballistic parameters");
    }

    TrackerFrameTransform AimSolver::tracker_transform(
        const cv::Matx33d &rotation_reference_imu) const {
        TrackerFrameTransform transform;
        transform.rotation_reference_imu = rotation_reference_imu;
        transform.rotation_imu_camera =
                config_.rotation_pitch_imu.t() * config_.rotation_pitch_camera;
        transform.position_imu_camera_m =
                config_.rotation_pitch_imu.t() *
                (config_.position_pitch_camera_m - config_.position_pitch_imu_m);
        return transform;
    }

    std::optional<AimSolution> AimSolver::solve(
        const cv::Vec3d &position_camera_m,
        const std::optional<cv::Matx33d> &rotation_reference_imu,
        const cv::Vec3d &velocity_camera_mps, double image_age_s) const {
        if (!finite(position_camera_m) || !finite(velocity_camera_mps) ||
            !std::isfinite(image_age_s) || image_age_s < 0) return std::nullopt;
        AimSolution solution;
        solution.position_pitch_m =
                config_.rotation_pitch_camera * position_camera_m +
                config_.position_pitch_camera_m;
        const cv::Vec3d from_muzzle_pitch =
                solution.position_pitch_m - config_.position_pitch_muzzle_m;
        const cv::Vec3d from_muzzle =
                config_.rotation_pitch_muzzle.t() * from_muzzle_pitch;
        if (!finite(from_muzzle) || from_muzzle[0] <= 0) return std::nullopt;
        const double horizontal_pitch = std::hypot(from_muzzle[0], from_muzzle[1]);
        solution.observation_yaw_pitch_rad = {
            std::atan2(from_muzzle[1], from_muzzle[0]),
            std::atan2(from_muzzle[2], horizontal_pitch)
        };

        if (!rotation_reference_imu || config_.projectile_speed_mps == 0) return solution;

        // 速度与目标位置一起转到图像时刻的重力参考系
        const cv::Matx33d rotation_reference_pitch =
                *rotation_reference_imu * config_.rotation_pitch_imu.t();
        const cv::Vec3d position_reference = rotation_reference_pitch * from_muzzle_pitch;
        const cv::Vec3d velocity_reference =
                rotation_reference_pitch * config_.rotation_pitch_camera * velocity_camera_mps;
        if (!finite(position_reference) || !finite(velocity_reference)) return solution;

        // 每次用预测落点重新解算弹道，再用新的飞行时间更新落点
        const auto solve_ballistic = [this](const cv::Vec3d &target)
            -> std::optional<std::pair<cv::Vec2d, double>> {
            const double distance = std::hypot(target[0], target[1]);
            if (!finite(target) || distance <= 1e-6) return std::nullopt;
            constexpr int max_iterations = 20;
            constexpr double height_tolerance_m = 0.001;
            constexpr double max_pitch_rad = 80.0 * std::numbers::pi / 180.0;
            double pitch = std::atan2(target[2], distance);
            double previous_pitch = pitch;
            double previous_error_m = 0;
            bool has_previous = false;
            for (int iteration = 0; iteration < max_iterations; ++iteration) {
                if (std::abs(pitch) > max_pitch_rad) break;
                const auto sample = simulate_flight(
                    config_.projectile_speed_mps, pitch, distance, config_.gravity_mps2,
                    config_.air_resistance_coefficient_per_m);
                if (!sample) break;
                const double height_error_m = target[2] - sample->height_m;
                if (std::abs(height_error_m) < height_tolerance_m)
                    return std::pair{cv::Vec2d{std::atan2(target[1], target[0]), pitch},
                                     sample->time_s};
                double next_pitch = pitch + std::atan2(height_error_m, distance);
                if (has_previous && std::abs(height_error_m - previous_error_m) > 1e-9) {
                    const double secant_pitch =
                            pitch - height_error_m * (pitch - previous_pitch) /
                            (height_error_m - previous_error_m);
                    if (std::isfinite(secant_pitch) &&
                        std::abs(secant_pitch - pitch) < 0.35 &&
                        std::abs(secant_pitch) <= max_pitch_rad)
                        next_pitch = secant_pitch;
                }
                previous_pitch = pitch;
                previous_error_m = height_error_m;
                has_previous = true;
                pitch = next_pitch;
            }
            return std::nullopt;
        };
        constexpr int max_lead_iterations = 8;
        constexpr double time_tolerance_s = 0.0001;
        double flight_time_s = 0;
        for (int iteration = 0; iteration < max_lead_iterations; ++iteration) {
            const auto target = position_reference +
                                velocity_reference * (image_age_s + flight_time_s);
            const auto ballistic = solve_ballistic(target);
            if (!ballistic) return solution;
            const double next_flight_time_s = ballistic->second;
            if (std::abs(next_flight_time_s - flight_time_s) < time_tolerance_s) {
                const double horizon_s = image_age_s + flight_time_s;
                const cv::Vec3d predicted_pitch = solution.position_pitch_m +
                    config_.rotation_pitch_camera * velocity_camera_mps * horizon_s;
                const cv::Vec3d predicted_muzzle = config_.rotation_pitch_muzzle.t() *
                    (predicted_pitch - config_.position_pitch_muzzle_m);
                if (!finite(predicted_muzzle) || predicted_muzzle[0] <= 0)
                    return solution;
                solution.predicted_position_pitch_m = predicted_pitch;
                solution.lead_yaw_pitch_muzzle_rad = {
                    std::atan2(predicted_muzzle[1], predicted_muzzle[0]),
                    std::atan2(predicted_muzzle[2],
                               std::hypot(predicted_muzzle[0], predicted_muzzle[1]))
                };
                solution.prediction_horizon_s = horizon_s;
                solution.ballistic_yaw_pitch_reference_rad = ballistic->first;
                solution.flight_time_s = next_flight_time_s;
                solution.ballistic_pitch_offset_rad = ballistic->first[1] -
                    std::atan2(target[2], std::hypot(target[0], target[1]));
                return solution;
            }
            flight_time_s = next_flight_time_s;
        }
        return solution;
    }
} // namespace auto_aim

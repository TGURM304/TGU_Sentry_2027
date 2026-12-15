#include "aim/aim_solver.hpp"

#include <cmath>
#include <numbers>
#include <stdexcept>

#include <gtest/gtest.h>

namespace auto_aim {
    TEST(AimSolverTest, AppliesExtrinsicsToTrackerAndMuzzleObservation) {
        AimSolverConfig config;
        config.position_pitch_camera_m = {0.12, 0.02, 0.03};
        config.position_pitch_imu_m = {0.0, 0.01, 0.0};
        config.position_pitch_muzzle_m = {0.17, 0.0, 0.01};
        const AimSolver solver(config);
        const auto transform = solver.tracker_transform(cv::Matx33d::eye());
        EXPECT_NEAR(transform.position_imu_camera_m[0], 0.12, 1e-9);
        EXPECT_NEAR(transform.position_imu_camera_m[1], 0.01, 1e-9);
        const auto solution = solver.solve({1.0, 0.08, 0.08});
        ASSERT_TRUE(solution);
        EXPECT_NEAR(solution->position_pitch_m[0], 1.12, 1e-9);
        EXPECT_NEAR(solution->observation_yaw_pitch_rad[0], std::atan2(0.10, 0.95), 1e-9);
        EXPECT_NEAR(solution->observation_yaw_pitch_rad[1],
                    std::atan2(0.10, std::hypot(0.95, 0.10)), 1e-9);
        EXPECT_FALSE(solution->ballistic_yaw_pitch_reference_rad);
    }

    TEST(AimSolverTest, SolvesLowArcAndRejectsUnreachableBallistics) {
        AimSolverConfig config;
        config.projectile_speed_mps = 20.0;
        config.air_resistance_coefficient_per_m = 0.0;
        const AimSolver solver(config);
        const auto solution = solver.solve({10, 0, 0});
        ASSERT_TRUE(solution);
        ASSERT_TRUE(solution->ballistic_yaw_pitch_reference_rad);
        ASSERT_TRUE(solution->flight_time_s);
        const double pitch = (*solution->ballistic_yaw_pitch_reference_rad)[1];
        const double flight_time = *solution->flight_time_s;
        EXPECT_NEAR(pitch, std::asin(9.81 * 10 / 400.0) / 2.0, 0.002);
        EXPECT_NEAR(20 * std::cos(pitch) * flight_time, 10, 0.005);
        EXPECT_NEAR(20 * std::sin(pitch) * flight_time -
                    0.5 * 9.81 * flight_time * flight_time, 0, 0.02);
        const auto unreachable = solver.solve({100, 0, 0});
        ASSERT_TRUE(unreachable);
        EXPECT_FALSE(unreachable->ballistic_yaw_pitch_reference_rad);
        EXPECT_FALSE(solver.solve({-1, 0, 0}));
    }

    TEST(AimSolverTest, AirResistanceRaisesPitchAndFlightTime) {
        AimSolverConfig config;
        config.projectile_speed_mps = 20.0;
        config.air_resistance_coefficient_per_m = 0.0;
        const AimSolver without_drag(config);
        config.air_resistance_coefficient_per_m = 0.003;
        const AimSolver with_drag(config);
        const auto clear = without_drag.solve({10, 0, 0});
        const auto resisted = with_drag.solve({10, 0, 0});
        ASSERT_TRUE(clear);
        ASSERT_TRUE(resisted);
        ASSERT_TRUE(clear->ballistic_yaw_pitch_reference_rad);
        ASSERT_TRUE(resisted->ballistic_yaw_pitch_reference_rad);
        ASSERT_TRUE(clear->flight_time_s);
        ASSERT_TRUE(resisted->flight_time_s);
        EXPECT_GT((*resisted->ballistic_yaw_pitch_reference_rad)[1],
                  (*clear->ballistic_yaw_pitch_reference_rad)[1]);
        EXPECT_GT(*resisted->flight_time_s, *clear->flight_time_s);
    }

    TEST(AimSolverTest, LongRangeWithDragConvergesToReachableLowArc) {
        AimSolverConfig config;
        config.projectile_speed_mps = 20.0;
        config.air_resistance_coefficient_per_m = 0.003;
        const AimSolver solver(config);
        const auto solution = solver.solve({35, 0, 0});
        ASSERT_TRUE(solution);
        ASSERT_TRUE(solution->ballistic_yaw_pitch_reference_rad);
        EXPECT_NEAR((*solution->ballistic_yaw_pitch_reference_rad)[1],
                    34.032 * std::numbers::pi / 180.0, 0.001);
        ASSERT_TRUE(solution->flight_time_s);
        EXPECT_GT(*solution->flight_time_s, 2.0);
        const auto unreachable = solver.solve({38, 0, 0});
        ASSERT_TRUE(unreachable);
        EXPECT_FALSE(unreachable->ballistic_yaw_pitch_reference_rad);
    }

    TEST(AimSolverTest, BallisticsAreIndependentOfImuAttitude) {
        AimSolverConfig config;
        config.projectile_speed_mps = 20;
        const double pitch = 0.2;
        const cv::Matx33d rotation(std::cos(pitch), 0, -std::sin(pitch),
                                   0, 1, 0,
                                   std::sin(pitch), 0, std::cos(pitch));
        AimSolverConfig rotated_config = config;
        rotated_config.rotation_pitch_imu = rotation;
        const AimSolver solver(config);
        const AimSolver rotated_solver(rotated_config);
        const auto solution = solver.solve({10, 0, 0});
        const auto rotated = rotated_solver.solve({10, 0, 0});
        ASSERT_TRUE(solution);
        ASSERT_TRUE(rotated);
        ASSERT_TRUE(solution->ballistic_yaw_pitch_reference_rad);
        ASSERT_TRUE(rotated->ballistic_yaw_pitch_reference_rad);
        EXPECT_NEAR((*solution->ballistic_yaw_pitch_reference_rad)[1],
                    (*rotated->ballistic_yaw_pitch_reference_rad)[1], 1e-12);
    }

    TEST(AimSolverTest, AppliesCameraAndMuzzleRotations) {
        AimSolverConfig config;
        const cv::Matx33d rotate_left(0, -1, 0,
                                      1, 0, 0,
                                      0, 0, 1);
        config.rotation_pitch_camera = rotate_left;
        config.rotation_pitch_imu = rotate_left;
        config.rotation_pitch_muzzle = rotate_left;
        const AimSolver solver(config);
        const auto transform = solver.tracker_transform(cv::Matx33d::eye());
        EXPECT_NEAR(transform.rotation_imu_camera(0, 0), 1, 1e-9);
        EXPECT_NEAR(transform.rotation_imu_camera(1, 1), 1, 1e-9);
        const auto solution = solver.solve({2, 0.2, 0});
        ASSERT_TRUE(solution);
        EXPECT_NEAR(solution->position_pitch_m[0], -0.2, 1e-9);
        EXPECT_NEAR(solution->position_pitch_m[1], 2, 1e-9);
        EXPECT_NEAR(solution->observation_yaw_pitch_rad[0], std::atan2(0.2, 2.0), 1e-9);
    }

    TEST(AimSolverTest, LeadsMovingTargetAcrossImageAgeAndFlightTime) {
        AimSolverConfig config;
        config.projectile_speed_mps = 20.0;
        config.air_resistance_coefficient_per_m = 0.0;
        const AimSolver solver(config);
        const auto solution = solver.solve({10, 0, 0}, {0, 2, 0}, 0.1);
        ASSERT_TRUE(solution);
        ASSERT_TRUE(solution->lead_yaw_pitch_muzzle_rad);
        ASSERT_TRUE(solution->predicted_position_pitch_m);
        ASSERT_TRUE(solution->prediction_horizon_s);
        ASSERT_TRUE(solution->ballistic_yaw_pitch_reference_rad);
        ASSERT_TRUE(solution->flight_time_s);
        EXPECT_NEAR(*solution->prediction_horizon_s, 0.1 + *solution->flight_time_s, 0.0001);
        EXPECT_NEAR((*solution->predicted_position_pitch_m)[1],
                    2 * *solution->prediction_horizon_s, 0.0001);
        EXPECT_NEAR((*solution->lead_yaw_pitch_muzzle_rad)[0],
                    std::atan2((*solution->predicted_position_pitch_m)[1], 10), 1e-6);
        EXPECT_NEAR((*solution->ballistic_yaw_pitch_reference_rad)[0],
                    (*solution->lead_yaw_pitch_muzzle_rad)[0], 1e-6);
        EXPECT_GT((*solution->ballistic_yaw_pitch_reference_rad)[1],
                  (*solution->lead_yaw_pitch_muzzle_rad)[1]);
        ASSERT_TRUE(solution->ballistic_pitch_offset_rad);
        EXPECT_NEAR(*solution->ballistic_pitch_offset_rad,
                    (*solution->ballistic_yaw_pitch_reference_rad)[1] -
                    (*solution->lead_yaw_pitch_muzzle_rad)[1], 1e-6);
    }

    TEST(AimSolverTest, SolvesBallisticsAndLeadWithoutImu) {
        AimSolverConfig config;
        config.projectile_speed_mps = 20.0;
        const AimSolver solver(config);
        const auto solution = solver.solve({10, 0, 0}, {0, 2, 0}, 0.1);
        ASSERT_TRUE(solution);
        EXPECT_TRUE(solution->lead_yaw_pitch_muzzle_rad);
        EXPECT_TRUE(solution->ballistic_yaw_pitch_reference_rad);
        EXPECT_NEAR(solution->observation_yaw_pitch_rad[0], 0, 1e-9);
        EXPECT_FALSE(solver.solve({10, 0, 0}, {0, 2, 0}, -0.1));
    }

    TEST(AimSolverTest, UsesCircularVehicleMotionForLead) {
        AimSolverConfig config;
        config.projectile_speed_mps = 20.0;
        config.air_resistance_coefficient_per_m = 0.0;
        const AimSolver solver(config);
        VehicleState vehicle;
        vehicle.center_m = {10, 0, 0};
        vehicle.radius_forward_m = 0.2;
        vehicle.radius_lateral_m = 0.2;
        vehicle.yaw_rad = std::numbers::pi;
        vehicle.yaw_rate_radps = std::numbers::pi;
        vehicle.sampled_at = std::chrono::steady_clock::time_point{} +
                             std::chrono::seconds{1};
        const auto solution = solver.solve_vehicle(
            std::optional<cv::Vec3d>{cv::Vec3d{9.8, 0.1, 0}}, vehicle, 0, {}, 0.1);
        ASSERT_TRUE(solution);
        ASSERT_TRUE(solution->predicted_position_pitch_m);
        ASSERT_TRUE(solution->prediction_horizon_s);
        ASSERT_TRUE(solution->ballistic_yaw_pitch_reference_rad);
        // 命中时刻 3 号板朝向枪口 远侧的 1 号板不能被选中
        ASSERT_TRUE(solution->predicted_armor_number);
        EXPECT_EQ(*solution->predicted_armor_number, 3U);
        const double horizon = *solution->prediction_horizon_s;
        EXPECT_NEAR((*solution->predicted_position_pitch_m)[0],
                    10 - 0.2 * std::sin(std::numbers::pi * horizon), 1e-6);
        EXPECT_NEAR((*solution->predicted_position_pitch_m)[1],
                    0.2 * std::cos(std::numbers::pi * horizon), 1e-6);
        EXPECT_NEAR(solution->observation_yaw_pitch_rad[0], std::atan2(0.1, 9.8), 1e-9);
        EXPECT_LT((*solution->lead_yaw_pitch_muzzle_rad)[0], 0);
    }

    TEST(AimSolverTest, PredictsWithoutObservationAndKeepsObservedPlateAngles) {
        AimSolverConfig config;
        config.projectile_speed_mps = 20.0;
        const AimSolver solver(config);
        VehicleState vehicle;
        vehicle.center_m = {10, 0, 0};
        vehicle.radius_forward_m = 0.2;
        vehicle.radius_lateral_m = 0.2;
        vehicle.yaw_rad = std::numbers::pi;
        vehicle.sampled_at = std::chrono::steady_clock::time_point{} +
                             std::chrono::seconds{1};
        const auto solution = solver.solve_vehicle(std::nullopt, vehicle, 0, {}, 0.05);
        ASSERT_TRUE(solution);
        ASSERT_TRUE(solution->predicted_position_pitch_m);
        ASSERT_TRUE(solution->predicted_armor_number);
        // 车辆 yaw 为 pi 时 0 号板朝向枪口
        EXPECT_EQ(*solution->predicted_armor_number, 0U);
        // 无观测时观测角来自模型当前板位
        EXPECT_NEAR(solution->observation_yaw_pitch_rad[0], 0, 1e-9);
        EXPECT_FALSE(solver.solve_vehicle(std::nullopt, vehicle, 4, {}, 0.05));
    }

    TEST(AimSolverTest, SelectsArmorFacingOffsetMuzzleInsteadOfCameraCenter) {
        AimSolverConfig config;
        config.projectile_speed_mps = 20.0;
        config.position_pitch_muzzle_m = {0, 3, 0};
        const AimSolver solver(config);
        VehicleState vehicle;
        vehicle.center_m = {2, 0, 0};
        vehicle.radius_forward_m = 0.2;
        vehicle.radius_lateral_m = 0.2;
        vehicle.yaw_rad = std::numbers::pi;
        vehicle.sampled_at = std::chrono::steady_clock::time_point{} +
                             std::chrono::seconds{1};
        // 枪口在相机左侧 偏离中心方向时 3 号板更朝向枪口
        const auto solution = solver.solve_vehicle(std::nullopt, vehicle, 2, {}, 0.05);
        ASSERT_TRUE(solution);
        ASSERT_TRUE(solution->predicted_armor_number);
        EXPECT_EQ(*solution->predicted_armor_number, 3U);
    }

    TEST(AimSolverTest, RejectsInvalidAirResistance) {
        AimSolverConfig config;
        config.air_resistance_coefficient_per_m = -0.001;
        EXPECT_THROW((void) AimSolver{config}, std::invalid_argument);
    }

    TEST(AimSolverTest, KeepsCalibratedGeometryInVehicleStatePrediction) {
        AimSolverConfig config;
        config.projectile_speed_mps = 20.0;
        const AimSolver solver(config);
        VehicleState vehicle;
        vehicle.center_m = {4, 0, 0.2};
        vehicle.radius_forward_m = 0.27;
        vehicle.radius_lateral_m = 0.16;
        vehicle.height_offset_m = 0.06;
        vehicle.yaw_rad = std::numbers::pi / 2;
        const auto solution = solver.solve_vehicle(std::nullopt, vehicle, 1, {}, 0.05);
        ASSERT_TRUE(solution);
        ASSERT_TRUE(solution->predicted_armor_number);
        ASSERT_EQ(*solution->predicted_armor_number, 1U);
        ASSERT_TRUE(solution->predicted_position_pitch_m);
        const auto armor = generate_vehicle_armor(vehicle, 1);
        EXPECT_NEAR(cv::norm(*solution->predicted_position_pitch_m - armor.position_m),
                    0, 1e-6);
    }
} // namespace auto_aim

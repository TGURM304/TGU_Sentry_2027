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
        const auto solution = solver.solve({1.0, 0.08, 0.08}, std::nullopt);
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
        const auto solution = solver.solve({10, 0, 0}, cv::Matx33d::eye());
        ASSERT_TRUE(solution);
        ASSERT_TRUE(solution->ballistic_yaw_pitch_reference_rad);
        ASSERT_TRUE(solution->flight_time_s);
        const double pitch = (*solution->ballistic_yaw_pitch_reference_rad)[1];
        const double flight_time = *solution->flight_time_s;
        EXPECT_NEAR(pitch, std::asin(9.81 * 10 / 400.0) / 2.0, 0.002);
        EXPECT_NEAR(20 * std::cos(pitch) * flight_time, 10, 0.005);
        EXPECT_NEAR(20 * std::sin(pitch) * flight_time -
                    0.5 * 9.81 * flight_time * flight_time, 0, 0.02);
        const auto unreachable = solver.solve({100, 0, 0}, cv::Matx33d::eye());
        ASSERT_TRUE(unreachable);
        EXPECT_FALSE(unreachable->ballistic_yaw_pitch_reference_rad);
        EXPECT_FALSE(solver.solve({-1, 0, 0}, cv::Matx33d::eye()));
    }

    TEST(AimSolverTest, AirResistanceRaisesPitchAndFlightTime) {
        AimSolverConfig config;
        config.projectile_speed_mps = 20.0;
        config.air_resistance_coefficient_per_m = 0.0;
        const AimSolver without_drag(config);
        config.air_resistance_coefficient_per_m = 0.003;
        const AimSolver with_drag(config);
        const auto clear = without_drag.solve({10, 0, 0}, cv::Matx33d::eye());
        const auto resisted = with_drag.solve({10, 0, 0}, cv::Matx33d::eye());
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
        const auto solution = solver.solve({35, 0, 0}, cv::Matx33d::eye());
        ASSERT_TRUE(solution);
        ASSERT_TRUE(solution->ballistic_yaw_pitch_reference_rad);
        EXPECT_NEAR((*solution->ballistic_yaw_pitch_reference_rad)[1],
                    34.032 * std::numbers::pi / 180.0, 0.001);
        ASSERT_TRUE(solution->flight_time_s);
        EXPECT_GT(*solution->flight_time_s, 2.0);
        const auto unreachable = solver.solve({38, 0, 0}, cv::Matx33d::eye());
        ASSERT_TRUE(unreachable);
        EXPECT_FALSE(unreachable->ballistic_yaw_pitch_reference_rad);
    }

    TEST(AimSolverTest, UsesImuAttitudeForGravityDirection) {
        AimSolverConfig config;
        config.projectile_speed_mps = 20;
        const AimSolver solver(config);
        // 参考系相对 Pitch 抬头，目标在枪口轴上时仍有重力方向差异
        const double pitch = 0.2;
        const cv::Matx33d rotation(std::cos(pitch), 0, -std::sin(pitch),
                                   0, 1, 0,
                                   std::sin(pitch), 0, std::cos(pitch));
        const auto solution = solver.solve({10, 0, 0}, rotation);
        ASSERT_TRUE(solution);
        ASSERT_TRUE(solution->ballistic_yaw_pitch_reference_rad);
        EXPECT_GT((*solution->ballistic_yaw_pitch_reference_rad)[1], pitch);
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
        const auto solution = solver.solve({2, 0.2, 0}, std::nullopt);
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
        const auto solution = solver.solve({10, 0, 0}, cv::Matx33d::eye(),
                                           {0, 2, 0}, 0.1);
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

    TEST(AimSolverTest, KeepsObservationWhenPredictionIsUnavailable) {
        AimSolverConfig config;
        config.projectile_speed_mps = 20.0;
        const AimSolver solver(config);
        const auto solution = solver.solve({10, 0, 0}, std::nullopt, {0, 2, 0}, 0.1);
        ASSERT_TRUE(solution);
        EXPECT_FALSE(solution->lead_yaw_pitch_muzzle_rad);
        EXPECT_FALSE(solution->ballistic_yaw_pitch_reference_rad);
        EXPECT_NEAR(solution->observation_yaw_pitch_rad[0], 0, 1e-9);
        EXPECT_FALSE(solver.solve({10, 0, 0}, cv::Matx33d::eye(), {0, 2, 0}, -0.1));
    }

    TEST(AimSolverTest, RejectsInvalidAirResistance) {
        AimSolverConfig config;
        config.air_resistance_coefficient_per_m = -0.001;
        EXPECT_THROW((void) AimSolver{config}, std::invalid_argument);
    }
} // namespace auto_aim

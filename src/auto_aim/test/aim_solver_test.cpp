#include "aim/aim_solver.hpp"
#include "aim/fire_control.hpp"

#include <chrono>
#include <cmath>
#include <numbers>
#include <stdexcept>

#include <gtest/gtest.h>
#include <opencv2/calib3d.hpp>

namespace auto_aim {
    namespace {
        VehicleTrack track_from(const VehicleState &state, std::size_t armor_number = 0) {
            VehicleTrack track;
            track.state = state;
            track.armor_number = armor_number;
            VehicleImmUkfConfig config;
            config.radius_forward_m = state.radius_forward_m;
            config.radius_lateral_m = state.radius_lateral_m;
            config.height_offset_m = state.height_offset_m;
            track.filter.initialize(state, config);
            return track;
        }

        VehicleObservation observation_for(const VehicleState &state, std::size_t number) {
            const auto armor = generate_vehicle_armor(state, number);
            const auto &position = armor.position_m;
            const cv::Vec3d normal = armor.rotation_reference_armor * cv::Vec3d(1, 0, 0);
            const double distance = cv::norm(position);
            return {position, armor.yaw_rad, normal, armor.rotation_reference_armor, 0.5,
                    std::atan2(position[1], position[0]),
                    std::atan2(position[2], std::hypot(position[0], position[1])),
                    distance, std::abs(normal.dot(position / distance))};
        }
    }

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
        EXPECT_FALSE(solution->predicted_covariance);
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
            std::optional<cv::Vec3d>{cv::Vec3d{9.8, 0.1, 0}}, track_from(vehicle), {}, 0.1);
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
        const auto solution = solver.solve_vehicle(std::nullopt, track_from(vehicle), {}, 0.05);
        ASSERT_TRUE(solution);
        ASSERT_TRUE(solution->predicted_position_pitch_m);
        ASSERT_TRUE(solution->predicted_armor_number);
        // 车辆 yaw 为 pi 时 0 号板朝向枪口
        EXPECT_EQ(*solution->predicted_armor_number, 0U);
        // 无观测时观测角来自模型当前板位
        EXPECT_NEAR(solution->observation_yaw_pitch_rad[0], 0, 1e-9);
        EXPECT_FALSE(solver.solve_vehicle(std::nullopt, track_from(vehicle, 4), {}, 0.05));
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
        const auto solution = solver.solve_vehicle(std::nullopt, track_from(vehicle, 2), {}, 0.05);
        ASSERT_TRUE(solution);
        ASSERT_TRUE(solution->predicted_armor_number);
        EXPECT_EQ(*solution->predicted_armor_number, 3U);
    }

    TEST(AimSolverTest, RejectsInvalidAirResistance) {
        AimSolverConfig config;
        config.air_resistance_coefficient_per_m = -0.001;
        EXPECT_THROW((void) AimSolver{config}, std::invalid_argument);
    }

    TEST(AimSolverTest, KeepsCurrentTrackGeometryInPrediction) {
        AimSolverConfig config;
        config.projectile_speed_mps = 20.0;
        const AimSolver solver(config);
        VehicleState vehicle;
        vehicle.center_m = {4, 0, 0.2};
        vehicle.radius_forward_m = 0.27;
        vehicle.radius_lateral_m = 0.16;
        vehicle.height_offset_m = 0.06;
        vehicle.yaw_rad = std::numbers::pi / 2;
        const auto solution = solver.solve_vehicle(std::nullopt, track_from(vehicle, 1), {}, 0.05);
        ASSERT_TRUE(solution);
        ASSERT_TRUE(solution->predicted_armor_number);
        ASSERT_EQ(*solution->predicted_armor_number, 1U);
        ASSERT_TRUE(solution->predicted_position_pitch_m);
        const auto armor = generate_vehicle_armor(vehicle, 1);
        EXPECT_NEAR(cv::norm(*solution->predicted_position_pitch_m - armor.position_m),
                    0, 1e-6);
    }
    TEST(AimSolverTest, PrefersEnteringArmorForEitherSpinDirectionAtImpact) {
        AimSolverConfig config;
        config.projectile_speed_mps = 20;
        config.air_resistance_coefficient_per_m = 0;
        const AimSolver solver(config);
        constexpr double image_age_s = 0.05;
        for (const double yaw_rate : {-12.0, 12.0}) {
            VehicleState impact;
            impact.center_m = {4, 0, 0};
            impact.yaw_rad = 3 * std::numbers::pi / 4;
            const std::size_t entering = yaw_rate > 0 ? 0 : 1;
            const std::size_t leaving = 1 - entering;
            const auto target = generate_vehicle_armor(impact, entering);
            const auto stationary = solver.solve(target.position_m);
            ASSERT_TRUE(stationary);
            ASSERT_TRUE(stationary->flight_time_s);
            VehicleState current = impact;
            current.yaw_rate_radps = yaw_rate;
            current.yaw_rad -= yaw_rate * (image_age_s + *stationary->flight_time_s);
            const auto solution = solver.solve_vehicle(
                std::nullopt, track_from(current, leaving), {}, image_age_s);
            ASSERT_TRUE(solution) << yaw_rate;
            ASSERT_TRUE(solution->predicted_armor_number) << yaw_rate;
            EXPECT_EQ(*solution->predicted_armor_number, entering) << yaw_rate;
            ASSERT_TRUE(solution->predicted_position_pitch_m);
            EXPECT_NEAR(cv::norm(*solution->predicted_position_pitch_m - target.position_m),
                        0, 0.002);
        }
    }

    TEST(AimSolverTest, KeepsPreferredArmorUnderSmallStationaryAlignmentNoise) {
        AimSolverConfig config;
        config.projectile_speed_mps = 20;
        const AimSolver solver(config);
        for (const double jitter : {-0.001, 0.0, 0.001}) {
            VehicleState state;
            state.center_m = {4, 0, 0};
            state.yaw_rad = 3 * std::numbers::pi / 4 + jitter;
            const auto solution = solver.solve_vehicle(
                std::nullopt, track_from(state), {}, 0.03);
            ASSERT_TRUE(solution);
            ASSERT_TRUE(solution->predicted_armor_number);
            EXPECT_EQ(*solution->predicted_armor_number, 0U);
        }
    }

    TEST(AimSolverTest, UsesExistingFilterAccelerationAndKeepsItsHistory) {
        AimSolverConfig config;
        config.projectile_speed_mps = 20;
        const AimSolver solver(config);
        VehicleState truth;
        truth.center_m = {4, 0.2, 0.3};
        truth.yaw_rad = std::numbers::pi;
        auto track = track_from(truth);
        for (int frame = 1; frame <= 150; ++frame) {
            const double elapsed = frame * 0.02;
            truth.center_m[0] = 4 + 0.5 * 0.5 * elapsed * elapsed;
            track.filter.predict_to(
                TrackerClock::time_point{} + std::chrono::milliseconds(frame * 20));
            track.filter.update({observation_for(truth, 0), observation_for(truth, 1)},
                                {{0, 0}, {1, 1}});
        }
        track.state = track.filter.estimate();
        const auto acceleration_before = track.filter.acceleration_mps2();
        const auto modes_before = track.filter.mode_probabilities();
        EXPECT_GT(cv::norm(acceleration_before), 0.05);
        const auto solution = solver.solve_vehicle(std::nullopt, track, {}, 0.03);
        ASSERT_TRUE(solution);
        ASSERT_TRUE(solution->prediction_horizon_s);
        ASSERT_TRUE(solution->predicted_armor_number);
        ASSERT_TRUE(solution->predicted_position_pitch_m);
        const auto target_time = track.state.sampled_at +
            std::chrono::duration_cast<TrackerClock::duration>(
                std::chrono::duration<double>(*solution->prediction_horizon_s));
        const auto expected = generate_vehicle_armor(
            track.filter.predict(target_time), *solution->predicted_armor_number);
        EXPECT_NEAR(cv::norm(*solution->predicted_position_pitch_m - expected.position_m),
                    0, 1e-8);
        const auto fresh = track_from(track.state);
        const auto without_history = generate_vehicle_armor(
            fresh.filter.predict(target_time), *solution->predicted_armor_number);
        EXPECT_GT(cv::norm(expected.position_m - without_history.position_m), 0.001);
        EXPECT_DOUBLE_EQ(cv::norm(track.filter.acceleration_mps2() - acceleration_before), 0);
        for (std::size_t mode = 0; mode < VehicleImmUkf::kModeCount; ++mode)
            EXPECT_DOUBLE_EQ(track.filter.mode_probabilities()[mode].probability,
                             modes_before[mode].probability);
    }

    TEST(AimSolverTest, PredictsUninitializedTrackWithoutCreatingFilter) {
        AimSolverConfig config;
        config.projectile_speed_mps = 20;
        const AimSolver solver(config);
        VehicleTrack track;
        track.state.center_m = {4, 0, 0.2};
        track.state.yaw_rad = std::numbers::pi;
        track.state.velocity_mps = {0, 0.5, 0};
        const auto solution = solver.solve_vehicle(std::nullopt, track, {}, 0.03);
        ASSERT_TRUE(solution);
        ASSERT_TRUE(solution->predicted_position_pitch_m);
        ASSERT_TRUE(solution->prediction_horizon_s);
        EXPECT_NEAR((*solution->predicted_position_pitch_m)[1],
                    0.5 * *solution->prediction_horizon_s, 1e-6);
        EXPECT_FALSE(track.filter.initialized());
        EXPECT_FALSE(solution->predicted_covariance);
    }

    TEST(AimSolverTest, PredictsChosenArmorCovarianceInPitchFrame) {
        AimSolverConfig config;
        config.projectile_speed_mps = 20;
        const double roll = 0.3, yaw = 0.25;
        config.rotation_pitch_camera = {
            1, 0, 0, 0, std::cos(roll), -std::sin(roll),
            0, std::sin(roll), std::cos(roll)};
        config.rotation_pitch_imu = {
            std::cos(yaw), -std::sin(yaw), 0,
            std::sin(yaw), std::cos(yaw), 0, 0, 0, 1};
        config.position_pitch_camera_m = {0.12, 0.02, 0.03};
        config.position_pitch_muzzle_m = {0.17, 0.01, 0.02};
        const AimSolver solver(config);
        const double imu_yaw = 0.6;
        const cv::Matx33d rotation_reference_imu{
            std::cos(imu_yaw), -std::sin(imu_yaw), 0,
            std::sin(imu_yaw), std::cos(imu_yaw), 0, 0, 0, 1};
        const auto transform = solver.tracker_transform(rotation_reference_imu);
        VehicleState state;
        state.center_m = {4, 0.2, 0.3};
        state.yaw_rad = 2.6;
        state.pitch_rad = 0.1;
        state.roll_rad = -0.1;
        state.radius_forward_m = 0.27;
        state.radius_lateral_m = 0.17;
        state.height_offset_m = 0.04;
        state.yaw_rate_radps = 2;
        const auto track = track_from(state, 2);
        const auto solution = solver.solve_vehicle(std::nullopt, track, transform, 0.03);
        ASSERT_TRUE(solution);
        ASSERT_TRUE(solution->predicted_covariance);
        ASSERT_TRUE(solution->prediction_horizon_s);
        ASSERT_TRUE(solution->predicted_armor_number);
        EXPECT_NE(*solution->predicted_armor_number, track.armor_number);
        const auto target_time = state.sampled_at +
            std::chrono::duration_cast<TrackerClock::duration>(
                std::chrono::duration<double>(*solution->prediction_horizon_s));
        const auto reference_covariance = track.filter.predict_armor_covariance(
            target_time, *solution->predicted_armor_number);
        ASSERT_TRUE(reference_covariance);
        const cv::Matx33d rotation_pitch_reference =
            config.rotation_pitch_camera *
            (transform.rotation_reference_imu * transform.rotation_imu_camera).t();
        const cv::Matx33d expected =
            rotation_pitch_reference * *reference_covariance * rotation_pitch_reference.t();
        EXPECT_NEAR(cv::norm(cv::Mat(*solution->predicted_covariance - expected)), 0, 1e-12);
        EXPECT_GT(cv::norm(cv::Mat(expected - *reference_covariance)), 1e-5);
    }

    TEST(AimSolverTest, ChangingReferenceYawPreservesPitchPositionAndCovariance) {
        AimSolverConfig config;
        config.projectile_speed_mps = 20;
        const AimSolver solver(config);
        VehicleState state;
        state.center_m = {4, 0.3, 0.2};
        state.velocity_mps = {0.1, 0.4, 0};
        state.yaw_rad = std::numbers::pi - 0.2;
        state.pitch_rad = 0.1;
        state.roll_rad = -0.1;
        state.yaw_rate_radps = 0.5;
        const auto original = solver.solve_vehicle(
            std::nullopt, track_from(state), solver.tracker_transform(cv::Matx33d::eye()), 0.03);
        const double yaw = 0.7;
        const cv::Matx33d rotation{
            std::cos(yaw), -std::sin(yaw), 0,
            std::sin(yaw), std::cos(yaw), 0, 0, 0, 1};
        state.center_m = rotation * state.center_m;
        state.velocity_mps = rotation * state.velocity_mps;
        state.yaw_rad += yaw;
        const auto rotated = solver.solve_vehicle(
            std::nullopt, track_from(state), solver.tracker_transform(rotation), 0.03);
        ASSERT_TRUE(original);
        ASSERT_TRUE(rotated);
        ASSERT_TRUE(original->predicted_position_pitch_m);
        ASSERT_TRUE(rotated->predicted_position_pitch_m);
        ASSERT_TRUE(original->predicted_covariance);
        ASSERT_TRUE(rotated->predicted_covariance);
        EXPECT_EQ(original->predicted_armor_number, rotated->predicted_armor_number);
        EXPECT_NEAR(cv::norm(*original->predicted_position_pitch_m -
                             *rotated->predicted_position_pitch_m), 0, 1e-8);
        EXPECT_NEAR(cv::norm(cv::Mat(*original->predicted_covariance -
                                    *rotated->predicted_covariance)), 0, 1e-9);
    }

    TEST(AimSolverTest, LeavesCovarianceEmptyWithoutBallisticPrediction) {
        const AimSolver solver({});
        VehicleState state;
        state.center_m = {4, 0, 0.2};
        state.yaw_rad = std::numbers::pi;
        const auto solution = solver.solve_vehicle(std::nullopt, track_from(state), {}, 0.03);
        ASSERT_TRUE(solution);
        EXPECT_FALSE(solution->predicted_armor_number);
        EXPECT_FALSE(solution->predicted_covariance);
    }
    TEST(AimSolverTest, BallisticsUseGravityAlignedReferenceFrameWhenPitched) {
        AimSolverConfig config;
        config.projectile_speed_mps = 20.0;
        config.air_resistance_coefficient_per_m = 0.0;
        const AimSolver solver(config);
        const double pitch = 0.4;
        const cv::Matx33d rotation_reference_pitch(
            std::cos(pitch), 0, -std::sin(pitch),
            0, 1, 0,
            std::sin(pitch), 0, std::cos(pitch));
        const cv::Vec3d target_reference{10, 0, 0};
        const cv::Vec3d target_camera = rotation_reference_pitch.t() * target_reference;

        const auto level = solver.solve(target_reference);
        const auto pitched = solver.solve(target_camera, {0, 0, 0}, 0, rotation_reference_pitch);
        ASSERT_TRUE(level);
        ASSERT_TRUE(pitched);
        ASSERT_TRUE(level->ballistic_yaw_pitch_reference_rad);
        ASSERT_TRUE(pitched->ballistic_yaw_pitch_reference_rad);
        EXPECT_NEAR((*pitched->ballistic_yaw_pitch_reference_rad)[0],
                    (*level->ballistic_yaw_pitch_reference_rad)[0], 1e-9);
        EXPECT_NEAR((*pitched->ballistic_yaw_pitch_reference_rad)[1],
                    (*level->ballistic_yaw_pitch_reference_rad)[1], 1e-9);
        EXPECT_NEAR(*pitched->flight_time_s, *level->flight_time_s, 1e-9);
        EXPECT_NEAR(*pitched->ballistic_pitch_offset_rad,
                    *level->ballistic_pitch_offset_rad, 1e-9);

        VehicleState state;
        state.center_m = {10, 0, 0};
        state.yaw_rad = std::numbers::pi;
        const auto level_vehicle = solver.solve_vehicle(
            std::nullopt, track_from(state),
            solver.tracker_transform(cv::Matx33d::eye()), 0.0);
        const auto pitched_vehicle = solver.solve_vehicle(
            std::nullopt, track_from(state),
            solver.tracker_transform(rotation_reference_pitch), 0.0);
        ASSERT_TRUE(level_vehicle);
        ASSERT_TRUE(pitched_vehicle);
        ASSERT_TRUE(level_vehicle->ballistic_yaw_pitch_reference_rad);
        ASSERT_TRUE(pitched_vehicle->ballistic_yaw_pitch_reference_rad);
        EXPECT_NEAR((*pitched_vehicle->ballistic_yaw_pitch_reference_rad)[1],
                    (*level_vehicle->ballistic_yaw_pitch_reference_rad)[1], 1e-9);
        EXPECT_NEAR(*pitched_vehicle->ballistic_pitch_offset_rad,
                    *level_vehicle->ballistic_pitch_offset_rad, 1e-9);
    }

    TEST(AimSolverTest, SolveVehicleClearsLeadAndBallisticsWhenPredictionFails) {
        AimSolverConfig config;
        config.projectile_speed_mps = 15.0;
        const AimSolver solver(config);
        VehicleState state;
        state.center_m = {15, 0, 0};
        state.velocity_mps = {40, 0, 0};
        state.yaw_rad = std::numbers::pi;
        const auto solution = solver.solve_vehicle(
            std::nullopt, track_from(state),
            solver.tracker_transform(cv::Matx33d::eye()), 0.5);
        ASSERT_TRUE(solution);
        EXPECT_FALSE(solution->predicted_armor_number);
        EXPECT_FALSE(solution->predicted_position_pitch_m);
        EXPECT_FALSE(solution->lead_yaw_pitch_muzzle_rad);
        EXPECT_FALSE(solution->prediction_horizon_s);
        EXPECT_FALSE(solution->ballistic_yaw_pitch_reference_rad);
        EXPECT_FALSE(solution->flight_time_s);
        EXPECT_FALSE(solution->ballistic_pitch_offset_rad);
        EXPECT_FALSE(solution->reference_yaw_pitch_rad);
        EXPECT_FALSE(solution->gimbal_delta_yaw_pitch_rad);
    }

    TEST(AimSolverTest, ComputesCompensatedGimbalDeltaAndReferenceAttitude) {
        AimSolverConfig config;
        config.projectile_speed_mps = 25.0;
        config.position_pitch_muzzle_m = {0.1, 0.0, 0.0};
        const AimSolver solver(config);
        const double yaw_ref = 0.6;
        const double pitch_ref = 0.15;
        const cv::Matx33d rz(
            std::cos(yaw_ref), -std::sin(yaw_ref), 0,
            std::sin(yaw_ref), std::cos(yaw_ref), 0,
            0, 0, 1);
        const cv::Matx33d ry(
            std::cos(-pitch_ref), 0, std::sin(-pitch_ref),
            0, 1, 0,
            -std::sin(-pitch_ref), 0, std::cos(-pitch_ref));
        const cv::Matx33d rotation_reference_pitch = rz * ry;
        const auto solution = solver.solve(
            {4.0, 0.4, 0.1}, {0.0, 1.5, 0.0}, 0.02, rotation_reference_pitch);
        ASSERT_TRUE(solution);
        ASSERT_TRUE(solution->reference_yaw_pitch_rad);
        ASSERT_TRUE(solution->gimbal_delta_yaw_pitch_rad);
        ASSERT_TRUE(solution->ballistic_yaw_pitch_reference_rad);
        EXPECT_NEAR((*solution->reference_yaw_pitch_rad)[0], yaw_ref, 1e-6);
        EXPECT_NEAR((*solution->reference_yaw_pitch_rad)[1], pitch_ref, 1e-6);
        const double expected_yaw_delta = std::remainder(
            (*solution->ballistic_yaw_pitch_reference_rad)[0] - yaw_ref,
            2.0 * std::numbers::pi);
        const double expected_pitch_delta =
            (*solution->ballistic_yaw_pitch_reference_rad)[1] - pitch_ref;
        EXPECT_NEAR((*solution->gimbal_delta_yaw_pitch_rad)[0], expected_yaw_delta, 1e-6);
        EXPECT_NEAR((*solution->gimbal_delta_yaw_pitch_rad)[1], expected_pitch_delta, 1e-6);
        // 补偿后的相对误差角应大于纯静态观测角（包含提前量与弹道抬角）
        EXPECT_GT((*solution->gimbal_delta_yaw_pitch_rad)[0], solution->observation_yaw_pitch_rad[0]);
        EXPECT_GT((*solution->gimbal_delta_yaw_pitch_rad)[1], solution->observation_yaw_pitch_rad[1]);
    }

    TEST(FireControllerTest, RequiresObservedFreshStableAndAlignedSolution) {
        FireControlConfig config;
        config.enabled = true;
        config.judge_distance_m = 3.0;
        config.near_tolerance_rad = 0.08;
        config.far_tolerance_rad = 0.03;
        config.max_image_age_s = 0.10;
        FireController controller(config);

        FireControlInput input;
        input.observed = true;
        input.solution_valid = true;
        input.track_id = 7;
        input.image_age_s = 0.02;
        input.target_distance_m = 2.0;
        input.ballistic_yaw_pitch_rad = {0.5, 0.1};
        input.current_yaw_pitch_rad = {0.46, 0.12};

        // 首帧尚未建立稳定性历史，不允许发射
        EXPECT_FALSE(controller.evaluate(input));
        // 第二帧稳定且在近距容差内，允许发射
        EXPECT_TRUE(controller.evaluate(input));

        // 远距切换到更严格容差，当前误差不允许发射
        input.target_distance_m = 4.0;
        EXPECT_FALSE(controller.evaluate(input));
        input.current_yaw_pitch_rad = {0.48, 0.11};
        EXPECT_TRUE(controller.evaluate(input));

        // 指令大幅跳变时不允许发射
        input.ballistic_yaw_pitch_rad = {0.8, 0.1};
        input.current_yaw_pitch_rad = {0.78, 0.11};
        EXPECT_FALSE(controller.evaluate(input));
        EXPECT_EQ(controller.status().reason, "UNSTABLE");
        EXPECT_TRUE(controller.evaluate(input));

        // 真正切换整车时仍需重新建立稳定历史
        input.track_id = 8;
        EXPECT_FALSE(controller.evaluate(input));
        EXPECT_EQ(controller.status().reason, "WARMUP");
        EXPECT_TRUE(controller.evaluate(input));

        // 整车丢失后即使沿用原单板 ID 重建 也不能继承火控历史
        input.solution_valid = false;
        EXPECT_FALSE(controller.evaluate(input));
        input.solution_valid = true;
        EXPECT_FALSE(controller.evaluate(input));
        EXPECT_EQ(controller.status().reason, "WARMUP");
        EXPECT_TRUE(controller.evaluate(input));

        // 图像过期时重置状态且不允许发射 恢复后需重新建立两帧稳定历史
        input.image_age_s = 0.15;
        EXPECT_FALSE(controller.evaluate(input));
        input.image_age_s = 0.02;
        EXPECT_FALSE(controller.evaluate(input));
        EXPECT_TRUE(controller.evaluate(input));
    }

    TEST(FireControllerTest, PreservesHistoryAcrossVehiclePlateSwitches) {
        FireController controller(FireControlConfig{});
        FireControlInput input;
        input.image_age_s = 0.02;
        input.target_distance_m = 3.0;
        input.ballistic_yaw_pitch_rad = {0.5, 0.1};
        input.current_yaw_pitch_rad = input.ballistic_yaw_pitch_rad;

        VehicleState truth;
        truth.center_m = {3, 0.2, 0};
        std::optional<VehicleTrack> track;
        const auto start = TrackerClock::time_point{} + std::chrono::seconds{1};
        for (int frame = 0; frame < 5; ++frame) {
            SCOPED_TRACE(frame);
            const auto number = static_cast<std::size_t>(frame > 0 ? frame - 1 : 0);
            const auto armor = generate_vehicle_armor(truth, number);
            TrackedTarget selected;
            selected.track_id = 7 + number;
            selected.observed = true;
            selected.last_armor.detection.label = "three";
            selected.last_armor.detection.color = "red";
            selected.last_armor.position_camera_m = armor.position_m;
            cv::Rodrigues(armor.rotation_reference_armor, selected.last_armor.rotation_vector);
            track = track_vehicle(track, selected, {selected.last_armor}, {}, {4},
                                  start + std::chrono::milliseconds{20 * frame},
                                  0.4, std::chrono::milliseconds{150});
            ASSERT_TRUE(track);
            ASSERT_TRUE(track->observed);
            EXPECT_EQ(track->vehicle_id, 7U);
            EXPECT_EQ(track->armor_number, number);

            // 固定有效瞄准输入 只验证换板身份不会清空火控历史
            input.track_id = track->vehicle_id;
            input.observed = track->observed;
            input.solution_valid = true;
            EXPECT_EQ(controller.evaluate(input), frame > 0);
            EXPECT_EQ(controller.status().reason, frame > 0 ? "READY" : "WARMUP");
        }
    }

    TEST(FireControllerTest, AllowsSingleMissedFrameAndRecoversImmediately) {
        FireControlConfig config;
        config.enabled = true;
        config.judge_distance_m = 3.0;
        config.near_tolerance_rad = 0.08;
        config.far_tolerance_rad = 0.03;
        config.max_image_age_s = 0.10;
        FireController controller(config);

        FireControlInput input;
        input.observed = false;
        input.solution_valid = true;
        input.track_id = 7;
        input.image_age_s = 0.02;
        input.target_distance_m = 2.0;
        input.ballistic_yaw_pitch_rad = {0.5, 0.1};
        input.current_yaw_pitch_rad = {0.5, 0.1};

        // 从未观测到的新目标不允许发射
        EXPECT_FALSE(controller.evaluate(input));
        EXPECT_EQ(controller.status().reason, "UNOBSERVED");
        EXPECT_FALSE(controller.evaluate(input));

        // 仅观测到 1 帧后立刻漏检 尚未稳定也不允许发射
        input.observed = true;
        EXPECT_FALSE(controller.evaluate(input));
        EXPECT_EQ(controller.status().reason, "WARMUP");
        input.observed = false;
        EXPECT_FALSE(controller.evaluate(input));
        EXPECT_EQ(controller.status().reason, "WARMUP");

        // 连续 2 帧稳定观测后允许发射
        input.observed = true;
        EXPECT_TRUE(controller.evaluate(input));
        EXPECT_TRUE(controller.status().permitted);
        EXPECT_EQ(controller.status().reason, "READY");

        // 漏检第 1 帧在预测平稳且到位时仍允许发射
        input.observed = false;
        input.ballistic_yaw_pitch_rad = {0.52, 0.1};
        input.current_yaw_pitch_rad = {0.51, 0.1};
        EXPECT_TRUE(controller.evaluate(input));
        EXPECT_EQ(controller.status().reason, "PRED GRACE");
        EXPECT_EQ(controller.status().missed_frames, 1u);

        // 连续漏检第 2 帧停止发射 但保留轨迹历史
        input.ballistic_yaw_pitch_rad = {0.54, 0.1};
        input.current_yaw_pitch_rad = {0.53, 0.1};
        EXPECT_FALSE(controller.evaluate(input));
        EXPECT_EQ(controller.status().reason, "MISSED LIMIT");
        EXPECT_EQ(controller.status().missed_frames, 2u);

        // 恢复观测且指令平稳时当帧即可恢复发射
        input.observed = true;
        input.ballistic_yaw_pitch_rad = {0.55, 0.1};
        input.current_yaw_pitch_rad = {0.54, 0.1};
        EXPECT_TRUE(controller.evaluate(input));
        EXPECT_EQ(controller.status().reason, "READY");
        EXPECT_EQ(controller.status().missed_frames, 0u);

        // 漏检期间若复现大幅跳变 恢复观测当帧仍阻止发射 下一帧平稳后再发射
        input.observed = false;
        EXPECT_TRUE(controller.evaluate(input));
        input.observed = false;
        EXPECT_FALSE(controller.evaluate(input));
        input.observed = true;
        input.ballistic_yaw_pitch_rad = {0.9, 0.1};
        input.current_yaw_pitch_rad = {0.9, 0.1};
        EXPECT_FALSE(controller.evaluate(input));
        EXPECT_TRUE(controller.evaluate(input));
    }

    TEST(FireControllerTest, UsesCurrentAttitudeAndRequiresFreshFeedback) {
        FireController controller(FireControlConfig{});
        FireControlInput input;
        input.observed = true;
        input.solution_valid = true;
        input.track_id = 1;
        input.image_age_s = 0.02;
        input.target_distance_m = 4.0;
        input.ballistic_yaw_pitch_rad = {0.5, 0.1};
        input.current_yaw_pitch_rad = {0.5, 0.1};
        EXPECT_FALSE(controller.evaluate(input));
        EXPECT_TRUE(controller.evaluate(input));

        // 图像与目标指令不变 最新反馈已转离目标时必须禁止发射
        input.current_yaw_pitch_rad = {0.7, 0.1};
        EXPECT_FALSE(controller.evaluate(input));
        input.current_yaw_pitch_rad = {0.5, 0.2};
        EXPECT_FALSE(controller.evaluate(input));
        input.current_yaw_pitch_rad = {0.5, 0.1};
        EXPECT_TRUE(controller.evaluate(input));

        input.current_yaw_pitch_rad.reset();
        EXPECT_FALSE(controller.evaluate(input));
        input.current_yaw_pitch_rad = {0.5, 0.1};
        EXPECT_FALSE(controller.evaluate(input));
        EXPECT_TRUE(controller.evaluate(input));

        // 跨越正负 pi 时按最短角差判断到位
        input.ballistic_yaw_pitch_rad = {std::numbers::pi - 0.01, 0.1};
        input.current_yaw_pitch_rad = {-std::numbers::pi + 0.01, 0.1};
        EXPECT_FALSE(controller.evaluate(input));
        EXPECT_TRUE(controller.evaluate(input));
    }

    TEST(AimSolverTest, AppliesDelayTimeAndStaticOffsets) {
        AimSolverConfig base_config;
        base_config.projectile_speed_mps = 25.0;
        base_config.air_resistance_coefficient_per_m = 0.0;
        const AimSolver base_solver(base_config);

        AimSolverConfig offset_config = base_config;
        offset_config.delay_time_s = 0.05;
        offset_config.yaw_offset_rad = 0.03;
        offset_config.pitch_offset_rad = -0.02;
        const AimSolver offset_solver(offset_config);

        // 线性目标下发弹延时等效于增加预测时长，静态偏置直接叠加到输出角度
        const cv::Vec3d position{4.0, 0.0, 0.0};
        const cv::Vec3d velocity{0.0, 2.0, 0.0};
        const auto base_with_extra_age = base_solver.solve(position, velocity, 0.07);
        const auto with_delay_and_offset = offset_solver.solve(position, velocity, 0.02);
        ASSERT_TRUE(base_with_extra_age && base_with_extra_age->ballistic_yaw_pitch_reference_rad);
        ASSERT_TRUE(with_delay_and_offset &&
                    with_delay_and_offset->ballistic_yaw_pitch_reference_rad);
        EXPECT_NEAR(*with_delay_and_offset->prediction_horizon_s,
                    *base_with_extra_age->prediction_horizon_s, 1e-6);
        EXPECT_NEAR((*with_delay_and_offset->predicted_position_pitch_m)[1],
                    (*base_with_extra_age->predicted_position_pitch_m)[1], 1e-6);
        EXPECT_NEAR((*with_delay_and_offset->ballistic_yaw_pitch_reference_rad)[0],
                    (*base_with_extra_age->ballistic_yaw_pitch_reference_rad)[0] + 0.03, 1e-6);
        EXPECT_NEAR((*with_delay_and_offset->ballistic_yaw_pitch_reference_rad)[1],
                    (*base_with_extra_age->ballistic_yaw_pitch_reference_rad)[1] - 0.02, 1e-6);
        EXPECT_NEAR((*with_delay_and_offset->gimbal_delta_yaw_pitch_rad)[0],
                    (*base_with_extra_age->gimbal_delta_yaw_pitch_rad)[0] + 0.03, 1e-6);
        EXPECT_NEAR((*with_delay_and_offset->gimbal_delta_yaw_pitch_rad)[1],
                    (*base_with_extra_age->gimbal_delta_yaw_pitch_rad)[1] - 0.02, 1e-6);
        EXPECT_NEAR(*with_delay_and_offset->ballistic_pitch_offset_rad,
                    *base_with_extra_age->ballistic_pitch_offset_rad, 1e-6);

        // 整车解算中发弹延时与静态偏置均只生效一次
        VehicleTrack vehicle;
        vehicle.armor_number = 0;
        vehicle.state.center_m = {4.2, 0.0, 0.0};
        vehicle.state.velocity_mps = {0.0, 1.5, 0.0};
        vehicle.state.yaw_rad = std::numbers::pi;
        vehicle.state.yaw_rate_radps = 0.0;
        vehicle.state.sampled_at = std::chrono::steady_clock::time_point{
            std::chrono::seconds{10}};
        const auto transform = base_solver.tracker_transform(cv::Matx33d::eye());
        const auto base_vehicle =
            base_solver.solve_vehicle(std::nullopt, vehicle, transform, 0.07);
        const auto offset_vehicle =
            offset_solver.solve_vehicle(std::nullopt, vehicle, transform, 0.02);
        ASSERT_TRUE(base_vehicle && base_vehicle->ballistic_yaw_pitch_reference_rad);
        ASSERT_TRUE(offset_vehicle && offset_vehicle->ballistic_yaw_pitch_reference_rad);
        EXPECT_NEAR(*offset_vehicle->prediction_horizon_s,
                    *base_vehicle->prediction_horizon_s, 1e-6);
        EXPECT_NEAR((*offset_vehicle->ballistic_yaw_pitch_reference_rad)[0],
                    (*base_vehicle->ballistic_yaw_pitch_reference_rad)[0] + 0.03, 1e-6);
        EXPECT_NEAR((*offset_vehicle->ballistic_yaw_pitch_reference_rad)[1],
                    (*base_vehicle->ballistic_yaw_pitch_reference_rad)[1] - 0.02, 1e-6);
        EXPECT_NEAR((*offset_vehicle->gimbal_delta_yaw_pitch_rad)[0],
                    (*base_vehicle->gimbal_delta_yaw_pitch_rad)[0] + 0.03, 1e-6);
        EXPECT_NEAR((*offset_vehicle->gimbal_delta_yaw_pitch_rad)[1],
                    (*base_vehicle->gimbal_delta_yaw_pitch_rad)[1] - 0.02, 1e-6);

        // 非法发弹延时或非有限静态偏置必须拒绝构造
        AimSolverConfig invalid = base_config;
        invalid.delay_time_s = -0.01;
        EXPECT_THROW(AimSolver{invalid}, std::invalid_argument);
        invalid = base_config;
        invalid.yaw_offset_rad = std::numeric_limits<double>::quiet_NaN();
        EXPECT_THROW(AimSolver{invalid}, std::invalid_argument);
        invalid = base_config;
        invalid.pitch_offset_rad = std::numeric_limits<double>::infinity();
        EXPECT_THROW(AimSolver{invalid}, std::invalid_argument);
    }
} // namespace auto_aim

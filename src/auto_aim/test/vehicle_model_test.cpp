#include "tracker/vehicle_model.hpp"

#include <chrono>
#include <cmath>
#include <numbers>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/calib3d.hpp>

using namespace std::chrono_literals;

namespace auto_aim {
    namespace {
        constexpr double kTilt = 15.0 * std::numbers::pi / 180.0;

        VehicleObservation observation_from(const VehicleArmor &armor) {
            return {armor.position_m, armor.yaw_rad,
                    armor.rotation_reference_armor * cv::Vec3d(1, 0, 0),
                    armor.rotation_reference_armor};
        }

        cv::Matx33d rotation_z(double yaw) {
            return {std::cos(yaw), -std::sin(yaw), 0,
                    std::sin(yaw), std::cos(yaw), 0, 0, 0, 1};
        }

        cv::Matx33d rotation_y(double pitch) {
            return {std::cos(pitch), 0, std::sin(pitch), 0, 1, 0,
                    -std::sin(pitch), 0, std::cos(pitch)};
        }

        // 由参考系中的真实板位生成某一帧的相机观测
        ArmorPose armor_from(const VehicleArmor &armor, const TrackerFrameTransform &transform,
                             const char *label = "three", const char *color = "red") {
            const cv::Matx33d rotation_reference_camera =
                transform.rotation_reference_imu * transform.rotation_imu_camera;
            const cv::Vec3d origin =
                transform.rotation_reference_imu * transform.position_imu_camera_m;
            ArmorPose pose;
            pose.position_camera_m = rotation_reference_camera.t() * (armor.position_m - origin);
            cv::Rodrigues(rotation_reference_camera.t() * armor.rotation_reference_armor,
                          pose.rotation_vector);
            pose.detection.label = label;
            pose.detection.color = color;
            return pose;
        }

        // 选择法向朝向相机原点的板 模拟只有一块板可见
        std::size_t visible_armor_number(const std::vector<VehicleArmor> &armors,
                                         const cv::Vec3d &center) {
            const double bearing = std::atan2(center[1], center[0]);
            std::size_t best = 0;
            double best_delta = std::numbers::pi;
            for (const auto &armor : armors) {
                const double delta = std::abs(std::remainder(armor.yaw_rad - bearing,
                                                             2 * std::numbers::pi));
                if (delta < best_delta) {
                    best = armor.number;
                    best_delta = delta;
                }
            }
            return best;
        }
    }

    TEST(VehicleModelTest, ConvertsArmorPoseIntoReferenceObservation) {
        ArmorPose armor;
        armor.position_camera_m = {2, 0.2, 0.1};
        armor.rotation_vector = {0, 0, std::numbers::pi / 2};
        TrackerFrameTransform transform;
        transform.position_imu_camera_m = {0.1, 0, 0};
        const auto observed = vehicle_observation(armor, transform);
        EXPECT_NEAR(observed.position_m[0], 2.1, 1e-9);
        EXPECT_NEAR(observed.position_m[1], 0.2, 1e-9);
        EXPECT_NEAR(observed.yaw_rad, std::numbers::pi / 2, 1e-9);
        EXPECT_NEAR(cv::norm(observed.normal_reference - cv::Vec3d(0, 1, 0)), 0, 1e-9);
    }

    TEST(VehicleModelTest, GeneratesFourCoplanarArmorCentersAndFixedTilt) {
        VehicleState state;
        state.center_m = {1, 2, 3};
        state.radius_forward_m = 0.2;
        state.radius_lateral_m = 0.2;
        state.yaw_rad = 0.37;
        const auto armors = generate_vehicle_armors(state);
        ASSERT_EQ(armors.size(), 4U);
        for (std::size_t i = 0; i < armors.size(); ++i) {
            const auto &armor = armors[i];
            EXPECT_NEAR(std::remainder(armor.yaw_rad - state.yaw_rad -
                        std::numbers::pi * static_cast<double>(i) / 2,
                        2 * std::numbers::pi), 0, 1e-9);
            EXPECT_NEAR(armor.position_m[2], state.center_m[2], 1e-12);
            const cv::Vec3d radial(std::cos(armor.yaw_rad), std::sin(armor.yaw_rad), 0);
            const cv::Vec3d normal = armor.rotation_reference_armor * cv::Vec3d(1, 0, 0);
            EXPECT_NEAR(normal.dot(radial), std::cos(kTilt), 1e-9);
            EXPECT_NEAR(normal.dot(cv::Vec3d(0, 0, 1)), std::sin(kTilt), 1e-9);
        }
    }

    TEST(VehicleModelTest, GeneratesSeparateForwardAndLateralRadii) {
        VehicleState state;
        state.center_m = {1, 2, 0};
        state.radius_forward_m = 0.24;
        state.radius_lateral_m = 0.17;
        state.yaw_rad = 0.37;
        const auto armors = generate_vehicle_armors(state);
        ASSERT_EQ(armors.size(), 4U);
        // 0 号和 2 号板在前后方向 1 号和 3 号板在左右方向
        EXPECT_NEAR(cv::norm(armors[0].position_m - state.center_m), 0.24, 1e-12);
        EXPECT_NEAR(cv::norm(armors[2].position_m - state.center_m), 0.24, 1e-12);
        EXPECT_NEAR(cv::norm(armors[1].position_m - state.center_m), 0.17, 1e-12);
        EXPECT_NEAR(cv::norm(armors[3].position_m - state.center_m), 0.17, 1e-12);
    }

    TEST(VehicleModelTest, GimbalRotationKeepsReferenceObservationAndVelocity) {
        // IMU 在 pitch 轴上 云台转动会改变 IMU 姿态 但不应改变参考系中的同一物理目标
        VehicleState state;
        state.center_m = {3.0, 0.4, 1.0};
        state.radius_forward_m = 0.2;
        state.radius_lateral_m = 0.2;
        state.yaw_rad = 0.3;
        const auto armors = generate_vehicle_armors(state);
        TrackerFrameTransform first;
        TrackerFrameTransform second;
        second.rotation_reference_imu = rotation_y(0.35);
        second.position_imu_camera_m = {0.12, 0.0, 0.025};
        const auto first_observation = vehicle_observation(
            armor_from(armors[2], first), first);
        const auto second_observation = vehicle_observation(
            armor_from(armors[2], second), second);
        EXPECT_NEAR(cv::norm(first_observation.position_m - second_observation.position_m),
                    0, 1e-9);
        EXPECT_NEAR(cv::norm(first_observation.normal_reference -
                             second_observation.normal_reference), 0, 1e-9);

        TrackedTarget selected;
        selected.track_id = 1;
        selected.observed = true;
        selected.last_armor = armor_from(armors[2], first);
        selected.last_armor.detection.label = "three";
        selected.last_armor.detection.color = "red";
        const auto start = std::chrono::steady_clock::time_point{} + 1s;
        const auto initialized = track_vehicle(
            std::nullopt, selected, {selected.last_armor},
            first, {4, 0.2}, start, 0.4, 150ms);
        ASSERT_TRUE(initialized);
        selected.last_armor = armor_from(armors[2], second);
        const auto updated = track_vehicle(
            initialized, selected, {selected.last_armor},
            second, {4, 0.2}, start + 10ms, 0.4, 150ms);
        ASSERT_TRUE(updated);
        EXPECT_NEAR(cv::norm(updated->state.velocity_mps), 0, 0.05);
        EXPECT_NEAR(cv::norm(updated->state.center_m - initialized->state.center_m),
                    0, 0.005);
    }

    TEST(VehicleModelTest, InitializesAndUpdatesWholeVehicleFromSelectedTrack) {
        TrackedTarget selected;
        selected.track_id = 7;
        selected.observed = true;
        selected.last_armor.detection.label = "three";
        selected.last_armor.detection.color = "red";
        selected.last_armor.position_camera_m = {2.2, 0, 0};
        cv::Rodrigues(rotation_y(-kTilt), selected.last_armor.rotation_vector);
        selected.filtered_position_camera_m = selected.last_armor.position_camera_m;
        const auto start = std::chrono::steady_clock::time_point{} + 1s;
        const auto first = track_vehicle(std::nullopt, selected, {selected.last_armor}, {},
                                         {4, 0.2}, start, 0.4, 150ms);
        ASSERT_TRUE(first);
        EXPECT_NEAR(first->state.center_m[0], 2.0, 1e-9);
        selected.last_armor.position_camera_m = {2.2 * std::cos(0.1),
                                                  2.2 * std::sin(0.1), 0};
        cv::Rodrigues(rotation_z(0.1) * rotation_y(-kTilt),
                      selected.last_armor.rotation_vector);
        selected.filtered_position_camera_m = selected.last_armor.position_camera_m;
        const auto second = track_vehicle(first, selected, {selected.last_armor}, {},
                                          {4, 0.2}, start + 100ms, 0.4, 150ms);
        ASSERT_TRUE(second);
        EXPECT_EQ(second->selected_track_id, 7U);
        EXPECT_NEAR(second->state.yaw_rad, 0.1, 0.01);
        EXPECT_NEAR(cv::norm(second->state.center_m -
                             cv::Vec3d(2.0 * std::cos(0.1),
                                       2.0 * std::sin(0.1), 0)),
                    0, 0.03);
    }

    TEST(VehicleModelTest, FitsCenterAndYawFromAssociatedPlatePositionsAndNormals) {
        VehicleState estimate;
        estimate.center_m = {2, 0, 0};
        estimate.radius_forward_m = 0.2;
        estimate.radius_lateral_m = 0.2;
        estimate.sampled_at = std::chrono::steady_clock::time_point{} + 1s;
        VehicleState actual = estimate;
        actual.center_m = {2.1, 0.02, 0};
        actual.yaw_rad = 0.05;
        const auto armors = generate_vehicle_armors(actual);
        const std::vector<VehicleObservation> observations{
            observation_from(armors[2]), observation_from(armors[0])};
        const auto matches = associate_vehicle_armors(estimate, observations, 0.2, 0.2);
        ASSERT_EQ(matches.size(), 2U);
        const auto updated = update_vehicle(estimate, observations, matches,
                                            estimate.sampled_at + 100ms, 1.0, 1.0);
        EXPECT_NEAR(cv::norm(updated.center_m - actual.center_m), 0, 1e-9);
        EXPECT_NEAR(updated.yaw_rad, actual.yaw_rad, 1e-9);
        EXPECT_NEAR(updated.pitch_rad, actual.pitch_rad, 1e-9);
        EXPECT_NEAR(updated.roll_rad, actual.roll_rad, 1e-9);
        EXPECT_NEAR(updated.velocity_mps[0], 1, 1e-9);
        EXPECT_NEAR(updated.yaw_rate_radps, 0.5, 1e-9);
        EXPECT_EQ(generate_vehicle_armors(updated).size(), 4U);
    }

    TEST(VehicleModelTest, EstimatesForwardAndLateralRadiiFromTwoPlates) {
        VehicleState truth;
        truth.center_m = {2.0, 0.3, 0};
        truth.radius_forward_m = 0.24;
        truth.radius_lateral_m = 0.17;
        truth.yaw_rad = 0.4;
        truth.sampled_at = std::chrono::steady_clock::time_point{} + 1s;
        const auto truth_armors = generate_vehicle_armors(truth);

        // 前后板和左右板同时可见 中心与两个半径可联立求解
        VehicleState estimate = truth;
        estimate.radius_forward_m = 0.2;
        estimate.radius_lateral_m = 0.2;
        const std::vector<VehicleObservation> observations{
            observation_from(truth_armors[0]), observation_from(truth_armors[1])};
        for (int frame = 0; frame < 30; ++frame) {
            const auto associations = associate_vehicle_armors(estimate, observations, 0.5, 0.5);
            ASSERT_EQ(associations.size(), 2U) << "frame " << frame;
            estimate = update_vehicle(estimate, observations, associations,
                                      estimate.sampled_at + 10ms, 1.0, 0.0);
        }
        EXPECT_NEAR(estimate.radius_forward_m, 0.24, 2e-3);
        EXPECT_NEAR(estimate.radius_lateral_m, 0.17, 2e-3);
        EXPECT_NEAR(cv::norm(estimate.center_m - truth.center_m), 0, 2e-3);
    }

    // 左右两组板与前后两组板可以存在高度差 0 号和 2 号板保持中心高度
    TEST(VehicleModelTest, GeneratesPlateGroupHeightOffset) {
        VehicleState state;
        state.center_m = {1, 2, 0};
        state.radius_forward_m = 0.24;
        state.radius_lateral_m = 0.17;
        state.height_offset_m = 0.06;
        state.yaw_rad = 0.2;
        const auto armors = generate_vehicle_armors(state);
        ASSERT_EQ(armors.size(), 4U);
        EXPECT_NEAR(armors[0].position_m[2], state.center_m[2], 1e-12);
        EXPECT_NEAR(armors[2].position_m[2], state.center_m[2], 1e-12);
        EXPECT_NEAR(armors[1].position_m[2], state.center_m[2] + 0.06, 1e-12);
        EXPECT_NEAR(armors[3].position_m[2], state.center_m[2] + 0.06, 1e-12);
    }

    // 两组板同时可见时 高度差和中心可以联立解出
    TEST(VehicleModelTest, EstimatesHeightOffsetFromBothPlateGroups) {
        VehicleState truth;
        truth.center_m = {2.0, 0.3, 0.2};
        truth.radius_forward_m = 0.24;
        truth.radius_lateral_m = 0.17;
        truth.height_offset_m = 0.06;
        truth.yaw_rad = 0.4;
        truth.sampled_at = std::chrono::steady_clock::time_point{} + 1s;
        const auto truth_armors = generate_vehicle_armors(truth);

        VehicleState estimate = truth;
        estimate.height_offset_m = 0;
        const std::vector<VehicleObservation> observations{
            observation_from(truth_armors[0]), observation_from(truth_armors[1])};
        for (int frame = 0; frame < 30; ++frame) {
            const auto associations = associate_vehicle_armors(estimate, observations, 0.5, 0.5);
            ASSERT_EQ(associations.size(), 2U) << "frame " << frame;
            estimate = update_vehicle(estimate, observations, associations,
                                      estimate.sampled_at + 10ms, 1.0, 0.0);
        }
        EXPECT_NEAR(estimate.height_offset_m, 0.06, 2e-3);
        EXPECT_NEAR(cv::norm(estimate.center_m - truth.center_m), 0, 2e-3);
    }

    // 只看见一组板时高度差不可观测 不能因为单组板而漂移
    TEST(VehicleModelTest, SinglePlateGroupKeepsHeightOffset) {
        VehicleState truth;
        truth.center_m = {2.0, 0.3, 0.2};
        truth.height_offset_m = 0.06;
        truth.sampled_at = std::chrono::steady_clock::time_point{} + 1s;
        const auto truth_armors = generate_vehicle_armors(truth);
        VehicleState estimate = truth;
        const std::vector<VehicleObservation> observations{
            observation_from(truth_armors[0]), observation_from(truth_armors[2])};
        const auto associations = associate_vehicle_armors(estimate, observations, 0.5, 0.5);
        ASSERT_EQ(associations.size(), 2U);
        const auto updated = update_vehicle(estimate, observations, associations,
                                            estimate.sampled_at + 100ms, 1.0, 0.0);
        EXPECT_NEAR(updated.height_offset_m, 0.06, 1e-12);
    }

    // 重投影误差大的板对姿态修正的权重更小 不能把整车 yaw 拉偏
    TEST(VehicleModelTest, DownweightsNoisyObservation) {
        VehicleState truth;
        truth.center_m = {2.0, 0.0, 0};
        truth.radius_forward_m = 0.24;
        truth.radius_lateral_m = 0.17;
        truth.yaw_rad = 0.3;
        truth.sampled_at = std::chrono::steady_clock::time_point{} + 1s;
        const auto truth_armors = generate_vehicle_armors(truth);

        auto clean = observation_from(truth_armors[0]);
        clean.reprojection_rms_px = 0.5;
        // 另一块板姿态偏了 0.5 弧度 并且重投影误差接近门限
        auto noisy = observation_from(truth_armors[1]);
        noisy.rotation_reference_armor =
                rotation_z(0.5) * truth_armors[1].rotation_reference_armor;
        noisy.reprojection_rms_px = 6.0;

        const auto update_with = [&](const std::vector<VehicleObservation> &observations) {
            VehicleState estimate = truth;
            estimate.sampled_at = truth.sampled_at;
            return update_vehicle(estimate, observations,
                                  {{0, 0}, {1, 1}}, truth.sampled_at + 100ms, 1.0, 0.0);
        };
        const auto weighted = update_with({clean, noisy});
        auto equal_noise = noisy;
        equal_noise.reprojection_rms_px = 0.5;
        const auto unweighted = update_with({clean, equal_noise});

        EXPECT_NEAR(weighted.yaw_rad, truth.yaw_rad, 0.05);
        EXPECT_GT(std::abs(unweighted.yaw_rad - truth.yaw_rad), 0.15);
    }

    TEST(VehicleModelTest, ObservedVehicleTiltPropagatesToAllFourArmors) {
        VehicleState actual;
        actual.center_m = {2.0, -0.3, 1.1};
        actual.radius_forward_m = 0.23;
        actual.radius_lateral_m = 0.21;
        actual.yaw_rad = 0.32;
        actual.pitch_rad = 0.12;
        actual.roll_rad = -0.08;
        const auto actual_armors = generate_vehicle_armors(actual);
        VehicleState estimate = actual;
        estimate.pitch_rad = 0;
        estimate.roll_rad = 0;
        estimate.sampled_at = std::chrono::steady_clock::time_point{} + 1s;
        const std::vector<VehicleObservation> observations{
            observation_from(actual_armors[0]), observation_from(actual_armors[2])};
        const auto associations = associate_vehicle_armors(estimate, observations, 0.3, 0.5);
        ASSERT_EQ(associations.size(), 2U);
        const auto updated = update_vehicle(estimate, observations, associations,
                                            estimate.sampled_at + 100ms, 1.0, 0.0);
        EXPECT_NEAR(updated.pitch_rad, actual.pitch_rad, 1e-9);
        EXPECT_NEAR(updated.roll_rad, actual.roll_rad, 1e-9);
        const auto predicted_armors = generate_vehicle_armors(updated);
        for (std::size_t index = 0; index < predicted_armors.size(); ++index) {
            EXPECT_NEAR(cv::norm(predicted_armors[index].position_m -
                                 actual_armors[index].position_m), 0, 1e-9);
            EXPECT_NEAR(cv::norm(predicted_armors[index].rotation_reference_armor *
                                 cv::Vec3d(1, 0, 0) -
                                 actual_armors[index].rotation_reference_armor *
                                 cv::Vec3d(1, 0, 0)), 0, 1e-9);
        }
    }

    TEST(VehicleModelTest, RejectsNonFourArmorLayouts) {
        VehicleState state;
        state.radius_forward_m = 0.2;
        state.radius_lateral_m = 0.2;
        state.armor_count = 3;
        EXPECT_THROW(generate_vehicle_armors(state), std::invalid_argument);
        TrackedTarget selected;
        selected.observed = true;
        EXPECT_THROW(track_vehicle(std::nullopt, selected, {}, {}, {3, 0.2},
                                   std::chrono::steady_clock::time_point{},
                                   0.4, 150ms),
                     std::invalid_argument);
    }

    TEST(VehicleModelTest, PreservesYawContinuityAcrossPi) {
        VehicleState state;
        state.radius_forward_m = 0.2;
        state.radius_lateral_m = 0.2;
        state.yaw_rad = std::numbers::pi - 0.01;
        state.yaw_rate_radps = 1;
        state.sampled_at = std::chrono::steady_clock::time_point{} + 1s;
        const auto predicted = predict_vehicle(state, state.sampled_at + 30ms);
        EXPECT_NEAR(predicted.yaw_rad, std::numbers::pi + 0.02, 1e-9);
        EXPECT_NEAR(unwrap_yaw(-std::numbers::pi + 0.02, state.yaw_rad),
                    std::numbers::pi + 0.02, 1e-9);
        // 观测 yaw 越过 ±π 时仍关联到同一块板
        VehicleState actual = state;
        actual.yaw_rad = -std::numbers::pi + 0.02;
        const auto armors = generate_vehicle_armors(actual);
        const auto matches = associate_vehicle_armors(predicted,
            {observation_from(armors[0])}, 0.4, 0.5);
        ASSERT_EQ(matches.size(), 1U);
        EXPECT_EQ(matches.front().armor_number, 0U);
    }

    TEST(VehicleModelTest, SinglePlateObservationDoesNotPerturbUnobservedGeometry) {
        VehicleState state;
        state.center_m = {2, 0, 0};
        state.radius_forward_m = 0.2;
        state.radius_lateral_m = 0.2;
        state.sampled_at = std::chrono::steady_clock::time_point{} + 1s;
        const auto armor = generate_vehicle_armors(state)[0];
        const auto next = update_vehicle(state, {observation_from(armor)}, {{0, 0}},
                                         state.sampled_at + 100ms, 0.5, 0.0);
        EXPECT_NEAR(next.yaw_rad, state.yaw_rad, 1e-12);
        EXPECT_NEAR(cv::norm(next.center_m - state.center_m), 0, 1e-12);
        EXPECT_NEAR(next.radius_forward_m, state.radius_forward_m, 1e-12);
        EXPECT_NEAR(next.radius_lateral_m, state.radius_lateral_m, 1e-12);
        EXPECT_EQ(generate_vehicle_armors(next).size(), 4U);
    }

    TEST(VehicleModelTest, RejectsSinglePlateCenterSpikeButKeepsYawUpdate) {
        const auto start = std::chrono::steady_clock::time_point{} + 1s;
        const auto sampled_at = start + 33ms;
        VehicleTrack previous;
        previous.state.center_m = {3.0, 0.5, 0};
        previous.state.radius_forward_m = 0.2;
        previous.state.radius_lateral_m = 0.25;
        previous.state.yaw_rad = 0.1;
        previous.state.yaw_rate_radps = 6.0;
        previous.state.sampled_at = start;
        previous.selected_track_id = 1;
        previous.label = "three";
        previous.color = "red";
        previous.last_observed_at = start;
        previous.observed = true;

        const auto predicted = predict_vehicle(previous.state, sampled_at);
        VehicleState actual = predicted;
        actual.yaw_rad += 0.04;
        auto pose = armor_from(generate_vehicle_armors(actual)[0], {});
        pose.position_camera_m += cv::Vec3d(0.38, 0, 0);

        TrackedTarget selected;
        selected.track_id = 2;
        selected.observed = false;
        selected.last_armor.detection.label = "three";
        selected.last_armor.detection.color = "red";

        const auto next = track_vehicle(
            previous, selected, {pose}, {}, {4, 0.2}, sampled_at, 0.4, 150ms,
            8.0, 12.0, 0.08);

        ASSERT_TRUE(next);
        ASSERT_EQ(next->association_count, 1U);
        EXPECT_FALSE(next->center_update_accepted);
        EXPECT_GT(next->association_center_residual_m, next->center_innovation_gate_m);
        EXPECT_NEAR(cv::norm(next->state.center_m - predicted.center_m), 0, 1e-9);
        EXPECT_NEAR(cv::norm(next->state.velocity_mps - previous.state.velocity_mps), 0, 1e-9);
        EXPECT_GT(std::abs(next->state.yaw_rad - predicted.yaw_rad), 1e-4);
        EXPECT_TRUE(next->observed);
    }

    TEST(VehicleModelTest, TracksSpinningVehicleAcrossPlateSwitchAndYawWrap) {
        VehicleState truth;
        truth.center_m = {3.0, 0.5, 0};
        truth.velocity_mps = {0.6, 0.2, 0};
        truth.radius_forward_m = 0.2;
        truth.radius_lateral_m = 0.2;
        truth.yaw_rad = std::numbers::pi - 0.15;
        truth.yaw_rate_radps = 2.5;
        truth.sampled_at = std::chrono::steady_clock::time_point{} + 1s;

        std::optional<VehicleTrack> track;
        std::uint64_t next_track_id = 1;
        std::size_t last_number = 0;
        bool switched = false;
        for (int frame = 0; frame <= 150; ++frame) {
            const auto sampled_at = truth.sampled_at + std::chrono::milliseconds{10 * frame};
            const auto current = predict_vehicle(truth, sampled_at);
            const auto armors = generate_vehicle_armors(current);
            // 每帧只有一块板可见 换板时单板轨迹 id 改变
            const std::size_t number = visible_armor_number(armors, current.center_m);
            if (frame > 0 && number != last_number) switched = true;
            last_number = number;
            TrackedTarget selected;
            selected.track_id = next_track_id;
            selected.observed = true;
            selected.last_armor = armor_from(armors[number], {});
            selected.last_armor.detection.label = "three";
            selected.last_armor.detection.color = "red";
            const auto next = track_vehicle(track, selected, {selected.last_armor},
                                            {}, {4, 0.2}, sampled_at, 0.4, 150ms);
            ASSERT_TRUE(next) << "frame " << frame;
            // 换板时整车状态不重置 中心与观测板位置保持连续
            EXPECT_NEAR(cv::norm(next->state.center_m - current.center_m), 0, 0.12);
            if (frame > 40) {
                // 单板观测下 yaw 以首帧板为零点 因此按 90 度取模比较
                EXPECT_NEAR(std::remainder(next->state.yaw_rad - current.yaw_rad,
                                           std::numbers::pi / 2), 0, 0.06);
                EXPECT_NEAR(next->state.velocity_mps[0], 0.6, 0.2);
            }
            track = next;
            ++next_track_id;
        }
        EXPECT_TRUE(switched) << "测试期间应发生换板";
        ASSERT_TRUE(track);
        EXPECT_NEAR(next_track_id - 1, 151, 0);
    }

    TEST(VehicleModelTest, PredictsThroughShortLossAndResetsOnlyAfterTimeout) {
        VehicleState truth;
        truth.center_m = {2.5, 0, 0};
        truth.velocity_mps = {2.0, 0, 0};
        truth.radius_forward_m = 0.2;
        truth.radius_lateral_m = 0.2;
        truth.yaw_rad = 0;
        truth.sampled_at = std::chrono::steady_clock::time_point{} + 1s;
        const auto armors = generate_vehicle_armors(truth);
        TrackedTarget selected;
        selected.track_id = 3;
        selected.observed = true;
        selected.last_armor = armor_from(armors[0], {});
        selected.last_armor.detection.label = "three";
        selected.last_armor.detection.color = "red";
        auto track = track_vehicle(std::nullopt, selected, {selected.last_armor},
                                   {}, {4, 0.2}, truth.sampled_at, 0.4, 150ms);
        ASSERT_TRUE(track);

        // 80ms 漏检内继续预测且保留整车状态
        auto sampled_at = truth.sampled_at;
        for (int frame = 1; frame <= 8; ++frame) {
            sampled_at = truth.sampled_at + std::chrono::milliseconds{10 * frame};
            const auto predicted = track_vehicle(track, std::nullopt, {},
                                                 {}, {4, 0.2}, sampled_at, 0.4, 150ms);
            ASSERT_TRUE(predicted) << "frame " << frame;
            EXPECT_FALSE(predicted->observed);
            track = predicted;
        }
        // 首次观测未估计出速度 漏检期间只按当前速度外推 不应产生跳变
        EXPECT_NEAR(track->state.center_m[0], truth.center_m[0], 0.12);

        // 恢复观测后沿用同一整车状态
        const auto observed = predict_vehicle(truth, sampled_at + 10ms);
        const auto observed_armors = generate_vehicle_armors(observed);
        selected.last_armor = armor_from(observed_armors[0], {});
        selected.last_armor.detection.label = "three";
        selected.last_armor.detection.color = "red";
        const auto recovered = track_vehicle(track, selected, {selected.last_armor},
                                             {}, {4, 0.2}, sampled_at + 10ms, 0.4, 150ms);
        ASSERT_TRUE(recovered);
        EXPECT_TRUE(recovered->observed);
        EXPECT_NEAR(cv::norm(recovered->state.center_m - observed.center_m), 0, 0.12);

        // 超过丢失超时后丢弃整车状态
        const auto expired = track_vehicle(recovered, std::nullopt, {},
                                           {}, {4, 0.2}, sampled_at + 400ms, 0.4, 150ms);
        EXPECT_FALSE(expired);
    }
} // namespace auto_aim

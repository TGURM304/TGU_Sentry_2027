#include "tracker/vehicle_model.hpp"

#include <chrono>
#include <cmath>
#include <initializer_list>
#include <numbers>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/calib3d.hpp>

using namespace std::chrono_literals;

namespace auto_aim {
    namespace {
        constexpr double kTilt = 15.0 * std::numbers::pi / 180.0;

        VehicleObservation observation_from(const VehicleArmor &armor) {
            const double range_xy = std::hypot(armor.position_m[0], armor.position_m[1]);
            return {armor.position_m, armor.yaw_rad,
                    armor.rotation_reference_armor * cv::Vec3d(1, 0, 0),
                    armor.rotation_reference_armor, 0,
                    std::atan2(armor.position_m[1], armor.position_m[0]),
                    std::atan2(armor.position_m[2], range_xy),
                    cv::norm(armor.position_m), 1.0};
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

        std::vector<ArmorPose> poses_from(const VehicleState &state,
                                         std::initializer_list<std::size_t> numbers) {
            std::vector<ArmorPose> poses;
            for (const auto number : numbers)
                poses.push_back(armor_from(generate_vehicle_armor(state, number), {}));
            return poses;
        }

        std::optional<VehicleTrack> track_frame(const std::optional<VehicleTrack> &previous,
                                                const std::vector<ArmorPose> &poses,
                                                TrackerClock::time_point sampled_at,
                                                VehicleImmUkfConfig config = {}) {
            TrackedTarget selected;
            selected.track_id = 1;
            selected.observed = true;
            selected.last_armor = poses.front();
            return track_vehicle(previous, selected, poses, {}, {4},
                                 sampled_at, 0.4, 150ms, 8.0, 12.0, config);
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
        EXPECT_NEAR(observed.bearing_yaw_rad, std::atan2(0.2, 2.1), 1e-9);
        EXPECT_NEAR(observed.bearing_pitch_rad, std::atan2(0.1, std::hypot(2.1, 0.2)), 1e-9);
        EXPECT_NEAR(observed.distance_m, cv::norm(cv::Vec3d(2.1, 0.2, 0.1)), 1e-9);
        EXPECT_NEAR(observed.alignment,
                    std::abs(observed.normal_reference.dot(observed.position_m) /
                             observed.distance_m),
                    1e-9);
    }

    TEST(VehicleModelTest, AlignmentIsPositiveForEitherFacingDirection) {
        ArmorPose armor;
        armor.position_camera_m = {2, 0, 0};
        TrackerFrameTransform transform;

        armor.rotation_vector = {0, 0, std::numbers::pi};
        const auto facing_camera = vehicle_observation(armor, transform);
        EXPECT_NEAR(facing_camera.alignment, 1.0, 1e-9);

        armor.rotation_vector = {0, 0, 0};
        const auto facing_away = vehicle_observation(armor, transform);
        EXPECT_NEAR(facing_away.alignment, 1.0, 1e-9);
    }

    TEST(VehicleModelTest, PolarMeasurementMatchesCartesian) {
        for (const cv::Vec3d center : {cv::Vec3d(3, 1, 0.2),
                                       cv::Vec3d(-4, 0.001, -0.3),
                                       cv::Vec3d(0.1, -3, 1.5)}) {
            VehicleState state;
            state.center_m = center;
            state.yaw_rad = 2.9;
            state.pitch_rad = 0.3;
            state.roll_rad = -0.2;
            for (const auto &armor : generate_vehicle_armors(state)) {
                const auto observation = vehicle_observation(armor_from(armor, {}), {});
                const double horizontal =
                    observation.distance_m * std::cos(observation.bearing_pitch_rad);
                const cv::Vec3d reconstructed{
                    horizontal * std::cos(observation.bearing_yaw_rad),
                    horizontal * std::sin(observation.bearing_yaw_rad),
                    observation.distance_m * std::sin(observation.bearing_pitch_rad)};
                EXPECT_NEAR(cv::norm(reconstructed - armor.position_m), 0, 1e-12);
            }
        }
    }

    TEST(VehicleModelTest, RecoversBodyEulerAnglesForEveryArmor) {
        for (const double yaw : {-3.14, -1.2, 0.0, 2.1, 3.14})
            for (const double pitch : {-0.5, 0.0, 0.5})
                for (const double roll : {-0.5, 0.0, 0.5}) {
                    VehicleState state;
                    state.yaw_rad = yaw;
                    state.pitch_rad = pitch;
                    state.roll_rad = roll;
                    for (const auto &armor : generate_vehicle_armors(state)) {
                        const auto attitude = vehicle_body_attitude(
                            observation_from(armor), armor.number);
                        EXPECT_NEAR(std::remainder(attitude[0] - yaw,
                                                   2 * std::numbers::pi), 0, 1e-12);
                        EXPECT_NEAR(attitude[1], pitch, 1e-12);
                        EXPECT_NEAR(attitude[2], roll, 1e-12);
                    }
                }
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
            first, {4}, start, 0.4, 150ms);
        ASSERT_TRUE(initialized);
        selected.last_armor = armor_from(armors[2], second);
        const auto updated = track_vehicle(
            initialized, selected, {selected.last_armor},
            second, {4}, start + 10ms, 0.4, 150ms);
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
                                         {4}, start, 0.4, 150ms);
        ASSERT_TRUE(first);
        EXPECT_NEAR(first->state.center_m[0], 2.0, 1e-9);
        selected.last_armor.position_camera_m = {2.2 * std::cos(0.1),
                                                  2.2 * std::sin(0.1), 0};
        cv::Rodrigues(rotation_z(0.1) * rotation_y(-kTilt),
                      selected.last_armor.rotation_vector);
        selected.filtered_position_camera_m = selected.last_armor.position_camera_m;
        const auto second = track_vehicle(first, selected, {selected.last_armor}, {},
                                          {4}, start + 100ms, 0.4, 150ms);
        ASSERT_TRUE(second);
        EXPECT_EQ(second->vehicle_id, 7U);
        EXPECT_NEAR(second->state.yaw_rad, 0.1, 0.01);
        EXPECT_NEAR(cv::norm(second->state.center_m -
                             cv::Vec3d(2.0 * std::cos(0.1),
                                       2.0 * std::sin(0.1), 0)),
                    0, 0.03);
    }

    TEST(VehicleModelTest, ReinitializesIdentityWhenVehicleChanges) {
        VehicleState truth;
        truth.center_m = {3, 0, 0};
        TrackedTarget selected;
        selected.track_id = 7;
        selected.observed = true;
        selected.last_armor = armor_from(generate_vehicle_armor(truth, 0), {});
        const auto start = TrackerClock::time_point{} + 1s;
        const auto first = track_vehicle(std::nullopt, selected, {selected.last_armor},
                                         {}, {4}, start, 0.4, 150ms);
        ASSERT_TRUE(first);
        EXPECT_EQ(first->vehicle_id, 7U);

        selected.track_id = 8;
        selected.last_armor.detection.label = "four";
        const auto next = track_vehicle(first, selected, {selected.last_armor},
                                        {}, {4}, start + 20ms, 0.4, 150ms);
        ASSERT_TRUE(next);
        EXPECT_EQ(next->vehicle_id, 8U);
        EXPECT_EQ(next->label, "four");
    }

    TEST(VehicleModelTest, FitsCenterAndYawFromAssociatedPlatePositionsAndNormals) {
        const auto start = TrackerClock::time_point{} + 1s;
        VehicleState actual;
        actual.center_m = {2, 0, 0};
        auto track = track_frame(std::nullopt, poses_from(actual, {0}), start);
        ASSERT_TRUE(track);
        actual.center_m = {2.1, 0.02, 0};
        actual.yaw_rad = 0.05;
        const auto poses = poses_from(actual, {0, 2});
        for (int frame = 1; frame <= 120; ++frame) {
            track = track_frame(track, poses, start + 20ms * frame);
            ASSERT_TRUE(track) << "frame " << frame;
        }
        EXPECT_EQ(track->association_count, 2U);
        EXPECT_NEAR(cv::norm(track->state.center_m - actual.center_m), 0, 0.015);
        EXPECT_NEAR(track->state.yaw_rad, actual.yaw_rad, 0.015);
    }

    // 半径由目标级几何估计在线微调 配置值只作先验 长时间跟踪后仍应贴近真值
    TEST(VehicleModelTest, KeepsRadiiNearPriorWithTwoPlateUpdates) {
        VehicleState truth;
        truth.center_m = {2.0, 0.3, 0};
        truth.radius_forward_m = 0.24;
        truth.radius_lateral_m = 0.17;
        truth.yaw_rad = 0.4;
        VehicleImmUkfConfig config;
        config.radius_forward_m = truth.radius_forward_m;
        config.radius_lateral_m = truth.radius_lateral_m;
        const auto start = TrackerClock::time_point{} + 1s;
        const auto poses = poses_from(truth, {0, 1});
        std::optional<VehicleTrack> track;
        for (int frame = 0; frame <= 200; ++frame) {
            track = track_frame(track, poses, start + 10ms * frame, config);
            ASSERT_TRUE(track) << "frame " << frame;
            EXPECT_NEAR(track->state.radius_forward_m, truth.radius_forward_m, 1e-3);
            EXPECT_NEAR(track->state.radius_lateral_m, truth.radius_lateral_m, 1e-3);
            EXPECT_NEAR(cv::norm(track->state.center_m - truth.center_m), 0, 0.015);
        }
        EXPECT_EQ(track->association_count, 2U);
        EXPECT_NEAR(cv::norm(track->state.center_m - truth.center_m), 0, 0.015);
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

    // 高度差由目标级几何估计在线微调 换到同组观测时仍应贴近真值
    TEST(VehicleModelTest, KeepsHeightOffsetNearPriorWithBothGroupsAndOneGroup) {
        VehicleState truth;
        truth.center_m = {2.0, 0.3, 0.2};
        truth.radius_forward_m = 0.24;
        truth.radius_lateral_m = 0.17;
        truth.height_offset_m = 0.06;
        truth.yaw_rad = 0.4;
        VehicleImmUkfConfig config;
        config.radius_forward_m = truth.radius_forward_m;
        config.radius_lateral_m = truth.radius_lateral_m;
        config.height_offset_m = truth.height_offset_m;
        const auto start = TrackerClock::time_point{} + 1s;
        const auto poses = poses_from(truth, {0, 1});
        std::optional<VehicleTrack> track;
        for (int frame = 0; frame <= 200; ++frame) {
            track = track_frame(track, poses, start + 10ms * frame, config);
            ASSERT_TRUE(track) << "frame " << frame;
            EXPECT_NEAR(track->state.height_offset_m, truth.height_offset_m, 1e-3);
        }
        EXPECT_NEAR(cv::norm(track->state.center_m - truth.center_m), 0, 0.015);
        const auto same_group = track_frame(track, poses_from(truth, {0, 2}),
                                            track->state.sampled_at + 10ms, config);
        ASSERT_TRUE(same_group);
        EXPECT_EQ(same_group->association_count, 2U);
        EXPECT_NEAR(same_group->state.height_offset_m, truth.height_offset_m, 1e-3);
        EXPECT_NEAR(cv::norm(same_group->state.center_m - truth.center_m), 0, 0.015);
    }

    // 重投影误差大的板对姿态修正的权重更小 不能把整车 yaw 拉偏
    TEST(VehicleModelTest, DownweightsNoisyObservation) {
        VehicleState truth;
        truth.center_m = {2.0, 0.0, 0};
        truth.yaw_rad = 0.3;
        const auto truth_armors = generate_vehicle_armors(truth);
        auto clean = armor_from(truth_armors[0], {});
        clean.reprojection_rms_px = 0.5;
        auto noisy = armor_from(truth_armors[1], {});
        cv::Rodrigues(rotation_z(0.5) * truth_armors[1].rotation_reference_armor,
                      noisy.rotation_vector);
        noisy.reprojection_rms_px = 6.0;
        const auto start = TrackerClock::time_point{} + 1s;
        const auto initial = track_frame(std::nullopt, {clean}, start);
        ASSERT_TRUE(initial);
        const auto weighted = track_frame(initial, {clean, noisy}, start + 100ms);
        noisy.reprojection_rms_px = clean.reprojection_rms_px;
        const auto equal_weight = track_frame(initial, {clean, noisy}, start + 100ms);
        ASSERT_TRUE(weighted);
        ASSERT_TRUE(equal_weight);
        ASSERT_EQ(weighted->association_count, 2U);
        ASSERT_EQ(equal_weight->association_count, 2U);
        EXPECT_LT(std::abs(weighted->state.yaw_rad - truth.yaw_rad),
                  std::abs(equal_weight->state.yaw_rad - truth.yaw_rad));
    }

    TEST(VehicleModelTest, ObservedVehicleTiltPropagatesToAllFourArmors) {
        VehicleState actual;
        actual.center_m = {2.0, -0.3, 1.1};
        actual.yaw_rad = 0.32;
        const auto start = TrackerClock::time_point{} + 1s;
        auto track = track_frame(std::nullopt, poses_from(actual, {0}), start);
        ASSERT_TRUE(track);
        actual.pitch_rad = 0.12;
        actual.roll_rad = -0.08;
        const auto actual_armors = generate_vehicle_armors(actual);
        const auto poses = poses_from(actual, {0, 2});
        for (int frame = 1; frame <= 150; ++frame) {
            track = track_frame(track, poses, start + 20ms * frame);
            ASSERT_TRUE(track) << "frame " << frame;
        }
        EXPECT_EQ(track->association_count, 2U);
        EXPECT_NEAR(track->state.pitch_rad, actual.pitch_rad, 0.025);
        EXPECT_NEAR(track->state.roll_rad, actual.roll_rad, 0.025);
        const auto predicted_armors = generate_vehicle_armors(track->state);
        ASSERT_EQ(predicted_armors.size(), 4U);
        for (std::size_t index = 0; index < predicted_armors.size(); ++index) {
            EXPECT_NEAR(cv::norm(predicted_armors[index].position_m -
                                 actual_armors[index].position_m), 0, 0.02);
            EXPECT_NEAR(cv::norm(predicted_armors[index].rotation_reference_armor *
                                 cv::Vec3d(1, 0, 0) -
                                 actual_armors[index].rotation_reference_armor *
                                 cv::Vec3d(1, 0, 0)), 0, 0.035);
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
        EXPECT_THROW(track_vehicle(std::nullopt, selected, {}, {}, {3},
                                   std::chrono::steady_clock::time_point{},
                                   0.4, 150ms),
                     std::invalid_argument);
    }

    TEST(VehicleModelTest, SelectsOptimalAssignmentOverGreedy) {
        VehicleState state;
        state.center_m = {2, 0, 0};
        const auto armors = generate_vehicle_armors(state);
        const cv::Vec3d direction =
            armors[1].position_m - armors[0].position_m;
        const cv::Vec3d unit_direction = direction / cv::norm(direction);

        auto first = observation_from(armors[0]);
        first.position_m = armors[0].position_m + 0.05 * unit_direction;
        auto second = observation_from(armors[0]);
        second.position_m = armors[0].position_m - 0.1 * unit_direction;

        const auto matches = associate_vehicle_armors(
            state, {first, second}, 0.24, 2.0);

        ASSERT_EQ(matches.size(), 2U);
        std::vector<std::size_t> armor_by_observation(2);
        for (const auto &match : matches)
            armor_by_observation[match.observation_index] = match.armor_number;
        EXPECT_EQ(armor_by_observation[0], 1U);
        EXPECT_EQ(armor_by_observation[1], 0U);
    }

    TEST(VehicleModelTest, LeavesObservationsWithoutValidPairingUnassigned) {
        VehicleState state;
        state.center_m = {2, 0, 0};
        const auto armor = generate_vehicle_armor(state, 0);
        auto valid = observation_from(armor);
        auto unrelated = valid;
        unrelated.position_m += cv::Vec3d(1, 0, 0);

        const auto matches = associate_vehicle_armors(
            state, {valid, unrelated}, 0.3, 1.4);

        ASSERT_EQ(matches.size(), 1U);
        EXPECT_EQ(matches.front().observation_index, 0U);
        EXPECT_EQ(matches.front().armor_number, 0U);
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
        const auto poses = poses_from(state, {0});
        const auto start = TrackerClock::time_point{} + 1s;
        const auto initial = track_frame(std::nullopt, poses, start);
        ASSERT_TRUE(initial);
        const auto next = track_frame(initial, poses, start + 100ms);
        ASSERT_TRUE(next);
        EXPECT_EQ(next->association_count, 1U);
        EXPECT_NEAR(next->state.radius_forward_m, initial->state.radius_forward_m, 1e-12);
        EXPECT_NEAR(next->state.radius_lateral_m, initial->state.radius_lateral_m, 1e-12);
        EXPECT_NEAR(next->state.height_offset_m, initial->state.height_offset_m, 1e-12);
    }

    TEST(VehicleModelTest, ResetsVehicleTrackAfterNisDivergence) {
        const auto start = TrackerClock::time_point{} + 1s;
        VehicleState truth;
        truth.center_m = {3.0, 0.5, 0};
        const auto stable_poses = poses_from(truth, {0});
        TrackedTarget selected;
        selected.track_id = 1;
        selected.observed = true;
        selected.last_armor = stable_poses.front();

        VehicleImmUkfConfig config;
        config.nis_window = 3;
        config.nis_failure_rate = 0.4;
        // 合成观测视为高精度测量 持续 0.6 米偏置应明确超出统计置信区间
        config.angle_measurement_sigma_rad = 0.005;
        config.range_measurement_sigma_ratio = 0.001;
        auto track = track_vehicle(std::nullopt, selected, stable_poses, {},
                                   {4}, start, 0.4, 150ms,
                                   8.0, 12.0, config);
        ASSERT_TRUE(track);

        // 每帧持续注入相对当前估计的横向偏置 固定偏置会被正常滤波吸收
        for (int frame = 1; frame <= 3; ++frame) {
            VehicleState biased = track->state;
            biased.center_m[1] += 0.6;
            const auto outlier_poses = poses_from(biased, {0});
            selected.last_armor = outlier_poses.front();
            track = track_vehicle(track, selected, outlier_poses, {},
                                  {4}, start + 10ms * frame, 0.4, 150ms,
                                  8.0, 12.0, config);
            if (frame < 3) ASSERT_TRUE(track) << "frame " << frame;
        }
        EXPECT_FALSE(track);
        selected.last_armor = stable_poses.front();
        const auto recovered = track_vehicle(track, selected, stable_poses, {},
                                              {4}, start + 40ms, 0.4, 150ms,
                                              8.0, 12.0, config);
        ASSERT_TRUE(recovered);
        EXPECT_NEAR(cv::norm(recovered->state.center_m - truth.center_m), 0, 1e-12);
        EXPECT_DOUBLE_EQ(recovered->filter.nis_failure_rate(), 0);
    }

    TEST(VehicleModelTest, CalibratedGeometryKeepsCenterContinuousAcrossSinglePlateSwitches) {
        VehicleState truth;
        truth.center_m = {3, 0.2, 0.4};
        truth.radius_forward_m = 0.24;
        truth.radius_lateral_m = 0.17;
        truth.height_offset_m = 0.06;
        truth.yaw_rad = 0.4;
        truth.pitch_rad = 0.12;
        truth.roll_rad = -0.08;
        VehicleImmUkfConfig config;
        config.radius_forward_m = truth.radius_forward_m;
        config.radius_lateral_m = truth.radius_lateral_m;
        config.height_offset_m = truth.height_offset_m;
        const auto start = TrackerClock::time_point{} + 1s;
        std::optional<VehicleTrack> track;
        for (int frame = 0; frame <= 80; ++frame) {
            const auto number = static_cast<std::size_t>(frame % 4);
            const auto poses = poses_from(truth, {number});
            TrackedTarget selected;
            selected.track_id = frame + 1;
            selected.observed = true;
            selected.last_armor = poses.front();
            track = track_vehicle(track, selected, poses, {}, {4},
                                  start + frame * 20ms, 0.4, 150ms,
                                  8.0, 12.0, config);
            ASSERT_TRUE(track) << "frame " << frame;
            EXPECT_EQ(track->vehicle_id, 1U);
            EXPECT_EQ(track->armor_number, number);
            EXPECT_NEAR(cv::norm(track->state.center_m - truth.center_m), 0, 0.015);
            EXPECT_DOUBLE_EQ(track->state.radius_forward_m, truth.radius_forward_m);
            EXPECT_DOUBLE_EQ(track->state.radius_lateral_m, truth.radius_lateral_m);
            EXPECT_DOUBLE_EQ(track->state.height_offset_m, truth.height_offset_m);
        }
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
                                            {}, {4}, sampled_at, 0.4, 150ms);
            ASSERT_TRUE(next) << "frame " << frame;
            // 换板时整车状态不重置 中心与观测板位置保持连续
            EXPECT_EQ(next->vehicle_id, 1U);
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
                                   {}, {4}, truth.sampled_at, 0.4, 150ms);
        ASSERT_TRUE(track);

        // 80ms 漏检内继续预测且保留整车状态
        auto sampled_at = truth.sampled_at;
        for (int frame = 1; frame <= 8; ++frame) {
            sampled_at = truth.sampled_at + std::chrono::milliseconds{10 * frame};
            const auto predicted = track_vehicle(track, std::nullopt, {},
                                                 {}, {4}, sampled_at, 0.4, 150ms);
            ASSERT_TRUE(predicted) << "frame " << frame;
            EXPECT_EQ(predicted->vehicle_id, 3U);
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
                                             {}, {4}, sampled_at + 10ms, 0.4, 150ms);
        ASSERT_TRUE(recovered);
        EXPECT_EQ(recovered->vehicle_id, 3U);
        EXPECT_TRUE(recovered->observed);
        EXPECT_NEAR(cv::norm(recovered->state.center_m - observed.center_m), 0, 0.12);

        // 超过丢失超时后丢弃整车状态
        const auto expired = track_vehicle(recovered, std::nullopt, {},
                                           {}, {4}, sampled_at + 400ms, 0.4, 150ms);
        EXPECT_FALSE(expired);
    }

    // 目标前后左右半径与高度差与先验不同时 按板对相对位置在线学习
    TEST(VehicleModelTest, EstimatesTargetGeometryFromPlatePairs) {
        VehicleState truth;
        truth.center_m = {3.0, 0.0, 0.0};
        truth.radius_forward_m = 0.24;
        truth.radius_lateral_m = 0.16;
        truth.height_offset_m = 0.03;
        truth.sampled_at = TrackerClock::now();
        VehicleImmUkfConfig config;
        config.radius_forward_m = 0.2;
        config.radius_lateral_m = 0.2;
        config.height_offset_m = 0.0;

        std::optional<VehicleTrack> track;
        auto sampled_at = truth.sampled_at;
        for (int frame = 0; frame < 150; ++frame) {
            sampled_at += 33ms;
            VehicleState current = truth;
            current.yaw_rad = 0.05 * static_cast<double>(frame);
            current.sampled_at = sampled_at;
            track = track_frame(track, poses_from(current, {0, 1}), sampled_at, config);
            ASSERT_TRUE(track.has_value());
        }
        EXPECT_GT(track->geometry.sample_count, 0u);
        EXPECT_NEAR(track->geometry.parameters[0], truth.radius_forward_m, 0.02);
        EXPECT_NEAR(track->geometry.parameters[1], truth.radius_lateral_m, 0.02);
        EXPECT_NEAR(track->geometry.parameters[2], truth.height_offset_m, 0.01);
    }

    TEST(VehicleModelTest, ReportsGeometryChangeWhenRepeatedRejectsResetPrior) {
        VehicleImmUkfConfig config;
        config.radius_forward_m = 0.21;
        config.radius_lateral_m = 0.19;
        config.height_offset_m = -0.02;
        VehicleGeometry geometry;
        geometry.reset(0.24, 0.18, 0.03);
        // 模拟低置信度估计 使越界板对明确触发拒绝而非被先验吸收
        geometry.information = cv::Matx33d::eye() * 1e-6;
        geometry.information_vector = geometry.information * geometry.parameters;
        geometry.sample_count = 5;
        const auto before = geometry;
        VehicleState outlier;
        outlier.center_m = {3, 0, 0};
        outlier.radius_forward_m = 0.35;
        outlier.radius_lateral_m = 0.34;
        outlier.height_offset_m = 0.12;
        const std::vector<VehicleObservation> observations{
            observation_from(generate_vehicle_armor(outlier, 0)),
            observation_from(generate_vehicle_armor(outlier, 1))};
        const std::vector<VehicleAssociation> associations{{0, 0}, {1, 1}};

        for (int frame = 1; frame <= 30; ++frame) {
            EXPECT_FALSE(accumulate_geometry(
                observations, associations, outlier, config, geometry));
            EXPECT_EQ(geometry.consecutive_rejects, frame);
            EXPECT_EQ(geometry.sample_count, before.sample_count);
            EXPECT_EQ(geometry.parameters, before.parameters);
            EXPECT_EQ(geometry.information, before.information);
            EXPECT_EQ(geometry.information_vector, before.information_vector);
        }
        // 单板不提供几何约束 不计拒绝次数也不提前触发回退
        EXPECT_FALSE(accumulate_geometry(
            {observations.front()}, {{0, 0}}, outlier, config, geometry));
        EXPECT_EQ(geometry.consecutive_rejects, 30);
        EXPECT_TRUE(accumulate_geometry(
            observations, associations, outlier, config, geometry));
        VehicleGeometry prior;
        prior.reset(config.radius_forward_m, config.radius_lateral_m,
                    config.height_offset_m);
        EXPECT_EQ(geometry.parameters, prior.parameters);
        EXPECT_EQ(geometry.information, prior.information);
        EXPECT_EQ(geometry.information_vector, prior.information_vector);
        EXPECT_EQ(geometry.sample_count, 0U);
        EXPECT_EQ(geometry.consecutive_rejects, 0);
    }

    TEST(VehicleModelTest, GeometryResetSynchronizesFilterAndSurvivesSinglePlateAndLoss) {
        VehicleImmUkfConfig config;
        config.radius_forward_m = 0.21;
        config.radius_lateral_m = 0.19;
        config.height_offset_m = -0.02;
        VehicleState learned;
        learned.center_m = {3, 0, 0};
        learned.radius_forward_m = 0.24;
        learned.radius_lateral_m = 0.18;
        learned.height_offset_m = 0.03;
        const auto start = TrackerClock::time_point{} + 1s;
        auto track = track_frame(std::nullopt, poses_from(learned, {0}), start, config);
        ASSERT_TRUE(track);
        track->geometry.reset(learned.radius_forward_m, learned.radius_lateral_m,
                              learned.height_offset_m);
        track->filter.set_geometry(learned.radius_forward_m, learned.radius_lateral_m,
                                   learned.height_offset_m);
        track->state = track->filter.estimate();
        track->geometry.information = cv::Matx33d::eye() * 1e-6;
        track->geometry.information_vector =
            track->geometry.information * track->geometry.parameters;
        track->geometry.sample_count = 5;
        track->geometry.consecutive_rejects = 30;

        VehicleState outlier = track->state;
        outlier.radius_forward_m = 0.35;
        outlier.radius_lateral_m = 0.34;
        outlier.height_offset_m = 0.12;
        track = track_frame(track, poses_from(outlier, {0, 1}), start + 10ms, config);
        ASSERT_TRUE(track);
        ASSERT_EQ(track->association_count, 2U);
        EXPECT_EQ(track->geometry.sample_count, 0U);
        EXPECT_EQ(track->geometry.consecutive_rejects, 0);
        const cv::Vec3d prior{
            config.radius_forward_m, config.radius_lateral_m, config.height_offset_m};
        const auto expect_synchronized = [&](const VehicleTrack &current) {
            EXPECT_EQ(current.geometry.parameters, prior);
            for (const auto &state : {
                     current.state, current.filter.estimate(),
                     current.filter.predict(current.state.sampled_at + 100ms)}) {
                EXPECT_DOUBLE_EQ(state.radius_forward_m, config.radius_forward_m);
                EXPECT_DOUBLE_EQ(state.radius_lateral_m, config.radius_lateral_m);
                EXPECT_DOUBLE_EQ(state.height_offset_m, config.height_offset_m);
            }
        };
        expect_synchronized(*track);

        track = track_frame(track, poses_from(track->state, {0}), start + 20ms, config);
        ASSERT_TRUE(track);
        ASSERT_EQ(track->association_count, 1U);
        expect_synchronized(*track);
        track = track_vehicle(track, std::nullopt, {}, {}, {4}, start + 30ms,
                              0.4, 150ms, 8.0, 12.0, config);
        ASSERT_TRUE(track);
        EXPECT_FALSE(track->observed);
        expect_synchronized(*track);
    }

    // 单板没有相对位置约束 几何保持先验不动
    TEST(VehicleModelTest, KeepsGeometryPriorWhileOnlySinglePlateVisible) {
        VehicleState truth;
        truth.center_m = {3.0, 0.0, 0.0};
        truth.radius_forward_m = 0.24;
        truth.radius_lateral_m = 0.16;
        truth.sampled_at = TrackerClock::now();
        VehicleImmUkfConfig config;
        config.radius_forward_m = 0.2;
        config.radius_lateral_m = 0.2;
        config.height_offset_m = 0.0;

        std::optional<VehicleTrack> track;
        auto sampled_at = truth.sampled_at;
        for (int frame = 0; frame < 60; ++frame) {
            sampled_at += 33ms;
            VehicleState current = truth;
            current.yaw_rad = 0.03 * static_cast<double>(frame);
            current.sampled_at = sampled_at;
            track = track_frame(track, poses_from(current, {0}), sampled_at, config);
            ASSERT_TRUE(track.has_value());
        }
        EXPECT_EQ(track->geometry.sample_count, 0u);
        EXPECT_NEAR(track->geometry.parameters[0], config.radius_forward_m, 1e-9);
        EXPECT_NEAR(track->geometry.parameters[1], config.radius_lateral_m, 1e-9);
        EXPECT_NEAR(track->geometry.parameters[2], config.height_offset_m, 1e-9);
    }
} // namespace auto_aim

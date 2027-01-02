#include "tracker/vehicle_model.hpp"

#include <chrono>
#include <cmath>
#include <initializer_list>
#include <numbers>
#include <random>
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

    // 整车按水平处理 板面法向的水平方向减去板在整车上的方位角就是整车 yaw
    TEST(VehicleModelTest, RecoversBodyYawForEveryArmor) {
        for (const double yaw : {-3.14, -1.2, 0.0, 2.1, 3.14}) {
            VehicleState state;
            state.yaw_rad = yaw;
            for (const auto &armor : generate_vehicle_armors(state)) {
                const double body_yaw = vehicle_body_yaw(
                    observation_from(armor), armor.number);
                EXPECT_NEAR(std::remainder(body_yaw - yaw, 2 * std::numbers::pi), 0, 1e-12);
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
        // 初始协方差大时 sigma 点的非线性会让一致观测也带来毫米级修正
        EXPECT_NEAR(cv::norm(updated->state.center_m - initialized->state.center_m),
                    0, 0.01);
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
        // 板朝向不可信 单帧更新只能部分跟随 yaw 中心按板位置跟随
        EXPECT_NEAR(second->state.yaw_rad, 0.1, 0.1);
        EXPECT_NEAR(cv::norm(second->state.center_m -
                             cv::Vec3d(2.0 * std::cos(0.1),
                                       2.0 * std::sin(0.1), 0)),
                    0, 0.04);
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

    // 几何初值等于真值时 两块板的观测不应把半径带偏
    TEST(VehicleModelTest, KeepsRadiiNearPriorWithTwoPlateUpdates) {
        VehicleState truth;
        truth.center_m = {2.0, 0.3, 0};
        truth.radius_forward_m = 0.24;
        truth.radius_lateral_m = 0.17;
        truth.yaw_rad = 0.4;
        VehicleImmUkfConfig config;
        config.initial_radius_forward_m = truth.radius_forward_m;
        config.initial_radius_lateral_m = truth.radius_lateral_m;
        const auto start = TrackerClock::time_point{} + 1s;
        const auto poses = poses_from(truth, {0, 1});
        std::optional<VehicleTrack> track;
        for (int frame = 0; frame <= 200; ++frame) {
            track = track_frame(track, poses, start + 10ms * frame, config);
            ASSERT_TRUE(track) << "frame " << frame;
            // 初始协方差大时 sigma 点的非线性会让半径短暂偏离 毫米级偏差随协方差收敛而消失
            EXPECT_NEAR(track->state.radius_forward_m, truth.radius_forward_m, 0.01);
            EXPECT_NEAR(track->state.radius_lateral_m, truth.radius_lateral_m, 0.01);
            EXPECT_NEAR(cv::norm(track->state.center_m - truth.center_m), 0, 0.015);
        }
        EXPECT_EQ(track->association_count, 2U);
        EXPECT_NEAR(track->state.radius_forward_m, truth.radius_forward_m, 0.005);
        EXPECT_NEAR(track->state.radius_lateral_m, truth.radius_lateral_m, 0.005);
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

    // 高度差初值为零时 两组板同时可见即可由板高直接收敛 换到同组观测时保持
    TEST(VehicleModelTest, ConvergesHeightOffsetFromZeroPriorWithBothGroups) {
        VehicleState truth;
        truth.center_m = {2.0, 0.3, 0.2};
        truth.radius_forward_m = 0.24;
        truth.radius_lateral_m = 0.17;
        truth.height_offset_m = 0.06;
        truth.yaw_rad = 0.4;
        VehicleImmUkfConfig config;
        config.initial_radius_forward_m = truth.radius_forward_m;
        config.initial_radius_lateral_m = truth.radius_lateral_m;
        const auto start = TrackerClock::time_point{} + 1s;
        const auto poses = poses_from(truth, {0, 1});
        std::optional<VehicleTrack> track;
        for (int frame = 0; frame <= 200; ++frame) {
            track = track_frame(track, poses, start + 10ms * frame, config);
            ASSERT_TRUE(track) << "frame " << frame;
        }
        EXPECT_NEAR(track->state.height_offset_m, truth.height_offset_m, 0.01);
        EXPECT_NEAR(cv::norm(track->state.center_m - truth.center_m), 0, 0.015);
        const auto same_group = track_frame(track, poses_from(truth, {0, 2}),
                                            track->state.sampled_at + 10ms, config);
        ASSERT_TRUE(same_group);
        EXPECT_EQ(same_group->association_count, 2U);
        EXPECT_NEAR(same_group->state.height_offset_m, truth.height_offset_m, 0.01);
        EXPECT_NEAR(cv::norm(same_group->state.center_m - truth.center_m), 0, 0.015);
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

    TEST(VehicleModelTest, SinglePlateObservationKeepsGeometryNearInitialValue) {
        VehicleState state;
        state.center_m = {2, 0, 0};
        const auto poses = poses_from(state, {0});
        const auto start = TrackerClock::time_point{} + 1s;
        const auto initial = track_frame(std::nullopt, poses, start);
        ASSERT_TRUE(initial);
        const auto next = track_frame(initial, poses, start + 100ms);
        ASSERT_TRUE(next);
        EXPECT_EQ(next->association_count, 1U);
        EXPECT_NEAR(next->state.radius_forward_m, initial->state.radius_forward_m, 0.005);
        EXPECT_NEAR(next->state.radius_lateral_m, initial->state.radius_lateral_m, 0.005);
        EXPECT_NEAR(next->state.height_offset_m, initial->state.height_offset_m, 0.005);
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
        // 合成观测视为高精度测量 持续 0.25 米偏置在半径未越界时应触发 NIS 发散重置
        config.angle_measurement_sigma_rad = 0.005;
        config.range_measurement_sigma_ratio = 0.001;
        auto track = track_vehicle(std::nullopt, selected, stable_poses, {},
                                   {4}, start, 0.4, 150ms,
                                   8.0, 12.0, config);
        ASSERT_TRUE(track);

        // 每帧持续注入相对当前估计的横向偏置 固定偏置会被正常滤波吸收
        for (int frame = 1; frame <= 3; ++frame) {
            VehicleState biased = track->state;
            biased.center_m[1] += 0.25;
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

    // 四块板轮流可见时整车状态不重置 中心始终贴近真值 几何不被单板观测带偏
    TEST(VehicleModelTest, KeepsCenterContinuousAcrossSinglePlateSwitches) {
        VehicleState truth;
        truth.center_m = {3, 0.2, 0.4};
        truth.radius_forward_m = 0.24;
        truth.radius_lateral_m = 0.17;
        truth.height_offset_m = 0.06;
        truth.yaw_rad = 0.4;
        VehicleImmUkfConfig config;
        config.initial_radius_forward_m = truth.radius_forward_m;
        config.initial_radius_lateral_m = truth.radius_lateral_m;
        config.initial_height_offset_m = truth.height_offset_m;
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
            EXPECT_NEAR(track->state.radius_forward_m, truth.radius_forward_m, 0.015);
            EXPECT_NEAR(track->state.radius_lateral_m, truth.radius_lateral_m, 0.015);
            EXPECT_NEAR(track->state.height_offset_m, truth.height_offset_m, 0.015);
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

    // 目标前后左右半径与高度差与初值不同时 滤波器在自转过程中按板位在线收敛
    TEST(VehicleModelTest, EstimatesTargetGeometryFromPlatePairs) {
        VehicleState truth;
        truth.center_m = {3.0, 0.0, 0.0};
        truth.radius_forward_m = 0.24;
        truth.radius_lateral_m = 0.16;
        truth.height_offset_m = 0.03;
        truth.yaw_rate_radps = 2.0;
        truth.sampled_at = TrackerClock::now();
        VehicleImmUkfConfig config;
        config.initial_radius_forward_m = 0.2;
        config.initial_radius_lateral_m = 0.2;
        config.initial_height_offset_m = 0.0;

        std::optional<VehicleTrack> track;
        auto sampled_at = truth.sampled_at;
        for (int frame = 0; frame < 150; ++frame) {
            sampled_at += 33ms;
            // 只有法向朝向相机 65 度以内的板可见 与实战的单板或双板观测一致
            auto poses = std::vector<ArmorPose>{};
            for (const auto &armor : generate_vehicle_armors(predict_vehicle(truth, sampled_at))) {
                const cv::Vec3d to_camera = -armor.position_m / cv::norm(armor.position_m);
                const cv::Vec3d normal = armor.rotation_reference_armor * cv::Vec3d(1, 0, 0);
                if (normal.dot(to_camera) >= std::cos(65.0 * std::numbers::pi / 180.0))
                    poses.push_back(armor_from(armor, {}));
            }
            ASSERT_FALSE(poses.empty()) << "frame " << frame;
            track = track_frame(track, poses, sampled_at, config);
            ASSERT_TRUE(track.has_value()) << "frame " << frame;
        }
        EXPECT_NEAR(track->state.radius_forward_m, truth.radius_forward_m, 0.02);
        EXPECT_NEAR(track->state.radius_lateral_m, truth.radius_lateral_m, 0.02);
        EXPECT_NEAR(track->state.height_offset_m, truth.height_offset_m, 0.01);
        EXPECT_NEAR(cv::norm(track->state.center_m - truth.center_m), 0, 0.035);
    }

    // 单板无法区分半径与中心 几何应留在初值附近
    TEST(VehicleModelTest, KeepsGeometryNearPriorWhileOnlySinglePlateVisible) {
        VehicleState truth;
        truth.center_m = {3.0, 0.0, 0.0};
        truth.radius_forward_m = 0.24;
        truth.radius_lateral_m = 0.16;
        truth.sampled_at = TrackerClock::now();
        VehicleImmUkfConfig config;
        config.initial_radius_forward_m = 0.2;
        config.initial_radius_lateral_m = 0.2;
        config.initial_height_offset_m = 0.0;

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
        EXPECT_NEAR(track->state.radius_forward_m, config.initial_radius_forward_m, 0.02);
        EXPECT_NEAR(track->state.radius_lateral_m, config.initial_radius_lateral_m, 0.02);
        EXPECT_NEAR(track->state.height_offset_m, config.initial_height_offset_m, 0.01);
    }
    // 只有法向朝向相机 45 度以内的板可见 模拟实战的单板或双板观测
    std::vector<ArmorPose> visible_poses(const VehicleState &state) {
        std::vector<ArmorPose> poses;
        for (const auto &armor : generate_vehicle_armors(state)) {
            const cv::Vec3d to_camera = -armor.position_m / cv::norm(armor.position_m);
            const cv::Vec3d normal = armor.rotation_reference_armor * cv::Vec3d(1, 0, 0);
            if (normal.dot(to_camera) >= std::cos(45.0 * std::numbers::pi / 180.0))
                poses.push_back(armor_from(armor, {}));
        }
        return poses;
    }

    std::optional<VehicleTrack> track_visible(const std::optional<VehicleTrack> &previous,
                                              const VehicleState &state,
                                              TrackerClock::time_point sampled_at) {
        const auto poses = visible_poses(state);
        if (poses.empty()) return previous;
        TrackedTarget selected;
        selected.track_id = 1;
        selected.observed = true;
        selected.last_armor = poses.front();
        return track_vehicle(previous, selected, poses, {}, {4}, sampled_at, 0.4, 150ms);
    }

    // 目标高速自转后急停 角速度必须在一秒内归零 半径不能被滞后的角速度带塌
    TEST(VehicleModelTest, StopsSpinningVehicleWithoutCollapsingGeometry) {
        VehicleState truth;
        truth.center_m = {2.0, 0.1, 0.0};
        truth.radius_forward_m = 0.24;
        truth.radius_lateral_m = 0.16;
        truth.height_offset_m = 0.04;
        truth.sampled_at = TrackerClock::time_point{} + 1s;
        constexpr double spin_radps = 6.0;
        constexpr double spin_time_s = 3.0;
        constexpr double stop_time_s = 0.2;
        constexpr double frame_s = 0.006;
        std::optional<VehicleTrack> track;
        double yaw = 0;
        for (int index = 0; index <= 1000; ++index) {
            const double time = index * frame_s;
            double rate = 0;
            if (time < spin_time_s) rate = spin_radps;
            else if (time < spin_time_s + stop_time_s)
                rate = spin_radps * (1.0 - (time - spin_time_s) / stop_time_s);
            yaw += rate * frame_s;
            VehicleState current = truth;
            current.yaw_rad = yaw;
            current.sampled_at = truth.sampled_at + 6ms * index;
            track = track_visible(track, current, current.sampled_at);
            ASSERT_TRUE(track) << "frame " << index;
            if (time > spin_time_s + stop_time_s + 0.5)
                EXPECT_LT(std::abs(track->state.yaw_rate_radps), 0.6) << "frame " << index;
            if (time > spin_time_s + stop_time_s + 1.0)
                EXPECT_LT(std::abs(track->state.yaw_rate_radps), 0.2) << "frame " << index;
            if (time > spin_time_s + stop_time_s + 0.5) {
                EXPECT_GT(track->state.radius_forward_m, 0.13) << "frame " << index;
                EXPECT_GT(track->state.radius_lateral_m, 0.13) << "frame " << index;
                EXPECT_NEAR(cv::norm(track->state.center_m - current.center_m), 0, 0.06)
                    << "frame " << index;
            }
        }
    }

    // 目标从静止急加速平移 中心必须跟上 半径不能被滞后的中心带偏
    TEST(VehicleModelTest, FollowsAcceleratingTargetWithoutDraggingGeometry) {
        VehicleState truth;
        truth.center_m = {3.0, 0.0, 0.0};
        truth.radius_forward_m = 0.24;
        truth.radius_lateral_m = 0.16;
        truth.height_offset_m = 0.04;
        truth.sampled_at = TrackerClock::time_point{} + 1s;
        const cv::Vec3d direction = cv::Vec3d(0.6, 0.8, 0) / cv::norm(cv::Vec3d(0.6, 0.8, 0));
        constexpr double frame_s = 0.006;
        std::optional<VehicleTrack> track;
        cv::Vec3d center = truth.center_m;
        cv::Vec3d velocity{0, 0, 0};
        for (int index = 0; index <= 500; ++index) {
            const double time = index * frame_s;
            if (time > 1.0 && time < 2.0) velocity += direction * (3.0 * frame_s);
            center += velocity * frame_s;
            VehicleState current = truth;
            current.center_m = center;
            current.sampled_at = truth.sampled_at + 6ms * index;
            track = track_visible(track, current, current.sampled_at);
            ASSERT_TRUE(track) << "frame " << index;
            EXPECT_NEAR(track->state.radius_forward_m, truth.radius_forward_m, 0.06)
                << "frame " << index;
            EXPECT_NEAR(track->state.radius_lateral_m, truth.radius_lateral_m, 0.06)
                << "frame " << index;
            EXPECT_NEAR(cv::norm(track->state.center_m - center), 0, 0.2) << "frame " << index;
        }
        EXPECT_NEAR(cv::norm(track->state.velocity_mps - velocity), 0, 0.1);
    }

    // 远距高速旋转急停且停下后仅单板可见时 角速度应迅速收敛 不得继续旋转或震荡换板
    TEST(VehicleModelTest, StopsFastSpinningFarVehicleWithSinglePlateWithoutOscillation) {
        VehicleState truth;
        truth.center_m = {5.5, 0.1, 0.0};
        truth.radius_forward_m = 0.24;
        truth.radius_lateral_m = 0.16;
        truth.height_offset_m = 0.04;
        truth.sampled_at = TrackerClock::time_point{} + 1s;

        constexpr double spin_radps = 9.0;
        constexpr double spin_time_s = 2.5;
        constexpr double stop_time_s = 0.05;
        constexpr double frame_s = 0.006;

        std::mt19937 rng(42);
        std::normal_distribution<double> yaw_noise(0.0, 0.08);
        std::normal_distribution<double> dist_noise(0.0, 0.05);

        std::optional<VehicleTrack> track;
        double yaw = std::numbers::pi / 12.0;
        int switches_after_settle = 0;
        std::size_t last_armor = 4;
        for (int index = 0; index <= 750; ++index) {
            const double time = index * frame_s;
            double rate = 0;
            if (time < spin_time_s) rate = spin_radps;
            else if (time < spin_time_s + stop_time_s)
                rate = spin_radps * (1.0 - (time - spin_time_s) / stop_time_s);
            yaw += rate * frame_s;
            VehicleState current = truth;
            current.yaw_rad = yaw;
            current.sampled_at = truth.sampled_at + 6ms * index;

            std::vector<ArmorPose> poses;
            for (const auto &armor : generate_vehicle_armors(current)) {
                const cv::Vec3d to_camera = -armor.position_m / cv::norm(armor.position_m);
                const cv::Vec3d normal = armor.rotation_reference_armor * cv::Vec3d(1, 0, 0);
                if (normal.dot(to_camera) >= std::cos(55.0 * std::numbers::pi / 180.0)) {
                    VehicleArmor noisy = armor;
                    const double dy = yaw_noise(rng);
                    const double c = std::cos(dy), s = std::sin(dy);
                    const cv::Matx33d delta(c, -s, 0, s, c, 0, 0, 0, 1);
                    noisy.rotation_reference_armor = delta * armor.rotation_reference_armor;
                    const cv::Vec3d ray = armor.position_m / cv::norm(armor.position_m);
                    noisy.position_m += ray * dist_noise(rng);
                    poses.push_back(armor_from(noisy, {}));
                }
            }
            ASSERT_FALSE(poses.empty()) << "frame " << index;
            TrackedTarget selected;
            selected.track_id = 1;
            selected.observed = true;
            selected.last_armor = poses.front();
            track = track_vehicle(track, selected, poses, {}, {4},
                                  current.sampled_at, 0.4, 150ms);
            ASSERT_TRUE(track) << "frame " << index;
            EXPECT_EQ(track->vehicle_id, 1U) << "frame " << index;

            if (time > spin_time_s + stop_time_s + 0.6) {
                EXPECT_LT(std::abs(track->state.yaw_rate_radps), 1.0) << "frame " << index;
                EXPECT_GT(track->state.radius_forward_m, 0.12) << "frame " << index;
                EXPECT_GT(track->state.radius_lateral_m, 0.12) << "frame " << index;
                EXPECT_LT(cv::norm(track->state.center_m - current.center_m), 0.25)
                    << "frame " << index;
                if (last_armor < 4 && track->associated_armor_number < 4 &&
                    track->associated_armor_number != last_armor)
                    ++switches_after_settle;
                if (track->associated_armor_number < 4)
                    last_armor = track->associated_armor_number;
            }
        }
        EXPECT_EQ(switches_after_settle, 0);
    }

    // 兜底补关联必须校验朝向门限 不能因为距离更近就把观测错配到背向板
    TEST(VehicleModelTest, FallbackAssociationRespectsYawGate) {
        VehicleState truth;
        truth.center_m = {3.0, 0.0, 0.0};
        truth.radius_forward_m = 0.20;
        truth.radius_lateral_m = 0.20;
        truth.yaw_rad = 0.0;
        truth.sampled_at = TrackerClock::time_point{} + 1s;

        const auto initial_armors = generate_vehicle_armors(truth);
        TrackedTarget selected;
        selected.track_id = 1;
        selected.observed = true;
        selected.last_armor = armor_from(initial_armors[0], {});
        auto track = track_vehicle(std::nullopt, selected, {selected.last_armor},
                                   {}, {4}, truth.sampled_at, 0.4, 150ms);
        ASSERT_TRUE(track);

        // 构造一个位置贴近 0 号板但朝向反向 180 度的异常观测 兜底不得强行匹配到 0 号板
        VehicleArmor flipped = initial_armors[0];
        flipped.rotation_reference_armor = initial_armors[2].rotation_reference_armor;
        selected.last_armor = armor_from(flipped, {});
        const auto next = track_vehicle(track, selected, {selected.last_armor},
                                        {}, {4}, truth.sampled_at + 10ms, 0.4, 150ms);
        ASSERT_TRUE(next);
        if (next->observed)
            EXPECT_EQ(next->associated_armor_number, 2U);
        else
            EXPECT_EQ(next->association_count, 0U);
    }
} // namespace auto_aim

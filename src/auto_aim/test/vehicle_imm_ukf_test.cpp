#include "tracker/vehicle_model.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <numbers>

#include <gtest/gtest.h>

using namespace std::chrono_literals;

namespace auto_aim {
    namespace {
        void refresh_polar_position(VehicleObservation &observation) {
            const auto &position = observation.position_m;
            observation.bearing_yaw_rad = std::atan2(position[1], position[0]);
            observation.bearing_pitch_rad =
                std::atan2(position[2], std::hypot(position[0], position[1]));
            observation.distance_m = cv::norm(position);
        }

        VehicleObservation observation_from(const VehicleArmor &armor) {
            const double range_xy = std::hypot(armor.position_m[0], armor.position_m[1]);
            return {armor.position_m, armor.yaw_rad,
                    armor.rotation_reference_armor * cv::Vec3d(1, 0, 0),
                    armor.rotation_reference_armor, 0.5,
                    std::atan2(armor.position_m[1], armor.position_m[0]),
                    std::atan2(armor.position_m[2], range_xy),
                    cv::norm(armor.position_m), 1.0};
        }

        VehicleObservation observation_for(const VehicleState &state,
                                           std::size_t armor_number) {
            return observation_from(generate_vehicle_armor(state, armor_number));
        }
    }

    TEST(VehicleImmUkfTest, PredictsConstantTranslationAndRotation) {
        static_assert(VehicleImmUkf::kStateDimension == 13);
        static_assert(VehicleImmUkf::kModeCount == 2);
        VehicleState state;
        state.center_m = {1.0, -0.3, 2.0};
        state.velocity_mps = {1.2, -0.4, 0.1};
        state.yaw_rad = 0.2;
        state.yaw_rate_radps = 0.6;
        state.sampled_at = TrackerClock::time_point{};

        VehicleImmUkf filter;
        filter.initialize(state);
        const auto predicted = filter.predict(state.sampled_at + 500ms);
        EXPECT_NEAR(predicted.center_m[0], 1.6, 1e-6);
        EXPECT_NEAR(predicted.center_m[1], -0.5, 1e-6);
        EXPECT_NEAR(predicted.center_m[2], 2.05, 1e-6);
        EXPECT_NEAR(predicted.yaw_rad, 0.5, 1e-6);

        double probability_sum = 0;
        for (const auto &mode : filter.mode_probabilities())
            probability_sum += mode.probability;
        EXPECT_NEAR(probability_sum, 1.0, 1e-12);
        EXPECT_EQ(vehicle_imm_mode_name(0), "CV");
        EXPECT_EQ(vehicle_imm_mode_name(1), "CA");
        EXPECT_DOUBLE_EQ(filter.mode_probabilities()[0].translation_acceleration, 0);
        EXPECT_DOUBLE_EQ(filter.mode_probabilities()[1].translation_acceleration, 1);
    }

    TEST(VehicleImmUkfTest, SinglePlateKeepsConfiguredGeometry) {
        VehicleState state;
        state.center_m = {1.0, 0.2, 2.0};
        state.radius_forward_m = 0.23;
        state.radius_lateral_m = 0.17;
        state.height_offset_m = 0.04;
        state.sampled_at = TrackerClock::time_point{};

        VehicleImmUkf filter;
        VehicleImmUkfConfig config;
        config.radius_forward_m = state.radius_forward_m;
        config.radius_lateral_m = state.radius_lateral_m;
        config.height_offset_m = state.height_offset_m;
        filter.initialize(state, config);
        const std::vector<VehicleObservation> observations{
            observation_for(state, 0)
        };
        const std::vector<VehicleAssociation> associations{
            {0, 0, 0, 0, 0}
        };
        filter.update(observations, associations);
        const auto updated = filter.estimate();
        EXPECT_NEAR(updated.radius_forward_m, state.radius_forward_m, 1e-12);
        EXPECT_NEAR(updated.radius_lateral_m, state.radius_lateral_m, 1e-12);
        EXPECT_NEAR(updated.height_offset_m, state.height_offset_m, 1e-12);
    }

    TEST(VehicleImmUkfTest, OutlierUpdatesFilterAndContributesToNis) {
        VehicleState state;
        state.center_m = {1.0, 0.2, 2.0};
        state.yaw_rad = 0.2;
        state.sampled_at = TrackerClock::time_point{};
        VehicleImmUkf filter;
        filter.initialize(state);

        VehicleState measured = state;
        measured.center_m[0] += 1.0;
        measured.yaw_rad += 0.1;
        const std::vector<VehicleObservation> observations{
            observation_for(measured, 0)
        };
        const std::vector<VehicleAssociation> associations{
            {0, 0, 1.0, 0.1, 0.1}
        };
        filter.update(observations, associations);
        const auto updated = filter.estimate();
        EXPECT_GT(updated.center_m[0], state.center_m[0]);
        EXPECT_GT(updated.yaw_rad, state.yaw_rad);
        EXPECT_GT(filter.last_nis(), 7.815);
        EXPECT_DOUBLE_EQ(filter.nis_failure_rate(), 1.0);
    }

    TEST(VehicleImmUkfTest, OutlierContributesToNisAfterManeuver) {
        VehicleState truth;
        truth.center_m = {1.0, 0.2, 2.0};
        truth.velocity_mps = {0.4, -0.1, 0.0};
        truth.yaw_rate_radps = 0.8;
        truth.radius_forward_m = 0.2;
        truth.radius_lateral_m = 0.2;
        truth.sampled_at = TrackerClock::time_point{};

        VehicleImmUkf filter;
        filter.initialize(truth);
        const std::vector<VehicleAssociation> accepted_association{
            {0, 0, 0, 0, 0}
        };
        for (int frame = 1; frame <= 80; ++frame) {
            const auto sampled_at = truth.sampled_at + frame * 10ms;
            filter.predict_to(sampled_at);
            truth.center_m[0] += 0.002 * frame;
            truth.center_m[1] -= 0.0005 * frame;
            truth.yaw_rad += 0.008 * frame;
            auto observation = observation_for(truth, 0);
            filter.update({observation}, accepted_association);
        }

        const auto rejected_at = truth.sampled_at + 810ms;
        filter.predict_to(rejected_at);
        const auto predicted = filter.estimate();
        const double previous_failures = filter.nis_failure_rate() * 80;
        VehicleState outlier = predicted;
        outlier.center_m[1] += 1.0;
        outlier.yaw_rad += 0.08;
        auto observation = observation_for(outlier, 0);
        const std::vector<VehicleAssociation> outlier_association{
            {0, 0, 1.0, 0.08, 0.08}
        };

        filter.update({observation}, outlier_association);

        const auto updated = filter.estimate();
        const auto probabilities_after = filter.mode_probabilities();
        EXPECT_GT(cv::norm(updated.center_m - predicted.center_m), 0);
        EXPECT_GT(filter.last_nis(), 7.815);
        EXPECT_NEAR(filter.nis_failure_rate(), (previous_failures + 1) / 81, 1e-12);
        double probability_sum = 0;
        for (const auto &mode : probabilities_after)
            probability_sum += mode.probability;
        EXPECT_NEAR(probability_sum, 1.0, 1e-12);
    }

    TEST(VehicleImmUkfTest, TracksNisFailuresInConfiguredWindow) {
        VehicleState state;
        state.sampled_at = TrackerClock::time_point{};
        VehicleImmUkfConfig config;
        config.nis_window = 3;
        config.nis_failure_rate = 0.4;
        VehicleImmUkf filter;
        filter.initialize(state, config);

        const auto observation = observation_for(state, 0);
        const std::vector<VehicleAssociation> associations{{0, 0, 0, 0, 0}};
        filter.update({observation}, associations);
        EXPECT_FALSE(filter.diverged());

        filter.update({observation}, associations);
        filter.update({observation}, associations);
        EXPECT_FALSE(filter.diverged());

        VehicleState outlier = state;
        outlier.center_m[0] += 1.0;
        filter.update({observation_for(outlier, 0)}, associations);
        filter.update({observation_for(outlier, 0)}, associations);
        EXPECT_TRUE(filter.diverged());
        EXPECT_NEAR(filter.nis_failure_rate(), 2.0 / 3.0, 1e-12);
    }

    TEST(VehicleImmUkfTest, RepeatedSinglePlateUpdatesRemainStable) {
        VehicleState state;
        state.center_m = {1.0, 0.2, 2.0};
        state.velocity_mps = {0.3, -0.1, 0.0};
        state.yaw_rate_radps = 0.5;
        state.sampled_at = TrackerClock::time_point{};

        VehicleImmUkf filter;
        filter.initialize(state);
        const std::vector<VehicleAssociation> associations{
            {0, 0, 0, 0, 0}
        };

        for (int frame = 1; frame <= 300; ++frame) {
            const auto sampled_at = state.sampled_at + frame * 10ms;
            filter.predict_to(sampled_at);
            const auto predicted = filter.estimate();
            auto observation = observation_for(predicted, 0);
            observation.position_m[0] += 0.005 * std::sin(frame * 0.1);
            observation.position_m[1] += 0.005 * std::cos(frame * 0.1);
            refresh_polar_position(observation);
            filter.update({observation}, associations);

            const auto next = filter.predict(sampled_at + 10ms);
            EXPECT_TRUE(std::isfinite(next.center_m[0]));
            EXPECT_TRUE(std::isfinite(next.yaw_rad));
            EXPECT_LT(filter.last_innovation_condition_number(), 1e10);
        }
    }

    TEST(VehicleImmUkfTest, UsesPolarFieldsForPositionUpdate) {
        VehicleState state;
        state.center_m = {4.0, 0.3, 0.2};
        VehicleImmUkf control;
        control.initialize(state);
        VehicleImmUkf filter = control;
        VehicleState measured = state;
        measured.center_m += cv::Vec3d(0.1, -0.03, 0.02);
        auto observation = observation_for(measured, 0);
        const std::vector<VehicleAssociation> associations{{0, 0}};
        control.update({observation}, associations);
        // 笛卡尔位置仅供关联和调试 滤波只读取已构造的极坐标及对齐度
        observation.position_m = {100, -100, 100};
        filter.update({observation}, associations);
        EXPECT_NEAR(cv::norm(filter.estimate().center_m -
                             control.estimate().center_m), 0, 1e-12);
        EXPECT_DOUBLE_EQ(filter.last_nis(), control.last_nis());
        EXPECT_GT(cv::norm(filter.estimate().center_m - state.center_m), 0.001);
    }

    TEST(VehicleImmUkfTest, PreservesUpdateAcrossBearingAndBodyYawWrap) {
        VehicleState state;
        state.center_m = {4.0, 0.005, 0.2};
        VehicleState rotated = state;
        rotated.center_m[0] *= -1;
        rotated.center_m[1] *= -1;
        rotated.yaw_rad += std::numbers::pi;
        VehicleImmUkf first;
        VehicleImmUkf second;
        first.initialize(state);
        second.initialize(rotated);
        state.center_m[1] -= 0.01;
        rotated.center_m[1] += 0.01;
        state.yaw_rad += 0.01;
        rotated.yaw_rad += 0.01;
        const std::vector<VehicleAssociation> associations{{0, 0}};
        first.update({observation_for(state, 0)}, associations);
        second.update({observation_for(rotated, 0)}, associations);
        const auto a = first.estimate();
        const auto b = second.estimate();
        EXPECT_NEAR(a.center_m[0], -b.center_m[0], 1e-8);
        EXPECT_NEAR(a.center_m[1], -b.center_m[1], 1e-8);
        EXPECT_NEAR(a.center_m[2], b.center_m[2], 1e-8);
        EXPECT_NEAR(std::remainder(b.yaw_rad - a.yaw_rad - std::numbers::pi,
                                   2 * std::numbers::pi), 0, 1e-8);
        EXPECT_NEAR(first.last_nis(), second.last_nis(), 1e-8);
        EXPECT_LT(second.last_innovation_condition_number(), 1e10);
    }

    TEST(VehicleImmUkfTest, DownweightsGrazingAngleAndAttitude) {
        VehicleState state;
        state.center_m = {4.0, 0.0, 0.2};
        VehicleImmUkf frontal;
        frontal.initialize(state);
        VehicleImmUkf grazing = frontal;
        VehicleState measured = state;
        measured.yaw_rad = 0.15;
        auto observation = observation_for(measured, 0);
        observation.bearing_yaw_rad += 0.03;
        const std::vector<VehicleAssociation> associations{{0, 0}};
        frontal.update({observation}, associations);
        observation.alignment = 0;
        grazing.update({observation}, associations);
        EXPECT_LT(std::abs(grazing.estimate().center_m[1]),
                  std::abs(frontal.estimate().center_m[1]));
        EXPECT_LT(std::abs(grazing.estimate().yaw_rad),
                  std::abs(frontal.estimate().yaw_rad));
        EXPECT_LT(grazing.last_innovation_condition_number(), 1e10);
    }

    TEST(VehicleImmUkfTest, RangeUncertaintyGrowsWithSquaredDistance) {
        const auto correction_at = [](double distance) {
            VehicleState state;
            state.center_m = {distance, 0, 0};
            VehicleImmUkf filter;
            filter.initialize(state);
            auto observation = observation_for(state, 0);
            observation.distance_m += 0.1;
            filter.update({observation}, {{0, 0}});
            return filter.estimate().center_m[0] - distance;
        };
        const double near = correction_at(2.0);
        const double far = correction_at(8.0);
        EXPECT_GT(near, 0);
        EXPECT_GT(far, 0);
        EXPECT_LT(far, near * 0.2);
    }

    TEST(VehicleImmUkfTest, ValidatesPolarNoiseConfiguration) {
        VehicleState state;
        VehicleImmUkf filter;
        for (const double invalid : {0.0, -0.01,
                 std::numeric_limits<double>::infinity(),
                 std::numeric_limits<double>::quiet_NaN()}) {
            VehicleImmUkfConfig config;
            config.angle_measurement_sigma_rad = invalid;
            EXPECT_THROW(filter.initialize(state, config), std::invalid_argument);
            config = {};
            config.range_measurement_sigma_ratio = invalid;
            EXPECT_THROW(filter.initialize(state, config), std::invalid_argument);
        }
    }

    TEST(VehicleImmUkfTest, TracksChangingChassisTilt) {
        VehicleState truth;
        truth.center_m = {2.0, 0.0, 0.0};
        truth.sampled_at = TrackerClock::time_point{};
        VehicleImmUkf filter;
        filter.initialize(truth);
        const std::vector<VehicleAssociation> associations{
            {0, 0, 0, 0, 0}
        };
        // 底盘在 0.6 秒内倾斜到 0.2 弧度 之后保持 估计值需在数秒内跟上实际板面姿态
        for (int frame = 1; frame <= 260; ++frame) {
            const auto sampled_at = truth.sampled_at + frame * 10ms;
            filter.predict_to(sampled_at);
            const double ramp = std::min(1.0, static_cast<double>(frame) / 60.0);
            truth.pitch_rad = 0.2 * ramp;
            truth.roll_rad = -0.15 * ramp;
            filter.update({observation_for(truth, 0)}, associations);
        }
        const auto estimated = filter.estimate();
        EXPECT_NEAR(estimated.pitch_rad, truth.pitch_rad, 0.02);
        EXPECT_NEAR(estimated.roll_rad, truth.roll_rad, 0.02);
    }

    TEST(VehicleImmUkfTest, TracksPlateAngleAfterLongSteadyRun) {
        VehicleState truth;
        truth.center_m = {2.0, 0.0, 0.0};
        truth.sampled_at = TrackerClock::time_point{};
        VehicleImmUkf filter;
        filter.initialize(truth);
        const std::vector<VehicleAssociation> associations{
            {0, 0, 0, 0, 0}
        };
        // 长时间平稳后倾角突变 协方差不能塌缩到不响应观测 1.5 秒内需跟上
        for (int frame = 1; frame <= 450; ++frame) {
            const auto sampled_at = truth.sampled_at + frame * 10ms;
            filter.predict_to(sampled_at);
            if (frame > 300) truth.pitch_rad = 0.12;
            filter.update({observation_for(truth, 0)}, associations);
        }
        EXPECT_NEAR(filter.estimate().pitch_rad, 0.12, 0.025);
    }

    TEST(VehicleImmUkfTest, KeepsConstantTiltWhileSpinning) {
        VehicleState truth;
        truth.center_m = {3.0, 0.0, 0.0};
        truth.pitch_rad = 0.15;
        truth.roll_rad = 0.05;
        truth.yaw_rate_radps = 8.0;
        truth.sampled_at = TrackerClock::time_point{};
        VehicleImmUkf filter;
        filter.initialize(truth);
        const std::vector<VehicleAssociation> associations{
            {0, 0, 0, 0, 0}
        };
        // 高速自转期间倾角恒定时 估计值不能随转角漂移
        for (int frame = 1; frame <= 200; ++frame) {
            const auto sampled_at = truth.sampled_at + frame * 10ms;
            filter.predict_to(sampled_at);
            truth.yaw_rad = 8.0 * frame * 0.01;
            filter.update({observation_for(truth, 0)}, associations);
        }
        const auto estimated = filter.estimate();
        EXPECT_NEAR(estimated.pitch_rad, truth.pitch_rad, 0.03);
        EXPECT_NEAR(estimated.roll_rad, truth.roll_rad, 0.03);
    }

    TEST(VehicleImmUkfTest, PreservesLearnedGeometryWhenConfigRefreshes) {
        VehicleState truth;
        truth.center_m = {2.0, 0.0, 0.0};
        truth.radius_forward_m = 0.3;
        truth.radius_lateral_m = 0.12;
        truth.height_offset_m = -0.04;
        truth.sampled_at = TrackerClock::time_point{};
        VehicleState initial = truth;
        initial.radius_forward_m = 0.2;
        initial.radius_lateral_m = 0.2;
        VehicleImmUkf filter;
        VehicleImmUkfConfig config;
        config.radius_forward_m = truth.radius_forward_m;
        config.radius_lateral_m = truth.radius_lateral_m;
        config.height_offset_m = truth.height_offset_m;
        filter.initialize(initial, config);
        EXPECT_DOUBLE_EQ(filter.estimate().radius_forward_m, truth.radius_forward_m);
        EXPECT_DOUBLE_EQ(filter.estimate().radius_lateral_m, truth.radius_lateral_m);
        EXPECT_DOUBLE_EQ(filter.estimate().height_offset_m, truth.height_offset_m);
        const std::vector<VehicleAssociation> associations{
            {0, 0, 0, 0, 0},
            {1, 1, 0, 0, 0}
        };
        for (int frame = 1; frame <= 300; ++frame) {
            const auto sampled_at = truth.sampled_at + frame * 10ms;
            filter.predict_to(sampled_at);
            filter.update({observation_for(truth, 0), observation_for(truth, 1)},
                          associations);
        }
        const auto estimated = filter.predict(truth.sampled_at + 3500ms);
        EXPECT_DOUBLE_EQ(estimated.radius_forward_m, truth.radius_forward_m);
        EXPECT_DOUBLE_EQ(estimated.radius_lateral_m, truth.radius_lateral_m);
        EXPECT_DOUBLE_EQ(estimated.height_offset_m, truth.height_offset_m);
        EXPECT_NEAR(cv::norm(estimated.center_m - truth.center_m), 0, 0.015);
        config.radius_forward_m = 0.22;
        config.radius_lateral_m = 0.18;
        config.height_offset_m = 0.02;
        filter.set_config(config);
        // 几何归目标级估算器所有 参数刷新不能把已学习的几何改回配置值
        EXPECT_DOUBLE_EQ(filter.estimate().radius_forward_m, truth.radius_forward_m);
        EXPECT_DOUBLE_EQ(filter.estimate().radius_lateral_m, truth.radius_lateral_m);
        EXPECT_DOUBLE_EQ(filter.estimate().height_offset_m, truth.height_offset_m);
        // 几何修正只移动板组质心 中心需要反向补偿 高度差变化一半落到中心
        filter.set_geometry(0.22, 0.18, 0.02);
        EXPECT_DOUBLE_EQ(filter.estimate().radius_forward_m, 0.22);
        EXPECT_DOUBLE_EQ(filter.estimate().radius_lateral_m, 0.18);
        EXPECT_DOUBLE_EQ(filter.estimate().height_offset_m, 0.02);
        EXPECT_NEAR(filter.estimate().center_m[2], -0.03, 5e-3);
        EXPECT_NEAR(filter.estimate().center_m[0], truth.center_m[0], 0.02);
        EXPECT_NEAR(filter.estimate().center_m[1], truth.center_m[1], 0.02);
    }

    TEST(VehicleImmUkfTest, RejectsInvalidGeometryWithoutReplacingCurrentConfig) {
        VehicleImmUkf filter;
        filter.initialize({});
        for (const double invalid : {0.0, -0.01,
                 std::numeric_limits<double>::infinity(),
                 std::numeric_limits<double>::quiet_NaN()}) {
            VehicleImmUkfConfig config;
            config.radius_forward_m = invalid;
            EXPECT_THROW(filter.initialize({}, config), std::invalid_argument);
            EXPECT_THROW(filter.set_config(config), std::invalid_argument);
            config = {};
            config.radius_lateral_m = invalid;
            EXPECT_THROW(filter.initialize({}, config), std::invalid_argument);
            EXPECT_THROW(filter.set_config(config), std::invalid_argument);
        }
        for (const double invalid : {std::numeric_limits<double>::infinity(),
                 std::numeric_limits<double>::quiet_NaN()}) {
            VehicleImmUkfConfig config;
            config.height_offset_m = invalid;
            EXPECT_THROW(filter.initialize({}, config), std::invalid_argument);
            EXPECT_THROW(filter.set_config(config), std::invalid_argument);
        }
        EXPECT_DOUBLE_EQ(filter.estimate().radius_forward_m, 0.2);
        EXPECT_DOUBLE_EQ(filter.estimate().radius_lateral_m, 0.2);
        EXPECT_DOUBLE_EQ(filter.estimate().height_offset_m, 0);
    }

    TEST(VehicleImmUkfTest, SinglePlateMasksAccelerationAndStillUpdatesModes) {
        VehicleState truth;
        truth.center_m = {4.0, 0.2, 0.3};
        VehicleImmUkf filter;
        filter.initialize(truth);
        for (int frame = 1; frame <= 100; ++frame) {
            filter.predict_to(truth.sampled_at + frame * 20ms);
            VehicleState moving = truth;
            const double time = frame * 0.02;
            moving.center_m += 0.5 * time * time * cv::Vec3d(0.4, -0.2, 0.1);
            filter.update({observation_for(moving, 0)}, {{0, 0}});
            EXPECT_NEAR(cv::norm(filter.acceleration_mps2()), 0, 1e-12);
        }
        EXPECT_GT(cv::norm(filter.estimate().velocity_mps), 0.1);
        const auto modes = filter.mode_probabilities();
        EXPECT_NEAR(modes[0].probability + modes[1].probability, 1, 1e-12);
        EXPECT_GT(std::abs(modes[0].probability - 0.5), 1e-5);
        EXPECT_TRUE(std::isfinite(filter.last_nis()));
    }

    TEST(VehicleImmUkfTest, DuplicateAndInvalidAssociationsDoNotEnableAcceleration) {
        VehicleState state;
        state.center_m = {4.0, 0.2, 0.3};
        VehicleImmUkf control;
        control.initialize(state);
        control.predict_to(state.sampled_at + 100ms);
        VehicleImmUkf filter = control;
        state.center_m += cv::Vec3d(0.1, -0.02, 0.03);
        const std::vector<VehicleObservation> observations{
            observation_for(state, 0), observation_for(state, 1)};
        control.update(observations, {{0, 0}});
        filter.update(observations, {{4, 1}, {0, 4}, {0, 0}, {0, 0},
                                     {0, 1}, {1, 0}});
        EXPECT_NEAR(cv::norm(filter.acceleration_mps2()), 0, 1e-12);
        EXPECT_NEAR(cv::norm(filter.estimate().center_m -
                             control.estimate().center_m), 0, 1e-12);
        EXPECT_DOUBLE_EQ(filter.last_nis(), control.last_nis());
        EXPECT_DOUBLE_EQ(filter.mode_probabilities()[1].probability,
                         control.mode_probabilities()[1].probability);
        const auto before = filter.estimate();
        filter.update(observations, {{9, 1}, {0, 4}});
        EXPECT_DOUBLE_EQ(filter.last_innovation_condition_number(), 0);
        EXPECT_NEAR(cv::norm(filter.estimate().center_m - before.center_m), 0, 1e-12);
    }

    TEST(VehicleImmUkfTest, TwoPlatesLearnAccelerationThenSinglePlatePreservesCaState) {
        VehicleState truth;
        truth.center_m = {4.0, 0.2, 0.3};
        VehicleImmUkf filter;
        filter.initialize(truth);
        VehicleState moving = truth;
        for (int frame = 1; frame <= 100; ++frame) {
            filter.predict_to(truth.sampled_at + frame * 20ms);
            const double time = frame * 0.02;
            moving.center_m = truth.center_m +
                0.5 * time * time * cv::Vec3d(0.4, -0.2, 0.1);
            filter.update({observation_for(moving, 0), observation_for(moving, 1)},
                          {{0, 0}, {1, 1}});
        }
        EXPECT_GT(cv::norm(filter.acceleration_mps2()), 0.05);
        filter.predict_to(truth.sampled_at + 2020ms);
        const auto before = filter.acceleration_mps2() /
                            filter.mode_probabilities()[1].probability;
        moving.center_m += cv::Vec3d(0.04, -0.02, 0.03);
        filter.update({observation_for(moving, 0)}, {{0, 0}});
        // 观测可改变模式权重 CA 模式自身的加速度仍需保持预测值
        const auto after = filter.acceleration_mps2() /
                           filter.mode_probabilities()[1].probability;
        EXPECT_NEAR(cv::norm(after - before), 0, 1e-10);
    }
    TEST(VehicleImmUkfTest, ArmorCovarianceMatchesInitialGeometryJacobian) {
        VehicleState state;
        VehicleImmUkfConfig config;
        config.radius_forward_m = 0.27;
        config.radius_lateral_m = 0.17;
        config.height_offset_m = 0.06;
        VehicleImmUkf filter;
        filter.initialize(state, config);
        for (std::size_t number = 0; number < 4; ++number) {
            const auto covariance = filter.predict_armor_covariance(state.sampled_at, number);
            ASSERT_TRUE(covariance);
            const double angle = number * std::numbers::pi / 2;
            const double radius = number % 2 == 0 ?
                config.radius_forward_m : config.radius_lateral_m;
            const double x = radius * std::cos(angle);
            const double y = radius * std::sin(angle);
            const double z = number % 2 == 0 ? 0 : config.height_offset_m;
            const cv::Vec3d yaw(-y, x, 0), pitch(z, 0, -x), roll(0, -z, y);
            const cv::Matx33d expected = 0.04 * 0.04 * cv::Matx33d::eye() +
                0.15 * 0.15 * yaw * yaw.t() +
                0.12 * 0.12 * (pitch * pitch.t() + roll * roll.t());
            // 分解沿用滤波器的微小对角正则项 允许纳平方米级差异
            EXPECT_NEAR(cv::norm(cv::Mat(*covariance - expected)), 0, 5e-9) << number;
        }
    }

    TEST(VehicleImmUkfTest, ArmorCovarianceIsSymmetricPositiveAndGrowsWithHorizon) {
        VehicleState state;
        state.center_m = {4, -0.3, 0.2};
        state.yaw_rad = std::numbers::pi - 0.02;
        state.pitch_rad = 0.15;
        state.roll_rad = -0.1;
        state.yaw_rate_radps = 1.5;
        VehicleImmUkf filter;
        filter.initialize(state);
        const auto initial = filter.predict_armor_covariance(state.sampled_at, 0);
        ASSERT_TRUE(initial);
        for (const auto horizon : {50ms, 200ms, 500ms}) {
            for (std::size_t number = 0; number < 4; ++number) {
                const auto covariance =
                    filter.predict_armor_covariance(state.sampled_at + horizon, number);
                ASSERT_TRUE(covariance);
                EXPECT_TRUE(cv::checkRange(cv::Mat(*covariance)));
                EXPECT_NEAR(cv::norm(cv::Mat(*covariance - covariance->t())), 0, 1e-12);
                cv::Mat eigenvalues;
                ASSERT_TRUE(cv::eigen(cv::Mat(*covariance), eigenvalues));
                EXPECT_GE(eigenvalues.at<double>(2), -1e-12);
                EXPECT_GT(cv::trace(*covariance), cv::trace(*initial));
            }
        }
    }

    TEST(VehicleImmUkfTest, ArmorCovarianceIncludesRadiusLeverArm) {
        VehicleState state;
        VehicleImmUkf small, large;
        small.initialize(state);
        VehicleImmUkfConfig config;
        config.radius_forward_m = 0.4;
        config.radius_lateral_m = 0.4;
        large.initialize(state, config);
        const auto near = small.predict_armor_covariance(state.sampled_at, 0);
        const auto far = large.predict_armor_covariance(state.sampled_at, 0);
        ASSERT_TRUE(near);
        ASSERT_TRUE(far);
        const double center_variance = (*near)(0, 0);
        EXPECT_NEAR((*far)(0, 0), (*near)(0, 0), 1e-12);
        EXPECT_NEAR((*far)(1, 1) - center_variance,
                    4 * ((*near)(1, 1) - center_variance), 1e-11);
        EXPECT_NEAR((*far)(2, 2) - center_variance,
                    4 * ((*near)(2, 2) - center_variance), 1e-11);
    }

    TEST(VehicleImmUkfTest, ArmorCovariancePredictionPreservesFilterHistory) {
        VehicleState state;
        state.center_m = {4, 0.2, 0.3};
        VehicleImmUkf filter;
        filter.initialize(state);
        filter.predict_to(state.sampled_at + 20ms);
        state.center_m[1] += 0.01;
        filter.update({observation_for(state, 0), observation_for(state, 1)},
                      {{0, 0}, {1, 1}});
        const auto control = filter;
        ASSERT_TRUE(filter.predict_armor_covariance(state.sampled_at + 500ms, 1));
        EXPECT_DOUBLE_EQ(filter.last_nis(), control.last_nis());
        EXPECT_DOUBLE_EQ(filter.nis_failure_rate(), control.nis_failure_rate());
        EXPECT_DOUBLE_EQ(filter.last_innovation_condition_number(),
                         control.last_innovation_condition_number());
        EXPECT_EQ(filter.estimate().sampled_at, control.estimate().sampled_at);
        EXPECT_DOUBLE_EQ(cv::norm(filter.estimate().center_m - control.estimate().center_m), 0);
        EXPECT_DOUBLE_EQ(cv::norm(filter.acceleration_mps2() - control.acceleration_mps2()), 0);
        for (std::size_t mode = 0; mode < VehicleImmUkf::kModeCount; ++mode)
            EXPECT_DOUBLE_EQ(filter.mode_probabilities()[mode].probability,
                             control.mode_probabilities()[mode].probability);
        const auto current = filter.predict_armor_covariance(state.sampled_at + 20ms, 1);
        const auto expected = control.predict_armor_covariance(state.sampled_at + 20ms, 1);
        ASSERT_TRUE(current);
        ASSERT_TRUE(expected);
        EXPECT_DOUBLE_EQ(cv::norm(cv::Mat(*current - *expected)), 0);
    }

    TEST(VehicleImmUkfTest, ArmorCovarianceRejectsUnavailablePredictions) {
        VehicleImmUkf filter;
        EXPECT_FALSE(filter.predict_armor_covariance({}, 0));
        VehicleState state;
        state.sampled_at += 1s;
        filter.initialize(state);
        EXPECT_FALSE(filter.predict_armor_covariance(state.sampled_at - 1ms, 0));
        EXPECT_FALSE(filter.predict_armor_covariance(state.sampled_at, 4));
        EXPECT_FALSE(filter.predict_armor_covariance(
            state.sampled_at, std::numeric_limits<std::size_t>::max()));
    }
} // namespace auto_aim

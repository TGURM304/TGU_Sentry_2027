#include "tracker/vehicle_model.hpp"

#include <chrono>
#include <cmath>

#include <gtest/gtest.h>

using namespace std::chrono_literals;

namespace auto_aim {
    namespace {
        VehicleObservation observation_from(const VehicleArmor &armor) {
            return {armor.position_m, armor.yaw_rad,
                    armor.rotation_reference_armor * cv::Vec3d(1, 0, 0),
                    armor.rotation_reference_armor, 0.5};
        }

        VehicleObservation observation_for(const VehicleState &state,
                                           std::size_t armor_number) {
            return observation_from(generate_vehicle_armor(state, armor_number));
        }
    }

    TEST(VehicleImmUkfTest, PredictsConstantTranslationAndRotation) {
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
    }

    TEST(VehicleImmUkfTest, SinglePlateDoesNotChangeUnobservableGeometry) {
        VehicleState state;
        state.center_m = {1.0, 0.2, 2.0};
        state.radius_forward_m = 0.23;
        state.radius_lateral_m = 0.17;
        state.height_offset_m = 0.04;
        state.sampled_at = TrackerClock::time_point{};

        VehicleImmUkf filter;
        filter.initialize(state);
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

    TEST(VehicleImmUkfTest, RepeatedOutliersIncreaseNisFailureRate) {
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
        const auto probabilities_before = filter.mode_probabilities();
        VehicleState outlier = predicted;
        outlier.yaw_rad += 0.08;
        auto observation = observation_for(outlier, 0);
        observation.position_m[0] += 1.0;
        const std::vector<VehicleAssociation> outlier_association{
            {0, 0, 1.0, 0.08, 0.08}
        };

        filter.update({observation}, outlier_association);

        const auto updated = filter.estimate();
        const auto probabilities_after = filter.mode_probabilities();
        EXPECT_GT(cv::norm(updated.center_m - predicted.center_m), 0);
        EXPECT_GT(filter.last_nis(), 7.815);
        EXPECT_GT(filter.nis_failure_rate(), 0.35);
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
            filter.update({observation}, associations);

            const auto next = filter.predict(sampled_at + 10ms);
            EXPECT_TRUE(std::isfinite(next.center_m[0]));
            EXPECT_TRUE(std::isfinite(next.yaw_rad));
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

    TEST(VehicleImmUkfTest, EstimatesRadiiFromTwoPlateGroups) {
        VehicleState truth;
        truth.center_m = {2.0, 0.0, 0.0};
        truth.radius_forward_m = 0.3;
        truth.radius_lateral_m = 0.12;
        truth.sampled_at = TrackerClock::time_point{};
        VehicleState initial = truth;
        initial.radius_forward_m = 0.2;
        initial.radius_lateral_m = 0.2;
        VehicleImmUkf filter;
        filter.initialize(initial);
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
        const auto estimated = filter.estimate();
        EXPECT_NEAR(estimated.radius_forward_m, 0.3, 0.02);
        EXPECT_NEAR(estimated.radius_lateral_m, 0.12, 0.02);
    }
} // namespace auto_aim

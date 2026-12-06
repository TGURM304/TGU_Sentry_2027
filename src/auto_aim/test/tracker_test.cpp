#include "tracker/tracker.hpp"

#include <chrono>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

namespace {
    using namespace std::chrono_literals;
    using auto_aim::TrackState;
    using auto_aim::Tracker;
    using auto_aim::TrackerClock;
    using auto_aim::TrackerConfig;

    auto_aim::ArmorPose armor(double lateral, double distance,
                              const char *label = "three", const char *color = "red") {
        auto_aim::ArmorPose result;
        result.detection.label = label;
        result.detection.color = color;
        result.detection.type = auto_aim::ArmorType::small;
        result.position_camera_m = {distance, lateral, 0};
        return result;
    }

    TEST(TrackerTest, ConfirmsByElapsedTimeAndKeepsIdsWhenDetectionOrderChanges) {
        Tracker tracker(TrackerConfig{0.4, 30ms, 150ms});
        const auto start = TrackerClock::time_point{} + 1s;
        const auto first = tracker.update({armor(-0.5, 2), armor(0.5, 3)}, start, 1);
        ASSERT_EQ(first.targets.size(), 2U);
        EXPECT_EQ(first.targets[0].state, TrackState::detecting);
        EXPECT_FALSE(first.selected_track_id);
        const auto near_id = first.targets[0].track_id;
        const auto far_id = first.targets[1].track_id;

        for (int millisecond = 1; millisecond < 30; ++millisecond) {
            const auto early = tracker.update({armor(0.52, 3), armor(-0.48, 2)},
                                              start + std::chrono::milliseconds{millisecond}, 1);
            ASSERT_EQ(early.targets.size(), 2U);
            EXPECT_EQ(early.targets[0].state, TrackState::detecting);
            EXPECT_FALSE(early.selected_track_id);
        }

        const auto confirmed = tracker.update({armor(0.52, 3), armor(-0.48, 2)}, start + 30ms, 1);
        ASSERT_EQ(confirmed.targets.size(), 2U);
        EXPECT_EQ(confirmed.targets[0].track_id, near_id);
        EXPECT_EQ(confirmed.targets[1].track_id, far_id);
        EXPECT_EQ(confirmed.targets[0].state, TrackState::tracking);
        EXPECT_EQ(confirmed.selected_track_id, near_id);
        EXPECT_NEAR(confirmed.targets[0].last_armor.position_camera_m[0], 2.0, 1e-9);
        EXPECT_NEAR(confirmed.targets[0].last_armor.position_camera_m[1], -0.48, 1e-9);
    }

    TEST(TrackerTest, MarksMissingTrackAndExpiresItByLastObservationTime) {
        Tracker tracker(TrackerConfig{0.4, 10ms, 100ms});
        const auto start = TrackerClock::time_point{} + 1s;
        const auto first = tracker.update({armor(0, 2)}, start, 1);
        const auto id = first.targets.front().track_id;
        const auto confirmed = tracker.update({armor(0, 2)}, start + 10ms, 1);
        EXPECT_EQ(confirmed.targets.front().state, TrackState::tracking);
        const auto missing = tracker.update({}, start + 20ms, 1);
        ASSERT_EQ(missing.targets.size(), 1U);
        EXPECT_EQ(missing.targets.front().state, TrackState::temporarily_lost);
        EXPECT_EQ(missing.targets.front().last_observed_at, start + 10ms);
        EXPECT_EQ(missing.selected_track_id, id);

        const auto expired = tracker.update({armor(0, 2)}, start + 110ms, 1);
        ASSERT_EQ(expired.targets.size(), 1U);
        EXPECT_NE(expired.targets.front().track_id, id);
        EXPECT_EQ(expired.targets.front().state, TrackState::detecting);
        EXPECT_FALSE(expired.selected_track_id);
    }

    TEST(TrackerTest, ReacquiresConfirmedTrackWithinTimeout) {
        Tracker tracker(TrackerConfig{0.4, 10ms, 100ms});
        const auto start = TrackerClock::time_point{} + 1s;
        const auto first = tracker.update({armor(0, 2)}, start, 1);
        const auto confirmed = tracker.update({armor(0.01, 2)}, start + 10ms, 1);
        const auto id = confirmed.targets.front().track_id;
        ASSERT_EQ(id, first.targets.front().track_id);
        const auto missing = tracker.update({}, start + 20ms, 1);
        ASSERT_EQ(missing.targets.size(), 1U);
        EXPECT_EQ(missing.targets.front().state, TrackState::temporarily_lost);

        const auto recovered = tracker.update({armor(0.02, 2)}, start + 50ms, 1);
        ASSERT_EQ(recovered.targets.size(), 1U);
        EXPECT_EQ(recovered.targets.front().track_id, id);
        EXPECT_EQ(recovered.targets.front().state, TrackState::tracking);
        EXPECT_EQ(recovered.targets.front().last_observed_at, start + 50ms);
    }

    TEST(TrackerTest, ClearsTracksOnConnectionChangeBackwardTimeAndDisconnect) {
        Tracker tracker(TrackerConfig{0.4, 10ms, 100ms});
        const auto start = TrackerClock::time_point{} + 1s;
        const auto first = tracker.update({armor(0, 2)}, start, 1);
        const auto second = tracker.update({armor(0, 2)}, start + 10ms, 2);
        ASSERT_EQ(second.targets.size(), 1U);
        EXPECT_NE(second.targets.front().track_id, first.targets.front().track_id);
        EXPECT_EQ(second.targets.front().state, TrackState::detecting);
        const auto third = tracker.update({armor(0, 2)}, start, 2);
        ASSERT_EQ(third.targets.size(), 1U);
        EXPECT_NE(third.targets.front().track_id, second.targets.front().track_id);
        tracker.reset();
        const auto disconnected = tracker.update({}, start + 20ms, 2);
        EXPECT_TRUE(disconnected.targets.empty());
        EXPECT_FALSE(disconnected.selected_track_id);
        const auto reconnected = tracker.update({armor(0, 2)}, start + 30ms, 3);
        ASSERT_EQ(reconnected.targets.size(), 1U);
        EXPECT_NE(reconnected.targets.front().track_id, third.targets.front().track_id);
    }

    TEST(TrackerTest, MatchesSameClassOneToOneAndSkipsInvalidPosition) {
        Tracker tracker(TrackerConfig{0.4, 10ms, 100ms});
        const auto start = TrackerClock::time_point{} + 1s;
        const auto first = tracker.update({armor(-0.3, 2), armor(0.3, 2)}, start, 1);
        auto invalid = armor(std::numeric_limits<double>::quiet_NaN(), 2);
        auto behind = armor(0, 2);
        behind.position_camera_m[0] = -2;
        const auto second = tracker.update({armor(0.31, 2), invalid, behind, armor(-0.31, 2)},
                                           start + 10ms, 1);
        ASSERT_EQ(second.targets.size(), 2U);
        EXPECT_EQ(second.targets[0].track_id, first.targets[0].track_id);
        EXPECT_EQ(second.targets[1].track_id, first.targets[1].track_id);
        EXPECT_EQ(second.targets[0].state, TrackState::tracking);
        EXPECT_NEAR(second.targets[0].last_armor.position_camera_m[1], -0.31, 1e-9);
        EXPECT_NEAR(second.targets[1].last_armor.position_camera_m[1], 0.31, 1e-9);
    }

    TEST(TrackerTest, OneTrackConsumesAtMostOneObservation) {
        Tracker tracker(TrackerConfig{0.4, 10ms, 100ms});
        const auto start = TrackerClock::time_point{} + 1s;
        const auto first = tracker.update({armor(0, 2)}, start, 1);
        const auto second = tracker.update({armor(0.01, 2), armor(0.15, 2)}, start + 10ms, 1);
        ASSERT_EQ(second.targets.size(), 2U);
        EXPECT_EQ(second.targets[0].track_id, first.targets[0].track_id);
        EXPECT_EQ(second.targets[0].state, TrackState::tracking);
        EXPECT_NE(second.targets[1].track_id, first.targets[0].track_id);
        EXPECT_EQ(second.targets[1].state, TrackState::detecting);
        EXPECT_NEAR(second.targets[0].last_armor.position_camera_m[1], 0.01, 1e-9);
    }

    TEST(TrackerTest, OneObservationUpdatesAtMostOneTrack) {
        Tracker tracker(TrackerConfig{0.4, 10ms, 100ms});
        const auto start = TrackerClock::time_point{} + 1s;
        const auto first = tracker.update({armor(-0.15, 2), armor(0.15, 2)}, start, 1);
        const auto confirmed = tracker.update({armor(-0.15, 2), armor(0.15, 2)}, start + 10ms, 1);
        ASSERT_EQ(confirmed.targets.size(), 2U);
        const auto second = tracker.update({armor(-0.1, 2)}, start + 20ms, 1);
        ASSERT_EQ(second.targets.size(), 2U);
        EXPECT_EQ(second.targets[0].track_id, first.targets[0].track_id);
        EXPECT_EQ(second.targets[1].track_id, first.targets[1].track_id);
        EXPECT_EQ(second.targets[0].state, TrackState::tracking);
        EXPECT_EQ(second.targets[1].state, TrackState::temporarily_lost);
        EXPECT_EQ(second.targets[0].last_observed_at, start + 20ms);
        EXPECT_EQ(second.targets[1].last_observed_at, start + 10ms);
    }

    TEST(TrackerTest, RequiresColorLabelAndDistanceWhileAllowingTypeChange) {
        Tracker tracker(TrackerConfig{0.4, 10ms, 100ms});
        const auto start = TrackerClock::time_point{} + 1s;
        const auto first = tracker.update({armor(0, 2)}, start, 1);
        auto changed_type = armor(0.01, 2);
        changed_type.detection.type = auto_aim::ArmorType::big;
        const auto confirmed = tracker.update({changed_type}, start + 10ms, 1);
        ASSERT_EQ(confirmed.targets.size(), 1U);
        EXPECT_EQ(confirmed.targets.front().track_id, first.targets.front().track_id);
        EXPECT_EQ(confirmed.targets.front().state, TrackState::tracking);

        const auto unmatched = tracker.update({armor(0, 2, "three", "blue"),
                                               armor(0.05, 2, "four"),
                                               armor(1, 2)}, start + 20ms, 1);
        ASSERT_EQ(unmatched.targets.size(), 4U);
        EXPECT_EQ(unmatched.targets.front().state, TrackState::temporarily_lost);
        EXPECT_EQ(unmatched.targets.front().last_observed_at, start + 10ms);
        for (std::size_t index = 1; index < unmatched.targets.size(); ++index)
            EXPECT_EQ(unmatched.targets[index].state, TrackState::detecting);
    }

    TEST(TrackerTest, CompensatesImuRotationAndCameraExtrinsic) {
        Tracker tracker(TrackerConfig{0.4, 10ms, 100ms});
        const auto start = TrackerClock::time_point{} + 1s;
        auto_aim::TrackerFrameTransform first_transform;
        first_transform.position_imu_camera_m = {0.2, 0, 0};
        const auto first = tracker.update({armor(0, 2)}, start, 1, first_transform);
        ASSERT_EQ(first.targets.size(), 1U);
        const auto id = first.targets.front().track_id;

        auto_aim::TrackerFrameTransform rotated;
        rotated.rotation_reference_imu = {0, -1, 0,
                                          1,  0, 0,
                                          0,  0, 1};
        rotated.position_imu_camera_m = {-0.2, -0.2, 0};
        const auto second = tracker.update({armor(-2, 0.2)}, start + 10ms, 1, rotated);
        ASSERT_EQ(second.targets.size(), 1U);
        EXPECT_EQ(second.targets.front().track_id, id);
        EXPECT_EQ(second.targets.front().state, TrackState::tracking);
        EXPECT_NEAR(second.targets.front().filtered_position_camera_m[0], 0.2, 1e-9);
        EXPECT_NEAR(second.targets.front().filtered_position_camera_m[1], -2.0, 1e-9);
        EXPECT_NEAR(cv::norm(second.targets.front().velocity_camera_mps), 0, 1e-9);
    }

    TEST(TrackerTest, KeepsTrackIdAcrossCompensatedAndCameraFrames) {
        Tracker tracker(TrackerConfig{0.4, 10ms, 100ms});
        const auto start = TrackerClock::time_point{} + 1s;
        auto_aim::TrackerFrameTransform compensated;
        compensated.rotation_reference_imu = {0, -1, 0,
                                              1,  0, 0,
                                              0,  0, 1};
        const auto first = tracker.update({armor(0, 2)}, start, 1, compensated);
        ASSERT_EQ(first.targets.size(), 1U);
        const auto id = first.targets.front().track_id;

        const auto camera_frame = auto_aim::TrackerFrameTransform{};
        tracker.rebase(compensated, camera_frame);
        const auto without_imu = tracker.update({armor(0, 2)}, start + 10ms, 1);
        ASSERT_EQ(without_imu.targets.size(), 1U);
        EXPECT_EQ(without_imu.targets.front().track_id, id);
        EXPECT_EQ(without_imu.selected_track_id, id);

        tracker.rebase(camera_frame, compensated);
        const auto recovered = tracker.update({armor(0, 2)}, start + 20ms, 1, compensated);
        ASSERT_EQ(recovered.targets.size(), 1U);
        EXPECT_EQ(recovered.targets.front().track_id, id);
        EXPECT_EQ(recovered.selected_track_id, id);
        EXPECT_NEAR(cv::norm(recovered.targets.front().velocity_camera_mps), 0, 1e-9);
    }

    TEST(TrackerTest, FiltersPositionAndVelocityAndMarksPredictionUnobserved) {
        Tracker tracker(TrackerConfig{0.4, 10ms, 100ms});
        const auto start = TrackerClock::time_point{} + 1s;
        const auto first = tracker.update({armor(0, 2)}, start, 1);
        const auto second = tracker.update({armor(0, 2.1)}, start + 10ms, 1);
        ASSERT_EQ(second.targets.size(), 1U);
        EXPECT_NEAR(second.targets.front().filtered_position_camera_m[0], 2.07, 1e-9);
        EXPECT_NEAR(second.targets.front().velocity_camera_mps[0], 0.5, 1e-9);
        EXPECT_TRUE(second.targets.front().observed);

        const auto missing = tracker.update({}, start + 20ms, 1);
        ASSERT_EQ(missing.targets.size(), 1U);
        EXPECT_EQ(missing.selected_track_id, first.targets.front().track_id);
        EXPECT_EQ(missing.targets.front().state, TrackState::temporarily_lost);
        EXPECT_FALSE(missing.targets.front().observed);
        EXPECT_EQ(missing.targets.front().last_observed_at, start + 10ms);
        EXPECT_NEAR(missing.targets.front().filtered_position_camera_m[0], 2.075, 1e-9);
        EXPECT_NEAR(missing.targets.front().velocity_camera_mps[0], 0.5, 1e-9);
    }

    TEST(TrackerTest, SwitchesOnlyAfterMarginAndHoldTime) {
        TrackerConfig config{3.0, 10ms, 150ms};
        config.switch_margin_m = 0.4;
        config.switch_hold = 30ms;
        Tracker tracker(config);
        const auto start = TrackerClock::time_point{} + 1s;
        const auto first = tracker.update({armor(0, 2, "three"), armor(0, 3, "four")}, start, 1);
        const auto selected_id = first.targets[0].track_id;
        const auto challenger_id = first.targets[1].track_id;
        const auto confirmed = tracker.update({armor(0, 2, "three"), armor(0, 3, "four")},
                                              start + 10ms, 1);
        EXPECT_EQ(confirmed.selected_track_id, selected_id);

        const auto small_advantage = tracker.update(
            {armor(0, 2, "three"), armor(0, 1.9, "four")}, start + 20ms, 1);
        EXPECT_EQ(small_advantage.selected_track_id, selected_id);
        const auto waiting = tracker.update(
            {armor(0, 2, "three"), armor(0, 1, "four")}, start + 30ms, 1);
        EXPECT_EQ(waiting.selected_track_id, selected_id);
        const auto early = tracker.update(
            {armor(0, 2, "three"), armor(0, 1, "four")}, start + 50ms, 1);
        EXPECT_EQ(early.selected_track_id, selected_id);
        const auto switched = tracker.update(
            {armor(0, 2, "three"), armor(0, 1, "four")}, start + 60ms, 1);
        EXPECT_EQ(switched.selected_track_id, challenger_id);
    }

    TEST(TrackerTest, KeepsLostSelectionUntilChallengerPassesHoldTime) {
        TrackerConfig config{0.4, 10ms, 150ms};
        config.switch_hold = 30ms;
        Tracker tracker(config);
        const auto start = TrackerClock::time_point{} + 1s;
        const auto first = tracker.update({armor(0, 2, "three"), armor(0, 3, "four")}, start, 1);
        const auto selected_id = first.targets[0].track_id;
        const auto challenger_id = first.targets[1].track_id;
        tracker.update({armor(0, 2, "three"), armor(0, 3, "four")}, start + 10ms, 1);
        const auto missing = tracker.update({armor(0, 3, "four")}, start + 20ms, 1);
        EXPECT_EQ(missing.selected_track_id, selected_id);
        EXPECT_FALSE(missing.targets[0].observed);
        EXPECT_EQ(missing.targets[0].state, TrackState::temporarily_lost);
        EXPECT_EQ(missing.targets[1].state, TrackState::tracking);
        const auto waiting = tracker.update({armor(0, 3, "four")}, start + 40ms, 1);
        EXPECT_EQ(waiting.selected_track_id, selected_id);
        const auto switched = tracker.update({armor(0, 3, "four")}, start + 50ms, 1);
        EXPECT_EQ(switched.selected_track_id, challenger_id);
    }

    TEST(TrackerTest, TentativeTrackNeedsContinuousObservations) {
        Tracker tracker(TrackerConfig{0.4, 30ms, 100ms});
        const auto start = TrackerClock::time_point{} + 1s;
        const auto first = tracker.update({armor(0, 2)}, start, 1);
        const auto missing = tracker.update({}, start + 10ms, 1);
        EXPECT_TRUE(missing.targets.empty());
        const auto new_track = tracker.update({armor(0, 2)}, start + 20ms, 1);
        ASSERT_EQ(new_track.targets.size(), 1U);
        EXPECT_NE(new_track.targets.front().track_id, first.targets.front().track_id);
        const auto early = tracker.update({armor(0, 2)}, start + 30ms, 1);
        EXPECT_EQ(early.targets.front().state, TrackState::detecting);
        const auto confirmed = tracker.update({armor(0, 2)}, start + 50ms, 1);
        EXPECT_EQ(confirmed.targets.front().state, TrackState::tracking);
    }
}

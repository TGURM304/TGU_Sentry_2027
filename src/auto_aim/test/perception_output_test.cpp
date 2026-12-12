#include "perception_output.hpp"

#include <chrono>

#include <gtest/gtest.h>
#include <interfaces/msg/armor_pose.hpp>
#include <interfaces/msg/tracked_target.hpp>

namespace {
    using namespace std::chrono_literals;

    TEST(PerceptionOutputTest, PreservesTargetsSelectionAndFrameTime) {
        const auto frame_time = auto_aim::TrackerClock::time_point{} + 2s;
        std_msgs::msg::Header header;
        header.stamp.sec = 123;
        header.stamp.nanosec = 456;
        header.frame_id = "camera";

        auto_aim::TrackerResult tracking;
        auto &observed = tracking.targets.emplace_back();
        observed.track_id = 7;
        observed.state = auto_aim::TrackState::tracking;
        observed.observed = true;
        observed.last_observed_at = frame_time;
        observed.last_armor.detection.label = "three";
        observed.last_armor.detection.color = "red";
        observed.last_armor.detection.type = auto_aim::ArmorType::small;
        observed.filtered_position_camera_m = {1.2, -0.3, 0.4};
        observed.velocity_camera_mps = {0.1, -0.2, 0.3};

        auto &lost = tracking.targets.emplace_back();
        lost.track_id = 8;
        lost.state = auto_aim::TrackState::temporarily_lost;
        lost.observed = false;
        lost.last_observed_at = frame_time - 25ms;
        lost.last_armor.detection.label = "four";
        lost.last_armor.detection.color = "blue";
        lost.last_armor.detection.type = auto_aim::ArmorType::big;
        lost.filtered_position_camera_m = {2.0, 0.5, -0.1};
        lost.velocity_camera_mps = {-0.4, 0.0, 0.2};
        tracking.selected_track_id = 7;

        const auto output = auto_aim::make_perception_output(tracking, header, frame_time, true);
        EXPECT_EQ(output.header.stamp.sec, 123);
        EXPECT_EQ(output.header.stamp.nanosec, 456U);
        EXPECT_EQ(output.header.frame_id, "camera");
        EXPECT_TRUE(output.imu_compensated);
        EXPECT_TRUE(output.has_selected_target);
        EXPECT_EQ(output.selected_track_id, 7U);
        EXPECT_TRUE(output.selected_observed);
        ASSERT_EQ(output.targets.size(), 2U);
        EXPECT_EQ(output.targets[0].track_id, 7U);
        EXPECT_EQ(output.targets[0].state, interfaces::msg::TrackedTarget::STATE_TRACKING);
        EXPECT_TRUE(output.targets[0].observed);
        EXPECT_FLOAT_EQ(output.targets[0].observation_age_ms, 0.0F);
        EXPECT_EQ(output.targets[0].label, "three");
        EXPECT_EQ(output.targets[0].color, "red");
        EXPECT_EQ(output.targets[0].armor_type, interfaces::msg::ArmorPose::TYPE_SMALL);
        EXPECT_DOUBLE_EQ(output.targets[0].position.x, 1.2);
        EXPECT_DOUBLE_EQ(output.targets[0].position.y, -0.3);
        EXPECT_DOUBLE_EQ(output.targets[0].position.z, 0.4);
        EXPECT_DOUBLE_EQ(output.targets[0].velocity.x, 0.1);
        EXPECT_DOUBLE_EQ(output.targets[0].velocity.y, -0.2);
        EXPECT_DOUBLE_EQ(output.targets[0].velocity.z, 0.3);
        EXPECT_EQ(output.targets[1].state, interfaces::msg::TrackedTarget::STATE_TEMPORARILY_LOST);
        EXPECT_FALSE(output.targets[1].observed);
        EXPECT_FLOAT_EQ(output.targets[1].observation_age_ms, 25.0F);
        EXPECT_EQ(output.targets[1].armor_type, interfaces::msg::ArmorPose::TYPE_BIG);
    }

    TEST(PerceptionOutputTest, KeepsLostSelectionButMarksItUnobserved) {
        const auto frame_time = auto_aim::TrackerClock::time_point{} + 2s;
        auto_aim::TrackerResult tracking;
        auto &target = tracking.targets.emplace_back();
        target.track_id = 9;
        target.state = auto_aim::TrackState::temporarily_lost;
        target.last_observed_at = frame_time - 30ms;
        target.last_armor.detection.type = auto_aim::ArmorType::unknown;
        tracking.selected_track_id = 9;

        std_msgs::msg::Header header;
        header.frame_id = "camera";
        const auto output = auto_aim::make_perception_output(tracking, header, frame_time, false);
        EXPECT_FALSE(output.imu_compensated);
        EXPECT_TRUE(output.has_selected_target);
        EXPECT_EQ(output.selected_track_id, 9U);
        EXPECT_FALSE(output.selected_observed);
        ASSERT_EQ(output.targets.size(), 1U);
        EXPECT_EQ(output.targets[0].armor_type, interfaces::msg::ArmorPose::TYPE_UNKNOWN);
        EXPECT_FLOAT_EQ(output.targets[0].observation_age_ms, 30.0F);
    }

    TEST(PerceptionOutputTest, ClearsSelectionWhenNoTargetExists) {
        auto_aim::TrackerResult tracking;
        tracking.selected_track_id = 12;
        std_msgs::msg::Header header;
        header.stamp.sec = 456;
        header.frame_id = "camera";

        const auto output = auto_aim::make_perception_output(
            tracking, header, auto_aim::TrackerClock::time_point{}, false);
        EXPECT_TRUE(output.targets.empty());
        EXPECT_FALSE(output.has_selected_target);
        EXPECT_EQ(output.selected_track_id, 0U);
        EXPECT_FALSE(output.selected_observed);
        EXPECT_FALSE(output.imu_compensated);
        EXPECT_EQ(output.header.stamp.sec, 456);
    }
} // namespace

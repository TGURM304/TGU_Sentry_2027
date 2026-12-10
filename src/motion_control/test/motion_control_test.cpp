#include "motion_control/motion_control.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <gtest/gtest.h>

using namespace std::chrono_literals;
using motion_control::GimbalRequest;
using motion_control::JointLimit;
using motion_control::MotionConfig;
using motion_control::MotionControl;
using motion_control::JointPositionRequest;
using motion_control::RelativeAngleRequest;
using motion_control::TimePoint;
using motion_control::VelocityRequest;

namespace {
    std::array<JointLimit, 3> limits() {
        return {{{"chassis_joint", true}, {"small_yaw_joint", true},
                 {"pitch_joint", false, -0.35, 0.65}}};
    }

    MotionConfig config() {
        return {200ms, 1000ms, 500ms, 500ms};
    }

    VelocityRequest chassis(TimePoint at, std::int64_t stamp_ns, double forward = 1.0) {
        return {forward, 0.2, 0.1, at, stamp_ns};
    }

    GimbalRequest joint_target(TimePoint at, std::int64_t stamp_ns, std::size_t axis, double angle) {
        GimbalRequest request;
        request.generated_at = at;
        request.stamp_ns = stamp_ns;
        request.target = JointPositionRequest{};
        std::get<JointPositionRequest>(request.target).positions_rad[axis] = angle;
        return request;
    }

    GimbalRequest relative_angle(TimePoint at, std::int64_t stamp_ns, double yaw, double pitch) {
        GimbalRequest request;
        request.generated_at = at;
        request.stamp_ns = stamp_ns;
        request.target = RelativeAngleRequest{"base_link", yaw, pitch};
        return request;
    }
}

TEST(MotionControlTest, ReadsContinuousAndRevoluteJointsFromUrdf) {
    constexpr auto description = R"(
<robot name="test">
  <link name="base_link"/>
  <link name="chassis"/>
  <link name="small_yaw"/>
  <link name="pitch"/>
  <joint name="chassis_joint" type="continuous">
    <parent link="base_link"/><child link="chassis"/>
  </joint>
  <joint name="small_yaw_joint" type="continuous">
    <parent link="base_link"/><child link="small_yaw"/>
  </joint>
  <joint name="pitch_joint" type="revolute">
    <parent link="small_yaw"/><child link="pitch"/>
    <limit lower="-0.35" upper="0.65" effort="1" velocity="1"/>
  </joint>
</robot>)";
    const auto joints = motion_control::load_joint_limits(description);
    EXPECT_EQ(joints[0].name, "chassis_joint");
    EXPECT_TRUE(joints[0].continuous);
    EXPECT_TRUE(joints[1].continuous);
    EXPECT_FALSE(joints[2].continuous);
    EXPECT_DOUBLE_EQ(joints[2].lower_rad, -0.35);
    EXPECT_DOUBLE_EQ(joints[2].upper_rad, 0.65);
    EXPECT_THROW(motion_control::load_joint_limits("<robot/>"), std::invalid_argument);
}

TEST(MotionControlTest, RequestExpiresAtOriginalSampleTime) {
    MotionControl control(config(), limits());
    const TimePoint start{};
    control.update_host(true, 1, start);
    ASSERT_TRUE(control.request_chassis(chassis(start, 100), start + 190ms));
    EXPECT_TRUE(control.update(start + 199ms).chassis_request);
    EXPECT_FALSE(control.update(start + 200ms).chassis_request);
    EXPECT_FALSE(control.request_chassis(chassis(start, 100), start + 201ms));
}

TEST(MotionControlTest, RejectsInvalidAndOutOfOrderRequests) {
    MotionControl control(config(), limits());
    const TimePoint start{};
    control.update_host(true, 1, start);
    EXPECT_FALSE(control.request_chassis(chassis(start, 0), start));
    EXPECT_FALSE(control.request_chassis(chassis(start + 1ms, 1), start));
    EXPECT_FALSE(control.request_chassis(chassis(start, 1, std::nan("")), start));
    ASSERT_TRUE(control.request_chassis(chassis(start, 200), start));
    EXPECT_FALSE(control.request_chassis(chassis(start + 1ms, 199), start + 1ms));
    EXPECT_FALSE(control.request_chassis(chassis(start + 1ms, 200), start + 1ms));
    EXPECT_DOUBLE_EQ(control.update(start + 1ms).chassis_request->forward_mps, 1.0);
}

TEST(MotionControlTest, AppliesOnlyRevoluteLimitsAndKeepsChannelsIndependent) {
    MotionControl control(config(), limits());
    const TimePoint start{};
    control.update_host(true, 1, start);
    ASSERT_TRUE(control.request_chassis(chassis(start, 100), start));
    EXPECT_FALSE(control.request_gimbal(joint_target(start, 100, 2, 0.66), start));
    EXPECT_FALSE(control.request_gimbal(joint_target(start, 100, 2, std::numeric_limits<double>::infinity()), start));
    ASSERT_TRUE(control.request_gimbal(joint_target(start, 100, 0, 100.0), start));
    auto state = control.update(start);
    EXPECT_TRUE(state.chassis_request);
    EXPECT_TRUE(state.gimbal_request);
    EXPECT_EQ(state.chassis_mode, motion_control::RequestMode::request_active);
    EXPECT_EQ(state.gimbal_mode, motion_control::RequestMode::request_active);
    EXPECT_FALSE(state.imu_available);
    control.update_joint(0, 0.1, start + 10ms);
    state = control.update(start + 10ms);
    EXPECT_EQ(state.gimbal_mode, motion_control::RequestMode::request_active);
    EXPECT_DOUBLE_EQ(*state.joint_positions_rad[0], 0.1);
    EXPECT_TRUE(control.request_gimbal(joint_target(start + 11ms, 101, 2, 0.65), start + 11ms));
    EXPECT_EQ(control.update(start + 11ms).gimbal_mode, motion_control::RequestMode::request_active);
    control.update_joint(2, 0.2, start + 12ms);
    EXPECT_TRUE(control.update(start + 12ms).joint_feedback_fresh[2]);
    EXPECT_TRUE(control.update(start + 12ms).chassis_request);
}

TEST(MotionControlTest, MissingJointFeedbackDoesNotInterruptRequests) {
    MotionControl control(config(), limits());
    const TimePoint start{};
    control.update_host(true, 1, start);
    control.update_joint(2, 0.0, start);
    ASSERT_TRUE(control.request_gimbal(relative_angle(start + 400ms, 400, 0.1, 0.2), start + 400ms));
    ASSERT_TRUE(control.request_chassis(chassis(start + 400ms, 400), start + 400ms));
    auto state = control.update(start + 500ms);
    EXPECT_FALSE(state.joint_feedback_fresh[2]);
    EXPECT_EQ(state.gimbal_mode, motion_control::RequestMode::request_active);
    EXPECT_TRUE(state.chassis_request);
}

TEST(MotionControlTest, RelativeAnglesKeepReferenceAndDoNotAccumulate) {
    MotionControl control(config(), limits());
    const TimePoint start{};
    control.update_host(true, 1, start);
    ASSERT_TRUE(control.request_gimbal(relative_angle(start, 100, 1.2, 0.8), start));
    auto first = control.update(start + 10ms);
    auto second = control.update(start + 20ms);
    ASSERT_TRUE(first.gimbal_request);
    ASSERT_TRUE(second.gimbal_request);
    const auto &first_angle = std::get<RelativeAngleRequest>(first.gimbal_request->target);
    const auto &second_angle = std::get<RelativeAngleRequest>(second.gimbal_request->target);
    EXPECT_EQ(first.gimbal_request->stamp_ns, 100);
    EXPECT_EQ(second.gimbal_request->stamp_ns, 100);
    EXPECT_EQ(first_angle.reference_frame_id, "base_link");
    EXPECT_DOUBLE_EQ(*first_angle.yaw_delta_rad, 1.2);
    EXPECT_DOUBLE_EQ(*second_angle.yaw_delta_rad, 1.2);
    EXPECT_DOUBLE_EQ(*second_angle.pitch_delta_rad, 0.8);
    EXPECT_FALSE(second.joint_feedback_fresh[0]);
    EXPECT_FALSE(control.request_gimbal(relative_angle(start + 21ms, 99, 0.1, 0.1), start + 21ms));
    auto wrong_frame = relative_angle(start + 22ms, 101, 0.1, 0.1);
    std::get<RelativeAngleRequest>(wrong_frame.target).reference_frame_id = "chassis";
    EXPECT_FALSE(control.request_gimbal(wrong_frame, start + 22ms));
    auto invalid = relative_angle(start + 23ms, 101, std::nan(""), 0.1);
    EXPECT_FALSE(control.request_gimbal(invalid, start + 23ms));
}

TEST(MotionControlTest, DisconnectAndSessionChangeDiscardBothRequests) {
    MotionControl control(config(), limits());
    const TimePoint start{};
    control.update_host(true, 1, start);
    control.update_joint(1, 0.4, start);
    control.update_imu(start);
    ASSERT_TRUE(control.request_chassis(chassis(start, 100), start));
    ASSERT_TRUE(control.request_gimbal(joint_target(start, 100, 1, 0.5), start));
    control.update_host(false, 1, start + 10ms);
    auto state = control.update(start + 10ms);
    EXPECT_FALSE(state.chassis_request);
    EXPECT_FALSE(state.gimbal_request);
    EXPECT_FALSE(state.joint_feedback_fresh[1]);
    EXPECT_FALSE(state.imu_available);
    control.update_host(true, 2, start + 20ms);
    EXPECT_FALSE(control.update(start + 20ms).chassis_request);
    EXPECT_FALSE(control.update(start + 20ms).joint_feedback_fresh[1]);
    EXPECT_FALSE(control.request_chassis(chassis(start + 5ms, 101), start + 21ms));
    EXPECT_FALSE(control.request_gimbal(relative_angle(start + 5ms, 101, 0.1, 0.0), start + 21ms));
    ASSERT_TRUE(control.request_chassis(chassis(start + 21ms, 101), start + 21ms));
    control.update_host(true, 3, start + 22ms);
    EXPECT_FALSE(control.update(start + 22ms).chassis_request);
}

TEST(MotionControlTest, LegacyAuthorizationRevokeClearsCachedRequests) {
    MotionControl control(config(), limits());
    const TimePoint start{};
    control.update_host(true, 1, start);
    ASSERT_TRUE(control.request_chassis(chassis(start, 100), start));
    ASSERT_TRUE(control.request_gimbal(joint_target(start, 100, 1, 0.5), start));
    control.clear_requests();
    EXPECT_FALSE(control.update(start).chassis_request);
    EXPECT_FALSE(control.update(start).gimbal_request);
}

TEST(MotionControlTest, HostTimeoutDiscardsRequestsWithoutOtherHealthDependency) {
    MotionControl control(config(), limits());
    const TimePoint start{};
    control.update_host(true, 1, start);
    ASSERT_TRUE(control.request_chassis(chassis(start + 900ms, 900), start + 900ms));
    EXPECT_TRUE(control.update(start + 999ms).chassis_request);
    EXPECT_FALSE(control.update(start + 1000ms).chassis_request);
    control.update_host(true, 1, start + 1001ms);
    EXPECT_FALSE(control.update(start + 1001ms).chassis_request);
}

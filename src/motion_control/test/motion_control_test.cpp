#include "motion_control/motion_control.hpp"

#include <chrono>
#include <cmath>
#include <gtest/gtest.h>

using namespace std::chrono_literals;
using motion_control::GimbalRequest;
using motion_control::MotionConfig;
using motion_control::MotionControl;
using motion_control::TimePoint;
using motion_control::VelocityRequest;

namespace {
    MotionConfig config() {
        return {200ms, 1000ms};
    }

    VelocityRequest chassis(TimePoint at, std::int64_t stamp_ns, double forward = 1.0) {
        return {forward, 0.2, 0.1, at, stamp_ns};
    }

    GimbalRequest gimbal(TimePoint at, std::int64_t stamp_ns, double yaw = 0.1) {
        return {"base_link", yaw, -0.2, at, stamp_ns};
    }
} // namespace

TEST(MotionControlTest, RequestExpiresAtOriginalSampleTime) {
    MotionControl control(config());
    const TimePoint start{};
    control.update_host(true, 1, start);
    ASSERT_TRUE(control.request_chassis(chassis(start, 100), start + 190ms));
    EXPECT_TRUE(control.update(start + 199ms).chassis_request);
    EXPECT_FALSE(control.update(start + 200ms).chassis_request);
    EXPECT_FALSE(control.request_chassis(chassis(start, 100), start + 201ms));
}

TEST(MotionControlTest, RejectsInvalidAndOutOfOrderRequests) {
    MotionControl control(config());
    const TimePoint start{};
    control.update_host(true, 1, start);
    EXPECT_FALSE(control.request_chassis(chassis(start, 0), start));
    EXPECT_FALSE(control.request_chassis(chassis(start + 1ms, 1), start));
    ASSERT_TRUE(control.request_chassis(chassis(start, 200), start));
    EXPECT_FALSE(control.request_chassis(chassis(start + 1ms, 199), start + 1ms));
    EXPECT_FALSE(control.request_chassis(chassis(start + 1ms, 200), start + 1ms));
    EXPECT_DOUBLE_EQ(control.update(start + 1ms).chassis_request->forward_mps, 1.0);
}

TEST(MotionControlTest, ExpiredCacheStillRejectsOlderAndDuplicateTimestamps) {
    MotionControl control(config());
    const TimePoint start{};
    control.update_host(true, 1, start);
    ASSERT_TRUE(control.request_chassis(chassis(start, 100), start));
    ASSERT_TRUE(control.request_gimbal(gimbal(start, 100), start));
    EXPECT_FALSE(control.update(start + 200ms).chassis_request);
    EXPECT_FALSE(control.update(start + 200ms).gimbal_request);
    EXPECT_FALSE(control.request_chassis(chassis(start + 201ms, 100), start + 201ms));
    EXPECT_FALSE(control.request_gimbal(gimbal(start + 201ms, 99), start + 201ms));
    EXPECT_TRUE(control.request_chassis(chassis(start + 201ms, 101), start + 201ms));
    EXPECT_TRUE(control.request_gimbal(gimbal(start + 201ms, 101), start + 201ms));
}

TEST(MotionControlTest, RelativeAngleRequestKeepsReferenceAndIgnoresMechanicalLimits) {
    MotionControl control(config());
    const TimePoint start{};
    control.update_host(true, 1, start);
    ASSERT_TRUE(control.request_gimbal(gimbal(start, 100, 1.2), start));
    const auto first = control.update(start + 10ms);
    const auto second = control.update(start + 20ms);
    ASSERT_TRUE(first.gimbal_request);
    ASSERT_TRUE(second.gimbal_request);
    EXPECT_EQ(first.gimbal_request->stamp_ns, 100);
    EXPECT_EQ(second.gimbal_request->stamp_ns, 100);
    EXPECT_EQ(second.gimbal_request->reference_frame_id, "base_link");
    EXPECT_DOUBLE_EQ(*first.gimbal_request->yaw_delta_rad, 1.2);
    EXPECT_DOUBLE_EQ(*second.gimbal_request->yaw_delta_rad, 1.2);
    EXPECT_DOUBLE_EQ(*second.gimbal_request->pitch_delta_rad, -0.2);
    EXPECT_TRUE(control.request_gimbal(gimbal(start + 21ms, 101, 100.0), start + 21ms));
}

TEST(MotionControlTest, ChassisAndGimbalHaveIndependentLifetimes) {
    MotionControl control(config());
    const TimePoint start{};
    control.update_host(true, 1, start);
    ASSERT_TRUE(control.request_gimbal(gimbal(start, 100), start));
    ASSERT_TRUE(control.request_chassis(chassis(start + 100ms, 100), start + 100ms));
    const auto state = control.update(start + 200ms);
    EXPECT_FALSE(state.gimbal_request);
    EXPECT_TRUE(state.chassis_request);
    EXPECT_EQ(state.session, 1);
}

TEST(MotionControlTest, DisconnectAndSessionChangeDiscardOldRequests) {
    MotionControl control(config());
    const TimePoint start{};
    control.update_host(true, 1, start);
    ASSERT_TRUE(control.request_chassis(chassis(start, 100), start));
    ASSERT_TRUE(control.request_gimbal(gimbal(start, 100), start));
    control.update_host(false, 1, start + 10ms);
    EXPECT_FALSE(control.update(start + 10ms).chassis_request);
    EXPECT_FALSE(control.update(start + 10ms).gimbal_request);
    control.update_host(true, 2, start + 20ms);
    EXPECT_FALSE(control.request_chassis(chassis(start + 5ms, 101), start + 21ms));
    EXPECT_FALSE(control.request_gimbal(gimbal(start + 5ms, 101), start + 21ms));
    EXPECT_TRUE(control.request_chassis(chassis(start + 21ms, 1), start + 21ms));
    EXPECT_TRUE(control.request_gimbal(gimbal(start + 21ms, 1), start + 21ms));
    control.update_host(true, 3, start + 22ms);
    EXPECT_FALSE(control.update(start + 22ms).chassis_request);
    EXPECT_FALSE(control.update(start + 22ms).gimbal_request);
}

TEST(MotionControlTest, HostTimeoutDiscardsRequests) {
    MotionControl control(config());
    const TimePoint start{};
    control.update_host(true, 1, start);
    ASSERT_TRUE(control.request_chassis(chassis(start + 900ms, 900), start + 900ms));
    EXPECT_TRUE(control.update(start + 999ms).chassis_request);
    const auto stale = control.update(start + 1000ms);
    EXPECT_FALSE(stale.session);
    EXPECT_FALSE(stale.chassis_request);
    control.update_host(true, 1, start + 1001ms);
    EXPECT_FALSE(control.update(start + 1001ms).chassis_request);
}

#include "motion_control/motion_control.hpp"

#include <chrono>
#include <gtest/gtest.h>

using namespace std::chrono_literals;
using motion_control::Mode;
using motion_control::MotionConfig;
using motion_control::MotionControl;
using motion_control::VelocityRequest;
using motion_control::TimePoint;

TEST(MotionControlTest, MissingFirmwareProtocolKeepsMotionDisabled) {
    MotionControl control(MotionConfig{200ms, 1000ms, false});
    const TimePoint start{};
    EXPECT_EQ(control.update(start).mode, Mode::initializing);
    control.update_host(true, 1, start);
    control.update_robot(true, start);
    const auto state = control.update(start);
    EXPECT_EQ(state.mode, Mode::standby);
    EXPECT_FALSE(state.output_available);
    EXPECT_FALSE(control.authorize(true, start));
    EXPECT_FALSE(control.request(VelocityRequest{1.0, 0.0, 0.0, start}, start));
}

TEST(MotionControlTest, RequestExpiresAndSessionChangeRequiresNewAuthorization) {
    MotionControl control(MotionConfig{200ms, 1000ms, true});
    const TimePoint start{};
    control.update_host(true, 1, start);
    control.update_robot(true, start);
    ASSERT_TRUE(control.authorize(true, start));
    ASSERT_TRUE(control.request(VelocityRequest{1.0, 0.2, 0.1, start}, start));
    EXPECT_EQ(control.update(start + 100ms).mode, Mode::running);
    auto expired = control.update(start + 200ms);
    EXPECT_EQ(expired.mode, Mode::standby);
    EXPECT_FALSE(expired.authorized);
    EXPECT_FALSE(control.request(VelocityRequest{1.0, 0.0, 0.0, start}, start + 201ms));
    ASSERT_TRUE(control.authorize(true, start + 202ms));
    ASSERT_TRUE(control.request(VelocityRequest{0.5, 0.0, 0.0, start + 202ms}, start + 202ms));
    control.update_host(true, 2, start + 203ms);
    const auto changed = control.update(start + 203ms);
    EXPECT_EQ(changed.mode, Mode::standby);
    EXPECT_FALSE(changed.authorized);
    EXPECT_FALSE(changed.active_request);
}

TEST(MotionControlTest, DisconnectionAndStaleStatusRevokeMotion) {
    MotionControl control(MotionConfig{200ms, 1000ms, true});
    const TimePoint start{};
    control.update_host(true, 1, start);
    control.update_robot(true, start);
    ASSERT_TRUE(control.authorize(true, start));
    ASSERT_TRUE(control.request(VelocityRequest{1.0, 0.0, 0.0, start}, start));
    control.update_host(false, 1, start + 1ms);
    EXPECT_EQ(control.update(start + 1ms).mode, Mode::fault);
    control.update_host(true, 2, start + 2ms);
    EXPECT_EQ(control.update(start + 2ms).mode, Mode::standby);
    EXPECT_FALSE(control.update(start + 2ms).authorized);
    EXPECT_EQ(control.update(start + 1001ms).mode, Mode::fault);
}

TEST(MotionControlTest, DelayedSamplesKeepTheirOriginalExpiry) {
    MotionControl control(MotionConfig{200ms, 1000ms, true});
    const TimePoint generated{};
    const auto received = generated + 190ms;
    control.update_host(true, 1, generated);
    control.update_robot(true, generated);
    ASSERT_TRUE(control.authorize(true, received));
    ASSERT_TRUE(control.request(VelocityRequest{1.0, 0.0, 0.0, generated}, received));
    EXPECT_EQ(control.update(generated + 199ms).mode, Mode::running);
    EXPECT_FALSE(control.update(generated + 200ms).authorized);

    EXPECT_EQ(control.update(generated + 999ms).mode, Mode::standby);
    EXPECT_EQ(control.update(generated + 1000ms).mode, Mode::fault);
}

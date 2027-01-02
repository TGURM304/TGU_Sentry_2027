#include "motion_control/dual_yaw_coordinator.hpp"
#include "motion_control/motion_control.hpp"

#include <chrono>
#include <cmath>
#include <numbers>
#include <gtest/gtest.h>

using namespace std::chrono_literals;
using motion_control::DualYawConfig;
using motion_control::DualYawCoordinator;
using motion_control::GimbalFeedback;
using motion_control::GimbalMode;
using motion_control::GimbalRequest;
using motion_control::MotionConfig;
using motion_control::MotionControl;
using motion_control::TimePoint;
using motion_control::VelocityRequest;

namespace {
    MotionConfig config() {
        MotionConfig cfg;
        cfg.request_timeout = 200ms;
        cfg.host_timeout = 1000ms;
        cfg.imu_timeout = 500ms;
        cfg.joint_timeout = 500ms;
        return cfg;
    }

    VelocityRequest chassis(TimePoint at, std::int64_t stamp_ns, double forward = 1.0) {
        return {forward, 0.2, 0.1, at, stamp_ns};
    }

    GimbalRequest gimbal(TimePoint at, std::int64_t stamp_ns, double yaw = 0.1,
                         double pitch = -0.2, GimbalMode mode = GimbalMode::TRACK) {
        GimbalRequest req;
        req.reference_frame_id = "imu_reference";
        req.mode = mode;
        req.yaw_delta_rad = yaw;
        req.pitch_delta_rad = pitch;
        req.generated_at = at;
        req.stamp_ns = stamp_ns;
        return req;
    }

    void feed_sensors(MotionControl &control, TimePoint at, double yaw_rad = 0.0,
                      double pitch_rad = 0.0, double small_yaw_joint_rad = 0.0) {
        control.update_imu(yaw_rad, pitch_rad, at);
        control.update_joint(small_yaw_joint_rad, at);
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
    feed_sensors(control, start);
    ASSERT_TRUE(control.request_chassis(chassis(start, 100), start));
    ASSERT_TRUE(control.request_gimbal(gimbal(start, 100), start));
    EXPECT_FALSE(control.update(start + 200ms).chassis_request);
    EXPECT_FALSE(control.update(start + 200ms).active_gimbal_request);
    EXPECT_FALSE(control.request_chassis(chassis(start + 201ms, 100), start + 201ms));
    EXPECT_FALSE(control.request_gimbal(gimbal(start + 201ms, 99), start + 201ms));
    EXPECT_TRUE(control.request_chassis(chassis(start + 201ms, 101), start + 201ms));
    EXPECT_TRUE(control.request_gimbal(gimbal(start + 201ms, 101), start + 201ms));
}

TEST(MotionControlTest, RequiresFreshImuAndJointFeedbackForGimbalOutput) {
    MotionControl control(config());
    const TimePoint start{};
    control.update_host(true, 1, start);
    ASSERT_TRUE(control.request_gimbal(gimbal(start, 100, 0.15, -0.05), start));

    const auto without_sensors = control.update(start + 10ms);
    EXPECT_TRUE(without_sensors.active_gimbal_request);
    EXPECT_FALSE(without_sensors.gimbal_command);
    EXPECT_FALSE(without_sensors.imu_fresh);
    EXPECT_FALSE(without_sensors.joint_fresh);

    feed_sensors(control, start + 15ms, 0.2, 0.0, 0.05);
    const auto ready = control.update(start + 20ms);
    ASSERT_TRUE(ready.gimbal_command);
    EXPECT_TRUE(ready.imu_fresh);
    EXPECT_TRUE(ready.joint_fresh);
    EXPECT_EQ(ready.gimbal_command->mode, GimbalMode::TRACK);
    EXPECT_NEAR(ready.gimbal_command->small_yaw_target_rad, 0.35, 1e-6);
    EXPECT_NEAR(ready.gimbal_command->big_yaw_target_rad, 0.15, 1e-6);
}

TEST(MotionControlTest, ChassisAndGimbalHaveIndependentLifetimes) {
    MotionControl control(config());
    const TimePoint start{};
    control.update_host(true, 1, start);
    feed_sensors(control, start);
    ASSERT_TRUE(control.request_gimbal(gimbal(start, 100), start));
    ASSERT_TRUE(control.request_chassis(chassis(start + 100ms, 100), start + 100ms));
    const auto state = control.update(start + 200ms);
    EXPECT_FALSE(state.active_gimbal_request);
    EXPECT_FALSE(state.gimbal_command);
    EXPECT_TRUE(state.chassis_request);
    EXPECT_EQ(state.session, 1U);
}

TEST(MotionControlTest, DisconnectAndSessionChangeDiscardOldRequests) {
    MotionControl control(config());
    const TimePoint start{};
    control.update_host(true, 1, start);
    feed_sensors(control, start);
    ASSERT_TRUE(control.request_chassis(chassis(start, 100), start));
    ASSERT_TRUE(control.request_gimbal(gimbal(start, 100), start));
    control.update_host(false, 1, start + 10ms);
    EXPECT_FALSE(control.update(start + 10ms).chassis_request);
    EXPECT_FALSE(control.update(start + 10ms).active_gimbal_request);
    control.update_host(true, 2, start + 20ms);
    EXPECT_FALSE(control.request_chassis(chassis(start + 5ms, 101), start + 21ms));
    EXPECT_FALSE(control.request_gimbal(gimbal(start + 5ms, 101), start + 21ms));
    EXPECT_TRUE(control.request_chassis(chassis(start + 21ms, 1), start + 21ms));
    EXPECT_TRUE(control.request_gimbal(gimbal(start + 21ms, 1), start + 21ms));
    control.update_host(true, 3, start + 22ms);
    EXPECT_FALSE(control.update(start + 22ms).chassis_request);
    EXPECT_FALSE(control.update(start + 22ms).active_gimbal_request);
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

TEST(MotionControlTest, ModePriorityArbitrationTrackOverridesTurnAndSearch) {
    MotionControl control(config());
    const TimePoint start{};
    control.update_host(true, 1, start);
    feed_sensors(control, start, 0.0, 0.0, 0.0);

    GimbalRequest search;
    search.mode = GimbalMode::SEARCH;
    search.generated_at = start;
    search.stamp_ns = 100;
    ASSERT_TRUE(control.request_gimbal_command(search, start));
    auto st = control.update(start + 10ms);
    ASSERT_TRUE(st.gimbal_command);
    EXPECT_EQ(st.gimbal_command->mode, GimbalMode::SEARCH);

    auto turn = gimbal(start + 20ms, 200, 1.0, 0.0, GimbalMode::TURN);
    turn.turn_relative = true;
    ASSERT_TRUE(control.request_gimbal_command(turn, start + 20ms));
    st = control.update(start + 30ms);
    ASSERT_TRUE(st.gimbal_command);
    EXPECT_EQ(st.gimbal_command->mode, GimbalMode::TURN);

    auto track = gimbal(start + 40ms, 300, 0.12, -0.04, GimbalMode::TRACK);
    track.fire_permitted = true;
    ASSERT_TRUE(control.request_gimbal(track, start + 40ms));
    st = control.update(start + 50ms);
    ASSERT_TRUE(st.gimbal_command);
    EXPECT_EQ(st.gimbal_command->mode, GimbalMode::TRACK);
    EXPECT_TRUE(st.gimbal_command->fire_permitted);

    // 取消跟踪后，仍未过期的转向请求无缝接管
    GimbalRequest cancel_track;
    cancel_track.mode = GimbalMode::HOLD;
    cancel_track.generated_at = start + 60ms;
    cancel_track.stamp_ns = 301;
    ASSERT_TRUE(control.request_gimbal(cancel_track, start + 60ms));
    st = control.update(start + 70ms);
    ASSERT_TRUE(st.gimbal_command);
    EXPECT_EQ(st.gimbal_command->mode, GimbalMode::TURN);
}

TEST(MotionControlTest, UnwrapsImuYawAcrossPiBoundary) {
    MotionControl control(config());
    const TimePoint start{};
    control.update_host(true, 1, start);
    control.update_imu(3.10, 0.0, start);
    control.update_joint(0.05, start);
    auto req = gimbal(start, 100, 0.0, 0.0, GimbalMode::TRACK);
    req.reference_attitude_valid = true;
    req.reference_yaw_rad = 3.10;
    req.reference_pitch_rad = 0.0;
    ASSERT_TRUE(control.request_gimbal(req, start));
    const auto first = control.update(start + 10ms);
    ASSERT_TRUE(first.gimbal_command);

    // 跨过 +pi 跳变到 -3.10，展开后应连续增长而非跳变 2*pi
    control.update_imu(-3.10, 0.0, start + 20ms);
    control.update_joint(0.05, start + 20ms);
    req.reference_yaw_rad = -3.10;
    req.generated_at = start + 20ms;
    req.stamp_ns = 200;
    ASSERT_TRUE(control.request_gimbal(req, start + 20ms));
    const auto second = control.update(start + 30ms);
    ASSERT_TRUE(second.gimbal_command);
    EXPECT_NEAR(second.gimbal_command->small_yaw_target_rad -
                    first.gimbal_command->small_yaw_target_rad,
                2.0 * std::numbers::pi - 6.20, 1e-4);
}

TEST(DualYawCoordinatorTest, DeadbandAndHysteresisAvoidChattering) {
    DualYawConfig cfg;
    cfg.deadband_enter_rad = 0.10;
    cfg.deadband_exit_rad = 0.25;
    cfg.big_yaw_max_vel_radps = 2.0;
    cfg.big_yaw_max_accel_radps2 = 6.0;
    DualYawCoordinator coordinator(cfg);

    GimbalFeedback fb{0.0, 0.0, 0.0, 0.0};
    GimbalRequest req;
    req.mode = GimbalMode::TRACK;
    req.reference_attitude_valid = true;
    req.reference_yaw_rad = 0.0;
    req.reference_pitch_rad = 0.0;
    req.yaw_delta_rad = 0.18; // 小于 deadband_exit，大 yaw 应保持静止
    req.pitch_delta_rad = 0.05;
    req.stamp_ns = 1;

    for (int i = 0; i < 20; ++i) {
        const auto out = coordinator.step(req, fb, 0.01);
        EXPECT_FALSE(out.big_yaw_following);
        EXPECT_NEAR(out.big_yaw_target_rad, 0.0, 1e-9);
        EXPECT_NEAR(out.big_yaw_vel_ff_radps, 0.0, 1e-9);
        EXPECT_NEAR(out.small_yaw_target_rad, 0.18, 1e-6);
    }

    // 超出 deadband_exit 后触发大 yaw 平滑跟随
    req.yaw_delta_rad = 0.45;
    req.stamp_ns = 2;
    double prev_vel = 0.0;
    double prev_big = 0.0;
    for (int i = 0; i < 40; ++i) {
        const auto out = coordinator.step(req, fb, 0.01);
        EXPECT_TRUE(out.big_yaw_following);
        EXPECT_LE(std::abs(out.big_yaw_vel_ff_radps), cfg.big_yaw_max_vel_radps + 1e-6);
        EXPECT_LE(std::abs(out.big_yaw_vel_ff_radps - prev_vel) / 0.01,
                  cfg.big_yaw_max_accel_radps2 + 1e-3);
        EXPECT_GE(out.big_yaw_target_rad, prev_big - 1e-9);
        prev_vel = out.big_yaw_vel_ff_radps;
        prev_big = out.big_yaw_target_rad;
        fb.big_yaw_inertial_rad = out.big_yaw_target_rad;
        fb.small_yaw_inertial_rad = out.small_yaw_target_rad;
        fb.small_yaw_joint_rad = fb.small_yaw_inertial_rad - fb.big_yaw_inertial_rad;
    }

    // 处于滞回区间 (enter, exit) 内时仍继续跟随，直到小于 deadband_enter 才停止
    bool stopped = false;
    for (int i = 0; i < 150; ++i) {
        const auto out = coordinator.step(req, fb, 0.01);
        fb.big_yaw_inertial_rad = out.big_yaw_target_rad;
        fb.small_yaw_inertial_rad = out.small_yaw_target_rad;
        fb.small_yaw_joint_rad = fb.small_yaw_inertial_rad - fb.big_yaw_inertial_rad;
        if (!out.big_yaw_following) {
            EXPECT_LE(std::abs(fb.small_yaw_joint_rad), cfg.deadband_enter_rad + 1e-4);
            stopped = true;
            break;
        }
    }
    EXPECT_TRUE(stopped);
}

TEST(DualYawCoordinatorTest, EnforcesIndependentSmallYawAndPitchSoftLimits) {
    DualYawConfig cfg;
    cfg.small_yaw_soft_min_rad = -0.75;
    cfg.small_yaw_soft_max_rad = 0.75;
    cfg.pitch_min_rad = -0.35;
    cfg.pitch_max_rad = 0.37;
    DualYawCoordinator coordinator(cfg);

    GimbalFeedback fb{1.0, 0.0, 0.0, 1.0};
    GimbalRequest req;
    req.mode = GimbalMode::TRACK;
    req.reference_attitude_valid = true;
    req.reference_yaw_rad = 1.0;
    req.reference_pitch_rad = 0.0;
    req.yaw_delta_rad = 1.5;
    req.pitch_delta_rad = 0.9;
    req.stamp_ns = 1;

    const auto out = coordinator.step(req, fb, 0.01);
    EXPECT_LE(out.small_yaw_target_rad - fb.big_yaw_inertial_rad,
              cfg.small_yaw_soft_max_rad + 1e-6);
    EXPECT_DOUBLE_EQ(out.pitch_target_rad, cfg.pitch_max_rad);
}

TEST(DualYawCoordinatorTest, SearchModeMovesAllThreeAxesIndependently) {
    DualYawConfig cfg;
    cfg.search_big_yaw_speed_radps = 1.5;
    cfg.search_small_yaw_amplitude_rad = 0.30;
    cfg.search_small_yaw_period_s = 2.0;
    cfg.search_pitch_min_rad = -0.30;
    cfg.search_pitch_max_rad = 0.0;
    cfg.search_pitch_period_s = 3.0;
    DualYawCoordinator coordinator(cfg);

    GimbalFeedback fb{0.2, -0.15, 0.0, 0.2};
    GimbalRequest req;
    req.mode = GimbalMode::SEARCH;
    req.stamp_ns = 1;

    double min_rel = 1e9, max_rel = -1e9;
    double min_pitch = 1e9, max_pitch = -1e9;
    double last_big = fb.big_yaw_inertial_rad;
    for (int i = 0; i < 400; ++i) {
        const auto out = coordinator.step(req, fb, 0.01);
        const double rel = out.small_yaw_target_rad - out.big_yaw_target_rad;
        min_rel = std::min(min_rel, rel);
        max_rel = std::max(max_rel, rel);
        min_pitch = std::min(min_pitch, out.pitch_target_rad);
        max_pitch = std::max(max_pitch, out.pitch_target_rad);
        if (i > 50) {
            EXPECT_NEAR(out.big_yaw_vel_ff_radps, cfg.search_big_yaw_speed_radps, 1e-4);
        }
        last_big = out.big_yaw_target_rad;
        fb.big_yaw_inertial_rad = out.big_yaw_target_rad;
        fb.small_yaw_inertial_rad = out.small_yaw_target_rad;
        fb.small_yaw_joint_rad = rel;
        fb.pitch_inertial_rad = out.pitch_target_rad;
    }
    EXPECT_GT(last_big, 5.0);
    EXPECT_NEAR(max_rel, cfg.search_small_yaw_amplitude_rad, 0.02);
    EXPECT_NEAR(min_rel, -cfg.search_small_yaw_amplitude_rad, 0.02);
    EXPECT_NEAR(min_pitch, cfg.search_pitch_min_rad, 0.01);
    EXPECT_NEAR(max_pitch, cfg.search_pitch_max_rad, 0.01);
}

TEST(DualYawCoordinatorTest, TurnModeAndBumplessTransitions) {
    DualYawConfig cfg;
    cfg.big_yaw_max_vel_radps = 2.5;
    cfg.big_yaw_max_accel_radps2 = 6.0;
    DualYawCoordinator coordinator(cfg);

    GimbalFeedback fb{0.5, -0.1, 0.3, 0.2};
    GimbalRequest turn;
    turn.mode = GimbalMode::TURN;
    turn.turn_relative = true;
    turn.yaw_delta_rad = 1.5;
    turn.pitch_delta_rad = 0.0;
    turn.stamp_ns = 1;

    // 切入 TURN 首帧应连续无突变
    const auto first = coordinator.step(turn, fb, 0.01);
    EXPECT_LT(std::abs(first.big_yaw_target_rad - fb.big_yaw_inertial_rad), 0.05);
    EXPECT_LT(std::abs(first.small_yaw_target_rad - fb.small_yaw_inertial_rad), 0.08);
    EXPECT_LT(std::abs(first.pitch_target_rad - fb.pitch_inertial_rad), 0.05);

    double prev_big = first.big_yaw_target_rad;
    double prev_small = first.small_yaw_target_rad;
    double prev_pitch = first.pitch_target_rad;
    for (int i = 0; i < 200; ++i) {
        fb.big_yaw_inertial_rad = prev_big;
        fb.small_yaw_inertial_rad = prev_small;
        fb.small_yaw_joint_rad = prev_small - prev_big;
        fb.pitch_inertial_rad = prev_pitch;
        const auto out = coordinator.step(turn, fb, 0.01);
        prev_big = out.big_yaw_target_rad;
        prev_small = out.small_yaw_target_rad;
        prev_pitch = out.pitch_target_rad;
    }
    EXPECT_NEAR(prev_big, 1.7, 0.02);
    EXPECT_NEAR(prev_small - prev_big, 0.0, 0.01);
    // 相对转向且俯仰增量为 0 时保持当前俯仰角
    EXPECT_NEAR(prev_pitch, -0.1, 0.01);

    // 绝对转向到指定航向与零俯仰
    turn.turn_relative = false;
    turn.yaw_delta_rad = 0.5;
    turn.pitch_delta_rad = 0.0;
    turn.stamp_ns = 2;
    for (int i = 0; i < 200; ++i) {
        fb.big_yaw_inertial_rad = prev_big;
        fb.small_yaw_inertial_rad = prev_small;
        fb.small_yaw_joint_rad = prev_small - prev_big;
        fb.pitch_inertial_rad = prev_pitch;
        const auto out = coordinator.step(turn, fb, 0.01);
        prev_big = out.big_yaw_target_rad;
        prev_small = out.small_yaw_target_rad;
        prev_pitch = out.pitch_target_rad;
    }
    EXPECT_NEAR(prev_big, 0.5, 0.02);
    EXPECT_NEAR(prev_small - prev_big, 0.0, 0.01);
    EXPECT_NEAR(prev_pitch, 0.0, 0.01);

    // 从 TURN 无扰动切换到 SEARCH
    GimbalRequest search;
    search.mode = GimbalMode::SEARCH;
    search.stamp_ns = 3;
    fb.big_yaw_inertial_rad = prev_big;
    fb.small_yaw_inertial_rad = prev_small;
    fb.small_yaw_joint_rad = 0.0;
    fb.pitch_inertial_rad = prev_pitch;
    const auto after_switch = coordinator.step(search, fb, 0.01);
    EXPECT_LT(std::abs(after_switch.big_yaw_target_rad - prev_big), 0.05);
    EXPECT_LT(std::abs(after_switch.small_yaw_target_rad - prev_small), 0.05);
    EXPECT_LT(std::abs(after_switch.pitch_target_rad - prev_pitch), 0.05);
}

TEST(MotionControlTest, ClampsChassisVelocityWithinLimits) {
    auto cfg = config();
    cfg.chassis_max_linear_speed_mps = 2.0;
    cfg.chassis_max_yaw_rate_radps = 5.0;
    MotionControl control(cfg);
    const TimePoint start{};
    control.update_host(true, 1, start);

    ASSERT_TRUE(control.request_chassis(VelocityRequest{3.0, 4.0, -9.0, start, 100}, start));
    const auto st = control.update(start + 10ms);
    ASSERT_TRUE(st.chassis_request);
    EXPECT_NEAR(st.chassis_request->forward_mps, 1.2, 1e-6);
    EXPECT_NEAR(st.chassis_request->left_mps, 1.6, 1e-6);
    EXPECT_NEAR(st.chassis_request->yaw_rate_radps, -5.0, 1e-6);

    auto invalid = config();
    invalid.chassis_max_linear_speed_mps = 0.0;
    EXPECT_THROW((void)MotionControl(invalid), std::invalid_argument);
}

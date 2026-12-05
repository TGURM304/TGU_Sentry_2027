#include "robot_state/state_buffer.hpp"

#include <chrono>

#include <gtest/gtest.h>

using namespace std::chrono_literals;

namespace {
    robot_state::LocalState sample(std::int64_t stamp, robot_state::SteadyClock::time_point time) {
        robot_state::LocalState state;
        state.stamp_ns = stamp;
        state.received_at = time;
        state.frame_id = "imu_link";
        state.angular_velocity.valid = true;
        return state;
    }
}

TEST(StateBuffer, BoundsRangeExpiryAndClear) {
    robot_state::StateBuffer<robot_state::LocalState> history(2, 100ms);
    const auto start = robot_state::SteadyClock::now();
    EXPECT_EQ(history.latest(start, 50ms).status, robot_state::LookupStatus::missing);
    EXPECT_EQ(history.insert(sample(10, start)), robot_state::InsertResult::accepted);
    EXPECT_EQ(history.insert(sample(20, start + 10ms)), robot_state::InsertResult::accepted);
    EXPECT_EQ(history.insert(sample(30, start + 20ms)), robot_state::InsertResult::accepted);
    EXPECT_EQ(history.size(start + 20ms), 2U);
    const auto range = history.range(15, 25, start + 20ms);
    ASSERT_EQ(range.size(), 1U);
    EXPECT_EQ(range.front().stamp_ns, 20);
    EXPECT_EQ(history.latest(start + 69ms, 50ms).status, robot_state::LookupStatus::valid);
    EXPECT_EQ(history.latest(start + 70ms, 50ms).status, robot_state::LookupStatus::expired);
    EXPECT_FALSE(history.latest(start + 70ms, 50ms).value.has_value());
    EXPECT_EQ(history.size(start + 120ms), 0U);
    EXPECT_EQ(history.latest(start + 120ms, 50ms).status, robot_state::LookupStatus::expired);
    history.clear();
    EXPECT_EQ(history.latest(start + 120ms, 50ms).status, robot_state::LookupStatus::missing);
}

TEST(StateBuffer, RejectsDuplicateBackwardAndInvalidTimestamps) {
    robot_state::StateBuffer<robot_state::LocalState> history(3, 100ms);
    const auto start = robot_state::SteadyClock::now();
    EXPECT_EQ(history.insert(sample(0, start)), robot_state::InsertResult::invalid_stamp);
    EXPECT_EQ(history.insert(sample(10, start)), robot_state::InsertResult::accepted);
    EXPECT_EQ(history.insert(sample(10, start + 1ms)), robot_state::InsertResult::duplicate);
    EXPECT_EQ(history.insert(sample(9, start + 2ms)), robot_state::InsertResult::out_of_order);
    EXPECT_EQ(history.size(start + 2ms), 1U);
    EXPECT_EQ(history.insert(sample(11, start + 101ms)), robot_state::InsertResult::accepted);
    EXPECT_EQ(history.size(start + 101ms), 1U);
}

TEST(StateBuffer, LocalizationFailureDoesNotChangeLocalHistory) {
    const auto start = robot_state::SteadyClock::now();
    robot_state::StateBuffer<robot_state::LocalState> local(2, 500ms);
    robot_state::StateBuffer<robot_state::LocalizationState> localization(2, 100ms);
    EXPECT_EQ(local.insert(sample(10, start)), robot_state::InsertResult::accepted);
    EXPECT_EQ(localization.latest(start, 50ms).status, robot_state::LookupStatus::missing);

    robot_state::LocalizationState pose;
    pose.stamp_ns = 20;
    pose.received_at = start + 10ms;
    pose.position = {{1, 2, 3}, true};
    pose.healthy = true;
    EXPECT_EQ(localization.insert(pose), robot_state::InsertResult::accepted);
    EXPECT_EQ(localization.latest(start + 60ms, 50ms).status, robot_state::LookupStatus::expired);
    EXPECT_EQ(local.latest(start + 60ms, 200ms).status, robot_state::LookupStatus::valid);

    // 模拟异常位姿及定位重启，局部状态继续独立更新
    pose.stamp_ns = 21;
    pose.received_at = start + 70ms;
    pose.position = {{10000, 10000, 10000}, false};
    pose.healthy = false;
    EXPECT_EQ(localization.insert(pose), robot_state::InsertResult::accepted);
    EXPECT_EQ(localization.latest(start + 70ms, 50ms).status, robot_state::LookupStatus::invalid);
    localization.clear();
    EXPECT_EQ(local.insert(sample(11, start + 80ms)), robot_state::InsertResult::accepted);
    const auto current = local.latest(start + 80ms, 200ms);
    ASSERT_TRUE(current.value.has_value());
    EXPECT_EQ(current.value->stamp_ns, 11);
    EXPECT_EQ(local.size(start + 80ms), 2U);
}

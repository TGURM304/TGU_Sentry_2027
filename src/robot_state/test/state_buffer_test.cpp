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
} // namespace

TEST(StateBuffer, BoundsExpiryAndClear) {
    robot_state::StateBuffer<robot_state::LocalState> history(2, 100ms);
    const auto start = robot_state::SteadyClock::now();
    EXPECT_EQ(history.latest(start, 50ms).status, robot_state::LookupStatus::missing);
    EXPECT_EQ(history.insert(sample(10, start)), robot_state::InsertResult::accepted);
    EXPECT_EQ(history.insert(sample(20, start + 10ms)), robot_state::InsertResult::accepted);
    EXPECT_EQ(history.insert(sample(30, start + 20ms)), robot_state::InsertResult::accepted);
    EXPECT_EQ(history.size(start + 20ms), 2U);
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

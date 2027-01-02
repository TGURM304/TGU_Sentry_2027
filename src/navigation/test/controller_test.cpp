#include "pure_pursuit_tracker.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <stdexcept>
#include <vector>

namespace navigation {
namespace {
constexpr double kPi = std::numbers::pi;

TrackerConfig default_config() {
    TrackerConfig cfg;
    cfg.max_speed = 2.0;
    cfg.recovery_max_speed = 0.5;
    cfg.min_speed = 0.1;
    cfg.max_accel = 4.0;
    cfg.max_decel = 4.0;
    cfg.lookahead_min_m = 0.4;
    cfg.lookahead_max_m = 1.0;
    cfg.lookahead_gain = 0.3;
    cfg.goal_tolerance_m = 0.10;
    cfg.goal_hysteresis_m = 0.20;
    cfg.goal_approach_kp = 3.0;
    cfg.curvature_slowdown_angle_rad = kPi / 4.0;
    cfg.min_corner_speed_ratio = 0.35;
    cfg.max_path_deviation_m = 1.5;
    cfg.local_obstacle_check = true;
    cfg.obstacle_check_distance_m = 0.6;
    cfg.collision_radius_m = 0.10;
    cfg.occupied_threshold = 50;
    return cfg;
}

std::vector<Eigen::Vector2d> straight_path(double length, int segments = 10) {
    std::vector<Eigen::Vector2d> path;
    for (int i = 0; i <= segments; ++i) {
        path.emplace_back(length * static_cast<double>(i) / static_cast<double>(segments), 0.0);
    }
    return path;
}

TEST(TrackerFactoryTest, CreatesPurePursuitAndRejectsUnknownType) {
    const auto cfg = default_config();
    auto tracker = create_tracker("pure_pursuit", cfg);
    ASSERT_NE(tracker, nullptr);
    EXPECT_THROW(create_tracker("unknown_tracker", cfg), std::invalid_argument);

    auto bad = cfg;
    bad.max_speed = 0.0;
    EXPECT_THROW(create_tracker("pure_pursuit", bad), std::invalid_argument);
}

TEST(PurePursuitTrackerTest, RotatesVelocityIntoBaseLinkFrame) {
    auto tracker = create_tracker("pure_pursuit", default_config());
    TrackingInput input;
    input.position = Eigen::Vector2d(0.0, 0.0);
    input.yaw = kPi / 2.0;  // 车头朝向 map +Y，目标在 map +X，应向车体右侧（-Y）平移
    input.path = straight_path(4.0);
    input.dt = 0.05;

    const auto out = tracker->compute(input);
    EXPECT_EQ(out.state, TrackingState::TRACKING);
    EXPECT_GT(out.velocity_map.x(), 0.15);
    EXPECT_NEAR(out.velocity_map.y(), 0.0, 1e-6);
    EXPECT_NEAR(out.velocity_base.x(), 0.0, 1e-6);
    EXPECT_NEAR(out.velocity_base.y(), -out.velocity_map.x(), 1e-6);
    EXPECT_FALSE(out.predicted_trajectory.empty());
}

TEST(PurePursuitTrackerTest, EnforcesAccelLimitAndGoalBrakingWithHysteresis) {
    auto cfg = default_config();
    cfg.max_accel = 2.0;
    cfg.max_speed = 2.0;
    auto tracker = create_tracker("pure_pursuit", cfg);

    TrackingInput input;
    input.position = Eigen::Vector2d(0.0, 0.0);
    input.yaw = 0.0;
    input.path = straight_path(3.0, 30);
    input.dt = 0.02;

    // 首个周期受加速度限幅，速度不超过 max_accel * dt = 0.04
    const auto first = tracker->compute(input);
    EXPECT_EQ(first.state, TrackingState::TRACKING);
    EXPECT_LE(first.velocity_map.norm(), 0.04 + 1e-6);

    // 模拟闭环走到终点，验证平稳减速并在容差内进入 ARRIVED
    Eigen::Vector2d pos = input.position;
    TrackingOutput out;
    bool reached = false;
    for (int step = 0; step < 300; ++step) {
        input.position = pos;
        input.velocity_map = out.velocity_map;
        input.has_odometry_velocity = true;
        out = tracker->compute(input);
        pos += out.velocity_map * input.dt;
        if (out.state == TrackingState::ARRIVED) {
            reached = true;
            break;
        }
    }
    EXPECT_TRUE(reached);
    EXPECT_LE((pos - input.path.back()).norm(), cfg.goal_tolerance_m + 0.01);
    EXPECT_NEAR(out.velocity_base.norm(), 0.0, 1e-9);

    // 在滞回半径内小幅漂移仍保持 ARRIVED，避免终点震荡
    input.position = Eigen::Vector2d(2.85, 0.0);
    const auto hold = tracker->compute(input);
    EXPECT_EQ(hold.state, TrackingState::ARRIVED);
    EXPECT_NEAR(hold.velocity_base.norm(), 0.0, 1e-9);

    // 超出滞回半径后恢复跟踪
    input.position = Eigen::Vector2d(2.70, 0.0);
    const auto resume = tracker->compute(input);
    EXPECT_EQ(resume.state, TrackingState::TRACKING);
    EXPECT_GT(resume.velocity_base.x(), 0.0);
}

TEST(PurePursuitTrackerTest, SlowsDownOnSharpCornerAndRespectsRecoveryCap) {
    const auto cfg = default_config();
    auto straight_tracker = create_tracker("pure_pursuit", cfg);
    auto corner_tracker = create_tracker("pure_pursuit", cfg);

    TrackingInput straight_in;
    straight_in.position = Eigen::Vector2d(0.0, 0.0);
    straight_in.path = straight_path(4.0, 20);
    straight_in.dt = 0.5;

    TrackingInput corner_in = straight_in;
    corner_in.path = {
        {0.0, 0.0},
        {0.3, 0.0},
        {0.3, 0.8},
        {0.3, 2.0},
    };

    const auto straight_out = straight_tracker->compute(straight_in);
    const auto corner_out = corner_tracker->compute(corner_in);
    EXPECT_EQ(straight_out.state, TrackingState::TRACKING);
    EXPECT_EQ(corner_out.state, TrackingState::TRACKING);
    EXPECT_LT(corner_out.velocity_map.norm(), straight_out.velocity_map.norm());

    // 脱困模式限制在 recovery_max_speed 以内
    auto recovery_tracker = create_tracker("pure_pursuit", cfg);
    TrackingInput rec_in = straight_in;
    rec_in.recovering = true;
    rec_in.dt = 1.0;
    const auto rec_out = recovery_tracker->compute(rec_in);
    EXPECT_EQ(rec_out.state, TrackingState::RECOVERING);
    EXPECT_LE(rec_out.velocity_map.norm(), cfg.recovery_max_speed + 1e-6);
}

TEST(PurePursuitTrackerTest, StopsOnForwardLocalObstacleAndAllowsRecoveryEscape) {
    const auto cfg = default_config();
    auto tracker = create_tracker("pure_pursuit", cfg);

    std::vector<std::int8_t> data(40 * 40, 0);
    LocalCostmap local_map;
    local_map.origin_x = -1.0;
    local_map.origin_y = -1.0;
    local_map.resolution = 0.05;
    local_map.width = 40;
    local_map.height = 40;
    local_map.occupied_threshold = 50;
    local_map.data = &data;

    // 在正前方 x=0.30, y=0.0 放置障碍栅格
    const int ox = static_cast<int>((0.30 - local_map.origin_x) / local_map.resolution);
    const int oy = static_cast<int>((0.00 - local_map.origin_y) / local_map.resolution);
    data[static_cast<std::size_t>(oy) * 40 + static_cast<std::size_t>(ox)] = 100;

    TrackingInput input;
    input.position = Eigen::Vector2d(0.0, 0.0);
    input.yaw = 0.0;
    input.path = straight_path(3.0);
    input.local_map = &local_map;
    input.dt = 0.05;

    const auto blocked_out = tracker->compute(input);
    EXPECT_EQ(blocked_out.state, TrackingState::BLOCKED);
    EXPECT_NEAR(blocked_out.velocity_base.norm(), 0.0, 1e-9);

    // 脱困状态下允许按规划器已校验的脱困路径缓慢退出
    input.recovering = true;
    const auto escape_out = tracker->compute(input);
    EXPECT_EQ(escape_out.state, TrackingState::RECOVERING);
    EXPECT_GT(escape_out.velocity_base.x(), 0.0);

    // 障碍物在车后方（x=-0.30）时不应阻塞向前运动
    std::fill(data.begin(), data.end(), 0);
    const int bx = static_cast<int>((-0.30 - local_map.origin_x) / local_map.resolution);
    data[static_cast<std::size_t>(oy) * 40 + static_cast<std::size_t>(bx)] = 100;
    input.recovering = false;
    const auto clear_out = tracker->compute(input);
    EXPECT_EQ(clear_out.state, TrackingState::TRACKING);
    EXPECT_GT(clear_out.velocity_base.x(), 0.0);
}

TEST(PurePursuitTrackerTest, StopsWhenPathDeviationExceedsLimitOrLoopbackNotPrematureArrival) {
    const auto cfg = default_config();
    auto tracker = create_tracker("pure_pursuit", cfg);

    // U 形绕障路径起终点接近但剩余弧长很长，不应误判为已到达
    TrackingInput loop_in;
    loop_in.position = Eigen::Vector2d(0.0, 0.0);
    loop_in.path = {
        {0.0, 0.0},
        {1.0, 0.0},
        {1.0, 0.5},
        {0.05, 0.0},
    };
    loop_in.dt = 0.05;
    const auto loop_out = tracker->compute(loop_in);
    EXPECT_EQ(loop_out.state, TrackingState::TRACKING);
    EXPECT_GT(loop_out.velocity_map.x(), 0.0);

    // 偏离路径超过 max_path_deviation_m 时触发 BLOCKED 停车
    TrackingInput dev_in;
    dev_in.position = Eigen::Vector2d(0.0, 2.5);
    dev_in.path = straight_path(3.0);
    dev_in.dt = 0.05;
    const auto dev_out = tracker->compute(dev_in);
    EXPECT_EQ(dev_out.state, TrackingState::BLOCKED);
    EXPECT_NEAR(dev_out.velocity_base.norm(), 0.0, 1e-9);
}
}  // namespace
}  // namespace navigation

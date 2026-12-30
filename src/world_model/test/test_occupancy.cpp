#include "world_model/world_model.hpp"
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <gtest/gtest.h>

namespace world_model {
namespace {
const Point origin(0.025, 0.025, 0.2);
const grid_map::Position target(1.025, 0.025);
const MapConfig local{4.0, 0.05, 1.0, 1}, global{10.0, 0.05, 3.0, 3};
const Sensor sensor{4.0, 0.05, 0.8, 3.0, origin, Point::Constant(-0.1), Point::Constant(0.1),
                    Transform::Identity()};

Points floorPoints() {
    Points points;
    for (int i = 0; i < 10; ++i)
        for (int j = 0; j < 10; ++j)
            points.emplace_back(-1.0 - 0.1 * i, -1.0 - 0.1 * j, -0.3);
    return points;
}

Observation hit(int64_t stamp) {
    return {stamp, origin, Point::Zero(), -0.3, {}, {{1.025, 0.025, -0.22}}};
}

float at(const Occupancy &grid, const char *layer = "occupancy") {
    return grid.snapshot()->map.atPosition(layer, target);
}

TEST(Observation, WallIsNotFloor) {
    ObservationFilter filter(sensor);
    Points wall;
    for (int i = 0; i < 100; ++i) wall.emplace_back(1, i * 0.02, -0.3);
    EXPECT_FALSE(filter.process(1, Transform::Identity(), wall));
}

TEST(Observation, FloorPeakIgnoresOverheadReturns) {
    ObservationFilter filter(sensor);
    Points walls;
    for (int i = 0; i < 40; ++i) {
        for (int j = 0; j < 20; ++j)
            walls.emplace_back(j % 2 ? 1.0 : -1.0, j * 0.05, -0.01 - 0.02 * i);
    }
    EXPECT_FALSE(filter.process(1, Transform::Identity(), walls));
    auto points = floorPoints();
    for (int i = 0; i < 3000; ++i)
        points.emplace_back((i % 60) * 0.04, (i / 60) * 0.04, 1.5);
    const auto frame = filter.process(2, Transform::Identity(), points);
    ASSERT_TRUE(frame);
    EXPECT_NEAR(frame->floor, -0.3, 1e-6);
    EXPECT_EQ(frame->ground.size(), 100u);
}

TEST(Observation, ProjectionAndSnapshot) {
    WorldModel model(sensor, local, global);
    auto points = floorPoints();
    points.emplace_back(1.025, 0.025, -0.3);
    points.emplace_back(1.025, 0.025, -0.22);
    points.emplace_back(1.025, 0.025, -0.22);
    points.emplace_back(2.025, 0.025, 0.7);
    points.emplace_back(0, 0, 0);
    auto frame = model.update(123456789, Transform::Identity(), points);
    ASSERT_TRUE(frame);
    EXPECT_EQ(frame->ground.size(), 101u);
    EXPECT_EQ(frame->obstacles.size(), 2u);
    EXPECT_TRUE(std::isnan(at(model.global())));
    auto view = model.local().snapshot();
    model.reset();
    EXPECT_FALSE(model.local().valid());
    EXPECT_GT(model.local().snapshot()->version, view->version);
    EXPECT_TRUE(view->valid);
    nav_msgs::msg::OccupancyGrid image;
    grid_map::GridMapRosConverter::toOccupancyGrid(view->map, "occupancy", 0, 1, image);
    EXPECT_EQ(image.header.frame_id, "map");
    EXPECT_EQ(image.header.stamp.nanosec, 123456789u);
    EXPECT_EQ(image.info.origin.position.x, -2);
    EXPECT_NEAR(image.data.at(40 * 80 + 60), 82, 1);
}

TEST(Occupancy, RollingBufferAndHeightAwareClearing) {
    Occupancy grid(local, true);
    auto frame = hit(1);
    ASSERT_TRUE(grid.update(frame, 0.05));
    const float occupied = at(grid);
    frame.center = Point(0.5, -0.5, 0);
    frame.obstacles.clear();
    frame.ground = {{3.025, 0.025, -0.3}};
    ++frame.stamp;
    ASSERT_TRUE(grid.update(frame, 0.05));
    EXPECT_EQ(at(grid), occupied);
    const auto msg = grid_map::GridMapRosConverter::toMessage(grid.snapshot()->map);
    grid_map::GridMap restored;
    ASSERT_TRUE(grid_map::GridMapRosConverter::fromMessage(*msg, restored));
    EXPECT_NEAR(restored.atPosition("surface_z", target), -0.22, 1e-6);
    nav_msgs::msg::OccupancyGrid image;
    grid_map::GridMapRosConverter::toOccupancyGrid(grid.snapshot()->map, "occupancy", 0, 1, image);
    EXPECT_NEAR(image.info.origin.position.x, -1.5, 1e-6);
    EXPECT_NEAR(image.info.origin.position.y, -2.5, 1e-6);
    EXPECT_NEAR(image.data.at(50 * 80 + 50), 82, 1);
    frame.ground = {{1.125, 0.025, -0.3}};
    ++frame.stamp;
    ASSERT_TRUE(grid.update(frame, 0.05));
    EXPECT_LT(at(grid), 0.5);
    EXPECT_TRUE(std::isnan(at(grid, "surface_z")));
    EXPECT_TRUE(std::isnan(grid.snapshot()->map.atPosition("elevation", target)));
    EXPECT_EQ(grid.snapshot()->map.atPosition("obstacle_height", target), 0);
    frame.center.x() = -1.5;
    frame.origin.x() = -1.5;
    frame.ground.clear();
    ASSERT_TRUE(grid.update(frame, 0.05));
    frame.center.x() = 0;
    frame.origin = origin;
    ASSERT_TRUE(grid.update(frame, 0.05));
    EXPECT_TRUE(std::isnan(at(grid)));
    EXPECT_TRUE(grid.snapshot()->map.get("surface_z").array().isNaN().all());
    ASSERT_TRUE(grid.update(hit(5), 0.05));
    EXPECT_NEAR(at(grid), occupied, 1e-6);
}

TEST(Occupancy, MeasuredSurface) {
    Occupancy grid(local, true);
    auto frame = hit(1);
    frame.ground = {{1.025, 0.025, -0.29}, {1.025, 0.025, -0.27}};
    frame.obstacles.emplace_back(1.025, 0.025, -0.1);
    ASSERT_TRUE(grid.update(frame, 0.05));
    const auto view = grid.snapshot();
    EXPECT_NEAR(view->map.atPosition("elevation", target), -0.28, 1e-6);
    EXPECT_NEAR(view->map.atPosition("obstacle_height", target), 0.18, 1e-6);
    EXPECT_NEAR(view->map.atPosition("surface_z", target), -0.1, 1e-6);

    frame.stamp++;
    frame.ground.clear();
    frame.floor = -0.31;
    frame.obstacles = {{1.025, 0.025, -0.15}};
    ASSERT_TRUE(grid.update(frame, 0.05));
    EXPECT_NEAR(grid.snapshot()->map.atPosition("elevation", target), -0.28, 1e-6);
    EXPECT_NEAR(grid.snapshot()->map.atPosition("obstacle_height", target), 0.13, 1e-6);
    EXPECT_NEAR(at(grid, "surface_z"), -0.15, 1e-6);
    frame.obstacles.clear();
    frame.ground = {{1.025, 0.025, -0.32}};
    for (int i = 0; i < 2; ++i) {
        frame.stamp++;
        ASSERT_TRUE(grid.update(frame, 0.05));
    }
    EXPECT_NEAR(at(grid, "surface_z"), -0.32, 1e-6);
    EXPECT_EQ(grid.snapshot()->map.atPosition("obstacle_height", target), 0);
    grid.reset();
    EXPECT_TRUE(std::isnan(at(grid, "surface_z")));
}

TEST(Occupancy, ConfirmationAndMemory) {
    Occupancy near(local, true), far(global, false);
    for (int i = 1; i <= 3; ++i) {
        ASSERT_TRUE(near.update(hit(i), 0.05));
        ASSERT_TRUE(far.update(hit(i), 0.05));
        EXPECT_GT(at(near), 0.5);
        EXPECT_EQ(std::isnan(at(far)), i < 3);
        EXPECT_EQ(std::isnan(at(far, "surface_z")), i < 3);
    }
    auto frame = hit(5000000000LL);
    frame.obstacles.clear();
    frame.ground = {{-1, -1, -0.3}};
    ASSERT_TRUE(near.update(frame, 0.05));
    ASSERT_TRUE(far.update(frame, 0.05));
    EXPECT_TRUE(std::isnan(at(near)));
    EXPECT_TRUE(std::isnan(at(near, "surface_z")));
    EXPECT_NEAR(at(far, "surface_z"), -0.22, 1e-6);
    EXPECT_TRUE(std::isnan(near.snapshot()->map.atPosition("elevation", target)));
    EXPECT_TRUE(std::isnan(near.snapshot()->map.atPosition("obstacle_height", target)));
    EXPECT_NEAR(far.snapshot()->map.atPosition("obstacle_height", target), 0.08, 1e-6);
    EXPECT_GT(at(far), 0.5);
    frame.ground = {{1.025, 0.025, -0.3}};
    ASSERT_TRUE(far.update(frame, 0.05));
    EXPECT_GT(at(far), 0.5);
    ++frame.stamp;
    ASSERT_TRUE(far.update(frame, 0.05));
    EXPECT_LT(at(far), 0.5);
    EXPECT_NEAR(at(far, "surface_z"), -0.3, 1e-6);
}

TEST(WorldModel, PauseCorrectionAndReset) {
    WorldModel model(sensor, local, global);
    auto points = floorPoints();
    points.push_back(hit(1).obstacles.front());
    const Transform pose = Transform::Identity();
    ASSERT_TRUE(model.align(pose));
    for (int i = 1; i <= 3; ++i) ASSERT_TRUE(model.update(i, pose, points));
    model.pause();
    EXPECT_FALSE(model.local().valid());
    EXPECT_TRUE(std::isnan(at(model.local())));
    EXPECT_FALSE(model.global().valid());
    EXPECT_NEAR(at(model.global(), "surface_z"), -0.22, 1e-6);
    EXPECT_GT(at(model.global()), 0.5);
    ASSERT_TRUE(model.align(pose));
    ASSERT_TRUE(model.update(4, pose, floorPoints()));
    EXPECT_GT(at(model.global()), 0.5);
    model.pause();
    Transform jump = pose;
    jump.translation().x() = 0.15;
    EXPECT_FALSE(model.align(jump));
    EXPECT_TRUE(std::isnan(at(model.global())));
    EXPECT_FALSE(model.global().valid());
    EXPECT_TRUE(std::isnan(at(model.global(), "surface_z")));
}
}  // namespace
}  // namespace world_model

#pragma once

#include "optimizer.hpp"

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>

namespace navigation {
using Grid = nav_msgs::msg::OccupancyGrid;
using Path = nav_msgs::msg::Path;
using Point = geometry_msgs::msg::Point;

struct Confirmation {
    int free_goal = 0, better_path = 0;
    int recovery_left = 0;
};

struct Result {
    Grid cost;
    Path path, raw;
    Curve curve;
    bool fallback = false;
    bool adjusted = false;
    Confirmation confirmed;
    std::string status, reason;
};

struct MapOptions {
    double radius, margin, body;
    int threshold, max_hole;
    double switch_gain = 0.1;
    double deviation_cost = 0.2;
    int switch_frames = 3;
    bool recovery = false;
    bool allow_start_overlap = false;
    int release_frames = 3;
    double collision_radius = 0.05, search_radius = 0.8, angle_step = 5, goal_tolerance = 0.3;
    OptimizerOptions optimizer;
};

Result plan(const Grid &grid, Point start, const Point *goal, MapOptions options, bool debug,
            const Path &previous = Path{}, Confirmation confirmed = {}, Curve cached = {});
}  // namespace navigation

#pragma once

#include <Eigen/Geometry>
#include <cstdint>
#include <optional>
#include <vector>

namespace world_model {

using Point = Eigen::Vector3d;
using Points = std::vector<Point>;
using Transform = Eigen::Isometry3d;

struct Observation {
    int64_t stamp;
    Point origin, center;
    double floor;
    Points ground, obstacles;
};

struct Sensor {
    double range, min_height, max_height, floor_timeout;
    Point lidar_origin, body_min, body_max;
    Transform base_from_imu;
};

class ObservationFilter {
public:
    explicit ObservationFilter(Sensor sensor);
    void reset() { floor_.reset(); }
    std::optional<Observation> process(int64_t stamp, const Transform &pose, Points points);

private:
    bool estimateFloor(int64_t stamp, const Point &origin, const Points &points);
    Sensor sensor_;
    std::optional<double> floor_;
    int64_t floor_stamp_ = 0;
};

}  // namespace world_model

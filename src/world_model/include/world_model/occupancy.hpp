#pragma once

#include "world_model/observation.hpp"
#include <grid_map_core/GridMap.hpp>
#include <memory>

namespace world_model {

struct MapConfig {
    double size, resolution, timeout;
    int64_t min_hits;
};

struct Snapshot {
    grid_map::GridMap map;
    uint64_t version;
    bool valid;
};

class Occupancy {
public:
    Occupancy(MapConfig config, bool rolling);
    void reset();
    void freeze();
    bool valid() const { return valid_; }
    bool update(const Observation &frame, double min_height);
    std::shared_ptr<const Snapshot> snapshot() const;

private:
    struct Cell {
        int64_t seen = 0;
        int64_t hits = 0;
        float odds = 0, height = 0, hit = 0;
        float ground_sum = 0;
        uint32_t ground_count = 0;
        bool clear = false, estimated_ground = false;
    };
    void move(const grid_map::Position &center);
    void fuse(int64_t stamp, float floor);

    MapConfig config_;
    bool rolling_;
    grid_map::GridMap map_{{"occupancy", "elevation", "obstacle_height", "surface_z"}};
    std::vector<Cell> cells_;
    uint64_t version_ = 0;
    bool valid_ = false;
};

}  // namespace world_model

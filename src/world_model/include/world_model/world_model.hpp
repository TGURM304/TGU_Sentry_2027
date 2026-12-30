#pragma once

#include "world_model/occupancy.hpp"

namespace world_model {

class WorldModel {
public:
    WorldModel(Sensor sensor, MapConfig local, MapConfig global);
    bool align(const Transform &correction);
    std::optional<Observation> update(int64_t stamp, const Transform &pose, Points points);
    void pause();
    void reset();

    const Occupancy &local() const { return local_; }
    const Occupancy &global() const { return global_; }

private:
    ObservationFilter filter_;
    Occupancy local_, global_;
    double min_height_, resolution_, radius_;
    std::optional<Transform> anchor_;
};

}  // namespace world_model

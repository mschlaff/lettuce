#pragma once
// Waypoint navigator: turns a list of 3D waypoints into autopilot targets.

#include <cstddef>
#include <utility>
#include <vector>

#include "lettuce/autopilot.hpp"
#include "lettuce/math.hpp"

namespace lettuce {

struct Waypoint {
    Vec3 pos;                 // ENU, z = altitude
    double airspeed = 30.0;   // m/s on the leg toward this waypoint
};

class Navigator {
public:
    Navigator(std::vector<Waypoint> wps, double acceptanceRadius = 60.0)
        : wps_(std::move(wps)), acceptRadius_(acceptanceRadius) {}

    // Returns the targets for the current leg and advances to the next
    // waypoint once within the acceptance radius (horizontal distance).
    AutopilotTargets update(const AircraftState& s);

    bool done() const { return index_ >= wps_.size(); }
    std::size_t currentIndex() const { return index_; }
    std::size_t reachedCount() const { return index_; }
    const std::vector<Waypoint>& waypoints() const { return wps_; }

private:
    std::vector<Waypoint> wps_;
    double acceptRadius_;
    std::size_t index_ = 0;
    AutopilotTargets last_{};
};

}  // namespace lettuce

#include "lettuce/navigator.hpp"

#include <cmath>

namespace lettuce {

AutopilotTargets Navigator::update(const AircraftState& s) {
    // Advance past any waypoints we're already within range of.
    while (index_ < wps_.size()) {
        const Vec3 toWp = wps_[index_].pos - s.pos;
        if (toWp.normXY() > acceptRadius_) break;
        ++index_;
    }
    if (done()) {
        return last_;  // hold the last heading/altitude/speed after the mission
    }

    const Waypoint& wp = wps_[index_];
    const Vec3 toWp = wp.pos - s.pos;

    AutopilotTargets t;
    t.heading = std::atan2(toWp.x, toWp.y);  // compass heading: atan2(East, North)
    t.altitude = wp.pos.z;
    t.airspeed = wp.airspeed;
    last_ = t;
    return t;
}

}  // namespace lettuce

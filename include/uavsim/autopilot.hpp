#pragma once
// Cascaded autopilot: heading -> bank, altitude -> flight path angle,
// airspeed -> throttle. Runs at its own rate, independent of physics.

#include "uavsim/aircraft.hpp"
#include "uavsim/pid.hpp"

namespace uavsim {

struct AutopilotTargets {
    double heading = 0.0;    // rad
    double altitude = 100.0; // m
    double airspeed = 30.0;  // m/s
};

struct AutopilotGains {
    PidGains heading{1.2, 0.0, 0.0, -deg2rad(35.0), deg2rad(35.0)};
    PidGains altitude{0.012, 0.001, 0.0, -deg2rad(15.0), deg2rad(15.0)};
    PidGains airspeed{0.08, 0.04, 0.0, 0.0, 1.0};
};

class Autopilot {
public:
    explicit Autopilot(const AutopilotGains& g = {})
        : headingPid_(g.heading), altitudePid_(g.altitude), airspeedPid_(g.airspeed) {}

    ControlInputs update(const AircraftState& s, const AutopilotTargets& t, double dt);
    void reset();

private:
    Pid headingPid_;
    Pid altitudePid_;
    Pid airspeedPid_;
};

}  // namespace uavsim

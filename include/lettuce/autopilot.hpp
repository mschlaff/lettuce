#pragma once
// Cascaded autopilot: course (or heading) -> bank, altitude -> flight path
// angle, airspeed -> throttle. Runs on the navigation estimate, at its own
// rate, independent of physics. With the engine out it switches to a glide:
// throttle off, and the flight path angle holds the best glide speed.

#include "lettuce/aircraft.hpp"
#include "lettuce/nav_state.hpp"
#include "lettuce/pid.hpp"

namespace lettuce {

struct AutopilotTargets {
    double heading = 0.0;    // rad: course over the ground if useCourse, else heading
    double altitude = 100.0; // m
    double airspeed = 30.0;  // m/s
    bool useCourse = false;  // steer the ground track (handles wind) instead of the nose
    bool glide = false;      // engine out: hold airspeed with pitch, ignore altitude
};

struct AutopilotGains {
    PidGains heading{1.2, 0.0, 0.0, -deg2rad(35.0), deg2rad(35.0)};
    PidGains altitude{0.012, 0.001, 0.0, -deg2rad(15.0), deg2rad(15.0)};
    PidGains airspeed{0.08, 0.04, 0.0, 0.0, 1.0};

    // Add the throttle the model says is needed to hold the target airspeed
    // (drag plus the gravity component along the flight path), so the
    // airspeed loop doesn't have to wait for an error to build up in a climb.
    bool throttleFeedForward = true;
};

class Autopilot {
public:
    explicit Autopilot(const AutopilotGains& g = {})
        : headingPid_(g.heading), altitudePid_(g.altitude), airspeedPid_(g.airspeed),
          feedForward_(g.throttleFeedForward), maxGamma_(g.altitude.outMax) {}

    // Gives the autopilot the aircraft's mass, thrust and drag for the
    // throttle feed-forward and the glide angle. Without a model, both are skipped.
    void setModel(const AircraftParams& p) { model_ = p; hasModel_ = true; }

    // Throttle needed for steady flight at `airspeed` on flight path `gamma`.
    static double trimThrottle(const AircraftParams& p, double airspeed, double gamma);

    // Steady engine-out glide angle (negative) at `airspeed`: drag balances
    // the gravity component along the flight path.
    static double glideAngle(const AircraftParams& p, double airspeed);

    ControlInputs update(const NavState& nav, const AutopilotTargets& t, double dt);
    void reset();

private:
    Pid headingPid_;
    Pid altitudePid_;
    Pid airspeedPid_;
    bool feedForward_ = true;
    double maxGamma_;
    AircraftParams model_;
    bool hasModel_ = false;
};

}  // namespace lettuce

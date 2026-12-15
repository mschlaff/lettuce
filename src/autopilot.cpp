#include "lettuce/autopilot.hpp"

#include <algorithm>
#include <cmath>

namespace lettuce {

double Autopilot::trimThrottle(const AircraftParams& p, double airspeed, double gamma) {
    const double v = std::max(airspeed, p.minAirspeed);
    const double required = p.dragCoeff * v * v + p.massKg * kGravity * std::sin(gamma);
    return clamp(required / p.maxThrustN, 0.0, 1.0);
}

ControlInputs Autopilot::update(const AircraftState& s, const AutopilotTargets& t, double dt) {
    ControlInputs u;

    // Lateral: heading error (shortest way around) -> bank command.
    const double headingErr = wrapPi(t.heading - s.heading);
    u.bankCmd = headingPid_.update(headingErr, s.heading, dt);

    // Longitudinal: altitude error -> flight path angle command.
    const double altErr = t.altitude - s.pos.z;
    u.gammaCmd = altitudePid_.update(altErr, s.pos.z, dt);

    // Speed: feed-forward trim throttle for the target speed on the current
    // flight path, plus PID on the airspeed error for whatever the model misses.
    const double ff = (feedForward_ && hasModel_) ? trimThrottle(model_, t.airspeed, s.gamma) : 0.0;
    const double speedErr = t.airspeed - s.airspeed;
    u.throttle = airspeedPid_.update(speedErr, s.airspeed, dt, ff);

    return u;
}

void Autopilot::reset() {
    headingPid_.reset();
    altitudePid_.reset();
    airspeedPid_.reset();
}

}  // namespace lettuce

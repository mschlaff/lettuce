#include "uavsim/autopilot.hpp"

namespace uavsim {

ControlInputs Autopilot::update(const AircraftState& s, const AutopilotTargets& t, double dt) {
    ControlInputs u;

    // Lateral: heading error (shortest way around) -> bank command.
    const double headingErr = wrapPi(t.heading - s.heading);
    u.bankCmd = headingPid_.update(headingErr, s.heading, dt);

    // Longitudinal: altitude error -> flight path angle command.
    const double altErr = t.altitude - s.pos.z;
    u.gammaCmd = altitudePid_.update(altErr, s.pos.z, dt);

    // Speed: airspeed error -> throttle.
    const double speedErr = t.airspeed - s.airspeed;
    u.throttle = airspeedPid_.update(speedErr, s.airspeed, dt);

    return u;
}

void Autopilot::reset() {
    headingPid_.reset();
    altitudePid_.reset();
    airspeedPid_.reset();
}

}  // namespace uavsim

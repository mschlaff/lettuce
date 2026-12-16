#include "lettuce/autopilot.hpp"

#include <algorithm>
#include <cmath>

namespace lettuce {

namespace {
constexpr double kGlideSpeedGain = 0.03;  // rad of flight path angle per m/s of airspeed error
}

double Autopilot::trimThrottle(const AircraftParams& p, double airspeed, double gamma) {
    const double v = std::max(airspeed, p.minAirspeed);
    const double required = dragForce(p, v, 0.0, gamma) + p.massKg * kGravity * std::sin(gamma);
    return clamp(required / p.maxThrustN, 0.0, 1.0);
}

double Autopilot::glideAngle(const AircraftParams& p, double airspeed) {
    const double v = std::max(airspeed, p.minAirspeed);
    return std::asin(clamp(-dragForce(p, v, 0.0, 0.0) / (p.massKg * kGravity), -1.0, 1.0));
}

ControlInputs Autopilot::update(const NavState& nav, const AutopilotTargets& t, double dt) {
    ControlInputs u;

    // Lateral: course (or heading) error, the short way around -> bank command.
    const double measured = t.useCourse ? nav.course() : nav.heading;
    u.bankCmd = headingPid_.update(wrapPi(t.heading - measured), measured, dt);

    if (t.glide) {
        // No thrust: trade height for speed. Too fast -> pitch up, too slow -> pitch down.
        u.throttle = 0.0;
        const double ff = hasModel_ ? glideAngle(model_, t.airspeed) : 0.0;
        u.gammaCmd = clamp(ff + kGlideSpeedGain * (nav.airspeed - t.airspeed), -maxGamma_, maxGamma_);
        return u;
    }

    // Longitudinal: altitude error -> flight path angle command.
    const double altErr = t.altitude - nav.pos.z;
    u.gammaCmd = altitudePid_.update(altErr, nav.pos.z, dt);

    // Speed: feed-forward trim throttle for the target speed on the current
    // flight path, plus PID on the airspeed error for whatever the model misses.
    const double ff = (feedForward_ && hasModel_) ? trimThrottle(model_, t.airspeed, nav.gamma) : 0.0;
    const double speedErr = t.airspeed - nav.airspeed;
    u.throttle = airspeedPid_.update(speedErr, nav.airspeed, dt, ff);

    return u;
}

void Autopilot::reset() {
    headingPid_.reset();
    altitudePid_.reset();
    airspeedPid_.reset();
}

}  // namespace lettuce

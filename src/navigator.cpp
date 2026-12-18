#include "lettuce/navigator.hpp"

#include <algorithm>
#include <cmath>

namespace lettuce {

const char* modeName(FlightMode m) {
    switch (m) {
        case FlightMode::Mission: return "Mission";
        case FlightMode::Hold: return "Hold";
        case FlightMode::ReturnToLaunch: return "RTL";
        case FlightMode::Glide: return "Glide";
    }
    return "?";
}

const char* outcomeName(Outcome o) {
    switch (o) {
        case Outcome::Running: return "running";
        case Outcome::Complete: return "complete";
        case Outcome::ReturnedToLaunch: return "rtl";
        case Outcome::ForcedLanding: return "forcedLanding";
        case Outcome::Crashed: return "crashed";
        case Outcome::TimeLimit: return "timeLimit";
    }
    return "?";
}

namespace guidance {

namespace {
constexpr double kOrbitGain = 3.0;  // dimensionless, how sharply to converge onto the circle
}

double crossTrack(const Vec3& a, const Vec3& b, const Vec3& p) {
    const double chi = std::atan2(b.x - a.x, b.y - a.y);
    return (p.x - a.x) * std::cos(chi) - (p.y - a.y) * std::sin(chi);
}

double distanceToRoute(const Vec3& home, const std::vector<Waypoint>& wps, const Vec3& p) {
    double best = std::hypot(p.x - home.x, p.y - home.y);
    Vec3 a = home;
    for (const Waypoint& w : wps) {
        const Vec3& b = w.pos;
        const double dx = b.x - a.x, dy = b.y - a.y;
        const double len2 = dx * dx + dy * dy;
        double u = len2 > 0.0 ? ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2 : 0.0;
        u = clamp(u, 0.0, 1.0);
        best = std::min(best, std::hypot(p.x - (a.x + u * dx), p.y - (a.y + u * dy)));
        a = b;
    }
    return best;
}

double followLine(const Vec3& a, const Vec3& b, const Vec3& p, double gain, double approach) {
    if (std::hypot(b.x - a.x, b.y - a.y) < 1.0) {
        return std::atan2(b.x - p.x, b.y - p.y);  // degenerate leg: just head for it
    }
    const double chiLine = std::atan2(b.x - a.x, b.y - a.y);
    const double ey = crossTrack(a, b, p);
    // Right of the line (ey > 0) -> turn left, and vice versa.
    return wrapPi(chiLine - approach * (2.0 / kPi) * std::atan(gain * ey));
}

double followOrbit(const Vec3& center, double radius, const Vec3& p) {
    const double d = std::hypot(p.x - center.x, p.y - center.y);
    const double phi = std::atan2(p.x - center.x, p.y - center.y);  // bearing from the center
    // Tangent for clockwise motion is phi + 90 deg; outside the circle, turn in.
    return wrapPi(phi + kPi / 2.0 + std::atan(kOrbitGain * (d - radius) / radius));
}

}  // namespace guidance

void Navigator::setMode(FlightMode m, double t, const char* kind, const char* text,
                        std::vector<SimEvent>& events) {
    mode_ = m;
    events.push_back({t, kind, text});
}

bool Navigator::passedWaypoint(const Vec3& p, double groundSpeed) const {
    const Vec3& a = legStart_;
    const Vec3& b = wps_[index_].pos;
    const double inLen = std::hypot(b.x - a.x, b.y - a.y);
    if (inLen < 1.0) return false;
    const double qE = (b.x - a.x) / inLen;
    const double qN = (b.y - a.y) / inLen;

    // Turn anticipation: switch R tan(dChi/2) before the waypoint, using
    // 80% of the bank limit so there's margin left to correct.
    double lead = 0.0;
    if (index_ + 1 < wps_.size()) {
        const Vec3& c = wps_[index_ + 1].pos;
        const double outLen = std::hypot(c.x - b.x, c.y - b.y);
        if (outLen >= 1.0) {
            const double turn = std::abs(wrapPi(std::atan2(c.x - b.x, c.y - b.y) - std::atan2(qE, qN)));
            const double radius = groundSpeed * groundSpeed / (kGravity * std::tan(0.8 * g_.maxBankRad));
            lead = std::min(radius * std::tan(std::min(turn, deg2rad(120.0)) / 2.0), 0.5 * inLen);
        }
    }
    // Half-plane through the switch point, facing along the incoming leg.
    return (p.x - (b.x - lead * qE)) * qE + (p.y - (b.y - lead * qN)) * qN >= 0.0;
}

AutopilotTargets Navigator::update(const NavState& nav, const Health& h, double t,
                                   std::vector<SimEvent>& events) {
    const Vec3& p = nav.pos;

    // --- failsafes -------------------------------------------------------
    if (!h.engineOk && mode_ != FlightMode::Glide) {
        setMode(FlightMode::Glide, t, "failsafe",
                h.outOfEnergy ? "Out of energy: gliding toward home" : "Engine failure: gliding toward home", events);
    } else if (h.engineOk && mode_ == FlightMode::Glide) {
        rtlStart_ = p;
        setMode(FlightMode::ReturnToLaunch, t, "recovered", "Engine restored: returning to launch", events);
    } else if (mode_ == FlightMode::Mission || mode_ == FlightMode::Hold) {
        // Energy: enough left to get home (into the estimated wind) with a margin and a reserve?
        const double toHome = std::hypot(home_.x - p.x, home_.y - p.y);
        const double groundSpeed = std::max(10.0, nav.airspeed - std::hypot(nav.windE, nav.windN));
        if (h.energyLeftS < f_.energyMargin * toHome / groundSpeed + f_.energyReserveS) {
            rtlStart_ = p;
            setMode(FlightMode::ReturnToLaunch, t, "failsafe", "Low energy: returning to launch", events);
        } else if (h.linkAge >= f_.linkRtlAfter) {
            rtlStart_ = p;
            setMode(FlightMode::ReturnToLaunch, t, "failsafe", "Lost link: returning to launch", events);
        } else if (h.gpsAge >= f_.gpsRtlAfter) {
            rtlStart_ = p;
            setMode(FlightMode::ReturnToLaunch, t, "failsafe",
                    "No GPS for too long: returning to launch on dead reckoning", events);
        } else if (mode_ == FlightMode::Mission && h.gpsAge >= f_.gpsHoldAfter) {
            // Centre the clockwise orbit to the right of the current course,
            // so the aircraft is already on the circle and just keeps turning.
            const double chi = nav.course();
            holdCenter_ = {p.x + g_.loiterRadius * std::cos(chi), p.y - g_.loiterRadius * std::sin(chi), p.z};
            setMode(FlightMode::Hold, t, "failsafe", "GPS lost: holding position", events);
        } else if (mode_ == FlightMode::Hold && h.gpsAge < f_.gpsHoldAfter) {
            legStart_ = p;  // rejoin: fly direct to the current waypoint from here
            setMode(FlightMode::Mission, t, "recovered", "GPS restored: resuming mission", events);
        }
    }

    AutopilotTargets tg = last_;
    tg.glide = false;

    switch (mode_) {
        case FlightMode::Mission: {
            if (orbiting_) {
                tg.heading = guidance::followOrbit(orbitCenter_, g_.loiterRadius, p);
                tg.useCourse = true;
                tg.altitude = orbitCenter_.z;
                tg.airspeed = orbitSpeed_;
                break;
            }
            // Advance past any waypoints already reached.
            while (index_ < wps_.size()) {
                const Vec3& b = wps_[index_].pos;
                const bool inRadius = std::hypot(b.x - p.x, b.y - p.y) <= g_.acceptanceRadius;
                if (!inRadius && !(g_.pathFollowing && passedWaypoint(p, std::hypot(nav.velE, nav.velN)))) break;
                legStart_ = b;
                ++index_;
                const std::string& label = wps_[index_ - 1].label;
                events.push_back({t, "waypoint", "Reached " + (label.empty() ? "WP" + std::to_string(index_) : label)});
            }
            if (index_ >= wps_.size() && standBy_ && !wps_.empty()) {
                if (!standingBy_) events.push_back({t, "team", "Standing by: circling until the team is done"});
                standingBy_ = true;
                tg.heading = guidance::followOrbit(wps_.back().pos, g_.loiterRadius, p);
                tg.useCourse = true;
                tg.altitude = standByAlt_;
                tg.airspeed = wps_.back().airspeed;
                break;
            }
            standingBy_ = false;
            if (index_ >= wps_.size()) {
                outcome_ = Outcome::Complete;
                events.push_back({t, "complete", "Mission complete"});
                return last_;
            }
            const Waypoint& wp = wps_[index_];
            if (g_.pathFollowing) {
                tg.heading = guidance::followLine(legStart_, wp.pos, p, g_.pathGain, g_.approachRad);
                tg.useCourse = true;
            } else {
                tg.heading = std::atan2(wp.pos.x - p.x, wp.pos.y - p.y);
                tg.useCourse = false;
            }
            tg.altitude = wp.pos.z;
            tg.airspeed = wp.airspeed;
            break;
        }
        case FlightMode::Hold:
            tg.heading = guidance::followOrbit(holdCenter_, g_.loiterRadius, p);
            tg.useCourse = true;
            break;  // altitude and airspeed stay at their last targets
        case FlightMode::ReturnToLaunch: {
            // Home counts as reached inside the acceptance radius, or once past
            // it along the return line (an RTL that starts close to home can't
            // turn tightly enough to pass within the radius).
            const double lx = home_.x - rtlStart_.x, ly = home_.y - rtlStart_.y;
            const bool passed = lx * (p.x - home_.x) + ly * (p.y - home_.y) >= 0.0;
            if (std::hypot(home_.x - p.x, home_.y - p.y) <= g_.acceptanceRadius || passed) {
                outcome_ = Outcome::ReturnedToLaunch;
                events.push_back({t, "end", "Returned to launch"});
                return last_;
            }
            tg.heading = guidance::followLine(rtlStart_, home_, p, g_.pathGain, g_.approachRad);
            tg.useCourse = true;
            tg.altitude = f_.rtlAltitude;
            break;
        }
        case FlightMode::Glide: {
            const double toHome = std::hypot(home_.x - p.x, home_.y - p.y);
            tg.heading = toHome > 1.5 * g_.loiterRadius
                             ? std::atan2(home_.x - p.x, home_.y - p.y)
                             : guidance::followOrbit(home_, g_.loiterRadius, p);
            tg.useCourse = true;
            tg.airspeed = f_.glideSpeed;
            tg.glide = true;
            break;
        }
    }

    last_ = tg;
    return tg;
}

}  // namespace lettuce

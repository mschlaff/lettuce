#pragma once
// Navigator: guidance plus the mission state machine.
//
// Guidance (Beard & McLain, "Small Unmanned Aircraft", ch. 10):
//   - Straight-line following with a vector field: the commanded course
//     points along the leg, bent toward the line by up to `approach` the
//     farther off it the aircraft is. Commanding course over the ground
//     (not heading) means a crosswind can't push the aircraft off the line.
//   - Turn anticipation: the turn onto the next leg starts early, at
//     R tan(dChi / 2) before the waypoint (R = turn radius at the current
//     ground speed, dChi = turn angle), so the aircraft rolls straight onto
//     the next line instead of overshooting the corner by a turn radius.
//   - Waypoint switching by acceptance radius, or by crossing that
//     half-plane, so an overshoot never turns into circling back for a
//     missed point.
//   - Clockwise orbit following for holding and loitering.
//
// Mission state machine and failsafes:
//
//   MISSION --GPS lost > gpsHoldAfter--> HOLD (orbit the estimated position)
//   HOLD    --GPS back--> MISSION
//   MISSION/HOLD --GPS lost > gpsRtlAfter, or link lost > linkRtlAfter--> RTL
//   any     --engine failure--> GLIDE (toward home, then orbit it)
//   GLIDE   --engine back--> RTL
//
// RTL is latched: once it starts, the aircraft goes home, like a real
// lost-link procedure that an operator would have to re-task.

#include <cstddef>
#include <string>
#include <utility>
#include <vector>

#include "lettuce/autopilot.hpp"
#include "lettuce/math.hpp"
#include "lettuce/nav_state.hpp"

namespace lettuce {

struct Waypoint {
    Waypoint() = default;
    Waypoint(const Vec3& p, double speed = 30.0, std::string name = {}, int taskId = -1)
        : pos(p), airspeed(speed), label(std::move(name)), task(taskId) {}

    Vec3 pos;                 // ENU, z = altitude
    double airspeed = 30.0;   // m/s on the leg toward this waypoint
    std::string label;        // event text name; empty: "WP<n>"
    int task = -1;            // team missions: which target this visits
    int vehicle = 0;          // team missions: aircraft (1-based) this target is assigned to; 0 = any
};

struct GuidanceConfig {
    bool pathFollowing = true;      // false: point straight at the next waypoint (heading control)
    double acceptanceRadius = 60.0; // m
    double pathGain = 0.015;        // 1/m, how sharply to converge onto the line
    double approachRad = deg2rad(60.0);  // course offset when far from the line
    double loiterRadius = 200.0;    // m, for holding and loitering
    double maxBankRad = deg2rad(35.0);  // aircraft limit, for the turn radius
};

struct FailsafeConfig {
    double gpsHoldAfter = 3.0;   // s without GPS before holding position
    double gpsRtlAfter = 30.0;   // s without GPS before returning home on dead reckoning
    double linkRtlAfter = 10.0;  // s without the command link before returning home
    double rtlAltitude = 120.0;  // m
    double glideSpeed = 24.0;    // m/s, engine-out glide speed (best glide, with a stall margin)
    double energyReserveS = 300.0;  // s of cruise to have left on arrival home
    double energyMargin = 1.3;      // on the estimated time to get home
};

enum class FlightMode { Mission = 0, Hold = 1, ReturnToLaunch = 2, Glide = 3 };
const char* modeName(FlightMode m);

enum class Outcome { Running, Complete, ReturnedToLaunch, ForcedLanding, Crashed, TimeLimit };
const char* outcomeName(Outcome o);

// What the flight software knows about its own health.
struct Health {
    double gpsAge = 0.0;   // s since the GPS receiver last had a fix
    double linkAge = 0.0;  // s since the last command-link message
    bool engineOk = true;
    bool outOfEnergy = false;
    double energyLeftS = 1e18;  // s of cruise flight the remaining energy allows
};

struct SimEvent {
    double time = 0.0;
    std::string kind;   // start, waypoint, fault, recovered, failsafe, complete, end
    std::string text;
};

namespace guidance {

// Signed distance from the line a->b (horizontal), positive right of the path.
double crossTrack(const Vec3& a, const Vec3& b, const Vec3& p);

// Horizontal distance from p to the nearest point of the route
// home -> wp1 -> wp2 -> ... (how far off the planned path the aircraft is).
double distanceToRoute(const Vec3& home, const std::vector<Waypoint>& wps, const Vec3& p);

// Desired course (compass rad) to fly along the line a->b.
double followLine(const Vec3& a, const Vec3& b, const Vec3& p, double gain, double approach);

// Desired course to orbit `center` clockwise at `radius`.
double followOrbit(const Vec3& center, double radius, const Vec3& p);

}  // namespace guidance

class Navigator {
public:
    explicit Navigator(std::vector<Waypoint> wps, GuidanceConfig g = {}, FailsafeConfig f = {})
        : wps_(std::move(wps)), g_(g), f_(f) {}

    // Launch point: start of the first leg and the RTL destination.
    void setHome(const Vec3& home) { home_ = home; legStart_ = home; routeStart_ = home; }

    // Replaces the route (team re-planning). The first leg starts at `from`.
    void setRoute(std::vector<Waypoint> wps, const Vec3& from) {
        wps_ = std::move(wps);
        index_ = 0;
        legStart_ = from;
        routeStart_ = from;
    }

    // One control step. Appends any events (waypoints, mode changes) to `events`.
    AutopilotTargets update(const NavState& nav, const Health& h, double t,
                            std::vector<SimEvent>& events);

    bool done() const { return outcome_ != Outcome::Running; }
    Outcome outcome() const { return outcome_; }
    FlightMode mode() const { return mode_; }
    std::size_t currentIndex() const { return index_; }
    std::size_t reachedCount() const { return index_; }
    const std::vector<Waypoint>& waypoints() const { return wps_; }
    const Vec3& home() const { return home_; }
    const Vec3& legStart() const { return legStart_; }
    const Vec3& routeStart() const { return routeStart_; }

    // Team missions: at the end of the route, circle the last waypoint
    // instead of finishing, while teammates may still need help.
    // `altitude` is the holding altitude (team aircraft each get their own).
    void setStandBy(bool on, double altitude) {
        standBy_ = on;
        standByAlt_ = altitude;
    }
    bool standingBy() const { return standingBy_; }
    // Search missions: circle this point (at its altitude) instead of flying the route.
    void setOrbit(const Vec3& center, double speed) {
        orbiting_ = true;
        orbitCenter_ = center;
        orbitSpeed_ = speed;
    }
    void clearOrbit() { orbiting_ = false; }
    double loiterRadius() const { return g_.loiterRadius; }

private:
    void setMode(FlightMode m, double t, const char* kind, const char* text,
                 std::vector<SimEvent>& events);
    bool passedWaypoint(const Vec3& p, double groundSpeed) const;

    std::vector<Waypoint> wps_;
    GuidanceConfig g_;
    FailsafeConfig f_;
    Vec3 home_;
    Vec3 legStart_;
    Vec3 routeStart_;
    Vec3 holdCenter_;
    Vec3 rtlStart_;
    std::size_t index_ = 0;
    bool standBy_ = false;
    double standByAlt_ = 100.0;
    bool standingBy_ = false;
    bool orbiting_ = false;
    Vec3 orbitCenter_;
    double orbitSpeed_ = 30.0;
    FlightMode mode_ = FlightMode::Mission;
    Outcome outcome_ = Outcome::Running;
    AutopilotTargets last_{};
};

}  // namespace lettuce

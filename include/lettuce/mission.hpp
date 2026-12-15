#pragma once
// A mission file fully describes one simulation run: start state, wind,
// aircraft limits, autopilot gains, guidance, sensors, gusts, failsafes,
// scheduled faults, simulation settings and waypoints. Every section is
// optional except the waypoints.
// The same format is used by the C++ simulator (lettuce --mission) and by
// the browser mission planner, which keeps the two in sync.
//
// Format "lettuce/mission@1". Angles are in degrees and rates in Hz in
// the file; they are converted to radians and timesteps internally.

#include <cstdint>
#include <string>
#include <vector>

#include "lettuce/sim.hpp"

namespace lettuce {

// Where ENU (0, 0) is on Earth. Optional: the flight itself only uses
// meters, but with an origin, missions sit on a real map and waypoints can
// be given as latitude/longitude.
struct GeoOrigin {
    bool set = false;
    double lat = 0.0;   // degrees
    double lon = 0.0;   // degrees
    std::string name;   // optional place name, for display

    // Local tangent-plane (equirectangular) conversion around the origin.
    // Accurate to well under a meter over a few kilometers.
    Vec3 toEnu(double latDeg, double lonDeg, double alt) const;
    void toGeo(double east, double north, double& latDeg, double& lonDeg) const;
};

struct MissionSpec {
    std::string name = "Survey box";
    GeoOrigin origin;

    // Start state (ENU meters, compass heading in degrees, m/s).
    Vec3 startPos{0.0, 0.0, 100.0};
    double startHeadingDeg = 0.0;
    double startSpeed = 30.0;

    // Wind speed (m/s) and the compass direction it blows FROM (degrees),
    // the way weather reports give it.
    double windSpeed = 0.0;
    double windFromDeg = 0.0;

    AircraftParams aircraft;
    AutopilotGains autopilot;
    // What the autopilot believes the aircraft's mass, thrust and drag are,
    // for its feed-forward terms. Unset: it knows the true values. Monte
    // Carlo runs disperse the true aircraft but keep this nominal, which
    // tests robustness to model error.
    bool hasAssumedModel = false;
    double assumedMassKg = 12.0, assumedMaxThrustN = 60.0, assumedDragCoeff = 0.03;
    GuidanceConfig guidance;
    FailsafeConfig failsafe;
    SimConfig sim;   // includes sensors, environment (gusts) and faults

    std::vector<Waypoint> waypoints;

    // Wind as an ENU vector (the direction the air moves toward).
    Vec3 windVector() const;

    // The built-in survey box demo.
    static MissionSpec demo();
};

// Throws std::runtime_error with a readable message on bad input.
MissionSpec parseMission(const std::string& json);
std::string missionToJson(const MissionSpec& m, int indent = 2);

// Builds a ready-to-run simulation. Autopilot output limits come from the
// aircraft limits so the two can't disagree.
Simulation buildSimulation(const MissionSpec& m);

}  // namespace lettuce

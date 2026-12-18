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

// Team missions (see team.hpp): with two or more vehicles, the mission's
// waypoints become targets that the team shares out, and each vehicle
// launches from its own point and returns there when done.
struct TeamVehicle {
    std::string name;
    Vec3 start{0.0, 0.0, 100.0};
    double headingDeg = 0.0;
    double speed = 30.0;
};

struct CommsConfig {
    double rateHz = 2.0;      // broadcasts per second, per aircraft
    double range = 20000.0;   // m, beyond this nothing gets through
    double dropRate = 0.1;    // chance each message to each teammate is lost
    double lostAfter = 5.0;   // s of silence before a teammate counts as gone
};

struct SeparationConfig {
    bool enabled = true;
    double minDistance = 120.0;    // m, horizontal
    double verticalBuffer = 30.0;  // m, aircraft further apart than this vertically don't conflict
    double lookahead = 30.0;       // s
    double turnDeg = 45.0;         // course offset when giving way
};

struct TeamSpec {
    std::vector<TeamVehicle> vehicles;
    CommsConfig comms;
    SeparationConfig separation;
    double reallocateAfter = 2.0;  // s a target can go uncovered before it is re-auctioned
    bool active() const { return vehicles.size() >= 2; }
};

// Search and supply drop (see search.hpp). When on, the waypoints are the
// corners of the area to search, and the mission flies through the team
// layer even with one aircraft.
struct SearchSpec {
    bool enabled = false;
    std::string subject = "hiker";  // or "campsite"
    double altitude = 250.0;        // m, while searching
    double trees = 0.0;             // share of the ground under trees, 0-0.8
    int lookalikes = 0;             // rocks, stumps and tarps that look like the subject from afar
    double dropAltitude = 60.0;     // m, on the supply run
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
    double assumedMassKg = 12.25, assumedMaxThrustN = 28.0, assumedCd0 = 0.040;
    GuidanceConfig guidance;
    FailsafeConfig failsafe;
    SimConfig sim;   // includes sensors, environment (gusts) and faults

    std::vector<Waypoint> waypoints;   // in a team mission: the targets, in no particular order
    TeamSpec team;
    SearchSpec search;
    bool flownByTeam() const { return team.active() || search.enabled; }

    // Wind as an ENU vector (the direction the air moves toward).
    Vec3 windVector() const;

    // The built-in survey box demo.
    static MissionSpec demo();
    // A team of `n` aircraft (2-8) sharing eight survey targets.
    static MissionSpec teamDemo(int n = 3);
    // `n` aircraft (1-6) looking for a lost hiker in wind.
    static MissionSpec searchDemo(int n = 1);
};

// Throws std::runtime_error with a readable message on bad input.
MissionSpec parseMission(const std::string& json);
std::string missionToJson(const MissionSpec& m, int indent = 2);

// Builds a ready-to-run simulation. Autopilot output limits come from the
// aircraft limits so the two can't disagree.
Simulation buildSimulation(const MissionSpec& m);

}  // namespace lettuce

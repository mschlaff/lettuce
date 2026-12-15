#pragma once
// Monte Carlo testing: fly one mission many times with randomized
// conditions and check the results against pass/fail gates.
//
// Each run disperses the base mission:
//   wind speed and direction, gust strength, sensor noise seed, compass and
//   baro biases, the true aircraft's mass, drag and thrust (while the
//   autopilot keeps assuming the nominal aircraft), and, with some
//   probability, one fault (GPS loss, lost link or engine failure) at a
//   random time.
//
// Run i of seed s is always the same mission, whatever the number of runs,
// and it is an ordinary mission file: any run can be replayed exactly with
// `lettuce --mission`, or in the browser console. The browser engine
// mirrors the sampler, so the two produce identical runs.

#include <cstdint>
#include <ostream>
#include <string>
#include <vector>

#include "lettuce/mission.hpp"

namespace lettuce {

struct Dispersions {
    double maxWind = 10.0;          // m/s, uniform 0..max, uniform direction
    double maxGust = 2.0;           // m/s gust strength, uniform 0..max
    double headingBiasDeg = 5.0;    // compass bias, uniform +/-
    double baroBias = 8.0;          // m, uniform +/-
    double massSpread = 0.10;       // true mass = nominal * (1 +/- spread)
    double dragSpread = 0.15;
    double thrustSpread = 0.10;
    double faultProbability = 0.3;  // chance that a run gets one fault
};

// What was randomized for one run.
struct McRunInfo {
    int index = 0;
    std::uint32_t sensorSeed = 0;
    double windSpeed = 0.0, windFromDeg = 0.0, gustSigma = 0.0;
    double headingBiasDeg = 0.0, baroBias = 0.0;
    double massFactor = 1.0, dragFactor = 1.0, thrustFactor = 1.0;
    bool hasFault = false;
    Fault fault;
};

// Builds run `index` of `seed` from the base mission.
MissionSpec disperse(const MissionSpec& base, const Dispersions& d, std::uint32_t seed, int index,
                     McRunInfo* info = nullptr);

// Outcome labels used in reports. "glidedHome" splits engine-out landings
// near home from forced landings elsewhere.
const char* mcOutcome(const SimResult& r);

struct McRun {
    McRunInfo info;
    std::string outcome;
    double time = 0.0;
    double rmsCrossTrack = 0.0, maxCrossTrack = 0.0, maxEstError = 0.0, navCoverage = 1.0;
    std::size_t waypointsReached = 0;
};

// Pass/fail thresholds. Clean runs are runs without an injected fault.
struct McGates {
    double minCleanCompletion = 0.99;   // clean runs that complete the mission
    double minFaultedSafe = 0.99;       // faulted runs that end safely (no crash, no time-out)
    double maxRmsCrossTrackP95 = 30.0;  // m, clean runs
    double maxNavErrorP95 = 8.0;        // m, worst position error per clean run
    double minNavCoverage = 0.85;       // mean fraction of time inside the EKF's 95% ellipse
    double maxNavCoverage = 0.995;      // ...above this the filter is too cautious to be useful
};

struct McGateResult {
    std::string name;
    double value = 0.0;
    std::string limit;
    bool pass = false;
};

struct McConfig {
    int runs = 200;
    std::uint32_t seed = 1;
    Dispersions dispersions;
    McGates gates;
    int threads = 0;  // 0 = all cores
};

struct McStats { double p50 = 0.0, p95 = 0.0, max = 0.0; };

struct McReport {
    McConfig config;
    std::vector<McRun> runs;
    int cleanRuns = 0, faultedRuns = 0;
    double cleanCompletion = 0.0, faultedSafe = 0.0, meanNavCoverage = 1.0, minNavCoverage = 1.0;
    McStats rmsCrossTrack, maxCrossTrack, navError, flightTime;
    std::vector<McGateResult> gates;
    bool passed = false;
};

McReport runMonteCarlo(const MissionSpec& base, const McConfig& cfg);
void writeMcReport(std::ostream& out, const McReport& report, const MissionSpec& base);
void printMcSummary(std::ostream& out, const McReport& report, const MissionSpec& base);

}  // namespace lettuce

#pragma once
// Fixed-timestep simulation loop tying the model, sensors, estimator,
// navigator and autopilot together. Physics and flight software run at
// different rates, like real flight code. Deterministic: same inputs and
// seed always give the same output.
//
// Each control step:
//   faults -> gusts -> sensors -> EKF -> navigator (guidance, failsafes)
//   -> autopilot -> observer
// then the physics runs until the next control step.

#include <functional>
#include <ostream>
#include <string>
#include <vector>

#include "lettuce/aircraft.hpp"
#include "lettuce/autopilot.hpp"
#include "lettuce/navigator.hpp"
#include "lettuce/rng.hpp"
#include "lettuce/sensors.hpp"

namespace lettuce {

struct Fault {
    enum class Type { GpsLoss, LinkLoss, EngineOut };
    Type type = Type::GpsLoss;
    double start = 0.0;     // s
    double duration = 0.0;  // s; 0 = until the end of the flight
    bool activeAt(double t) const { return t >= start && (duration <= 0.0 || t < start + duration); }
};
const char* faultTypeName(Fault::Type t);

struct EnvironmentConfig {
    double gustSigma = 0.0;  // m/s, horizontal gust strength (vertical is half)
    double gustTau = 3.0;    // s, how long a gust lasts (first-order Gauss-Markov)
};

struct SimConfig {
    double physicsDt = 0.01;     // 100 Hz physics
    int controlDivider = 2;      // control runs every N physics steps (50 Hz)
    double maxTime = 600.0;      // s, safety stop
    Integrator integrator = Integrator::RK4;
    SensorConfig sensors;
    EnvironmentConfig environment;
    std::vector<Fault> faults;
};

// One control-rate snapshot, passed to an optional observer (used for
// replay recording, live visualization, or custom analysis).
struct Frame {
    double time = 0.0;
    AircraftState state;       // truth
    NavState nav;              // what the flight software believes
    Vec3 wind;                 // true wind, including gusts
    ControlInputs inputs;
    AutopilotTargets targets;
    std::size_t waypointIndex = 0;
    FlightMode mode = FlightMode::Mission;
    bool gpsOk = true;         // fault state (truth)
    bool linkOk = true;
    bool engineOk = true;
};

using FrameObserver = std::function<void(const Frame&)>;

struct SimResult {
    double time = 0.0;
    bool missionComplete = false;
    Outcome outcome = Outcome::Running;
    std::string outcomeText;
    std::size_t waypointsReached = 0;
    double minAltitude = 0.0;
    double maxBankDeg = 0.0;
    double maxEstError = 0.0;    // m, horizontal, estimate vs truth
    double maxCrossTrack = 0.0;  // m, true distance off the planned route while flying the mission
    double rmsCrossTrack = 0.0;  // m, RMS of the same
    // How often the true position was inside the EKF's own 95% ellipse
    // (sensors on only). A consistent filter scores about 0.95: much lower
    // means it is overconfident, much higher means it is too cautious.
    long navChecks = 0;
    long navInside = 0;
    double navCoverage() const { return navChecks ? static_cast<double>(navInside) / static_cast<double>(navChecks) : 1.0; }
    std::vector<SimEvent> events;
};

class Simulation {
public:
    Simulation(Aircraft aircraft, Autopilot autopilot, Navigator nav, SimConfig cfg = {})
        : ac_(std::move(aircraft)), ap_(std::move(autopilot)), nav_(std::move(nav)), cfg_(std::move(cfg)) {
        ap_.setModel(ac_.params());
    }

    // Runs until the flight ends (mission complete, returned home, ground
    // contact) or maxTime is reached. If `csv` is non-null, logs one row
    // per control step.
    SimResult run(std::ostream* csv = nullptr);

    // Overrides the aircraft model the autopilot uses for feed-forward
    // (by default, the true one).
    void setAutopilotModel(const AircraftParams& p) { ap_.setModel(p); }

    // Called once per control step (and once more when the flight ends).
    void setObserver(FrameObserver obs) { observer_ = std::move(obs); }

    const Aircraft& aircraft() const { return ac_; }
    const Navigator& navigator() const { return nav_; }

private:
    FrameObserver observer_;
    Aircraft ac_;
    Autopilot ap_;
    Navigator nav_;
    SimConfig cfg_;
};

}  // namespace lettuce

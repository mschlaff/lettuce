#pragma once
// Fixed-timestep simulation loop tying the model, autopilot and navigator
// together. Physics and control run at different rates, like real flight
// software. Deterministic: same inputs always give the same output.

#include <functional>
#include <ostream>

#include "lettuce/aircraft.hpp"
#include "lettuce/autopilot.hpp"
#include "lettuce/navigator.hpp"

namespace lettuce {

struct SimConfig {
    double physicsDt = 0.01;     // 100 Hz physics
    int controlDivider = 2;      // control runs every N physics steps (50 Hz)
    double maxTime = 600.0;      // s, safety stop
    Integrator integrator = Integrator::RK4;
};

// One control-rate snapshot, passed to an optional observer (used for
// replay recording, live visualization, or custom analysis).
struct Frame {
    double time = 0.0;
    AircraftState state;
    ControlInputs inputs;
    AutopilotTargets targets;
    std::size_t waypointIndex = 0;
};

using FrameObserver = std::function<void(const Frame&)>;

struct SimResult {
    double time = 0.0;
    bool missionComplete = false;
    std::size_t waypointsReached = 0;
    double minAltitude = 0.0;
    double maxBankDeg = 0.0;
};

class Simulation {
public:
    Simulation(Aircraft aircraft, Autopilot autopilot, Navigator nav, SimConfig cfg = {})
        : ac_(std::move(aircraft)), ap_(std::move(autopilot)), nav_(std::move(nav)), cfg_(cfg) {
        ap_.setModel(ac_.params());
    }

    // Runs until the mission completes or maxTime is reached.
    // If `csv` is non-null, logs one row per control step.
    SimResult run(std::ostream* csv = nullptr);

    // Called once per control step (and once more when the mission ends).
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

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
#include <memory>
#include <ostream>
#include <string>
#include <vector>

#include "lettuce/aircraft.hpp"
#include "lettuce/autopilot.hpp"
#include "lettuce/camera.hpp"
#include "lettuce/ekf.hpp"
#include "lettuce/navigator.hpp"
#include "lettuce/rng.hpp"
#include "lettuce/sensors.hpp"

namespace lettuce {

struct Fault {
    enum class Type { GpsLoss, LinkLoss, EngineOut };
    Type type = Type::GpsLoss;
    double start = 0.0;     // s
    double duration = 0.0;  // s; 0 = until the end of the flight
    int vehicle = 1;        // which aircraft, in a team mission (1-based); ignored when flying alone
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
    // Not a mission time limit (missions end when done or out of energy):
    // only a guard against a bug looping forever, far past any endurance.
    double maxTime = 86400.0;
    Integrator integrator = Integrator::RK4;
    SensorConfig sensors;
    EnvironmentConfig environment;
    CameraConfig camera;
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
    // Team missions only (see team.hpp).
    int target = -1;           // target being flown to, or -1
    bool avoiding = false;     // turning away from traffic
    unsigned heard = 0;        // bit j set: heard from aircraft j in the last second
    double energy = 1.0;       // fraction of the energy left
    // Camera. The gimbal moves every control step; the aim and the number
    // seen are held between camera frames.
    double camPan = 0.0;       // rad, true gimbal pan, clockwise from the nose
    double camTilt = 0.0;      // rad, true gimbal tilt below the horizon
    int camAim = -1;           // target the camera is aimed at, or -1 (looking ahead and down)
    int camSeen = 0;           // targets located in the last camera frame
    double camRoll = 0.0;      // rad, picture roll about the lens (keeps the horizon level)
    double camFovDeg = 0.0;    // how wide the picture is: less when zoomed in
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
    double energyLeft = 1.0;     // fraction of the energy left at the end
    std::vector<LocatedTarget> located;  // camera: one per target
    std::vector<SimEvent> events;
};

// Team hooks, called each control step. `before` runs ahead of the
// navigator (to re-plan the route); `after` can adjust the targets it
// produced (to steer clear of traffic) and set the frame's team fields.
struct ControlHooks {
    std::function<void(double t, const NavState& nav, Navigator& navigator, std::vector<SimEvent>& events)> before;
    std::function<void(double t, const NavState& nav, Navigator& navigator, AutopilotTargets& targets,
                       Frame& frame, std::vector<SimEvent>& events)> after;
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
    SimResult run(std::ostream* csv = nullptr) {
        begin(csv);
        while (step()) {
        }
        return finish();
    }

    // Stepping interface, so several aircraft can fly in lockstep:
    // begin(), then step() until it returns false, then finish().
    void begin(std::ostream* csv = nullptr);
    bool step();  // one physics step; false once the flight has ended
    SimResult finish();

    void setHooks(ControlHooks hooks) { hooks_ = std::move(hooks); }
    // Camera targets: where they were reported (cues) and where they really
    // are. By default (if not set before begin()) the waypoints, with the
    // truth drawn from cameraTruth(). Waypoints with a task id look at that
    // target; others at their own index.
    void setCameraTargets(std::vector<Vec3> cues, std::vector<Vec3> truth) {
        cues_ = std::move(cues);
        truth_ = std::move(truth);
        cameraTargetsSet_ = true;
    }
    // Search missions: the targets have to be spotted, with this chance per
    // frame, and the camera only turns where it is told to, and zooms in there. The first is the
    // real one, the rest are lookalikes. See search.hpp.
    using SpotChance = std::function<double(const CameraConfig& c, std::size_t target, const Vec3& from)>;
    void setSearchTargets(const std::vector<Vec3>& truth, SpotChance chance) {
        setCameraTargets(truth, truth);
        spotChance_ = std::move(chance);
    }
    void lookAt(int target, const Vec3& where) {
        searchAim_ = target;
        searchSpot_ = where;
    }
    void lookAhead() { searchAim_ = -1; }
    const std::vector<TargetTrack>& cameraTracks() const { return tracks_; }
    const std::vector<Vec3>& cameraCues() const { return cues_; }
    const std::vector<Vec3>& cameraTruthTargets() const { return truth_; }
    bool finished() const { return finished_; }
    bool linkOk() const { return !linkLost_; }
    double time() const { return r_.time; }
    const Frame& lastFrame() const { return f_; }
    Navigator& navigator() { return nav_; }

    // Overrides the aircraft model the autopilot uses for feed-forward
    // (by default, the true one).
    void setAutopilotModel(const AircraftParams& p) { ap_.setModel(p); }

    // Called once per control step (and once more when the flight ends).
    void setObserver(FrameObserver obs) { observer_ = std::move(obs); }

    const Aircraft& aircraft() const { return ac_; }
    const Navigator& navigator() const { return nav_; }

private:
    FrameObserver observer_;
    ControlHooks hooks_;
    Aircraft ac_;
    Autopilot ap_;
    Navigator nav_;
    SimConfig cfg_;

    // Run state.
    std::ostream* csv_ = nullptr;
    SimResult r_;
    long stepIndex_ = 0;
    long maxSteps_ = 0;
    double controlDt_ = 0.0;
    Vec3 baseWind_;
    std::unique_ptr<SensorSuite> sensors_;
    std::unique_ptr<NavEkf> ekf_;
    Rng gustRng_;
    Vec3 gust_;
    double gustA_ = 0.0, gustB_ = 0.0;
    bool gpsLost_ = false, linkLost_ = false, engineFailed_ = false;
    double energyJ_ = 0.0, capacityJ_ = 1.0, cruisePowerW_ = 1.0;
    bool outOfEnergy_ = false;
    bool finished_ = false;
    Health health_;
    Frame f_;
    ControlInputs u_;
    double xteSumSq_ = 0.0;
    long xteCount_ = 0;
    // Camera.
    Vec3 aimPoint(int target) const;
    void chooseAim();
    void stepGimbal(const NavState& nav);
    int detectTargets(const NavState& nav);
    bool cameraTargetsSet_ = false;
    std::vector<Vec3> cues_, truth_;
    std::vector<TargetTrack> tracks_;
    Rng cameraRng_;
    long cameraEvery_ = 1;
    int lastAim_ = -1;
    SpotChance spotChance_;           // empty: targets are always seen (not a search)
    int searchAim_ = -1;
    Vec3 searchSpot_;
    double fovDeg_ = 0.0;             // now; set from the configuration at the start
    double gimbalPan_ = 0.0, gimbalTilt_ = 0.0, gimbalRoll_ = 0.0;   // true gimbal angles
    // Gimbal stabilization: see camera.hpp.
    bool gimbalReady_ = false;
    int heldAim_ = -1;                // target aimRel_ points at
    AircraftState gyroPrev_;          // attitude at the last step, for the gyro's change since
    double gimbalHeading_ = 0.0, gimbalGamma_ = 0.0, gimbalBank_ = 0.0;
    Vec3 aimRel_;                     // smoothed line from the aircraft to the aim point
    // Line of sight: world azimuth and depression, and their rates.
    double losAz_ = 0.0, losEl_ = 0.0, losAzRate_ = 0.0, losElRate_ = 0.0;
    // The swing under way: how far off the new line it started, and how fast.
    double swingT_ = 0.0, swingLen_ = 0.0;
    double swingAz_ = 0.0, swingEl_ = 0.0, swingAzRate_ = 0.0, swingElRate_ = 0.0;
};

}  // namespace lettuce

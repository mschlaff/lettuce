#include "lettuce/sim.hpp"

#include <algorithm>
#include <cmath>


namespace lettuce {

const char* faultTypeName(Fault::Type t) {
    switch (t) {
        case Fault::Type::GpsLoss: return "gpsLoss";
        case Fault::Type::LinkLoss: return "linkLoss";
        case Fault::Type::EngineOut: return "engineOut";
    }
    return "?";
}

namespace {

bool anyActive(const std::vector<Fault>& faults, Fault::Type type, double t) {
    for (const Fault& f : faults) {
        if (f.type == type && f.activeAt(t)) return true;
    }
    return false;
}

void logTransition(bool was, bool now, double t, const char* lost, const char* back,
                   std::vector<SimEvent>& events) {
    if (now && !was) events.push_back({t, "fault", lost});
    if (!now && was) events.push_back({t, "clear", back});
}

}  // namespace

void Simulation::begin(std::ostream* csv) {
    csv_ = csv;
    if (csv_) {
        *csv_ << "t,east,north,alt,airspeed,heading_deg,bank_deg,gamma_deg,"
                 "throttle,target_heading_deg,target_alt,wp_index,est_east,est_north,est_alt,mode\n";
    }

    r_ = SimResult{};
    r_.minAltitude = ac_.state().pos.z;
    r_.events.push_back({0.0, "start", "Mission started"});

    controlDt_ = cfg_.physicsDt * cfg_.controlDivider;
    maxSteps_ = static_cast<long>(std::ceil(cfg_.maxTime / cfg_.physicsDt));
    baseWind_ = ac_.wind;
    const SensorConfig& sc = cfg_.sensors;

    nav_.setHome(ac_.state().pos);
    sensors_ = std::make_unique<SensorSuite>(sc, 1.0 / controlDt_);
    ekf_ = std::make_unique<NavEkf>(sc, ac_.state().pos);
    // Separate stream for gusts, so turning gusts on doesn't change the sensor noise.
    gustRng_ = Rng(sc.seed ^ 0x9E3779B9u);
    gust_ = {};
    gustA_ = std::exp(-controlDt_ / cfg_.environment.gustTau);
    gustB_ = std::sqrt(1.0 - gustA_ * gustA_);

    gpsLost_ = linkLost_ = engineFailed_ = false;
    const AircraftParams& ap = ac_.params();
    capacityJ_ = ap.energyWh * 3600.0;
    energyJ_ = capacityJ_;
    cruisePowerW_ = levelPower(ap, ap.cruiseSpeed);
    outOfEnergy_ = false;
    finished_ = false;
    health_ = {};
    f_ = Frame{};
    u_ = ControlInputs{};
    xteSumSq_ = 0.0;
    xteCount_ = 0;
    stepIndex_ = 0;

    // Camera: its own noise stream, so turning it on changes nothing else.
    if (!cameraTargetsSet_) {
        cues_.clear();
        for (const Waypoint& w : nav_.waypoints()) cues_.push_back(w.pos);
        truth_ = cameraTruth(cues_, cfg_.camera, sc.seed);
    }
    tracks_.assign(cues_.size(), TargetTrack{});
    cameraRng_ = Rng(sc.seed ^ 0x51ED270Bu);
    cameraEvery_ = std::max(1L, std::lround(1.0 / (controlDt_ * cfg_.camera.rateHz)));
    lastAim_ = -1;
    gimbalPan_ = 0.0;
    gimbalTilt_ = deg2rad(90.0);
    f_.camTilt = gimbalTilt_;
}

// One camera frame. The gimbal turns toward its aim (see camera.hpp: the
// target being flown to, or the last one while that can still be seen), at
// the best estimate once there are a few sightings, otherwise at the cue,
// from where the flight software believes the aircraft is. Every target in the
// image (seen from the TRUE pose) gives a noisy pixel, which is projected
// back to the ground with the BELIEVED pose: see camera.hpp.
void Simulation::cameraStep(const NavState& nav, Frame& f) {
    const CameraConfig& cc = cfg_.camera;
    int next = -1;
    const std::size_t wi = nav_.currentIndex();
    if (nav_.mode() == FlightMode::Mission && wi < nav_.waypoints().size()) {
        const int task = nav_.waypoints()[wi].task;
        next = task >= 0 ? task : static_cast<int>(wi);
        if (next >= static_cast<int>(cues_.size())) next = -1;
    }
    const double minSin = std::sin(deg2rad(cc.minDepressionDeg));
    const double height = nav.pos.z - cc.groundAlt;
    auto aimPoint = [&](int i) {
        const TargetTrack& tr = tracks_[static_cast<std::size_t>(i)];
        const Vec3& cue = cues_[static_cast<std::size_t>(i)];
        return tr.sightings >= 5 ? Vec3{tr.e(), tr.n(), cc.groundAlt} : Vec3{cue.x, cue.y, cc.groundAlt};
    };
    auto visible = [&](int i) {
        const Vec3 at = aimPoint(i);
        const double slant = std::hypot(std::hypot(at.x - nav.pos.x, at.y - nav.pos.y), height);
        return height > 0.0 && height >= slant * minSin && slant <= cc.maxRange;
    };
    int aim = next;
    if ((next < 0 || !visible(next)) && lastAim_ >= 0 && lastAim_ != next && visible(lastAim_)) aim = lastAim_;
    lastAim_ = aim;
    const Quat bodyEst = attitudeQuat(nav.heading, nav.gamma, nav.bank);
    double panCmd = 0.0, tiltCmd = deg2rad(90.0);  // nothing to look at: straight down
    if (aim >= 0) pointGimbal(bodyEst, nav.pos, aimPoint(aim), panCmd, tiltCmd);
    // The gimbal turns toward the command at its slew rate; its encoders
    // read the angles it is at, with noise.
    const double maxStep = deg2rad(cc.slewDegPerS) * controlDt_ * static_cast<double>(cameraEvery_);
    gimbalPan_ = wrapPi(gimbalPan_ + clamp(wrapPi(panCmd - gimbalPan_), -maxStep, maxStep));
    gimbalTilt_ = gimbalTilt_ + clamp(tiltCmd - gimbalTilt_, -maxStep, maxStep);
    const double pan = gimbalPan_, tilt = gimbalTilt_;
    const double gs = deg2rad(cc.gimbalSigmaDeg);
    const double panRead = pan + gs * cameraRng_.gaussian();
    const double tiltRead = tilt + gs * cameraRng_.gaussian();
    const AircraftState& s = ac_.state();
    const Quat camTrue = cameraQuat(ac_.attitude(), pan, tilt);
    const Quat camEst = cameraQuat(bodyEst, panRead, tiltRead);
    int seen = 0;
    for (std::size_t i = 0; i < truth_.size(); ++i) {
        Pixel px;
        if (!projectToPixel(cc, s.pos, camTrue, truth_[i], px)) continue;
        if ((truth_[i] - s.pos).norm() > cc.maxRange) continue;
        const double du = cameraRng_.gaussian();
        const double dv = cameraRng_.gaussian();
        px.u += cc.pixelSigma * du;
        px.v += cc.pixelSigma * dv;
        Vec3 g;
        if (height <= 0.0 || !pixelToGround(cc, nav.pos, camEst, px, cc.groundAlt, g)) continue;
        const double slant = (g - nav.pos).norm();
        if (height < slant * minSin) continue;
        // Ground error ~ slant^2 / height per radian of pointing error.
        const double sigma = slant * slant / height;
        tracks_[i].add(g.x, g.y, 1.0 / (sigma * sigma));
        ++seen;
    }
    f.camPan = pan;
    f.camTilt = tilt;
    f.camAim = aim;
    f.camSeen = seen;
}

bool Simulation::step() {
    if (finished_) return false;
    if (stepIndex_ >= maxSteps_) {
        finished_ = true;
        return false;
    }
    const long step = stepIndex_++;
    const double t = static_cast<double>(step) * cfg_.physicsDt;
    const SensorConfig& sc = cfg_.sensors;
    const EnvironmentConfig& env = cfg_.environment;

    // Flight software runs at the control rate; inputs are held between updates.
    if (step % cfg_.controlDivider == 0) {
        const long k = step / cfg_.controlDivider;

        // Faults (truth) and what the flight software can tell about them.
        const bool gpsNow = anyActive(cfg_.faults, Fault::Type::GpsLoss, t);
        const bool linkNow = anyActive(cfg_.faults, Fault::Type::LinkLoss, t);
        const bool engineNow = anyActive(cfg_.faults, Fault::Type::EngineOut, t);
        logTransition(gpsLost_, gpsNow, t, "GPS signal lost", "GPS signal restored", r_.events);
        logTransition(linkLost_, linkNow, t, "Command link lost", "Command link restored", r_.events);
        logTransition(engineFailed_, engineNow, t, "Engine failure", "Engine restored", r_.events);
        gpsLost_ = gpsNow;
        linkLost_ = linkNow;
        engineFailed_ = engineNow;
        health_.gpsAge = gpsLost_ ? health_.gpsAge + controlDt_ : 0.0;
        health_.linkAge = linkLost_ ? health_.linkAge + controlDt_ : 0.0;
        health_.engineOk = !engineFailed_ && !outOfEnergy_;
        health_.outOfEnergy = outOfEnergy_;
        health_.energyLeftS = energyJ_ / cruisePowerW_;
        ac_.engineFailed = engineFailed_ || outOfEnergy_;

        // Gusts: first-order Gauss-Markov (a simplified Dryden model).
        if (env.gustSigma > 0.0) {
            const double ge = gustRng_.gaussian();
            const double gn = gustRng_.gaussian();
            const double gu = gustRng_.gaussian();
            gust_ = {gustA_ * gust_.x + env.gustSigma * gustB_ * ge,
                     gustA_ * gust_.y + env.gustSigma * gustB_ * gn,
                     gustA_ * gust_.z + 0.5 * env.gustSigma * gustB_ * gu};
        }
        ac_.wind = baseWind_ + gust_;

        // Sensors and estimation: the flight software never sees the truth.
        NavState nav;
        if (sc.enabled) {
            const SensorReadings readings = sensors_->sample(k, ac_.state(), ac_.wind, !gpsLost_);
            nav = ekf_->update(readings, controlDt_);
        } else {
            nav = NavState::fromTruth(ac_.state(), ac_.wind);
        }

        if (hooks_.before) hooks_.before(t, nav, nav_, r_.events);
        AutopilotTargets targets = nav_.update(nav, health_, t, r_.events);
        Frame& f = f_;
        if (hooks_.after) hooks_.after(t, nav, nav_, targets, f, r_.events);

        f.time = t;
        f.state = ac_.state();
        f.nav = nav;
        f.wind = ac_.wind;
        f.targets = targets;
        f.waypointIndex = nav_.currentIndex();
        f.mode = nav_.mode();
        f.gpsOk = !gpsLost_;
        f.linkOk = !linkLost_;
        f.engineOk = !engineFailed_ && !outOfEnergy_;
        f.energy = energyJ_ / capacityJ_;
        if (cfg_.camera.enabled && k % cameraEvery_ == 0) cameraStep(nav, f);

        if (nav_.done()) {
            r_.time = t;
            r_.outcome = nav_.outcome();
            f.inputs = u_;
            if (observer_) observer_(f);
            finished_ = true;
            return false;
        }

        u_ = ap_.update(nav, targets, controlDt_);
        f.inputs = u_;

        const AircraftState& s = ac_.state();
        r_.maxEstError = std::max(r_.maxEstError, std::hypot(nav.pos.x - s.pos.x, nav.pos.y - s.pos.y));
        if (sc.enabled) {
            // Squared Mahalanobis distance of the error; 5.991 is the 95% point of chi-square, 2 dof.
            const double ex = (nav.pos.x - s.pos.x) / nav.sigE, ey = (nav.pos.y - s.pos.y) / nav.sigN;
            const double rho = nav.corrEN;
            const double d2 = (ex * ex - 2.0 * rho * ex * ey + ey * ey) / (1.0 - rho * rho);
            ++r_.navChecks;
            if (d2 <= 5.991) ++r_.navInside;
        }
        if (nav_.mode() == FlightMode::Mission) {
            const double xte = guidance::distanceToRoute(nav_.routeStart(), nav_.waypoints(), s.pos);
            r_.maxCrossTrack = std::max(r_.maxCrossTrack, std::abs(xte));
            xteSumSq_ += xte * xte;
            ++xteCount_;
        }

        if (observer_) observer_(f);

        if (csv_) {
            *csv_ << t << ',' << s.pos.x << ',' << s.pos.y << ',' << s.pos.z << ','
                  << s.airspeed << ',' << rad2deg(s.heading) << ',' << rad2deg(s.bank) << ','
                  << rad2deg(s.gamma) << ',' << u_.throttle << ',' << rad2deg(targets.heading)
                  << ',' << targets.altitude << ',' << nav_.currentIndex() << ','
                  << nav.pos.x << ',' << nav.pos.y << ',' << nav.pos.z << ','
                  << modeName(nav_.mode()) << '\n';
        }
    }

    ac_.step(u_, cfg_.physicsDt, cfg_.integrator);

    const AircraftState& s = ac_.state();
    // Energy: propulsion power for the thrust being made, plus avionics.
    if (!outOfEnergy_) {
        const double thrust = ac_.engineFailed ? 0.0 : clamp(u_.throttle, 0.0, 1.0) * ac_.params().maxThrustN;
        energyJ_ -= powerDraw(ac_.params(), thrust, s.airspeed) * cfg_.physicsDt;
        if (energyJ_ <= 0.0) {
            energyJ_ = 0.0;
            outOfEnergy_ = true;
            r_.events.push_back({t + cfg_.physicsDt, "fault", "Out of energy"});
        }
    }
    r_.minAltitude = std::min(r_.minAltitude, s.pos.z);
    r_.maxBankDeg = std::max(r_.maxBankDeg, std::abs(rad2deg(s.bank)));
    r_.time = t + cfg_.physicsDt;

    if (s.pos.z <= 0.0) {
        ac_.state().pos.z = 0.0;
        r_.minAltitude = 0.0;
        const Vec3& home = nav_.home();
        const double fromHome = std::hypot(s.pos.x - home.x, s.pos.y - home.y);
        const std::string dist = std::to_string(std::lround(fromHome)) + " m from launch";
        if (engineFailed_ || outOfEnergy_) {
            r_.outcome = Outcome::ForcedLanding;
            r_.events.push_back({r_.time, "end", fromHome <= 1.5 * nav_.loiterRadius()
                                                     ? "Glided home: landed " + dist
                                                     : "Forced landing " + dist});
        } else {
            r_.outcome = Outcome::Crashed;
            r_.events.push_back({r_.time, "end", "Terrain contact"});
        }
        f_.time = r_.time;
        f_.state = s;
        if (observer_) observer_(f_);
        finished_ = true;
        return false;
    }
    return true;
}

SimResult Simulation::finish() {
    finished_ = true;
    SimResult r = r_;
    if (r.outcome == Outcome::Running) {
        r.outcome = Outcome::TimeLimit;
        r.events.push_back({r.time, "end", "Stopped at the 24-hour simulation cap"});
    }
    r.missionComplete = r.outcome == Outcome::Complete;
    r.outcomeText = r.events.back().text;
    r.waypointsReached = nav_.reachedCount();
    r.energyLeft = energyJ_ / capacityJ_;
    if (cfg_.camera.enabled) r.located = summarizeTracks(cues_, truth_, tracks_);
    r.rmsCrossTrack = xteCount_ > 0 ? std::sqrt(xteSumSq_ / static_cast<double>(xteCount_)) : 0.0;
    return r;
}

}  // namespace lettuce

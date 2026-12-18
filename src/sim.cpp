#include "lettuce/sim.hpp"

#include <algorithm>
#include <cmath>

#include "lettuce/search.hpp"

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
    fovDeg_ = cfg_.camera.hfovDeg;
    cameraEvery_ = std::max(1L, std::lround(1.0 / (controlDt_ * cfg_.camera.rateHz)));
    lastAim_ = -1;
    gimbalReady_ = false;
    losAzRate_ = losElRate_ = 0.0;
    swingT_ = swingLen_ = 0.0;
}

// Where to point for a target: the best estimate once there are a few
// sightings, otherwise the cue.
Vec3 Simulation::aimPoint(int target) const {
    if (spotChance_) return {searchSpot_.x, searchSpot_.y, cfg_.camera.groundAlt};
    const TargetTrack& tr = tracks_[static_cast<std::size_t>(target)];
    const Vec3& cue = cues_[static_cast<std::size_t>(target)];
    const double ground = cfg_.camera.groundAlt;
    return tr.sightings >= 5 ? Vec3{tr.e(), tr.n(), ground} : Vec3{cue.x, cue.y, ground};
}

// Once per camera frame: the target being flown to, or -1.
void Simulation::chooseAim() {
    if (spotChance_) {
        lastAim_ = searchAim_;
        return;
    }
    int aim = -1;
    const std::size_t wi = nav_.currentIndex();
    if (nav_.mode() == FlightMode::Mission && wi < nav_.waypoints().size()) {
        const int task = nav_.waypoints()[wi].task;
        aim = task >= 0 ? task : static_cast<int>(wi);
        if (aim >= static_cast<int>(cues_.size())) aim = -1;
    }
    lastAim_ = aim;
}

// Every control step: turn the gimbal toward its aim, stabilized (see
// camera.hpp). The truth is only read for its change since the last step,
// which is what a rate gyro on the gimbal measures.
void Simulation::stepGimbal(const NavState& nav) {
    const AircraftState& s = ac_.state();
    const bool first = !gimbalReady_;
    double turned = 0.0;  // heading change since the last step, from the gyro
    if (first) {
        gimbalHeading_ = nav.heading;
        gimbalGamma_ = nav.gamma;
        gimbalBank_ = nav.bank;
        gimbalReady_ = true;
    } else {
        const double k = controlDt_ / kGimbalAttitudeTau;
        turned = wrapPi(s.heading - gyroPrev_.heading);
        gimbalHeading_ = wrapPi(gimbalHeading_ + turned);
        gimbalGamma_ += s.gamma - gyroPrev_.gamma;
        gimbalBank_ += s.bank - gyroPrev_.bank;
        gimbalHeading_ = wrapPi(gimbalHeading_ + k * wrapPi(nav.heading - gimbalHeading_));
        gimbalGamma_ += k * (nav.gamma - gimbalGamma_);
        gimbalBank_ += k * (nav.bank - gimbalBank_);
    }
    gyroPrev_ = s;

    // Where the line of sight should be (world azimuth and depression), and
    // how fast that is moving.
    double az = gimbalHeading_, el = deg2rad(kIdleDepressionDeg);
    double azRate = turned / controlDt_, elRate = 0.0;
    if (lastAim_ >= 0) {
        const Vec3 rel = aimPoint(lastAim_) - nav.pos;
        const Vec3 move = Vec3{nav.velE, nav.velN, nav.airspeed * std::sin(nav.gamma)} * controlDt_;
        if (first || lastAim_ != heldAim_) {
            aimRel_ = rel;
        } else {
            aimRel_ = aimRel_ - move;
            aimRel_ = aimRel_ + (rel - aimRel_) * (controlDt_ / kGimbalAimTau);
        }
        const Vec3 was = aimRel_ + move;
        az = std::atan2(aimRel_.x, aimRel_.y);
        const double steepest = deg2rad(kMaxDepressionDeg);
        el = std::min(std::atan2(-aimRel_.z, aimRel_.normXY()), steepest);
        azRate = wrapPi(az - std::atan2(was.x, was.y)) / controlDt_;
        elRate = (el - std::min(std::atan2(-was.z, was.normXY()), steepest)) / controlDt_;
    }

    // A new target: ease over to it. The swing is a quintic from the old line
    // and its rate to the new one, with no jump in speed or acceleration.
    if (!first && lastAim_ != heldAim_) {
        swingAz_ = wrapPi(losAz_ - az);
        swingEl_ = losEl_ - el;
        swingAzRate_ = losAzRate_ - azRate;
        swingElRate_ = losElRate_ - elRate;
        swingT_ = 0.0;
        swingLen_ = std::max(1.0, 1.875 * std::hypot(swingAz_, swingEl_) / deg2rad(kSwingPeakDegPerS));
    }
    heldAim_ = lastAim_;
    if (swingT_ < swingLen_) {
        const double x = swingT_ / swingLen_;
        const double hold = 1.0 - x * x * x * (10.0 - 15.0 * x + 6.0 * x * x);
        const double carry = swingLen_ * (x - x * x * x * (6.0 - 8.0 * x + 3.0 * x * x));
        az = wrapPi(az + swingAz_ * hold + swingAzRate_ * carry);
        el = el + swingEl_ * hold + swingElRate_ * carry;
        swingT_ += controlDt_;
    }
    if (!first) {
        losAzRate_ = wrapPi(az - losAz_) / controlDt_;
        losElRate_ = (el - losEl_) / controlDt_;
    }
    losAz_ = az;
    losEl_ = el;

    const Quat body = attitudeQuat(gimbalHeading_, gimbalGamma_, gimbalBank_);
    const Vec3 los{std::cos(el) * std::sin(az), std::cos(el) * std::cos(az), -std::sin(el)};
    double panCmd = 0.0, tiltCmd = 0.0;
    pointGimbal(body, Vec3{}, los, panCmd, tiltCmd);
    if (first) {  // starts out already on its first target
        gimbalPan_ = panCmd;
        gimbalTilt_ = tiltCmd;
        gimbalRoll_ = levelRoll(body, gimbalPan_, gimbalTilt_);
        return;
    }
    const double maxStep = deg2rad(cfg_.camera.slewDegPerS) * controlDt_;
    gimbalPan_ = wrapPi(gimbalPan_ + clamp(wrapPi(panCmd - gimbalPan_), -maxStep, maxStep));
    gimbalTilt_ = gimbalTilt_ + clamp(tiltCmd - gimbalTilt_, -maxStep, maxStep);
    gimbalRoll_ = levelRoll(body, gimbalPan_, gimbalTilt_);
}

// Once per camera frame: every target in the image (seen from the TRUE pose)
// gives a noisy pixel, which is projected back to the ground with the
// BELIEVED pose and the noisy gimbal encoders: see camera.hpp. Returns how
// many targets were located.
int Simulation::detectTargets(const NavState& nav) {
    CameraConfig cc = cfg_.camera;
    cc.hfovDeg = fovDeg_;
    const double minSin = std::sin(deg2rad(cc.minDepressionDeg));
    const double height = nav.pos.z - cc.groundAlt;
    const Quat bodyEst = attitudeQuat(nav.heading, nav.gamma, nav.bank);
    const double pan = gimbalPan_, tilt = gimbalTilt_;
    const double gs = deg2rad(cc.gimbalSigmaDeg);
    const double panRead = pan + gs * cameraRng_.gaussian();
    const double tiltRead = tilt + gs * cameraRng_.gaussian();
    const double rollRead = gimbalRoll_ + gs * cameraRng_.gaussian();
    const AircraftState& s = ac_.state();
    const Quat camTrue = cameraQuat(ac_.attitude(), pan, tilt, gimbalRoll_);
    const Quat camEst = cameraQuat(bodyEst, panRead, tiltRead, rollRead);
    int seen = 0;
    for (std::size_t i = 0; i < truth_.size(); ++i) {
        Pixel px;
        if (!projectToPixel(cc, s.pos, camTrue, truth_[i], px)) continue;
        const double range = (truth_[i] - s.pos).norm();
        if (range > cc.maxRange) continue;
        if (spotChance_ && cameraRng_.uniform() >= spotChance_(cc, i, s.pos)) continue;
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
        if (spotChance_) tracks_[i].evidence += (i == 0 ? 1.0 : -1.0) + kLookSigma * cameraRng_.gaussian();
        ++seen;
    }
    return seen;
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
        if (cfg_.camera.enabled) {
            const bool due = k % cameraEvery_ == 0;
            if (due) chooseAim();
            stepGimbal(nav);
            if (spotChance_) {  // zoom in once the swing to the spot is over
                const double goal = cfg_.camera.hfovDeg / (lastAim_ >= 0 && swingT_ >= swingLen_ ? kSearchZoom : 1.0);
                fovDeg_ += (goal - fovDeg_) * (controlDt_ / kZoomTau);
            }
            if (due) f.camSeen = detectTargets(nav);
            f.camPan = gimbalPan_;
            f.camTilt = gimbalTilt_;
            f.camRoll = gimbalRoll_;
            f.camFovDeg = fovDeg_;
            f.camAim = lastAim_;
        }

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

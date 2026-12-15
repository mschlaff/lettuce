#include "lettuce/sim.hpp"

#include <algorithm>
#include <cmath>

#include "lettuce/ekf.hpp"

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

SimResult Simulation::run(std::ostream* csv) {
    if (csv) {
        *csv << "t,east,north,alt,airspeed,heading_deg,bank_deg,gamma_deg,"
                "throttle,target_heading_deg,target_alt,wp_index,est_east,est_north,est_alt,mode\n";
    }

    SimResult r;
    r.minAltitude = ac_.state().pos.z;
    r.events.push_back({0.0, "start", "Mission started"});

    const double controlDt = cfg_.physicsDt * cfg_.controlDivider;
    const long maxSteps = static_cast<long>(std::ceil(cfg_.maxTime / cfg_.physicsDt));
    const Vec3 baseWind = ac_.wind;
    const SensorConfig& sc = cfg_.sensors;
    const EnvironmentConfig& env = cfg_.environment;

    nav_.setHome(ac_.state().pos);
    SensorSuite sensors(sc, 1.0 / controlDt);
    NavEkf ekf(sc, ac_.state().pos);
    // Separate stream for gusts, so turning gusts on doesn't change the sensor noise.
    Rng gustRng(sc.seed ^ 0x9E3779B9u);
    Vec3 gust;
    const double gustA = std::exp(-controlDt / env.gustTau);
    const double gustB = std::sqrt(1.0 - gustA * gustA);

    bool gpsLost = false, linkLost = false, engineFailed = false;
    Health health;
    Frame f;
    ControlInputs u;
    double xteSumSq = 0.0;
    long xteCount = 0;

    for (long step = 0; step < maxSteps; ++step) {
        const double t = static_cast<double>(step) * cfg_.physicsDt;

        // Flight software runs at the control rate; inputs are held between updates.
        if (step % cfg_.controlDivider == 0) {
            const long k = step / cfg_.controlDivider;

            // Faults (truth) and what the flight software can tell about them.
            const bool gpsNow = anyActive(cfg_.faults, Fault::Type::GpsLoss, t);
            const bool linkNow = anyActive(cfg_.faults, Fault::Type::LinkLoss, t);
            const bool engineNow = anyActive(cfg_.faults, Fault::Type::EngineOut, t);
            logTransition(gpsLost, gpsNow, t, "GPS signal lost", "GPS signal restored", r.events);
            logTransition(linkLost, linkNow, t, "Command link lost", "Command link restored", r.events);
            logTransition(engineFailed, engineNow, t, "Engine failure", "Engine restored", r.events);
            gpsLost = gpsNow;
            linkLost = linkNow;
            engineFailed = engineNow;
            health.gpsAge = gpsLost ? health.gpsAge + controlDt : 0.0;
            health.linkAge = linkLost ? health.linkAge + controlDt : 0.0;
            health.engineOk = !engineFailed;
            ac_.engineFailed = engineFailed;

            // Gusts: first-order Gauss-Markov (a simplified Dryden model).
            if (env.gustSigma > 0.0) {
                const double ge = gustRng.gaussian();
                const double gn = gustRng.gaussian();
                const double gu = gustRng.gaussian();
                gust = {gustA * gust.x + env.gustSigma * gustB * ge,
                        gustA * gust.y + env.gustSigma * gustB * gn,
                        gustA * gust.z + 0.5 * env.gustSigma * gustB * gu};
            }
            ac_.wind = baseWind + gust;

            // Sensors and estimation: the flight software never sees the truth.
            NavState nav;
            if (sc.enabled) {
                const SensorReadings readings = sensors.sample(k, ac_.state(), ac_.wind, !gpsLost);
                nav = ekf.update(readings, controlDt);
            } else {
                nav = NavState::fromTruth(ac_.state(), ac_.wind);
            }

            const AutopilotTargets targets = nav_.update(nav, health, t, r.events);

            f.time = t;
            f.state = ac_.state();
            f.nav = nav;
            f.wind = ac_.wind;
            f.targets = targets;
            f.waypointIndex = nav_.currentIndex();
            f.mode = nav_.mode();
            f.gpsOk = !gpsLost;
            f.linkOk = !linkLost;
            f.engineOk = !engineFailed;

            if (nav_.done()) {
                r.time = t;
                r.outcome = nav_.outcome();
                f.inputs = u;
                if (observer_) observer_(f);
                break;
            }

            u = ap_.update(nav, targets, controlDt);
            f.inputs = u;

            const AircraftState& s = ac_.state();
            r.maxEstError = std::max(r.maxEstError, std::hypot(nav.pos.x - s.pos.x, nav.pos.y - s.pos.y));
            if (sc.enabled) {
                // Squared Mahalanobis distance of the error; 5.991 is the 95% point of chi-square, 2 dof.
                const double ex = (nav.pos.x - s.pos.x) / nav.sigE, ey = (nav.pos.y - s.pos.y) / nav.sigN;
                const double rho = nav.corrEN;
                const double d2 = (ex * ex - 2.0 * rho * ex * ey + ey * ey) / (1.0 - rho * rho);
                ++r.navChecks;
                if (d2 <= 5.991) ++r.navInside;
            }
            if (nav_.mode() == FlightMode::Mission) {
                const double xte = guidance::distanceToRoute(nav_.home(), nav_.waypoints(), s.pos);
                r.maxCrossTrack = std::max(r.maxCrossTrack, std::abs(xte));
                xteSumSq += xte * xte;
                ++xteCount;
            }

            if (observer_) observer_(f);

            if (csv) {
                *csv << t << ',' << s.pos.x << ',' << s.pos.y << ',' << s.pos.z << ','
                     << s.airspeed << ',' << rad2deg(s.heading) << ',' << rad2deg(s.bank) << ','
                     << rad2deg(s.gamma) << ',' << u.throttle << ',' << rad2deg(targets.heading)
                     << ',' << targets.altitude << ',' << nav_.currentIndex() << ','
                     << nav.pos.x << ',' << nav.pos.y << ',' << nav.pos.z << ','
                     << modeName(nav_.mode()) << '\n';
            }
        }

        ac_.step(u, cfg_.physicsDt, cfg_.integrator);

        const AircraftState& s = ac_.state();
        r.minAltitude = std::min(r.minAltitude, s.pos.z);
        r.maxBankDeg = std::max(r.maxBankDeg, std::abs(rad2deg(s.bank)));
        r.time = t + cfg_.physicsDt;

        if (s.pos.z <= 0.0) {
            ac_.state().pos.z = 0.0;
            r.minAltitude = 0.0;
            const Vec3& home = nav_.home();
            const double fromHome = std::hypot(s.pos.x - home.x, s.pos.y - home.y);
            const std::string dist = std::to_string(std::lround(fromHome)) + " m from launch";
            if (engineFailed) {
                r.outcome = Outcome::ForcedLanding;
                r.events.push_back({r.time, "end", fromHome <= 1.5 * nav_.loiterRadius()
                                                       ? "Glided home: landed " + dist
                                                       : "Forced landing " + dist});
            } else {
                r.outcome = Outcome::Crashed;
                r.events.push_back({r.time, "end", "Terrain contact"});
            }
            f.time = r.time;
            f.state = s;
            if (observer_) observer_(f);
            break;
        }
    }

    if (r.outcome == Outcome::Running) {
        r.outcome = Outcome::TimeLimit;
        r.events.push_back({r.time, "end", "Time limit reached"});
    }
    r.missionComplete = r.outcome == Outcome::Complete;
    r.outcomeText = r.events.back().text;
    r.waypointsReached = nav_.reachedCount();
    r.rmsCrossTrack = xteCount > 0 ? std::sqrt(xteSumSq / static_cast<double>(xteCount)) : 0.0;
    return r;
}

}  // namespace lettuce

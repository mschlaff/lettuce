#include "lettuce/sim.hpp"

#include <algorithm>
#include <cmath>

namespace lettuce {

SimResult Simulation::run(std::ostream* csv) {
    if (csv) {
        *csv << "t,east,north,alt,airspeed,heading_deg,bank_deg,gamma_deg,"
                "throttle,target_heading_deg,target_alt,wp_index\n";
    }

    SimResult r;
    r.minAltitude = ac_.state().pos.z;

    ControlInputs u;
    AutopilotTargets targets;
    const double controlDt = cfg_.physicsDt * cfg_.controlDivider;
    const long maxSteps = static_cast<long>(std::ceil(cfg_.maxTime / cfg_.physicsDt));

    for (long step = 0; step < maxSteps; ++step) {
        const double t = static_cast<double>(step) * cfg_.physicsDt;

        // Flight software runs at the control rate; inputs are held between updates.
        if (step % cfg_.controlDivider == 0) {
            targets = nav_.update(ac_.state());
            if (nav_.done()) {
                r.time = t;
                r.missionComplete = true;
                if (observer_) observer_({t, ac_.state(), u, targets, nav_.currentIndex()});
                break;
            }
            u = ap_.update(ac_.state(), targets, controlDt);
            if (observer_) observer_({t, ac_.state(), u, targets, nav_.currentIndex()});

            if (csv) {
                const AircraftState& s = ac_.state();
                *csv << t << ',' << s.pos.x << ',' << s.pos.y << ',' << s.pos.z << ','
                     << s.airspeed << ',' << rad2deg(s.heading) << ',' << rad2deg(s.bank) << ','
                     << rad2deg(s.gamma) << ',' << u.throttle << ',' << rad2deg(targets.heading)
                     << ',' << targets.altitude << ',' << nav_.currentIndex() << '\n';
            }
        }

        ac_.step(u, cfg_.physicsDt, cfg_.integrator);

        const AircraftState& s = ac_.state();
        r.minAltitude = std::min(r.minAltitude, s.pos.z);
        r.maxBankDeg = std::max(r.maxBankDeg, std::abs(rad2deg(s.bank)));
        r.time = t + cfg_.physicsDt;
    }

    r.waypointsReached = nav_.reachedCount();
    return r;
}

}  // namespace lettuce

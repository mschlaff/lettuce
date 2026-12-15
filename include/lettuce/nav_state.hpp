#pragma once
// What the flight software believes about the aircraft. The autopilot and
// navigator only ever see this, never the true state: with sensors on it
// comes from the EKF, with sensors off it is a copy of the truth.

#include <cmath>

#include "lettuce/aircraft.hpp"

namespace lettuce {

struct NavState {
    Vec3 pos;                    // m, ENU, z = altitude
    double velE = 0.0;           // m/s, ground velocity
    double velN = 0.0;
    double heading = 0.0;        // rad, compass
    double airspeed = 30.0;      // m/s
    double gamma = 0.0;          // rad, flight path angle
    double bank = 0.0;           // rad
    double windE = 0.0;          // m/s, estimated wind
    double windN = 0.0;
    double sigE = 0.0;           // m, 1-sigma horizontal position uncertainty
    double sigN = 0.0;
    double corrEN = 0.0;         // correlation between the east and north errors

    // Course over the ground (compass radians).
    double course() const { return std::atan2(velE, velN); }

    static NavState fromTruth(const AircraftState& s, const Vec3& wind) {
        NavState n;
        n.pos = s.pos;
        const double horiz = s.airspeed * std::cos(s.gamma);
        n.velE = horiz * std::sin(s.heading) + wind.x;
        n.velN = horiz * std::cos(s.heading) + wind.y;
        n.heading = s.heading;
        n.airspeed = s.airspeed;
        n.gamma = s.gamma;
        n.bank = s.bank;
        n.windE = wind.x;
        n.windN = wind.y;
        return n;
    }
};

}  // namespace lettuce

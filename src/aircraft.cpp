#include "lettuce/aircraft.hpp"

#include <algorithm>
#include <cmath>

namespace lettuce {

namespace {

AircraftState addScaled(const AircraftState& s, const StateDerivative& d, double h) {
    AircraftState r = s;
    r.pos = s.pos + d.vel * h;
    r.airspeed = s.airspeed + d.airspeedDot * h;
    r.heading = s.heading + d.headingDot * h;
    r.bank = s.bank + d.bankDot * h;
    r.gamma = s.gamma + d.gammaDot * h;
    return r;
}

}  // namespace

double dragForce(const AircraftParams& p, double airspeed, double bank, double gamma) {
    const double v = std::max(airspeed, p.minAirspeed);
    const double qS = 0.5 * kAirDensity * v * v * p.wingAreaM2;
    const double lift = p.massKg * kGravity * std::cos(gamma) / std::max(std::cos(bank), 0.2);
    const double cl = lift / qS;
    const double ar = p.wingSpanM * p.wingSpanM / p.wingAreaM2;
    return qS * (p.cd0 + cl * cl / (kPi * p.oswald * ar));
}

double powerDraw(const AircraftParams& p, double thrustN, double airspeed) {
    return thrustN * std::max(airspeed, p.minAirspeed) / p.propEfficiency + p.avionicsW;
}

double levelPower(const AircraftParams& p, double airspeed) {
    return powerDraw(p, dragForce(p, airspeed, 0.0, 0.0), airspeed);
}

StateDerivative Aircraft::derivative(const AircraftState& s, const ControlInputs& u) const {
    const AircraftParams& p = params_;
    const double v = std::max(s.airspeed, p.minAirspeed);
    const double throttle = clamp(u.throttle, 0.0, 1.0);
    const double bankCmd = clamp(u.bankCmd, -p.maxBankRad, p.maxBankRad);
    const double gammaCmd = clamp(u.gammaCmd, -p.maxGammaRad, p.maxGammaRad);

    StateDerivative d;
    const double thrust = engineFailed ? 0.0 : throttle * p.maxThrustN;
    const double drag = dragForce(p, v, s.bank, s.gamma);
    d.airspeedDot = (thrust - drag) / p.massKg - kGravity * std::sin(s.gamma);
    d.headingDot = kGravity * std::tan(s.bank) / v;
    d.bankDot = (bankCmd - s.bank) / p.tauBank;
    d.gammaDot = (gammaCmd - s.gamma) / p.tauGamma;

    const double horiz = v * std::cos(s.gamma);
    d.vel = Vec3{horiz * std::sin(s.heading),  // East
                 horiz * std::cos(s.heading),  // North
                 v * std::sin(s.gamma)}        // Up
            + wind;
    return d;
}

void Aircraft::step(const ControlInputs& u, double dt, Integrator method) {
    if (method == Integrator::Euler) {
        state_ = addScaled(state_, derivative(state_, u), dt);
    } else {
        // Classic 4th-order Runge-Kutta: much less drift than Euler at the
        // same timestep, which matters for long missions.
        const StateDerivative k1 = derivative(state_, u);
        const StateDerivative k2 = derivative(addScaled(state_, k1, dt / 2.0), u);
        const StateDerivative k3 = derivative(addScaled(state_, k2, dt / 2.0), u);
        const StateDerivative k4 = derivative(addScaled(state_, k3, dt), u);

        StateDerivative sum;
        sum.vel = (k1.vel + k2.vel * 2.0 + k3.vel * 2.0 + k4.vel) / 6.0;
        sum.airspeedDot = (k1.airspeedDot + 2.0 * k2.airspeedDot + 2.0 * k3.airspeedDot + k4.airspeedDot) / 6.0;
        sum.headingDot = (k1.headingDot + 2.0 * k2.headingDot + 2.0 * k3.headingDot + k4.headingDot) / 6.0;
        sum.bankDot = (k1.bankDot + 2.0 * k2.bankDot + 2.0 * k3.bankDot + k4.bankDot) / 6.0;
        sum.gammaDot = (k1.gammaDot + 2.0 * k2.gammaDot + 2.0 * k3.gammaDot + k4.gammaDot) / 6.0;
        state_ = addScaled(state_, sum, dt);
    }

    state_.heading = wrapPi(state_.heading);
    state_.airspeed = std::max(state_.airspeed, params_.minAirspeed);
}

Quat Aircraft::attitude() const {
    // Body frame: x forward, y left, z up (FLU). World frame: ENU.
    // ENU yaw angle is measured counter-clockwise from East, so convert
    // from compass heading: yaw = pi/2 - heading.
    const Quat yaw = Quat::fromAxisAngle({0, 0, 1}, kPi / 2.0 - state_.heading);
    const Quat pitch = Quat::fromAxisAngle({0, 1, 0}, -state_.gamma);  // nose up
    const Quat roll = Quat::fromAxisAngle({1, 0, 0}, state_.bank);     // right wing down
    return (yaw * pitch * roll).normalized();
}

}  // namespace lettuce

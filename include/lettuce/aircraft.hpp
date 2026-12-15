#pragma once
// 3-DOF point-mass model of a small fixed-wing UAV with first-order
// bank and flight-path-angle response (bank-to-turn, coordinated flight).
//
// State:   position (ENU), airspeed V, heading psi, bank phi, flight path gamma
// Inputs:  throttle [0,1], bank command, flight-path-angle command
//
//   V'     = (throttle * Tmax - Cd * V^2) / m - g * sin(gamma)
//   psi'   = g * tan(phi) / V              (coordinated turn)
//   phi'   = (phi_cmd - phi) / tauPhi
//   gamma' = (gamma_cmd - gamma) / tauGamma
//   pos'   = V * [cos(g) sin(psi), cos(g) cos(psi), sin(g)] + wind

#include "lettuce/math.hpp"

namespace lettuce {

struct AircraftParams {
    double massKg = 12.0;          // roughly a small tube-launched UAV
    double maxThrustN = 60.0;
    double dragCoeff = 0.03;       // lumped: drag force = dragCoeff * V^2
    double tauBank = 0.5;          // s, roll response time constant
    double tauGamma = 1.0;         // s, pitch / flight-path response
    double maxBankRad = deg2rad(35.0);
    double maxGammaRad = deg2rad(15.0);
    double minAirspeed = 15.0;     // m/s, stall guard
};

struct AircraftState {
    Vec3 pos;                // m, ENU
    double airspeed = 30.0;  // m/s
    double heading = 0.0;    // rad, clockwise from North
    double bank = 0.0;       // rad, right wing down positive
    double gamma = 0.0;      // rad, flight path angle (climb positive)
};

struct ControlInputs {
    double throttle = 0.5;
    double bankCmd = 0.0;
    double gammaCmd = 0.0;
};

// Time derivative of the state, used by the integrators.
struct StateDerivative {
    Vec3 vel;
    double airspeedDot = 0.0;
    double headingDot = 0.0;
    double bankDot = 0.0;
    double gammaDot = 0.0;
};

enum class Integrator { Euler, RK4 };

class Aircraft {
public:
    explicit Aircraft(const AircraftParams& p = {}, const AircraftState& s = {})
        : params_(p), state_(s) {}

    // Advance the model by dt seconds with the given (held) inputs.
    void step(const ControlInputs& u, double dt, Integrator method = Integrator::RK4);

    StateDerivative derivative(const AircraftState& s, const ControlInputs& u) const;

    // Body attitude as a quaternion (yaw, then pitch ~ gamma, then roll),
    // useful for visualization and for camera/target frame transforms.
    Quat attitude() const;

    const AircraftState& state() const { return state_; }
    AircraftState& state() { return state_; }
    const AircraftParams& params() const { return params_; }

    Vec3 wind;  // m/s, ENU, wind added to ground velocity (steady wind + gusts)
    bool engineFailed = false;  // no thrust, whatever the throttle says

private:
    AircraftParams params_;
    AircraftState state_;
};

}  // namespace lettuce

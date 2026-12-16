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

// Defaults: an Altius-600-class tube-launched UAV. Mass, span and the
// cruise speed / endurance come from published figures; the aerodynamic
// coefficients, thrust and power figures are estimates sized to match them
// (see README, "The airframe").
struct AircraftParams {
    double massKg = 12.25;         // 27 lb gross
    double wingSpanM = 2.54;
    double wingAreaM2 = 0.33;      // estimate: aspect ratio ~19.5
    double cd0 = 0.040;            // zero-lift drag coefficient (estimate)
    double oswald = 0.75;          // span efficiency (estimate)
    double maxThrustN = 28.0;      // ~4.5 m/s climb at cruise (estimate)
    double tauBank = 0.5;          // s, roll response time constant
    double tauGamma = 1.0;         // s, pitch / flight-path response
    double maxBankRad = deg2rad(35.0);
    double maxGammaRad = deg2rad(8.0);
    double minAirspeed = 21.0;     // m/s, stall guard (CLmax ~1.4)
    double cruiseSpeed = 30.0;     // m/s, from range / endurance (375 km / 3.5 h)
    // Energy (battery or fuel; the propulsion isn't published). Sized so level
    // cruise at 30 m/s lasts ~3.5 h, which is ~375 km: Anduril's figures.
    double energyWh = 1770.0;
    double propEfficiency = 0.55;  // shaft-to-thrust times motor/engine efficiency
    double avionicsW = 15.0;       // payload and avionics, always on
};

constexpr double kAirDensity = 1.225;  // kg/m^3, sea level

// Drag in N: parasitic plus induced, with the lift needed for the bank and
// flight-path angle (a 35 deg bank needs 22% more lift, so more drag).
double dragForce(const AircraftParams& p, double airspeed, double bank, double gamma);
// Power drawn in W for a given thrust and airspeed.
double powerDraw(const AircraftParams& p, double thrustN, double airspeed);
// Power for straight and level flight at `airspeed`.
double levelPower(const AircraftParams& p, double airspeed);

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

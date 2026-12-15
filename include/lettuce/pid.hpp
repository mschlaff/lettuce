#pragma once
// PID controller with output limits, integrator clamping (anti-windup)
// and derivative-on-measurement (no "derivative kick" on setpoint jumps).

#include <limits>

namespace lettuce {

struct PidGains {
    double kp = 0.0;
    double ki = 0.0;
    double kd = 0.0;
    double outMin = -std::numeric_limits<double>::infinity();
    double outMax = std::numeric_limits<double>::infinity();
};

class Pid {
public:
    explicit Pid(const PidGains& g = {}) : g_(g) {}

    // error = setpoint - measurement. `measurement` is used for the D term.
    // `feedForward` is added before the output limits, so anti-windup sees
    // the total command and the PID only has to trim what the model misses.
    double update(double error, double measurement, double dt, double feedForward = 0.0);
    void reset();

    const PidGains& gains() const { return g_; }
    double integral() const { return integral_; }

private:
    PidGains g_;
    double integral_ = 0.0;
    double prevMeasurement_ = 0.0;
    bool hasPrev_ = false;
};

}  // namespace lettuce

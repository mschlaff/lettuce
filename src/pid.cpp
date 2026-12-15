#include "lettuce/pid.hpp"

#include "lettuce/math.hpp"

namespace lettuce {

double Pid::update(double error, double measurement, double dt, double feedForward) {
    const double p = g_.kp * error;

    // Derivative on measurement: avoids a spike when the setpoint jumps.
    double d = 0.0;
    if (hasPrev_ && dt > 0.0) {
        d = -g_.kd * (measurement - prevMeasurement_) / dt;
    }
    prevMeasurement_ = measurement;
    hasPrev_ = true;

    // Tentatively integrate, then only keep it if the output isn't saturated
    // in the same direction (conditional integration = anti-windup).
    const double newIntegral = integral_ + error * dt;
    const double unclamped = feedForward + p + g_.ki * newIntegral + d;
    const double out = clamp(unclamped, g_.outMin, g_.outMax);

    const bool saturatedHigh = unclamped > g_.outMax && error > 0.0;
    const bool saturatedLow = unclamped < g_.outMin && error < 0.0;
    if (!saturatedHigh && !saturatedLow) {
        integral_ = newIntegral;
    }
    return out;
}

void Pid::reset() {
    integral_ = 0.0;
    prevMeasurement_ = 0.0;
    hasPrev_ = false;
}

}  // namespace lettuce

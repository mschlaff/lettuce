#pragma once
// Sensor models: what the flight software actually gets to see.
//
//   heading   magnetometer/AHRS heading, constant bias + noise, every control step
//   airspeed  pitot airspeed + noise, every control step
//   attitude  bank and flight path angle + noise, every control step
//   baro      altitude + constant bias + noise, 10 Hz
//   GPS       position and ground velocity + noise, gpsHz (default 5 Hz)
//
// Noise is drawn from a seeded generator in a fixed order every time a
// sensor is due, even while a fault hides the reading, so the same seed
// gives the same noise with or without faults.

#include <cstdint>

#include "lettuce/aircraft.hpp"
#include "lettuce/rng.hpp"

namespace lettuce {

struct SensorConfig {
    bool enabled = true;           // false: flight software sees the true state
    std::uint32_t seed = 1;
    double gpsHz = 5.0;
    double gpsPosSigma = 1.5;      // m, per horizontal axis
    double gpsAltSigma = 3.0;      // m
    double gpsVelSigma = 0.15;     // m/s, per axis
    double headingSigmaDeg = 1.0;
    double headingBiasDeg = 3.0;   // e.g. an uncalibrated magnetometer
    double airspeedSigma = 0.4;    // m/s
    double baroSigma = 0.5;        // m
    double baroBias = 4.0;         // m, e.g. weather pressure offset
    double attitudeSigmaDeg = 0.3;
};

struct SensorReadings {
    double heading = 0.0;          // rad
    double airspeed = 0.0;         // m/s
    double bank = 0.0;             // rad
    double gamma = 0.0;            // rad
    bool hasBaro = false;
    double baroAlt = 0.0;          // m
    bool hasGps = false;
    Vec3 gpsPos;                   // m, ENU
    double gpsVelE = 0.0;          // m/s
    double gpsVelN = 0.0;
};

class SensorSuite {
public:
    SensorSuite(const SensorConfig& c, double controlHz);

    // Samples the sensors for control step k (0, 1, 2, ...). `wind` is the
    // true wind (for GPS ground velocity); `gpsAvailable` is false while a
    // GPS-loss fault is active.
    SensorReadings sample(long k, const AircraftState& s, const Vec3& wind, bool gpsAvailable);

private:
    SensorConfig c_;
    Rng rng_;
    long gpsEvery_;
    long baroEvery_;
};

}  // namespace lettuce

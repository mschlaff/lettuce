#include "lettuce/sensors.hpp"

#include <algorithm>
#include <cmath>

namespace lettuce {

SensorSuite::SensorSuite(const SensorConfig& c, double controlHz)
    : c_(c),
      rng_(c.seed),
      gpsEvery_(std::max(1L, std::lround(controlHz / c.gpsHz))),
      baroEvery_(std::max(1L, std::lround(controlHz / 10.0))) {}

SensorReadings SensorSuite::sample(long k, const AircraftState& s, const Vec3& wind,
                                   bool gpsAvailable) {
    SensorReadings r;
    const double attSigma = deg2rad(c_.attitudeSigmaDeg);

    // Fast sensors, every control step. One draw per statement keeps the
    // order explicit (and identical in the JavaScript port).
    r.heading = wrapPi(s.heading + deg2rad(c_.headingBiasDeg) +
                       deg2rad(c_.headingSigmaDeg) * rng_.gaussian());
    r.airspeed = s.airspeed + c_.airspeedSigma * rng_.gaussian();
    r.bank = s.bank + attSigma * rng_.gaussian();
    r.gamma = s.gamma + attSigma * rng_.gaussian();

    if (k % baroEvery_ == 0) {
        r.hasBaro = true;
        r.baroAlt = s.pos.z + c_.baroBias + c_.baroSigma * rng_.gaussian();
    }

    if (k % gpsEvery_ == 0) {
        const double ne = rng_.gaussian();
        const double nn = rng_.gaussian();
        const double nh = rng_.gaussian();
        const double nve = rng_.gaussian();
        const double nvn = rng_.gaussian();
        if (gpsAvailable) {
            r.hasGps = true;
            r.gpsPos = {s.pos.x + c_.gpsPosSigma * ne, s.pos.y + c_.gpsPosSigma * nn,
                        s.pos.z + c_.gpsAltSigma * nh};
            const double horiz = s.airspeed * std::cos(s.gamma);
            r.gpsVelE = horiz * std::sin(s.heading) + wind.x + c_.gpsVelSigma * nve;
            r.gpsVelN = horiz * std::cos(s.heading) + wind.y + c_.gpsVelSigma * nvn;
        }
    }
    return r;
}

}  // namespace lettuce

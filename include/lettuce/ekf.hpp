#pragma once
// 9-state extended Kalman filter for navigation.
//
// State x = [e, n, h, windE, windN, headingBias, baroBias, gustE, gustN]
//
// Wind is split into a slowly drifting mean (random walk) and gusts that
// decay back to zero within seconds (first-order Gauss-Markov). With GPS,
// the gust states follow the gusts; when GPS is lost they fade out, so
// dead reckoning uses the mean wind rather than whatever gust was blowing
// at the moment the signal dropped.
//
// Predict (every control step), driven by the airspeed, heading and flight
// path angle sensors:
//   psi   = headingMeasured - headingBias
//   e'    = Va cos(gamma) sin(psi) + windE + gustE
//   n'    = Va cos(gamma) cos(psi) + windN + gustN
//   h'    = Va sin(gamma)
//   wind, biases: random walk;  gust' = -gust / tau + noise
//
// Update (when measurements arrive), one scalar at a time, so there is no
// matrix inverse anywhere:
//   GPS position e, n, h  (direct)
//   GPS velocity e, n     (nonlinear in the heading bias -> EKF Jacobian)
//   baro                  h + baroBias
//
// Wind and heading bias both shift the predicted ground velocity, so on a
// straight line they trade off; turns make them separately observable.
// While GPS is lost the filter dead-reckons on airspeed, heading and its
// wind estimate, and the position uncertainty grows.

#include "lettuce/nav_state.hpp"
#include "lettuce/sensors.hpp"

namespace lettuce {

class NavEkf {
public:
    static constexpr int N = 9;
    enum Index { E = 0, Nn = 1, H = 2, WE = 3, WN = 4, BH = 5, BB = 6, GE = 7, GN = 8 };

    NavEkf(const SensorConfig& sensors, const Vec3& startPos);

    // One control step: predict from the previous step to now (using the
    // previous step's airspeed/heading readings, which were in effect over
    // that interval), then fuse whatever measurements arrived now. Fusing
    // before predicting forward keeps the estimate and the measurements at
    // the same instant.
    NavState update(const SensorReadings& r, double dt);

    double state(int i) const { return x_[i]; }
    double cov(int i, int j) const { return P_[i][j]; }

private:
    void predict(double va, double psiMeasured, double gamma, double dt);
    void fuse(const double* h, double innovation, double r);

    SensorReadings prev_;
    bool hasPrev_ = false;
    double x_[N] = {};
    double P_[N][N] = {};
    double rGpsPos_, rGpsAlt_, rVel_, rBaro_;
    double headingSigma_, airspeedSigma_, attitudeSigma_;
};

}  // namespace lettuce

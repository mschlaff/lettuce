#include "lettuce/ekf.hpp"

#include <cmath>

namespace lettuce {

namespace {

// Process noise spectral densities (per second). Position and altitude get
// a little extra for model mismatch; wind wanders; biases barely move.
constexpr double kQPos = 0.02;       // m^2/s
constexpr double kQWind = 0.04;     // (m/s)^2/s, mean wind; chosen by Monte Carlo (see README)
constexpr double kQHeadingBias = 1e-7;  // rad^2/s
constexpr double kQBaroBias = 0.01;  // m^2/s
// Gust model the filter is designed for: typical strength and how long a gust lasts.
constexpr double kGustSigma = 1.5;   // m/s
constexpr double kGustTau = 3.0;     // s

}  // namespace

NavEkf::NavEkf(const SensorConfig& s, const Vec3& startPos)
    : rGpsPos_(s.gpsPosSigma * s.gpsPosSigma),
      rGpsAlt_(s.gpsAltSigma * s.gpsAltSigma),
      rVel_(s.gpsVelSigma * s.gpsVelSigma),
      rBaro_(s.baroSigma * s.baroSigma),
      headingSigma_(deg2rad(s.headingSigmaDeg)),
      airspeedSigma_(s.airspeedSigma),
      attitudeSigma_(deg2rad(s.attitudeSigmaDeg)) {
    // Start at the (surveyed) launch point with no wind or bias knowledge.
    x_[E] = startPos.x;
    x_[Nn] = startPos.y;
    x_[H] = startPos.z;
    P_[E][E] = 9.0;
    P_[Nn][Nn] = 9.0;
    P_[H][H] = 9.0;
    P_[WE][WE] = 25.0;
    P_[WN][WN] = 25.0;
    P_[BH][BH] = deg2rad(5.0) * deg2rad(5.0);
    P_[BB][BB] = 25.0;
    P_[GE][GE] = kGustSigma * kGustSigma;
    P_[GN][GN] = kGustSigma * kGustSigma;
}

void NavEkf::predict(double va, double psiMeasured, double gamma, double dt) {
    const double psi = psiMeasured - x_[BH];
    const double c = va * std::cos(gamma);
    const double sinPsi = std::sin(psi);
    const double cosPsi = std::cos(psi);

    const double decay = std::exp(-dt / kGustTau);
    x_[E] += (c * sinPsi + x_[WE] + x_[GE]) * dt;
    x_[Nn] += (c * cosPsi + x_[WN] + x_[GN]) * dt;
    x_[H] += va * std::sin(gamma) * dt;
    x_[GE] *= decay;
    x_[GN] *= decay;

    // F = I + A dt, with A the Jacobian of the continuous model.
    double F[N][N] = {};
    for (int i = 0; i < N; ++i) F[i][i] = 1.0;
    F[E][WE] = dt;
    F[E][BH] = -c * cosPsi * dt;   // d/db sin(psiM - b) = -cos(psi)
    F[Nn][WN] = dt;
    F[Nn][BH] = c * sinPsi * dt;   // d/db cos(psiM - b) = +sin(psi)
    F[E][GE] = dt;
    F[Nn][GN] = dt;
    F[GE][GE] = decay;
    F[GN][GN] = decay;

    // P = F P F^T + Q
    double FP[N][N];
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) {
            double sum = 0.0;
            for (int k = 0; k < N; ++k) sum += F[i][k] * P_[k][j];
            FP[i][j] = sum;
        }
    }
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) {
            double sum = 0.0;
            for (int k = 0; k < N; ++k) sum += FP[i][k] * F[j][k];
            P_[i][j] = sum;
        }
    }

    // Noisy airspeed and heading inputs move the position each step.
    const double inputVar = (airspeedSigma_ * airspeedSigma_ +
                             va * va * headingSigma_ * headingSigma_) * dt * dt;
    const double altVar = va * va * attitudeSigma_ * attitudeSigma_ * dt * dt;
    P_[E][E] += kQPos * dt + inputVar;
    P_[Nn][Nn] += kQPos * dt + inputVar;
    P_[H][H] += kQPos * dt + altVar;
    P_[WE][WE] += kQWind * dt;
    P_[WN][WN] += kQWind * dt;
    P_[BH][BH] += kQHeadingBias * dt;
    P_[BB][BB] += kQBaroBias * dt;
    // Discrete Gauss-Markov: keeps the gust variance at kGustSigma^2 in steady state.
    const double gustQ = kGustSigma * kGustSigma * (1.0 - decay * decay);
    P_[GE][GE] += gustQ;
    P_[GN][GN] += gustQ;
}

void NavEkf::fuse(const double* h, double innovation, double r) {
    // Scalar Kalman update: S = H P H^T + R, K = P H^T / S.
    double pht[N];
    for (int i = 0; i < N; ++i) {
        double sum = 0.0;
        for (int j = 0; j < N; ++j) sum += P_[i][j] * h[j];
        pht[i] = sum;
    }
    double s = r;
    for (int i = 0; i < N; ++i) s += h[i] * pht[i];

    for (int i = 0; i < N; ++i) x_[i] += pht[i] / s * innovation;
    // P = P - K H P, where H P = (P H^T)^T because P is symmetric.
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) P_[i][j] -= pht[i] / s * pht[j];
    }
    // Keep P exactly symmetric against rounding.
    for (int i = 0; i < N; ++i) {
        for (int j = i + 1; j < N; ++j) {
            const double avg = 0.5 * (P_[i][j] + P_[j][i]);
            P_[i][j] = avg;
            P_[j][i] = avg;
        }
    }
}

NavState NavEkf::update(const SensorReadings& r, double dt) {
    if (hasPrev_) predict(prev_.airspeed, prev_.heading, prev_.gamma, dt);
    prev_ = r;
    hasPrev_ = true;

    if (r.hasBaro) {
        double h[N] = {};
        h[H] = 1.0;
        h[BB] = 1.0;
        fuse(h, r.baroAlt - (x_[H] + x_[BB]), rBaro_);
    }

    if (r.hasGps) {
        double h[N] = {};
        h[E] = 1.0;
        fuse(h, r.gpsPos.x - x_[E], rGpsPos_);

        h[E] = 0.0;
        h[Nn] = 1.0;
        fuse(h, r.gpsPos.y - x_[Nn], rGpsPos_);

        h[Nn] = 0.0;
        h[H] = 1.0;
        fuse(h, r.gpsPos.z - x_[H], rGpsAlt_);

        // Velocity: the prediction uses the noisy airspeed and heading, so
        // their noise is added to the GPS velocity noise.
        const double rVel = rVel_ + airspeedSigma_ * airspeedSigma_ +
                            r.airspeed * r.airspeed * headingSigma_ * headingSigma_;
        const double c = r.airspeed * std::cos(r.gamma);

        double hv[N] = {};
        double psi = r.heading - x_[BH];
        hv[WE] = 1.0;
        hv[GE] = 1.0;
        hv[BH] = -c * std::cos(psi);
        fuse(hv, r.gpsVelE - (c * std::sin(psi) + x_[WE] + x_[GE]), rVel);

        psi = r.heading - x_[BH];
        hv[WE] = 0.0;
        hv[GE] = 0.0;
        hv[WN] = 1.0;
        hv[GN] = 1.0;
        hv[BH] = c * std::sin(psi);
        fuse(hv, r.gpsVelN - (c * std::cos(psi) + x_[WN] + x_[GN]), rVel);
    }

    NavState n;
    n.pos = {x_[E], x_[Nn], x_[H]};
    const double psi = wrapPi(r.heading - x_[BH]);
    const double c = r.airspeed * std::cos(r.gamma);
    n.velE = c * std::sin(psi) + x_[WE] + x_[GE];
    n.velN = c * std::cos(psi) + x_[WN] + x_[GN];
    n.heading = psi;
    n.airspeed = r.airspeed;
    n.gamma = r.gamma;
    n.bank = r.bank;
    n.windE = x_[WE] + x_[GE];   // current wind: mean plus gust
    n.windN = x_[WN] + x_[GN];
    n.sigE = std::sqrt(P_[E][E]);
    n.sigN = std::sqrt(P_[Nn][Nn]);
    n.corrEN = P_[E][Nn] / (n.sigE * n.sigN);
    return n;
}

}  // namespace lettuce

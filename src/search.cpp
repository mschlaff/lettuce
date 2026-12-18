#include "lettuce/search.hpp"

#include <algorithm>
#include <cmath>

#include "lettuce/rng.hpp"

namespace lettuce {

namespace {
constexpr double kStripOverlap = 0.8;    // strip spacing, as a share of the view's width
constexpr double kChuteDelay = 1.0;      // s
constexpr double kFreeFallSpeed = 50.0;  // m/s, terminal speed before the parachute opens
constexpr double kChuteSpeed = 6.0;      // m/s, and under it
constexpr double kPredictDt = 0.01;      // s

double vfov(const CameraConfig& c) {
    return 2.0 * std::atan(std::tan(deg2rad(c.hfovDeg) / 2.0) * c.heightPx / c.widthPx);
}
}  // namespace

double searchSwath(const CameraConfig& c, double altitude) {
    const double slant = (altitude - c.groundAlt) / std::sin(deg2rad(kIdleDepressionDeg));
    return 2.0 * slant * std::tan(deg2rad(c.hfovDeg) / 2.0);
}

double searchLookAhead(const CameraConfig& c, double altitude) {
    return (altitude - c.groundAlt) / std::tan(deg2rad(kIdleDepressionDeg) + vfov(c) / 2.0);
}

std::vector<Strip> searchStrips(const MissionSpec& m) {
    const std::vector<Waypoint>& ps = m.waypoints;
    double loE = ps[0].pos.x, hiE = loE, loN = ps[0].pos.y, hiN = loN;
    for (const Waypoint& w : ps) {
        loE = std::min(loE, w.pos.x);
        hiE = std::max(hiE, w.pos.x);
        loN = std::min(loN, w.pos.y);
        hiN = std::max(hiN, w.pos.y);
    }
    // Strips run along the longer side (fewer turns). u runs along a strip, v across.
    const bool north = hiN - loN >= hiE - loE;
    const double loV = north ? loE : loN, hiV = north ? hiE : hiN;
    const double alt = m.search.altitude, look = searchLookAhead(m.sim.camera, alt);
    const double speed = m.aircraft.cruiseSpeed;
    const double radius = speed * speed / (kGravity * std::tan(0.8 * m.aircraft.maxBankRad));
    const int n = std::max(1, static_cast<int>(std::ceil((hiV - loV) / (kStripOverlap * searchSwath(m.sim.camera, alt)))));
    const double width = (hiV - loV) / n;
    std::vector<Strip> strips;
    for (int i = 0; i < n; ++i) {
        // How far the area reaches along this strip: its edges, cut off at the strip's sides.
        const double v0 = loV + i * width, v1 = v0 + width;
        double lo = 1e18, hi = -1e18;
        for (std::size_t k = 0; k < ps.size(); ++k) {
            const Vec3& p = ps[k].pos;
            const Vec3& q = ps[(k + 1) % ps.size()].pos;
            double pu = north ? p.y : p.x, pv = north ? p.x : p.y;
            double qu = north ? q.y : q.x, qv = north ? q.x : q.y;
            if (pv > qv) {
                std::swap(pu, qu);
                std::swap(pv, qv);
            }
            if (qv < v0 || pv > v1) continue;
            const double slope = qv > pv ? (qu - pu) / (qv - pv) : 0.0;
            const double u0 = pv < v0 ? pu + slope * (v0 - pv) : pu;
            const double u1 = qv > v1 ? pu + slope * (v1 - pv) : qu;
            lo = std::min({lo, u0, u1});
            hi = std::max({hi, u0, u1});
        }
        const double v = v0 + 0.5 * width;
        // Room at each end to finish the turn before the view reaches the area.
        lo -= look + radius;
        hi += look + radius;
        Strip s;
        s.a = north ? Vec3{v, lo, alt} : Vec3{lo, v, alt};
        s.b = north ? Vec3{v, hi, alt} : Vec3{hi, v, alt};
        s.mid = (s.a + s.b) * 0.5;
        strips.push_back(s);
    }
    return strips;
}

bool insideArea(const std::vector<Waypoint>& ps, double e, double n) {
    bool in = false;
    for (std::size_t i = 0, j = ps.size() - 1; i < ps.size(); j = i++) {
        const Vec3 &a = ps[i].pos, &b = ps[j].pos;
        if ((a.y > n) != (b.y > n) && e < (b.x - a.x) * (n - a.y) / (b.y - a.y) + a.x) in = !in;
    }
    return in;
}

Vec3 searchTruth(const MissionSpec& m) {
    const std::vector<Waypoint>& ps = m.waypoints;
    double loE = ps[0].pos.x, hiE = loE, loN = ps[0].pos.y, hiN = loN;
    for (const Waypoint& w : ps) {
        loE = std::min(loE, w.pos.x);
        hiE = std::max(hiE, w.pos.x);
        loN = std::min(loN, w.pos.y);
        hiN = std::max(hiN, w.pos.y);
    }
    Rng rng(m.sim.sensors.seed ^ 0x5EA2C4u);
    for (int i = 0; i < 1000; ++i) {
        const double e = loE + (hiE - loE) * rng.uniform();
        const double n = loN + (hiN - loN) * rng.uniform();
        if (insideArea(ps, e, n)) return {e, n, m.sim.camera.groundAlt};
    }
    return {ps[0].pos.x, ps[0].pos.y, m.sim.camera.groundAlt};  // a sliver of an area: a corner of it
}

double subjectSize(const std::string& subject) { return subject == "campsite" ? 3.0 : 1.7; }

double spotChance(double pixels) { return clamp((pixels - 4.0) / 40.0, 0.0, 1.0); }

void Package::step(const Vec3& wind, double dt) {
    const double vt = age < kChuteDelay ? kFreeFallSpeed : kChuteSpeed;
    const Vec3 air = vel - wind;
    const double speed = std::sqrt(air.x * air.x + air.y * air.y + air.z * air.z);
    vel = vel + (Vec3{0.0, 0.0, -kGravity} - air * (kGravity * speed / (vt * vt))) * dt;
    pos = pos + vel * dt;
    age += dt;
}

Vec3 predictLanding(const Vec3& pos, const Vec3& vel, const Vec3& wind, double ground) {
    Package p{pos, vel};
    while (p.pos.z > ground) p.step(wind, kPredictDt);
    return p.pos;
}

}  // namespace lettuce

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
constexpr int kSectors = 16;             // directions trees hide things from, or not
constexpr double kCanopyGap = 0.4;       // share of the ground visible through trees from straight above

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

struct Bounds {
    double loE, hiE, loN, hiN;
};
static Bounds bounds(const std::vector<Waypoint>& ps) {
    Bounds b{ps[0].pos.x, ps[0].pos.x, ps[0].pos.y, ps[0].pos.y};
    for (const Waypoint& w : ps) {
        b.loE = std::min(b.loE, w.pos.x);
        b.hiE = std::max(b.hiE, w.pos.x);
        b.loN = std::min(b.loN, w.pos.y);
        b.hiN = std::max(b.hiN, w.pos.y);
    }
    return b;
}

static void addSweep(const MissionSpec& m, int sweep, std::vector<Strip>& strips) {
    const std::vector<Waypoint>& ps = m.waypoints;
    const auto [loE, hiE, loN, hiN] = bounds(ps);
    // Strips run along the longer side first (fewer turns). u runs along a strip, v across.
    const bool north = (hiN - loN >= hiE - loE) == (sweep == 0);
    const double loV = north ? loE : loN, hiV = north ? hiE : hiN;
    const double alt = m.search.altitude, look = searchLookAhead(m.sim.camera, alt);
    const double speed = m.aircraft.cruiseSpeed;
    const double radius = speed * speed / (kGravity * std::tan(0.8 * m.aircraft.maxBankRad));
    const int n = std::max(1, static_cast<int>(std::ceil((hiV - loV) / (kStripOverlap * searchSwath(m.sim.camera, alt)))));
    const double width = (hiV - loV) / n;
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
        s.sweep = sweep;
        strips.push_back(s);
    }
}

std::vector<Strip> searchStrips(const MissionSpec& m) {
    std::vector<Strip> strips;
    addSweep(m, 0, strips);
    addSweep(m, 1, strips);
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

SearchScene searchScene(const MissionSpec& m) {
    const std::vector<Waypoint>& ps = m.waypoints;
    const auto [loE, hiE, loN, hiN] = bounds(ps);
    const double width = hiE - loE, height = hiN - loN;
    Rng rng(m.sim.sensors.seed ^ 0x5EA2C4u);
    auto somewhere = [&, loE = loE, loN = loN]() {
        for (int i = 0; i < 1000; ++i) {
            const double e = loE + width * rng.uniform();
            const double n = loN + height * rng.uniform();
            if (insideArea(ps, e, n)) return Vec3{e, n, m.sim.camera.groundAlt};
        }
        return Vec3{ps[0].pos.x, ps[0].pos.y, m.sim.camera.groundAlt};  // a sliver of an area: a corner of it
    };
    SearchScene s;
    s.size = m.search.subject == "campsite" ? 3.0 : 1.7;
    s.objects.push_back(somewhere());
    // Randomly placed patches overlap: this much total area leaves 1 - trees of the ground open.
    double left = -std::log(1.0 - m.search.trees) * width * height;
    while (left > 1e-6) {
        const double r = (0.04 + 0.08 * rng.uniform()) * std::sqrt(width * height);
        const double e = loE + width * rng.uniform();
        const double n = loN + height * rng.uniform();
        s.woods.push_back({e, n, r});
        left -= kPi * r * r;
    }
    for (int i = 0; i < m.search.lookalikes; ++i) s.objects.push_back(somewhere());
    for (const Vec3& o : s.objects) {
        std::vector<double> open;
        for (const Wood& w : s.woods) {
            if (open.empty() && (o.x - w.e) * (o.x - w.e) + (o.y - w.n) * (o.y - w.n) <= w.r * w.r) {
                for (int k = 0; k < kSectors; ++k) open.push_back(rng.uniform());
            }
        }
        s.canopy.push_back(open);
    }
    return s;
}

double SearchScene::spotChance(const CameraConfig& c, std::size_t i, const Vec3& from) const {
    const Vec3 d = from - objects[i];
    const double range = d.norm();
    if (!canopy[i].empty()) {
        const double turn = (std::atan2(d.x, d.y) + kPi) / (2.0 * kPi);
        const int k = std::min(kSectors - 1, static_cast<int>(turn * kSectors));
        // A longer path through the leaves at a shallower angle leaves fewer gaps.
        if (canopy[i][static_cast<std::size_t>(k)] >= std::pow(kCanopyGap, range / d.z)) return 0.0;
    }
    return clamp((size * focalPx(c) / range - 4.0) / 40.0, 0.0, 1.0);
}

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

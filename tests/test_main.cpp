// Minimal self-contained test runner (no external dependencies).

#include <algorithm>
#include <cmath>
#include <functional>
#include <iostream>
#include <string>
#include <vector>

#include "lettuce/camera.hpp"
#include "lettuce/mission.hpp"
#include "lettuce/sim.hpp"
#include "lettuce/team.hpp"

using namespace lettuce;

namespace {

int g_failures = 0;

#define CHECK(cond)                                                             \
    do {                                                                        \
        if (!(cond)) {                                                          \
            std::cerr << "  FAIL " << __FILE__ << ':' << __LINE__ << "  " #cond \
                      << '\n';                                                  \
            ++g_failures;                                                       \
        }                                                                       \
    } while (0)

struct TestCase {
    std::string name;
    std::function<void()> fn;
};

std::vector<TestCase>& registry() {
    static std::vector<TestCase> tests;
    return tests;
}

struct Register {
    Register(const char* name, std::function<void()> fn) { registry().push_back({name, std::move(fn)}); }
};

#define TEST(name)                                  \
    void name();                                    \
    const Register reg_##name(#name, name);         \
    void name()

// The survey box with noisy sensors and wind, or on the truth.
SimResult flyDemo(bool pathFollowing, bool sensors, double windE, double windN) {
    MissionSpec m = MissionSpec::demo();
    m.guidance.pathFollowing = pathFollowing;
    m.sim.sensors.enabled = sensors;
    m.windSpeed = std::hypot(windE, windN);
    m.windFromDeg = std::fmod(rad2deg(std::atan2(windE, windN)) + 180.0 + 360.0, 360.0);
    return buildSimulation(m).run();
}

TEST(estimator_keeps_the_mission_on_track) {
    const SimResult truth = flyDemo(true, false, 6.0, -3.0);
    const SimResult est = flyDemo(true, true, 6.0, -3.0);
    CHECK(est.missionComplete);
    CHECK(est.maxEstError < 5.0);
    CHECK(est.rmsCrossTrack < truth.rmsCrossTrack + 5.0);
}

TEST(camera_locates_targets_in_flight) {
    MissionSpec m = MissionSpec::demo();
    // With perfect navigation, only pixel and encoder noise are left: decimeters.
    MissionSpec ideal = m;
    ideal.sim.sensors.enabled = false;
    const SimResult perfect = buildSimulation(ideal).run();
    for (const LocatedTarget& l : perfect.located) CHECK(l.located && l.error < 0.5);
    // With the EKF, heading, attitude and altitude errors come through, and
    // grow with range. Still far better than the report it started from.
    const SimResult r = buildSimulation(m).run();
    CHECK(r.located.size() == m.waypoints.size() && !r.located.empty());
    double sum = 0.0;
    for (const LocatedTarget& l : r.located) {
        CHECK(l.located && l.sightings >= 20);
        CHECK(l.error < l.cueError);
        sum += l.error;
        std::printf("  target %.0f m off when reported, located to %.1f m from %d sightings\n", l.cueError, l.error, l.sightings);
    }
    CHECK(sum / static_cast<double>(r.located.size()) < 4.0);
    // Corners are smooth: the camera goes to the next target as soon as a
    // waypoint is reached, in one easy swing. The picture never turns fast,
    // the horizon stays level, and the gimbal never points backwards. Flown
    // high too, where the camera looks almost straight down at each waypoint.
    for (const double climb : {0.0, 900.0}) {
        MissionSpec flight = m;
        flight.startPos.z += climb;
        for (Waypoint& w : flight.waypoints) w.pos.z += climb;
        Simulation sim = buildSimulation(flight);
        double worstRate = 0.0, worstTilt = 0.0, worstPan = 0.0;
        bool lookedBack = false, first = true;
        Quat last;
        sim.setObserver([&](const Frame& f) {
            const Quat cam = cameraQuat(attitudeQuat(f.state.heading, f.state.gamma, f.state.bank), f.camPan, f.camTilt, f.camRoll);
            if (!first) {
                const Vec3 a = last.rotate({0, 0, 1}), b = cam.rotate({0, 0, 1});
                worstRate = std::max(worstRate, std::atan2(a.cross(b).norm(), a.dot(b)) / 0.02);
            }
            worstTilt = std::max(worstTilt, std::abs(std::asin(cam.rotate({1, 0, 0}).z)));
            worstPan = std::max(worstPan, std::abs(f.camPan));
            if (f.waypointIndex > 0 && f.waypointIndex < 4 && f.time > 45.0 && f.camAim == 0) lookedBack = true;
            last = cam;
            first = false;
        });
        sim.run();
        std::printf("  picture turns at most %.0f deg/s, horizon within %.1f deg of level, gimbal pans at most %.0f deg\n",
                    rad2deg(worstRate), rad2deg(worstTilt), rad2deg(worstPan));
        CHECK(worstRate < deg2rad(35.0));
        CHECK(worstTilt < deg2rad(2.0));
        CHECK(worstPan < deg2rad(90.0));
        CHECK(!lookedBack);
    }
    // The picture doesn't shake: while the camera watches a target, with
    // sensor noise and gusts, the target moves smoothly across the image.
    // Second differences of its pixel at 10 Hz (the replay rate); the median
    // leaves out the deliberate swings between targets and overhead.
    {
        MissionSpec gusty = m;
        gusty.sim.environment.gustSigma = 2.0;
        Simulation sim = buildSimulation(gusty);
        std::vector<Vec3> cues;
        for (const Waypoint& w : gusty.waypoints) cues.push_back(w.pos);
        const std::vector<Vec3> truth = cameraTruth(cues, gusty.sim.camera, gusty.sim.sensors.seed);
        const CameraConfig& cc = gusty.sim.camera;
        std::vector<Pixel> last;
        std::vector<double> shake;
        int lastAim = -1;
        long k = 0;
        sim.setObserver([&](const Frame& f) {
            if (k++ % 5 != 0) return;
            const Quat body = attitudeQuat(f.state.heading, f.state.gamma, f.state.bank);
            Pixel px;
            if (f.camAim < 0 || f.camAim != lastAim ||
                !projectToPixel(cc, f.state.pos, cameraQuat(body, f.camPan, f.camTilt, f.camRoll), truth[static_cast<std::size_t>(f.camAim)], px)) {
                last.clear();
            } else {
                last.push_back(px);
                if (last.size() > 3) last.erase(last.begin());
                if (last.size() == 3)
                    shake.push_back(std::hypot(last[2].u - 2.0 * last[1].u + last[0].u, last[2].v - 2.0 * last[1].v + last[0].v));
            }
            lastAim = f.camAim;
        });
        sim.run();
        CHECK(shake.size() > 500);
        std::sort(shake.begin(), shake.end());
        const double median = shake.empty() ? 1e9 : shake[shake.size() / 2];
        std::printf("  picture shake while watching a target: %.2f px median\n", median);
        CHECK(median < 2.0);
    }
    // Turning the camera off changes nothing else about the flight.
    MissionSpec off = m;
    off.sim.camera.enabled = false;
    const SimResult r2 = buildSimulation(off).run();
    CHECK(r2.located.empty());
    CHECK(r2.time == r.time && r2.maxEstError == r.maxEstError);
    // A team pools its sightings.
    const TeamResult t = TeamSimulation(MissionSpec::teamDemo(3)).run();
    CHECK(t.located.size() == 8);
    for (const LocatedTarget& l : t.located) CHECK(l.located && l.error < l.cueError);
}

TEST(team_takes_over_targets_when_an_aircraft_drops_out) {
    for (Fault::Type type : {Fault::Type::EngineOut, Fault::Type::LinkLoss}) {
        MissionSpec m = MissionSpec::teamDemo(3);
        Fault f{type, 40.0, 0.0};
        f.vehicle = 2;
        m.sim.faults.push_back(f);
        const TeamResult r = TeamSimulation(m).run();
        CHECK(r.allVisited());
        CHECK(r.reallocations > 0);
        CHECK(std::count(r.visitedBy.begin(), r.visitedBy.end(), 1) < 3);  // UAV-2 didn't finish its share
    }
}

}  // namespace

int main() {
    int failedTests = 0;
    for (const auto& t : registry()) {
        const int before = g_failures;
        t.fn();
        const bool ok = g_failures == before;
        if (!ok) ++failedTests;
        std::cout << (ok ? "[ PASS ] " : "[ FAIL ] ") << t.name << '\n';
    }
    std::cout << '\n' << registry().size() - failedTests << '/' << registry().size() << " tests passed\n";
    return failedTests == 0 ? 0 : 1;
}

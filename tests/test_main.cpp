// Minimal self-contained test runner (no external dependencies).

#include <algorithm>
#include <cmath>
#include <functional>
#include <iostream>
#include <string>
#include <vector>

#include <sstream>

#include "lettuce/camera.hpp"
#include "lettuce/ekf.hpp"
#include "lettuce/json.hpp"
#include "lettuce/mission.hpp"
#include "lettuce/montecarlo.hpp"
#include "lettuce/replay.hpp"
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

#define CHECK_NEAR(a, b, tol) CHECK(std::abs((a) - (b)) <= (tol))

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

// ---------- math ----------

TEST(wrapPi_wraps_to_short_way) {
    CHECK_NEAR(wrapPi(deg2rad(190.0)), deg2rad(-170.0), 1e-9);
    CHECK_NEAR(wrapPi(deg2rad(-190.0)), deg2rad(170.0), 1e-9);
    CHECK_NEAR(wrapPi(deg2rad(45.0)), deg2rad(45.0), 1e-9);
}

TEST(quat_rotates_vector_about_z) {
    const Quat q = Quat::fromAxisAngle({0, 0, 1}, kPi / 2.0);
    const Vec3 v = q.rotate({1, 0, 0});
    CHECK_NEAR(v.x, 0.0, 1e-9);
    CHECK_NEAR(v.y, 1.0, 1e-9);
    CHECK_NEAR(v.z, 0.0, 1e-9);
}

TEST(attitude_nose_points_along_heading) {
    AircraftState s;
    s.heading = deg2rad(90.0);  // due East
    Aircraft ac({}, s);
    const Vec3 nose = ac.attitude().rotate({1, 0, 0});
    CHECK_NEAR(nose.x, 1.0, 1e-9);
    CHECK_NEAR(nose.y, 0.0, 1e-9);

    ac.state().heading = 0.0;   // due North, climbing 10 deg
    ac.state().gamma = deg2rad(10.0);
    const Vec3 nose2 = ac.attitude().rotate({1, 0, 0});
    CHECK_NEAR(nose2.y, std::cos(deg2rad(10.0)), 1e-9);
    CHECK_NEAR(nose2.z, std::sin(deg2rad(10.0)), 1e-9);
}

// ---------- PID ----------

TEST(pid_proportional_only) {
    Pid pid({2.0, 0.0, 0.0});
    CHECK_NEAR(pid.update(3.0, 0.0, 0.1), 6.0, 1e-12);
}

TEST(pid_output_is_clamped) {
    Pid pid({10.0, 0.0, 0.0, -1.0, 1.0});
    CHECK_NEAR(pid.update(5.0, 0.0, 0.1), 1.0, 1e-12);
    CHECK_NEAR(pid.update(-5.0, 0.0, 0.1), -1.0, 1e-12);
}

TEST(pid_anti_windup_stops_integrating_when_saturated) {
    Pid pid({1.0, 1.0, 0.0, -1.0, 1.0});
    for (int i = 0; i < 1000; ++i) pid.update(10.0, 0.0, 0.1);
    CHECK(pid.integral() < 1.0);  // without anti-windup this would be ~1000
}

// ---------- dynamics ----------

TEST(level_flight_holds_altitude_and_heading) {
    AircraftState s;
    s.pos = {0, 0, 100};
    s.airspeed = 30.0;
    Aircraft ac({}, s);
    // Throttle that exactly balances drag at 30 m/s.
    ControlInputs u;
    u.throttle = dragForce(ac.params(), 30.0, 0.0, 0.0) / ac.params().maxThrustN;
    for (int i = 0; i < 1000; ++i) ac.step(u, 0.01);
    CHECK_NEAR(ac.state().pos.z, 100.0, 1e-6);
    CHECK_NEAR(ac.state().airspeed, 30.0, 1e-6);
    CHECK_NEAR(ac.state().pos.y, 300.0, 1e-3);  // 10 s north at 30 m/s
}

TEST(coordinated_turn_matches_theory) {
    AircraftState s;
    s.airspeed = 30.0;
    s.bank = deg2rad(30.0);
    Aircraft ac({}, s);
    ControlInputs u;
    u.bankCmd = s.bank;
    u.throttle = dragForce(ac.params(), 30.0, s.bank, 0.0) / ac.params().maxThrustN;
    const double expectedRate = kGravity * std::tan(s.bank) / s.airspeed;
    ac.step(u, 1.0);
    CHECK_NEAR(ac.state().heading, expectedRate * 1.0, 1e-6);
}

TEST(rk4_drifts_less_than_euler_in_a_circle) {
    // Constant-bank circle: the exact path closes on itself every orbit.
    auto radialError = [](Integrator method) {
        AircraftState s;
        s.airspeed = 30.0;
        s.bank = deg2rad(30.0);
        Aircraft ac({}, s);
        ControlInputs u;
        u.bankCmd = s.bank;
        u.throttle = dragForce(ac.params(), 30.0, s.bank, 0.0) / ac.params().maxThrustN;
        const double radius = 30.0 * 30.0 / (kGravity * std::tan(s.bank));
        const Vec3 center{radius, 0.0, 0.0};  // turning right from heading North
        for (int i = 0; i < 6000; ++i) ac.step(u, 0.05, method);
        return std::abs((ac.state().pos - center).normXY() - radius);
    };
    CHECK(radialError(Integrator::RK4) < radialError(Integrator::Euler));
}

TEST(camera_projection_matches_hand_geometry) {
    CameraConfig c;
    const Vec3 pos{0, 0, 100};
    Pixel px;
    Vec3 g;
    const Quat level = attitudeQuat(0.0, 0.0, 0.0);  // heading north, wings level
    const Pixel centre{0.5 * c.widthPx, 0.5 * c.heightPx};
    // Lens 45 deg down, straight ahead: the image centre is 100 m north.
    CHECK(pixelToGround(c, pos, cameraQuat(level, 0.0, deg2rad(45.0)), centre, 0.0, g));
    CHECK_NEAR(g.x, 0.0, 1e-9);
    CHECK_NEAR(g.y, 100.0, 1e-9);
    // Panned 90 deg right: 100 m east.
    CHECK(pixelToGround(c, pos, cameraQuat(level, deg2rad(90.0), deg2rad(45.0)), centre, 0.0, g));
    CHECK_NEAR(g.x, 100.0, 1e-9);
    CHECK_NEAR(g.y, 0.0, 1e-9);
    // Heading east, straight ahead: east.
    CHECK(pixelToGround(c, pos, cameraQuat(attitudeQuat(kPi / 2.0, 0.0, 0.0), 0.0, deg2rad(45.0)), centre, 0.0, g));
    CHECK_NEAR(g.x, 100.0, 1e-9);
    // Looking straight down: right wing down tips the lens left (west),
    // nose up tips it forward (north): the belly faces ahead.
    CHECK(pixelToGround(c, pos, cameraQuat(attitudeQuat(0.0, 0.0, deg2rad(10.0)), 0.0, deg2rad(90.0)), centre, 0.0, g));
    CHECK_NEAR(g.x, -100.0 * std::tan(deg2rad(10.0)), 1e-9);
    CHECK(pixelToGround(c, pos, cameraQuat(attitudeQuat(0.0, deg2rad(5.0), 0.0), 0.0, deg2rad(90.0)), centre, 0.0, g));
    CHECK_NEAR(g.y, 100.0 * std::tan(deg2rad(5.0)), 1e-9);
    // Looking down, heading north: east is right in the image, north is up.
    const Quat down = cameraQuat(level, 0.0, deg2rad(90.0));
    CHECK(projectToPixel(c, pos, down, {10, 0, 0}, px) && px.u > centre.u && std::abs(px.v - centre.v) < 1e-9);
    CHECK(projectToPixel(c, pos, down, {0, 10, 0}, px) && px.v < centre.v);
    // Half the field of view off to the side lands on the image edge.
    CHECK(projectToPixel(c, pos, cameraQuat(level, 0.0, 0.0), {99.0 * std::tan(deg2rad(c.hfovDeg / 2.0)), 99.0, 100.0}, px) == false ||
          px.u > c.widthPx - 2);
    // Behind the lens: not in the image.
    CHECK(!projectToPixel(c, pos, cameraQuat(level, 0.0, 0.0), {0, -100, 100}, px));
}

TEST(camera_pixels_round_trip_through_the_ground_for_any_pose) {
    CameraConfig c;
    Rng rng(42);
    double worst = 0.0, worstAim = 0.0;
    for (int i = 0; i < 2000; ++i) {
        const Vec3 pos{200.0 * (2.0 * rng.uniform() - 1.0), 200.0 * (2.0 * rng.uniform() - 1.0), 50.0 + 500.0 * rng.uniform()};
        const Quat body = attitudeQuat(2.0 * kPi * rng.uniform(), deg2rad(16.0 * rng.uniform() - 8.0),
                                       deg2rad(70.0 * rng.uniform() - 35.0));
        // Point the gimbal at a random ground point: it lands in the image centre.
        const Vec3 aim{pos.x + 1500.0 * (2.0 * rng.uniform() - 1.0), pos.y + 1500.0 * (2.0 * rng.uniform() - 1.0), 0.0};
        double pan = 0.0, tilt = 0.0;
        pointGimbal(body, pos, aim, pan, tilt);
        const Quat cam = cameraQuat(body, pan, tilt);
        Pixel px;
        if (tilt > deg2rad(-19.0) && projectToPixel(c, pos, cam, aim, px)) {
            worstAim = std::max(worstAim, std::hypot(px.u - 0.5 * c.widthPx, px.v - 0.5 * c.heightPx));
        }
        // Any pixel that sees the ground projects back to itself.
        const Pixel p{c.widthPx * rng.uniform(), c.heightPx * rng.uniform()};
        Vec3 g;
        if (!pixelToGround(c, pos, cam, p, 0.0, g)) continue;
        Pixel back;
        CHECK(projectToPixel(c, pos, cam, g, back) || p.u > c.widthPx - 1e-6 || p.v > c.heightPx - 1e-6);
        worst = std::max(worst, std::hypot(back.u - p.u, back.v - p.v));
    }
    std::printf("  worst round trip %.2g px, worst aim %.2g px\n", worst, worstAim);
    CHECK(worst < 1e-6);
    CHECK(worstAim < 1e-6);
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

TEST(airframe_matches_published_altius_600_figures) {
    // Published: 12.25 kg, 2.54 m span, ~3.5 h endurance and ~375 km range
    // (so ~30 m/s cruise). The aerodynamics are estimates sized to these.
    const AircraftParams p;
    const double endurance = p.energyWh * 3600.0 / levelPower(p, p.cruiseSpeed);
    CHECK_NEAR(endurance / 3600.0, 3.5, 0.05);
    CHECK_NEAR(endurance * p.cruiseSpeed / 1000.0, 375.0, 10.0);
    // Sensible small-UAV aerodynamics: L/D ~13 at cruise, ~16 at glide speed,
    // and turning costs drag (more lift needed).
    const double weight = p.massKg * kGravity;
    CHECK(weight / dragForce(p, 30.0, 0.0, 0.0) > 12.0 && weight / dragForce(p, 30.0, 0.0, 0.0) < 15.0);
    CHECK(weight / dragForce(p, 24.0, 0.0, 0.0) > 15.0);
    CHECK(dragForce(p, 30.0, deg2rad(35.0), 0.0) > dragForce(p, 30.0, 0.0, 0.0));
    // Enough thrust to climb at ~4 m/s at cruise.
    const double climb = (p.maxThrustN - dragForce(p, 30.0, 0.0, 0.0)) / weight * 30.0;
    CHECK(climb > 3.5 && climb < 6.0);
}

TEST(running_out_of_energy_ends_in_a_glide) {
    MissionSpec m = MissionSpec::demo();
    m.aircraft.energyWh = 15.0;            // about 1.8 minutes of cruise
    m.failsafe.energyReserveS = 0.0;       // and no low-energy return, so it runs dry
    m.failsafe.energyMargin = 1.0;
    m.waypoints = {{{0.0, 20000.0, 120.0}, 30.0}};
    const SimResult r = buildSimulation(m).run();
    CHECK(r.outcome == Outcome::ForcedLanding);
    CHECK(r.energyLeft == 0.0);
    bool out = false;
    for (const SimEvent& e : r.events) out = out || e.text == "Out of energy: gliding toward home";
    CHECK(out);
}

TEST(low_energy_turns_for_home_in_time) {
    // A mission longer than the energy allows: the aircraft turns back and
    // gets home with its reserve instead of running dry on the way out.
    MissionSpec m = MissionSpec::demo();
    m.aircraft.energyWh = 120.0;           // about 14 minutes of cruise
    m.waypoints = {{{0.0, 30000.0, 120.0}, 30.0}};
    const SimResult r = buildSimulation(m).run();
    CHECK(r.outcome == Outcome::ReturnedToLaunch);
    CHECK(r.energyLeft > 0.0);
    bool low = false;
    for (const SimEvent& e : r.events) low = low || e.text == "Low energy: returning to launch";
    CHECK(low);
}

TEST(long_missions_have_no_time_limit) {
    // 60 km out and back: over an hour, far beyond the old 10-minute limit.
    MissionSpec m = MissionSpec::demo();
    m.waypoints = {{{0.0, 60000.0, 120.0}, 30.0}, {{0.0, 0.0, 120.0}, 30.0}};
    const SimResult r = buildSimulation(m).run();
    CHECK(r.missionComplete);
    CHECK(r.time > 3600.0);
    CHECK(r.energyLeft > 0.5 && r.energyLeft < 0.8);
}

// ---------- closed loop ----------

TEST(autopilot_captures_new_heading_and_altitude) {
    AircraftState s;
    s.pos = {0, 0, 100};
    Aircraft ac({}, s);
    Autopilot ap;
    AutopilotTargets t{deg2rad(90.0), 150.0, 30.0};
    for (int i = 0; i < 6000; ++i) {  // 120 s at 50 Hz
        ac.step(ap.update(NavState::fromTruth(ac.state(), ac.wind), t, 0.02), 0.02);
    }
    CHECK_NEAR(ac.state().heading, deg2rad(90.0), deg2rad(1.0));
    CHECK_NEAR(ac.state().pos.z, 150.0, 2.0);
    CHECK_NEAR(ac.state().airspeed, 30.0, 0.5);
}

TEST(trim_throttle_balances_drag_and_gravity) {
    const AircraftParams p;
    // Level flight: thrust only has to cover drag.
    CHECK_NEAR(Autopilot::trimThrottle(p, 30.0, 0.0), dragForce(p, 30.0, 0.0, 0.0) / p.maxThrustN, 1e-12);
    // Holding that throttle on a steady 6 degree climb keeps airspeed constant.
    AircraftState s;
    s.airspeed = 30.0;
    s.gamma = deg2rad(6.0);
    Aircraft ac(p, s);
    ControlInputs u;
    u.gammaCmd = s.gamma;
    u.throttle = Autopilot::trimThrottle(p, 30.0, s.gamma);
    for (int i = 0; i < 500; ++i) ac.step(u, 0.01);
    CHECK_NEAR(ac.state().airspeed, 30.0, 1e-9);
    // More than the engine can give is clamped to full throttle.
    CHECK_NEAR(Autopilot::trimThrottle(p, 45.0, deg2rad(15.0)), 1.0, 1e-12);
}

// Worst airspeed shortfall while climbing 100 m -> 150 m at a held 30 m/s.
static double climbSpeedDip(bool feedForward) {
    AircraftState s;
    s.pos = {0, 0, 100};
    s.airspeed = 30.0;
    AutopilotGains g;
    g.throttleFeedForward = feedForward;
    std::vector<Waypoint> wps = {{{0, 4000, 150}, 30.0}};
    SimConfig cfg;
    cfg.sensors.enabled = false;  // isolate the control effect from sensor noise
    Simulation sim(Aircraft({}, s), Autopilot{g}, Navigator{wps}, cfg);
    double worst = 0.0;
    sim.setObserver([&](const Frame& f) { worst = std::max(worst, 30.0 - f.state.airspeed); });
    sim.run();
    return worst;
}

TEST(throttle_feed_forward_removes_climb_speed_dip) {
    const double without = climbSpeedDip(false);
    const double with = climbSpeedDip(true);
    CHECK(without > 2.0);         // the problem being fixed
    CHECK(with < 0.25);           // feed-forward holds speed through the climb
    CHECK(with < without / 10.0);
}

TEST(mission_file_can_turn_feed_forward_off) {
    const MissionSpec def = parseMission("{\"waypoints\": [{\"e\": 0, \"n\": 500}]}");
    CHECK(def.autopilot.throttleFeedForward);
    MissionSpec m = MissionSpec::demo();
    m.autopilot.throttleFeedForward = false;
    CHECK(!parseMission(missionToJson(m)).autopilot.throttleFeedForward);
    bool threw = false;
    try { parseMission("{\"autopilot\": {\"throttleFeedForward\": 1}, \"waypoints\": [{}]}"); }
    catch (const std::exception&) { threw = true; }
    CHECK(threw);
}

TEST(mission_completes_all_waypoints) {
    AircraftState s;
    s.pos = {0, 0, 100};
    std::vector<Waypoint> wps = {{{0, 1500, 120}}, {{1500, 1500, 150}}, {{1500, 0, 150}}, {{0, 0, 100}}};
    Simulation sim(Aircraft({}, s), Autopilot{}, Navigator{wps});
    const SimResult r = sim.run();
    CHECK(r.missionComplete);
    CHECK(r.waypointsReached == 4);
    CHECK(r.maxBankDeg <= 35.0 + 1e-6);
    CHECK(r.minAltitude > 90.0);
}

TEST(mission_completes_in_crosswind) {
    AircraftState s;
    s.pos = {0, 0, 100};
    Aircraft ac({}, s);
    ac.wind = {5.0, 0.0, 0.0};  // 5 m/s wind from the West
    std::vector<Waypoint> wps = {{{0, 1500, 100}}, {{1500, 1500, 100}}, {{0, 0, 100}}};
    Simulation sim(ac, Autopilot{}, Navigator{wps});
    CHECK(sim.run().missionComplete);
}

TEST(simulation_is_deterministic) {
    auto runOnce = [] {
        AircraftState s;
        s.pos = {0, 0, 100};
        std::vector<Waypoint> wps = {{{800, 800, 130}}, {{0, 0, 100}}};
        Simulation sim(Aircraft({}, s), Autopilot{}, Navigator{wps});
        sim.run();
        return sim.aircraft().state().pos;
    };
    const Vec3 a = runOnce();
    const Vec3 b = runOnce();
    CHECK(a.x == b.x && a.y == b.y && a.z == b.z);
}

// ---------- random numbers ----------

TEST(rng_matches_javascript_reference) {
    // Values from the JavaScript mulberry32 in web/engine.js: the two
    // engines must draw identical noise from the same seed.
    Rng r(1);
    CHECK(r.nextU32() == 2693262067u);
    CHECK(r.nextU32() == 11749833u);
    CHECK(r.nextU32() == 2265367787u);
    CHECK(r.nextU32() == 4213581821u);
    Rng wrap(4294967295u);
    CHECK(wrap.nextU32() == 3850105811u);

    Rng g(42);
    double sum = 0.0, sumSq = 0.0;
    const int n = 20000;
    for (int i = 0; i < n; ++i) {
        const double x = g.gaussian();
        sum += x;
        sumSq += x * x;
    }
    CHECK_NEAR(sum / n, 0.0, 0.03);
    CHECK_NEAR(sumSq / n, 1.0, 0.05);
}

// ---------- guidance ----------

static SimResult flyDemo(bool pathFollowing, bool sensors, double windE, double windN) {
    MissionSpec m = MissionSpec::demo();
    m.guidance.pathFollowing = pathFollowing;
    m.sim.sensors.enabled = sensors;
    m.windSpeed = std::hypot(windE, windN);
    m.windFromDeg = std::fmod(rad2deg(std::atan2(windE, windN)) + 180.0 + 360.0, 360.0);
    return buildSimulation(m).run();
}

TEST(cross_track_sign_and_vector_field) {
    const Vec3 a{0, 0, 0}, b{0, 1000, 0};  // line due North
    CHECK_NEAR(guidance::crossTrack(a, b, {50, 500, 0}), 50.0, 1e-9);   // right of the line
    CHECK_NEAR(guidance::crossTrack(a, b, {-20, 500, 0}), -20.0, 1e-9);
    // On the line: fly along it. Right of it: turn back left. Far away: ~approach angle.
    CHECK_NEAR(guidance::followLine(a, b, {0, 500, 0}, 0.015, deg2rad(60.0)), 0.0, 1e-12);
    const double c = guidance::followLine(a, b, {100, 500, 0}, 0.015, deg2rad(60.0));
    CHECK(c < 0.0 && c > -deg2rad(60.0));
    CHECK_NEAR(guidance::followLine(a, b, {1e6, 500, 0}, 0.015, deg2rad(60.0)), -deg2rad(60.0), 1e-3);
    // Orbit: on the circle, north of the centre, clockwise -> fly East.
    CHECK_NEAR(guidance::followOrbit({0, 0, 0}, 200.0, {0, 200, 0}), kPi / 2.0, 1e-12);
    // Route distance uses the nearest leg, including home -> WP1.
    const std::vector<Waypoint> wps = {{{0, 1000, 100}}, {{1000, 1000, 100}}};
    CHECK_NEAR(guidance::distanceToRoute({0, 0, 0}, wps, {30, 400, 0}), 30.0, 1e-9);
    CHECK_NEAR(guidance::distanceToRoute({0, 0, 0}, wps, {500, 1040, 0}), 40.0, 1e-9);
}

TEST(path_following_holds_the_line_in_crosswind) {
    const SimResult direct = flyDemo(false, false, 6.0, -3.0);
    const SimResult path = flyDemo(true, false, 6.0, -3.0);
    CHECK(direct.missionComplete && path.missionComplete);
    CHECK(path.rmsCrossTrack < 25.0);
    CHECK(path.rmsCrossTrack * 4.0 < direct.rmsCrossTrack);   // ~16 m vs ~113 m
    CHECK(path.maxCrossTrack < direct.maxCrossTrack);
    CHECK(path.maxBankDeg <= 35.0 + 1e-6);
}

TEST(turn_anticipation_cuts_corners_instead_of_overshooting) {
    const SimResult path = flyDemo(true, false, 0.0, 0.0);
    // A 90 degree corner flown as an arc of radius R stays within ~0.41 R
    // (about 70 m here) of the route; overshooting would be ~R = 130+ m.
    CHECK(path.maxCrossTrack < 80.0);
    CHECK(path.time < flyDemo(false, false, 0.0, 0.0).time);
}

// ---------- sensors and estimation ----------

namespace {
// Flies a steady 20-degree-bank circle in wind and runs the EKF on the
// sensor readings. Turning makes wind and heading bias separately observable.
struct CircleRun {
    NavEkf ekf;
    double maxErr = 0.0;
    double finalErr = 0.0;
    double maxNormErr = 0.0;   // error / sigma
    double sigmaAtEndOfOutage = 0.0;
};

CircleRun flyCircle(double gpsOffFrom, double gpsOffTo) {
    SensorConfig sc;
    AircraftState s;
    s.pos = {0, 0, 100};
    s.bank = deg2rad(20.0);
    Aircraft ac({}, s);
    ac.wind = {4.0, -3.0, 0.0};
    SensorSuite sensors(sc, 50.0);
    CircleRun run{NavEkf(sc, s.pos)};
    ControlInputs u;
    u.bankCmd = s.bank;
    u.throttle = Autopilot::trimThrottle(ac.params(), 30.0, 0.0);
    for (long k = 0; k < 50 * 180; ++k) {
        const double t = static_cast<double>(k) * 0.02;
        const bool gps = !(t >= gpsOffFrom && t < gpsOffTo);
        const NavState n = run.ekf.update(sensors.sample(k, ac.state(), ac.wind, gps), 0.02);
        const double err = std::hypot(n.pos.x - ac.state().pos.x, n.pos.y - ac.state().pos.y);
        if (t > 20.0) run.maxErr = std::max(run.maxErr, err);
        run.finalErr = err;
        run.maxNormErr = std::max(run.maxNormErr, err / std::max(n.sigE, n.sigN));
        if (t < gpsOffTo) run.sigmaAtEndOfOutage = std::max(n.sigE, n.sigN);
        ac.step(u, 0.01);
        ac.step(u, 0.01);
    }
    return run;
}
}  // namespace

TEST(ekf_tracks_position_and_learns_wind_and_heading_bias) {
    const CircleRun r = flyCircle(1e9, 1e9);
    std::cout << "  learned: compass bias " << rad2deg(r.ekf.state(NavEkf::BH)) << " deg, baro bias "
              << r.ekf.state(NavEkf::BB) << " m, wind (" << r.ekf.state(NavEkf::WE) << ", " << r.ekf.state(NavEkf::WN)
              << "); worst error " << r.maxErr << " m\n";
    CHECK(r.maxErr < 3.0);                                               // GPS sigma is 1.5 m
    CHECK_NEAR(r.ekf.state(NavEkf::WE), 4.0, 0.5);
    CHECK_NEAR(r.ekf.state(NavEkf::WN), -3.0, 0.5);
    CHECK_NEAR(rad2deg(r.ekf.state(NavEkf::BH)), 3.0, 0.75);             // true bias 3 deg
    CHECK_NEAR(r.ekf.state(NavEkf::BB), 4.0, 1.5);                       // true baro bias 4 m
    CHECK(r.maxNormErr < 4.0);                                           // errors match the claimed sigma
}

TEST(ekf_dead_reckons_through_gps_loss_with_honest_uncertainty) {
    const CircleRun r = flyCircle(90.0, 120.0);  // 30 s outage after the filter has converged
    CHECK(r.sigmaAtEndOfOutage > 5.0);           // uncertainty grows while blind
    CHECK(r.maxErr < 30.0);                      // dead reckoning on airspeed + heading + wind
    CHECK(r.maxNormErr < 4.0);                   // ...and the filter knows how unsure it is
    CHECK(r.finalErr < 3.0);                     // GPS back: snaps back to the truth
}

TEST(estimator_keeps_the_mission_on_track) {
    const SimResult truth = flyDemo(true, false, 6.0, -3.0);
    const SimResult est = flyDemo(true, true, 6.0, -3.0);
    CHECK(est.missionComplete);
    CHECK(est.maxEstError < 5.0);
    CHECK(est.rmsCrossTrack < truth.rmsCrossTrack + 5.0);
}

TEST(seed_changes_noise_and_gusts_change_the_flight) {
    MissionSpec m = MissionSpec::demo();
    const double base = buildSimulation(m).run().time;
    m.sim.sensors.seed = 2;
    const double otherSeed = buildSimulation(m).run().time;
    m.sim.sensors.seed = 1;
    m.sim.environment.gustSigma = 2.0;
    const SimResult gusty = buildSimulation(m).run();
    CHECK(base != otherSeed);
    CHECK(gusty.time != base);
    CHECK(gusty.missionComplete);
}

// ---------- faults and failsafes ----------

static SimResult flyWithFault(Fault::Type type, double start, double duration) {
    MissionSpec m = MissionSpec::demo();
    m.sim.faults.push_back({type, start, duration});
    return buildSimulation(m).run();
}

static bool hasEvent(const SimResult& r, const std::string& text) {
    for (const SimEvent& e : r.events) {
        if (e.text == text) return true;
    }
    return false;
}

TEST(short_gps_loss_holds_then_resumes_the_mission) {
    const SimResult r = flyWithFault(Fault::Type::GpsLoss, 60.0, 15.0);
    CHECK(r.missionComplete);
    CHECK(hasEvent(r, "GPS lost: holding position"));
    CHECK(hasEvent(r, "GPS restored: resuming mission"));
    CHECK(r.maxEstError < 15.0);
}

TEST(long_gps_loss_returns_home_on_dead_reckoning) {
    const SimResult r = flyWithFault(Fault::Type::GpsLoss, 60.0, 0.0);
    CHECK(r.outcome == Outcome::ReturnedToLaunch);
    CHECK(hasEvent(r, "No GPS for too long: returning to launch on dead reckoning"));
}

TEST(lost_link_triggers_return_to_launch) {
    const SimResult r = flyWithFault(Fault::Type::LinkLoss, 80.0, 0.0);
    CHECK(r.outcome == Outcome::ReturnedToLaunch);
    CHECK(hasEvent(r, "Lost link: returning to launch"));
    // A short dropout under the 10 s timeout doesn't trigger anything.
    const SimResult blip = flyWithFault(Fault::Type::LinkLoss, 80.0, 5.0);
    CHECK(blip.missionComplete);
    CHECK(!hasEvent(blip, "Lost link: returning to launch"));
}

TEST(engine_failure_glides_at_best_glide_speed) {
    MissionSpec m = MissionSpec::demo();
    m.sim.faults.push_back({Fault::Type::EngineOut, 30.0, 0.0});
    Simulation sim = buildSimulation(m);
    double maxSpeedErr = 0.0;
    sim.setObserver([&](const Frame& f) {
        if (f.time > 60.0 && f.state.pos.z > 5.0) {
            maxSpeedErr = std::max(maxSpeedErr, std::abs(f.state.airspeed - m.failsafe.glideSpeed));
        }
    });
    const SimResult r = sim.run();
    CHECK(r.outcome == Outcome::ForcedLanding);
    CHECK(hasEvent(r, "Engine failure: gliding toward home"));
    CHECK(maxSpeedErr < 1.5);                                   // pitch holds the glide speed
    CHECK(r.events.back().text.rfind("Glided home", 0) == 0);  // close enough to reach home
    CHECK(sim.aircraft().state().pos.z == 0.0);
}

TEST(mission_file_round_trips_faults_and_new_sections) {
    MissionSpec m = MissionSpec::demo();
    m.guidance.pathFollowing = false;
    m.guidance.loiterRadius = 250.0;
    m.sim.sensors.seed = 123456789u;
    m.sim.sensors.headingBiasDeg = -4.5;
    m.sim.environment.gustSigma = 1.5;
    m.failsafe.linkRtlAfter = 12.0;
    m.sim.faults = {{Fault::Type::GpsLoss, 60.0, 20.0}, {Fault::Type::EngineOut, 150.0, 0.0}};
    const MissionSpec back = parseMission(missionToJson(m));
    CHECK(!back.guidance.pathFollowing);
    CHECK_NEAR(back.guidance.loiterRadius, 250.0, 1e-9);
    CHECK(back.sim.sensors.seed == 123456789u);
    CHECK_NEAR(back.sim.sensors.headingBiasDeg, -4.5, 1e-9);
    CHECK_NEAR(back.sim.environment.gustSigma, 1.5, 1e-9);
    CHECK_NEAR(back.failsafe.linkRtlAfter, 12.0, 1e-9);
    CHECK(back.sim.faults.size() == 2);
    CHECK(back.sim.faults[1].type == Fault::Type::EngineOut);
    CHECK_NEAR(back.sim.faults[0].duration, 20.0, 1e-9);

    auto rejects = [](const std::string& json) {
        try { parseMission(json); } catch (const std::exception&) { return true; }
        return false;
    };
    CHECK(rejects("{\"faults\": [{\"type\": \"meteor\"}], \"waypoints\": [{}]}"));
    CHECK(rejects("{\"faults\": [{\"type\": \"gpsLoss\", \"start\": -1}], \"waypoints\": [{}]}"));
    CHECK(rejects("{\"failsafe\": {\"gpsHoldAfter\": 10, \"gpsRtlAfter\": 5}, \"waypoints\": [{}]}"));
    CHECK(rejects("{\"sensors\": {\"seed\": 1.5}, \"waypoints\": [{}]}"));
    CHECK(rejects("{\"environment\": {\"gustSigma\": 50}, \"waypoints\": [{}]}"));
    CHECK(!rejects("{\"faults\": [{\"type\": \"linkLoss\", \"start\": 5}], \"waypoints\": [{}]}"));
}

// ---------- geographic origin ----------

TEST(geo_origin_converts_between_lat_lon_and_meters) {
    GeoOrigin o{true, 34.921944, -117.8275, "Rogers Dry Lake"};
    // 0.001 deg of latitude is ~111.3 m everywhere; of longitude, shrinks with cos(lat).
    const Vec3 north = o.toEnu(34.922944, -117.8275, 100.0);
    CHECK_NEAR(north.y, 111.32, 0.01);
    CHECK_NEAR(north.x, 0.0, 1e-9);
    const Vec3 east = o.toEnu(34.921944, -117.8265, 100.0);
    CHECK_NEAR(east.x, 111.32 * std::cos(deg2rad(34.921944)), 0.01);
    double lat = 0.0, lon = 0.0;
    o.toGeo(1234.5, -678.9, lat, lon);
    const Vec3 back = o.toEnu(lat, lon, 0.0);
    CHECK_NEAR(back.x, 1234.5, 1e-6);
    CHECK_NEAR(back.y, -678.9, 1e-6);
}

TEST(mission_file_accepts_lat_lon_waypoints_with_an_origin) {
    const MissionSpec m = parseMission(
        "{\"origin\": {\"lat\": 34.921944, \"lon\": -117.8275, \"name\": \"Lakebed\"},"
        " \"start\": {\"lat\": 34.921944, \"lon\": -117.8275, \"alt\": 90},"
        " \"waypoints\": [{\"lat\": 34.935, \"lon\": -117.8275, \"alt\": 120}, {\"e\": 500, \"n\": 0}]}");
    CHECK(m.origin.set);
    CHECK(m.origin.name == "Lakebed");
    CHECK_NEAR(m.startPos.x, 0.0, 1e-9);
    CHECK_NEAR(m.startPos.z, 90.0, 1e-9);
    CHECK_NEAR(m.waypoints[0].pos.y, deg2rad(34.935 - 34.921944) * 6378137.0, 1e-6);
    CHECK_NEAR(m.waypoints[1].pos.x, 500.0, 1e-9);
    // The origin survives a round trip; waypoints come back in meters.
    const MissionSpec back = parseMission(missionToJson(m));
    CHECK(back.origin.set && back.origin.name == "Lakebed");
    CHECK_NEAR(back.origin.lon, -117.8275, 1e-9);
    CHECK_NEAR(back.waypoints[0].pos.y, m.waypoints[0].pos.y, 1e-6);

    auto rejects = [](const std::string& json) {
        try { parseMission(json); } catch (const std::exception&) { return true; }
        return false;
    };
    CHECK(rejects("{\"waypoints\": [{\"lat\": 34.9, \"lon\": -117.8}]}"));                       // no origin
    CHECK(rejects("{\"origin\": {\"lat\": 34.9}, \"waypoints\": [{}]}"));                         // no lon
    CHECK(rejects("{\"origin\": {\"lat\": 95, \"lon\": 0}, \"waypoints\": [{}]}"));               // bad lat
    CHECK(rejects("{\"origin\": {\"lat\": 34.9, \"lon\": -117.8}, \"waypoints\": [{\"lat\": 34.9}]}"));
    CHECK(MissionSpec::demo().origin.set);
}

// ---------- Monte Carlo ----------

TEST(monte_carlo_runs_are_reproducible_and_in_range) {
    const MissionSpec base = MissionSpec::demo();
    const Dispersions d;
    McRunInfo a, b;
    const MissionSpec m1 = disperse(base, d, 42, 17, &a);
    const MissionSpec m2 = disperse(base, d, 42, 17, &b);
    CHECK(missionToJson(m1) == missionToJson(m2));       // run 17 of seed 42 is always the same mission
    CHECK(missionToJson(m1) != missionToJson(disperse(base, d, 42, 18)));
    CHECK(missionToJson(m1) != missionToJson(disperse(base, d, 43, 17)));
    // The dispersed mission is a valid mission file that parses back to itself.
    CHECK(missionToJson(parseMission(missionToJson(m1))) == missionToJson(m1));

    int faults = 0;
    for (int i = 0; i < 400; ++i) {
        McRunInfo in;
        const MissionSpec m = disperse(base, d, 7, i, &in);
        CHECK(in.windSpeed >= 0.0 && in.windSpeed <= d.maxWind);
        CHECK(std::abs(in.headingBiasDeg) <= d.headingBiasDeg && std::abs(in.baroBias) <= d.baroBias);
        CHECK(in.massFactor >= 0.9 - 1e-9 && in.massFactor <= 1.1 + 1e-9);
        CHECK(m.hasAssumedModel && m.assumedMassKg == base.aircraft.massKg);  // autopilot keeps the nominal model
        if (in.hasFault) {
            ++faults;
            CHECK(in.fault.start >= 20.0 && in.fault.start <= 200.0);
        }
    }
    CHECK(faults > 90 && faults < 150);  // ~30% of 400
}

TEST(monte_carlo_report_does_not_depend_on_thread_count) {
    McConfig cfg;
    cfg.runs = 16;
    cfg.seed = 3;
    cfg.threads = 1;
    const McReport one = runMonteCarlo(MissionSpec::demo(), cfg);
    cfg.threads = 4;
    const McReport four = runMonteCarlo(MissionSpec::demo(), cfg);
    std::ostringstream a, b;
    writeMcReport(a, one, MissionSpec::demo());
    writeMcReport(b, four, MissionSpec::demo());
    CHECK(a.str() == b.str());
    CHECK(parseJson(a.str()).isObject());
}

TEST(monte_carlo_demo_passes_its_gates) {
    McConfig cfg;
    cfg.runs = 60;
    const McReport rep = runMonteCarlo(MissionSpec::demo(), cfg);
    CHECK(rep.passed);
    CHECK(rep.cleanRuns + rep.faultedRuns == 60);
    CHECK(rep.cleanCompletion == 1.0);
    CHECK(rep.meanNavCoverage > 0.9);
}

TEST(monte_carlo_gates_catch_a_worse_design) {
    // Pointing straight at waypoints instead of following the path should
    // fail the path-following gate.
    MissionSpec base = MissionSpec::demo();
    base.guidance.pathFollowing = false;
    McConfig cfg;
    cfg.runs = 40;
    cfg.dispersions.faultProbability = 0.0;
    const McReport rep = runMonteCarlo(base, cfg);
    CHECK(!rep.passed);
    bool pathGateFailed = false;
    for (const McGateResult& g : rep.gates) {
        if (g.name.rfind("Off route", 0) == 0) pathGateFailed = !g.pass;
    }
    CHECK(pathGateFailed);
}

TEST(assumed_model_round_trips_and_matters) {
    MissionSpec m = MissionSpec::demo();
    m.hasAssumedModel = true;
    m.assumedMassKg = 12.0;
    m.aircraft.massKg = 14.0;
    const MissionSpec back = parseMission(missionToJson(m));
    CHECK(back.hasAssumedModel && back.assumedMassKg == 12.0 && back.aircraft.massKg == 14.0);

    // A 14 kg aircraft whose autopilot believes it weighs 12 kg under-powers
    // the climb, so airspeed sags more than when the autopilot knows.
    auto climbDip = [](bool mismatch) {
        AircraftParams heavy;
        heavy.massKg = 14.0;
        AircraftState s;
        s.pos = {0, 0, 100};
        SimConfig cfg;
        cfg.sensors.enabled = false;
        Simulation sim(Aircraft(heavy, s), Autopilot{}, Navigator{{{{0, 4000, 150}, 30.0}}}, cfg);
        if (mismatch) sim.setAutopilotModel(AircraftParams{});
        double worst = 0.0;
        sim.setObserver([&](const Frame& f) { worst = std::max(worst, 30.0 - f.state.airspeed); });
        sim.run();
        return worst;
    };
    CHECK(climbDip(true) > climbDip(false) + 0.1);
}

// ---------- replay ----------

TEST(replay_records_events_and_downsamples) {
    AircraftState s;
    s.pos = {0, 0, 100};
    std::vector<Waypoint> wps = {{{0, 1000, 100}}, {{0, 0, 100}}};
    Simulation sim(Aircraft({}, s), Autopilot{}, Navigator{wps});
    ReplayRecorder rec(10.0);
    sim.setObserver([&rec](const Frame& f) { rec.onFrame(f); });
    const SimResult r = sim.run();

    CHECK(r.missionComplete);
    // Start, two waypoints, complete.
    CHECK(r.events.size() == 4);
    CHECK(r.events[1].kind == "waypoint");
    CHECK(r.events.back().kind == "complete");
    // ~10 frames per second of flight.
    const double expected = r.time * 10.0;
    CHECK(std::abs(static_cast<double>(rec.frameCount()) - expected) < 3.0);

    MissionSpec spec;
    spec.name = "test";
    spec.waypoints = wps;
    std::ostringstream json;
    rec.write(json, spec, r);
    CHECK(json.str().find("\"format\": \"lettuce/replay@1\"") != std::string::npos);
    CHECK(json.str().find("Mission complete") != std::string::npos);
    CHECK(json.str().find("lettuce/mission@1") != std::string::npos);
    CHECK(parseJson(json.str()).isObject());  // the whole replay is valid JSON
}

// ---------- missions ----------

TEST(mission_round_trips_through_json) {
    MissionSpec m = MissionSpec::demo();
    m.name = "Round \"trip\"";
    m.windSpeed = 7.5;
    m.windFromDeg = 225.0;
    m.aircraft.maxBankRad = deg2rad(40.0);
    m.autopilot.altitude.ki = 0.002;
    m.sim.integrator = Integrator::Euler;
    m.guidance.acceptanceRadius = 45.0;

    const MissionSpec back = parseMission(missionToJson(m));
    CHECK(back.name == m.name);
    CHECK_NEAR(back.windSpeed, 7.5, 1e-9);
    CHECK_NEAR(back.windFromDeg, 225.0, 1e-9);
    CHECK_NEAR(rad2deg(back.aircraft.maxBankRad), 40.0, 1e-9);
    CHECK_NEAR(back.autopilot.altitude.ki, 0.002, 1e-12);
    CHECK(back.sim.integrator == Integrator::Euler);
    CHECK_NEAR(back.guidance.acceptanceRadius, 45.0, 1e-9);
    CHECK(back.waypoints.size() == m.waypoints.size());
    CHECK_NEAR(back.waypoints[2].pos.x, 1500.0, 1e-9);
}

TEST(wind_from_west_blows_east) {
    MissionSpec m;
    m.windSpeed = 5.0;
    m.windFromDeg = 270.0;
    const Vec3 w = m.windVector();
    CHECK_NEAR(w.x, 5.0, 1e-9);
    CHECK_NEAR(w.y, 0.0, 1e-9);
}

TEST(mission_rejects_bad_input) {
    auto rejects = [](const std::string& json) {
        try {
            parseMission(json);
            return false;
        } catch (const std::runtime_error&) {
            return true;
        }
    };
    CHECK(rejects("{\"waypoints\": []}"));                                    // no waypoints
    CHECK(rejects("{\"waypoints\": [{\"e\": 0}], \"aircraft\": {\"maxBankDeg\": 85}}"));
    CHECK(rejects("{\"waypoints\": [{\"e\": \"far\"}]}"));                    // wrong type
    CHECK(rejects("{\"waypoints\": [ {\"e\": 1} "));                          // truncated
    CHECK(rejects("{\"format\": \"something-else\", \"waypoints\": [{}]}"));
    CHECK(!rejects("{\"waypoints\": [{\"e\": 100, \"n\": 500}]}"));            // defaults fill in
}

TEST(built_mission_flies_like_hand_built_sim) {
    const MissionSpec m = MissionSpec::demo();
    Simulation a = buildSimulation(m);
    AircraftState s;
    s.pos = {0, 0, 100};
    Simulation b(Aircraft({}, s), Autopilot{}, Navigator{m.waypoints});
    const SimResult ra = a.run(), rb = b.run();
    CHECK(ra.missionComplete && rb.missionComplete);
    CHECK_NEAR(ra.time, rb.time, 1e-9);
}


// ---------- team ----------

TEST(rtl_that_starts_near_home_still_ends) {
    // Lost link right next to the launch point: the aircraft can't turn
    // tightly enough to pass within the acceptance radius, so arrival also
    // counts once it is past home along the return line.
    MissionSpec m = MissionSpec::demo();
    m.waypoints = {{{0.0, 1500.0, 120.0}, 30.0}, {{0.0, 0.0, 120.0}, 30.0}, {{0.0, 3000.0, 120.0}, 30.0}};
    m.sim.faults.push_back({Fault::Type::LinkLoss, 95.0, 0.0});
    const SimResult r = buildSimulation(m).run();
    CHECK(r.outcome == Outcome::ReturnedToLaunch);
    CHECK(r.time < 200.0);
}

TEST(engine_restart_ends_the_glide_and_returns_home) {
    MissionSpec m = MissionSpec::demo();
    m.sim.faults.push_back({Fault::Type::EngineOut, 60.0, 10.0});
    const SimResult r = buildSimulation(m).run();
    CHECK(r.outcome == Outcome::ReturnedToLaunch);
    bool restored = false;
    for (const SimEvent& e : r.events) restored = restored || e.text == "Engine restored: returning to launch";
    CHECK(restored);
}

TEST(auction_shares_targets_by_shortest_resulting_route) {
    // Two bidders at opposite ends; each target goes to the near one.
    std::vector<Vec3> tp = {{-900, 100, 0}, {900, 100, 0}, {-1000, 600, 0}, {1000, 600, 0}};
    std::vector<Bidder> b = {{{-1000, 0, 0}, {-1000, 0, 0}, {}}, {{1000, 0, 0}, {1000, 0, 0}, {}}};
    auctionTasks(b, {0, 1, 2, 3}, tp);
    CHECK(b[0].plan.size() == 2 && b[1].plan.size() == 2);
    for (int t : b[0].plan) CHECK(tp[static_cast<std::size_t>(t)].x < 0.0);
    for (int t : b[1].plan) CHECK(tp[static_cast<std::size_t>(t)].x > 0.0);
    // Load balancing: four far targets in a line ahead of two aircraft
    // side by side go two each, not all to the first aircraft.
    std::vector<Vec3> far = {{0, 3000, 0}, {200, 3000, 0}, {400, 3000, 0}, {600, 3000, 0}};
    std::vector<Bidder> pair = {{{0, 0, 0}, {0, 0, 0}, {}}, {{600, 0, 0}, {600, 0, 0}, {}}};
    auctionTasks(pair, {0, 1, 2, 3}, far);
    CHECK(pair[0].plan.size() == 2 && pair[1].plan.size() == 2);
}

TEST(route_improvement_untangles_and_shortens_plans) {
    // On random problems, local search after the greedy auction removes
    // nearly all crossings and never makes the plans worse.
    Rng rng(11);
    int crossBefore = 0, crossAfter = 0;
    for (int k = 0; k < 150; ++k) {
        const int nv = 2 + static_cast<int>(rng.uniform() * 4.0), nt = 4 + static_cast<int>(rng.uniform() * 10.0);
        std::vector<Vec3> tp;
        for (int i = 0; i < nt; ++i) tp.push_back({6000.0 * rng.uniform() - 3000.0, 6000.0 * rng.uniform() - 3000.0, 0.0});
        std::vector<Bidder> b;
        for (int i = 0; i < nv; ++i) {
            const Vec3 h{2000.0 * rng.uniform() - 1000.0, 2000.0 * rng.uniform() - 1000.0, 0.0};
            b.push_back({h, h, {}, i});
        }
        std::vector<int> all;
        for (int i = 0; i < nt; ++i) all.push_back(i);
        auctionTasks(b, all, tp);
        double longest0 = 0.0;
        for (const Bidder& x : b) longest0 = std::max(longest0, planLength(x, tp));
        crossBefore += countCrossings(b, tp);
        improvePlans(b, tp);
        crossAfter += countCrossings(b, tp);
        double longest1 = 0.0;
        std::size_t assigned = 0;
        for (const Bidder& x : b) {
            longest1 = std::max(longest1, planLength(x, tp));
            assigned += x.plan.size();
        }
        CHECK(assigned == static_cast<std::size_t>(nt));     // nothing lost or duplicated
        CHECK(longest1 <= longest0 * 1.15);                  // finishing time not traded away
    }
    std::cout << "  route crossings " << crossBefore << " after the greedy auction, " << crossAfter << " after local search\n";
    CHECK(crossAfter * 10 < crossBefore);
    // One aircraft flying along a line of targets listed out of order (ending
    // beyond them): it visits them nearest first.
    Bidder line{{0, 0, 0}, {0, 5000, 0}, {2, 0, 3, 1}, 0};
    const std::vector<Vec3> pts = {{0, 1000, 0}, {0, 2000, 0}, {0, 3000, 0}, {0, 4000, 0}};
    improveRoute(line, pts);
    CHECK(line.plan == std::vector<int>({0, 1, 2, 3}));
}

TEST(assigned_targets_stay_with_their_aircraft_until_it_drops_out) {
    // Two targets right next to UAV-1 but assigned to UAV-2: UAV-2 gets them.
    std::vector<Vec3> tp = {{0, 500, 0}, {100, 600, 0}, {5000, 500, 0}};
    std::vector<Bidder> b = {{{0, 0, 0}, {0, 0, 0}, {}, 0}, {{5000, 0, 0}, {5000, 0, 0}, {}, 1}};
    const std::vector<int> pins = {1, 1, -1};
    auctionTasks(b, {0, 1, 2}, tp, pins);
    improvePlans(b, tp, pins);
    CHECK(std::count(b[1].plan.begin(), b[1].plan.end(), 0) == 1 && std::count(b[1].plan.begin(), b[1].plan.end(), 1) == 1);
    // Assigning any one demo target to any aircraft still shares out the work:
    // nobody sits idle, and the mission takes at most a little longer.
    const MissionSpec demo = MissionSpec::teamDemo(3);
    std::vector<Vec3> dp;
    for (const Waypoint& w : demo.waypoints) dp.push_back(w.pos);
    auto launchPlan = [&](const std::vector<int>& pp) {
        std::vector<Bidder> bs;
        for (const auto& v : demo.team.vehicles) bs.push_back({v.start, v.start, {}, static_cast<int>(bs.size())});
        planTeam(bs, dp, pp);
        return bs;
    };
    double freeLongest = 0.0;
    for (const Bidder& x : launchPlan({})) freeLongest = std::max(freeLongest, planLength(x, dp));
    double worst = 0.0;
    for (std::size_t t = 0; t < dp.size(); ++t) {
        for (int v = 0; v < 3; ++v) {
            std::vector<int> pp(dp.size(), -1);
            pp[t] = v;
            const std::vector<Bidder> bs = launchPlan(pp);
            double longest = 0.0;
            for (const Bidder& x : bs) {
                CHECK(!x.plan.empty());
                longest = std::max(longest, planLength(x, dp));
            }
            CHECK(std::count(bs[static_cast<std::size_t>(v)].plan.begin(), bs[static_cast<std::size_t>(v)].plan.end(), static_cast<int>(t)) == 1);
            worst = std::max(worst, longest / freeLongest);
        }
    }
    std::printf("  one assigned target: longest route at most %.2fx the unassigned plan\n", worst);
    CHECK(worst < 1.3);
    // In flight: UAV-2 loses its engine, so its assigned targets go to UAV-1.
    MissionSpec m = MissionSpec::teamDemo(2);
    for (Waypoint& w : m.waypoints) w.vehicle = 2;
    Fault f{Fault::Type::EngineOut, 40.0, 0.0};
    f.vehicle = 2;
    m.sim.faults.push_back(f);
    const TeamResult r = TeamSimulation(m).run();
    CHECK(r.allVisited() && r.reallocations > 0);
    CHECK(std::count(r.visitedBy.begin(), r.visitedBy.end(), 0) > 0);
}

TEST(team_demo_shares_the_targets_and_completes) {
    const MissionSpec m = MissionSpec::teamDemo(3);
    const TeamResult r = TeamSimulation(m).run();
    CHECK(r.success());
    CHECK(r.visited == 8 && r.duplicates == 0);
    CHECK(r.separationLosses == 0);
    for (int v = 0; v < 3; ++v) CHECK(std::count(r.visitedBy.begin(), r.visitedBy.end(), v) >= 2);
    // Faster than one aircraft flying all eight.
    MissionSpec solo = MissionSpec::teamDemo(2);
    solo.team.vehicles.resize(1);
    solo.team.vehicles.push_back(solo.team.vehicles[0]);
    solo.team.vehicles[1].start = {5000, -5000, 100};   // too far away to win anything
    const TeamResult rs = TeamSimulation(solo).run();
    CHECK(rs.success());
    CHECK(r.allVisitedAt < 0.7 * rs.allVisitedAt);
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

TEST(team_copes_with_heavy_radio_loss) {
    MissionSpec m = MissionSpec::teamDemo(4);
    m.team.comms.dropRate = 0.7;
    Fault f{Fault::Type::EngineOut, 50.0, 0.0};
    f.vehicle = 1;
    m.sim.faults.push_back(f);
    const TeamResult r = TeamSimulation(m).run();
    CHECK(r.allVisited());
    CHECK(r.messagesDelivered < r.messagesSent / 2);
}

// Seconds during which two aircraft were flying to the same target.
double sharedTargetTime(const MissionSpec& m) {
    TeamSimulation team(m);
    const std::size_t n = team.size();
    std::vector<std::vector<std::pair<double, int>>> tracks(n);
    for (std::size_t v = 0; v < n; ++v) {
        team.setObserver(v, [&tracks, v](const Frame& f) {
            tracks[v].push_back({f.time, f.mode == FlightMode::Mission ? f.target : -1});
        });
    }
    team.run();
    double shared = 0.0;
    std::size_t len = 0;
    for (const auto& tr : tracks) len = std::max(len, tr.size());
    for (std::size_t i = 0; i < len; ++i) {
        std::vector<int> seen;
        bool dup = false;
        for (const auto& tr : tracks) {
            if (i >= tr.size() || tr[i].second < 0) continue;
            dup = dup || std::find(seen.begin(), seen.end(), tr[i].second) != seen.end();
            seen.push_back(tr[i].second);
        }
        if (dup) shared += 0.02;
    }
    return shared;
}

TEST(out_of_radio_range_teammates_keep_their_targets) {
    // Two aircraft working far apart with a short-range radio: they lose
    // contact for minutes. Each must assume the other carries on, not take
    // over its targets and fly to them too.
    MissionSpec m = MissionSpec::teamDemo(2);
    m.team.comms.range = 2500.0;
    m.team.vehicles[0].start = {-3000.0, 0.0, 100.0};
    m.team.vehicles[1].start = {3000.0, 0.0, 100.0};
    m.waypoints = {{{-4000.0, 2000.0, 120.0}, 30.0}, {{-2500.0, 3500.0, 120.0}, 30.0}, {{-4500.0, 4000.0, 120.0}, 30.0},
                   {{4000.0, 2000.0, 120.0}, 30.0}, {{2500.0, 3500.0, 120.0}, 30.0}, {{4500.0, 4000.0, 120.0}, 30.0}};
    const TeamResult r = TeamSimulation(m).run();
    CHECK(r.success());
    CHECK(r.duplicates == 0);
    CHECK(sharedTargetTime(m) == 0.0);
    // And when a teammate goes quiet while it must be in range (its radio
    // failed), its targets are shared out without waiting.
    MissionSpec f = MissionSpec::teamDemo(3);
    Fault lost{Fault::Type::LinkLoss, 50.0, 0.0};
    lost.vehicle = 1;
    f.sim.faults.push_back(lost);
    const TeamResult rf = TeamSimulation(f).run();
    CHECK(rf.allVisited() && rf.reallocations > 0 && rf.duplicates == 0);
    CHECK(rf.allVisitedAt < 240.0);
}

TEST(team_demo_never_sends_two_aircraft_to_one_target) {
    for (double drop : {0.0, 0.3, 0.6}) {
        MissionSpec m = MissionSpec::teamDemo(4);
        m.team.comms.dropRate = drop;
        CHECK(sharedTargetTime(m) == 0.0);
    }
}

TEST(idle_aircraft_stand_by_until_the_team_is_done) {
    MissionSpec m = MissionSpec::teamDemo(2);
    m.waypoints.resize(1);   // one target, two aircraft
    const TeamResult r = TeamSimulation(m).run();
    CHECK(r.success());
    // The idle one waited in the air for the target to be visited before landing.
    CHECK(r.vehicles[0].time >= r.allVisitedAt - 1e-9 && r.vehicles[1].time >= r.allVisitedAt - 1e-9);
}

MissionSpec randomTeam(Rng& rng) {
    MissionSpec m = MissionSpec::teamDemo(2);
    m.team.vehicles.clear();
    const int nv = 3 + static_cast<int>(rng.uniform() * 4.0);
    while (static_cast<int>(m.team.vehicles.size()) < nv) {
        const double e = -700.0 + 1400.0 * rng.uniform(), n = -700.0 + 1400.0 * rng.uniform();
        const double heading = 360.0 * rng.uniform(), alt = 100.0 + 10.0 * std::floor(3.0 * rng.uniform());
        bool clear = true;
        for (const TeamVehicle& v : m.team.vehicles) clear = clear && std::hypot(v.start.x - e, v.start.y - n) >= 250.0;
        if (!clear) continue;
        TeamVehicle v;
        v.name = "UAV-" + std::to_string(m.team.vehicles.size() + 1);
        v.start = {e, n, alt};
        v.headingDeg = heading;
        m.team.vehicles.push_back(v);
    }
    m.waypoints.clear();
    const int nt = 4 + static_cast<int>(rng.uniform() * 7.0);
    for (int i = 0; i < nt; ++i) {
        m.waypoints.push_back({{-1200.0 + 2400.0 * rng.uniform(), -1200.0 + 2400.0 * rng.uniform(),
                                110.0 + 10.0 * std::floor(3.0 * rng.uniform())}, 30.0});
    }
    m.windSpeed = 8.0 * rng.uniform();
    m.windFromDeg = 360.0 * rng.uniform();
    m.team.comms.dropRate = 0.6 * rng.uniform();
    m.sim.sensors.seed = rng.nextU32();
    if (rng.uniform() < 0.5) {
        const Fault::Type types[] = {Fault::Type::GpsLoss, Fault::Type::LinkLoss, Fault::Type::EngineOut};
        Fault f{types[static_cast<int>(rng.uniform() * 3.0)], 10.0 + 70.0 * rng.uniform(), rng.uniform() < 0.5 ? 0.0 : 30.0};
        f.vehicle = 1 + static_cast<int>(rng.uniform() * nv);
        m.sim.faults.push_back(f);
    }
    return m;
}

TEST(crowded_random_teams_finish_and_keep_apart) {
    // Small area, 3-6 aircraft, heavy radio loss, failures: every run must
    // visit every target safely, and traffic avoidance must beat none.
    Rng rng(2024);
    int lossesWith = 0, lossesWithout = 0;
    double closestWith = 1e9, closestWithout = 1e9;
    for (int i = 0; i < 80; ++i) {
        MissionSpec m = randomTeam(rng);
        const TeamResult with = TeamSimulation(m).run();
        m.team.separation.enabled = false;
        const TeamResult without = TeamSimulation(m).run();
        CHECK(with.success());
        lossesWith += with.separationLosses;
        lossesWithout += without.separationLosses;
        closestWith = std::min(closestWith, with.minSeparation);
        closestWithout = std::min(closestWithout, without.minSeparation);
    }
    std::cout << "  separation losses " << lossesWith << " with avoidance, " << lossesWithout << " without; closest "
              << closestWith << " m vs " << closestWithout << " m\n";
    CHECK(lossesWith < lossesWithout);
    CHECK(closestWith > 30.0);
}

TEST(four_way_crossing_needs_traffic_avoidance) {
    // Four aircraft on the compass points, each assigned the target 45 m short
    // of the middle on its side: they must all meet there, so traffic
    // avoidance has to keep them apart.
    MissionSpec m = MissionSpec::teamDemo(4);
    const double pts[4][3] = {{-2000, 0, 90}, {0, 2000, 180}, {2000, 0, 270}, {0, -2000, 0}};
    m.waypoints.clear();
    for (int i = 0; i < 4; ++i) {
        m.team.vehicles[static_cast<std::size_t>(i)].start = {pts[i][0], pts[i][1], 120.0};
        m.team.vehicles[static_cast<std::size_t>(i)].headingDeg = pts[i][2];
        m.waypoints.push_back({{pts[i][0] * 0.0225, pts[i][1] * 0.0225, 120.0}, 30.0});
        m.waypoints.back().vehicle = i + 1;   // each aircraft must visit the target on its side
    }
    const TeamResult with = TeamSimulation(m).run();
    m.team.separation.enabled = false;
    const TeamResult without = TeamSimulation(m).run();
    CHECK(with.success() && without.success());
    CHECK(without.minSeparation < 30.0);
    CHECK(with.minSeparation > 80.0);
    CHECK(with.separationLosses == 0);
}

TEST(team_mission_round_trips_through_json) {
    MissionSpec m = MissionSpec::teamDemo(3);
    m.team.comms.dropRate = 0.25;
    m.team.separation.minDistance = 150.0;
    Fault f{Fault::Type::GpsLoss, 30.0, 10.0};
    f.vehicle = 3;
    m.sim.faults.push_back(f);
    const MissionSpec back = parseMission(missionToJson(m));
    CHECK(back.team.vehicles.size() == 3 && back.team.vehicles[2].name == "UAV-3");
    CHECK_NEAR(back.team.vehicles[2].start.x, 500.0, 1e-9);
    CHECK_NEAR(back.team.comms.dropRate, 0.25, 1e-12);
    CHECK_NEAR(back.team.separation.minDistance, 150.0, 1e-12);
    CHECK(back.sim.faults.size() == 1 && back.sim.faults[0].vehicle == 3);
    const TeamResult a = TeamSimulation(m).run(), b = TeamSimulation(back).run();
    CHECK(a.time == b.time && a.messagesDelivered == b.messagesDelivered);
    bool threw = false;
    try {
        MissionSpec bad = m;
        bad.sim.faults[0].vehicle = 9;
        parseMission(missionToJson(bad));
    } catch (const std::exception&) {
        threw = true;
    }
    CHECK(threw);
}

TEST(team_replay_has_one_recording_per_aircraft) {
    const MissionSpec m = MissionSpec::teamDemo(2);
    TeamSimulation team(m);
    std::vector<ReplayRecorder> rec(2, ReplayRecorder(2.0));
    for (std::size_t v = 0; v < 2; ++v) team.setObserver(v, [&rec, v](const Frame& f) { rec[v].onFrame(f); });
    const TeamResult r = team.run();
    std::ostringstream out;
    writeTeamReplay(out, m, r, rec);
    const JsonValue j = parseJson(out.str());
    CHECK(j.string("kind", "") == "team");
    const JsonValue* vs = j.get("vehicles");
    CHECK(vs && vs->isArray() && vs->arr.size() == 2);
    const JsonValue* fields = j.get("fields");
    CHECK(fields && fields->arr.size() == 36);
    CHECK(vs->arr[0].get("frames")->arr[3].arr.size() == 36);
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

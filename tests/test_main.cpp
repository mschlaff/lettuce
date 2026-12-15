// Minimal self-contained test runner (no external dependencies).

#include <cmath>
#include <functional>
#include <iostream>
#include <string>
#include <vector>

#include <sstream>

#include "lettuce/ekf.hpp"
#include "lettuce/json.hpp"
#include "lettuce/mission.hpp"
#include "lettuce/montecarlo.hpp"
#include "lettuce/replay.hpp"
#include "lettuce/sim.hpp"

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
    // Throttle that exactly balances drag at 30 m/s: Cd*V^2 / Tmax.
    ControlInputs u;
    u.throttle = ac.params().dragCoeff * 30.0 * 30.0 / ac.params().maxThrustN;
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
    u.throttle = ac.params().dragCoeff * 900.0 / ac.params().maxThrustN;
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
        u.throttle = ac.params().dragCoeff * 900.0 / ac.params().maxThrustN;
        const double radius = 30.0 * 30.0 / (kGravity * std::tan(s.bank));
        const Vec3 center{radius, 0.0, 0.0};  // turning right from heading North
        for (int i = 0; i < 6000; ++i) ac.step(u, 0.05, method);
        return std::abs((ac.state().pos - center).normXY() - radius);
    };
    CHECK(radialError(Integrator::RK4) < radialError(Integrator::Euler));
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
    CHECK_NEAR(Autopilot::trimThrottle(p, 30.0, 0.0), p.dragCoeff * 900.0 / p.maxThrustN, 1e-12);
    // Holding that throttle on a steady 10 degree climb keeps airspeed constant.
    AircraftState s;
    s.airspeed = 30.0;
    s.gamma = deg2rad(10.0);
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

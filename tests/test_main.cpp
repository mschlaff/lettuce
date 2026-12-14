// Minimal self-contained test runner (no external dependencies).

#include <cmath>
#include <functional>
#include <iostream>
#include <string>
#include <vector>

#include <sstream>

#include "uavsim/json.hpp"
#include "uavsim/mission.hpp"
#include "uavsim/replay.hpp"
#include "uavsim/sim.hpp"

using namespace uavsim;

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
        ac.step(ap.update(ac.state(), t, 0.02), 0.02);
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
    Simulation sim(Aircraft({}, s), Autopilot{g}, Navigator{wps});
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
    // Two waypoint events plus the start event.
    CHECK(rec.events().size() == 3);
    CHECK(rec.events()[1].kind == "waypoint");
    // ~10 frames per second of flight.
    const double expected = r.time * 10.0;
    CHECK(std::abs(static_cast<double>(rec.frameCount()) - expected) < 3.0);

    MissionSpec spec;
    spec.name = "test";
    spec.waypoints = wps;
    std::ostringstream json;
    rec.write(json, spec, r);
    CHECK(json.str().find("\"format\": \"uav-sil-sim/replay@1\"") != std::string::npos);
    CHECK(json.str().find("Mission complete") != std::string::npos);
    CHECK(json.str().find("uav-sil-sim/mission@1") != std::string::npos);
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
    m.acceptanceRadius = 45.0;

    const MissionSpec back = parseMission(missionToJson(m));
    CHECK(back.name == m.name);
    CHECK_NEAR(back.windSpeed, 7.5, 1e-9);
    CHECK_NEAR(back.windFromDeg, 225.0, 1e-9);
    CHECK_NEAR(rad2deg(back.aircraft.maxBankRad), 40.0, 1e-9);
    CHECK_NEAR(back.autopilot.altitude.ki, 0.002, 1e-12);
    CHECK(back.sim.integrator == Integrator::Euler);
    CHECK_NEAR(back.acceptanceRadius, 45.0, 1e-9);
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

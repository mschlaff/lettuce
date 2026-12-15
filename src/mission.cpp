#include "lettuce/mission.hpp"

#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>

#include "lettuce/json.hpp"

namespace lettuce {

Vec3 MissionSpec::windVector() const {
    // Wind FROM 270 (West) blows toward the East: +x.
    const double toward = deg2rad(windFromDeg) + kPi;
    return {windSpeed * std::sin(toward), windSpeed * std::cos(toward), 0.0};
}

MissionSpec MissionSpec::demo() {
    MissionSpec m;
    m.name = "Survey box";
    m.waypoints = {
        {{0.0, 1500.0, 120.0}, 30.0},
        {{1500.0, 1500.0, 150.0}, 32.0},
        {{1500.0, 0.0, 150.0}, 35.0},
        {{0.0, 0.0, 100.0}, 28.0},
    };
    return m;
}

namespace {

const JsonValue& section(const JsonValue& root, const char* key) {
    static const JsonValue empty = [] {
        JsonValue v;
        v.type = JsonValue::Type::Object;
        return v;
    }();
    const JsonValue* v = root.get(key);
    if (!v) return empty;
    if (!v->isObject()) throw std::runtime_error(std::string("\"") + key + "\" must be an object");
    return *v;
}

void readGains(const JsonValue& v, PidGains& g) {
    g.kp = v.number("kp", g.kp);
    g.ki = v.number("ki", g.ki);
    g.kd = v.number("kd", g.kd);
}

void require(bool ok, const std::string& msg) {
    if (!ok) throw std::runtime_error(msg);
}

}  // namespace

MissionSpec parseMission(const std::string& text) {
    const JsonValue root = parseJson(text);
    require(root.isObject(), "mission must be a JSON object");
    const std::string format = root.string("format", "lettuce/mission@1");
    // "uav-sil-sim/" is the project's former name; keep reading those files.
    require(format.rfind("lettuce/mission@", 0) == 0 || format.rfind("uav-sil-sim/mission@", 0) == 0,
            "not a Lettuce mission file");

    MissionSpec m;
    m.name = root.string("name", "Custom mission");

    const JsonValue& start = section(root, "start");
    m.startPos = {start.number("e", 0.0), start.number("n", 0.0), start.number("alt", 100.0)};
    m.startHeadingDeg = start.number("headingDeg", 0.0);
    m.startSpeed = start.number("speed", 30.0);

    const JsonValue& wind = section(root, "wind");
    m.windSpeed = wind.number("speed", 0.0);
    m.windFromDeg = wind.number("fromDeg", 0.0);

    const JsonValue& ac = section(root, "aircraft");
    AircraftParams& p = m.aircraft;
    p.massKg = ac.number("massKg", p.massKg);
    p.maxThrustN = ac.number("maxThrustN", p.maxThrustN);
    p.dragCoeff = ac.number("dragCoeff", p.dragCoeff);
    p.tauBank = ac.number("tauBank", p.tauBank);
    p.tauGamma = ac.number("tauGamma", p.tauGamma);
    p.maxBankRad = deg2rad(ac.number("maxBankDeg", rad2deg(p.maxBankRad)));
    p.maxGammaRad = deg2rad(ac.number("maxGammaDeg", rad2deg(p.maxGammaRad)));
    p.minAirspeed = ac.number("minAirspeed", p.minAirspeed);

    const JsonValue& ap = section(root, "autopilot");
    readGains(section(ap, "heading"), m.autopilot.heading);
    readGains(section(ap, "altitude"), m.autopilot.altitude);
    readGains(section(ap, "airspeed"), m.autopilot.airspeed);
    m.autopilot.throttleFeedForward = ap.boolean("throttleFeedForward", true);

    const JsonValue& sim = section(root, "sim");
    const std::string integ = sim.string("integrator", "RK4");
    require(integ == "RK4" || integ == "Euler", "\"integrator\" must be \"RK4\" or \"Euler\"");
    m.sim.integrator = integ == "RK4" ? Integrator::RK4 : Integrator::Euler;
    const double physicsHz = sim.number("physicsHz", 100.0);
    m.sim.physicsDt = 1.0 / physicsHz;
    m.sim.controlDivider = static_cast<int>(sim.number("controlDivider", 2.0));
    m.sim.maxTime = sim.number("maxTime", 600.0);
    m.acceptanceRadius = sim.number("acceptanceRadius", 60.0);

    const JsonValue* wps = root.get("waypoints");
    require(wps && wps->isArray(), "\"waypoints\" must be an array");
    for (const JsonValue& w : wps->arr) {
        require(w.isObject(), "each waypoint must be an object");
        m.waypoints.push_back({{w.number("e", 0.0), w.number("n", 0.0), w.number("alt", 100.0)},
                               w.number("speed", 30.0)});
    }

    // Sanity checks: catch values that would make the model meaningless.
    require(!m.waypoints.empty(), "mission needs at least one waypoint");
    require(physicsHz >= 10.0 && physicsHz <= 1000.0, "physicsHz must be between 10 and 1000");
    require(m.sim.controlDivider >= 1 && m.sim.controlDivider <= 50, "controlDivider must be 1-50");
    require(m.sim.maxTime > 0.0 && m.sim.maxTime <= 7200.0, "maxTime must be 0-7200 s");
    require(p.massKg > 0.0 && p.maxThrustN > 0.0 && p.dragCoeff > 0.0, "mass, thrust and drag must be positive");
    require(p.tauBank > 0.0 && p.tauGamma > 0.0, "time constants must be positive");
    require(p.maxBankRad > 0.0 && p.maxBankRad < deg2rad(80.0), "maxBankDeg must be 0-80");
    require(p.maxGammaRad > 0.0 && p.maxGammaRad < deg2rad(45.0), "maxGammaDeg must be 0-45");
    require(m.startSpeed >= p.minAirspeed, "start speed is below minAirspeed");
    require(m.windSpeed >= 0.0 && m.windSpeed < m.startSpeed, "wind must be slower than the aircraft");
    require(m.acceptanceRadius > 0.0, "acceptanceRadius must be positive");
    return m;
}

std::string missionToJson(const MissionSpec& m, int indent) {
    const std::string i1(static_cast<std::size_t>(indent), ' ');
    const std::string i2 = i1 + i1;
    std::ostringstream o;
    o << std::setprecision(10);
    auto gains = [&o](const PidGains& g) {
        o << "{\"kp\": " << g.kp << ", \"ki\": " << g.ki << ", \"kd\": " << g.kd << "}";
    };
    std::string name;
    for (char c : m.name) {
        if (c == '"' || c == '\\') name += '\\';
        name += c;
    }
    o << "{\n"
      << i1 << "\"format\": \"lettuce/mission@1\",\n"
      << i1 << "\"name\": \"" << name << "\",\n"
      << i1 << "\"start\": {\"e\": " << m.startPos.x << ", \"n\": " << m.startPos.y
      << ", \"alt\": " << m.startPos.z << ", \"headingDeg\": " << m.startHeadingDeg
      << ", \"speed\": " << m.startSpeed << "},\n"
      << i1 << "\"wind\": {\"speed\": " << m.windSpeed << ", \"fromDeg\": " << m.windFromDeg << "},\n"
      << i1 << "\"aircraft\": {\"massKg\": " << m.aircraft.massKg
      << ", \"maxThrustN\": " << m.aircraft.maxThrustN << ", \"dragCoeff\": " << m.aircraft.dragCoeff
      << ", \"tauBank\": " << m.aircraft.tauBank << ", \"tauGamma\": " << m.aircraft.tauGamma
      << ", \"maxBankDeg\": " << rad2deg(m.aircraft.maxBankRad)
      << ", \"maxGammaDeg\": " << rad2deg(m.aircraft.maxGammaRad)
      << ", \"minAirspeed\": " << m.aircraft.minAirspeed << "},\n"
      << i1 << "\"autopilot\": {\"heading\": ";
    gains(m.autopilot.heading);
    o << ", \"altitude\": ";
    gains(m.autopilot.altitude);
    o << ", \"airspeed\": ";
    gains(m.autopilot.airspeed);
    o << ", \"throttleFeedForward\": " << (m.autopilot.throttleFeedForward ? "true" : "false") << "},\n"
      << i1 << "\"sim\": {\"integrator\": \"" << (m.sim.integrator == Integrator::RK4 ? "RK4" : "Euler")
      << "\", \"physicsHz\": " << 1.0 / m.sim.physicsDt << ", \"controlDivider\": " << m.sim.controlDivider
      << ", \"maxTime\": " << m.sim.maxTime << ", \"acceptanceRadius\": " << m.acceptanceRadius << "},\n"
      << i1 << "\"waypoints\": [\n";
    for (std::size_t i = 0; i < m.waypoints.size(); ++i) {
        const Waypoint& w = m.waypoints[i];
        o << i2 << "{\"e\": " << w.pos.x << ", \"n\": " << w.pos.y << ", \"alt\": " << w.pos.z
          << ", \"speed\": " << w.airspeed << "}" << (i + 1 < m.waypoints.size() ? ",\n" : "\n");
    }
    o << i1 << "]\n}";
    return o.str();
}

Simulation buildSimulation(const MissionSpec& m) {
    AircraftState s;
    s.pos = m.startPos;
    s.airspeed = m.startSpeed;
    s.heading = wrapPi(deg2rad(m.startHeadingDeg));

    Aircraft aircraft(m.aircraft, s);
    aircraft.wind = m.windVector();

    AutopilotGains g = m.autopilot;
    g.heading.outMin = -m.aircraft.maxBankRad;
    g.heading.outMax = m.aircraft.maxBankRad;
    g.altitude.outMin = -m.aircraft.maxGammaRad;
    g.altitude.outMax = m.aircraft.maxGammaRad;
    g.airspeed.outMin = 0.0;
    g.airspeed.outMax = 1.0;

    return Simulation(aircraft, Autopilot{g}, Navigator{m.waypoints, m.acceptanceRadius}, m.sim);
}

}  // namespace lettuce

#include "lettuce/mission.hpp"

#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>

#include "lettuce/json.hpp"
#include "lettuce/search.hpp"

namespace lettuce {

namespace {
constexpr double kEarthRadius = 6378137.0;  // m, WGS84 equatorial radius
}

Vec3 GeoOrigin::toEnu(double latDeg, double lonDeg, double alt) const {
    return {deg2rad(lonDeg - lon) * kEarthRadius * std::cos(deg2rad(lat)),
            deg2rad(latDeg - lat) * kEarthRadius, alt};
}

void GeoOrigin::toGeo(double east, double north, double& latDeg, double& lonDeg) const {
    latDeg = lat + rad2deg(north / kEarthRadius);
    lonDeg = lon + rad2deg(east / (kEarthRadius * std::cos(deg2rad(lat))));
}

Vec3 MissionSpec::windVector() const {
    // Wind FROM 270 (West) blows toward the East: +x.
    const double toward = deg2rad(windFromDeg) + kPi;
    return {windSpeed * std::sin(toward), windSpeed * std::cos(toward), 0.0};
}

MissionSpec MissionSpec::demo() {
    MissionSpec m;
    m.name = "Survey box";
    // Rogers Dry Lake (Edwards flight test area): flat, open, and big enough.
    m.origin = {true, 34.921944, -117.8275, "Rogers Dry Lake, California"};
    m.waypoints = {
        {{0.0, 1500.0, 120.0}, 30.0},
        {{1500.0, 1500.0, 150.0}, 32.0},
        {{1500.0, 0.0, 150.0}, 35.0},
        {{0.0, 0.0, 100.0}, 28.0},
    };
    return m;
}

MissionSpec MissionSpec::teamDemo(int n) {
    MissionSpec m = demo();
    m.name = "Team survey";
    m.startPos = {0.0, 0.0, 100.0};
    m.waypoints = {
        {{-600.0, 1400.0, 120.0}, 30.0}, {{300.0, 2300.0, 120.0}, 30.0},  {{1500.0, 2600.0, 130.0}, 30.0},
        {{2400.0, 1800.0, 130.0}, 30.0}, {{1700.0, 1000.0, 120.0}, 30.0}, {{2600.0, 300.0, 120.0}, 30.0},
        {{900.0, 1700.0, 120.0}, 30.0},  {{-300.0, 2700.0, 130.0}, 30.0},
    };
    for (int i = 0; i < n; ++i) {
        TeamVehicle v;
        v.name = "UAV-" + std::to_string(i + 1);
        v.start = {250.0 * i, 0.0, 100.0};
        v.headingDeg = 0.0;
        m.team.vehicles.push_back(v);
    }
    return m;
}

MissionSpec MissionSpec::searchDemo(int n) {
    MissionSpec m = teamDemo(n);
    m.name = "Search and supply drop";
    m.search.enabled = true;
    m.search.trees = 0.3;
    m.search.lookalikes = 5;
    m.windSpeed = 5.0;
    m.windFromDeg = 250.0;
    m.sim.environment.gustSigma = 1.0;
    m.waypoints.clear();
    for (const Vec3& c : {Vec3{-600.0, 1200.0, 100.0}, Vec3{-300.0, 2700.0, 100.0}, Vec3{900.0, 2900.0, 100.0}, Vec3{1100.0, 1200.0, 100.0}}) {
        m.waypoints.push_back({c, 30.0});
    }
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

    if (const JsonValue* o = root.get("origin"); o && o->type != JsonValue::Type::Null) {
        require(o->isObject(), "\"origin\" must be an object");
        m.origin.set = true;
        m.origin.lat = o->number("lat", 0.0);
        m.origin.lon = o->number("lon", 0.0);
        m.origin.name = o->string("name", "");
        require(o->get("lat") && o->get("lon"), "origin needs both lat and lon");
        require(m.origin.lat >= -85.0 && m.origin.lat <= 85.0, "origin lat must be -85 to 85");
        require(m.origin.lon >= -180.0 && m.origin.lon <= 180.0, "origin lon must be -180 to 180");
    }
    // A point may be given in meters (e, n) or, with an origin, as lat/lon.
    auto readPoint = [&m](const JsonValue& v, double defAlt) {
        const double alt = v.number("alt", defAlt);
        if (v.get("lat") || v.get("lon")) {
            require(m.origin.set, "points given as lat/lon need an \"origin\"");
            require(v.get("lat") && v.get("lon"), "a point needs both lat and lon");
            return m.origin.toEnu(v.number("lat", 0.0), v.number("lon", 0.0), alt);
        }
        return Vec3{v.number("e", 0.0), v.number("n", 0.0), alt};
    };

    const JsonValue& start = section(root, "start");
    m.startPos = readPoint(start, 100.0);
    m.startHeadingDeg = start.number("headingDeg", 0.0);
    m.startSpeed = start.number("speed", 30.0);

    const JsonValue& wind = section(root, "wind");
    m.windSpeed = wind.number("speed", 0.0);
    m.windFromDeg = wind.number("fromDeg", 0.0);

    const JsonValue& ac = section(root, "aircraft");
    AircraftParams& p = m.aircraft;
    p.massKg = ac.number("massKg", p.massKg);
    p.maxThrustN = ac.number("maxThrustN", p.maxThrustN);
    // (An older "dragCoeff" key, from the lumped drag model, is ignored.)
    p.wingSpanM = ac.number("wingSpanM", p.wingSpanM);
    p.wingAreaM2 = ac.number("wingAreaM2", p.wingAreaM2);
    p.cd0 = ac.number("cd0", p.cd0);
    p.oswald = ac.number("oswald", p.oswald);
    p.energyWh = ac.number("energyWh", p.energyWh);
    p.propEfficiency = ac.number("propEfficiency", p.propEfficiency);
    p.avionicsW = ac.number("avionicsW", p.avionicsW);
    p.cruiseSpeed = ac.number("cruiseSpeed", p.cruiseSpeed);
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
    if (const JsonValue* am = ap.get("assumedModel"); am && am->type != JsonValue::Type::Null) {
        require(am->isObject(), "\"assumedModel\" must be an object");
        m.hasAssumedModel = true;
        m.assumedMassKg = am->number("massKg", p.massKg);
        m.assumedMaxThrustN = am->number("maxThrustN", p.maxThrustN);
        m.assumedCd0 = am->number("cd0", p.cd0);
        require(m.assumedMassKg > 0.0 && m.assumedMaxThrustN > 0.0 && m.assumedCd0 > 0.0,
                "assumedModel values must be positive");
    }

    const JsonValue& sim = section(root, "sim");
    const std::string integ = sim.string("integrator", "RK4");
    require(integ == "RK4" || integ == "Euler", "\"integrator\" must be \"RK4\" or \"Euler\"");
    m.sim.integrator = integ == "RK4" ? Integrator::RK4 : Integrator::Euler;
    const double physicsHz = sim.number("physicsHz", 100.0);
    m.sim.physicsDt = 1.0 / physicsHz;
    m.sim.controlDivider = static_cast<int>(sim.number("controlDivider", 2.0));
    // Missions have no time limit: a flight ends when it's done or out of
    // energy. (An older "maxTime" key is ignored.)
    GuidanceConfig& g = m.guidance;
    g.acceptanceRadius = sim.number("acceptanceRadius", 60.0);

    const JsonValue& gd = section(root, "guidance");
    g.pathFollowing = gd.boolean("pathFollowing", true);
    g.pathGain = gd.number("pathGain", g.pathGain);
    const double approachDeg = gd.number("approachDeg", 60.0);
    g.approachRad = deg2rad(approachDeg);
    g.loiterRadius = gd.number("loiterRadius", g.loiterRadius);

    const JsonValue& sn = section(root, "sensors");
    SensorConfig& sc = m.sim.sensors;
    sc.enabled = sn.boolean("enabled", true);
    const double seed = sn.number("seed", 1.0);
    require(seed >= 0.0 && seed <= 4294967295.0 && std::floor(seed) == seed,
            "seed must be a whole number 0-4294967295");
    sc.seed = static_cast<std::uint32_t>(seed);
    sc.gpsHz = sn.number("gpsHz", sc.gpsHz);
    sc.gpsPosSigma = sn.number("gpsPosSigma", sc.gpsPosSigma);
    sc.gpsAltSigma = sn.number("gpsAltSigma", sc.gpsAltSigma);
    sc.gpsVelSigma = sn.number("gpsVelSigma", sc.gpsVelSigma);
    sc.headingSigmaDeg = sn.number("headingSigmaDeg", sc.headingSigmaDeg);
    sc.headingBiasDeg = sn.number("headingBiasDeg", sc.headingBiasDeg);
    sc.airspeedSigma = sn.number("airspeedSigma", sc.airspeedSigma);
    sc.baroSigma = sn.number("baroSigma", sc.baroSigma);
    sc.baroBias = sn.number("baroBias", sc.baroBias);
    sc.attitudeSigmaDeg = sn.number("attitudeSigmaDeg", sc.attitudeSigmaDeg);

    const JsonValue& camSec = section(root, "camera");
    CameraConfig& cc = m.sim.camera;
    cc.enabled = camSec.boolean("enabled", cc.enabled);
    const double widthPx = camSec.number("widthPx", cc.widthPx), heightPx = camSec.number("heightPx", cc.heightPx);
    require(widthPx >= 64 && widthPx <= 8192 && heightPx >= 64 && heightPx <= 8192 &&
                std::floor(widthPx) == widthPx && std::floor(heightPx) == heightPx,
            "camera widthPx and heightPx must be whole numbers 64-8192");
    cc.widthPx = static_cast<int>(widthPx);
    cc.heightPx = static_cast<int>(heightPx);
    cc.hfovDeg = camSec.number("hfovDeg", cc.hfovDeg);
    cc.rateHz = camSec.number("rateHz", cc.rateHz);
    cc.slewDegPerS = camSec.number("slewDegPerS", cc.slewDegPerS);
    cc.pixelSigma = camSec.number("pixelSigma", cc.pixelSigma);
    cc.gimbalSigmaDeg = camSec.number("gimbalSigmaDeg", cc.gimbalSigmaDeg);
    cc.minDepressionDeg = camSec.number("minDepressionDeg", cc.minDepressionDeg);
    cc.maxRange = camSec.number("maxRange", cc.maxRange);
    cc.cueSigma = camSec.number("cueSigma", cc.cueSigma);
    require(cc.hfovDeg >= 1.0 && cc.hfovDeg <= 120.0, "camera hfovDeg must be 1-120");
    require(cc.rateHz >= 0.2 && cc.rateHz <= 50.0, "camera rateHz must be 0.2-50");
    require(cc.slewDegPerS >= 1.0 && cc.slewDegPerS <= 1000.0, "camera slewDegPerS must be 1-1000");
    require(cc.pixelSigma >= 0.0 && cc.gimbalSigmaDeg >= 0.0 && cc.cueSigma >= 0.0,
            "camera noise values can't be negative");
    require(cc.minDepressionDeg >= 1.0 && cc.minDepressionDeg <= 89.0, "camera minDepressionDeg must be 1-89");
    require(cc.maxRange > 0.0, "camera maxRange must be positive");

    const JsonValue& en = section(root, "environment");
    m.sim.environment.gustSigma = en.number("gustSigma", 0.0);
    m.sim.environment.gustTau = en.number("gustTau", 3.0);

    const JsonValue& fs = section(root, "failsafe");
    FailsafeConfig& f = m.failsafe;
    f.gpsHoldAfter = fs.number("gpsHoldAfter", f.gpsHoldAfter);
    f.gpsRtlAfter = fs.number("gpsRtlAfter", f.gpsRtlAfter);
    f.linkRtlAfter = fs.number("linkRtlAfter", f.linkRtlAfter);
    f.rtlAltitude = fs.number("rtlAltitude", f.rtlAltitude);
    f.glideSpeed = fs.number("glideSpeed", f.glideSpeed);
    f.energyReserveS = fs.number("energyReserveS", f.energyReserveS);
    f.energyMargin = fs.number("energyMargin", f.energyMargin);

    if (const JsonValue* faults = root.get("faults")) {
        require(faults->isArray(), "\"faults\" must be an array");
        for (const JsonValue& v : faults->arr) {
            require(v.isObject(), "each fault must be an object");
            const std::string type = v.string("type", "");
            Fault fault;
            if (type == "gpsLoss") fault.type = Fault::Type::GpsLoss;
            else if (type == "linkLoss") fault.type = Fault::Type::LinkLoss;
            else if (type == "engineOut") fault.type = Fault::Type::EngineOut;
            else require(false, "fault type must be \"gpsLoss\", \"linkLoss\" or \"engineOut\"");
            fault.start = v.number("start", 0.0);
            fault.duration = v.number("duration", 0.0);
            fault.vehicle = static_cast<int>(v.number("vehicle", 1.0));
            require(fault.start >= 0.0 && fault.duration >= 0.0, "fault start and duration can't be negative");
            m.sim.faults.push_back(fault);
        }
    }

    const JsonValue* wps = root.get("waypoints");
    require(wps && wps->isArray(), "\"waypoints\" must be an array");
    for (const JsonValue& w : wps->arr) {
        require(w.isObject(), "each waypoint must be an object");
        m.waypoints.push_back({readPoint(w, 100.0), w.number("speed", 30.0)});
        m.waypoints.back().vehicle = static_cast<int>(w.number("vehicle", 0.0));
    }

    if (const JsonValue* sv = root.get("search"); sv && sv->type != JsonValue::Type::Null) {
        require(sv->isObject(), "\"search\" must be an object");
        m.search.enabled = true;
        m.search.subject = sv->string("subject", m.search.subject);
        m.search.altitude = sv->number("altitude", m.search.altitude);
        m.search.dropAltitude = sv->number("dropAltitude", m.search.dropAltitude);
        m.search.trees = sv->number("trees", m.search.trees);
        m.search.lookalikes = static_cast<int>(sv->number("lookalikes", m.search.lookalikes));
    }

    if (const JsonValue* tv = root.get("team"); tv && tv->type != JsonValue::Type::Null) {
        require(tv->isObject(), "\"team\" must be an object");
        TeamSpec& t = m.team;
        if (const JsonValue* vs = tv->get("vehicles")) {
            require(vs->isArray(), "team \"vehicles\" must be an array");
            for (const JsonValue& v : vs->arr) {
                require(v.isObject(), "each team vehicle must be an object");
                TeamVehicle tvh;
                tvh.name = v.string("name", "UAV-" + std::to_string(t.vehicles.size() + 1));
                tvh.start = readPoint(v, 100.0);
                tvh.headingDeg = v.number("headingDeg", 0.0);
                tvh.speed = v.number("speed", 30.0);
                require(tvh.speed >= p.minAirspeed, "a team vehicle's start speed is below minAirspeed");
                t.vehicles.push_back(tvh);
            }
        }
        const JsonValue& cm = section(*tv, "comms");
        t.comms.rateHz = cm.number("rateHz", t.comms.rateHz);
        t.comms.range = cm.number("range", t.comms.range);
        t.comms.dropRate = cm.number("dropRate", t.comms.dropRate);
        t.comms.lostAfter = cm.number("lostAfter", t.comms.lostAfter);
        const JsonValue& sp = section(*tv, "separation");
        t.separation.enabled = sp.boolean("enabled", t.separation.enabled);
        t.separation.minDistance = sp.number("minDistance", t.separation.minDistance);
        t.separation.verticalBuffer = sp.number("verticalBuffer", t.separation.verticalBuffer);
        t.separation.lookahead = sp.number("lookahead", t.separation.lookahead);
        t.separation.turnDeg = sp.number("turnDeg", t.separation.turnDeg);
        t.reallocateAfter = tv->number("reallocateAfter", t.reallocateAfter);
        require(t.vehicles.size() <= 8, "a team can have at most 8 vehicles");
        require(t.comms.rateHz >= 0.2 && t.comms.rateHz <= 10.0, "comms rateHz must be 0.2-10");
        require(t.comms.range > 0.0, "comms range must be positive");
        require(t.comms.dropRate >= 0.0 && t.comms.dropRate <= 0.95, "comms dropRate must be 0-0.95");
        require(t.comms.lostAfter > 1.0 / t.comms.rateHz, "comms lostAfter must be longer than one broadcast period");
        require(t.separation.minDistance >= 20.0 && t.separation.minDistance <= 1000.0,
                "separation minDistance must be 20-1000 m");
        require(t.separation.verticalBuffer >= 0.0, "separation verticalBuffer can't be negative");
        require(t.separation.lookahead >= 0.0 && t.separation.lookahead <= 120.0, "separation lookahead must be 0-120 s");
        require(t.separation.turnDeg >= 10.0 && t.separation.turnDeg <= 90.0, "separation turnDeg must be 10-90");
        require(t.reallocateAfter >= 0.0, "reallocateAfter can't be negative");
    }
    if (m.team.active()) {
        for (const Fault& ft : m.sim.faults) {
            require(ft.vehicle >= 1 && ft.vehicle <= static_cast<int>(m.team.vehicles.size()),
                    "a fault's vehicle must be one of the team's aircraft");
        }
        for (const Waypoint& w : m.waypoints) {
            require(w.vehicle >= 0 && w.vehicle <= static_cast<int>(m.team.vehicles.size()),
                    "a target's vehicle must be 0 (any) or one of the team's aircraft");
        }
    }

    // Sanity checks: catch values that would make the model meaningless.
    require(!m.waypoints.empty(), "mission needs at least one waypoint");
    require(physicsHz >= 10.0 && physicsHz <= 1000.0, "physicsHz must be between 10 and 1000");
    require(m.sim.controlDivider >= 1 && m.sim.controlDivider <= 50, "controlDivider must be 1-50");
    require(p.massKg > 0.0 && p.maxThrustN > 0.0 && p.cd0 > 0.0, "mass, thrust and cd0 must be positive");
    require(p.wingSpanM > 0.0 && p.wingAreaM2 > 0.0, "wing span and area must be positive");
    require(p.oswald > 0.0 && p.oswald <= 1.0, "oswald must be 0-1");
    require(p.energyWh > 0.0, "energyWh must be positive");
    require(p.propEfficiency > 0.0 && p.propEfficiency <= 1.0, "propEfficiency must be 0-1");
    require(p.avionicsW >= 0.0, "avionicsW can't be negative");
    require(p.cruiseSpeed >= p.minAirspeed, "cruiseSpeed is below minAirspeed");
    require(p.tauBank > 0.0 && p.tauGamma > 0.0, "time constants must be positive");
    require(p.maxBankRad > 0.0 && p.maxBankRad < deg2rad(80.0), "maxBankDeg must be 0-80");
    require(p.maxGammaRad > 0.0 && p.maxGammaRad < deg2rad(45.0), "maxGammaDeg must be 0-45");
    require(m.startSpeed >= p.minAirspeed, "start speed is below minAirspeed");
    require(m.windSpeed >= 0.0 && m.windSpeed < m.startSpeed, "wind must be slower than the aircraft");
    require(g.acceptanceRadius > 0.0, "acceptanceRadius must be positive");
    require(g.pathGain > 0.0 && g.pathGain <= 1.0, "pathGain must be 0-1");
    require(approachDeg >= 10.0 && approachDeg <= 90.0, "approachDeg must be 10-90");
    require(g.loiterRadius >= 50.0 && g.loiterRadius <= 5000.0, "loiterRadius must be 50-5000 m");
    require(sc.gpsHz >= 0.5 && sc.gpsHz <= 50.0, "gpsHz must be 0.5-50");
    require(sc.gpsPosSigma >= 0.0 && sc.gpsAltSigma >= 0.0 && sc.gpsVelSigma >= 0.0 &&
                sc.headingSigmaDeg >= 0.0 && sc.airspeedSigma >= 0.0 && sc.baroSigma >= 0.0 &&
                sc.attitudeSigmaDeg >= 0.0,
            "sensor noise values can't be negative");
    require(std::abs(sc.headingBiasDeg) <= 30.0, "headingBiasDeg must be -30 to 30");
    require(m.sim.environment.gustSigma >= 0.0 && m.sim.environment.gustSigma <= 10.0,
            "gustSigma must be 0-10 m/s");
    require(m.sim.environment.gustTau > 0.0, "gustTau must be positive");
    require(f.gpsHoldAfter > 0.0 && f.linkRtlAfter > 0.0, "failsafe times must be positive");
    require(f.gpsRtlAfter > f.gpsHoldAfter, "gpsRtlAfter must be longer than gpsHoldAfter");
    require(f.rtlAltitude >= 20.0 && f.rtlAltitude <= 3000.0, "rtlAltitude must be 20-3000 m");
    require(f.glideSpeed >= p.minAirspeed, "glideSpeed is below minAirspeed");
    require(f.energyReserveS >= 0.0, "energyReserveS can't be negative");
    require(f.energyMargin >= 1.0, "energyMargin must be at least 1");
    if (m.search.enabled) {
        const SearchSpec& s = m.search;
        require(s.subject == "hiker" || s.subject == "campsite", "search subject must be \"hiker\" or \"campsite\"");
        require(s.altitude >= 100.0 && s.altitude <= 1000.0, "search altitude must be 100-1000 m");
        require(s.dropAltitude >= 40.0 && s.dropAltitude <= 300.0, "search dropAltitude must be 40-300 m");
        require(s.trees >= 0.0 && s.trees <= 0.8, "search trees must be 0-0.8");
        require(s.lookalikes >= 0 && s.lookalikes <= 30, "search lookalikes must be 0-30");
        require(m.waypoints.size() >= 3, "a search area needs at least three corners");
        double area = 0.0;
        for (std::size_t i = 0; i < m.waypoints.size(); ++i) {
            const Vec3 &a = m.waypoints[i].pos, &b = m.waypoints[(i + 1) % m.waypoints.size()].pos;
            area += 0.5 * (a.x * b.y - b.x * a.y);
        }
        require(std::abs(area) >= 10000.0, "the search area is too small (under 1 hectare)");
        require(cc.enabled, "a search needs the camera on");
        require(cc.minDepressionDeg <= 35.0 && cc.maxRange >= 2.0 * s.altitude,
                "the camera can't see the ground it searches: lower minDepressionDeg or raise maxRange");
        require(searchStrips(m).size() <= 200, "the search area is too big for this altitude (over 200 strips)");
    }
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
      << i1 << "\"name\": \"" << name << "\",\n";
    if (m.origin.set) {
        std::string place;
        for (char c : m.origin.name) {
            if (c == '"' || c == '\\') place += '\\';
            place += c;
        }
        o << i1 << "\"origin\": {\"lat\": " << m.origin.lat << ", \"lon\": " << m.origin.lon
          << ", \"name\": \"" << place << "\"},\n";
    }
    o << i1 << "\"start\": {\"e\": " << m.startPos.x << ", \"n\": " << m.startPos.y
      << ", \"alt\": " << m.startPos.z << ", \"headingDeg\": " << m.startHeadingDeg
      << ", \"speed\": " << m.startSpeed << "},\n"
      << i1 << "\"wind\": {\"speed\": " << m.windSpeed << ", \"fromDeg\": " << m.windFromDeg << "},\n"
      << i1 << "\"aircraft\": {\"massKg\": " << m.aircraft.massKg
      << ", \"wingSpanM\": " << m.aircraft.wingSpanM << ", \"wingAreaM2\": " << m.aircraft.wingAreaM2
      << ", \"cd0\": " << m.aircraft.cd0 << ", \"oswald\": " << m.aircraft.oswald
      << ", \"maxThrustN\": " << m.aircraft.maxThrustN
      << ", \"tauBank\": " << m.aircraft.tauBank << ", \"tauGamma\": " << m.aircraft.tauGamma
      << ", \"maxBankDeg\": " << rad2deg(m.aircraft.maxBankRad)
      << ", \"maxGammaDeg\": " << rad2deg(m.aircraft.maxGammaRad)
      << ", \"minAirspeed\": " << m.aircraft.minAirspeed << ", \"cruiseSpeed\": " << m.aircraft.cruiseSpeed
      << ", \"energyWh\": " << m.aircraft.energyWh << ", \"propEfficiency\": " << m.aircraft.propEfficiency
      << ", \"avionicsW\": " << m.aircraft.avionicsW << "},\n"
      << i1 << "\"autopilot\": {\"heading\": ";
    gains(m.autopilot.heading);
    o << ", \"altitude\": ";
    gains(m.autopilot.altitude);
    o << ", \"airspeed\": ";
    gains(m.autopilot.airspeed);
    o << ", \"throttleFeedForward\": " << (m.autopilot.throttleFeedForward ? "true" : "false");
    if (m.hasAssumedModel) {
        o << ", \"assumedModel\": {\"massKg\": " << m.assumedMassKg << ", \"maxThrustN\": " << m.assumedMaxThrustN
          << ", \"cd0\": " << m.assumedCd0 << "}";
    }
    o << "},\n"
      << i1 << "\"sim\": {\"integrator\": \"" << (m.sim.integrator == Integrator::RK4 ? "RK4" : "Euler")
      << "\", \"physicsHz\": " << 1.0 / m.sim.physicsDt << ", \"controlDivider\": " << m.sim.controlDivider
      << ", \"acceptanceRadius\": " << m.guidance.acceptanceRadius << "},\n";
    const GuidanceConfig& g = m.guidance;
    o << i1 << "\"guidance\": {\"pathFollowing\": " << (g.pathFollowing ? "true" : "false")
      << ", \"pathGain\": " << g.pathGain << ", \"approachDeg\": " << rad2deg(g.approachRad)
      << ", \"loiterRadius\": " << g.loiterRadius << "},\n";
    const SensorConfig& sc = m.sim.sensors;
    o << i1 << "\"sensors\": {\"enabled\": " << (sc.enabled ? "true" : "false")
      << ", \"seed\": " << sc.seed << ", \"gpsHz\": " << sc.gpsHz
      << ", \"gpsPosSigma\": " << sc.gpsPosSigma << ", \"gpsAltSigma\": " << sc.gpsAltSigma
      << ", \"gpsVelSigma\": " << sc.gpsVelSigma << ", \"headingSigmaDeg\": " << sc.headingSigmaDeg
      << ", \"headingBiasDeg\": " << sc.headingBiasDeg << ", \"airspeedSigma\": " << sc.airspeedSigma
      << ", \"baroSigma\": " << sc.baroSigma << ", \"baroBias\": " << sc.baroBias
      << ", \"attitudeSigmaDeg\": " << sc.attitudeSigmaDeg << "},\n";
    const CameraConfig& cc = m.sim.camera;
    o << i1 << "\"camera\": {\"enabled\": " << (cc.enabled ? "true" : "false")
      << ", \"widthPx\": " << cc.widthPx << ", \"heightPx\": " << cc.heightPx << ", \"hfovDeg\": " << cc.hfovDeg
      << ", \"rateHz\": " << cc.rateHz << ", \"slewDegPerS\": " << cc.slewDegPerS << ", \"pixelSigma\": " << cc.pixelSigma
      << ", \"gimbalSigmaDeg\": " << cc.gimbalSigmaDeg << ", \"minDepressionDeg\": " << cc.minDepressionDeg
      << ", \"maxRange\": " << cc.maxRange << ", \"cueSigma\": " << cc.cueSigma << "},\n";
    o << i1 << "\"environment\": {\"gustSigma\": " << m.sim.environment.gustSigma
      << ", \"gustTau\": " << m.sim.environment.gustTau << "},\n";
    const FailsafeConfig& f = m.failsafe;
    o << i1 << "\"failsafe\": {\"gpsHoldAfter\": " << f.gpsHoldAfter << ", \"gpsRtlAfter\": " << f.gpsRtlAfter
      << ", \"linkRtlAfter\": " << f.linkRtlAfter << ", \"rtlAltitude\": " << f.rtlAltitude
      << ", \"glideSpeed\": " << f.glideSpeed << ", \"energyReserveS\": " << f.energyReserveS
      << ", \"energyMargin\": " << f.energyMargin << "},\n";
    o << i1 << "\"faults\": [";
    for (std::size_t i = 0; i < m.sim.faults.size(); ++i) {
        const Fault& ft = m.sim.faults[i];
        o << (i ? ", " : "") << "{\"type\": \"" << faultTypeName(ft.type) << "\", \"start\": " << ft.start
          << ", \"duration\": " << ft.duration;
        if (m.team.active()) o << ", \"vehicle\": " << ft.vehicle;
        o << "}";
    }
    o << "],\n" << i1 << "\"waypoints\": [\n";
    for (std::size_t i = 0; i < m.waypoints.size(); ++i) {
        const Waypoint& w = m.waypoints[i];
        o << i2 << "{\"e\": " << w.pos.x << ", \"n\": " << w.pos.y << ", \"alt\": " << w.pos.z
          << ", \"speed\": " << w.airspeed;
        if (m.team.active() && w.vehicle > 0) o << ", \"vehicle\": " << w.vehicle;
        o << "}" << (i + 1 < m.waypoints.size() ? ",\n" : "\n");
    }
    o << i1 << "]";
    if (m.search.enabled) {
        o << ",\n" << i1 << "\"search\": {\"subject\": \"" << m.search.subject << "\", \"altitude\": " << m.search.altitude
          << ", \"dropAltitude\": " << m.search.dropAltitude
          << ", \"trees\": " << m.search.trees << ", \"lookalikes\": " << m.search.lookalikes << "}";
    }
    if (!m.team.vehicles.empty()) {
        const TeamSpec& t = m.team;
        o << ",\n" << i1 << "\"team\": {\"vehicles\": [";
        for (std::size_t i = 0; i < t.vehicles.size(); ++i) {
            const TeamVehicle& v = t.vehicles[i];
            std::string vname;
            for (char c : v.name) {
                if (c == '"' || c == '\\') vname += '\\';
                vname += c;
            }
            o << (i ? ", " : "") << "{\"name\": \"" << vname << "\", \"e\": " << v.start.x << ", \"n\": " << v.start.y
              << ", \"alt\": " << v.start.z << ", \"headingDeg\": " << v.headingDeg << ", \"speed\": " << v.speed << "}";
        }
        o << "], \"comms\": {\"rateHz\": " << t.comms.rateHz << ", \"range\": " << t.comms.range
          << ", \"dropRate\": " << t.comms.dropRate << ", \"lostAfter\": " << t.comms.lostAfter
          << "}, \"separation\": {\"enabled\": " << (t.separation.enabled ? "true" : "false")
          << ", \"minDistance\": " << t.separation.minDistance << ", \"verticalBuffer\": " << t.separation.verticalBuffer
          << ", \"lookahead\": " << t.separation.lookahead << ", \"turnDeg\": " << t.separation.turnDeg
          << "}, \"reallocateAfter\": " << t.reallocateAfter << "}";
    }
    o << "\n}";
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

    GuidanceConfig guidance = m.guidance;
    guidance.maxBankRad = m.aircraft.maxBankRad;
    Simulation sim(aircraft, Autopilot{g}, Navigator{m.waypoints, guidance, m.failsafe}, m.sim);
    if (m.hasAssumedModel) {
        AircraftParams assumed = m.aircraft;
        assumed.massKg = m.assumedMassKg;
        assumed.maxThrustN = m.assumedMaxThrustN;
        assumed.cd0 = m.assumedCd0;
        sim.setAutopilotModel(assumed);
    }
    return sim;
}

}  // namespace lettuce

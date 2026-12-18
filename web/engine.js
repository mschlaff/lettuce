// JavaScript port of the Lettuce flight engine, used by the browser mission
// planner. It mirrors the C++ code operation for operation: model, RK4/Euler,
// PID, autopilot, sensors, EKF, guidance, failsafe state machine, faults,
// gusts, simulation loop and replay recorder. tools/parity.js checks in CI
// that both produce the same flight for the same mission file. The C++
// simulator remains the source of truth: change it first, then mirror the
// change here, keeping the order of floating-point operations and random
// draws identical.
//
// Works in the browser (window.Lettuce) and in Node (module.exports).

(function (root) {
  "use strict";

  const PI = 3.14159265358979323846;
  const GRAVITY = 9.80665;
  const deg2rad = (d) => (d * PI) / 180.0;
  const rad2deg = (r) => (r * 180.0) / PI;
  const clamp = (v, lo, hi) => (v < lo ? lo : v > hi ? hi : v);

  // Same as C++ wrapPi: JS % on doubles behaves like std::fmod.
  function wrapPi(a) {
    a = (a + PI) % (2.0 * PI);
    if (a < 0.0) a += 2.0 * PI;
    return a - PI;
  }

  // ---------------------------------------------------------------- random

  // mulberry32, bit for bit the same as lettuce::Rng.
  class Rng {
    constructor(seed) { this.s = seed | 0; }
    nextU32() {
      this.s = (this.s + 0x6D2B79F5) | 0;
      let t = Math.imul(this.s ^ (this.s >>> 15), 1 | this.s);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return (t ^ (t >>> 14)) >>> 0;
    }
    uniform() { return (this.nextU32() + 0.5) / 4294967296.0; }
    gaussian() {
      const u1 = this.uniform();
      const u2 = this.uniform();
      return Math.sqrt(-2.0 * Math.log(u1)) * Math.cos(2.0 * PI * u2);
    }
  }

  // ---------------------------------------------------------------- geo

  // Mirrors lettuce::GeoOrigin: local tangent plane around the origin.
  const EARTH_RADIUS = 6378137.0;
  function geoToEnu(origin, lat, lon) {
    return [deg2rad(lon - origin.lon) * EARTH_RADIUS * Math.cos(deg2rad(origin.lat)),
            deg2rad(lat - origin.lat) * EARTH_RADIUS];
  }
  function enuToGeo(origin, e, n) {
    return [origin.lat + rad2deg(n / EARTH_RADIUS),
            origin.lon + rad2deg(e / (EARTH_RADIUS * Math.cos(deg2rad(origin.lat))))];
  }

  // ---------------------------------------------------------------- mission

  const DEFAULT_MISSION = Object.freeze({
    format: "lettuce/mission@1",
    name: "Survey box",
    origin: { lat: 34.921944, lon: -117.8275, name: "Rogers Dry Lake, California" },
    start: { e: 0, n: 0, alt: 100, headingDeg: 0, speed: 30 },
    wind: { speed: 0, fromDeg: 0 },
    // Altius-600 class (see AircraftParams in aircraft.hpp).
    aircraft: {
      massKg: 12.25, wingSpanM: 2.54, wingAreaM2: 0.33, cd0: 0.04, oswald: 0.75, maxThrustN: 28,
      tauBank: 0.5, tauGamma: 1, maxBankDeg: 35, maxGammaDeg: 8, minAirspeed: 21, cruiseSpeed: 30,
      energyWh: 1770, propEfficiency: 0.55, avionicsW: 15,
    },
    autopilot: {
      heading: { kp: 1.2, ki: 0, kd: 0 },
      altitude: { kp: 0.012, ki: 0.001, kd: 0 },
      airspeed: { kp: 0.08, ki: 0.04, kd: 0 },
      throttleFeedForward: true,
    },
    sim: { integrator: "RK4", physicsHz: 100, controlDivider: 2, acceptanceRadius: 60 },
    guidance: { pathFollowing: true, pathGain: 0.015, approachDeg: 60, loiterRadius: 200 },
    sensors: {
      enabled: true, seed: 1, gpsHz: 5, gpsPosSigma: 1.5, gpsAltSigma: 3, gpsVelSigma: 0.15,
      headingSigmaDeg: 1, headingBiasDeg: 3, airspeedSigma: 0.4, baroSigma: 0.5, baroBias: 4,
      attitudeSigmaDeg: 0.3,
    },
    environment: { gustSigma: 0, gustTau: 3 },
    camera: { enabled: true, widthPx: 1280, heightPx: 720, hfovDeg: 30, rateHz: 5, slewDegPerS: 240, pixelSigma: 1.5, gimbalSigmaDeg: 0.1, minDepressionDeg: 15, maxRange: 3000, cueSigma: 20 },
    failsafe: { gpsHoldAfter: 3, gpsRtlAfter: 30, linkRtlAfter: 10, rtlAltitude: 120, glideSpeed: 24, energyReserveS: 300, energyMargin: 1.3 },
    faults: [],
    waypoints: [
      { e: 0, n: 1500, alt: 120, speed: 30 },
      { e: 1500, n: 1500, alt: 150, speed: 32 },
      { e: 1500, n: 0, alt: 150, speed: 35 },
      { e: 0, n: 0, alt: 100, speed: 28 },
    ],
  });

  const FAULT_TYPES = ["gpsLoss", "linkLoss", "engineOut"];

  function clone(o) { return JSON.parse(JSON.stringify(o)); }

  // Fills defaults and validates with the same rules and messages as the
  // C++ parseMission. Throws Error on invalid input.
  function normalizeMission(input) {
    if (!input || typeof input !== "object" || Array.isArray(input)) throw new Error("mission must be a JSON object");
    const fmt = input.format === undefined || input.format === null ? "lettuce/mission@1" : input.format;
    if (typeof fmt !== "string") throw new Error('"format" must be a string');
    if (!(fmt.startsWith("lettuce/mission@") || fmt.startsWith("uav-sil-sim/mission@"))) throw new Error("not a Lettuce mission file");

    const d = DEFAULT_MISSION;
    const req = (ok, msg) => { if (!ok) throw new Error(msg); };
    const sec = (obj, key) => {
      const v = obj[key];
      if (v === undefined || v === null) return {};
      if (typeof v !== "object" || Array.isArray(v)) throw new Error(`"${key}" must be an object`);
      return v;
    };
    const num = (obj, key, fallback) => {
      const v = obj[key];
      if (v === undefined || v === null) return fallback;
      if (typeof v !== "number" || !isFinite(v)) throw new Error(`"${key}" must be a number`);
      return v;
    };
    const bool = (obj, key, def) => {
      const v = obj[key];
      if (v === undefined || v === null) return def;
      if (typeof v !== "boolean") throw new Error(`"${key}" must be true or false`);
      return v;
    };
    const str = (obj, key, def) => {
      const v = obj[key];
      if (v === undefined || v === null) return def;
      if (typeof v !== "string") throw new Error(`"${key}" must be a string`);
      return v;
    };
    const gains = (obj, def) => ({ kp: num(obj, "kp", def.kp), ki: num(obj, "ki", def.ki), kd: num(obj, "kd", def.kd) });

    const m = { format: "lettuce/mission@1", name: str(input, "name", "Custom mission"), origin: null };

    if (input.origin !== undefined && input.origin !== null) {
      const o = sec(input, "origin");
      m.origin = { lat: num(o, "lat", 0), lon: num(o, "lon", 0), name: str(o, "name", "") };
      req(o.lat != null && o.lon != null, "origin needs both lat and lon");
      req(m.origin.lat >= -85 && m.origin.lat <= 85, "origin lat must be -85 to 85");
      req(m.origin.lon >= -180 && m.origin.lon <= 180, "origin lon must be -180 to 180");
    }
    // A point may be given in meters (e, n) or, with an origin, as lat/lon.
    const point = (v, defAlt) => {
      const alt = num(v, "alt", defAlt);
      if (v.lat != null || v.lon != null) {
        req(m.origin, 'points given as lat/lon need an "origin"');
        req(v.lat != null && v.lon != null, "a point needs both lat and lon");
        const [e, n] = geoToEnu(m.origin, num(v, "lat", 0), num(v, "lon", 0));
        return { e, n, alt };
      }
      return { e: num(v, "e", 0), n: num(v, "n", 0), alt };
    };

    const start = sec(input, "start");
    const sp = point(start, 100);
    m.start = { e: sp.e, n: sp.n, alt: sp.alt, headingDeg: num(start, "headingDeg", 0), speed: num(start, "speed", 30) };
    const wind = sec(input, "wind");
    m.wind = { speed: num(wind, "speed", 0), fromDeg: num(wind, "fromDeg", 0) };

    const ac = sec(input, "aircraft");
    m.aircraft = {
      massKg: num(ac, "massKg", d.aircraft.massKg),
      wingSpanM: num(ac, "wingSpanM", d.aircraft.wingSpanM),
      wingAreaM2: num(ac, "wingAreaM2", d.aircraft.wingAreaM2),
      cd0: num(ac, "cd0", d.aircraft.cd0),
      oswald: num(ac, "oswald", d.aircraft.oswald),
      maxThrustN: num(ac, "maxThrustN", d.aircraft.maxThrustN),
      tauBank: num(ac, "tauBank", d.aircraft.tauBank),
      tauGamma: num(ac, "tauGamma", d.aircraft.tauGamma),
      maxBankDeg: num(ac, "maxBankDeg", d.aircraft.maxBankDeg),
      maxGammaDeg: num(ac, "maxGammaDeg", d.aircraft.maxGammaDeg),
      minAirspeed: num(ac, "minAirspeed", d.aircraft.minAirspeed),
      cruiseSpeed: num(ac, "cruiseSpeed", d.aircraft.cruiseSpeed),
      energyWh: num(ac, "energyWh", d.aircraft.energyWh),
      propEfficiency: num(ac, "propEfficiency", d.aircraft.propEfficiency),
      avionicsW: num(ac, "avionicsW", d.aircraft.avionicsW),
    };

    const ap = sec(input, "autopilot");
    m.autopilot = {
      heading: gains(sec(ap, "heading"), d.autopilot.heading),
      altitude: gains(sec(ap, "altitude"), d.autopilot.altitude),
      airspeed: gains(sec(ap, "airspeed"), d.autopilot.airspeed),
      throttleFeedForward: bool(ap, "throttleFeedForward", true),
      assumedModel: null,
    };
    if (ap.assumedModel !== undefined && ap.assumedModel !== null) {
      const am = sec(ap, "assumedModel");
      m.autopilot.assumedModel = {
        massKg: num(am, "massKg", m.aircraft.massKg), maxThrustN: num(am, "maxThrustN", m.aircraft.maxThrustN),
        cd0: num(am, "cd0", m.aircraft.cd0),
      };
      const a = m.autopilot.assumedModel;
      req(a.massKg > 0 && a.maxThrustN > 0 && a.cd0 > 0, "assumedModel values must be positive");
    }

    const sim = sec(input, "sim");
    const integrator = str(sim, "integrator", "RK4");
    req(integrator === "RK4" || integrator === "Euler", '"integrator" must be "RK4" or "Euler"');
    m.sim = {
      integrator,
      physicsHz: num(sim, "physicsHz", 100),
      controlDivider: Math.trunc(num(sim, "controlDivider", 2)),
      acceptanceRadius: num(sim, "acceptanceRadius", 60),
    };

    const gd = sec(input, "guidance");
    m.guidance = {
      pathFollowing: bool(gd, "pathFollowing", true),
      pathGain: num(gd, "pathGain", d.guidance.pathGain),
      approachDeg: num(gd, "approachDeg", 60),
      loiterRadius: num(gd, "loiterRadius", d.guidance.loiterRadius),
    };

    const sn = sec(input, "sensors");
    const ds = d.sensors;
    const enabled = bool(sn, "enabled", true);
    const seed = num(sn, "seed", 1);
    req(seed >= 0 && seed <= 4294967295 && Math.floor(seed) === seed, "seed must be a whole number 0-4294967295");
    m.sensors = {
      enabled, seed,
      gpsHz: num(sn, "gpsHz", ds.gpsHz),
      gpsPosSigma: num(sn, "gpsPosSigma", ds.gpsPosSigma),
      gpsAltSigma: num(sn, "gpsAltSigma", ds.gpsAltSigma),
      gpsVelSigma: num(sn, "gpsVelSigma", ds.gpsVelSigma),
      headingSigmaDeg: num(sn, "headingSigmaDeg", ds.headingSigmaDeg),
      headingBiasDeg: num(sn, "headingBiasDeg", ds.headingBiasDeg),
      airspeedSigma: num(sn, "airspeedSigma", ds.airspeedSigma),
      baroSigma: num(sn, "baroSigma", ds.baroSigma),
      baroBias: num(sn, "baroBias", ds.baroBias),
      attitudeSigmaDeg: num(sn, "attitudeSigmaDeg", ds.attitudeSigmaDeg),
    };

    const cm = sec(input, "camera");
    const dc = d.camera;
    m.camera = {
      enabled: bool(cm, "enabled", dc.enabled),
      widthPx: num(cm, "widthPx", dc.widthPx), heightPx: num(cm, "heightPx", dc.heightPx),
      hfovDeg: num(cm, "hfovDeg", dc.hfovDeg), rateHz: num(cm, "rateHz", dc.rateHz), slewDegPerS: num(cm, "slewDegPerS", dc.slewDegPerS),
      pixelSigma: num(cm, "pixelSigma", dc.pixelSigma), gimbalSigmaDeg: num(cm, "gimbalSigmaDeg", dc.gimbalSigmaDeg),
      minDepressionDeg: num(cm, "minDepressionDeg", dc.minDepressionDeg), maxRange: num(cm, "maxRange", dc.maxRange),
      cueSigma: num(cm, "cueSigma", dc.cueSigma),
    };
    {
      const c = m.camera;
      req(c.widthPx >= 64 && c.widthPx <= 8192 && c.heightPx >= 64 && c.heightPx <= 8192 &&
          Math.floor(c.widthPx) === c.widthPx && Math.floor(c.heightPx) === c.heightPx,
          "camera widthPx and heightPx must be whole numbers 64-8192");
      req(c.hfovDeg >= 1 && c.hfovDeg <= 120, "camera hfovDeg must be 1-120");
      req(c.rateHz >= 0.2 && c.rateHz <= 50, "camera rateHz must be 0.2-50");
      req(c.slewDegPerS >= 1 && c.slewDegPerS <= 1000, "camera slewDegPerS must be 1-1000");
      req(c.pixelSigma >= 0 && c.gimbalSigmaDeg >= 0 && c.cueSigma >= 0, "camera noise values can't be negative");
      req(c.minDepressionDeg >= 1 && c.minDepressionDeg <= 89, "camera minDepressionDeg must be 1-89");
      req(c.maxRange > 0, "camera maxRange must be positive");
    }

    const en = sec(input, "environment");
    m.environment = { gustSigma: num(en, "gustSigma", 0), gustTau: num(en, "gustTau", 3) };

    const fs = sec(input, "failsafe");
    const df = d.failsafe;
    m.failsafe = {
      gpsHoldAfter: num(fs, "gpsHoldAfter", df.gpsHoldAfter),
      gpsRtlAfter: num(fs, "gpsRtlAfter", df.gpsRtlAfter),
      linkRtlAfter: num(fs, "linkRtlAfter", df.linkRtlAfter),
      rtlAltitude: num(fs, "rtlAltitude", df.rtlAltitude),
      glideSpeed: num(fs, "glideSpeed", df.glideSpeed),
      energyReserveS: num(fs, "energyReserveS", df.energyReserveS),
      energyMargin: num(fs, "energyMargin", df.energyMargin),
    };

    m.faults = [];
    if (input.faults !== undefined && input.faults !== null) {
      req(Array.isArray(input.faults), '"faults" must be an array');
      for (const f of input.faults) {
        req(f && typeof f === "object" && !Array.isArray(f), "each fault must be an object");
        const type = str(f, "type", "");
        req(FAULT_TYPES.includes(type), 'fault type must be "gpsLoss", "linkLoss" or "engineOut"');
        const fault = { type, start: num(f, "start", 0), duration: num(f, "duration", 0), vehicle: Math.trunc(num(f, "vehicle", 1)) };
        req(fault.start >= 0 && fault.duration >= 0, "fault start and duration can't be negative");
        m.faults.push(fault);
      }
    }

    req(Array.isArray(input.waypoints), '"waypoints" must be an array');
    m.waypoints = [];
    for (const w of input.waypoints) {
      req(w && typeof w === "object" && !Array.isArray(w), "each waypoint must be an object");
      const wp = point(w, 100);
      const wv = Math.trunc(num(w, "vehicle", 0));
      m.waypoints.push(wv ? { e: wp.e, n: wp.n, alt: wp.alt, speed: num(w, "speed", 30), vehicle: wv } : { e: wp.e, n: wp.n, alt: wp.alt, speed: num(w, "speed", 30) });
    }

    m.team = null;
    if (input.team !== undefined && input.team !== null) {
      const tv = sec(input, "team");
      const t = { vehicles: [], comms: {}, separation: {}, reallocateAfter: num(tv, "reallocateAfter", 2.0) };
      if (tv.vehicles !== undefined && tv.vehicles !== null) {
        req(Array.isArray(tv.vehicles), 'team "vehicles" must be an array');
        for (const v of tv.vehicles) {
          req(v && typeof v === "object" && !Array.isArray(v), "each team vehicle must be an object");
          const pt = point(v, 100);
          const veh = { name: str(v, "name", `UAV-${t.vehicles.length + 1}`), e: pt.e, n: pt.n, alt: pt.alt,
            headingDeg: num(v, "headingDeg", 0), speed: num(v, "speed", 30) };
          req(veh.speed >= m.aircraft.minAirspeed, "a team vehicle's start speed is below minAirspeed");
          t.vehicles.push(veh);
        }
      }
      const cm = sec(tv, "comms"), sp = sec(tv, "separation");
      t.comms = { rateHz: num(cm, "rateHz", 2.0), range: num(cm, "range", 20000.0), dropRate: num(cm, "dropRate", 0.1), lostAfter: num(cm, "lostAfter", 5.0) };
      t.separation = { enabled: bool(sp, "enabled", true), minDistance: num(sp, "minDistance", 120.0), verticalBuffer: num(sp, "verticalBuffer", 30.0),
        lookahead: num(sp, "lookahead", 30.0), turnDeg: num(sp, "turnDeg", 45.0) };
      req(t.vehicles.length <= 8, "a team can have at most 8 vehicles");
      req(t.comms.rateHz >= 0.2 && t.comms.rateHz <= 10, "comms rateHz must be 0.2-10");
      req(t.comms.range > 0, "comms range must be positive");
      req(t.comms.dropRate >= 0 && t.comms.dropRate <= 0.95, "comms dropRate must be 0-0.95");
      req(t.comms.lostAfter > 1.0 / t.comms.rateHz, "comms lostAfter must be longer than one broadcast period");
      req(t.separation.minDistance >= 20 && t.separation.minDistance <= 1000, "separation minDistance must be 20-1000 m");
      req(t.separation.verticalBuffer >= 0, "separation verticalBuffer can't be negative");
      req(t.separation.lookahead >= 0 && t.separation.lookahead <= 120, "separation lookahead must be 0-120 s");
      req(t.separation.turnDeg >= 10 && t.separation.turnDeg <= 90, "separation turnDeg must be 10-90");
      req(t.reallocateAfter >= 0, "reallocateAfter can't be negative");
      m.team = t;
    }
    m.search = null;
    if (input.search !== undefined && input.search !== null) {
      const sv = sec(input, "search");
      m.search = { subject: str(sv, "subject", "hiker"), altitude: num(sv, "altitude", 250), dropAltitude: num(sv, "dropAltitude", 60),
        trees: num(sv, "trees", 0), lookalikes: Math.trunc(num(sv, "lookalikes", 0)) };
    }
    if (m.team && m.team.vehicles.length >= 2) {
      for (const ft of m.faults) req(ft.vehicle >= 1 && ft.vehicle <= m.team.vehicles.length, "a fault's vehicle must be one of the team's aircraft");
      for (const w of m.waypoints) req((w.vehicle || 0) >= 0 && (w.vehicle || 0) <= m.team.vehicles.length, "a target's vehicle must be 0 (any) or one of the team's aircraft");
    }

    const p = m.aircraft, g = m.guidance, sc = m.sensors, f = m.failsafe;
    req(m.waypoints.length > 0, "mission needs at least one waypoint");
    req(m.sim.physicsHz >= 10 && m.sim.physicsHz <= 1000, "physicsHz must be between 10 and 1000");
    req(m.sim.controlDivider >= 1 && m.sim.controlDivider <= 50, "controlDivider must be 1-50");
    req(p.massKg > 0 && p.maxThrustN > 0 && p.cd0 > 0, "mass, thrust and cd0 must be positive");
    req(p.wingSpanM > 0 && p.wingAreaM2 > 0, "wing span and area must be positive");
    req(p.oswald > 0 && p.oswald <= 1, "oswald must be 0-1");
    req(p.energyWh > 0, "energyWh must be positive");
    req(p.propEfficiency > 0 && p.propEfficiency <= 1, "propEfficiency must be 0-1");
    req(p.avionicsW >= 0, "avionicsW can't be negative");
    req(p.cruiseSpeed >= p.minAirspeed, "cruiseSpeed is below minAirspeed");
    req(p.tauBank > 0 && p.tauGamma > 0, "time constants must be positive");
    req(p.maxBankDeg > 0 && p.maxBankDeg < 80, "maxBankDeg must be 0-80");
    req(p.maxGammaDeg > 0 && p.maxGammaDeg < 45, "maxGammaDeg must be 0-45");
    req(m.start.speed >= p.minAirspeed, "start speed is below minAirspeed");
    req(m.wind.speed >= 0 && m.wind.speed < m.start.speed, "wind must be slower than the aircraft");
    req(m.sim.acceptanceRadius > 0, "acceptanceRadius must be positive");
    req(g.pathGain > 0 && g.pathGain <= 1, "pathGain must be 0-1");
    req(g.approachDeg >= 10 && g.approachDeg <= 90, "approachDeg must be 10-90");
    req(g.loiterRadius >= 50 && g.loiterRadius <= 5000, "loiterRadius must be 50-5000 m");
    req(sc.gpsHz >= 0.5 && sc.gpsHz <= 50, "gpsHz must be 0.5-50");
    req(sc.gpsPosSigma >= 0 && sc.gpsAltSigma >= 0 && sc.gpsVelSigma >= 0 && sc.headingSigmaDeg >= 0 &&
        sc.airspeedSigma >= 0 && sc.baroSigma >= 0 && sc.attitudeSigmaDeg >= 0, "sensor noise values can't be negative");
    req(Math.abs(sc.headingBiasDeg) <= 30, "headingBiasDeg must be -30 to 30");
    req(m.environment.gustSigma >= 0 && m.environment.gustSigma <= 10, "gustSigma must be 0-10 m/s");
    req(m.environment.gustTau > 0, "gustTau must be positive");
    req(f.gpsHoldAfter > 0 && f.linkRtlAfter > 0, "failsafe times must be positive");
    req(f.gpsRtlAfter > f.gpsHoldAfter, "gpsRtlAfter must be longer than gpsHoldAfter");
    req(f.rtlAltitude >= 20 && f.rtlAltitude <= 3000, "rtlAltitude must be 20-3000 m");
    req(f.glideSpeed >= p.minAirspeed, "glideSpeed is below minAirspeed");
    req(f.energyReserveS >= 0, "energyReserveS can't be negative");
    req(f.energyMargin >= 1, "energyMargin must be at least 1");
    if (m.search) {
      const q = m.search, ps = m.waypoints;
      req(q.subject === "hiker" || q.subject === "campsite", 'search subject must be "hiker" or "campsite"');
      req(q.altitude >= 100 && q.altitude <= 1000, "search altitude must be 100-1000 m");
      req(q.dropAltitude >= 40 && q.dropAltitude <= 300, "search dropAltitude must be 40-300 m");
      req(q.trees >= 0 && q.trees <= 0.8, "search trees must be 0-0.8");
      req(q.lookalikes >= 0 && q.lookalikes <= 30, "search lookalikes must be 0-30");
      req(ps.length >= 3, "a search area needs at least three corners");
      const area = ps.reduce((s, a, i) => { const b = ps[(i + 1) % ps.length]; return s + 0.5 * (a.e * b.n - b.e * a.n); }, 0.0);
      req(Math.abs(area) >= 10000, "the search area is too small (under 1 hectare)");
      req(m.camera.enabled, "a search needs the camera on");
      req(m.camera.minDepressionDeg <= 35 && m.camera.maxRange >= 2 * q.altitude,
        "the camera can't see the ground it searches: lower minDepressionDeg or raise maxRange");
      req(searchStrips(m).length <= 200, "the search area is too big for this altitude (over 200 strips)");
    }
    return m;
  }

  function windVector(m) {
    const toward = deg2rad(m.wind.fromDeg) + PI;
    return [m.wind.speed * Math.sin(toward), m.wind.speed * Math.cos(toward)];
  }

  // ---------------------------------------------------------------- PID

  class Pid {
    constructor(g) { this.g = g; this.integral = 0.0; this.prev = 0.0; this.hasPrev = false; }
    update(error, measurement, dt, feedForward = 0.0) {
      const g = this.g;
      const p = g.kp * error;
      let d = 0.0;
      if (this.hasPrev && dt > 0.0) d = (-g.kd * (measurement - this.prev)) / dt;
      this.prev = measurement;
      this.hasPrev = true;
      const newIntegral = this.integral + error * dt;
      const unclamped = feedForward + p + g.ki * newIntegral + d;
      const out = clamp(unclamped, g.outMin, g.outMax);
      const satHigh = unclamped > g.outMax && error > 0.0;
      const satLow = unclamped < g.outMin && error < 0.0;
      if (!satHigh && !satLow) this.integral = newIntegral;
      return out;
    }
  }

  // ---------------------------------------------------------------- model

  const AIR_DENSITY = 1.225;
  // Mirrors dragForce / powerDraw / levelPower in aircraft.cpp.
  function dragForce(P, airspeed, bank, gamma) {
    const v = Math.max(airspeed, P.minAirspeed);
    const qS = 0.5 * AIR_DENSITY * v * v * P.wingAreaM2;
    const lift = (P.massKg * GRAVITY * Math.cos(gamma)) / Math.max(Math.cos(bank), 0.2);
    const cl = lift / qS;
    const ar = (P.wingSpanM * P.wingSpanM) / P.wingAreaM2;
    return qS * (P.cd0 + (cl * cl) / (PI * P.oswald * ar));
  }
  const powerDraw = (P, thrustN, airspeed) => (thrustN * Math.max(airspeed, P.minAirspeed)) / P.propEfficiency + P.avionicsW;
  const levelPower = (P, airspeed) => powerDraw(P, dragForce(P, airspeed, 0.0, 0.0), airspeed);

  // State: { x, y, z, airspeed, heading, bank, gamma } (radians). wind: [e, n, u].
  function derivative(P, wind, engineFailed, s, u) {
    const v = Math.max(s.airspeed, P.minAirspeed);
    const throttle = clamp(u.throttle, 0.0, 1.0);
    const bankCmd = clamp(u.bankCmd, -P.maxBankRad, P.maxBankRad);
    const gammaCmd = clamp(u.gammaCmd, -P.maxGammaRad, P.maxGammaRad);
    const thrust = engineFailed ? 0.0 : throttle * P.maxThrustN;
    const drag = dragForce(P, v, s.bank, s.gamma);
    const horiz = v * Math.cos(s.gamma);
    return {
      vx: horiz * Math.sin(s.heading) + wind[0],
      vy: horiz * Math.cos(s.heading) + wind[1],
      vz: v * Math.sin(s.gamma) + wind[2],
      airspeedDot: (thrust - drag) / P.massKg - GRAVITY * Math.sin(s.gamma),
      headingDot: (GRAVITY * Math.tan(s.bank)) / v,
      bankDot: (bankCmd - s.bank) / P.tauBank,
      gammaDot: (gammaCmd - s.gamma) / P.tauGamma,
    };
  }

  function addScaled(s, d, h) {
    return {
      x: s.x + d.vx * h, y: s.y + d.vy * h, z: s.z + d.vz * h,
      airspeed: s.airspeed + d.airspeedDot * h,
      heading: s.heading + d.headingDot * h,
      bank: s.bank + d.bankDot * h,
      gamma: s.gamma + d.gammaDot * h,
    };
  }

  function step(P, wind, engineFailed, s, u, dt, rk4) {
    let n;
    if (!rk4) {
      n = addScaled(s, derivative(P, wind, engineFailed, s, u), dt);
    } else {
      const k1 = derivative(P, wind, engineFailed, s, u);
      const k2 = derivative(P, wind, engineFailed, addScaled(s, k1, dt / 2.0), u);
      const k3 = derivative(P, wind, engineFailed, addScaled(s, k2, dt / 2.0), u);
      const k4 = derivative(P, wind, engineFailed, addScaled(s, k3, dt), u);
      const v = (a, b, c, d) => (((a + b * 2.0) + c * 2.0) + d) / 6.0;   // Vec3 ops, as in C++
      const sc = (a, b, c, d) => (a + 2.0 * b + 2.0 * c + d) / 6.0;
      n = addScaled(s, {
        vx: v(k1.vx, k2.vx, k3.vx, k4.vx), vy: v(k1.vy, k2.vy, k3.vy, k4.vy), vz: v(k1.vz, k2.vz, k3.vz, k4.vz),
        airspeedDot: sc(k1.airspeedDot, k2.airspeedDot, k3.airspeedDot, k4.airspeedDot),
        headingDot: sc(k1.headingDot, k2.headingDot, k3.headingDot, k4.headingDot),
        bankDot: sc(k1.bankDot, k2.bankDot, k3.bankDot, k4.bankDot),
        gammaDot: sc(k1.gammaDot, k2.gammaDot, k3.gammaDot, k4.gammaDot),
      }, dt);
    }
    n.heading = wrapPi(n.heading);
    n.airspeed = Math.max(n.airspeed, P.minAirspeed);
    return n;
  }

  // NavState.fromTruth
  function navFromTruth(s, wind) {
    const horiz = s.airspeed * Math.cos(s.gamma);
    return {
      x: s.x, y: s.y, z: s.z,
      velE: horiz * Math.sin(s.heading) + wind[0], velN: horiz * Math.cos(s.heading) + wind[1],
      heading: s.heading, airspeed: s.airspeed, gamma: s.gamma, bank: s.bank,
      windE: wind[0], windN: wind[1], sigE: 0.0, sigN: 0.0, corrEN: 0.0,
    };
  }

  // ---------------------------------------------------------------- sensors

  class SensorSuite {
    constructor(c, controlHz) {
      this.c = c;
      this.rng = new Rng(c.seed);
      this.gpsEvery = Math.max(1, Math.round(controlHz / c.gpsHz));
      this.baroEvery = Math.max(1, Math.round(controlHz / 10.0));
    }
    sample(k, s, wind, gpsAvailable) {
      const c = this.c, rng = this.rng;
      const attSigma = deg2rad(c.attitudeSigmaDeg);
      const r = { hasBaro: false, baroAlt: 0.0, hasGps: false, gpsE: 0.0, gpsN: 0.0, gpsH: 0.0, gpsVelE: 0.0, gpsVelN: 0.0 };
      r.heading = wrapPi(s.heading + deg2rad(c.headingBiasDeg) + deg2rad(c.headingSigmaDeg) * rng.gaussian());
      r.airspeed = s.airspeed + c.airspeedSigma * rng.gaussian();
      r.bank = s.bank + attSigma * rng.gaussian();
      r.gamma = s.gamma + attSigma * rng.gaussian();
      if (k % this.baroEvery === 0) {
        r.hasBaro = true;
        r.baroAlt = s.z + c.baroBias + c.baroSigma * rng.gaussian();
      }
      if (k % this.gpsEvery === 0) {
        const ne = rng.gaussian();
        const nn = rng.gaussian();
        const nh = rng.gaussian();
        const nve = rng.gaussian();
        const nvn = rng.gaussian();
        if (gpsAvailable) {
          r.hasGps = true;
          r.gpsE = s.x + c.gpsPosSigma * ne;
          r.gpsN = s.y + c.gpsPosSigma * nn;
          r.gpsH = s.z + c.gpsAltSigma * nh;
          const horiz = s.airspeed * Math.cos(s.gamma);
          r.gpsVelE = horiz * Math.sin(s.heading) + wind[0] + c.gpsVelSigma * nve;
          r.gpsVelN = horiz * Math.cos(s.heading) + wind[1] + c.gpsVelSigma * nvn;
        }
      }
      return r;
    }
  }

  // ---------------------------------------------------------------- EKF

  // Mirrors lettuce::NavEkf. x = [e, n, h, windE, windN, headingBias, baroBias, gustE, gustN].
  const N = 9, iE = 0, iN = 1, iH = 2, iWE = 3, iWN = 4, iBH = 5, iBB = 6, iGE = 7, iGN = 8;
  const Q_POS = 0.02, Q_WIND = 0.04, Q_HEADING_BIAS = 1e-7, Q_BARO_BIAS = 0.01;
  const GUST_SIGMA = 1.5, GUST_TAU = 3.0;

  class NavEkf {
    constructor(s, start) {
      this.rGpsPos = s.gpsPosSigma * s.gpsPosSigma;
      this.rGpsAlt = s.gpsAltSigma * s.gpsAltSigma;
      this.rVel = s.gpsVelSigma * s.gpsVelSigma;
      this.rBaro = s.baroSigma * s.baroSigma;
      this.headingSigma = deg2rad(s.headingSigmaDeg);
      this.airspeedSigma = s.airspeedSigma;
      this.attitudeSigma = deg2rad(s.attitudeSigmaDeg);
      this.x = new Array(N).fill(0.0);
      this.P = Array.from({ length: N }, () => new Array(N).fill(0.0));
      this.prev = null;
      this.x[iE] = start[0]; this.x[iN] = start[1]; this.x[iH] = start[2];
      const P = this.P;
      P[iE][iE] = 9.0; P[iN][iN] = 9.0; P[iH][iH] = 9.0;
      P[iWE][iWE] = 25.0; P[iWN][iWN] = 25.0;
      P[iBH][iBH] = deg2rad(5.0) * deg2rad(5.0);
      P[iBB][iBB] = 25.0;
      P[iGE][iGE] = GUST_SIGMA * GUST_SIGMA;
      P[iGN][iGN] = GUST_SIGMA * GUST_SIGMA;
    }

    predict(va, psiMeasured, gamma, dt) {
      const x = this.x, P = this.P;
      const psi = psiMeasured - x[iBH];
      const c = va * Math.cos(gamma);
      const sinPsi = Math.sin(psi);
      const cosPsi = Math.cos(psi);
      const decay = Math.exp(-dt / GUST_TAU);
      x[iE] += (c * sinPsi + x[iWE] + x[iGE]) * dt;
      x[iN] += (c * cosPsi + x[iWN] + x[iGN]) * dt;
      x[iH] += va * Math.sin(gamma) * dt;
      x[iGE] *= decay;
      x[iGN] *= decay;

      const F = Array.from({ length: N }, () => new Array(N).fill(0.0));
      for (let i = 0; i < N; ++i) F[i][i] = 1.0;
      F[iE][iWE] = dt;
      F[iE][iBH] = -c * cosPsi * dt;
      F[iN][iWN] = dt;
      F[iN][iBH] = c * sinPsi * dt;
      F[iE][iGE] = dt;
      F[iN][iGN] = dt;
      F[iGE][iGE] = decay;
      F[iGN][iGN] = decay;

      const FP = Array.from({ length: N }, () => new Array(N).fill(0.0));
      for (let i = 0; i < N; ++i) {
        for (let j = 0; j < N; ++j) {
          let sum = 0.0;
          for (let k = 0; k < N; ++k) sum += F[i][k] * P[k][j];
          FP[i][j] = sum;
        }
      }
      for (let i = 0; i < N; ++i) {
        for (let j = 0; j < N; ++j) {
          let sum = 0.0;
          for (let k = 0; k < N; ++k) sum += FP[i][k] * F[j][k];
          P[i][j] = sum;
        }
      }

      const inputVar = (this.airspeedSigma * this.airspeedSigma +
                        va * va * this.headingSigma * this.headingSigma) * dt * dt;
      const altVar = va * va * this.attitudeSigma * this.attitudeSigma * dt * dt;
      P[iE][iE] += Q_POS * dt + inputVar;
      P[iN][iN] += Q_POS * dt + inputVar;
      P[iH][iH] += Q_POS * dt + altVar;
      P[iWE][iWE] += Q_WIND * dt;
      P[iWN][iWN] += Q_WIND * dt;
      P[iBH][iBH] += Q_HEADING_BIAS * dt;
      P[iBB][iBB] += Q_BARO_BIAS * dt;
      const gustQ = GUST_SIGMA * GUST_SIGMA * (1.0 - decay * decay);
      P[iGE][iGE] += gustQ;
      P[iGN][iGN] += gustQ;
    }

    fuse(h, innovation, r) {
      const x = this.x, P = this.P;
      const pht = new Array(N);
      for (let i = 0; i < N; ++i) {
        let sum = 0.0;
        for (let j = 0; j < N; ++j) sum += P[i][j] * h[j];
        pht[i] = sum;
      }
      let s = r;
      for (let i = 0; i < N; ++i) s += h[i] * pht[i];
      for (let i = 0; i < N; ++i) x[i] += pht[i] / s * innovation;
      for (let i = 0; i < N; ++i) {
        for (let j = 0; j < N; ++j) P[i][j] -= pht[i] / s * pht[j];
      }
      for (let i = 0; i < N; ++i) {
        for (let j = i + 1; j < N; ++j) {
          const avg = 0.5 * (P[i][j] + P[j][i]);
          P[i][j] = avg;
          P[j][i] = avg;
        }
      }
    }

    update(r, dt) {
      const x = this.x, P = this.P;
      if (this.prev) this.predict(this.prev.airspeed, this.prev.heading, this.prev.gamma, dt);
      this.prev = r;

      if (r.hasBaro) {
        const h = new Array(N).fill(0.0);
        h[iH] = 1.0;
        h[iBB] = 1.0;
        this.fuse(h, r.baroAlt - (x[iH] + x[iBB]), this.rBaro);
      }
      if (r.hasGps) {
        const h = new Array(N).fill(0.0);
        h[iE] = 1.0;
        this.fuse(h, r.gpsE - x[iE], this.rGpsPos);
        h[iE] = 0.0;
        h[iN] = 1.0;
        this.fuse(h, r.gpsN - x[iN], this.rGpsPos);
        h[iN] = 0.0;
        h[iH] = 1.0;
        this.fuse(h, r.gpsH - x[iH], this.rGpsAlt);

        const rVel = this.rVel + this.airspeedSigma * this.airspeedSigma +
                     r.airspeed * r.airspeed * this.headingSigma * this.headingSigma;
        const c = r.airspeed * Math.cos(r.gamma);
        const hv = new Array(N).fill(0.0);
        let psi = r.heading - x[iBH];
        hv[iWE] = 1.0;
        hv[iGE] = 1.0;
        hv[iBH] = -c * Math.cos(psi);
        this.fuse(hv, r.gpsVelE - (c * Math.sin(psi) + x[iWE] + x[iGE]), rVel);
        psi = r.heading - x[iBH];
        hv[iWE] = 0.0;
        hv[iGE] = 0.0;
        hv[iWN] = 1.0;
        hv[iGN] = 1.0;
        hv[iBH] = c * Math.sin(psi);
        this.fuse(hv, r.gpsVelN - (c * Math.cos(psi) + x[iWN] + x[iGN]), rVel);
      }

      const psi = wrapPi(r.heading - x[iBH]);
      const c = r.airspeed * Math.cos(r.gamma);
      const sigE = Math.sqrt(P[iE][iE]), sigN = Math.sqrt(P[iN][iN]);
      return {
        x: x[iE], y: x[iN], z: x[iH],
        velE: c * Math.sin(psi) + x[iWE] + x[iGE], velN: c * Math.cos(psi) + x[iWN] + x[iGN],
        heading: psi, airspeed: r.airspeed, gamma: r.gamma, bank: r.bank,
        windE: x[iWE] + x[iGE], windN: x[iWN] + x[iGN], sigE, sigN, corrEN: P[iE][iN] / (sigE * sigN),
      };
    }
  }

  // ---------------------------------------------------------------- guidance

  const ORBIT_GAIN = 3.0;

  function crossTrack(a, b, p) {
    const chi = Math.atan2(b.x - a.x, b.y - a.y);
    return (p.x - a.x) * Math.cos(chi) - (p.y - a.y) * Math.sin(chi);
  }

  function distanceToRoute(home, wps, p) {
    let best = Math.hypot(p.x - home.x, p.y - home.y);
    let a = home;
    for (const w of wps) {
      const b = w;
      const dx = b.x - a.x, dy = b.y - a.y;
      const len2 = dx * dx + dy * dy;
      let u = len2 > 0.0 ? ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2 : 0.0;
      u = clamp(u, 0.0, 1.0);
      best = Math.min(best, Math.hypot(p.x - (a.x + u * dx), p.y - (a.y + u * dy)));
      a = b;
    }
    return best;
  }

  function followLine(a, b, p, gain, approach) {
    if (Math.hypot(b.x - a.x, b.y - a.y) < 1.0) return Math.atan2(b.x - p.x, b.y - p.y);
    const chiLine = Math.atan2(b.x - a.x, b.y - a.y);
    const ey = crossTrack(a, b, p);
    return wrapPi(chiLine - approach * (2.0 / PI) * Math.atan(gain * ey));
  }

  function followOrbit(center, radius, p) {
    const d = Math.hypot(p.x - center.x, p.y - center.y);
    const phi = Math.atan2(p.x - center.x, p.y - center.y);
    return wrapPi(phi + PI / 2.0 + Math.atan(ORBIT_GAIN * (d - radius) / radius));
  }

  // Mirrors lettuce::Navigator (guidance + mission state machine).
  const MODE = { Mission: 0, Hold: 1, ReturnToLaunch: 2, Glide: 3 };
  const MODE_NAMES = ["Mission", "Hold", "RTL", "Glide"];

  class Navigator {
    constructor(wps, g, f) {
      this.wps = wps; this.g = g; this.f = f;
      this.home = { x: 0, y: 0, z: 0 }; this.legStart = this.home;
      this.holdCenter = { x: 0, y: 0, z: 0 }; this.rtlStart = { x: 0, y: 0, z: 0 };
      this.index = 0; this.mode = MODE.Mission; this.outcome = "running";
      this.routeStart = this.home; this.standBy = false; this.standByAlt = 100.0; this.standingBy = false;
      this.orbit = null;   // search missions: { x, y, z, speed } to circle instead of flying the route
      this.last = { heading: 0.0, altitude: 100.0, airspeed: 30.0, useCourse: false, glide: false };
    }
    setHome(h) { this.home = h; this.legStart = h; this.routeStart = h; }
    setRoute(wps, from) { this.wps = wps; this.index = 0; this.legStart = from; this.routeStart = from; }
    setStandBy(on, altitude) { this.standBy = on; this.standByAlt = altitude; }
    setMode(m, t, kind, text, events) { this.mode = m; events.push({ t, kind, text }); }

    passedWaypoint(p, groundSpeed) {
      const a = this.legStart, b = this.wps[this.index];
      const inLen = Math.hypot(b.x - a.x, b.y - a.y);
      if (inLen < 1.0) return false;
      const qE = (b.x - a.x) / inLen;
      const qN = (b.y - a.y) / inLen;
      let lead = 0.0;
      if (this.index + 1 < this.wps.length) {
        const c = this.wps[this.index + 1];
        const outLen = Math.hypot(c.x - b.x, c.y - b.y);
        if (outLen >= 1.0) {
          const turn = Math.abs(wrapPi(Math.atan2(c.x - b.x, c.y - b.y) - Math.atan2(qE, qN)));
          const radius = groundSpeed * groundSpeed / (GRAVITY * Math.tan(0.8 * this.g.maxBankRad));
          lead = Math.min(radius * Math.tan(Math.min(turn, deg2rad(120.0)) / 2.0), 0.5 * inLen);
        }
      }
      return (p.x - (b.x - lead * qE)) * qE + (p.y - (b.y - lead * qN)) * qN >= 0.0;
    }

    update(nav, h, t, events) {
      const p = nav, g = this.g, f = this.f, wps = this.wps;

      if (!h.engineOk && this.mode !== MODE.Glide) {
        this.setMode(MODE.Glide, t, "failsafe", h.outOfEnergy ? "Out of energy: gliding toward home" : "Engine failure: gliding toward home", events);
      } else if (h.engineOk && this.mode === MODE.Glide) {
        this.rtlStart = { x: p.x, y: p.y, z: p.z };
        this.setMode(MODE.ReturnToLaunch, t, "recovered", "Engine restored: returning to launch", events);
      } else if (this.mode === MODE.Mission || this.mode === MODE.Hold) {
        const toHome = Math.hypot(this.home.x - p.x, this.home.y - p.y);
        const groundSpeed = Math.max(10.0, nav.airspeed - Math.hypot(nav.windE, nav.windN));
        if (h.energyLeftS < f.energyMargin * toHome / groundSpeed + f.energyReserveS) {
          this.rtlStart = { x: p.x, y: p.y, z: p.z };
          this.setMode(MODE.ReturnToLaunch, t, "failsafe", "Low energy: returning to launch", events);
        } else if (h.linkAge >= f.linkRtlAfter) {
          this.rtlStart = { x: p.x, y: p.y, z: p.z };
          this.setMode(MODE.ReturnToLaunch, t, "failsafe", "Lost link: returning to launch", events);
        } else if (h.gpsAge >= f.gpsRtlAfter) {
          this.rtlStart = { x: p.x, y: p.y, z: p.z };
          this.setMode(MODE.ReturnToLaunch, t, "failsafe", "No GPS for too long: returning to launch on dead reckoning", events);
        } else if (this.mode === MODE.Mission && h.gpsAge >= f.gpsHoldAfter) {
          const chi = Math.atan2(nav.velE, nav.velN);
          this.holdCenter = { x: p.x + g.loiterRadius * Math.cos(chi), y: p.y - g.loiterRadius * Math.sin(chi), z: p.z };
          this.setMode(MODE.Hold, t, "failsafe", "GPS lost: holding position", events);
        } else if (this.mode === MODE.Hold && h.gpsAge < f.gpsHoldAfter) {
          this.legStart = { x: p.x, y: p.y, z: p.z };
          this.setMode(MODE.Mission, t, "recovered", "GPS restored: resuming mission", events);
        }
      }

      const tg = Object.assign({}, this.last);
      tg.glide = false;

      switch (this.mode) {
        case MODE.Mission: {
          if (this.orbit) {
            tg.heading = followOrbit(this.orbit, g.loiterRadius, p);
            tg.useCourse = true;
            tg.altitude = this.orbit.z;
            tg.airspeed = this.orbit.speed;
            break;
          }
          while (this.index < wps.length) {
            const b = wps[this.index];
            const inRadius = Math.hypot(b.x - p.x, b.y - p.y) <= g.acceptanceRadius;
            if (!inRadius && !(g.pathFollowing && this.passedWaypoint(p, Math.hypot(nav.velE, nav.velN)))) break;
            this.legStart = b;
            ++this.index;
            events.push({ t, kind: "waypoint", text: `Reached ${b.label ? b.label : `WP${this.index}`}` });
          }
          if (this.index >= wps.length && this.standBy && wps.length > 0) {
            if (!this.standingBy) events.push({ t, kind: "team", text: "Standing by: circling until the team is done" });
            this.standingBy = true;
            const last = wps[wps.length - 1];
            tg.heading = followOrbit(last, g.loiterRadius, p);
            tg.useCourse = true;
            tg.altitude = this.standByAlt;
            tg.airspeed = last.speed;
            break;
          }
          this.standingBy = false;
          if (this.index >= wps.length) {
            this.outcome = "complete";
            events.push({ t, kind: "complete", text: "Mission complete" });
            return this.last;
          }
          const wp = wps[this.index];
          if (g.pathFollowing) {
            tg.heading = followLine(this.legStart, wp, p, g.pathGain, g.approachRad);
            tg.useCourse = true;
          } else {
            tg.heading = Math.atan2(wp.x - p.x, wp.y - p.y);
            tg.useCourse = false;
          }
          tg.altitude = wp.z;
          tg.airspeed = wp.speed;
          break;
        }
        case MODE.Hold:
          tg.heading = followOrbit(this.holdCenter, g.loiterRadius, p);
          tg.useCourse = true;
          break;
        case MODE.ReturnToLaunch: {
          const lx = this.home.x - this.rtlStart.x, ly = this.home.y - this.rtlStart.y;
          const passed = lx * (p.x - this.home.x) + ly * (p.y - this.home.y) >= 0.0;
          if (Math.hypot(this.home.x - p.x, this.home.y - p.y) <= g.acceptanceRadius || passed) {
            this.outcome = "rtl";
            events.push({ t, kind: "end", text: "Returned to launch" });
            return this.last;
          }
          tg.heading = followLine(this.rtlStart, this.home, p, g.pathGain, g.approachRad);
          tg.useCourse = true;
          tg.altitude = f.rtlAltitude;
          break;
        }
        case MODE.Glide: {
          const toHome = Math.hypot(this.home.x - p.x, this.home.y - p.y);
          tg.heading = toHome > 1.5 * g.loiterRadius
            ? Math.atan2(this.home.x - p.x, this.home.y - p.y)
            : followOrbit(this.home, g.loiterRadius, p);
          tg.useCourse = true;
          tg.airspeed = f.glideSpeed;
          tg.glide = true;
          break;
        }
      }
      this.last = tg;
      return tg;
    }
  }

  // ---------------------------------------------------------------- simulate

  // Runs a mission and returns a replay object in the same format as
  // `lettuce --replay` (lettuce/replay@1).
  // One aircraft's flight, stepped one physics step at a time (mirrors
  // lettuce::Simulation's begin/step/finish). `hooks.before` and
  // `hooks.after` are the team hooks (see simulateTeam).
  // ---------------------------------------------------------------- camera

  // Mirrors lettuce/camera.hpp: quaternions (w, x, y, z), Hamilton
  // convention, same operations in the same order as math.hpp.
  const qmul = (a, b) => [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
    a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
    a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
  const qconj = (q) => [q[0], -q[1], -q[2], -q[3]];
  const qnormalized = (q) => {
    const n = Math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
  };
  const qrotate = (q, v) => { const r = qmul(qmul(q, [0.0, v.x, v.y, v.z]), qconj(q)); return { x: r[1], y: r[2], z: r[3] }; };
  const qAxisAngle = (ax, ay, az, angle) => {
    const n = Math.sqrt(ax * ax + ay * ay + az * az);
    const s = Math.sin(angle / 2.0) / n;
    return [Math.cos(angle / 2.0), ax * s, ay * s, az * s];
  };
  const vsub = (a, b) => ({ x: a.x - b.x, y: a.y - b.y, z: a.z - b.z });
  const vnorm = (a) => Math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
  const OPTICAL_TO_GIMBAL = [0.5, -0.5, 0.5, -0.5];
  const focalPx = (c) => 0.5 * c.widthPx / Math.tan(deg2rad(c.hfovDeg) / 2.0);

  function attitudeQuat(heading, gamma, bank) {
    const yaw = qAxisAngle(0, 0, 1, PI / 2.0 - heading);
    const pitch = qAxisAngle(0, 1, 0, -gamma);
    const roll = qAxisAngle(1, 0, 0, bank);
    return qnormalized(qmul(qmul(yaw, pitch), roll));
  }
  function cameraQuat(body, pan, tilt, roll = 0.0) {
    return qmul(qmul(qmul(qmul(body, qAxisAngle(0, 0, 1, -pan)), qAxisAngle(0, 1, 0, tilt)), OPTICAL_TO_GIMBAL), qAxisAngle(0, 0, 1, roll));
  }
  function levelRoll(body, pan, tilt) {
    const cam = cameraQuat(body, pan, tilt);
    const right = qrotate(cam, { x: 1.0, y: 0.0, z: 0.0 });
    const down = qrotate(cam, { x: 0.0, y: 1.0, z: 0.0 });
    return Math.atan2(right.z, -down.z);
  }
  function pointGimbal(body, from, to) {
    const d = qrotate(qconj(body), vsub(to, from));
    return { pan: Math.atan2(-d.y, d.x), tilt: clamp(Math.atan2(-d.z, Math.hypot(d.x, d.y)), deg2rad(-20.0), deg2rad(90.0)) };
  }
  // Pixel of a world point, or null if behind the lens or outside the image.
  function projectToPixel(c, camPos, cam, point) {
    const p = qrotate(qconj(cam), vsub(point, camPos));
    if (p.z <= 0.0) return null;
    const f = focalPx(c);
    const px = { u: 0.5 * c.widthPx + f * p.x / p.z, v: 0.5 * c.heightPx + f * p.y / p.z };
    return px.u >= 0.0 && px.u < c.widthPx && px.v >= 0.0 && px.v < c.heightPx ? px : null;
  }
  // Pixel and depth of a world point, wherever it is (for drawing).
  function projectRaw(c, camPos, cam, point) {
    const p = qrotate(qconj(cam), vsub(point, camPos));
    const f = focalPx(c);
    return { u: 0.5 * c.widthPx + f * p.x / p.z, v: 0.5 * c.heightPx + f * p.y / p.z, depth: p.z };
  }
  function pixelRay(c, cam, px) {
    const f = focalPx(c);
    return qrotate(cam, { x: (px.u - 0.5 * c.widthPx) / f, y: (px.v - 0.5 * c.heightPx) / f, z: 1.0 });
  }
  function pixelToGround(c, camPos, cam, px, groundZ) {
    const r = pixelRay(c, cam, px);
    if (r.z >= 0.0) return null;
    const t = (groundZ - camPos.z) / r.z;
    return { x: camPos.x + t * r.x, y: camPos.y + t * r.y, z: groundZ };
  }
  const GROUND_ALT = 0.0;
  // Gimbal stabilization time constants, s (mirrors camera.hpp).
  const GIMBAL_ATTITUDE_TAU = 2.0, GIMBAL_AIM_TAU = 1.0;
  const SWING_PEAK_DEG_PER_S = 20.0, IDLE_DEPRESSION_DEG = 45.0, MAX_DEPRESSION_DEG = 75.0;
  function cameraTruth(cues, c, seed) {
    const rng = new Rng((seed ^ 0x7A26E7) | 0);
    return cues.map((q) => {
      const de = rng.gaussian();
      const dn = rng.gaussian();
      return { x: q.x + c.cueSigma * de, y: q.y + c.cueSigma * dn, z: GROUND_ALT };
    });
  }
  const newTrack = () => ({ sumW: 0.0, sumE: 0.0, sumN: 0.0, sightings: 0, evidence: 0.0 });
  function summarizeTracks(cues, truth, tracks) {
    return cues.map((q, i) => {
      const l = { cue: q, truth: truth[i], located: false, sightings: 0, error: 0.0,
        cueError: Math.hypot(q.x - truth[i].x, q.y - truth[i].y) };
      const tr = tracks[i];
      if (tr && tr.sightings > 0) {
        l.located = true;
        l.estimate = { x: tr.sumE / tr.sumW, y: tr.sumN / tr.sumW, z: truth[i].z };
        l.sightings = tr.sightings;
        l.error = Math.hypot(l.estimate.x - truth[i].x, l.estimate.y - truth[i].y);
      }
      return l;
    });
  }
  // Where the camera's image corners meet the ground (for drawing the
  // footprint), from a replay frame: compass heading, flight path angle,
  // bank, pan, tilt and roll in degrees. Corners above the horizon are cut off at
  // `far` meters.
  function cameraFootprint(c, pos, headingDeg, gammaDeg, bankDeg, panDeg, tiltDeg, rollDeg = 0, far = 3000) {
    const cam = cameraQuat(attitudeQuat(deg2rad(headingDeg), deg2rad(gammaDeg), deg2rad(bankDeg)), deg2rad(panDeg), deg2rad(tiltDeg), deg2rad(rollDeg));
    const corners = [[0, 0], [c.widthPx, 0], [c.widthPx, c.heightPx], [0, c.heightPx]];
    return corners.map(([u, v]) => {
      const r = pixelRay(c, cam, { u, v });
      const h = Math.hypot(r.x, r.y);
      const t = r.z < 0.0 ? (GROUND_ALT - pos.z) / r.z : Infinity;
      const k = Math.min(t, h > 0 ? far / h : Infinity);
      return { x: pos.x + k * r.x, y: pos.y + k * r.y };
    });
  }

  function makeFlight(m, opts = {}) {
    const P = {
      massKg: m.aircraft.massKg, maxThrustN: m.aircraft.maxThrustN, cd0: m.aircraft.cd0,
      wingSpanM: m.aircraft.wingSpanM, wingAreaM2: m.aircraft.wingAreaM2, oswald: m.aircraft.oswald,
      cruiseSpeed: m.aircraft.cruiseSpeed, energyWh: m.aircraft.energyWh,
      propEfficiency: m.aircraft.propEfficiency, avionicsW: m.aircraft.avionicsW,
      tauBank: m.aircraft.tauBank, tauGamma: m.aircraft.tauGamma,
      maxBankRad: deg2rad(m.aircraft.maxBankDeg), maxGammaRad: deg2rad(m.aircraft.maxGammaDeg),
      minAirspeed: m.aircraft.minAirspeed,
    };
    const w2 = windVector(m);
    const baseWind = [w2[0], w2[1], 0.0];

    // Autopilot (mirrors lettuce::Autopilot)
    const pg = (src, lo, hi) => ({ kp: src.kp, ki: src.ki, kd: src.kd, outMin: lo, outMax: hi });
    const headingPid = new Pid(pg(m.autopilot.heading, -P.maxBankRad, P.maxBankRad));
    const altitudePid = new Pid(pg(m.autopilot.altitude, -P.maxGammaRad, P.maxGammaRad));
    const airspeedPid = new Pid(pg(m.autopilot.airspeed, 0.0, 1.0));
    const useFF = m.autopilot.throttleFeedForward;
    const maxGamma = P.maxGammaRad;
    const GLIDE_SPEED_GAIN = 0.03;
    // What the autopilot believes about the aircraft (the truth unless an assumed model is given).
    const A = m.autopilot.assumedModel ? Object.assign({}, P, m.autopilot.assumedModel) : P;
    const trimThrottle = (airspeed, gamma) => {
      const v = Math.max(airspeed, A.minAirspeed);
      return clamp((dragForce(A, v, 0.0, gamma) + A.massKg * GRAVITY * Math.sin(gamma)) / A.maxThrustN, 0.0, 1.0);
    };
    const glideAngle = (airspeed) => {
      const v = Math.max(airspeed, A.minAirspeed);
      return Math.asin(clamp(-dragForce(A, v, 0.0, 0.0) / (A.massKg * GRAVITY), -1.0, 1.0));
    };
    function autopilot(nav, t, dt) {
      const u = {};
      const measured = t.useCourse ? Math.atan2(nav.velE, nav.velN) : nav.heading;
      u.bankCmd = headingPid.update(wrapPi(t.heading - measured), measured, dt);
      if (t.glide) {
        u.throttle = 0.0;
        u.gammaCmd = clamp(glideAngle(t.airspeed) + GLIDE_SPEED_GAIN * (nav.airspeed - t.airspeed), -maxGamma, maxGamma);
        return u;
      }
      u.gammaCmd = altitudePid.update(t.altitude - nav.z, nav.z, dt);
      const ff = useFF ? trimThrottle(t.airspeed, nav.gamma) : 0.0;
      u.throttle = airspeedPid.update(t.airspeed - nav.airspeed, nav.airspeed, dt, ff);
      return u;
    }

    const wps = m.waypoints.map((w) => ({ x: w.e, y: w.n, z: w.alt, speed: w.speed, label: "", task: -1 }));
    const guidanceCfg = {
      pathFollowing: m.guidance.pathFollowing, acceptanceRadius: m.sim.acceptanceRadius,
      pathGain: m.guidance.pathGain, approachRad: deg2rad(m.guidance.approachDeg),
      loiterRadius: m.guidance.loiterRadius, maxBankRad: P.maxBankRad,
    };
    const nav = new Navigator(wps, guidanceCfg, m.failsafe);

    let s = {
      x: m.start.e, y: m.start.n, z: m.start.alt, airspeed: m.start.speed,
      heading: wrapPi(deg2rad(m.start.headingDeg)), bank: 0.0, gamma: 0.0,
    };

    const dt = 1.0 / m.sim.physicsHz;
    const div = m.sim.controlDivider;
    const controlDt = dt * div;
    // No mission time limit: flights end when done or out of energy. This is
    // only a guard against a bug looping forever (mirrors SimConfig::maxTime).
    const maxSteps = Math.ceil(86400.0 / dt);
    const rk4 = m.sim.integrator === "RK4";
    const sc = m.sensors;
    const env = m.environment;

    const result = {
      complete: false, outcome: "running", outcomeText: "", time: 0.0, waypointsReached: 0,
      minAltitude: s.z, maxBankDeg: 0.0, maxEstError: 0.0, maxCrossTrack: 0.0, rmsCrossTrack: 0.0,
      navChecks: 0, navInside: 0, energyLeft: 1.0,
    };
    const events = [{ t: 0.0, kind: "start", text: "Mission started" }];

    const home = { x: s.x, y: s.y, z: s.z };
    nav.setHome(home);
    const sensors = new SensorSuite(sc, 1.0 / controlDt);
    const ekf = new NavEkf(sc, [s.x, s.y, s.z]);
    const gustRng = new Rng((sc.seed ^ 0x9E3779B9) | 0);
    let gust = [0.0, 0.0, 0.0];
    const gustA = Math.exp(-controlDt / env.gustTau);
    const gustB = Math.sqrt(1.0 - gustA * gustA);

    const anyActive = (type, t) => m.faults.some((f) => f.type === type && t >= f.start && (f.duration <= 0.0 || t < f.start + f.duration));
    const transition = (was, now, t, lost, back) => {
      if (now && !was) events.push({ t, kind: "fault", text: lost });
      if (!now && was) events.push({ t, kind: "clear", text: back });
    };

    let gpsLost = false, linkLost = false, engineFailed = false;
    const health = { gpsAge: 0.0, linkAge: 0.0, engineOk: true, outOfEnergy: false, energyLeftS: 1e18 };
    const capacityJ = P.energyWh * 3600.0;
    let energyJ = capacityJ, outOfEnergy = false;
    let motorOff = false;   // what the aircraft model sees; updated at control steps (ac_.engineFailed)
    const cruisePowerW = levelPower(P, P.cruiseSpeed);
    let wind = baseWind;
    let u = { throttle: 0.5, bankCmd: 0.0, gammaCmd: 0.0 };
    let f = null;
    let xteSumSq = 0.0, xteCount = 0;
    let i = 0;

    // Camera (mirrors Simulation::chooseAim, stepGimbal and detectTargets): its own noise stream.
    const cc = m.camera;
    let cues = m.waypoints.map((w) => ({ x: w.e, y: w.n, z: w.alt }));
    let truth = cameraTruth(cues, cc, sc.seed);
    let tracks = cues.map(newTrack);
    const cameraRng = new Rng((sc.seed ^ 0x51ED270B) | 0);
    const cameraEvery = Math.max(1, Math.round(1.0 / (controlDt * cc.rateHz)));
    const cam = { pan: 0.0, tilt: 0.0, roll: 0.0, aim: -1, seen: 0, fov: m.camera.hfovDeg };
    let lastAim = -1;
    let spotChance = null, searchAim = -1, searchSpot = null;   // search missions (mirrors Simulation::setSearchTargets, lookAt, lookAhead)
    // Gimbal stabilization (mirrors Simulation::stepGimbal).
    let gimbalReady = false, heldAim = -1;
    let gyroPrev = null, gimbalAtt = null, aimRel = null;
    const los = { az: 0.0, el: 0.0, azRate: 0.0, elRate: 0.0 };
    const swing = { t: 0.0, len: 0.0, az: 0.0, el: 0.0, azRate: 0.0, elRate: 0.0 };
    const aimPoint = (j) => {
      if (spotChance) return { x: searchSpot.x, y: searchSpot.y, z: GROUND_ALT };
      const tr = tracks[j], cue = cues[j];
      return tr.sightings >= 5 ? { x: tr.sumE / tr.sumW, y: tr.sumN / tr.sumW, z: GROUND_ALT } : { x: cue.x, y: cue.y, z: GROUND_ALT };
    };
    function chooseAim() {
      if (spotChance) { lastAim = searchAim; return; }
      let aim = -1;
      const wi = nav.index;
      if (nav.mode === MODE.Mission && wi < nav.wps.length) {
        const task = nav.wps[wi].task;
        aim = task >= 0 ? task : wi;
        if (aim >= cues.length) aim = -1;
      }
      lastAim = aim;
    }
    function stepGimbal(est) {
      const first = !gimbalReady;
      let turned = 0.0;
      if (first) {
        gimbalAtt = { heading: est.heading, gamma: est.gamma, bank: est.bank };
        gimbalReady = true;
      } else {
        const k = controlDt / GIMBAL_ATTITUDE_TAU;
        turned = wrapPi(s.heading - gyroPrev.heading);
        gimbalAtt.heading = wrapPi(gimbalAtt.heading + turned);
        gimbalAtt.gamma += s.gamma - gyroPrev.gamma;
        gimbalAtt.bank += s.bank - gyroPrev.bank;
        gimbalAtt.heading = wrapPi(gimbalAtt.heading + k * wrapPi(est.heading - gimbalAtt.heading));
        gimbalAtt.gamma += k * (est.gamma - gimbalAtt.gamma);
        gimbalAtt.bank += k * (est.bank - gimbalAtt.bank);
      }
      gyroPrev = { heading: s.heading, gamma: s.gamma, bank: s.bank };

      let az = gimbalAtt.heading, el = deg2rad(IDLE_DEPRESSION_DEG);
      let azRate = turned / controlDt, elRate = 0.0;
      if (lastAim >= 0) {
        const rel = vsub(aimPoint(lastAim), est);
        const move = { x: est.velE * controlDt, y: est.velN * controlDt, z: est.airspeed * Math.sin(est.gamma) * controlDt };
        if (first || lastAim !== heldAim) {
          aimRel = rel;
        } else {
          const k = controlDt / GIMBAL_AIM_TAU;
          aimRel = vsub(aimRel, move);
          aimRel = { x: aimRel.x + (rel.x - aimRel.x) * k, y: aimRel.y + (rel.y - aimRel.y) * k, z: aimRel.z + (rel.z - aimRel.z) * k };
        }
        const was = { x: aimRel.x + move.x, y: aimRel.y + move.y, z: aimRel.z + move.z };
        az = Math.atan2(aimRel.x, aimRel.y);
        const steepest = deg2rad(MAX_DEPRESSION_DEG);
        el = Math.min(Math.atan2(-aimRel.z, Math.hypot(aimRel.x, aimRel.y)), steepest);
        azRate = wrapPi(az - Math.atan2(was.x, was.y)) / controlDt;
        elRate = (el - Math.min(Math.atan2(-was.z, Math.hypot(was.x, was.y)), steepest)) / controlDt;
      }

      // A new target: ease over to it (a quintic, see sim.cpp).
      if (!first && lastAim !== heldAim) {
        swing.az = wrapPi(los.az - az);
        swing.el = los.el - el;
        swing.azRate = los.azRate - azRate;
        swing.elRate = los.elRate - elRate;
        swing.t = 0.0;
        swing.len = Math.max(1.0, 1.875 * Math.hypot(swing.az, swing.el) / deg2rad(SWING_PEAK_DEG_PER_S));
      }
      heldAim = lastAim;
      if (swing.t < swing.len) {
        const x = swing.t / swing.len;
        const hold = 1.0 - x * x * x * (10.0 - 15.0 * x + 6.0 * x * x);
        const carry = swing.len * (x - x * x * x * (6.0 - 8.0 * x + 3.0 * x * x));
        az = wrapPi(az + swing.az * hold + swing.azRate * carry);
        el = el + swing.el * hold + swing.elRate * carry;
        swing.t += controlDt;
      }
      if (!first) {
        los.azRate = wrapPi(az - los.az) / controlDt;
        los.elRate = (el - los.el) / controlDt;
      }
      los.az = az;
      los.el = el;

      const body = attitudeQuat(gimbalAtt.heading, gimbalAtt.gamma, gimbalAtt.bank);
      const dir = { x: Math.cos(el) * Math.sin(az), y: Math.cos(el) * Math.cos(az), z: -Math.sin(el) };
      const { pan: panCmd, tilt: tiltCmd } = pointGimbal(body, { x: 0.0, y: 0.0, z: 0.0 }, dir);
      if (first) {
        cam.pan = panCmd;
        cam.tilt = tiltCmd;
        cam.roll = levelRoll(body, cam.pan, cam.tilt);
        return;
      }
      const maxStep = deg2rad(cc.slewDegPerS) * controlDt;
      cam.pan = wrapPi(cam.pan + clamp(wrapPi(panCmd - cam.pan), -maxStep, maxStep));
      cam.tilt = cam.tilt + clamp(tiltCmd - cam.tilt, -maxStep, maxStep);
      cam.roll = levelRoll(body, cam.pan, cam.tilt);
    }
    function detectTargets(est) {
      const cc = Object.assign({}, m.camera, { hfovDeg: cam.fov });
      const minSin = Math.sin(deg2rad(cc.minDepressionDeg));
      const height = est.z - GROUND_ALT;
      const bodyEst = attitudeQuat(est.heading, est.gamma, est.bank);
      const pan = cam.pan, tilt = cam.tilt;
      const gs = deg2rad(cc.gimbalSigmaDeg);
      const panRead = pan + gs * cameraRng.gaussian();
      const tiltRead = tilt + gs * cameraRng.gaussian();
      const rollRead = cam.roll + gs * cameraRng.gaussian();
      const camTrue = cameraQuat(attitudeQuat(s.heading, s.gamma, s.bank), pan, tilt, cam.roll);
      const camEst = cameraQuat(bodyEst, panRead, tiltRead, rollRead);
      const estPos = { x: est.x, y: est.y, z: est.z };
      let seen = 0;
      for (let j = 0; j < truth.length; ++j) {
        const px = projectToPixel(cc, s, camTrue, truth[j]);
        if (!px) continue;
        const range = vnorm(vsub(truth[j], s));
        if (range > cc.maxRange) continue;
        if (spotChance && cameraRng.uniform() >= spotChance(cc, j, s)) continue;
        const du = cameraRng.gaussian();
        const dv = cameraRng.gaussian();
        px.u += cc.pixelSigma * du;
        px.v += cc.pixelSigma * dv;
        if (height <= 0.0) continue;
        const g = pixelToGround(cc, estPos, camEst, px, GROUND_ALT);
        if (!g) continue;
        const slant = vnorm(vsub(g, estPos));
        if (height < slant * minSin) continue;
        const sigma = slant * slant / height;
        const w = 1.0 / (sigma * sigma);
        const tr = tracks[j];
        tr.sumW += w; tr.sumE += w * g.x; tr.sumN += w * g.y; ++tr.sightings;
        if (spotChance) tr.evidence += (j === 0 ? 1.0 : -1.0) + LOOK_SIGMA * cameraRng.gaussian();
        ++seen;
      }
      cam.aim = lastAim; cam.seen = seen;
    }

    const flight = {
      nav, events, result, home, controlDt, baseWind, config: { sc, env },
      finished: false, hooks: {}, observer: null, frame: null,
      linkOk: () => !linkLost,
      state: () => s,
      setCameraTargets(c, t) { cues = c; truth = t; tracks = cues.map(newTrack); },
      setSearchTargets(where, chance) { flight.setCameraTargets(where, where); spotChance = chance; },
      lookAt(target, where) { searchAim = target; searchSpot = where; },
      lookAhead() { searchAim = -1; },
      cameraTracks: () => tracks,
      cameraCues: () => cues,
      cameraTruthTargets: () => truth,
    };
    const observe = (fr) => { flight.frame = fr; if (flight.observer) flight.observer(fr); };

    flight.step = function () {
      if (flight.finished) return false;
      if (i >= maxSteps) { flight.finished = true; return false; }
      const t = i * dt;
      if (i % div === 0) {
        const k = Math.trunc(i / div);

        const gpsNow = anyActive("gpsLoss", t), linkNow = anyActive("linkLoss", t), engineNow = anyActive("engineOut", t);
        transition(gpsLost, gpsNow, t, "GPS signal lost", "GPS signal restored");
        transition(linkLost, linkNow, t, "Command link lost", "Command link restored");
        transition(engineFailed, engineNow, t, "Engine failure", "Engine restored");
        gpsLost = gpsNow; linkLost = linkNow; engineFailed = engineNow;
        health.gpsAge = gpsLost ? health.gpsAge + controlDt : 0.0;
        health.linkAge = linkLost ? health.linkAge + controlDt : 0.0;
        health.engineOk = !engineFailed && !outOfEnergy;
        motorOff = engineFailed || outOfEnergy;
        health.outOfEnergy = outOfEnergy;
        health.energyLeftS = energyJ / cruisePowerW;

        if (env.gustSigma > 0.0) {
          const ge = gustRng.gaussian();
          const gn = gustRng.gaussian();
          const gu = gustRng.gaussian();
          gust = [gustA * gust[0] + env.gustSigma * gustB * ge,
                  gustA * gust[1] + env.gustSigma * gustB * gn,
                  gustA * gust[2] + 0.5 * env.gustSigma * gustB * gu];
        }
        wind = [baseWind[0] + gust[0], baseWind[1] + gust[1], baseWind[2] + gust[2]];

        const est = sc.enabled ? ekf.update(sensors.sample(k, s, wind, !gpsLost), controlDt) : navFromTruth(s, wind);
        if (flight.hooks.before) flight.hooks.before(t, est, nav, events);
        const targets = Object.assign({}, nav.update(est, health, t, events));
        f = { target: -1, avoid: false, heard: 0 };
        if (flight.hooks.after) flight.hooks.after(t, est, nav, targets, f, events);
        Object.assign(f, {
          time: t, state: s, nav: est, wind, targets, wp: nav.index, mode: nav.mode,
          gpsOk: !gpsLost, linkOk: !linkLost, engineOk: !engineFailed && !outOfEnergy, inputs: u, energy: energyJ / capacityJ,
        });
        if (cc.enabled) {
          const due = k % cameraEvery === 0;
          if (due) chooseAim();
          stepGimbal(est);
          if (spotChance) {  // zoom in once the swing to the spot is over
            const goal = cc.hfovDeg / (lastAim >= 0 && swing.t >= swing.len ? SEARCH_ZOOM : 1.0);
            cam.fov += (goal - cam.fov) * (controlDt / ZOOM_TAU);
          }
          if (due) detectTargets(est);
        }
        Object.assign(f, { camPan: cam.pan, camTilt: cam.tilt, camAim: cam.aim, camSeen: cam.seen, camRoll: cam.roll, camFov: cam.fov });

        if (nav.outcome !== "running") {
          result.time = t;
          result.outcome = nav.outcome;
          observe(f);
          flight.finished = true;
          return false;
        }

        u = autopilot(est, targets, controlDt);
        f.inputs = u;

        result.maxEstError = Math.max(result.maxEstError, Math.hypot(est.x - s.x, est.y - s.y));
        if (sc.enabled) {
          const ex = (est.x - s.x) / est.sigE, ey = (est.y - s.y) / est.sigN, rho = est.corrEN;
          const d2 = (ex * ex - 2.0 * rho * ex * ey + ey * ey) / (1.0 - rho * rho);
          ++result.navChecks;
          if (d2 <= 5.991) ++result.navInside;
        }
        if (nav.mode === MODE.Mission) {
          const xte = distanceToRoute(nav.routeStart, nav.wps, s);
          result.maxCrossTrack = Math.max(result.maxCrossTrack, Math.abs(xte));
          xteSumSq += xte * xte;
          ++xteCount;
        }
        observe(f);
      }

      s = step(P, wind, motorOff, s, u, dt, rk4);
      ++i;
      if (!outOfEnergy) {
        const thrust = motorOff ? 0.0 : clamp(u.throttle, 0.0, 1.0) * P.maxThrustN;
        energyJ -= powerDraw(P, thrust, s.airspeed) * dt;
        if (energyJ <= 0.0) {
          energyJ = 0.0;
          outOfEnergy = true;
          events.push({ t: t + dt, kind: "fault", text: "Out of energy" });
        }
      }
      result.minAltitude = Math.min(result.minAltitude, s.z);
      result.maxBankDeg = Math.max(result.maxBankDeg, Math.abs(rad2deg(s.bank)));
      result.time = t + dt;

      if (s.z <= 0.0) {
        s.z = 0.0;
        result.minAltitude = 0.0;
        const fromHome = Math.hypot(s.x - home.x, s.y - home.y);
        const dist = `${Math.round(fromHome)} m from launch`;
        if (engineFailed || outOfEnergy) {
          result.outcome = "forcedLanding";
          events.push({ t: result.time, kind: "end", text: fromHome <= 1.5 * guidanceCfg.loiterRadius ? `Glided home: landed ${dist}` : `Forced landing ${dist}` });
        } else {
          result.outcome = "crashed";
          events.push({ t: result.time, kind: "end", text: "Terrain contact" });
        }
        f = Object.assign({}, f, { time: result.time, state: s });
        observe(f);
        flight.finished = true;
        return false;
      }
      return true;
    };

    flight.finish = function () {
      flight.finished = true;
      if (result.outcome === "running") {
        result.outcome = "timeLimit";
        events.push({ t: result.time, kind: "end", text: "Stopped at the 24-hour simulation cap" });
      }
      result.complete = result.outcome === "complete";
      result.outcomeText = events[events.length - 1].text;
      result.waypointsReached = nav.index;
      result.energyLeft = energyJ / capacityJ;
      result.rmsCrossTrack = xteCount > 0 ? Math.sqrt(xteSumSq / xteCount) : 0.0;
      result.located = cc.enabled ? summarizeTracks(cues, truth, tracks) : [];
      return result;
    };
    return flight;
  }

  const r2 = (x) => Math.round(x * 100) / 100;
  const r3 = (x) => Math.round(x * 1000) / 1000;
  const r4 = (x) => Math.round(x * 10000) / 10000;
  // Long flights are thinned to at most this many frames per aircraft (every
  // k-th frame, plus the last), as in replay.cpp.
  const MAX_REPLAY_FRAMES = 10000;
  function thin(frames) {
    const stride = Math.ceil(frames.length / MAX_REPLAY_FRAMES);
    if (stride <= 1) return frames;
    return frames.filter((f, i) => i % stride === 0 || i === frames.length - 1);
  }
  const REPLAY_FIELDS = ["t", "e", "n", "alt", "speed", "heading", "bank", "gamma", "throttle", "tgtHeading", "tgtAlt", "tgtSpeed", "wp",
    "estE", "estN", "estAlt", "sigE", "sigN", "corr", "windE", "windN", "trueWindE", "trueWindN", "mode", "gps", "link", "engine", "energy",
    "camPan", "camTilt", "camAim", "camSeen", "camRoll", "camFov"];

  // Recorder (mirrors ReplayRecorder): frames downsampled to `rateHz`.
  function makeRecorder(rateHz, team) {
    const period = 1.0 / rateHz;
    let nextSample = 0.0;
    const frames = [];
    return {
      frames,
      onFrame(f) {
        if (f.time + 1e-9 >= nextSample) {
          const st = f.state, nv = f.nav, tg = f.targets;
          const row = [r2(f.time), r2(st.x), r2(st.y), r2(st.z), r2(st.airspeed), r2(rad2deg(st.heading)),
            r2(rad2deg(st.bank)), r2(rad2deg(st.gamma)), r3(f.inputs.throttle),
            r2(rad2deg(tg.heading)), r2(tg.altitude), r2(tg.airspeed), f.wp,
            r2(nv.x), r2(nv.y), r2(nv.z), r2(nv.sigE), r2(nv.sigN), r3(nv.corrEN), r2(nv.windE), r2(nv.windN),
            r2(f.wind[0]), r2(f.wind[1]), f.mode, f.gpsOk ? 1 : 0, f.linkOk ? 1 : 0, f.engineOk ? 1 : 0, r4(f.energy),
            r2(rad2deg(f.camPan)), r2(rad2deg(f.camTilt)), f.camAim, f.camSeen, r2(rad2deg(f.camRoll)), r2(f.camFov)];
          if (team) row.push(f.target, f.avoid ? 1 : 0, f.heard);
          frames.push(row);
          nextSample += period;
        }
      },
    };
  }

  const replayConfig = (m, controlDt, baseWind) => ({
    physicsHz: m.sim.physicsHz, controlHz: 1.0 / controlDt, integrator: m.sim.integrator,
    wind: [baseWind[0], baseWind[1]], maxBankDeg: m.aircraft.maxBankDeg, maxGammaDeg: m.aircraft.maxGammaDeg,
    sensors: m.sensors.enabled, pathFollowing: m.guidance.pathFollowing, gustSigma: m.environment.gustSigma,
  });
  const replayResult = (result) => ({
    complete: result.complete, outcome: result.outcome, outcomeText: result.outcomeText,
    time: r2(result.time), waypointsReached: result.waypointsReached,
    minAltitude: r2(result.minAltitude), maxBankDeg: r2(result.maxBankDeg),
    maxEstError: r2(result.maxEstError), maxCrossTrack: r2(result.maxCrossTrack), rmsCrossTrack: r2(result.rmsCrossTrack),
    navCoverage: result.navChecks ? Math.round((result.navInside / result.navChecks) * 10000) / 10000 : 1,
    energyLeft: r4(result.energyLeft),
  });
  const replayCamera = (m, located) => ({
    enabled: m.camera.enabled, widthPx: m.camera.widthPx, heightPx: m.camera.heightPx, hfovDeg: m.camera.hfovDeg,
    targets: located.map((l) => Object.assign({
      cueE: r2(l.cue.x), cueN: r2(l.cue.y), trueE: r2(l.truth.x), trueN: r2(l.truth.y), cueError: r2(l.cueError), sightings: l.sightings,
    }, l.located ? { estE: r2(l.estimate.x), estN: r2(l.estimate.y), error: r2(l.error) } : {})),
  });
  const replayEvents = (events) => events.map((e) => ({ t: r2(e.t), kind: e.kind, text: e.text }));

  // Runs a mission and returns a replay object in the same format as
  // `lettuce --replay` (lettuce/replay@1). A mission with a team of two or
  // more aircraft, or a search, is flown by simulateTeam.
  function simulate(missionInput, opts = {}) {
    const m = normalizeMission(missionInput);
    if (m.search || (m.team && m.team.vehicles.length >= 2)) return simulateTeam(m, opts);
    const flight = makeFlight(m, opts);
    const rec = makeRecorder(opts.replayRateHz || 10, false);
    flight.observer = rec.onFrame;
    while (flight.step()) { /* fly */ }
    const result = flight.finish();
    return {
      format: "lettuce/replay@1",
      name: m.name,
      engine: "browser",
      config: replayConfig(m, flight.controlDt, flight.baseWind),
      result: replayResult(result),
      mission: m,
      waypoints: m.waypoints.map((w) => ({ e: w.e, n: w.n, alt: w.alt, speed: w.speed })),
      camera: replayCamera(m, result.located),
      events: replayEvents(flight.events),
      fields: REPLAY_FIELDS.slice(),
      frames: thin(rec.frames),
    };
  }


  // ---------------------------------------------------------------- search

  // Search and supply drop. Mirrors search.hpp / search.cpp: see there for how it works.
  const SPOT_SIGHTINGS = 3, MAX_DROP_MISS = 20.0, DROP_RUN_IN = 1200.0, DROP_RUN_OUT = 900.0, WIND_AVERAGE_TAU = 30.0;
  const STRIP_OVERLAP = 0.8, CHUTE_DELAY = 1.0, FREE_FALL_SPEED = 50.0, CHUTE_SPEED = 6.0, PREDICT_DT = 0.01;
  const LOOK_SIGMA = 3.0, SURE_EVIDENCE = 20.7, MIN_CIRCLES = 0.5, MAX_CIRCLES = 1.5, SEARCH_ZOOM = 3.0, ZOOM_TAU = 0.5, SAME_PLACE = 40.0, SECTORS = 16, CANOPY_GAP = 0.4;
  const vfov = (c) => 2.0 * Math.atan(Math.tan(deg2rad(c.hfovDeg) / 2.0) * c.heightPx / c.widthPx);
  const searchSwath = (c, altitude) => 2.0 * ((altitude - GROUND_ALT) / Math.sin(deg2rad(IDLE_DEPRESSION_DEG))) * Math.tan(deg2rad(c.hfovDeg) / 2.0);
  const searchLookAhead = (c, altitude) => (altitude - GROUND_ALT) / Math.tan(deg2rad(IDLE_DEPRESSION_DEG) + vfov(c) / 2.0);
  const areaBounds = (ps) => ({
    loE: Math.min(...ps.map((w) => w.e)), hiE: Math.max(...ps.map((w) => w.e)),
    loN: Math.min(...ps.map((w) => w.n)), hiN: Math.max(...ps.map((w) => w.n)),
  });
  function addSweep(m, sweep, strips) {
    const ps = m.waypoints, { loE, hiE, loN, hiN } = areaBounds(ps);
    const north = (hiN - loN >= hiE - loE) === (sweep === 0);
    const loV = north ? loE : loN, hiV = north ? hiE : hiN;
    const alt = m.search.altitude, look = searchLookAhead(m.camera, alt);
    const speed = m.aircraft.cruiseSpeed;
    const radius = speed * speed / (GRAVITY * Math.tan(0.8 * deg2rad(m.aircraft.maxBankDeg)));
    const n = Math.max(1, Math.ceil((hiV - loV) / (STRIP_OVERLAP * searchSwath(m.camera, alt))));
    const width = (hiV - loV) / n;
    for (let i = 0; i < n; ++i) {
      const v0 = loV + i * width, v1 = v0 + width;
      let lo = 1e18, hi = -1e18;
      for (let k = 0; k < ps.length; ++k) {
        const p = ps[k], q = ps[(k + 1) % ps.length];
        let pu = north ? p.n : p.e, pv = north ? p.e : p.n, qu = north ? q.n : q.e, qv = north ? q.e : q.n;
        if (pv > qv) { [pu, qu] = [qu, pu]; [pv, qv] = [qv, pv]; }
        if (qv < v0 || pv > v1) continue;
        const slope = qv > pv ? (qu - pu) / (qv - pv) : 0.0;
        const u0 = pv < v0 ? pu + slope * (v0 - pv) : pu;
        const u1 = qv > v1 ? pu + slope * (v1 - pv) : qu;
        lo = Math.min(lo, u0, u1);
        hi = Math.max(hi, u0, u1);
      }
      const v = v0 + 0.5 * width;
      lo -= look + radius;
      hi += look + radius;
      const a = north ? { x: v, y: lo, z: alt } : { x: lo, y: v, z: alt };
      const b = north ? { x: v, y: hi, z: alt } : { x: hi, y: v, z: alt };
      strips.push({ a, b, mid: { x: (a.x + b.x) * 0.5, y: (a.y + b.y) * 0.5, z: (a.z + b.z) * 0.5 }, sweep });
    }
  }
  function searchStrips(m) {
    const strips = [];
    addSweep(m, 0, strips);
    addSweep(m, 1, strips);
    return strips;
  }
  function insideArea(ps, e, n) {
    let isIn = false;
    for (let i = 0, j = ps.length - 1; i < ps.length; j = i++) {
      const a = ps[i], b = ps[j];
      if ((a.n > n) !== (b.n > n) && e < (b.e - a.e) * (n - a.n) / (b.n - a.n) + a.e) isIn = !isIn;
    }
    return isIn;
  }
  function searchScene(m) {
    const ps = m.waypoints, { loE, hiE, loN, hiN } = areaBounds(ps);
    const width = hiE - loE, height = hiN - loN;
    const rng = new Rng((m.sensors.seed ^ 0x5EA2C4) | 0);
    const somewhere = () => {
      for (let i = 0; i < 1000; ++i) {
        const e = loE + width * rng.uniform();
        const n = loN + height * rng.uniform();
        if (insideArea(ps, e, n)) return { x: e, y: n, z: GROUND_ALT };
      }
      return { x: ps[0].e, y: ps[0].n, z: GROUND_ALT };
    };
    const s = { size: m.search.subject === "campsite" ? 3.0 : 1.7, objects: [somewhere()], woods: [], canopy: [] };
    let left = -Math.log(1.0 - m.search.trees) * width * height;
    while (left > 1e-6) {
      const r = (0.04 + 0.08 * rng.uniform()) * Math.sqrt(width * height);
      const e = loE + width * rng.uniform();
      const n = loN + height * rng.uniform();
      s.woods.push({ e, n, r });
      left -= PI * r * r;
    }
    for (let i = 0; i < m.search.lookalikes; ++i) s.objects.push(somewhere());
    for (const o of s.objects) {
      const under = s.woods.some((w) => (o.x - w.e) * (o.x - w.e) + (o.y - w.n) * (o.y - w.n) <= w.r * w.r);
      const open = [];
      if (under) for (let k = 0; k < SECTORS; ++k) open.push(rng.uniform());
      s.canopy.push(open);
    }
    return s;
  }
  function sceneSpotChance(s, c, i, from) {
    const d = vsub(from, s.objects[i]), range = vnorm(d), open = s.canopy[i];
    if (open.length) {
      const turn = (Math.atan2(d.x, d.y) + PI) / (2.0 * PI);
      if (open[Math.min(SECTORS - 1, Math.trunc(turn * SECTORS))] >= Math.pow(CANOPY_GAP, range / d.z)) return 0.0;
    }
    return clamp((s.size * focalPx(c) / range - 4.0) / 40.0, 0.0, 1.0);
  }
  function stepPackage(p, wind, dt) {
    const vt = p.age < CHUTE_DELAY ? FREE_FALL_SPEED : CHUTE_SPEED;
    const ax = p.vel.x - wind.x, ay = p.vel.y - wind.y, az = p.vel.z - wind.z;
    const k = GRAVITY * Math.sqrt(ax * ax + ay * ay + az * az) / (vt * vt);
    p.vel = { x: p.vel.x - ax * k * dt, y: p.vel.y - ay * k * dt, z: p.vel.z + (-GRAVITY - az * k) * dt };
    p.pos = { x: p.pos.x + p.vel.x * dt, y: p.pos.y + p.vel.y * dt, z: p.pos.z + p.vel.z * dt };
    p.age += dt;
  }
  function predictLanding(pos, vel, wind) {
    const p = { pos, vel, age: 0.0 };
    while (p.pos.z > GROUND_ALT) stepPackage(p, wind, PREDICT_DT);
    return p.pos;
  }
  // Order to fly strips in (mirrors sweepOrder in team.cpp).
  function sweepOrder(planIn, from, tp) {
    const plan = planIn.slice().sort((a, b) => a - b);
    if (!plan.length) return plan;
    if (dist2(from, tp[plan[plan.length - 1]]) < dist2(from, tp[plan[0]])) plan.reverse();
    return plan.filter((_, i) => i % 2 === 0).concat(plan.filter((_, i) => i % 2 === 1).reverse());
  }
  const clockText = (t) => { const s = Math.round(t); return `${Math.floor(s / 60)}:${s % 60 < 10 ? "0" : ""}${s % 60}`; };

  // ---------------------------------------------------------------- team

  // Mirrors lettuce::TeamSimulation (src/team.cpp): radio with packet loss,
  // target auction and re-allocation, and traffic avoidance. Same order of
  // operations and random draws, so both engines fly the same team flight.
  const dist2 = (a, b) => { const dx = b.x - a.x, dy = b.y - a.y; return Math.sqrt(dx * dx + dy * dy); };
  const targetName = (t) => `T${t + 1}`;
  const listTargets = (tasks) => tasks.map((t, i) => (i ? (i + 1 === tasks.length ? " and " : ", ") : "") + targetName(t)).join("");

  function planLength(b, tp) {
    let len = 0.0, at = b.start;
    for (const t of b.plan) { len += dist2(at, tp[t]); at = tp[t]; }
    return len + dist2(at, b.home);
  }

  // May bidder b hold this target, given the assignments in `pins`? (team.cpp)
  function allowed(bs, b, task, pins) {
    if (!pins || !pins.length) return true;
    const pin = pins[task];
    if (pin < 0 || bs[b].id === pin) return true;
    for (const x of bs) if (x.id === pin) return false;
    return true;
  }
  const allAllowed = (bs, b, plan, pins) => plan.every((task) => allowed(bs, b, task, pins));

  function auctionTasks(bidders, tasksIn, tp, pins) {
    const tasks = tasksIn.slice();
    while (tasks.length && bidders.length) {
      let bestLen = Infinity, bestMarg = Infinity, ba = 0, bt = 0, bp = 0;
      for (let a = 0; a < bidders.length; ++a) {
        const b = bidders[a];
        const base = planLength(b, tp);
        for (let ti = 0; ti < tasks.length; ++ti) {
          if (!allowed(bidders, a, tasks[ti], pins)) continue;
          const x = tp[tasks[ti]];
          for (let pos = 0; pos <= b.plan.length; ++pos) {
            const prev = pos === 0 ? b.start : tp[b.plan[pos - 1]];
            const next = pos === b.plan.length ? b.home : tp[b.plan[pos]];
            const marg = dist2(prev, x) + dist2(x, next) - dist2(prev, next);
            const len = base + marg;
            if (len < bestLen || (len === bestLen && marg < bestMarg)) { bestLen = len; bestMarg = marg; ba = a; bt = ti; bp = pos; }
          }
        }
      }
      if (bestLen === Infinity) break;
      bidders[ba].plan.splice(bp, 0, tasks[bt]);
      tasks.splice(bt, 1);
    }
  }

  // Route improvement by local search (mirrors improveRoute / improvePlans /
  // countCrossings in team.cpp, move for move).
  const TOTAL_WEIGHT = 0.25, CROSS_WEIGHT = 0.5, MAX_LONGEST_GROWTH = 1.05, MIN_GAIN = 1e-6;
  function countCrossings(bs, tp) {
    const segs = [];
    bs.forEach((b, k) => {
      let at = b.start, idx = 0;
      for (const t of b.plan) { segs.push({ a: at, b: tp[t], owner: k, index: idx++ }); at = tp[t]; }
      segs.push({ a: at, b: b.home, owner: k, index: idx });
    });
    const cross = (p, q, r) => (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
    let n = 0;
    for (let i = 0; i < segs.length; ++i) {
      for (let j = i + 1; j < segs.length; ++j) {
        const s = segs[i], u = segs[j];
        if (s.owner === u.owner && (s.index + 1 === u.index || u.index + 1 === s.index)) continue;
        const d1 = cross(s.a, s.b, u.a), d2 = cross(s.a, s.b, u.b);
        const d3 = cross(u.a, u.b, s.a), d4 = cross(u.a, u.b, s.b);
        if ((d1 > 0) !== (d2 > 0) && (d3 > 0) !== (d4 > 0) && d1 !== 0 && d2 !== 0 && d3 !== 0 && d4 !== 0) ++n;
      }
    }
    return n;
  }
  function objective(bs, tp, maxLongest) {
    let longest = 0.0, total = 0.0, legs = 0;
    for (const b of bs) {
      const len = planLength(b, tp);
      longest = Math.max(longest, len);
      total += len;
      legs += b.plan.length + 1;
    }
    if (longest > maxLongest) return Infinity;
    let j = longest + TOTAL_WEIGHT * total;
    if (legs > 0) j += (CROSS_WEIGHT * countCrossings(bs, tp) * total) / legs;
    return j;
  }
  function improveRoute(b, tp) {
    const plan = b.plan;
    const reverse = (i, j) => { for (let x = i, y = j; x < y; ++x, --y) { const t = plan[x]; plan[x] = plan[y]; plan[y] = t; } };
    for (let better = true; better;) {
      better = false;
      let best = planLength(b, tp);
      for (let i = 0; i + 1 < plan.length; ++i) {
        for (let j = i + 1; j < plan.length; ++j) {
          reverse(i, j);
          const len = planLength(b, tp);
          if (len < best - MIN_GAIN) { best = len; better = true; } else reverse(i, j);
        }
      }
      for (let i = 0; i < plan.length; ++i) {
        for (let j = 0; j < plan.length; ++j) {
          if (i === j) continue;
          const task = plan[i];
          plan.splice(i, 1);
          plan.splice(j, 0, task);
          const len = planLength(b, tp);
          if (len < best - MIN_GAIN) { best = len; better = true; } else { plan.splice(j, 1); plan.splice(i, 0, task); }
        }
      }
    }
  }
  function improvePlans(bs, tp, pins) {
    for (const b of bs) improveRoute(b, tp);
    let startLongest = 0.0;
    for (const b of bs) startLongest = Math.max(startLongest, planLength(b, tp));
    const maxLongest = startLongest * MAX_LONGEST_GROWTH;
    for (let pass = 0; pass < 100; ++pass) {
      let better = false;
      let best = objective(bs, tp, maxLongest);
      for (let a = 0; a < bs.length && !better; ++a) {
        for (let i = 0; i < bs[a].plan.length && !better; ++i) {
          for (let len = 1; len <= 3 && i + len <= bs[a].plan.length && !better; ++len) {
            const run = bs[a].plan.slice(i, i + len);
            for (let c = 0; c < bs.length && !better; ++c) {
              if (c === a || !allAllowed(bs, c, run, pins)) continue;
              const pa = bs[a].plan.slice(), pc = bs[c].plan.slice();
              for (let rev = 0; rev < (len > 1 ? 2 : 1) && !better; ++rev) {
                const moved = rev ? run.slice().reverse() : run;
                for (let pos = 0; pos <= pc.length && !better; ++pos) {
                  bs[a].plan = pa.slice(0, i).concat(pa.slice(i + len));
                  bs[c].plan = pc.slice(0, pos).concat(moved, pc.slice(pos));
                  const j = objective(bs, tp, maxLongest);
                  if (j < best - MIN_GAIN) { best = j; better = true; }
                }
              }
              if (!better) { bs[a].plan = pa; bs[c].plan = pc; }
            }
          }
        }
      }
      for (let a = 0; a < bs.length && !better; ++a) {
        for (let c = a + 1; c < bs.length && !better; ++c) {
          for (let i = 0; i < bs[a].plan.length && !better; ++i) {
            for (let k = 0; k < bs[c].plan.length && !better; ++k) {
              if (!allowed(bs, c, bs[a].plan[i], pins) || !allowed(bs, a, bs[c].plan[k], pins)) continue;
              let tmp = bs[a].plan[i]; bs[a].plan[i] = bs[c].plan[k]; bs[c].plan[k] = tmp;
              const j = objective(bs, tp, maxLongest);
              if (j < best - MIN_GAIN) { best = j; better = true; }
              else { tmp = bs[a].plan[i]; bs[a].plan[i] = bs[c].plan[k]; bs[c].plan[k] = tmp; }
            }
          }
        }
      }
      for (let a = 0; a < bs.length && !better; ++a) {
        for (let c = a + 1; c < bs.length && !better; ++c) {
          for (let i = 0; i <= bs[a].plan.length && !better; ++i) {
            for (let k = 0; k <= bs[c].plan.length && !better; ++k) {
              const pa = bs[a].plan.slice(), pc = bs[c].plan.slice();
              const na = pa.slice(0, i).concat(pc.slice(k));
              const nc = pc.slice(0, k).concat(pa.slice(i));
              if (!allAllowed(bs, a, na, pins) || !allAllowed(bs, c, nc, pins)) continue;
              bs[a].plan = na; bs[c].plan = nc;
              const j = objective(bs, tp, maxLongest);
              if (j < best - MIN_GAIN) { best = j; better = true; } else { bs[a].plan = pa; bs[c].plan = pc; }
            }
          }
        }
      }
      if (!better) break;
      for (const b of bs) improveRoute(b, tp);
    }
  }

  function simulateTeam(m, opts = {}) {
    // A search can be flown by one aircraft: a team of one.
    const team = m.team && m.team.vehicles.length ? m.team
      : Object.assign(normalizeMission(Object.assign({}, m, { team: {}, search: null })).team, { vehicles: [Object.assign({ name: "UAV-1" }, m.start)] });
    const cc = team.comms, sep = team.separation;
    const search = m.search, strips = search ? searchStrips(m) : [];
    const n = team.vehicles.length, nt = search ? strips.length : m.waypoints.length;
    const tp = search ? strips.map((s) => s.mid) : m.waypoints.map((w) => ({ x: w.e, y: w.n, z: w.alt }));
    const pins = search ? [] : m.waypoints.map((w) => (w.vehicle || 0) - 1);
    const list = (tasks) => (search ? `${tasks.length === 1 ? "strip" : "strips"} ${tasks.map((t, i) => (i ? (i + 1 === tasks.length ? " and " : ", ") : "") + (t + 1)).join("")}` : listTargets(tasks));
    const found = { foundAt: -1.0, foundBy: -1, site: { x: 0.0, y: 0.0 }, drops: [], ruledOut: [], mistaken: false };
    const orderStrips = (plan, from) => {
      const all = [];
      for (const sweep of [0, 1]) {
        const part = sweepOrder(plan.filter((t) => strips[t].sweep === sweep), from, tp);
        if (part.length) from = tp[part[part.length - 1]];
        all.push(...part);
      }
      return all;
    };
    const rateHz = opts.replayRateHz || 10;

    const res = {
      targets: nt, visited: 0, duplicates: 0, visitedAt: new Array(nt).fill(-1.0), visitedBy: new Array(nt).fill(-1),
      allVisitedAt: -1.0, time: 0.0, minSeparation: 1e9, separationLosses: 0, messagesSent: 0, messagesDelivered: 0, reallocations: 0,
    };

    const agents = team.vehicles.map((v, i) => {
      const mi = clone(m);
      mi.team = null;
      mi.start = { e: v.e, n: v.n, alt: v.alt, headingDeg: v.headingDeg, speed: v.speed };
      mi.sensors.seed = (m.sensors.seed + 7919 * i) >>> 0;
      mi.faults = m.faults.filter((f) => f.vehicle === i + 1);
      const flight = makeFlight(mi, opts);
      const rec = makeRecorder(rateHz, true);
      flight.observer = rec.onFrame;
      return {
        id: i, name: v.name, flight, rec, home: { x: v.e, y: v.n, z: v.alt }, homeSpeed: v.speed, headingDeg: v.headingDeg,
        plan: [], done: new Array(nt).fill(0), peers: [], orphanSince: new Array(nt).fill(-1.0), lastIndex: 0,
        nav: null, navValid: false, avoiding: false, avoidUntil: -1.0, avoidSign: 1.0, avoidClimb: 0.0, avoidAlt: 0.0, briefed: false,
        job: "sweep", found: false, delivered: false, claims: false, stoodDown: false, site: null, circled: 0.0, lastBearing: 0.0, spotted: -1, ruledOut: [],
        wind: { x: 0.0, y: 0.0, z: 0.0 }, runFrom: null, runTo: null,
      };
    });
    // Camera: every aircraft looks for the same targets (one draw for the team).
    const scene = search ? searchScene(m) : null;
    const camCues = search ? scene.objects : m.waypoints.map((w) => ({ x: w.e, y: w.n, z: w.alt }));
    const camTruth = search ? camCues : cameraTruth(camCues, m.camera, m.sensors.seed);
    for (const a of agents) {
      if (search) a.flight.setSearchTargets(camTruth, (c, i, from) => sceneSpotChance(scene, c, i, from));
      else a.flight.setCameraTargets(camCues, camTruth);
    }
    const available = (a) => !a.flight.finished && (a.flight.nav.mode === MODE.Mission || a.flight.nav.mode === MODE.Hold);
    const cruise = m.aircraft.cruiseSpeed;
    // Heights that keep aircraft apart. In a search each has its own, all the way
    // home: only the one making the supply drop leaves it.
    const level = sep.verticalBuffer + 10.0;
    const searchAlt = (a) => search.altitude + level * a.id;
    const homeZ = (a) => (search && !a.claims ? searchAlt(a) : a.home.z);
    const stripRoute = (a) => {
      const wps = [], now = a.flight.nav.wps, i = a.flight.nav.index;
      let at = a.navValid ? a.nav : a.home;
      const underWay = i > 0 && i < now.length && now[i].task >= 0 && now[i - 1].task === now[i].task ? now[i].task : -1;
      if (underWay >= 0 && a.plan.includes(underWay)) { wps.push(now[i]); at = now[i]; }
      for (const t of a.plan) {
        if (t === underWay) continue;
        const s = strips[t], fromA = dist2(at, s.a) <= dist2(at, s.b);
        const z = searchAlt(a);
        wps.push(Object.assign({ speed: cruise, label: `start of strip ${t + 1}`, task: t }, fromA ? s.a : s.b, { z }));
        wps.push(Object.assign({ speed: cruise, label: `end of strip ${t + 1}`, task: t }, fromA ? s.b : s.a, { z }));
        at = wps[wps.length - 1];
      }
      return wps;
    };
    const route = (a) => {
      const wps = search ? stripRoute(a) : a.plan.map((t) => { const w = m.waypoints[t]; return { x: w.e, y: w.n, z: w.alt, speed: w.speed, label: targetName(t), task: t }; });
      wps.push({ x: a.home.x, y: a.home.y, z: homeZ(a), speed: a.homeSpeed, label: "launch point", task: -1 });
      return wps;
    };
    const arrival = (from, plan, task) => {
      let d = 0.0, at = from;
      for (const t of plan) { d += dist2(at, tp[t]); at = tp[t]; if (t === task) break; }
      return d;
    };
    const predicted = (p, t) => { const age = t - p.heard; return { x: p.pos.x + p.velE * age, y: p.pos.y + p.velN * age, z: p.pos.z + p.velU * age }; };
    // Silent teammates (mirrors kOverdueFactor / kOverdueGraceS in team.cpp).
    const OVERDUE_FACTOR = 1.5, OVERDUE_GRACE_S = 60.0;
    const setDue = (p, t) => {
      const planLen = p.plan.length ? arrival(p.pos, p.plan, p.plan[p.plan.length - 1]) : 0.0;
      p.planDue = t + (OVERDUE_FACTOR * planLen) / cruise + OVERDUE_GRACE_S;
    };
    const holds = (p, task, t, me) => {
      if (!p.available || !p.plan.includes(task)) return false;
      const age = t - p.heard;
      if (age <= cc.lostAfter) return true;
      const surelyInRange = dist2(me, p.pos) + cruise * age < cc.range;
      return !surelyInRange && t <= p.planDue;
    };

    // Launch briefing: everyone starts with the same picture and runs the same auction.
    {
      const bidders = agents.map((a) => ({ start: a.home, home: a.home, plan: [], id: a.id }));
      if (search) {
        for (let sweep = 0, first = 0; first < nt; ++sweep) {
          let end = first;
          while (end < nt && strips[end].sweep === sweep) ++end;
          const ax = tp[end - 1].x - tp[first].x, ay = tp[end - 1].y - tp[first].y, count = end - first;
          const along = (b) => b.home.x * ax + b.home.y * ay;
          bidders.slice().sort((x, y) => along(x) - along(y)).forEach((b, k) => {
            for (let t = Math.floor(k * count / n); t < Math.floor((k + 1) * count / n); ++t) b.plan.push(first + t);
          });
          first = end;
        }
        for (const b of bidders) b.plan = orderStrips(b.plan, b.home);
      } else {
        planTeam(bidders, tp, pins);
      }
      for (const a of agents) a.plan = bidders[a.id].plan;
      for (const a of agents) {
        a.peers = agents.map((b) => {
          const h = deg2rad(b.headingDeg);
          return { heard: 0.0, lastRx: -1e9, pos: { x: b.home.x, y: b.home.y, z: b.home.z }, velE: b.homeSpeed * Math.sin(h), velN: b.homeSpeed * Math.cos(h),
            velU: 0.0, mode: 0, available: true, airborne: true, plan: b.plan.slice(), active: true, claims: false,
            planDue: 0.0, silentLogged: false, stoppedLogged: false };
        });
        for (const p of a.peers) setDue(p, 0.0);
      }
    }

    // Search missions (mirrors startRun, standDown and searchStep in team.cpp).
    const here = (nav) => ({ x: nav.x, y: nav.y, z: nav.z });
    const startRun = (a, nav, navigator) => {
      const wind = Math.sqrt(a.wind.x * a.wind.x + a.wind.y * a.wind.y);
      const chi = wind >= 1.0 ? Math.atan2(-a.wind.x, -a.wind.y) : Math.atan2(a.site.x - nav.x, a.site.y - nav.y);
      const ue = Math.sin(chi), un = Math.cos(chi), z = search.dropAltitude;
      a.runFrom = { x: a.site.x - ue * DROP_RUN_IN, y: a.site.y - un * DROP_RUN_IN, z };
      a.runTo = { x: a.site.x + ue * DROP_RUN_OUT, y: a.site.y + un * DROP_RUN_OUT, z };
      a.job = "drop";
      navigator.orbit = null;
      navigator.setRoute([
        Object.assign({ speed: cruise, label: "start of the supply run", task: -1 }, a.runFrom),
        Object.assign({ speed: cruise, label: "end of the supply run", task: -1 }, a.runTo),
        { x: a.home.x, y: a.home.y, z: homeZ(a), speed: a.homeSpeed, label: "launch point", task: -1 }], here(nav));
      a.lastIndex = 0;
      a.flight.lookAhead();
    };
    const standDown = (a, nav, navigator) => {
      a.claims = false;
      a.stoodDown = true;
      a.plan = [];
      navigator.orbit = null;
      navigator.setRoute(route(a), here(nav));
      a.lastIndex = 0;
      a.flight.lookAhead();
    };
    const searchStep = (a, t, nav, navigator, events) => {
      const say = (text) => events.push({ t, kind: "search", text });
      const k = t > 0.0 ? (1.0 / m.sim.physicsHz) * m.sim.controlDivider / WIND_AVERAGE_TAU : 1.0;
      a.wind = { x: a.wind.x + (nav.windE - a.wind.x) * k, y: a.wind.y + (nav.windN - a.wind.y) * k, z: 0.0 };
      if (!a.found) {
        const tracks = a.flight.cameraTracks();
        const ruledOut = (tr) => a.ruledOut.some((p) => dist2(p, { x: tr.sumE / tr.sumW, y: tr.sumN / tr.sumW }) < SAME_PLACE);
        const circling = a.job === "confirm", need = a.plan.some((k) => strips[k].sweep === 0) ? SPOT_SIGHTINGS : 1;
        let spotted = circling && !ruledOut(tracks[a.spotted]) ? a.spotted : -1;
        if (spotted < 0) spotted = tracks.findIndex((tr) => tr.sightings >= need && !ruledOut(tr));
        const backToSearch = () => {
          a.job = "sweep";
          navigator.orbit = null;
          a.flight.lookAhead();
          return false;
        };
        if (spotted < 0) return circling ? backToSearch() : false;
        const tr = tracks[spotted];
        const spot = { x: tr.sumE / tr.sumW, y: tr.sumN / tr.sumW, z: searchAlt(a) };
        const bearing = Math.atan2(nav.x - spot.x, nav.y - spot.y);
        if (!circling || spotted !== a.spotted) {
          a.job = "confirm";
          a.spotted = spotted;
          a.circled = 0.0;
          say(`Possible ${search.subject} spotted: circling to check`);
        } else if (dist2(nav, spot) < 1.5 * m.guidance.loiterRadius) {
          a.circled += wrapPi(bearing - a.lastBearing);
        }
        a.lastBearing = bearing;
        a.flight.lookAt(spotted, spot);
        navigator.orbit = { x: spot.x, y: spot.y, z: spot.z, speed: cruise };
        const circles = a.circled / (2.0 * PI);
        if (tr.evidence <= -SURE_EVIDENCE || (circles >= MAX_CIRCLES && tr.evidence < 0.0)) {
          a.ruledOut.push({ x: spot.x, y: spot.y });
          found.ruledOut.push({ t, by: a.id, e: spot.x, n: spot.y });
          say(`Not a ${search.subject}: ruled out`);
          return backToSearch();
        }
        if (circles < MIN_CIRCLES || (tr.evidence < SURE_EVIDENCE && circles < MAX_CIRCLES)) return true;
        a.found = a.claims = true;
        a.site = spot;
        say(`${search.subject === "campsite" ? "Campsite" : "Hiker"} confirmed: starting the supply run`);
        if (found.foundAt < 0.0) { found.foundAt = t; found.foundBy = a.id; found.site = spot; found.mistaken = spotted !== 0; }
        startRun(a, nav, navigator);
        return true;
      }
      if (a.delivered) {
        if (!a.stoodDown) standDown(a, nav, navigator);
        return true;
      }
      let other = false, nearest = true;
      const mine = dist2(nav, a.site);
      for (let j = 0; j < n; ++j) {
        const p = a.peers[j];
        if (j === a.id || !p.active) continue;
        if (p.claims && (!a.claims || j < a.id)) other = true;
        const theirs = dist2(predicted(p, t), a.site);
        if (theirs < mine || (theirs === mine && j < a.id)) nearest = false;
      }
      if (!a.claims && !other && nearest) {
        a.claims = true;
        a.stoodDown = false;
        say("Taking over the supply drop");
        startRun(a, nav, navigator);
      } else if (other && !a.stoodDown) {
        say(`A teammate has found the ${search.subject}: search over`);
        standDown(a, nav, navigator);
      }
      if (!a.claims || navigator.mode !== MODE.Mission || navigator.index === 0) return true;
      if (navigator.index === 1) {
        a.flight.lookAt(0, a.site);
        const ue = (a.runTo.x - a.runFrom.x) / (DROP_RUN_IN + DROP_RUN_OUT), un = (a.runTo.y - a.runFrom.y) / (DROP_RUN_IN + DROP_RUN_OUT);
        if ((nav.x - a.site.x) * ue + (nav.y - a.site.y) * un < -200.0) return true;
        const vel = { x: nav.velE, y: nav.velN, z: nav.airspeed * Math.sin(nav.gamma) };
        const at = predictLanding(here(nav), vel, a.wind);
        const ox = at.x - a.site.x, oy = at.y - a.site.y;
        if (ox * ue + oy * un < 0.0) return true;
        if (Math.abs(ox * un - oy * ue) <= MAX_DROP_MISS) {
          a.delivered = true;
          found.drops.push({ by: a.id, releasedAt: t, landedAt: -1.0, miss: -1.0, path: [], pkg: null });
          say("Supplies released");
          return true;
        }
      }
      say("Not lined up: going around");
      startRun(a, nav, navigator);
      return true;
    };

    for (const a of agents) {
      a.flight.hooks.before = (t, nav, navigator, events) => {
        a.nav = nav;
        a.navValid = true;
        if (!a.briefed) {
          a.briefed = true;
          events.push({ t, kind: "team", text: a.plan.length ? `Launch plan: ${search ? "search " : ""}${list(a.plan)}` : `Launch plan: no ${search ? "strips" : "targets"}, standing by` });
        }
        let allDone = true;
        for (const d of a.done) allDone = allDone && !!d;
        if (a.found) allDone = a.delivered;
        navigator.setStandBy(!allDone, search ? homeZ(a) : a.home.z + level * a.id);
        if (!available(a)) return;

        for (let j = 0; j < n; ++j) {
          if (j === a.id) continue;
          const p = a.peers[j];
          const who = agents[j].name;
          const silent = t - p.heard > cc.lostAfter;
          if (silent !== p.silentLogged && (p.available || !silent)) {
            const inRange = dist2(nav, p.pos) + cruise * (t - p.heard) < cc.range;
            events.push({ t, kind: "team", text: !silent ? `Back in contact with ${who}`
              : inRange ? `Lost contact with ${who} within radio range: its radio may have failed`
              : `Lost contact with ${who}: assuming it carries on with its plan` });
            p.silentLogged = silent;
          }
          if (!silent && !p.available && !p.stoppedLogged && p.airborne) events.push({ t, kind: "team", text: `${who} ${search ? "has dropped out of the search" : "has stopped working on targets"}` });
          if (!silent) p.stoppedLogged = !p.available;
          p.active = p.available && !silent;
        }

        if (search && searchStep(a, t, nav, navigator, events)) return;

        let changed = false;
        for (let i = 0; i < a.plan.length;) {
          if (a.done[a.plan[i]]) { a.plan.splice(i, 1); changed = true; } else ++i;
        }
        const yielded = [];
        for (let i = 0; i < a.plan.length;) {
          const task = a.plan[i];
          const mine = arrival(nav, a.plan, task);
          let drop = false;
          for (let j = 0; j < n && !drop; ++j) {
            const p = a.peers[j];
            if (j === a.id || !holds(p, task, t, nav)) continue;
            const theirs = arrival(predicted(p, t), p.plan, task);
            if (theirs < mine || (theirs === mine && j < a.id)) drop = true;
          }
          if (drop) { yielded.push(task); a.plan.splice(i, 1); changed = true; } else ++i;
        }
        if (yielded.length) events.push({ t, kind: "team", text: `Leaving ${list(yielded)} to a teammate who is closer` });

        const orphans = [], stuck = [];
        for (let task = 0; task < nt; ++task) {
          let covered = !!a.done[task] || a.plan.includes(task);
          for (let j = 0; j < n && !covered; ++j) {
            const p = a.peers[j];
            covered = j !== a.id && holds(p, task, t, nav);
          }
          if (covered) { a.orphanSince[task] = -1.0; continue; }
          if (a.orphanSince[task] < 0.0) a.orphanSince[task] = t;
          const waited = t - a.orphanSince[task];
          if (waited >= 3.0 * team.reallocateAfter) stuck.push(task);
          else if (waited >= team.reallocateAfter) orphans.push(task);
        }
        let taken = [];
        if (stuck.length) {
          const me = [{ start: nav, home: a.home, plan: a.plan.slice(), id: a.id }];
          auctionTasks(me, stuck, tp, pins);
          a.plan = me[0].plan;
          taken = stuck.slice();
        }
        if (orphans.length) {
          const bidders = [];
          let self = 0;
          for (let j = 0; j < n; ++j) {
            const p = a.peers[j];
            if (j === a.id) { self = bidders.length; bidders.push({ start: nav, home: a.home, plan: a.plan.slice(), id: a.id }); }
            else if (p.active) bidders.push({ start: predicted(p, t), home: agents[j].home, plan: p.plan.slice(), id: j });
          }
          auctionTasks(bidders, orphans, tp, pins);
          for (const task of orphans) if (bidders[self].plan.includes(task)) taken.push(task);
          if (taken.length) a.plan = bidders[self].plan;
        }
        if (taken.length) {
          taken.sort((x, y) => x - y);
          res.reallocations += taken.length;
          const check = [], takeOver = [];
          for (const task of taken) {
            let silentOwner = false;
            for (let j = 0; j < n && !silentOwner; ++j) {
              const p = a.peers[j];
              silentOwner = j !== a.id && p.available && t - p.heard > cc.lostAfter && p.plan.includes(task);
            }
            (silentOwner ? check : takeOver).push(task);
          }
          if (takeOver.length) events.push({ t, kind: "team", text: `Taking over ${list(takeOver)}` });
          if (check.length) events.push({ t, kind: "team", text: `No word for too long from the teammate flying ${list(check)}: going to check` });
          changed = true;
        }
        if (changed) {
          if (search) {
            a.plan = orderStrips(a.plan, nav);
          } else {
            const mine = { start: nav, home: a.home, plan: a.plan, id: a.id };
            improveRoute(mine, tp);
            a.plan = mine.plan;
          }
          navigator.setRoute(route(a), { x: nav.x, y: nav.y, z: nav.z });
          a.lastIndex = 0;
        }
      };

      a.flight.hooks.after = (t, nav, navigator, tg, frame, events) => {
        const wps = navigator.wps;
        const idx = Math.min(navigator.index, wps.length);
        for (let i = a.lastIndex; i < idx; ++i) {
          const task = wps[i].task;
          if (task < 0) continue;
          if (i + 1 < wps.length && wps[i + 1].task === task) continue;  // the start of a strip
          a.done[task] = 1;
          a.plan = a.plan.filter((x) => x !== task);
          if (res.visitedAt[task] < 0.0) {
            res.visitedAt[task] = t;
            res.visitedBy[task] = a.id;
            ++res.visited;
            if (res.visited === nt) res.allVisitedAt = t;
          } else {
            ++res.duplicates;
          }
        }
        a.lastIndex = idx;

        frame.target = -1;
        if (navigator.mode === MODE.Mission && idx < wps.length) frame.target = wps[idx].task;
        let heard = 0;
        for (let j = 0; j < n; ++j) if (j !== a.id && t - a.peers[j].lastRx <= 1.0) heard |= 1 << j;
        frame.heard = heard;

        // Going down for the supply run: stay level until teammates below are well clear.
        if (a.claims && sep.enabled && navigator.mode !== MODE.Glide) {
          for (let j = 0; j < n; ++j) {
            const p = a.peers[j];
            if (j === a.id || !p.airborne || t - p.heard > cc.lostAfter) continue;
            const q = predicted(p, t);
            if (q.z < nav.z && q.z > tg.altitude && dist2(q, nav) < 5.0 * sep.minDistance) tg.altitude = Math.max(tg.altitude, q.z + level);
          }
        }

        if (sep.enabled && navigator.mode !== MODE.Glide) {
          let soonest = Infinity, who = -1, whoPos = null, whoVelE = 0.0, whoVelN = 0.0, whoVelU = 0.0, whoTc = 0.0;
          for (let j = 0; j < n; ++j) {
            const p = a.peers[j];
            if (j === a.id || !p.airborne || t - p.heard > cc.lostAfter) continue;
            const q = predicted(p, t);
            const lo = Math.min(nav.z, tg.altitude), hi = Math.max(nav.z, tg.altitude);
            const vgap = q.z < lo ? lo - q.z : q.z > hi ? q.z - hi : 0.0;
            if (vgap >= sep.verticalBuffer) continue;
            const rx = q.x - nav.x, ry = q.y - nav.y;
            const wx = p.velE - nav.velE, wy = p.velN - nav.velN;
            const w2 = wx * wx + wy * wy;
            const tc = clamp(w2 > 1e-6 ? -(rx * wx + ry * wy) / w2 : 0.0, 0.0, sep.lookahead);
            const dx = rx + wx * tc, dy = ry + wy * tc;
            if (Math.sqrt(dx * dx + dy * dy) >= sep.minDistance) continue;
            const dot = nav.velE * p.velE + nav.velN * p.velN;
            const norms = Math.sqrt((nav.velE * nav.velE + nav.velN * nav.velN) * (p.velE * p.velE + p.velN * p.velN));
            const headOn = norms > 0.0 && dot < -0.7 * norms;
            const giveWay = a.id > j || headOn || tc < 5.0 || p.mode === MODE.Glide;
            if (giveWay && tc < soonest) { soonest = tc; who = j; whoPos = q; whoVelE = p.velE; whoVelN = p.velN; whoVelU = p.velU; whoTc = tc; }
          }
          if (who >= 0) {
            if (!a.avoiding) {
              const speed = Math.sqrt(nav.velE * nav.velE + nav.velN * nav.velN);
              const miss = (sign) => {
                const chi = tg.heading + sign * deg2rad(sep.turnDeg);
                const rx = whoPos.x - nav.x, ry = whoPos.y - nav.y;
                const wx = whoVelE - speed * Math.sin(chi), wy = whoVelN - speed * Math.cos(chi);
                const w2 = wx * wx + wy * wy;
                const tc = clamp(w2 > 1e-6 ? -(rx * wx + ry * wy) / w2 : 0.0, 0.0, sep.lookahead);
                const dx = rx + wx * tc, dy = ry + wy * tc;
                return Math.sqrt(dx * dx + dy * dy);
              };
              a.avoidSign = miss(-1.0) > miss(1.0) ? -1.0 : 1.0;
              const stepUp = sep.verticalBuffer + 15.0;
              const myVelU = nav.airspeed * Math.sin(nav.gamma);
              const sameWay = (myVelU > 1.0 && whoVelU > 1.0) || (myVelU < -1.0 && whoVelU < -1.0);
              const dz = nav.z + myVelU * whoTc - (whoPos.z + whoVelU * whoTc);
              const up = sameWay ? (a.id < who) === (myVelU > 0.0) : Math.abs(dz) < 5.0 ? a.id < who : dz > 0.0;
              const room = Math.min(stepUp, tg.altitude - 60.0);
              a.avoidClimb = up || room < 15.0 ? stepUp : -room;
              a.avoidAlt = Math.max(60.0, Math.min(tg.altitude, nav.z) + a.avoidClimb);
              if (a.avoidClimb > 0.0) a.avoidAlt = Math.max(tg.altitude, nav.z) + a.avoidClimb;
              events.push({ t, kind: "traffic", text: `Traffic: ${agents[who].name} too close, turning ${a.avoidSign > 0 ? "right" : "left"}${a.avoidClimb > 0 ? " and climbing" : " and descending"}` });
            }
            a.avoiding = true;
            a.avoidUntil = t + 2.0;
          } else if (a.avoiding && t >= a.avoidUntil) {
            a.avoiding = false;
            events.push({ t, kind: "traffic", text: "Clear of traffic" });
          }
        } else if (a.avoiding) {
          a.avoiding = false;
        }
        if (a.avoiding) {
          tg.heading = wrapPi(tg.heading + a.avoidSign * deg2rad(sep.turnDeg));
          tg.altitude = a.avoidClimb > 0.0 ? Math.max(tg.altitude, a.avoidAlt) : Math.min(tg.altitude, a.avoidAlt);
        }
        frame.avoid = a.avoiding;
      };
      a.flight.nav.setRoute(route(a), a.home);
    }

    const physicsDt = 1.0 / m.sim.physicsHz;
    const div = m.sim.controlDivider;
    const controlHz = 1.0 / (physicsDt * div);
    const msgDiv = Math.max(1, Math.round(controlHz / cc.rateHz));
    const radio = new Rng((m.sensors.seed ^ 0xC0A11E5) | 0);
    const inside = new Array(n * n).fill(0);

    for (let stepI = 0; ; ++stepI) {
      const t = stepI * physicsDt;
      const control = stepI % div === 0;
      const k = Math.trunc(stepI / div);

      if (control && k > 0 && k % msgDiv === 0) {
        const msgs = agents.map((a) => ({
          pos: { x: a.nav.x, y: a.nav.y, z: a.nav.z }, velE: a.nav.velE, velN: a.nav.velN, velU: a.nav.airspeed * Math.sin(a.nav.gamma),
          mode: a.flight.nav.mode, available: available(a), airborne: !a.flight.finished, plan: a.plan.slice(), done: a.done.slice(),
          found: a.found, delivered: a.delivered, claims: a.claims, site: a.site, ruledOut: a.ruledOut.slice(),
        }));
        for (let from = 0; from < n; ++from) {
          const src = agents[from];
          for (let to = 0; to < n; ++to) {
            if (to === from) continue;
            const u = radio.uniform();
            if (!src.flight.linkOk()) continue;
            ++res.messagesSent;
            const dst = agents[to];
            const ps = src.flight.frame.state, pd = dst.flight.frame.state;
            const dz = ps.z - pd.z;
            const d = Math.sqrt((ps.x - pd.x) * (ps.x - pd.x) + (ps.y - pd.y) * (ps.y - pd.y) + dz * dz);
            if (!dst.flight.linkOk() || d > cc.range || u < cc.dropRate) continue;
            ++res.messagesDelivered;
            const msg = msgs[from];
            const p = dst.peers[from];
            p.heard = t; p.lastRx = t; p.pos = msg.pos; p.velE = msg.velE; p.velN = msg.velN; p.velU = msg.velU;
            p.mode = msg.mode; p.available = msg.available; p.airborne = msg.airborne; p.plan = msg.plan.slice();
            p.claims = msg.claims;
            if (msg.found && !dst.found) { dst.found = true; dst.site = msg.site; }
            if (msg.delivered) dst.delivered = true;
            for (const p of msg.ruledOut) if (!dst.ruledOut.some((q) => dist2(p, q) < SAME_PLACE)) dst.ruledOut.push(p);
            setDue(p, t);
            for (let ti = 0; ti < msg.done.length; ++ti) if (msg.done[ti]) dst.done[ti] = 1;
          }
        }
      }

      let any = false;
      for (const a of agents) {
        if (a.flight.finished) continue;
        if (a.flight.step()) any = true;
      }

      // Supply packages, in the real wind (with the gusts at the aircraft that dropped them).
      for (const d of found.drops) {
        const f = agents[d.by].flight.frame, w = { x: f.wind[0], y: f.wind[1], z: f.wind[2] };
        if (!d.pkg) {
          const s = f.state, horiz = s.airspeed * Math.cos(s.gamma);
          d.pkg = { pos: { x: s.x, y: s.y, z: s.z }, age: 0.0,
            vel: { x: horiz * Math.sin(s.heading) + w.x, y: horiz * Math.cos(s.heading) + w.y, z: s.airspeed * Math.sin(s.gamma) + w.z } };
          d.path.push([t, d.pkg.pos]);
        }
        if (d.landedAt >= 0.0) continue;
        any = true;
        stepPackage(d.pkg, w, physicsDt);
        if (d.pkg.pos.z <= GROUND_ALT) { d.landedAt = t + physicsDt; d.miss = dist2(d.pkg.pos, camTruth[0]); }
        if (d.landedAt >= 0.0 || t + physicsDt >= d.path[d.path.length - 1][0] + 0.2) d.path.push([t + physicsDt, d.pkg.pos]);
      }

      if (control) {
        for (let i = 0; i < n; ++i) {
          const a = agents[i];
          for (let j = i + 1; j < n; ++j) {
            const b = agents[j];
            const key = i * n + j;
            if (a.flight.finished || b.flight.finished || !a.navValid || !b.navValid) { inside[key] = 0; continue; }
            const pa = a.flight.frame.state, pb = b.flight.frame.state;
            const dh = Math.sqrt((pa.x - pb.x) * (pa.x - pb.x) + (pa.y - pb.y) * (pa.y - pb.y));
            const dz = Math.abs(pa.z - pb.z);
            res.minSeparation = Math.min(res.minSeparation, Math.sqrt(dh * dh + dz * dz));
            const isIn = dh < sep.minDistance && dz < sep.verticalBuffer;
            if (isIn && !inside[key]) ++res.separationLosses;
            inside[key] = isIn ? 1 : 0;
          }
        }
      }
      if (!any) { res.time = t + physicsDt; break; }
    }

    const results = agents.map((a) => a.flight.finish());
    for (const r of results) res.time = Math.max(res.time, r.time);
    // Pool every aircraft's sightings of each target.
    res.located = [];
    if (m.camera.enabled) {
      const pooled = camCues.map(newTrack);
      for (const a of agents) {
        a.flight.cameraTracks().forEach((tr, t) => {
          pooled[t].sumW += tr.sumW; pooled[t].sumE += tr.sumE; pooled[t].sumN += tr.sumN; pooled[t].sightings += tr.sightings;
        });
      }
      res.located = summarizeTracks(camCues, camTruth, pooled);
    }
    const allVisited = res.visited === nt;
    const drop = found.drops[0];
    const complete = search ? !!drop && drop.landedAt >= 0.0 && !found.mistaken : allVisited;
    const success = complete && results.every((r) => r.outcome !== "crashed" && r.outcome !== "timeLimit");
    let outcomeText;
    if (search) {
      const who = search.subject === "campsite" ? "Campsite" : "Hiker";
      outcomeText = found.foundAt < 0.0 ? `${who} not found: searched ${res.visited} of ${nt} strips`
        : found.mistaken ? `Fooled by a lookalike at ${clockText(found.foundAt)}: ${who.toLowerCase()} not found`
        : !complete ? `${who} found at ${clockText(found.foundAt)}, but no supplies delivered`
        : `${who} found at ${clockText(found.foundAt)}, supplies landed ${Math.round(drop.miss)} m away at ${clockText(drop.landedAt)}`;
    } else if (allVisited) {
      outcomeText = `All ${nt} targets visited by ${clockText(res.allVisitedAt)}`;
    } else {
      outcomeText = `${res.visited} of ${nt} targets visited`;
    }
    const first = agents[0].flight;
    return Object.assign({
      format: "lettuce/replay@1",
      kind: "team",
      name: m.name,
      engine: "browser",
      config: replayConfig(m, first.controlDt, first.baseWind),
      result: {
        complete, success, outcome: complete ? "complete" : "incomplete", outcomeText,
        time: r2(res.time), targets: nt, visited: res.visited, duplicates: res.duplicates, allVisitedAt: r2(res.allVisitedAt),
        minSeparation: r2(res.minSeparation), separationLosses: res.separationLosses,
        messagesSent: res.messagesSent, messagesDelivered: res.messagesDelivered, reallocations: res.reallocations,
      },
      mission: m,
      waypoints: m.waypoints.map((w) => ({ e: w.e, n: w.n, alt: w.alt, speed: w.speed })),
      camera: replayCamera(m, res.located),
      targets: res.visitedAt.map((v, i) => ({ visitedAt: r2(v), by: res.visitedBy[i] })),
      fields: REPLAY_FIELDS.concat(["target", "avoid", "heard"]),
      vehicles: agents.map((a, i) => ({ name: a.name, result: replayResult(results[i]), events: replayEvents(a.flight.events), frames: thin(a.rec.frames) })),
    }, search ? {
      search: {
        subject: search.subject, foundAt: r2(found.foundAt), foundBy: found.foundBy, siteE: r2(found.site.x), siteN: r2(found.site.y),
        strips: strips.map((s) => [r2(s.a.x), r2(s.a.y), r2(s.b.x), r2(s.b.y)]),
        woods: scene.woods.map((w) => [r2(w.e), r2(w.n), r2(w.r)]),
        ruledOut: found.ruledOut.map((q) => ({ t: r2(q.t), by: q.by, e: r2(q.e), n: r2(q.n) })), mistaken: found.mistaken,
        drops: found.drops.map((d) => ({ by: d.by, releasedAt: r2(d.releasedAt), landedAt: r2(d.landedAt), miss: r2(d.miss),
          path: d.path.map(([pt, q]) => [r2(pt), r2(q.x), r2(q.y), r2(q.z)]) })),
      },
    } : {});
  }

  // The plans the team would agree at launch (for previewing in the planner).
  // Next permutation in lexicographic order (std::next_permutation).
  function nextPermutation(a) {
    let i = a.length - 2;
    while (i >= 0 && a[i] >= a[i + 1]) --i;
    if (i < 0) return false;
    let j = a.length - 1;
    while (a[j] <= a[i]) --j;
    [a[i], a[j]] = [a[j], a[i]];
    for (let l = i + 1, r = a.length - 1; l < r; ++l, --r) [a[l], a[r]] = [a[r], a[l]];
    return true;
  }

  // The launch plan (mirrors planTeam in team.cpp). Auction, then local
  // search. With assigned targets, a second start too: plan as if nothing
  // were assigned, give each of those routes to the aircraft that suits the
  // assignments best, hand any assigned target still elsewhere to its
  // aircraft, and improve that. Keep the better of the two: an assignment can
  // steer the greedy auction into a start that local search can't climb out of.
  function planTeam(bs, tp, pins) {
    const all = [...Array(tp.length).keys()];
    auctionTasks(bs, all, tp, pins);
    improvePlans(bs, tp, pins);
    if (!pins.some((p) => p >= 0)) return;
    const free = bs.map((b) => ({ start: b.start, home: b.home, plan: [], id: b.id }));
    auctionTasks(free, all, tp, []);
    improvePlans(free, tp, []);
    const n = bs.length, order = [...Array(n).keys()];
    let bestOrder = order.slice(), bestKept = -1, bestLongest = Infinity;
    do {
      let kept = 0, longest = 0.0;
      for (let k = 0; k < n; ++k) {
        const b = { start: bs[k].start, home: bs[k].home, plan: free[order[k]].plan, id: bs[k].id };
        for (const t of b.plan) if (pins[t] === b.id) ++kept;
        longest = Math.max(longest, planLength(b, tp));
      }
      if (kept > bestKept || (kept === bestKept && longest < bestLongest - MIN_GAIN)) {
        bestKept = kept; bestLongest = longest; bestOrder = order.slice();
      }
    } while (nextPermutation(order));
    const alt = bs.map((b, k) => ({ start: b.start, home: b.home, plan: free[bestOrder[k]].plan.slice(), id: b.id }));
    const loose = [];
    for (let k = 0; k < n; ++k) {
      for (let i = alt[k].plan.length - 1; i >= 0; --i) {
        if (!allowed(alt, k, alt[k].plan[i], pins)) { loose.unshift(alt[k].plan[i]); alt[k].plan.splice(i, 1); }
      }
    }
    loose.sort((a, b) => a - b);
    auctionTasks(alt, loose, tp, pins);
    improvePlans(alt, tp, pins);
    let longestMain = 0.0, longestAlt = 0.0;
    for (const b of bs) longestMain = Math.max(longestMain, planLength(b, tp));
    for (const b of alt) longestAlt = Math.max(longestAlt, planLength(b, tp));
    const cap = Math.min(longestMain, longestAlt) * MAX_LONGEST_GROWTH;
    if (objective(alt, tp, cap) < objective(bs, tp, cap) - MIN_GAIN) {
      for (let k = 0; k < n; ++k) bs[k].plan = alt[k].plan;
    }
  }

  function teamPlan(missionInput) {
    const m = normalizeMission(missionInput);
    if (!m.team || m.team.vehicles.length < 2) return null;
    const tp = m.waypoints.map((w) => ({ x: w.e, y: w.n, z: w.alt }));
    const pins = m.waypoints.map((w) => (w.vehicle || 0) - 1);
    const bidders = m.team.vehicles.map((v, i) => ({ start: { x: v.e, y: v.n, z: v.alt }, home: { x: v.e, y: v.n, z: v.alt }, plan: [], id: i }));
    planTeam(bidders, tp, pins);
    return bidders.map((b) => b.plan);
  }

  // The team demo mission (mirrors MissionSpec::teamDemo).
  function teamDemo(nVehicles = 3) {
    const m = clone(DEFAULT_MISSION);
    m.name = "Team survey";
    m.start = { e: 0, n: 0, alt: 100, headingDeg: 0, speed: 30 };
    m.waypoints = [[-600, 1400, 120], [300, 2300, 120], [1500, 2600, 130], [2400, 1800, 130], [1700, 1000, 120], [2600, 300, 120], [900, 1700, 120], [-300, 2700, 130]]
      .map(([e, n, alt]) => ({ e, n, alt, speed: 30 }));
    m.faults = [];
    m.team = {
      vehicles: [...Array(nVehicles).keys()].map((i) => ({ name: `UAV-${i + 1}`, e: 250 * i, n: 0, alt: 100, headingDeg: 0, speed: 30 })),
      comms: { rateHz: 2, range: 20000, dropRate: 0.1, lostAfter: 5 },
      separation: { enabled: true, minDistance: 120, verticalBuffer: 30, lookahead: 30, turnDeg: 45 },
      reallocateAfter: 2,
    };
    return normalizeMission(m);
  }

  // The search demo mission (mirrors MissionSpec::searchDemo).
  function searchDemo(nVehicles = 1) {
    const m = teamDemo(nVehicles);
    m.name = "Search and supply drop";
    m.search = { subject: "hiker", altitude: 250, dropAltitude: 60, trees: 0.3, lookalikes: 5 };
    m.wind = { speed: 5, fromDeg: 250 };
    m.environment.gustSigma = 1;
    m.waypoints = [[-600, 1200], [-300, 2700], [900, 2900], [1100, 1200]].map(([e, n]) => ({ e, n, alt: 100, speed: 30 }));
    return normalizeMission(m);
  }

  // ---------------------------------------------------------------- Monte Carlo

  // Mirrors lettuce::disperse / runMonteCarlo (src/montecarlo.cpp): same
  // per-run generator, same draw order, same rounding, same gates.
  const DEFAULT_DISPERSIONS = Object.freeze({
    maxWind: 10, maxGust: 2, headingBiasDeg: 5, baroBias: 8,
    massSpread: 0.1, dragSpread: 0.15, thrustSpread: 0.1, faultProbability: 0.3,
  });
  const DEFAULT_GATES = Object.freeze({
    minCleanCompletion: 0.99, minFaultedSafe: 0.99, maxRmsCrossTrackP95: 30,
    maxNavErrorP95: 8, minNavCoverage: 0.85, maxNavCoverage: 0.995,
  });
  const roundTo = (x, scale) => Math.floor(x * scale + 0.5) / scale;

  function disperse(baseInput, dIn, seed, index) {
    const base = normalizeMission(baseInput);
    const d = Object.assign({}, DEFAULT_DISPERSIONS, dIn || {});
    const r = new Rng((seed ^ Math.imul(index, 0x9E3779B1 | 0)) | 0);
    const u = (lo, hi) => lo + (hi - lo) * r.uniform();
    const info = { index };
    const maxWind = Math.min(d.maxWind, 0.8 * base.start.speed);
    info.windSpeed = roundTo(u(0.0, maxWind), 100.0);
    info.windFromDeg = roundTo(u(0.0, 360.0), 10.0);
    info.gustSigma = roundTo(u(0.0, d.maxGust), 100.0);
    info.sensorSeed = r.nextU32();
    info.headingBiasDeg = roundTo(u(-d.headingBiasDeg, d.headingBiasDeg), 100.0);
    info.baroBias = roundTo(u(-d.baroBias, d.baroBias), 100.0);
    info.massFactor = roundTo(u(1.0 - d.massSpread, 1.0 + d.massSpread), 1000.0);
    info.dragFactor = roundTo(u(1.0 - d.dragSpread, 1.0 + d.dragSpread), 1000.0);
    info.thrustFactor = roundTo(u(1.0 - d.thrustSpread, 1.0 + d.thrustSpread), 1000.0);
    const faultRoll = r.uniform(), typeRoll = r.uniform(), startRoll = r.uniform(), durRoll = r.uniform(), durValue = r.uniform();
    info.fault = null;
    if (faultRoll < d.faultProbability) {
      let t = 0.0, pe = base.start.e, pn = base.start.n;
      for (const w of base.waypoints) { t += Math.hypot(w.e - pe, w.n - pn) / Math.max(w.speed, 1.0); pe = w.e; pn = w.n; }
      const latest = Math.max(30.0, 0.8 * t);
      const start = roundTo(20.0 + (latest - 20.0) * startRoll, 10.0);
      if (typeRoll < 1.0 / 3.0) info.fault = { type: "gpsLoss", start, duration: durRoll < 0.25 ? 0.0 : roundTo(5.0 + 40.0 * durValue, 10.0) };
      else if (typeRoll < 2.0 / 3.0) info.fault = { type: "linkLoss", start, duration: durRoll < 0.3 ? 0.0 : roundTo(2.0 + 23.0 * durValue, 10.0) };
      else info.fault = { type: "engineOut", start, duration: 0.0 };
    }
    const m = clone(base);
    m.name = `${base.name} #${index}`;
    m.wind = { speed: info.windSpeed, fromDeg: info.windFromDeg };
    m.environment.gustSigma = info.gustSigma;
    m.sensors.seed = info.sensorSeed;
    m.sensors.headingBiasDeg = info.headingBiasDeg;
    m.sensors.baroBias = info.baroBias;
    m.autopilot.assumedModel = { massKg: base.aircraft.massKg, maxThrustN: base.aircraft.maxThrustN, cd0: base.aircraft.cd0 };
    m.aircraft.massKg = roundTo(base.aircraft.massKg * info.massFactor, 1000.0);
    m.aircraft.cd0 = roundTo(base.aircraft.cd0 * info.dragFactor, 100000.0);
    m.aircraft.maxThrustN = roundTo(base.aircraft.maxThrustN * info.thrustFactor, 1000.0);
    if (info.fault) m.faults.push(info.fault);
    return { mission: m, info };
  }

  // Flies one Monte Carlo run and returns a report row (same fields as the C++ report).
  const MC_FIELDS = ["run", "windSpeed", "windFromDeg", "gustSigma", "headingBiasDeg", "baroBias",
    "massFactor", "dragFactor", "thrustFactor", "fault", "faultStart", "faultDuration",
    "outcome", "time", "rmsCrossTrack", "maxCrossTrack", "maxEstError", "navCoverage", "waypointsReached"];
  function mcRun(base, d, seed, index) {
    const { mission, info } = disperse(base, d, seed, index);
    const res = simulate(mission, { replayRateHz: 0.2 }).result;  // frames aren't needed here
    const outcome = res.outcome === "forcedLanding" && /^Glided home/.test(res.outcomeText) ? "glidedHome" : res.outcome;
    const f = info.fault;
    return [index, info.windSpeed, info.windFromDeg, info.gustSigma, info.headingBiasDeg, info.baroBias,
      info.massFactor, info.dragFactor, info.thrustFactor, f ? f.type : null, f ? f.start : 0, f ? f.duration : 0,
      outcome, res.time, res.rmsCrossTrack, res.maxCrossTrack, res.maxEstError, res.navCoverage, res.waypointsReached];
  }

  // Aggregates rows into the same summary and gates as the C++ report.
  function summarizeMonteCarlo(rows, sensorsEnabled, gatesIn) {
    const g = Object.assign({}, DEFAULT_GATES, gatesIn || {});
    const F = Object.fromEntries(MC_FIELDS.map((k, i) => [k, i]));
    const stats = (v) => {
      if (!v.length) return { p50: 0, p95: 0, max: 0 };
      v = v.slice().sort((a, b) => a - b);
      const rank = (q) => { const i = Math.ceil(q * v.length); return v[Math.min(v.length - 1, i === 0 ? 0 : i - 1)]; };
      return { p50: rank(0.5), p95: rank(0.95), max: v[v.length - 1] };
    };
    let clean = 0, faulted = 0, cleanDone = 0, faultedSafe = 0, cov = 0, minCov = 1;
    const rms = [], maxX = [], nav = [], times = [], outcomes = {};
    for (const r of rows) {
      const o = r[F.outcome], safe = o !== "crashed" && o !== "timeLimit";
      outcomes[o] = (outcomes[o] || 0) + 1;
      if (r[F.fault]) { faulted++; if (safe) faultedSafe++; }
      else {
        clean++; if (o === "complete") cleanDone++;
        rms.push(r[F.rmsCrossTrack]); maxX.push(r[F.maxCrossTrack]); nav.push(r[F.maxEstError]); times.push(r[F.time]);
      }
      cov += r[F.navCoverage]; minCov = Math.min(minCov, r[F.navCoverage]);
    }
    const s = {
      cleanRuns: clean, faultedRuns: faulted,
      cleanCompletion: clean ? cleanDone / clean : 1, faultedSafe: faulted ? faultedSafe / faulted : 1,
      meanNavCoverage: rows.length ? cov / rows.length : 1, minNavCoverage: minCov,
      rmsCrossTrack: stats(rms), maxCrossTrack: stats(maxX), navError: stats(nav), flightTime: stats(times), outcomes,
    };
    const pct = (x, dp = 0) => `${(x * 100).toFixed(dp)}`;
    const gates = [
      { name: "Clean runs complete the mission", value: s.cleanCompletion, limit: `>= ${pct(g.minCleanCompletion)}%`, pass: s.cleanCompletion >= g.minCleanCompletion },
      { name: "Runs with a fault end safely", value: s.faultedSafe, limit: `>= ${pct(g.minFaultedSafe)}%`, pass: s.faultedSafe >= g.minFaultedSafe },
      { name: "Off route, RMS (95th percentile)", value: s.rmsCrossTrack.p95, limit: `<= ${g.maxRmsCrossTrackP95.toFixed(0)} m`, pass: s.rmsCrossTrack.p95 <= g.maxRmsCrossTrackP95 },
    ];
    if (sensorsEnabled) {
      gates.push({ name: "Worst position error (95th percentile)", value: s.navError.p95, limit: `<= ${g.maxNavErrorP95.toFixed(0)} m`, pass: s.navError.p95 <= g.maxNavErrorP95 });
      gates.push({ name: "Time inside the EKF's 95% bound", value: s.meanNavCoverage, limit: `${pct(g.minNavCoverage)}-${pct(g.maxNavCoverage, 1)}%`,
        pass: s.meanNavCoverage >= g.minNavCoverage && s.meanNavCoverage <= g.maxNavCoverage });
    }
    return { summary: s, gates, passed: gates.every((x) => x.pass) };
  }

  const api = { attitudeQuat, cameraQuat, projectRaw, pixelRay, pointGimbal, projectToPixel, pixelToGround, cameraTruth, cameraFootprint, simulate, teamPlan, planTeam, improvePlans, countCrossings, dragForce, levelPower, simulateTeam: (m, o) => simulateTeam(normalizeMission(m), o), teamDemo, searchDemo, searchStrips, auctionTasks, disperse, mcRun, summarizeMonteCarlo, MC_FIELDS, DEFAULT_DISPERSIONS, DEFAULT_GATES, normalizeMission, windVector, wrapPi, geoToEnu, enuToGeo, DEFAULT_MISSION, FAULT_TYPES, MODE_NAMES, clone, Rng };
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.Lettuce = api;
})(typeof window !== "undefined" ? window : globalThis);

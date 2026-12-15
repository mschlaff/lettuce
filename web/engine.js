// JavaScript port of the Lettuce flight engine, used by the browser mission
// planner. It mirrors the C++ code operation for operation (model, RK4/Euler,
// PID, autopilot, navigator, simulation loop and replay recorder), and
// tools/parity.js checks in CI that both produce the same flight for the
// same mission file. The C++ simulator remains the source of truth: change
// it first, then mirror the change here.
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

  // ---------------------------------------------------------------- mission

  const DEFAULT_MISSION = Object.freeze({
    format: "lettuce/mission@1",
    name: "Survey box",
    start: { e: 0, n: 0, alt: 100, headingDeg: 0, speed: 30 },
    wind: { speed: 0, fromDeg: 0 },
    aircraft: {
      massKg: 12, maxThrustN: 60, dragCoeff: 0.03, tauBank: 0.5, tauGamma: 1,
      maxBankDeg: 35, maxGammaDeg: 15, minAirspeed: 15,
    },
    autopilot: {
      heading: { kp: 1.2, ki: 0, kd: 0 },
      altitude: { kp: 0.012, ki: 0.001, kd: 0 },
      airspeed: { kp: 0.08, ki: 0.04, kd: 0 },
      throttleFeedForward: true,
    },
    sim: { integrator: "RK4", physicsHz: 100, controlDivider: 2, maxTime: 600, acceptanceRadius: 60 },
    waypoints: [
      { e: 0, n: 1500, alt: 120, speed: 30 },
      { e: 1500, n: 1500, alt: 150, speed: 32 },
      { e: 1500, n: 0, alt: 150, speed: 35 },
      { e: 0, n: 0, alt: 100, speed: 28 },
    ],
  });

  function clone(o) { return JSON.parse(JSON.stringify(o)); }

  // Fills defaults and validates with the same rules and messages as the
  // C++ parseMission. Throws Error on invalid input.
  function normalizeMission(input) {
    if (!input || typeof input !== "object" || Array.isArray(input)) throw new Error("mission must be a JSON object");
    const fmt = input.format === undefined ? "lettuce/mission@1" : input.format;
    if (typeof fmt !== "string" || !(fmt.startsWith("lettuce/mission@") || fmt.startsWith("uav-sil-sim/mission@"))) throw new Error("not a Lettuce mission file");

    const d = DEFAULT_MISSION;
    const sec = (key) => {
      const v = input[key];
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
    const gains = (obj, def) => ({ kp: num(obj, "kp", def.kp), ki: num(obj, "ki", def.ki), kd: num(obj, "kd", def.kd) });

    const start = sec("start"), wind = sec("wind"), ac = sec("aircraft"), ap = sec("autopilot"), sim = sec("sim");
    const subsec = (obj, key) => {
      const v = obj[key];
      if (v === undefined || v === null) return {};
      if (typeof v !== "object" || Array.isArray(v)) throw new Error(`"${key}" must be an object`);
      return v;
    };

    const m = {
      format: "lettuce/mission@1",
      name: typeof input.name === "string" ? input.name : "Custom mission",
      start: {
        e: num(start, "e", 0), n: num(start, "n", 0), alt: num(start, "alt", 100),
        headingDeg: num(start, "headingDeg", 0), speed: num(start, "speed", 30),
      },
      wind: { speed: num(wind, "speed", 0), fromDeg: num(wind, "fromDeg", 0) },
      aircraft: {
        massKg: num(ac, "massKg", d.aircraft.massKg),
        maxThrustN: num(ac, "maxThrustN", d.aircraft.maxThrustN),
        dragCoeff: num(ac, "dragCoeff", d.aircraft.dragCoeff),
        tauBank: num(ac, "tauBank", d.aircraft.tauBank),
        tauGamma: num(ac, "tauGamma", d.aircraft.tauGamma),
        maxBankDeg: num(ac, "maxBankDeg", d.aircraft.maxBankDeg),
        maxGammaDeg: num(ac, "maxGammaDeg", d.aircraft.maxGammaDeg),
        minAirspeed: num(ac, "minAirspeed", d.aircraft.minAirspeed),
      },
      autopilot: {
        heading: gains(subsec(ap, "heading"), d.autopilot.heading),
        altitude: gains(subsec(ap, "altitude"), d.autopilot.altitude),
        airspeed: gains(subsec(ap, "airspeed"), d.autopilot.airspeed),
        throttleFeedForward: bool(ap, "throttleFeedForward", true),
      },
      sim: {
        integrator: sim.integrator === undefined ? "RK4" : sim.integrator,
        physicsHz: num(sim, "physicsHz", 100),
        controlDivider: Math.trunc(num(sim, "controlDivider", 2)),
        maxTime: num(sim, "maxTime", 600),
        acceptanceRadius: num(sim, "acceptanceRadius", 60),
      },
      waypoints: [],
    };

    if (m.sim.integrator !== "RK4" && m.sim.integrator !== "Euler") throw new Error('"integrator" must be "RK4" or "Euler"');
    if (!Array.isArray(input.waypoints)) throw new Error('"waypoints" must be an array');
    for (const w of input.waypoints) {
      if (!w || typeof w !== "object" || Array.isArray(w)) throw new Error("each waypoint must be an object");
      m.waypoints.push({ e: num(w, "e", 0), n: num(w, "n", 0), alt: num(w, "alt", 100), speed: num(w, "speed", 30) });
    }

    const p = m.aircraft, req = (ok, msg) => { if (!ok) throw new Error(msg); };
    req(m.waypoints.length > 0, "mission needs at least one waypoint");
    req(m.sim.physicsHz >= 10 && m.sim.physicsHz <= 1000, "physicsHz must be between 10 and 1000");
    req(m.sim.controlDivider >= 1 && m.sim.controlDivider <= 50, "controlDivider must be 1-50");
    req(m.sim.maxTime > 0 && m.sim.maxTime <= 7200, "maxTime must be 0-7200 s");
    req(p.massKg > 0 && p.maxThrustN > 0 && p.dragCoeff > 0, "mass, thrust and drag must be positive");
    req(p.tauBank > 0 && p.tauGamma > 0, "time constants must be positive");
    req(p.maxBankDeg > 0 && p.maxBankDeg < 80, "maxBankDeg must be 0-80");
    req(p.maxGammaDeg > 0 && p.maxGammaDeg < 45, "maxGammaDeg must be 0-45");
    req(m.start.speed >= p.minAirspeed, "start speed is below minAirspeed");
    req(m.wind.speed >= 0 && m.wind.speed < m.start.speed, "wind must be slower than the aircraft");
    req(m.sim.acceptanceRadius > 0, "acceptanceRadius must be positive");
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

  // State: { x, y, z, airspeed, heading, bank, gamma } (radians)
  function derivative(P, wind, s, u) {
    const v = Math.max(s.airspeed, P.minAirspeed);
    const throttle = clamp(u.throttle, 0.0, 1.0);
    const bankCmd = clamp(u.bankCmd, -P.maxBankRad, P.maxBankRad);
    const gammaCmd = clamp(u.gammaCmd, -P.maxGammaRad, P.maxGammaRad);
    const thrust = throttle * P.maxThrustN;
    const drag = P.dragCoeff * v * v;
    const horiz = v * Math.cos(s.gamma);
    return {
      vx: horiz * Math.sin(s.heading) + wind[0],
      vy: horiz * Math.cos(s.heading) + wind[1],
      vz: v * Math.sin(s.gamma) + 0.0,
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

  function step(P, wind, s, u, dt, rk4) {
    let n;
    if (!rk4) {
      n = addScaled(s, derivative(P, wind, s, u), dt);
    } else {
      const k1 = derivative(P, wind, s, u);
      const k2 = derivative(P, wind, addScaled(s, k1, dt / 2.0), u);
      const k3 = derivative(P, wind, addScaled(s, k2, dt / 2.0), u);
      const k4 = derivative(P, wind, addScaled(s, k3, dt), u);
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

  // ---------------------------------------------------------------- simulate

  // Runs a mission and returns a replay object in the same format as
  // `lettuce --replay` (lettuce/replay@1).
  function simulate(missionInput, opts = {}) {
    const m = normalizeMission(missionInput);
    const rateHz = opts.replayRateHz || 10;

    const P = {
      massKg: m.aircraft.massKg, maxThrustN: m.aircraft.maxThrustN, dragCoeff: m.aircraft.dragCoeff,
      tauBank: m.aircraft.tauBank, tauGamma: m.aircraft.tauGamma,
      maxBankRad: deg2rad(m.aircraft.maxBankDeg), maxGammaRad: deg2rad(m.aircraft.maxGammaDeg),
      minAirspeed: m.aircraft.minAirspeed,
    };
    const wind = windVector(m);
    const g = (src, lo, hi) => ({ kp: src.kp, ki: src.ki, kd: src.kd, outMin: lo, outMax: hi });
    const headingPid = new Pid(g(m.autopilot.heading, -P.maxBankRad, P.maxBankRad));
    const altitudePid = new Pid(g(m.autopilot.altitude, -P.maxGammaRad, P.maxGammaRad));
    const airspeedPid = new Pid(g(m.autopilot.airspeed, 0.0, 1.0));
    const useFF = m.autopilot.throttleFeedForward;
    // Mirrors Autopilot::trimThrottle: drag plus gravity along the flight path.
    const trimThrottle = (airspeed, gamma) => {
      const v = Math.max(airspeed, P.minAirspeed);
      return clamp((P.dragCoeff * v * v + P.massKg * GRAVITY * Math.sin(gamma)) / P.maxThrustN, 0.0, 1.0);
    };

    const wps = m.waypoints;
    const R = m.sim.acceptanceRadius;
    let wpIndex = 0;
    let lastTargets = { heading: 0.0, altitude: 100.0, airspeed: 30.0 };
    function navUpdate(s) {
      while (wpIndex < wps.length) {
        if (Math.hypot(wps[wpIndex].e - s.x, wps[wpIndex].n - s.y) > R) break;
        ++wpIndex;
      }
      if (wpIndex >= wps.length) return lastTargets;
      const w = wps[wpIndex];
      lastTargets = { heading: Math.atan2(w.e - s.x, w.n - s.y), altitude: w.alt, airspeed: w.speed };
      return lastTargets;
    }

    let s = {
      x: m.start.e, y: m.start.n, z: m.start.alt, airspeed: m.start.speed,
      heading: wrapPi(deg2rad(m.start.headingDeg)), bank: 0.0, gamma: 0.0,
    };

    // Recorder state (mirrors ReplayRecorder)
    const period = 1.0 / rateHz;
    let nextSample = 0.0, started = false, lastWp = 0;
    const frames = [], events = [];
    const r2 = (x) => Math.round(x * 100) / 100;
    function observe(time, st, u, tg, idx) {
      if (!started) { started = true; lastWp = idx; events.push({ t: r2(time), kind: "start", text: "Mission started" }); }
      while (lastWp < idx) { ++lastWp; events.push({ t: r2(time), kind: "waypoint", text: `Reached WP${lastWp}` }); }
      if (time + 1e-9 >= nextSample) {
        frames.push([r2(time), r2(st.x), r2(st.y), r2(st.z), r2(st.airspeed), r2(rad2deg(st.heading)),
          r2(rad2deg(st.bank)), r2(rad2deg(st.gamma)), Math.round(u.throttle * 1000) / 1000,
          r2(rad2deg(tg.heading)), r2(tg.altitude), r2(tg.airspeed), idx]);
        nextSample += period;
      }
    }

    const dt = 1.0 / m.sim.physicsHz;
    const div = m.sim.controlDivider;
    const controlDt = dt * div;
    const maxSteps = Math.ceil(m.sim.maxTime / dt);
    const rk4 = m.sim.integrator === "RK4";
    const result = { complete: false, time: 0.0, waypointsReached: 0, minAltitude: s.z, maxBankDeg: 0.0 };
    let u = { throttle: 0.5, bankCmd: 0.0, gammaCmd: 0.0 };
    let targets = lastTargets;

    for (let i = 0; i < maxSteps; ++i) {
      const t = i * dt;
      if (i % div === 0) {
        targets = navUpdate(s);
        if (wpIndex >= wps.length) {
          result.time = t;
          result.complete = true;
          observe(t, s, u, targets, wpIndex);
          break;
        }
        u = {
          bankCmd: headingPid.update(wrapPi(targets.heading - s.heading), s.heading, controlDt),
          gammaCmd: altitudePid.update(targets.altitude - s.z, s.z, controlDt),
          throttle: airspeedPid.update(targets.airspeed - s.airspeed, s.airspeed, controlDt,
            useFF ? trimThrottle(targets.airspeed, s.gamma) : 0.0),
        };
        observe(t, s, u, targets, wpIndex);
      }
      s = step(P, wind, s, u, dt, rk4);
      result.minAltitude = Math.min(result.minAltitude, s.z);
      result.maxBankDeg = Math.max(result.maxBankDeg, Math.abs(rad2deg(s.bank)));
      result.time = t + dt;
    }
    result.waypointsReached = wpIndex;
    if (result.complete) events.push({ t: r2(result.time), kind: "complete", text: "Mission complete" });

    return {
      format: "lettuce/replay@1",
      name: m.name,
      engine: "browser",
      config: {
        physicsHz: m.sim.physicsHz, controlHz: 1.0 / controlDt, integrator: m.sim.integrator,
        wind: [wind[0], wind[1]], maxBankDeg: m.aircraft.maxBankDeg, maxGammaDeg: m.aircraft.maxGammaDeg,
      },
      result: {
        complete: result.complete, time: r2(result.time), waypointsReached: result.waypointsReached,
        minAltitude: r2(result.minAltitude), maxBankDeg: r2(result.maxBankDeg),
      },
      mission: m,
      waypoints: wps.map((w) => ({ e: w.e, n: w.n, alt: w.alt, speed: w.speed })),
      events,
      fields: ["t", "e", "n", "alt", "speed", "heading", "bank", "gamma", "throttle", "tgtHeading", "tgtAlt", "tgtSpeed", "wp"],
      frames,
    };
  }

  const api = { simulate, normalizeMission, windVector, wrapPi, DEFAULT_MISSION, clone };
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.Lettuce = api;
})(typeof window !== "undefined" ? window : globalThis);

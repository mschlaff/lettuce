#!/usr/bin/env node
// Checks that the browser engine (web/engine.js) flies a mission the same
// way as the C++ simulator.
//
// Usage:
//   ./build/uav_sim --mission m.json --replay cpp.json
//   node tools/parity.js m.json cpp.json
//
// Exits non-zero if positions differ by more than 0.5 m at any recorded
// frame, or if waypoint event times differ by more than one control step.

"use strict";
const fs = require("fs");
const path = require("path");
const { simulate } = require(path.join(__dirname, "..", "web", "engine.js"));

const [missionPath, cppPath] = process.argv.slice(2);
if (!missionPath || !cppPath) {
  console.error("usage: node tools/parity.js mission.json cpp_replay.json");
  process.exit(1);
}

const mission = JSON.parse(fs.readFileSync(missionPath, "utf8"));
const cpp = JSON.parse(fs.readFileSync(cppPath, "utf8"));
const js = simulate(mission);

const F = Object.fromEntries(cpp.fields.map((f, i) => [f, i]));
const n = Math.min(js.frames.length, cpp.frames.length);
let maxPos = 0, maxAlt = 0, maxSpeed = 0, worstT = 0;
for (let i = 0; i < n; i++) {
  const a = js.frames[i], b = cpp.frames[i];
  const dPos = Math.hypot(a[F.e] - b[F.e], a[F.n] - b[F.n]);
  if (dPos > maxPos) { maxPos = dPos; worstT = b[F.t]; }
  maxAlt = Math.max(maxAlt, Math.abs(a[F.alt] - b[F.alt]));
  maxSpeed = Math.max(maxSpeed, Math.abs(a[F.speed] - b[F.speed]));
}

const ev = (r) => r.events.filter((e) => e.kind === "waypoint").map((e) => e.t);
const ja = ev(js), ca = ev(cpp);
const controlDt = 1 / cpp.config.controlHz;
const eventDiff = ja.length === ca.length ? Math.max(0, ...ja.map((t, i) => Math.abs(t - ca[i]))) : Infinity;

const checks = [
  ["frame count", Math.abs(js.frames.length - cpp.frames.length) <= 1, `${js.frames.length} vs ${cpp.frames.length}`],
  ["mission outcome", js.result.complete === cpp.result.complete, `${js.result.complete} vs ${cpp.result.complete}`],
  ["waypoint events", eventDiff <= controlDt + 1e-6, `max diff ${eventDiff.toFixed(3)} s`],
  ["position", maxPos <= 0.5, `max diff ${maxPos.toFixed(4)} m (at t=${worstT}s)`],
  ["altitude", maxAlt <= 0.5, `max diff ${maxAlt.toFixed(4)} m`],
  ["airspeed", maxSpeed <= 0.1, `max diff ${maxSpeed.toFixed(4)} m/s`],
];

console.log(`Parity: ${mission.name || missionPath}`);
let ok = true;
for (const [name, pass, detail] of checks) {
  console.log(`  ${pass ? "PASS" : "FAIL"}  ${name.padEnd(16)} ${detail}`);
  ok = ok && pass;
}
process.exit(ok ? 0 : 1);

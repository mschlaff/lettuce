#!/usr/bin/env node
// Checks that the browser engine (web/engine.js) flies a mission the same
// way as the C++ simulator.
//
// Usage:
//   ./build/lettuce --mission m.json --replay cpp.json
//   node tools/parity.js m.json cpp.json
//
// Exits non-zero if true or estimated positions differ by more than 0.5 m
// at any recorded frame, if the event logs differ (text, order, or time by
// more than one control step), or if the outcome differs.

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
let maxPos = 0, maxAlt = 0, maxSpeed = 0, worstT = 0, maxEst = 0;
for (let i = 0; i < n; i++) {
  const a = js.frames[i], b = cpp.frames[i];
  const dPos = Math.hypot(a[F.e] - b[F.e], a[F.n] - b[F.n]);
  if (dPos > maxPos) { maxPos = dPos; worstT = b[F.t]; }
  maxAlt = Math.max(maxAlt, Math.abs(a[F.alt] - b[F.alt]));
  maxSpeed = Math.max(maxSpeed, Math.abs(a[F.speed] - b[F.speed]));
  if (F.estE !== undefined) maxEst = Math.max(maxEst, Math.hypot(a[F.estE] - b[F.estE], a[F.estN] - b[F.estN]));
}

const controlDt = 1 / cpp.config.controlHz;
const sameText = js.events.length === cpp.events.length && js.events.every((e, i) => e.text === cpp.events[i].text);
const eventDiff = sameText ? Math.max(0, ...js.events.map((e, i) => Math.abs(e.t - cpp.events[i].t))) : Infinity;

// Camera: same sightings and the same located positions.
function cameraCheck(js, cpp) {
  const a = (js.camera && js.camera.targets) || [], b = (cpp.camera && cpp.camera.targets) || [];
  let worst = 0, same = a.length === b.length;
  a.forEach((t, i) => {
    const u = b[i] || {};
    if (t.sightings !== u.sightings || (t.estE === undefined) !== (u.estE === undefined)) same = false;
    if (t.estE !== undefined && u.estE !== undefined) worst = Math.max(worst, Math.hypot(t.estE - u.estE, t.estN - u.estN));
  });
  return ["camera", same && worst <= 0.05, `${a.length} targets, ${a.reduce((s, t) => s + t.sightings, 0)} sightings, max diff ${worst.toFixed(3)} m`];
}
const checks = [
  ["frame count", Math.abs(js.frames.length - cpp.frames.length) <= 1, `${js.frames.length} vs ${cpp.frames.length}`],
  ["outcome", js.result.outcomeText === cpp.result.outcomeText, `${js.result.outcomeText} vs ${cpp.result.outcomeText}`],
  ["event log", eventDiff <= controlDt + 1e-6, sameText ? `${cpp.events.length} events, max time diff ${eventDiff.toFixed(3)} s` : "events differ"],
  ["position", maxPos <= 0.5, `max diff ${maxPos.toFixed(4)} m (at t=${worstT}s)`],
  ["altitude", maxAlt <= 0.5, `max diff ${maxAlt.toFixed(4)} m`],
  ["airspeed", maxSpeed <= 0.1, `max diff ${maxSpeed.toFixed(4)} m/s`],
  ["nav estimate", maxEst <= 0.5, `max diff ${maxEst.toFixed(4)} m`],
  cameraCheck(js, cpp),
];

console.log(`Parity: ${mission.name || missionPath}`);
let ok = true;
if (!sameText) {
  console.log("  C++ events:", cpp.events.map((e) => `${e.t} ${e.text}`).join(" | "));
  console.log("  JS events: ", js.events.map((e) => `${e.t} ${e.text}`).join(" | "));
}
for (const [name, pass, detail] of checks) {
  console.log(`  ${pass ? "PASS" : "FAIL"}  ${name.padEnd(16)} ${detail}`);
  ok = ok && pass;
}
process.exit(ok ? 0 : 1);

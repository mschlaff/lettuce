#!/usr/bin/env node
// Checks that the browser engine flies a team mission the same way as the
// C++ simulator: every aircraft's track, estimate and event log, plus the
// team result (targets, radio counts, separation).
//
// Usage:
//   ./build/lettuce --mission team.json --replay cpp.json
//   node tools/team_parity.js team.json cpp.json

"use strict";
const fs = require("fs");
const path = require("path");
const { simulate } = require(path.join(__dirname, "..", "web", "engine.js"));

const [missionPath, cppPath] = process.argv.slice(2);
if (!missionPath || !cppPath) {
  console.error("usage: node tools/team_parity.js mission.json cpp_replay.json");
  process.exit(1);
}
const mission = JSON.parse(fs.readFileSync(missionPath, "utf8"));
const cpp = JSON.parse(fs.readFileSync(cppPath, "utf8"));
const js = simulate(mission);
const F = Object.fromEntries(cpp.fields.map((f, i) => [f, i]));
const controlDt = 1 / cpp.config.controlHz;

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
const checks = [];
checks.push(cameraCheck(js, cpp));
const keys = ["visited", "duplicates", "messagesSent", "messagesDelivered", "reallocations", "separationLosses"];
checks.push(["team result", keys.every((k) => js.result[k] === cpp.result[k]) && js.result.outcomeText === cpp.result.outcomeText &&
  Math.abs(js.result.minSeparation - cpp.result.minSeparation) <= 0.5,
  keys.map((k) => `${k} ${js.result[k]}/${cpp.result[k]}`).join(", ")]);
checks.push(["targets", js.targets.every((t, i) => t.by === cpp.targets[i].by && Math.abs(t.visitedAt - cpp.targets[i].visitedAt) <= controlDt + 1e-6),
  js.targets.map((t) => t.by).join(",")]);

if (cpp.search) checks.push(["search", JSON.stringify(js.search) === JSON.stringify(cpp.search), cpp.result.outcomeText]);

cpp.vehicles.forEach((cv, v) => {
  const jv = js.vehicles[v];
  let maxPos = 0, maxEst = 0, flags = 0;
  const n = Math.min(jv.frames.length, cv.frames.length);
  for (let i = 0; i < n; i++) {
    const a = jv.frames[i], b = cv.frames[i];
    maxPos = Math.max(maxPos, Math.hypot(a[F.e] - b[F.e], a[F.n] - b[F.n], a[F.alt] - b[F.alt]));
    maxEst = Math.max(maxEst, Math.hypot(a[F.estE] - b[F.estE], a[F.estN] - b[F.estN]));
    if (a[F.target] !== b[F.target] || a[F.avoid] !== b[F.avoid] || a[F.heard] !== b[F.heard]) flags++;
  }
  const sameText = jv.events.length === cv.events.length && jv.events.every((e, i) => e.text === cv.events[i].text);
  const evDiff = sameText ? Math.max(0, ...jv.events.map((e, i) => Math.abs(e.t - cv.events[i].t))) : Infinity;
  const ok = Math.abs(jv.frames.length - cv.frames.length) <= 1 && maxPos <= 0.5 && maxEst <= 0.5 && flags === 0 &&
    evDiff <= controlDt + 1e-6 && jv.result.outcomeText === cv.result.outcomeText;
  checks.push([cv.name, ok, `pos ${maxPos.toFixed(4)} m, est ${maxEst.toFixed(4)} m, ${cv.events.length} events${sameText ? "" : " DIFFER"}, team-field mismatches ${flags}`]);
  if (!sameText) {
    console.log("  C++:", cv.events.map((e) => `${e.t} ${e.text}`).join(" | "));
    console.log("  JS: ", jv.events.map((e) => `${e.t} ${e.text}`).join(" | "));
  }
});

console.log(`Team parity: ${mission.name || missionPath}`);
let ok = true;
for (const [name, pass, detail] of checks) {
  console.log(`  ${pass ? "PASS" : "FAIL"}  ${name.padEnd(12)} ${detail}`);
  ok = ok && pass;
}
process.exit(ok ? 0 : 1);

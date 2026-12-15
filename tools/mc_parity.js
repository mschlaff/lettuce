#!/usr/bin/env node
// Checks that the browser engine reproduces a C++ Monte Carlo report:
// same dispersed missions, same outcomes, same metrics, same gates.
//
// Usage:
//   ./build/lettuce_mc --runs 300 --report mc.json
//   node tools/mc_parity.js mc.json [--runs N]     # compare the first N runs (default 40)

"use strict";
const fs = require("fs");
const path = require("path");
const L = require(path.join(__dirname, "..", "web", "engine.js"));

const args = process.argv.slice(2);
const file = args.find((a) => !a.startsWith("--"));
const ni = args.indexOf("--runs");
if (!file) { console.error("usage: node tools/mc_parity.js mc_report.json [--runs N]"); process.exit(1); }
const rep = JSON.parse(fs.readFileSync(file, "utf8"));
const n = Math.min(rep.rows.length, ni >= 0 ? +args[ni + 1] : 40);
const F = Object.fromEntries(rep.fields.map((k, i) => [k, i]));
const tol = { time: 0.05, rmsCrossTrack: 0.1, maxCrossTrack: 0.5, maxEstError: 0.1, navCoverage: 0.002 };

let bad = 0;
const jsRows = [];
for (let i = 0; i < n; i++) {
  const c = rep.rows[i];
  const j = L.mcRun(rep.baseMission, rep.dispersions, rep.seed, c[F.run]);
  jsRows.push(j);
  const diffs = [];
  for (const k of ["windSpeed", "windFromDeg", "gustSigma", "headingBiasDeg", "baroBias", "massFactor", "dragFactor", "thrustFactor", "fault", "faultStart", "faultDuration", "outcome", "waypointsReached"]) {
    if (k === "fault" ? c[F[k]] !== j[F[k]] : k === "outcome" ? c[F[k]] !== j[F[k]] : Math.abs(c[F[k]] - j[F[k]]) > 1e-9) diffs.push(`${k} ${c[F[k]]} vs ${j[F[k]]}`);
  }
  for (const [k, t] of Object.entries(tol)) if (Math.abs(c[F[k]] - j[F[k]]) > t) diffs.push(`${k} ${c[F[k]]} vs ${j[F[k]]}`);
  if (diffs.length) { bad++; console.log(`  FAIL run ${c[F.run]}: ${diffs.join("; ")}`); }
}
console.log(`Monte Carlo parity: ${n - bad} of ${n} runs match (seed ${rep.seed})`);
// The summary over the compared runs should agree too.
const sub = { rows: rep.rows.slice(0, n) };
const a = L.summarizeMonteCarlo(sub.rows, rep.baseMission.sensors ? rep.baseMission.sensors.enabled !== false : true);
const b = L.summarizeMonteCarlo(jsRows, rep.baseMission.sensors ? rep.baseMission.sensors.enabled !== false : true);
const gatesMatch = a.gates.every((g, i) => g.pass === b.gates[i].pass);
console.log(`  gates ${gatesMatch ? "agree" : "DISAGREE"} (${b.passed ? "pass" : "fail"})`);
process.exit(bad === 0 && gatesMatch ? 0 : 1);

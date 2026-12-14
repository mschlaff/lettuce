# uav-sil-sim

A **software-in-the-loop (SIL) simulator for a small fixed-wing UAV**, written in modern C++17 with no external dependencies.

**[▶ Live demo: watch a simulated mission in your browser](https://mschlaff.github.io/uav-sil-sim/)**

It flies a simulated aircraft through a waypoint mission using a cascaded PID autopilot, with the physics and the flight software running at separate rates, the same way real flight code does. The goal is a clean, testable foundation for experimenting with guidance, control, sensor modeling and multi-vehicle coordination.

![Survey box mission](docs/mission.png)

*A 1.5 km survey box: climbs to 120 m, then 150 m, speeds up to 35 m/s, and returns home, holding a 35° bank limit.*

## Browser console: plan, fly and replay

**[Open the live demo](https://mschlaff.github.io/uav-sil-sim/)** to try it with a calm and a crosswind run, or plan your own mission.

**Plan mission.** Click the map to drop waypoints, drag them (and the launch point) to move them, and set each leg's altitude and airspeed. You can also set the wind speed and direction, aircraft limits (bank, climb angle, stall guard, mass, thrust, response times), the autopilot PID gains, and the simulation settings (RK4 or Euler, physics rate, control rate, waypoint radius, time limit). Start from a preset: survey box, racetrack loiter, figure eight, long transit with altitude steps, or tight turns in strong wind. **Run simulation** flies the mission right in the page and opens the replay. **Reset everything** (click twice to confirm) clears your runs and comparisons and puts the planner back to the default mission.

**Replay.** A tactical map with the flown track, planned route and waypoints, live telemetry, a mission event log, and a timeline you drag to scrub through the flight. The timeline can show altitude, airspeed or bank against their targets and limits. Playback runs from 1× to 20×, with follow mode, pan and zoom. **Compare with another run** overlays a second flight, so you can see what a gain change or a stronger wind does. **Edit in planner** loads any run's mission back into the planner.

![Replay console](docs/replay-console.png)

![Mission planner](docs/planner.png)

The browser runs `web/engine.js`, a line-for-line port of the C++ flight code. `tools/parity.js` checks that both produce the same flight (CI runs it on every push), and the planner's **Copy mission JSON** gives a file the C++ simulator flies identically:

```bash
./build/uav_sim --mission mission.json --replay run.json
```

```bash
./build/uav_sim --replay calm.json
./build/uav_sim --wind 6 -3 --replay wind.json
python3 tools/build_viewer.py docs/index.html calm.json wind.json
open docs/index.html          # or double-click it; no server needed
```

The bundled `docs/index.html` is a single self-contained file, so it can also be served with **GitHub Pages** (Settings → Pages → deploy from `main`, folder `/docs`). You can also open `web/viewer.html` and drop any replay file onto it.

## Features

- **3-DOF point-mass dynamics** for a ~12 kg tube-launched-class UAV: thrust/drag, coordinated bank-to-turn, and first-order bank and flight-path response
- **Selectable integrators:** classic RK4 (default) and forward Euler, with a test showing RK4's lower drift
- **Cascaded autopilot:** heading → bank, altitude → flight path angle, airspeed → throttle
- **Model-based throttle feed-forward:** the autopilot adds the throttle that drag and the climb angle call for, so airspeed holds through climbs (worst climb sag went from 4.4 m/s to under 0.1 m/s) and the PID only trims what the model misses. It can be switched off per mission to compare.
- **PID controller** with output limits, conditional-integration anti-windup and derivative-on-measurement
- **Waypoint navigator** with acceptance radius and per-leg airspeed
- **Multi-rate loop:** 100 Hz physics, 50 Hz control; deterministic across runs
- **Constant wind** in any direction
- **Attitude quaternion** (ENU world, FLU body) for visualization and future camera/target frame transforms
- **CSV telemetry** plus a plotting script
- **JSON replay recording** through a frame observer (10 Hz frames, exact waypoint event times) and a **browser replay console**
- **Mission files** (waypoints, wind, aircraft, gains, rates) and a **browser mission planner** that runs the same flight code
- **Self-contained unit tests:** 14 tests, clean under AddressSanitizer and UndefinedBehaviorSanitizer

## Build and run

Requires CMake 3.16+ and a C++17 compiler (GCC or Clang) on Linux or macOS.

```bash
cmake -S . -B build
cmake --build build -j
./build/uavsim_tests               # run the tests
./build/uav_sim --csv run.csv      # fly the demo mission and log telemetry
python3 tools/plot_run.py run.csv  # plot it (needs matplotlib)
```

Options:

```bash
./build/uav_sim --wind 6 -3        # 6 m/s East, 3 m/s South wind
./build/uav_sim --euler            # use Euler integration instead of RK4
./build/uav_sim --mission m.json   # fly a mission file (waypoints, wind, aircraft, gains, rates)
./build/uav_sim --dump-mission     # print the demo mission as a starting point
```

Mission files use the `uav-sil-sim/mission@1` JSON format. Every field is optional except the waypoints, and bad values are rejected with a clear message (for example `maxBankDeg must be 0-80`). Wind is given as a speed and the compass direction it blows from, like a weather report.

Sanitizer build:

```bash
cmake -S . -B build-asan -DCMAKE_BUILD_TYPE=Debug -DUAVSIM_SANITIZE=ON
cmake --build build-asan -j && ./build-asan/uavsim_tests
```

## Architecture

```
 Navigator ──targets──▶ Autopilot ──inputs──▶ Aircraft model ──state──┐
 (waypoints)          (3 PID loops)          (RK4 / Euler)            │
     ▲                       ▲                                        │
     └───────────────────────┴────────────── state feedback ◀────────┘
                     Simulation loop: physics 100 Hz, control 50 Hz
```

| File | Responsibility |
| --- | --- |
| `include/uavsim/math.hpp` | `Vec3`, `Quat`, angle wrapping, units |
| `include/uavsim/pid.hpp`, `src/pid.cpp` | PID with anti-windup |
| `include/uavsim/aircraft.hpp`, `src/aircraft.cpp` | Dynamics model, integrators, attitude |
| `include/uavsim/autopilot.hpp`, `src/autopilot.cpp` | Heading, altitude and airspeed loops |
| `include/uavsim/navigator.hpp`, `src/navigator.cpp` | Waypoint sequencing |
| `include/uavsim/sim.hpp`, `src/sim.cpp` | Fixed-timestep, multi-rate simulation loop, logging, frame observer |
| `include/uavsim/replay.hpp`, `src/replay.cpp` | JSON replay recorder |
| `include/uavsim/mission.hpp`, `src/mission.cpp` | Mission files: parse, validate, build a simulation |
| `include/uavsim/json.hpp`, `src/json.cpp` | Small dependency-free JSON parser |
| `web/viewer.html` | Browser console: mission planner and replay (vanilla JS + canvas, no build step) |
| `web/engine.js` | JavaScript port of the flight code, so missions run in the browser |
| `tools/build_viewer.py` | Bundles the engine and replays into one self-contained page |
| `tools/parity.js` | Checks the C++ and JavaScript engines fly identically |
| `tests/test_main.cpp` | Unit and closed-loop tests |

### Model

```
V'     = (throttle·Tmax − Cd·V²) / m − g·sin(γ)
ψ'     = g·tan(φ) / V                 (coordinated turn)
φ'     = (φ_cmd − φ) / τφ
γ'     = (γ_cmd − γ) / τγ
pos'   = V·[cos γ sin ψ,  cos γ cos ψ,  sin γ] + wind      (ENU)
```

Throttle command, where the first term is the feed-forward and the PID trims the rest:

```
throttle = clamp( (Cd·V_target² + m·g·sin γ) / Tmax  +  PID(V_target − V),  0, 1 )
```

The feed-forward sits inside the PID's output limits, so conditional-integration anti-windup sees the total command. The demo includes a run with it switched off, so you can compare them on the console's airspeed timeline.

Frames: world is local ENU (x East, y North, z Up). Heading ψ is a compass heading (clockwise from North). Body frame is FLU (x forward, y left, z up).

## Design decisions

- **Point-mass model first.** A 3-DOF model with first-order attitude response captures the guidance-and-control behavior that matters for mission-level testing, and it's fast and easy to verify. A full 6-DOF rigid-body model with aerodynamic coefficients is on the roadmap.
- **Fixed timestep, separate rates.** Deterministic runs make tests reproducible and mirror how flight software is scheduled.
- **Derivative on measurement and conditional integration** keep the PID well-behaved when targets jump at each waypoint.
- **Feed-forward for the physics we know, feedback for what we don't.** The airspeed loop used to rely on its integrator to discover the extra thrust a climb needs, so speed sagged by 4 m/s before it caught up. Computing that thrust from the model removes the sag without raising gains, which would have cost stability margin.
- **One flight model, two runtimes.** The browser engine mirrors the C++ step for step, and a parity test fails the build if they ever disagree, so what you plan in the browser is exactly what the C++ flies.
- **No dependencies** keeps it easy to build anywhere, including embedded-style toolchains.

## Roadmap

- [ ] **Cross-track guidance (L1 or vector field)** so the aircraft holds the straight line between waypoints instead of pointing directly at the next one (visible as drift after each turn)
- [ ] **Sensor models:** GPS, IMU and barometer with noise, bias and dropouts, plus a complementary/Kalman filter
- [ ] **Camera target localization:** project an image pixel to a ground point using the attitude quaternion
- [ ] **Multi-vehicle coordination:** N aircraft, task allocation, deconfliction, UDP messaging with packet loss
- [ ] **Full 6-DOF rigid-body dynamics** with aerodynamic coefficients
- [x] **Browser replay console** with map, telemetry and timeline scrubbing
- [x] **Mission files and an in-browser mission planner**, with C++/JS parity checked in CI
- [x] **Throttle feed-forward** to remove the airspeed dip during climbs
- [ ] **Live streaming** from the simulator to the console over WebSocket, and a 3D view

## License

MIT

# Lettuce

A **software-in-the-loop (SIL) simulator for a small fixed-wing UAV**, written in modern C++17 with no external dependencies.

**[▶ Live demo: plan, fly and replay missions in your browser](https://mschlaff.github.io/lettuce/)**

The flight software never sees the true state. It flies on noisy, biased sensors through a navigation EKF, follows the planned path with cross-track guidance, and handles failures with a failsafe state machine. Physics and flight software run at separate rates, the way real flight code does, and every run is deterministic.

![Replay console: GPS lost, dead reckoning home](docs/replay-console.png)

*GPS fails at 1:00 in a 7 m/s wind. The aircraft holds position, then returns home on dead reckoning. The dashed line is where the flight software thinks it is. The ellipse is its 95% uncertainty, and the timeline shows the real error staying inside that bound.*

## Results

| Scenario | Result |
| --- | --- |
| Crosswind 6.7 m/s, pointing straight at each waypoint | 103 m RMS off the planned route, 228 m worst |
| Same wind, **vector-field path following with turn anticipation** | **16 m RMS, 88 m worst** |
| **EKF** on noisy GPS, compass, airspeed and baro | position within 2.6 m of the truth |
| EKF on a circle with unknown biases | learns a 3° compass bias as 2.98°, a 4 m baro bias as 3.9 m, the wind within 0.2 m/s |
| **GPS lost for good** at 1:00, 7 m/s wind | holds, then flies home on dead reckoning; arrives 27 m off, inside its own ±199 m bound |
| **Lost link** at 1:20 | returns to launch after the 10 s timeout |
| **Engine failure** at 1:40 | glides home at best-glide speed and lands 225 m from launch |

The browser and C++ engines produce identical flights for all of these, to 0.0000 m, including the sensor noise.

## Browser console: plan, fly and replay

**[Open the live demo](https://mschlaff.github.io/lettuce/)** to replay the scenarios above or plan your own.

**Plan mission.** Click the map to drop waypoints, drag them (and the launch point) to move them, and set each leg's altitude and airspeed. You can also set:

- **Wind and gusts**
- **Faults** to inject: GPS loss, lost link or engine failure, each with a start time and duration
- **Failsafe timeouts**
- **Sensor noise and biases**, the random seed, or perfect sensors
- **Guidance:** path following on or off, hold radius
- **Aircraft limits, autopilot gains and simulation rates**

Presets cover a survey box, racetrack, figure eight, gusty crosswind, GPS dropout, GPS lost for good, lost link and engine failure. **Run simulation** flies the mission in the page and opens the replay. **Reset everything** (click twice) clears your runs.

**Replay.** The tactical map shows:

- the true track
- the flight software's estimated track and its 95% uncertainty ellipse
- pins where failsafes fired

The side panels show telemetry, the flight mode (Mission, Hold, Return to launch, Glide), GPS/link/engine health, navigation error and the estimated wind against the actual wind. The timeline plots altitude, airspeed, bank or navigation error, with fault periods shaded and flight modes marked. **Compare with another run** overlays a second flight. **Edit in planner** reopens any run's mission.

![Path following vs direct-to-waypoint in a crosswind](docs/path-following.png)

*Same crosswind, same aircraft: path following (green) holds the box, while pointing straight at each waypoint (purple) gets blown off the line.*

![Mission planner with faults](docs/planner.png)

The planner's **Copy mission JSON** gives a file the C++ simulator flies identically:

```bash
./build/lettuce --mission mission.json --replay run.json
```

## Flight software

### Guidance

- **Vector-field line following** (Beard & McLain, *Small Unmanned Aircraft*, ch. 10). The commanded course points along the leg and bends toward the line by up to 60°, the farther off it the aircraft is. The autopilot steers **course over the ground**, not heading, so a crosswind can't push the aircraft off the line.
- **Turn anticipation.** The turn onto the next leg starts `R·tan(Δχ/2)` before the waypoint, where `R` is the turn radius at the current ground speed. The aircraft rolls straight onto the next line instead of overshooting the corner by a full turn radius.
- **Half-plane waypoint switching** as well as an acceptance radius, so a near miss never turns into circling back.
- **Orbit following** for holding and loitering.

### Navigation: sensors and a 7-state EKF

| Sensor | Model |
| --- | --- |
| GPS | position and velocity, 5 Hz, white noise; can drop out |
| Compass/AHRS heading | constant 3° bias + noise, 50 Hz |
| Airspeed | noise, 50 Hz |
| Barometer | constant 4 m bias + noise, 10 Hz |
| Attitude | bank and flight path angle + noise, 50 Hz |

The filter estimates `[east, north, altitude, wind E, wind N, heading bias, baro bias]`:

- **Prediction:** it uses the airspeed, heading and flight-path-angle readings.
- **Measurement updates:** these fuse GPS position, GPS velocity and baro one scalar at a time, so there's no matrix inverse.
- **Why turns matter:** wind and heading bias both shift the predicted ground velocity, so on a straight line they trade off, and turns are what make them separately observable.
- **GPS loss:** the filter dead-reckons, and its uncertainty grows honestly.

Noise comes from a seeded `mulberry32` generator that JavaScript reproduces bit for bit. Noise is drawn in a fixed order even while a fault hides a reading, so the same seed gives the same noise with or without faults.

### Failsafes and faults

```
MISSION ──GPS lost > 3 s──▶ HOLD (orbit the estimated position)
HOLD    ──GPS back────────▶ MISSION (direct to the current waypoint)
MISSION/HOLD ──GPS lost > 30 s, or link lost > 10 s──▶ RTL (latched)
any     ──engine failure──▶ GLIDE (best-glide speed toward home, then orbit it)
```

**Faults:** GPS loss, lost command link and engine failure, each scheduled with a start time and a duration.

**Gusts:** a first-order Gauss–Markov model, which is a simplified Dryden model.

**Outcomes:**

- mission complete
- returned to launch
- glided home
- forced landing
- terrain contact
- time limit

Every transition goes into an event log with its exact time.

### Control

- **Cascaded autopilot:** course or heading → bank, altitude → flight path angle, airspeed → throttle.
- **Model-based throttle feed-forward:** the autopilot adds the throttle that drag and the climb angle call for, so airspeed holds through climbs. In the opening climb, the airspeed sag went from 4.4 m/s to under 0.1 m/s.
- **Glide mode:** with the engine out, throttle goes to zero and pitch holds the glide speed, starting from the equilibrium glide angle `asin(−Cd·V²/(m·g))`.
- **PID controller:** output limits, conditional-integration anti-windup, derivative on measurement.

### Model

```
V'     = (throttle·Tmax − Cd·V²) / m − g·sin(γ)        (thrust is 0 with the engine out)
ψ'     = g·tan(φ) / V                                 (coordinated turn)
φ'     = (φ_cmd − φ) / τφ
γ'     = (γ_cmd − γ) / τγ
pos'   = V·[cos γ sin ψ,  cos γ cos ψ,  sin γ] + wind + gusts      (ENU)
```

- **Integrators:** RK4 (default) or Euler.
- **Frames:** world is local ENU, heading is a compass heading, and the body frame is FLU.
- **Attitude:** available as a quaternion.

## Build and run

Requires CMake 3.16+ and a C++17 compiler (GCC or Clang) on Linux or macOS.

```bash
cmake -S . -B build
cmake --build build -j
./build/lettuce_tests               # 34 tests
./build/lettuce --csv run.csv       # fly the demo mission and log telemetry
python3 tools/plot_run.py run.csv   # plot it, with the EKF estimate (needs matplotlib)
```

Quick experiments from the command line:

```bash
./build/lettuce --wind 6 -3                     # 6 m/s East, 3 m/s South wind
./build/lettuce --gusts 2 --seed 7              # gusts, different noise
./build/lettuce --fault gpsLoss 60 20           # GPS out from 60 s for 20 s
./build/lettuce --fault engineOut 100 0         # engine fails at 100 s (0 = for good)
./build/lettuce --direct --no-sensors           # old behaviour: point at waypoints, perfect sensors
./build/lettuce --mission m.json --replay r.json
./build/lettuce --dump-mission                  # print the mission as a starting point
```

Every run prints its outcome, how far off the route it flew (RMS and worst) and the worst navigation error.

To bundle replays into the console page:

```bash
python3 tools/build_viewer.py docs/index.html calm.json wind.json
```

### Mission files

Mission files use the `lettuce/mission@1` JSON format. Every section is optional except the waypoints, and bad values are rejected with a clear message (for example `gpsRtlAfter must be longer than gpsHoldAfter`):

```json
{
  "format": "lettuce/mission@1",
  "name": "GPS dropout in a crosswind",
  "wind": {"speed": 7, "fromDeg": 250},
  "environment": {"gustSigma": 1.5, "gustTau": 3},
  "sensors": {"enabled": true, "seed": 1, "gpsHz": 5, "headingBiasDeg": 3},
  "guidance": {"pathFollowing": true, "loiterRadius": 200},
  "failsafe": {"gpsHoldAfter": 3, "gpsRtlAfter": 30, "linkRtlAfter": 10},
  "faults": [{"type": "gpsLoss", "start": 60, "duration": 20}],
  "waypoints": [{"e": 0, "n": 1500, "alt": 120, "speed": 30}, {"e": 1500, "n": 1500, "alt": 150}]
}
```

Wind is given as a speed and the compass direction it blows from, like a weather report.

### Testing

- **34 unit and closed-loop tests**, clean under AddressSanitizer and UndefinedBehaviorSanitizer (`-DLETTUCE_SANITIZE=ON`). They cover:
  - guidance geometry
  - path following against direct-to-waypoint
  - EKF accuracy and bias learning
  - errors staying within the filter's claimed uncertainty
  - dead reckoning through GPS loss
  - every failsafe
  - mission file round trips
  - the random generator against JavaScript reference values
- **`tools/parity_suite.sh`** flies 15 scenarios in both engines and fails if the true or estimated position, the event log or the outcome differ.
- **CI** runs both on every push.

## Architecture

```
 Aircraft model ──truth──▶ Sensors ──readings──▶ EKF ──nav state──▶ Navigator ──targets──▶ Autopilot ──┐
 (RK4, wind, gusts,        (noise, bias,         (7 states)         (guidance,              (3 PID      │
  engine failure)           rates, dropouts)                         failsafes)              loops)     │
       ▲                                                                                     inputs     │
       └────────────────────────────────────────────────────────────────────────────────────────────────┘
                              Simulation loop: physics 100 Hz, flight software 50 Hz
```

| File | Responsibility |
| --- | --- |
| `include/lettuce/aircraft.hpp`, `src/aircraft.cpp` | Dynamics model, integrators, attitude |
| `include/lettuce/sensors.hpp`, `src/sensors.cpp` | Sensor models |
| `include/lettuce/ekf.hpp`, `src/ekf.cpp` | 7-state navigation EKF |
| `include/lettuce/nav_state.hpp` | What the flight software believes (estimate, or truth with sensors off) |
| `include/lettuce/navigator.hpp`, `src/navigator.cpp` | Guidance and the mission/failsafe state machine |
| `include/lettuce/autopilot.hpp`, `src/autopilot.cpp` | Course, altitude and airspeed loops; glide mode |
| `include/lettuce/pid.hpp`, `src/pid.cpp` | PID with anti-windup and feed-forward |
| `include/lettuce/sim.hpp`, `src/sim.cpp` | Multi-rate loop, faults, gusts, outcomes, events |
| `include/lettuce/rng.hpp` | Seeded generator shared bit for bit with JavaScript |
| `include/lettuce/mission.hpp`, `src/mission.cpp` | Mission files: parse, validate, build a simulation |
| `include/lettuce/replay.hpp`, `src/replay.cpp` | JSON replay recorder |
| `include/lettuce/json.hpp`, `src/json.cpp` | Small dependency-free JSON parser |
| `include/lettuce/math.hpp` | `Vec3`, `Quat`, angle wrapping, units |
| `web/engine.js` | JavaScript port of all of the above |
| `web/viewer.html` | Browser console: planner and replay (vanilla JS + canvas) |
| `tools/parity.js`, `tools/parity_suite.sh` | C++ vs JavaScript parity checks |
| `tools/build_viewer.py`, `tools/plot_run.py` | Bundle replays into a page; plot a CSV log |

## Design decisions

- **The flight software only sees `NavState`.** The navigator and autopilot can't read the truth. Turning sensors off swaps in a perfect estimate, which keeps comparisons honest.
- **Fuse before predicting forward.** An early version predicted ahead one step and then fused GPS samples taken at the current time. That put the estimate 0.6 m ahead along the track, and the filter's own uncertainty didn't account for it. Now each step predicts from the previous step's readings up to the present, then fuses. The test suite checks that errors stay within the claimed uncertainty.
- **Scalar sequential updates.** Fusing one measurement at a time keeps the EKF free of matrix inverses and easy to mirror exactly in JavaScript.
- **Course control, not heading control,** for path following. Holding a heading in a crosswind still drifts off the line, while holding a course over the ground doesn't.
- **RTL is latched.** Once a lost-link or long GPS-loss return starts, the aircraft keeps going home even if the link or GPS comes back, like a real procedure an operator has to re-task.
- **Feed-forward for the physics we know, feedback for what we don't.** This applies to both the throttle and the glide angle.
- **Point-mass model first.** A 3-DOF model with first-order attitude response captures the guidance and control behavior that matters at mission level, and it's fast and easy to verify.
- **One flight model, two runtimes.** The browser engine mirrors the C++ step for step, including the order of random draws, and CI fails if they ever disagree.
- **No dependencies,** so it builds anywhere, including embedded-style toolchains.

## Roadmap

- [x] Browser console with mission planner, replay, run comparison
- [x] Throttle feed-forward
- [x] Cross-track guidance with turn anticipation
- [x] Sensor models and a navigation EKF
- [x] Fault injection, failsafe state machine and gusts
- [ ] **Monte Carlo testing:** hundreds of runs with random wind, noise and faults; success rate and worst-case drift as CI gates
- [ ] **Camera target localization:** project an image pixel to a ground point using the attitude quaternion
- [ ] **Multi-vehicle coordination:** N aircraft, task allocation, deconfliction, messaging with packet loss
- [ ] **MAVLink interface** so a ground station like QGroundControl can fly the simulator
- [ ] **Full 6-DOF rigid-body dynamics** with aerodynamic coefficients

## License

MIT

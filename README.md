# Lettuce

A **software-in-the-loop (SIL) simulator for a small fixed-wing UAV**, written in modern C++17 with no external dependencies.

**[▶ Live demo: plan, fly and replay missions in your browser](https://mschlaff.github.io/lettuce/)**

Missions sit on a real OpenStreetMap map, so waypoints are real places at real distances. The flight software never sees the true state. It flies on noisy, biased sensors through a navigation EKF, follows the planned path with cross-track guidance, and handles failures with a failsafe state machine. Physics and flight software run at separate rates, the way real flight code does, and every run is deterministic.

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

**[Open the live demo](https://mschlaff.github.io/lettuce/)**. The console has two modes, switched in the top-left:

- **Replay** plays back a recorded flight: a map, live readouts and a timeline you can scrub. The demo page includes seven flights, one for each scenario in the table above.
- **Plan mission** lets you build your own: click waypoints onto the map or type in their positions, set wind, gusts and failures, and press **Run simulation**. The flight runs in your browser in well under a second and opens in Replay.

New to it? **[Reading the console](#reading-the-console)** walks through every part of the screen.

### Real-world maps

Every mission can have an **origin**: the latitude and longitude of its 0, 0 point. With one, the console draws an [OpenStreetMap](https://www.openstreetmap.org) map underneath, and every distance is a real distance on the ground. The demo missions fly over Rogers Dry Lake, the flat lakebed at the Edwards flight test area in California.

- **Put a mission somewhere:** in Plan mission, search for a place under **Location** and pick a result. The whole mission moves there, keeping its shape. You can also pan the map to a spot and press **Move mission to map center**.
- **Waypoints by coordinates:** in the add-waypoint box, switch **Enter the position as** to **Latitude and longitude**.
- **Read coordinates:** hover anywhere on the map to see its latitude and longitude in the bottom-left corner.
- **Background:** choose **Dark map**, **Street map** or **No map** in the map's top-right corner.

The flight physics still works in meters east and north of the origin. The conversion uses a local flat-earth (tangent plane) approximation, which is accurate to well under a meter across a mission a few kilometers wide.

Tiles come from `tile.openstreetmap.org` under the [OSM tile usage policy](https://operations.osmfoundation.org/policies/tiles/). Only the tiles you're looking at are loaded, nothing is prefetched, and the map carries the required attribution. Place search uses [Nominatim](https://operations.osmfoundation.org/policies/nominatim/), with one request per search and no search-as-you-type. To use a different tile provider, change `TILE_URL` in `web/viewer.html`. If tiles can't load (offline, or a page that blocks outside images), the console says so and falls back to a plain grid; nothing else changes.

![Path following vs direct-to-waypoint in a crosswind](docs/path-following.png)

*Same crosswind, same aircraft: path following (green) holds the box, while pointing straight at each waypoint (purple) gets blown off the line.*

The planner's **Copy mission JSON** gives a file the C++ simulator flies identically:

```bash
./build/lettuce --mission mission.json --replay run.json
```

## Reading the console

### Replay mode

![Replay mode, annotated](docs/guide-replay.png)

*These screenshots were taken with the background map off. On the live demo, the tracks are drawn over an OpenStreetMap map.*

*This flight lost GPS at 1:00. It is now flying home on dead reckoning, with a calm-weather run overlaid in purple for comparison.*

1. **Run picker.** Each run is one recorded flight. Flights you run in the planner are added to this list.
2. **Outcome:**
   - green: the mission was completed
   - amber: the aircraft returned home or glided home after a failure
   - red: a forced landing away from home, a crash, or the time limit
3. **Map key.** What each line on the map means.
4. **Compare with another run.** Overlays a second flight in purple on the map, the timeline and the run summary, where its numbers show in purple under the main run's.
5. **Mission plan.** The waypoints, each with the altitude and speed the aircraft should fly toward it. Reached waypoints are struck through, and the current target is amber. **Edit in planner** opens this flight's mission in Plan mode.
6. **Events.** Everything that happened, with the time. Click one to jump there.
   - red: a failure started
   - amber: the flight software reacted (a failsafe)
   - green: something recovered
7. **The aircraft and its true track** (green). The arrow is the aircraft, and the trail behind it is brighter for the last minute. The thin dotted line ahead shows where it will be in 10 seconds at its current speed. When a failsafe is in control, the label says so, for example `UAV-1 (RTL)`.
8. **Where the flight software thinks it is** (cyan). The dashed line is the estimated track, and the ring is the 95% uncertainty region: the filter is 95% sure the aircraft is inside it.
   - With GPS, the ring is a few meters across and is drawn at a minimum size so you can see it.
   - Without GPS, it grows, as it does here.
   - When the dashed line drifts away from the green one, the estimate is wrong by that much.
9. **Pins** mark where a failsafe fired (amber), where something recovered (green), and where the flight ended.
10. **Waypoints.** Each is a diamond with its target altitude. The current target is amber, and passed ones are hollow. The pale dashed line joining them is the planned route.
11. **The comparison run** (purple), when one is selected in (4).
12. **Flight mode and health:**
    - **Mode:** **Mission** (flying the plan), **Hold** (circling in place), **Return to launch** or **Glide** (engine out)
    - **Health chips:** GPS, Link and Engine, each turning red when that system is down
13. **Telemetry.** The aircraft's actual altitude, airspeed, heading and flight path angle (climb or descent). The amber line under each is what the autopilot is asking for. The bank bar has amber ticks at the bank limit, and the throttle bar shows engine power.
14. **Navigation:**
    - **Next waypoint:** or, in a failsafe, what the failsafe is doing
    - **Distance to go:** to that waypoint, or to home in a failsafe
    - **Off planned route:** how far the aircraft is from the pale dashed line right now
    - **Position error:** how far the estimate (8) is from the truth (7), with the filter's own 95% bound under it
    - **Wind:** the actual wind, with the filter's estimate of it underneath
15. **Run summary:**
    - **Off route, average and worst:** how closely the aircraft followed the plan
    - **Position error, worst:** how wrong the estimate ever got
    - **Faults:** which failures were injected
    - **Setup and more numbers:** opens the full settings
16. **Playback.** Play/pause (or the space bar), restart, the clock, and speed (1×, 5×, 20×).
17. **Timeline channel.** Choose what the chart plots: altitude, airspeed, bank angle or navigation error.
18. **Timeline.** Drag it, or use the arrow keys (Shift for 10 s steps), to move through the flight.
    - **Lines:** the green line is the chosen value, and the dashed amber line is its target, or the bank limit.
    - **Nav error channel:** the cyan dashed line and shading show the filter's 95% bound, and a healthy filter keeps the green error line under it.
    - **Shaded bands:** periods when GPS (red), the link (amber) or the engine (red) was down.
    - **Colored strip along the top:** when a failsafe was in control, in amber for Hold, cyan for Return to launch and red for Glide.
    - **Ticks along the bottom:** waypoints being reached.
19. **Background map.** Dark map, street map or none. The map appears when the flight has a real-world origin, with the OpenStreetMap credit in the bottom-right corner. Hover over the map to read the latitude and longitude under the cursor.

### Plan mission mode

![Plan mission mode, annotated](docs/guide-plan.png)

1. **Presets.** Ready-made missions: shapes (survey box, racetrack, figure eight), weather (gusty crosswind) and failures (GPS dropout, GPS lost for good, lost link, engine failure).
2. **Location.** Where on Earth the mission flies.
   - **Search:** type a place and press **Find**, then pick a result; the whole mission moves there.
   - **Move mission to map center:** pan the map to a spot first, then press this.
   - **Exact origin:** set the latitude and longitude of the mission's 0, 0 point, or take the mission off the map.
3. **Waypoints.** Each row sets the altitude and airspeed for the leg flown *toward* that waypoint. ↑ ↓ reorder and ✕ deletes. **Return home** adds a final waypoint at the launch point.
   - **Add a waypoint by position:** use the box under the list. Enter meters east and north of the origin, or switch to **Latitude and longitude**. Add altitude and speed, then press **Add** or Enter.
   - **Prefilled values:** the box suggests a point 600 m past the last waypoint, along the same direction.
   - **Insert in the middle:** click a waypoint's label (WP2, say) to select it, and the button becomes **Insert after WP2**. Click the label again to deselect, so new waypoints go back to the end.
4. **Map.** Click to add a waypoint at the end of the route, and drag waypoints or the green launch arrow to move them. The faint dotted circle around each waypoint is the acceptance radius: arriving inside it counts as reaching the waypoint.
5. **Launch point.** The green arrow is where the flight starts and the direction it faces. Drag it to move it, or open **Launch point** under the waypoint list to set its position, altitude, heading and speed.
6. **Wind and gusts.** The dial sets the direction the wind blows **from** (like a weather report), and the slider sets its speed. **Gusts** adds random gusts of that typical strength, and **Gust length** sets how long each gust lasts.
7. **Faults.** Add failures to test the failsafes: pick the type, when it starts, and how long it lasts (0 means for the rest of the flight).
8. **More settings.** Click any of these to open it. The right side shows the current setting.
   - **Failsafes:**
     - How long to wait without GPS before circling
     - How long before going home
     - How long without the link before going home
     - The return altitude
     - The engine-out glide speed
   - **Sensors:** noise and bias for each sensor and the random seed. Turn this off to fly on perfect knowledge of the true state.
   - **Guidance:** path following on or off, and the radius of the holding circle.
   - **Aircraft:** bank and climb limits, mass, thrust, drag and response times.
   - **Autopilot gains:** the PID gains and throttle feed-forward.
   - **Simulation:** integrator, physics and control rates, acceptance radius and time limit.
   - **Mission file:** copy, download or import the mission as JSON.
9. **Plan check:**
   - **Route length** and a **rough flight time**, which ignores wind and turns
   - **Minimum turn radius:** at the start speed and bank limit. Waypoints closer together than this force wide turns.
10. **Reset everything.** Removes your runs and comparisons and restores the default mission. Click twice to confirm.
11. **Run simulation.** Flies the mission and switches to Replay. If you flew the same mission before, the previous run is overlaid for comparison.
12. **Background map.** Dark map, street map or none; hover to read coordinates.

### Colors

| Color | Means |
| --- | --- |
| Green | The aircraft: its true position, track and readings |
| Cyan | The flight software's estimate and its uncertainty; Return to launch mode |
| Pale dashed | The planned route and waypoints |
| Amber | Targets the autopilot is chasing, the current waypoint, limits, and failsafe actions |
| Red | Failures: no GPS, engine out; forced landings |
| Purple | The comparison run |

### Glossary

**Origin.** The real-world latitude and longitude of a mission's 0, 0 point. Positions inside the simulator are meters east and north of it, the way flight software usually works in a local frame.

**Truth vs estimate.** The simulator knows exactly where the aircraft is (the truth). The flight software doesn't: it only has noisy sensors, and has to estimate its position. Everything it decides is based on the estimate.

**EKF (extended Kalman filter).** The estimator. It predicts where the aircraft should be from its airspeed and heading, then corrects that guess whenever GPS and barometer readings arrive. It also works out the wind and the hidden errors (biases) in the compass and barometer.

**95% bound / uncertainty ring.** How sure the EKF is. If it's working properly, the true position is inside the ring about 95% of the time.

**Position error.** The distance between the estimate and the truth.

**Dead reckoning.** Navigating without GPS, from airspeed, heading and the last wind estimate. Errors build up over time, which is why the ring grows.

**Bias.** A sensor error that stays constant. In this simulator the compass reads 3° off and the barometer reads 4 m high, and the EKF has to discover both.

**Waypoint, leg.** A waypoint is a point to fly to. A leg is the straight line between two waypoints.

**Path following / off planned route.** With path following on, the aircraft steers to stay on each leg's line instead of just pointing at the next waypoint, which matters in wind. "Off route" measures how far it strayed from those lines. "Average" is an RMS (root-mean-square) average.

**Turn anticipation.** The aircraft starts turning before it reaches a waypoint, so it rolls onto the next leg instead of overshooting the corner.

**Heading vs course.** Heading is where the nose points. Course is the direction the aircraft actually moves over the ground. They differ in a crosswind.

**Bank angle.** How far the wings are tilted. Fixed-wing aircraft turn by banking.

**Flight path angle.** The climb (positive) or descent (negative) angle.

**Throttle feed-forward.** The autopilot works out how much extra power a climb needs and applies it up front, instead of waiting for the airspeed to drop.

**Failsafe.** An automatic reaction to a failure:
- **Hold:** circle in place, for a short GPS loss.
- **Return to launch (RTL):** fly home, for a lost command link or a long GPS loss. Once started, it doesn't stop until the aircraft is home.
- **Glide:** engine failure. The aircraft flies home without power at its best glide speed.

**Lost link.** The aircraft stops hearing from the ground station.

**Gusts.** Random changes in the wind on top of the steady wind.

**Seed.** The starting number for the random sensor noise. The same seed always gives the same flight, and a different seed gives a different but statistically similar one.

**RK4 / Euler, physics rate, control rate.** How the simulator advances time. The physics updates 100 times a second, and the flight software runs 50 times a second, like real flight computers.

**Replay file, mission file.** A mission file is the input: waypoints, wind, faults and settings. A replay file is the recorded result. Both are plain JSON, and the C++ simulator and the browser read the same formats.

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
./build/lettuce_tests               # 36 tests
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
./build/lettuce --origin 51.4700 -0.4543        # put the mission somewhere else (lat, lon)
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
  "origin": {"lat": 34.921944, "lon": -117.8275, "name": "Rogers Dry Lake"},
  "wind": {"speed": 7, "fromDeg": 250},
  "environment": {"gustSigma": 1.5, "gustTau": 3},
  "sensors": {"enabled": true, "seed": 1, "gpsHz": 5, "headingBiasDeg": 3},
  "guidance": {"pathFollowing": true, "loiterRadius": 200},
  "failsafe": {"gpsHoldAfter": 3, "gpsRtlAfter": 30, "linkRtlAfter": 10},
  "faults": [{"type": "gpsLoss", "start": 60, "duration": 20}],
  "waypoints": [{"e": 0, "n": 1500, "alt": 120, "speed": 30}, {"lat": 34.9355, "lon": -117.8111, "alt": 150}]
}
```

Wind is given as a speed and the compass direction it blows from, like a weather report. With an `origin`, the start point and any waypoint can be given as `lat`/`lon` instead of `e`/`n` meters; the simulator converts them, and writes positions back out in meters alongside the origin.

### Testing

- **36 unit and closed-loop tests**, clean under AddressSanitizer and UndefinedBehaviorSanitizer (`-DLETTUCE_SANITIZE=ON`). They cover:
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
| `include/lettuce/mission.hpp`, `src/mission.cpp` | Mission files: parse, validate, build a simulation; geographic origin and lat/lon conversion |
| `include/lettuce/replay.hpp`, `src/replay.cpp` | JSON replay recorder |
| `include/lettuce/json.hpp`, `src/json.cpp` | Small dependency-free JSON parser |
| `include/lettuce/math.hpp` | `Vec3`, `Quat`, angle wrapping, units |
| `web/engine.js` | JavaScript port of all of the above |
| `web/viewer.html` | Browser console: planner and replay (vanilla JS + canvas), OpenStreetMap basemap and place search |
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
- [x] Real-world maps: OpenStreetMap basemap, place search, lat/lon waypoints
- [ ] **Monte Carlo testing:** hundreds of runs with random wind, noise and faults; success rate and worst-case drift as CI gates
- [ ] **Camera target localization:** project an image pixel to a ground point using the attitude quaternion
- [ ] **Multi-vehicle coordination:** N aircraft, task allocation, deconfliction, messaging with packet loss
- [ ] **MAVLink interface** so a ground station like QGroundControl can fly the simulator
- [ ] **Full 6-DOF rigid-body dynamics** with aerodynamic coefficients

## License

MIT

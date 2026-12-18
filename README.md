<p align="center">
  <img src="docs/lettuce-chan.png" alt="Lettuce-chan, the project mascot: a green-haired girl in a lettuce-leaf dress and tactical gear, holding a rifle marked LETTUCE" width="300">
</p>
<p align="center"><sub><b>Lettuce-chan</b>, unit L-001: the project mascot</sub></p>

# Lettuce

A **software-in-the-loop (SIL) simulator for a small fixed-wing UAV**, written in modern C++17 with no external dependencies. The default aircraft is modeled on the **Anduril Altius-600**: its published weight, span, cruise speed and 3.5-hour endurance, with an energy budget instead of a time limit.

**[▶ Live demo: plan, fly and replay missions in your browser](https://mschlaff.github.io/lettuce/)**

Missions sit on a real OpenStreetMap map, so waypoints are real places at real distances. The flight software never sees the true state. It flies on noisy, biased sensors through a navigation EKF, follows the planned path with cross-track guidance, and handles failures with a failsafe state machine. Physics and flight software run at separate rates, the way real flight code does, and every run is deterministic. A **Monte Carlo harness** flies hundreds of randomized missions on every push and fails the build if safety or accuracy slips. **Teams of aircraft** share out targets over a lossy radio, take over a teammate's share when it drops out, and give way to each other in the air. A **gimballed camera** finds each target and works out where it really is on the ground, by projecting the pixel it appears at through the aircraft's attitude quaternion.

![Replay console: GPS lost, dead reckoning home](docs/replay-console.png)

*GPS fails at 1:00 in a 7 m/s wind. The aircraft holds position, then returns home on dead reckoning. The dashed line is where the flight software thinks it is. The ellipse is its 95% uncertainty, and the timeline shows the real error staying inside that bound.*

## Results

| Scenario | Result |
| --- | --- |
| Crosswind 6.7 m/s, pointing straight at each waypoint | 103 m RMS off the planned route, 218 m worst |
| Same wind, **vector-field path following with turn anticipation** | **15 m RMS, 83 m worst** |
| **EKF** on noisy GPS, compass, airspeed and baro | position within 2.6 m of the truth |
| EKF on a circle with unknown biases | learns a 3° compass bias as 2.92°, a 4 m baro bias as 3.9 m, the wind within 0.1 m/s |
| **GPS lost for good** at 1:00, 7 m/s wind | holds, then flies home on dead reckoning; arrives 76 m off, inside its own ±312 m bound |
| **Lost link** at 1:20 | returns to launch after the 10 s timeout |
| **Engine failure** at 1:40 | glides home at 24 m/s (lift-to-drag 16:1) and lands 215 m from launch |
| **Long range**: 200 km survey loop | 2 h 3 min, 41% energy left at landing |
| **Too far**: a 480 km mission | turns back at 1:24 when it has just enough energy to get home; lands with 20% left |
| **Monte Carlo**, 300 runs: random wind, gusts, sensor biases, airframe and failures | every clean run completes, every faulted run ends safely; the true position is inside the EKF's 95% bound 98.6% of the time |
| **Team of 3** sharing 8 targets | all 8 visited by 2:27, no target visited twice, aircraft never closer than 250 m |
| Team of 3, **engine failure** on UAV-2 at 0:45 | the other two take over its 3 targets; all 8 visited by 3:23 |
| Team of 4, **50% radio loss** and UAV-1's radio dead from 0:50 | 38% of messages get through; the rest of the team covers UAV-1's share, all 8 visited by 2:18 |
| **Camera target localization**: 4 targets, really 32 m on average from where they were reported | each located to 3.3 m on average (0.9 m with a calibrated compass) from 50 to 70 sightings |
| Team of 3, **camera sightings pooled** across aircraft | all 8 targets located, 3.1 m on average |
| **Search and supply drop**: a lost hiker somewhere in 2.3 km², 30% of it under trees, 5 rocks and stumps that look like them, light gusts (200 hiding places) | 1 aircraft: supplies delivered in 90% of flights, typically 11 min after launch. 3 aircraft: 90%, typically 5 min. They land 10 m away (median), about 2 min after the first glimpse |
| Same search, **the finder's engine fails** before it can drop | a teammate takes over the drop; supplies land 19 m away |
| **Four-way crossing**: 4 aircraft meet in the middle | each aircraft assigned the target across from it: closest approach 186 m with traffic avoidance, **12 m** without |

The browser and C++ engines produce identical flights for all of these, to 0.0000 m, including the sensor noise and every dropped radio message.

## Browser console: plan, fly and replay

**[Open the live demo](https://mschlaff.github.io/lettuce/)**. The console has three modes, switched in the top-left:

- **Replay** plays back a recorded flight: a map, live readouts and a timeline you can scrub, at 1× up to 500×. Long flights start at a faster speed, so a two-hour flight plays in about a minute. The demo page includes twelve flights from the table above: two searches, the single-aircraft scenarios, two team flights and the 200 km flight (pick them from the flight menu).
- **Plan mission** lets you build your own: click waypoints onto the map or type in their positions, set wind, gusts and failures, and press **Run simulation**. Set **Team** to 2–6 aircraft to fly the waypoints as shared targets. Set **Mission type** to find a lost hiker or campsite, and the waypoints become the corners of the area to search. The flight runs in your browser in well under a second and opens in Replay.
- **Monte Carlo** shows a 300-run batch from the C++ harness: which runs passed, how they spread out, and the worst ones. Click any run to replay it exactly, or fly a new batch on your planned mission.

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
   - red: a forced landing away from home, or a crash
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
13. **Telemetry.** The aircraft's actual altitude, airspeed, heading and flight path angle (climb or descent). The amber line under each is what the autopilot is asking for. The bank bar has amber ticks at the bank limit, and the throttle bar shows engine power. **Energy** shows how much is left on board and how long that lasts at cruise; the bar turns amber below 15%.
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
16. **Playback.** Play/pause (or the space bar), restart, the clock, and speed (1× to 500×). Long flights start at a faster speed so they play in about two minutes; the clock shows hours when a flight runs past one.
17. **Timeline channel.** Choose what the chart plots: altitude, airspeed, bank angle, navigation error or energy left.
18. **Timeline.** Drag it, or use the arrow keys (Shift for 10 s steps), to move through the flight.
    - **Lines:** the green line is the chosen value, and the dashed amber line is its target, or the bank limit.
    - **Nav error channel:** the cyan dashed line and shading show the filter's 95% bound, and a healthy filter keeps the green error line under it.
    - **Shaded bands:** periods when GPS (red), the link (amber) or the engine (red) was down.
    - **Colored strip along the top:** when a failsafe was in control, in amber for Hold, cyan for Return to launch and red for Glide.
    - **Ticks along the bottom:** waypoints being reached.
19. **Background map.** Dark map, street map or none. The map appears when the flight has a real-world origin, with the OpenStreetMap credit in the bottom-right corner. Hover over the map to read the latitude and longitude under the cursor.

**Camera** (in the right rail, and on the map). The cyan outline on the map is the patch of ground in the camera's picture, with a dotted line to its centre. Small red squares are where the targets really are, and a cyan × is where the camera placed each one, shown once the aircraft has been there (zoom in to read how far off it was). The panel draws the picture itself in simple 3D shapes: trees, rocks, houses and the targets, with a green box around each one being located. Click it, or press **Cameras** above the map, for large pictures: every aircraft's at once, or click one to see it alone. In a search, the trees stand where the simulation's woods are and the lookalikes are rocks; everything else is only there to look at and hides nothing from the aircraft. Under it: what the camera is pointed at, the gimbal angles, and how many targets have been located so far.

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
   - **Aircraft:** cruise speed, energy on board, bank and climb limits, and (under **Wing, drag, propulsion and response**) mass, wing size, drag, thrust, efficiency and response times. The defaults are the Altius-600 class described in [The airframe](#the-airframe-altius-600-class).
   - **Autopilot gains:** the PID gains and throttle feed-forward.
   - **Simulation:** integrator, physics and control rates and acceptance radius. There is no time limit: a flight ends when the mission is done or the energy runs out.
   - **Mission file:** copy, download or import the mission as JSON.
9. **Plan check:**
   - **Route length** and a **rough flight time**, which ignores wind and turns
   - **Endurance at cruise:** how long and how far the energy on board lasts at cruise speed. It says **too short!** when the rough flight time is more than 90% of it, and the aircraft will turn for home early.
   - **Minimum turn radius:** at the start speed and bank limit. Waypoints closer together than this force wide turns.
   - Long flights run in the background, so the console stays responsive; a two-hour flight takes a few seconds.
10. **Reset everything.** Removes your runs and comparisons and restores the default mission. Click twice to confirm.
11. **Run simulation.** Flies the mission and switches to Replay. If you flew the same mission before, the previous run is overlaid for comparison.
12. **Background map.** Dark map, street map or none; hover to read coordinates.

### Monte Carlo mode

![Monte Carlo mode, annotated](docs/guide-mc.png)

Each dot is one complete flight with randomized conditions. The demo page opens on 300 runs from the C++ harness (`lettuce_mc`).

1. **Run on the planned mission.** Flies a new batch on whatever is in Plan mission, in your browser. Choose how many runs and the seed. Untick **Inject random failures** to fly clean runs only. **Stop** keeps the runs finished so far.
2. **Gates.** The pass/fail checks CI applies, with the value this batch reached and what it needs. See [Monte Carlo testing](#monte-carlo-testing).
3. **Outcomes.** How every run ended, as a bar and as counts.
4. **Verdict.** Green when every gate passed; red with the number of failed gates otherwise.
5. **Axes.** Choose what goes across (a random condition, such as wind speed or compass bias) and up (a result, such as how far off the route the aircraft flew). Plotting a result against a condition shows what it is sensitive to.
6. **Chart.** Dot color is the outcome, using the legend above. A filled dot had no failure; a ring had a failure injected. Click a dot to select that run.
7. **Gate line.** The dashed amber line is the gate for the plotted result, when there is one.
8. **Selected run.** The exact conditions of that run (wind, gusts, biases, how heavy and draggy the airframe was, and any failure) and its results.
9. **Replay this run.** Re-creates the run from the seed and its number and opens it in Replay, so you can watch exactly what went wrong. `lettuce_mc --seed S --run N` prints the same run as a mission file.
10. **Worst runs.** The eight worst runs by the plotted result. Change the **Up** axis to rank by something else.

### Team flights

![Four-way crossing: four aircraft giving way in the middle](docs/team-crossing.png)

*Four aircraft meet over the middle of a crossing. Each has a dashed amber ring because it is giving way, turning and climbing or descending, and the dotted lines show which aircraft heard each other in the last second.*

A team replay shows one aircraft in full (the one picked in the **aircraft menu** next to the flight menu, or clicked on the map) and the rest as thinner green tracks with their names. Everything in the side panels, the timeline and the event list is about the picked aircraft, except:

- **Targets** replaces the mission plan. Each target shows who visited it and when; the one the picked aircraft is flying to is amber. On the map, a visited target is labeled with who got there.
- **Run summary** gives the team result: targets visited, any visited twice, targets taken over from a teammate, the closest any two aircraft came, how often they came inside the minimum separation, and how many radio messages got through.
- **Giving way to traffic** appears under the telemetry while the picked aircraft is avoiding a teammate. On the map, an aircraft giving way has a dashed amber ring.
- **Dotted lines** between aircraft mean they heard each other in the last second. When the radio is lossy, links flicker.
- **Events** include the team's decisions: the launch plan, contact lost and regained, targets taken over or left to a closer teammate, and each traffic encounter.

In **Plan mission**, the **Team** section sets the number of aircraft, radio loss, range and broadcast rate, the minimum separation and whether traffic avoidance is on. Launch points are 250 m apart to the right of the launch heading. Each fault has an aircraft menu, so you can choose who fails.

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

**Monte Carlo.** Running the same mission many times with randomly drawn conditions, to see how often it succeeds and how bad the bad cases get, rather than trusting one hand-picked flight.

**Gate.** A pass/fail threshold on a Monte Carlo batch. CI fails the build if any gate fails.

**95th percentile (p95).** The value that 95% of runs are at or below. It tracks the bad cases without being set by a single outlier.

**Replay file, mission file.** A mission file is the input: waypoints, wind, faults and settings. A replay file is the recorded result. Both are plain JSON, and the C++ simulator and the browser read the same formats.

## Flight software

### Guidance

- **Vector-field line following** (Beard & McLain, *Small Unmanned Aircraft*, ch. 10). The commanded course points along the leg and bends toward the line by up to 60°, the farther off it the aircraft is. The autopilot steers **course over the ground**, not heading, so a crosswind can't push the aircraft off the line.
- **Turn anticipation.** The turn onto the next leg starts `R·tan(Δχ/2)` before the waypoint, where `R` is the turn radius at the current ground speed. The aircraft rolls straight onto the next line instead of overshooting the corner by a full turn radius.
- **Half-plane waypoint switching** as well as an acceptance radius, so a near miss never turns into circling back.
- **Orbit following** for holding and loitering.

### Navigation: sensors and a 9-state EKF

| Sensor | Model |
| --- | --- |
| GPS | position and velocity, 5 Hz, white noise; can drop out |
| Compass/AHRS heading | constant 3° bias + noise, 50 Hz |
| Airspeed | noise, 50 Hz |
| Barometer | constant 4 m bias + noise, 10 Hz |
| Attitude | bank and flight path angle + noise, 50 Hz |

The filter estimates `[east, north, altitude, wind E, wind N, heading bias, baro bias, gust E, gust N]`:

- **Wind in two parts:** a slowly drifting mean wind, plus a gust that fades back to zero over a few seconds (a first-order Gauss-Markov process). Keeping them apart lets the filter follow gusts while GPS is up without forgetting the mean wind it needs for dead reckoning when GPS drops. Monte Carlo testing is what showed this was needed; see [what it found](#what-it-found).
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
GLIDE   ──engine restarts─▶ RTL
MISSION/HOLD ──energy left < 1.3 × time home + 5 min──▶ RTL (latched)
any     ──out of energy───▶ GLIDE
```

The energy check runs all the time: if the energy left would only just get the aircraft home into the estimated wind, with a 30% margin and a 5-minute reserve, it turns for home. If the energy runs out anyway, the motor stops and it glides, as with an engine failure.

RTL counts as home once the aircraft is within the acceptance radius or past home along the return line, so a return that starts close to home can't overshoot and fly away.

**Faults:** GPS loss, lost command link and engine failure, each scheduled with a start time and a duration.

**Gusts:** a first-order Gauss–Markov model, which is a simplified Dryden model.

**Outcomes:**

- mission complete
- returned to launch
- glided home
- forced landing
- terrain contact

There is no mission time limit. A flight ends when the mission is done, the aircraft is home, or it lands without power. (The simulator stops at 24 hours of flight time, far past the endurance, only as a guard against a bug looping forever.)

Every transition goes into an event log with its exact time.

### Control

- **Cascaded autopilot:** course or heading → bank, altitude → flight path angle, airspeed → throttle.
- **Model-based throttle feed-forward:** the autopilot adds the throttle that drag and the climb angle call for, so airspeed holds through climbs. In the opening climb, the airspeed sag went from 4.4 m/s to under 0.1 m/s.
- **Glide mode:** with the engine out, throttle goes to zero and pitch holds the glide speed, starting from the equilibrium glide angle `asin(−Cd·V²/(m·g))`.
- **PID controller:** output limits, conditional-integration anti-windup, derivative on measurement.

### Model

```
V'     = (throttle·Tmax − D) / m − g·sin(γ)            (thrust is 0 with the engine out or no energy)
D      = ½ρV²S · (CD0 + CL² / (π·e·AR)),   CL = m·g·cos(γ) / (cos(φ) · ½ρV²S)
E'     = −(throttle·Tmax·V / η + P_avionics)            (energy on board)
ψ'     = g·tan(φ) / V                                 (coordinated turn)
φ'     = (φ_cmd − φ) / τφ
γ'     = (γ_cmd − γ) / τγ
pos'   = V·[cos γ sin ψ,  cos γ cos ψ,  sin γ] + wind + gusts      (ENU)
```

- **Drag** is parasitic plus induced. Induced drag depends on the lift needed, so a banked turn (more lift) costs more drag, and slow flight (high CL) does too.
- **Integrators:** RK4 (default) or Euler.
- **Frames:** world is local ENU, heading is a compass heading, and the body frame is FLU.
- **Attitude:** available as a quaternion.

### The airframe: Altius-600 class

The default aircraft is modeled on the Anduril Altius-600 in its ISR configuration. Only some of its figures are public, so the model separates what's published from what's estimated:

| | Value | Source |
| --- | --- | --- |
| Endurance | ~3.5 h | Anduril (ISR configuration) |
| Range | ~375 km | Anduril |
| Body diameter | 6 in (15 cm) | Anduril |
| Cruise speed | 30 m/s (108 km/h) | Derived: 375 km ÷ 3.5 h |
| Gross weight | 12.25 kg (27 lb) | Area-I figures, widely reported |
| Wingspan, length | 2.54 m, 1 m | Area-I figures, widely reported |
| Wing area | 0.33 m² (aspect ratio ~19.5) | Estimate for a slender folding wing |
| CD0, span efficiency | 0.040, 0.75 | Estimates for a small tube-launched airframe |
| Lift-to-drag | 13:1 at cruise, ~17:1 best | Follows from the above |
| Stall speed | ~21 m/s (CLmax ~1.4) | Estimate |
| Max thrust | 28 N (~4.5 m/s climb at cruise) | Estimate |
| Energy on board | 1770 Wh, at 55% propulsion efficiency, 15 W avionics | Sized so level cruise at 30 m/s lasts 3.5 h |

Anduril doesn't publish top speed, climb rate, ceiling, aerodynamic data or the propulsion type, so those are estimates; treat the model as "Altius-600 class", not a replica. Some third-party spec sheets list a 60 km/h cruise, but that can't match Anduril's own range and endurance (60 km/h for 3.5 h is 210 km, not 375), so the model uses the published range and endurance. The energy budget is generic (battery or fuel): mass stays constant as it's used.

Everything can be changed per mission in the `aircraft` section of a mission file, or in **Plan mission → Aircraft**.

## Monte Carlo testing

A single flight shows the system can work; it doesn't show how often it does. `lettuce_mc` flies the mission hundreds of times, each with randomly drawn conditions, and checks the results against pass/fail **gates**. CI runs 500 flights on every push.

```bash
./build/lettuce_mc --runs 500 --report mc.json   # ~3 s on 4 cores; exits 1 if a gate fails
./build/lettuce_mc --seed 1 --run 133            # print run 133 as a mission file, to replay it
```

### What is randomized

| Condition | Range |
| --- | --- |
| Wind | 0 to 10 m/s, from any direction |
| Gusts | 0 to 2 m/s |
| Compass bias | ±5° |
| Barometer bias | ±8 m |
| Sensor noise | a new seed every run |
| Mass, drag, thrust | ±10%, ±15%, ±10% of nominal |
| Failure (30% of runs) | GPS loss, lost link or engine failure, at a random time; GPS and link losses are brief or permanent |

The autopilot always flies with the **nominal** aircraft numbers in its feed-forward, while the simulated aircraft is the dispersed one, so the controllers have to cope with an airframe that isn't what they were tuned for. Each run is drawn from the batch seed and the run number alone, so any run can be re-created exactly, and the results are identical however many threads fly them.

### Gates

| Gate | Needs | 300-run demo |
| --- | --- | --- |
| Clean runs complete the mission | ≥ 99% | 100% |
| Runs with a failure end safely: anything but a crash or running out of time | ≥ 99% | 100% |
| Off route, RMS, 95th percentile of clean runs | ≤ 30 m | 16.6 m |
| Worst position error, 95th percentile of clean runs | ≤ 8 m | 2.9 m |
| Time the true position is inside the EKF's 95% bound | 85% to 99.5% | 98.6% |

The last gate has an upper limit as well as a lower one: a filter that's inside its bound 100% of the time is claiming more uncertainty than it has, which makes its failsafe decisions needlessly cautious.

Of the 300 demo runs, 237 completed the mission, 29 returned to launch and 34 glided home after an engine failure. A controlled forced landing short of home (an engine failure beyond gliding range) also counts as safe; with the Altius-class glide ratio, none of the demo runs needed one.

### What it found

(Measured with the earlier, simpler airframe model; the finding and the fix carry over.)

The first batch failed the coverage gate. The filter had only one wind state, tuned to stay steady for dead reckoning, so it couldn't follow gusts. It was inside its 95% bound only 91% of the time, one run only 29% of the time, and dead reckoning after GPS loss drifted up to 715 m. Letting the wind state move faster fixed long GPS outages but broke short ones, because the filter then forgot the wind as soon as GPS dropped.

Splitting the wind into a slow mean and a fast-fading gust fixed both:

| | Single wind state | Mean wind + gust |
| --- | --- | --- |
| Time inside the 95% bound | 91% | 98.6% |
| Worst single run | 29% | 94% |
| Position error after permanent GPS loss, worst | 715 m | 279 m |

Every existing test passed unchanged with the new filter. None of the hand-picked scenarios had shown the problem; it took the spread of conditions to find it.

## Camera target localization

Each aircraft carries a pan/tilt camera ball, like the EO/IR ball on an Altius-600. The waypoints are **cues**: someone reported a target there, but the real thing is some way off (20 m per axis, 1-sigma, by default). As the aircraft flies to a target, the camera points at it, finds it in the picture, and works out where it really is.

![Camera locating a target](docs/camera.png)

*The cyan outline is what the camera sees on the ground. The panel on the right is the simulated picture: WP2 is in the green box, a little off the crosshair because the gimbal is pointed at the best estimate so far.*

### From a pixel to a point on the ground

```
ray in the camera     r_c = ((u - cx) / f, (v - cy) / f, 1)              pinhole: f from the 30° field of view
ray in the world      r_w = q_body · q_pan · q_tilt · q_opt · q_roll · r_c   rotated by quaternions (Hamilton, ENU)
ground point          p = pos + t · r_w,   t = (ground - pos.z) / r_w.z
```

- **`q_body`**, the attitude quaternion: yaw from the compass heading, pitch from the flight path angle, roll from the bank.
- **`q_pan`, `q_tilt`**: the gimbal. Pan is clockwise from the nose, tilt is down from the wing plane (-20° to 90°: the ball can't look far above the wings).
- **`q_opt`**: turns the camera's optical frame (x right, y down, z out of the lens) into the gimbal frame.
- **`q_roll`**: turns the picture about the lens so the horizon stays level when the aircraft banks. Done electronically, so there is no third motor.

The simulator makes each pixel from the **true** pose: true position and attitude, and the gimbal's real angles. The flight software projects it back with what it **believes**: the EKF's position and altitude, its bias-corrected heading, the noisy bank and pitch readings, the gimbal's encoder readings (0.1° noise) and the detector's centroid (1.5 px noise). So every navigation error becomes a ground error. A pointing error of e radians moves the point by about slant² / height × e, so far, shallow looks are much worse than close, steep ones. The software ignores sightings flatter than 15° below the horizon, and averages the rest weighted by 1 / (slant² / height)², so the close looks count most.

The gimbal points at the cue at first, then at the running estimate once it has 5 sightings, so the target stays near the centre of the picture as the aircraft closes in.

**Keeping the picture steady.** At this zoom, 0.1° is 4 pixels, so the 0.3° of noise on each bank and pitch reading is enough to shake the picture if the gimbal follows it. Instead the gimbal is stabilized, and moves at every control step (50 Hz) rather than once per camera frame (5 Hz):

- **Attitude:** a rate gyro on the gimbal cancels the aircraft's own motion, and the noisy attitude readings only correct it slowly (2 s time constant). The gyro is modeled as perfect from one step to the next.
- **Aim:** the line to the target is carried forward with the estimated velocity. GPS fixes and new sightings ease it to its new value (1 s) instead of making it jump.

In gusty wind this cuts the median shake (the second difference of the target's pixel, at 10 Hz) from 52 px to about 1 px, and a test keeps it there. It only steers the camera: targets are still located with the same raw estimates.

**Smooth corners.** When a waypoint is reached, the camera goes straight to the next target in one eased swing: it starts at the rate it was already turning, peaks at about 20°/s, and settles on the new target without overshoot. That is close to the aircraft's own turn rate, so in a corner the gimbal pans about 30° and lets the turn do the rest. The picture stays level throughout, and the camera never looks back at a target it has passed. It also never aims steeper than 75° down: closer to straight down, a small bank would need the gimbal to pan faster than it can (240°/s), and the picture would spin. With no target (holding, or returning home) it looks ahead and down.

That is a trade. An earlier version kept watching the target it had just passed, looking back until the next one was in useful range. Seeing a target from both sides makes heading errors cancel, and it located the survey box targets to 1.6 m on average instead of 3.3 m. But the picture whipped round by 180° at every corner.

In a team, every aircraft's sightings of a target are pooled.

### What limits it

Flying the survey box with the default sensors, the four targets were reported 20 to 53 m from where they really were, and were each located to **1.1 to 7.0 m**. The worst is the first target: it's found before the aircraft has made a turn, and the EKF can only tell a compass bias from the wind in turns (see *Navigation*). The 3° bias it hasn't learned yet rotates every line of sight on the way in. With an unbiased compass, the same flight locates all four to within 1.5 m.

The round trip from pixel to ground and back is exact to 10⁻¹² px for any attitude and gimbal angle, and with perfect navigation every target is located to within 0.2 m. So the error you see is the navigation's error, which is the point: the camera shows what the EKF's quality is worth on the ground.

The camera draws its noise from its own random stream, so turning it on or off doesn't change the flight.

## Multi-vehicle coordination

With two or more aircraft, a mission's waypoints become targets for the team to share. Each aircraft runs the complete single-aircraft stack (sensors, EKF, navigator, failsafes, autopilot) plus a small team layer. There is no ground station or central planner: every aircraft decides for itself from what it has heard.

![Team of three, one with an engine failure](docs/team-survey.png)

*UAV-2 loses its engine at 0:45 and glides home. UAV-1 and UAV-3 notice it has stopped working on targets and share out what it had left.*

### Radio

Each aircraft broadcasts its estimated position and velocity, what it is doing, its current plan and the targets it knows are done, twice a second. Each message to each teammate is lost at random (`dropRate`), beyond radio range (20 km by default), or when either aircraft's radio has failed (a lost-link fault).

**When a teammate goes quiet** for 5 s, what that means depends on where it could be:

- **It might have flown out of range.** It's assumed to carry on with its last plan, and its targets stay its own. Nobody heads for them unless it's well overdue for finishing that plan (1.5 times the time the plan needs at cruise, plus a minute). Even then it may simply have finished out of range, so the others **go to check** its targets, and stop as soon as they hear from it.
- **It must still be in range,** given where it was last heard and how fast it can fly. Then its radio has probably failed (and its lost-link failsafe will send it home), so its targets are shared out straight away.

### Sharing the targets

- **At launch,** every aircraft runs the same planner on the same information, so they agree without talking. First an auction: targets go out one at a time, each to the aircraft that can add it with the **shortest resulting route**, including the trip home. Then the plans are improved (below).
- **When an aircraft drops out** (says it's turning for home or gliding, or its radio has failed in range), its targets are no longer covered. After 2 s, the remaining aircraft re-auction them among themselves. Each one runs the same auction and takes only what it wins.
- **When two aircraft plan the same target** (lost messages can cause this), whoever would get there first keeps it.
- **If a target stays unclaimed** for 6 s, because lost messages left the aircraft with different pictures, the first aircraft to notice takes it.

In 120 random team missions (2–6 aircraft, up to 50% radio loss, random failures, including a 5 km radio range), two aircraft only ever head for the same target briefly when one of them has a radio failure: its target is shared out, and when its radio recovers it takes a few seconds to hear and back off.

### Improving the routes

The auction alone is greedy: each choice is the best one at that moment and is never revisited. A target given away early can turn out to be far better for another aircraft once later targets are placed, and a route built one insertion at a time can double back on itself. That is why aircraft sometimes passed a near target to fly to a far one, and why routes crossed.

So after every auction, the plans go through a local search until no move helps:

- **Within a route:** reverse a stretch of it (2-opt, which undoes any place the route crosses itself), or move one target to a better spot.
- **Between aircraft:** move a target, or a run of up to three neighbouring targets, to another aircraft; swap two targets; or swap the ends of two routes.

A move is kept only if it lowers *longest route + 0.25 × total distance + a penalty for each place two routes cross* (half an average leg each), and never lets the longest route grow by more than 5%. So the mission finishes as soon as it can, no distance is wasted, and the team doesn't untangle a crossing by handing one aircraft all the work. On 400 random problems this cuts crossings from 229 to 2 and the longest route by 6%. On small problems where the best plan can be found by trying every assignment, the longest route comes within 3% of it on average. Each aircraft also re-runs the in-route search on its own plan whenever the plan changes in flight.

**Assigned targets:** a target can be given to one aircraft (`"vehicle": 2` on the waypoint, or **Assigned to** in the planner). The planner never moves it to another aircraft, unless that aircraft drops out. An assignment can push the greedy auction into a lopsided start (one aircraft ends up with everything), so with assignments the planner also starts from the unassigned plan, gives its routes to the aircraft that fit the assignments, and keeps whichever result is better. The planner draws each aircraft's planned route as a dashed line, so you can see the plan before you fly it.

- **An aircraft with nothing left to do** circles its launch point at its own altitude in a holding stack, ready to help, until it knows every target is done.

### Traffic avoidance

Each aircraft predicts where its teammates will be from their last message and finds the closest point of approach over the next 30 s. If that would be inside 120 m horizontally, at a similar altitude, one of them gives way:

- **Who gives way:** the higher-numbered aircraft, or both when they're head-on or less than 5 s apart. A gliding aircraft never has to.
- **How:** it turns 45° off its course to whichever side opens the miss distance more, and climbs or descends 45 m away from the other aircraft, until the conflict has passed.

The auction already keeps most routes apart, so traffic avoidance is the last line of defense. In the four-way crossing, where four aircraft have to meet in the middle, (each aircraft is assigned the target across from it, so the planner can't simply untangle them), it turns a 12 m near miss into a pass 186 m apart. In 80 random crowded missions in the test suite (3–6 aircraft in a 2.4 km square, up to 60% radio loss, random failures), it raises the closest approach from 19 m to 43 m and cuts separation losses from 16 to 7. The remaining close calls are aircraft turning hard at a target, which a straight-line prediction can't see coming.

Running a team from the command line:

```bash
./build/lettuce --team 3                                  # three aircraft share eight targets
./build/lettuce --team 4 --drop 0.5                       # half the radio messages lost
./build/lettuce --team 3 --on 2 --fault engineOut 45 0    # UAV-2's engine fails at 45 s
./build/lettuce --mission examples/four-way-crossing.json --no-separation
```

## Search and supply drop

![Three aircraft searching for a hiker among trees](docs/search.png)

*UAV-2 has found the hiker and is turning onto its supply run. Orange crosses are lookalikes already checked and ruled out; green bands are strips already searched.*

![The cameras of all three aircraft](docs/cameras.png)

*All three cameras at once, as UAV-2 comes in low over the trees to drop the supplies.*

Somewhere in an area there is a lost hiker, or a campsite. The flight software gets the corners of the area and nothing else: the seed decides where they are, where the trees grow, and where the lookalikes lie, and the aircraft have to see them. It works with one aircraft or a team of up to 6, and every aircraft carries one supply package.

1. **Sweep.** The area is cut into parallel strips, a little narrower than the camera's view, and shared out in neighbouring blocks. Strips are closer together than the aircraft can turn, so it flies every other one going out and the rest coming back. The camera looks ahead and 45° down. If the first sweep finds nobody, a second goes over the area crossways.
2. **Spot.** In each camera frame with the hiker in view, the chance of spotting them grows with how many pixels tall they are: about 19% for a 1.7 m person from 250 m up, 41% for a 3 m tent. Three sightings and the aircraft breaks off. Once its first sweep is done, it also goes back to check anything it glimpsed only once or twice.
3. **Check.** It circles the spot. Each look is noisy evidence for or against, and it keeps circling until it is 99% sure, for at least half a circle (so it has seen the spot from two sides) and up to three. A rock or stump is ruled out, the team hears about it by radio, and the search goes on. Seeing the spot from every side also cancels the compass error that limits a single pass (see *What limits it* above), which puts the hiker within 1 m or so instead of 3.
4. **Drop.** It goes straight into a 1.2 km run into the wind, down to 60 m, predicts at every step where the package would land if it let go now, and releases when that point is level with the hiker. More than 20 m off to one side, it goes around instead.
5. **The team.** Each aircraft has its own height, 40 m apart, all the way home, and only the one making the drop leaves it, waiting for anyone below to be well clear first. Everyone else stops searching and heads home, then circles until the supplies are away. If the dropping aircraft fails first, the nearest teammate takes over. If an aircraft fails while searching, its strips are shared out again.

The package free-falls for one second, then comes down at 6 m/s under a parachute, drifting with the real wind. The flight software only has its own estimate of the wind, averaged over 30 s, since a gust is gone long before the package lands. In steady wind supplies land 2 m away (median), with light gusts 10 m, and in a 13 m/s wind with 2 m/s gusts 23 m.

### Trees and lookalikes

Trees don't just make someone harder to spot: from some directions they hide them completely, and from others there is a gap. So each direction (in 16 sectors) is open or closed for a given spot, and flying past again the same way doesn't help. A new direction does, which is why the second sweep goes crossways. Looking down more steeply also opens gaps: about 40% of the ground shows from straight above, 27% from 45°.

Three aircraft, 200 hiding places each:

| Ground under trees | Lookalikes | Supplies delivered | Typical time | Fooled by a lookalike |
| --- | --- | --- | --- | --- |
| none | 5 | 99% | 4.9 min | 0.5% |
| 30% | 5 | 89.5% | 5.4 min | 1.5% |
| 60% | 5 | 82% | 6.6 min | 2% |
| 80% | 5 | 73.5% | 7.7 min | 3.5% |
| 30% | 20 | 85.5% | 6.3 min | 7% |

Nearly every failure is a hiker under trees that no camera ever saw, in either sweep. The rest are wrong calls: under trees there are fewer looks to go on, so now and then a stump passes for a hiker, or the real hiker is ruled out. Circling longer before the drop would make wrong calls rarer, and the supplies later.

**Keeping apart.** Six aircraft searching 2.3 km² is crowded: in 600 flights they came inside the 120 m / 30 m separation limit 11 times. In 200 flights each, teams of 2, 3 and 4 never did, and a team of 5 did once.

**What it leaves out:** the ground is flat, so no hills hide anyone. Apart from the trees, each camera frame is an independent chance, which is kinder than real life. The camera never mixes up two things lying close together. Trees don't catch the parachute. The aircraft doesn't get lighter when it drops the package, and the hiker stays put.

```bash
./build/lettuce --search 1 --seed 8                 # one aircraft
./build/lettuce --search 3 --seed 5                 # three; another seed is another hiding place
./build/lettuce --search 3 --seed 12 --on 3 --fault engineOut 246 0   # the finder fails, a teammate drops
```

## Build and run

Requires CMake 3.16+ and a C++17 compiler (GCC or Clang) on Linux or macOS.

```bash
cmake -S . -B build
cmake --build build -j
./build/lettuce_tests               # 3 tests
./build/lettuce_mc --runs 300       # Monte Carlo batch with pass/fail gates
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
./build/lettuce --team 3 --drop 0.3             # fly a team of three, 30% radio loss
./build/lettuce --energy 20                     # only 20 Wh on board: watch it turn for home
./build/lettuce --mission examples/long-range.json   # a two-hour, 200 km flight
```

Every run prints its outcome, how far off the route it flew (RMS and worst) and the worst navigation error.

To bundle replays into the console page:

```bash
./build/lettuce_mc --runs 300 --report mc.json      # optional: a Monte Carlo batch for the Monte Carlo view
python3 tools/build_viewer.py docs/index.html calm.json wind.json --mc mc.json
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
  "aircraft": {"massKg": 12.25, "wingSpanM": 2.54, "cd0": 0.04, "energyWh": 1770, "cruiseSpeed": 30},
  "sensors": {"enabled": true, "seed": 1, "gpsHz": 5, "headingBiasDeg": 3},
  "camera": {"enabled": true, "hfovDeg": 30, "slewDegPerS": 240, "widthPx": 1280, "heightPx": 720, "cueSigma": 20, "pixelSigma": 1.5, "gimbalSigmaDeg": 0.1},
  "guidance": {"pathFollowing": true, "loiterRadius": 200},
  "failsafe": {"gpsHoldAfter": 3, "gpsRtlAfter": 30, "linkRtlAfter": 10},
  "faults": [{"type": "gpsLoss", "start": 60, "duration": 20}],
  "waypoints": [{"e": 0, "n": 1500, "alt": 120, "speed": 30}, {"lat": 34.9355, "lon": -117.8111, "alt": 150}]
}
```

A `team` section makes it a team mission: the waypoints become targets, and each fault, and optionally each target, takes a `vehicle` number (1-based):

```json
"team": {
  "vehicles": [{"name": "UAV-1", "e": 0, "n": 0, "alt": 100, "headingDeg": 0}, {"name": "UAV-2", "e": 250, "n": 0, "alt": 100}],
  "comms": {"rateHz": 2, "range": 20000, "dropRate": 0.1, "lostAfter": 5},
  "separation": {"enabled": true, "minDistance": 120, "verticalBuffer": 30, "lookahead": 30, "turnDeg": 45},
  "reallocateAfter": 2
}
```

Wind is given as a speed and the compass direction it blows from, like a weather report. With an `origin`, the start point and any waypoint can be given as `lat`/`lon` instead of `e`/`n` meters; the simulator converts them, and writes positions back out in meters alongside the origin.

For a search, add `"search": {"subject": "hiker", "altitude": 250, "dropAltitude": 60, "trees": 0.3, "lookalikes": 5}` (or `"campsite"`): the waypoints are then the corners of the area, at least three of them.

### Testing

- **3 closed-loop tests**, clean under AddressSanitizer and UndefinedBehaviorSanitizer (`-DLETTUCE_SANITIZE=ON`):
  - the survey box in wind, on noisy sensors and the EKF: the mission completes and stays on track
  - the camera: targets located in flight, a steady picture and smooth corners, low and high
  - a team losing an aircraft to an engine failure or a dead radio: the others take over its targets
- **`tools/parity_suite.sh`** flies 19 single-aircraft scenarios (including low energy and a 200 km flight), 7 team scenarios and 4 searches (which must also get supplies delivered) in both engines, and fails if the true or estimated position, the event log, the outcome, the camera's sightings and located targets, or (for teams) any aircraft's targets, radio traffic or separation differ.
- **`tools/mc_parity.js`** re-flies a C++ Monte Carlo report in JavaScript and checks every run's results match.
- **CI** runs all of these on every push, plus a 500-run Monte Carlo batch whose gates must pass (60 runs in the sanitizer build).

## Architecture

```
 Aircraft model ──truth──▶ Sensors ──readings──▶ EKF ──nav state──▶ Navigator ──targets──▶ Autopilot ──┐
 (RK4, wind, gusts,        (noise, bias,         (9 states)         (guidance,              (3 PID      │
  engine failure)           rates, dropouts)                         failsafes)              loops)     │
       ▲                                                                                     inputs     │
       └────────────────────────────────────────────────────────────────────────────────────────────────┘
                              Simulation loop: physics 100 Hz, flight software 50 Hz
```

| File | Responsibility |
| --- | --- |
| `include/lettuce/aircraft.hpp`, `src/aircraft.cpp` | Dynamics model, integrators, attitude |
| `include/lettuce/sensors.hpp`, `src/sensors.cpp` | Sensor models |
| `include/lettuce/ekf.hpp`, `src/ekf.cpp` | 9-state navigation EKF |
| `include/lettuce/nav_state.hpp` | What the flight software believes (estimate, or truth with sensors off) |
| `include/lettuce/navigator.hpp`, `src/navigator.cpp` | Guidance and the mission/failsafe state machine |
| `include/lettuce/autopilot.hpp`, `src/autopilot.cpp` | Course, altitude and airspeed loops; glide mode |
| `include/lettuce/pid.hpp`, `src/pid.cpp` | PID with anti-windup and feed-forward |
| `include/lettuce/camera.hpp`, `src/camera.cpp` | Gimballed camera: attitude and camera quaternions, pinhole projection, pixel to ground, target tracks |
| `include/lettuce/search.hpp`, `src/search.cpp` | Search strips, spotting, and the supply package's fall |
| `include/lettuce/sim.hpp`, `src/sim.cpp` | Multi-rate loop, faults, gusts, outcomes, events |
| `include/lettuce/rng.hpp` | Seeded generator shared bit for bit with JavaScript |
| `include/lettuce/mission.hpp`, `src/mission.cpp` | Mission files: parse, validate, build a simulation; geographic origin and lat/lon conversion |
| `include/lettuce/montecarlo.hpp`, `src/montecarlo.cpp` | Randomized runs, parallel runner, statistics, gates and reports |
| `src/main.cpp`, `src/mc_main.cpp` | The `lettuce` and `lettuce_mc` command-line tools |
| `include/lettuce/replay.hpp`, `src/replay.cpp` | JSON replay recorder |
| `include/lettuce/json.hpp`, `src/json.cpp` | Small dependency-free JSON parser |
| `include/lettuce/math.hpp` | `Vec3`, `Quat`, angle wrapping, units |
| `web/engine.js` | JavaScript port of all of the above |
| `web/viewer.html` | Browser console: planner, replay and Monte Carlo (vanilla JS, canvas and WebGL), OpenStreetMap basemap and place search |
| `include/lettuce/team.hpp`, `src/team.cpp` | Team layer: radio with packet loss, target auction and re-allocation, traffic avoidance |
| `examples/` | Example missions: the 200 km long-range loop, the four-way crossing, a crowded random team mission, and a team working out of radio range of each other |
| `tools/parity.js`, `tools/parity_suite.sh`, `tools/mc_parity.js`, `tools/team_parity.js` | C++ vs JavaScript parity checks |
| `tools/build_viewer.py`, `tools/plot_run.py` | Bundle replays into a page; plot a CSV log |

## Design decisions

- **The flight software only sees `NavState`.** The navigator and autopilot can't read the truth. Turning sensors off swaps in a perfect estimate, which keeps comparisons honest.
- **Fuse before predicting forward.** An early version predicted ahead one step and then fused GPS samples taken at the current time. That put the estimate 0.6 m ahead along the track, and the filter's own uncertainty didn't account for it. Now each step predicts from the previous step's readings up to the present, then fuses. The test suite checks that errors stay within the claimed uncertainty.
- **Scalar sequential updates.** Fusing one measurement at a time keeps the EKF free of matrix inverses and easy to mirror exactly in JavaScript.
- **Course control, not heading control,** for path following. Holding a heading in a crosswind still drifts off the line, while holding a course over the ground doesn't.
- **RTL is latched.** Once a lost-link or long GPS-loss return starts, the aircraft keeps going home even if the link or GPS comes back, like a real procedure an operator has to re-task.
- **Feed-forward for the physics we know, feedback for what we don't.** This applies to both the throttle and the glide angle.
- **Test the distribution, not the demo.** Hand-picked scenarios all passed with a filter that was overconfident in gusty wind. Monte Carlo gates on percentiles, and on the filter's honesty, catch what a few examples miss.
- **The autopilot doesn't know the true airframe.** Monte Carlo varies mass, drag and thrust, but the feed-forward keeps using the nominal numbers, as real flight software would.
- **No ground station in the team.** Every aircraft runs the same deterministic auction on what it has heard, so they agree when their information agrees, and simple rules (closest keeps it, take what's unclaimed) repair it when messages are lost. One aircraft failing can't take the plan down.
- **Allocation is the first layer of deconfliction.** Sharing targets by shortest resulting route keeps paths apart, so traffic avoidance only has to handle what's left.
- **Make the picture from the truth, read it with the estimate.** The camera's pixels come from the true pose and the flight software's ground points from its believed pose, so the localization error is an honest measure of the navigation, not a number made up for the camera.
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
- [x] Monte Carlo testing: hundreds of randomized runs with pass/fail gates in CI, and a browser view to explore them
- [x] Camera target localization: project an image pixel to a ground point using the attitude quaternion
- [x] Multi-vehicle coordination: target auction and re-allocation, radio with packet loss, traffic avoidance
- [x] Search and supply drop: find a lost hiker or campsite, among trees and lookalikes, and parachute supplies to them
- [ ] **MAVLink interface** so a ground station like QGroundControl can fly the simulator
- [ ] **Full 6-DOF rigid-body dynamics** with aerodynamic coefficients

## License

MIT

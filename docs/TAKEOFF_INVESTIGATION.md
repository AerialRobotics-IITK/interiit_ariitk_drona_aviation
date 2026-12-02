# Real-drone take-off investigation (drone 2, mocap profile), 26–27 Nov 2026

Why does the real drone not take off and hold its position, while the same code flies in Gazebo? This page collects everything that was
measured, what it proves, what is still open, and the plan to fix it. Every number comes from a flight log (`logs/hardware/flight/<run>/drone2.csv`; before the restructure `flight_logs/<run>/`),
a ros2 bag (`logs/hardware/bags/<name>`) or the drones log (`logs/system/real-mocap_<time>/drones.log`; both were under `~/.magis/` before).

**Short answer.** Three things stack up during the first second after `TAKEOFF`:

1. **A violent roll kick to the drone's right** when the motors spin up (gyro roll rate +1.1 to +2.6 rad/s, the drone rolls 10 to 26 deg). It
   happens in 5 of 5 recorded take-offs, always to the right of the drone: a property of drone 2 (motor / propeller / balance) or of its
   flight controller, not of our code.
2. **The flight controller does not see that tilt.** Its attitude estimate follows the accelerometer, which in flight measures thrust, not
   tilt. It reports ~0 deg while the drone is rolled ~20 deg, so its ANGLE mode does not correct it. The drone accelerates sideways at
   2–3 m/s^2.
3. **The firmware altitude (barometer) is unusable indoors** (it moves 0.3–1.8 m when the motors start, sign random), so the firmware
   altitude hold climbs slowly and unreliably (thrust ~ weight), which keeps the drone in the uncontrolled phase longer.

Our controller (`magis_swarm_control`) only takes over after the lift-off, and even then the unseen ~20 deg tilt uses up its whole +-20 deg
authority. The controller maths itself is correct (replayed exactly, below).

---

## 1. The take-off chain (verified in the code at the time, 26-27 Nov morning)

**Superseded 27 Nov evening** (section 7's 2.4): `_climb_to` and its blind climb are gone. `request_takeoff` now publishes
`cmd_pos` immediately and nobody sends a stick for the take-off any more; "between TAKEOFF and the hand-off nobody controls
x/y" below no longer applies; there is no hand-off delay to describe. Kept as-is for the historical record of what every
finding in section 4 was diagnosing.

*Controller phase after the hand-off (30 Nov):* the hold point is no longer stepped to `(x0, y0, h)`; `HighLevelController::startTakeoffClimb` flies a
minimum-jerk climb from the measured position (`takeoff` in `high_level_controller.yaml`: speed_z / speed_xy 0.5 m/s, accel_z 1.0, accel_xy 0.5;
about 3.4 s for 1 m, speed caps travel in the reference). The althold stick clamp (about +0.30 m/s requested) can still limit the real climb rate.

```
TAKEOFF -> swarm_control_node (mission_decision.cpp: TAKING_OFF, controller IDLE) -> service take_off(h - z0)
        -> magisros request_takeoff (node.py): checks armed / ALTHOLD / fresh odom, records hold (x0, y0, z0+h, yaw0)
        -> _climb_to: throttle stick 1500 + 400*takeoff_climb_rate = 1660 us (a CLIMB REQUEST to the firmware altitude hold),
                      roll / pitch / yaw sticks 1500, until odom z >= z0 + liftoff_height - liftoff_tolerance (now 0.10 / 0.02 m), max 10 s
        -> ONE /droneK/cmd_pos  = the hand-off
        -> swarm_control_node: controller ACTIVE, hold (x0, y0, h), rpty at 50 Hz, flight CSV starts -> HOVER when steady 2 s (timeout 30 s)
```

* Between `TAKEOFF` and the hand-off **nobody controls x/y**: the firmware holds only attitude (ANGLE) and altitude (BARO).
* `magisros` stick arbitration: the newest stick source wins as a whole (`max(fresh)` in `_assemble_rc_locked`), not channel by channel.
* No hand-off = no `rpty`, no flight CSV (the flight log folder is created but stays empty).
* The controller's yaw target is world 0 rad (`formation.yaw` in `high_level_controller.yaml`): the nose must be along +x before take-off,
  otherwise it turns at the full 57 deg/s (yaw stick 1125/1875 us) while still on the floor.

## 2. Tools made during the investigation

| Tool | What it does |
|---|---|
| `make cam_check` / `mocap_check` / `drones_live` / `doctor` | one part at a time, no profile (`monitoring/debug/`) |
| `make bag [NAME=..]` | records ALL topics into `logs/hardware/bags/<NAME>_<UTC time>/`; **the domain must match the stack** (`ROS_DOMAIN_ID=21` for `swarm_up.sh`, 0 for a hand-started `make mocap`) |
| `localization/tools/mocap_yaw.py` | temporary: mocap quaternion -> roll / pitch / yaw / body-axis headings, published on `/mocap_yaw/<body>/...` |

Note (27 Nov): the figure tools used in this investigation were replaced by `./docker/scripts/analyze.sh` (root README, section 7).

## 3. All runs (drone 2, real-mocap profile)

| Run (UTC name) | Lift-off rule | What happened |
|---|---|---|
| `212500` | firmware altitude, 0.05 m (instant hand-off) | the only run that flew: z 0.07–0.77 m oscillating, xy within +-0.18 m, `TAKING_OFF` hit the 30 s timeout; mean roll command -2.4 deg to hold position |
| `213458` | firmware altitude, 0.05 m | mocap roll ~pi (old body definition), runaway to -y 1.33 m in 1.3 s, GEOFENCE fault |
| `214549` | firmware altitude, 0.05 m | runaway to -y, physical roll +0.58 rad, cmd roll vs real roll correlation -0.99 |
| 03:46 | firmware altitude | `take_off REFUSED: already flying` (barometer >= 0.15 m on the floor) |
| 03:52, 03:57 | firmware altitude, 0.10 m | the flight controller **disarmed itself** 0.9 s / 3.7 s after `take_off` (no bag; flags unknown) |
| bag `223516` | firmware altitude, 0.10 m | no hand-off (barometer fell to -0.85 m), slid 2.2 m on the floor |
| bag `225633` | firmware altitude, 0.10 m | **rose 9.9 cm but no hand-off** (barometer -1.26 m): proof the barometer rule cannot work |
| bag `233200` | **odom**, 0.10 m | **hand-off at +1.22 s** (odom z 0.155 m), drifted 41 cm / 0.73 m/s before it; then the controller pushed ~95 deg off (old body definition) and it ran away |
| bag `234832` | odom, 0.05 m | rose only 2.8 cm (< 3 cm needed), no hand-off, slid 2 m |
| Gazebo test | odom, 0.08 m | `lift-off done at z=0.099 m (odom)`, hand-off, HOVER in 6.4 s, LAND: the odom rule works |
| bag `yaw_20261127_004952` | (no flight) | **new QTM body**: upright, a hand turn of 90 deg reads +89.1 deg about a vertical axis; nose along +x reads yaw +0.89 deg |
| bag `005456` | odom, 0.10 m | rose 5.4 cm, no hand-off, 111 cm in 1.2 s at 2.5 m/s; roll kick +2.55 rad/s, mocap roll +22 deg, flight controller ~0 deg |
| 27 Nov session (`magis-real`, no bag) | odom, 0.10 m | **clean hand-off** at z=0.147 m, drift only 3 cm (x=0.03, y=0.02) -- then **FCU disarmed itself 0.58 s later** (`FCU disarmed (land / failsafe / crash)`). New: the hand-off itself was fine this time; the failure moved to just after it. No bag recorded, so no attitude/accel data for this one; worth bagging the next attempt specifically to see what the FC's crash/failsafe flag was at that moment |

### The same numbers for every take-off bag

| bag | armed before TAKEOFF | FC altitude 1 s after ARM | FC roll at rest | IMU gravity tilt, \|a\| at rest | max rise | drift at +1.2 s | speed at +1.2 s | peak gyro roll rate (0–1 s) | max rotation (0–1.2 s) | hand-off |
|---|---|---|---|---|---|---|---|---|---|---|
| `223516` | 5.4 s | -0.54 m | -4.4 deg | -4.3 deg, 9.14 | 2.8 cm | 54 cm | 1.17 m/s | +1.25 rad/s | 15 deg | no |
| `225633` | 3.2 s | -1.26 m | -4.3 deg | -4.2 deg, 9.15 | 9.9 cm | 60 cm | 1.10 m/s | +1.26 rad/s | 10 deg | no (baro rule) |
| `233200` | 6.2 s | +1.07 m | -2.7 deg | -2.6 deg, 9.15 | 24.8 cm | 41 cm | 0.74 m/s | +0.37 rad/s | 9 deg | +1.22 s |
| `234832` | 3.8 s | +0.27 m | -4.1 deg | -4.0 deg, 9.16 | 2.8 cm | 46 cm | 1.07 m/s | +1.13 rad/s | 10 deg | no |
| `005456` | 3.3 s | -0.83 m | -4.0 deg | -3.9 deg, 9.14 | 5.4 cm | 111 cm | 2.50 m/s | +2.55 rad/s | 26 deg | no |

Throttle stick during the lift-off: 1660 us in every run, roll / pitch / yaw sticks 1500. Battery flags `low_battery`, `crash`,
`signal_loss` were false in every bag.

## 4. Findings

### F1. The controller is correct (verified)
* `velocity_loop.cpp` + `attitude.cpp` re-implemented in Python with the gains of `low_level_controller.yaml` and fed the logged state reproduce
  the logged `cmd_roll/pitch/yaw_rate` to **0.00 deg** in the sim run and all real runs.
* Sign conventions (pitch + = forward, roll + = right, yaw stick + = clockwise) hold on the real drone (yaw verified in `213458`).
* `magisros` passes `rpty` straight to the sticks (`rc_io.py`), no remapping.

### F2. The barometer (firmware altitude) is unusable indoors (verified, cause inferred)
* `/droneK/magisros/altitude` = MSP_ALTITUDE = `EstAlt` (barometer fused with the integrated accelerometer, `altitudehold.cpp`); no range sensor
  is defined in the PRIMUS targets.
* With the drone on the floor it moves by **0.3 to 1.8 m** as soon as the motors idle after `ARM`, with a **random sign** (-1.26 ... +1.07 m),
  and overshoots the other way for > 10 s after the motors stop.
* Consequences: lift-off detection on it fails (`225633`: rose 9.9 cm, no hand-off), false "already flying" refusals, and the firmware altitude
  hold (which turns the 1660 us stick into thrust) behaves differently every run.
* **Fixed for the hand-off:** the lift-off is now decided from the mocap z (`liftoff_source: odom`). Still affected: the firmware climb itself.

### F3. The old QTM body definition gave a wrong heading (fixed by redefining the body)
* Old body: roll ~pi at rest, and in `233200` the measured acceleration was rotated **+95...+111 deg** (best fit 85 deg) from the commanded one
  while the yaw changed 50 deg: a fixed rotation between the body frame and the nose -> the controller pushed sideways and outward.
* New body (since 06:15): upright (body z up +1.00), 90 deg hand turn = +89.1 deg about a vertical axis, nose along +x reads +0.9 deg.
  **Still to confirm in flight:** commanded vs measured direction near 0 deg after a hand-off.

### F4. A roll kick to the right at every spin-up (measured; cause open)
* Peak gyro roll rate in the first second: +1.25, +1.26, +0.37, +1.13, +2.55 rad/s; always positive (= right side down).
* `005456`: yaw rate -2.87 rad/s at +0.2 s, roll rate +1.2 / +1.4 rad/s at +0.4 / +0.5 s; integrated gyro roll 0–0.8 s = **+17.1 deg**;
  mocap roll +22.8 deg at +0.5 s, still +17.7 deg at +1.2 s.
* The drift direction in the drone's own frame is constant at **-70 to -77 deg** (right and a little forward): body-fixed.
* Candidates: a weaker motor / propeller on the right, a loose or damaged propeller, a poor motor or battery connection, an asymmetric payload,
  the landing gear on an uneven floor. Not decidable from the data.

### F5. The flight controller's attitude does not see the tilt (measured)
* `005456`: mocap roll +20...+22 deg and gyro integral +17 deg, while the flight controller reports **+4.2, +1.7, +1.6, +0.7, -0.4, -1.5 deg**.
* In flight the accelerometer measures the thrust along the body z (9–10 m/s^2), so an attitude filter that trusts it pulls the estimate to
  "level". The firmware applies the accelerometer correction while |a| is 72–133 % of 1 g (`imu.cpp`); the gyro weight is the CLI setting
  `gyro_cmpf_factor` (100–1000).
* The real tilt matches the measured sideways acceleration: g * tan(18 deg) ~ 3.2 m/s^2.
* In ANGLE mode the roll stick is an angle relative to that estimate, so to cancel a hidden +20 deg the controller must command -20 deg: its
  whole `max_tilt_deg`. That is why the commands saturated at -20 deg in `233200` and could not stop the drift.

### F6. The accelerometer is off at rest (measured)
* At rest, motors off: gravity tilt **-2.6 ... -4.3 deg** roll and **|a| = 9.14–9.16 m/s^2** (7 % below 9.81) in every bag; the flight
  controller's own roll at rest equals that tilt. Likely an old / bad accelerometer calibration.

### F7. Thrust margin is small (inferred)
* `234832`: 7.5 deg real tilt with 1.3 m/s^2 sideways and no climb -> thrust ~ weight. The drone floats 1–3 cm above the floor in ground effect
  and slides. With the same 1660 us stick and ~5 A, `233200` rose 25 cm and `234832` only 2.8 cm: the firmware altitude hold decides.

### Still open
* Why the flight controller disarmed itself at 03:52 and 03:57 (no bag of those runs).
* The cause of the roll kick (F4): drone 2 only, or every drone?
* The current value of `gyro_cmpf_factor` and of the accelerometer trims on drone 2.

## 5. What is already in place

| Change | Where | State |
|---|---|---|
| Lift-off decided from odom z (`liftoff_source odom`, height 0.10 m, tolerance 0.02 m, odom lost 1 s, timeout 10 s) | `magisros/node.py`, tests `control/magisros/magisros/test/test_liftoff.py` (7 pass), in `make test` | uncommitted |
| "Already flying" from odom (0.10 m above the floor z), barometer only as fallback | `node.py` | uncommitted |
| Start-up and `take_off` log lines say which height source runs and the numbers | `node.py` | uncommitted |
| New QTM body for drone 2 (upright, nose +x = yaw 0) | QTM | done by the operator |
| Debug targets, bag recording | `debug.mk` | pushed (`057ede1`); its figure tools were later replaced by `./docker/scripts/analyze.sh` |
| **2.4, simplified: cmd_pos take-off is now the ONLY path** (no `handoff_mode` toggle, no `at_lift` blind climb, no drift guard: there is nothing left to drift-guard against). `take_off` always publishes `cmd_pos` the instant it is accepted; the existing swarm controller (unchanged) holds x/y/yaw and climbs the whole way itself from the first tick. `_climb_to` and the 2.2 drift guard were removed outright rather than kept as an unused option (27 Nov, at the operator's request after comparing all three in Gazebo) | `magisros/node.py` (`request_takeoff`, `_watch_liftoff`), tests in `test_liftoff.py` (pass) | **implemented, uncommitted, validated in Gazebo twice (27 Nov): cmd_pos sent at take_off, "lift-off crossed" logged ~0.10 m, TAKING_OFF -> HOVER in 7.2 s (baseline-with-blind-climb was 7.6 s), pos err rms 0.02-0.10 m. NOT yet on a real drone** |

## 6. The solution

Two layers. The first removes the cause, the second makes the controller able to catch what remains.

**Layer 1 – the drone (hardware, firmware): removes the kick and the blind attitude.**
Find out whether the kick is drone 2 only (A/B test with another drone), fix the propellers / motors / balance, and calibrate the
accelerometer on a level surface. If the flight controller still does not see a tilt, raise `gyro_cmpf_factor` so its estimate trusts the gyro.

**Layer 2 – our software: never fly blind, give the controller control from the first moment, and let it see the real tilt.**
Pre-flight checks, a drift guard, the controller holding x/y/yaw from the start of the take-off (early hand-off), holding the current heading
during the take-off, and – if needed – correcting the tilt commands with the difference between the mocap attitude and the flight
controller's attitude.

## 7. Implementation plan

Each step: what, where, how it is tested, and when it counts as done. Steps of phase 1 need no code; phase 2 is code, validated in Gazebo first,
then on the real drone with a bag. Default behaviour stays as it is until a step is accepted (new behaviour behind a parameter).

### Phase 0 – measurement tool (do first, small)
**0.1 `make takeoff_metrics [BAG=..]`** (`tools/takeoff_metrics.py`, wrapper in `debug.mk`): prints the table of section 3 for any bag
(armed time, barometer jump, rest tilt and |a|, max rise, drift and speed at hand-off / +1.2 s, peak gyro roll rate, max rotation, hand-off
time, body-frame drift direction, commanded-vs-measured direction after the hand-off).
*Done when* it reproduces the five rows of section 3.

### Phase 1 – the drone (no code)
| Step | What | Pass criterion |
|---|---|---|
| 1.1 | **A/B test:** same procedure with drone 1, 3 or 4 (nose +x, level, `make bag`), then `make takeoff_metrics` | peak gyro roll < 0.6 rad/s, max rotation < 8 deg, drift at +1.2 s < 15 cm. Pass -> drone 2 hardware; fail -> firmware / setup (go to 1.4) |
| 1.2 | **Drone 2 hardware:** propellers (cracks, direction, tight), motors (wires, solder, mount, free spin), battery and connector (measure under load), symmetric payload, flat landing gear; swap the left and right propeller pairs and repeat | the kick disappears or moves with the swapped part |
| 1.3 | **Accelerometer calibration** on a level surface (Pluto app / configurator) | at rest: flight controller roll and pitch within +-1 deg, IMU \|a\| 9.7–9.9 m/s^2 |
| 1.4 | **Read the firmware settings** (CLI): `gyro_cmpf_factor`, `small_angle`, accelerometer trims; write them into this page | values recorded |
| 1.5 | Only if 1.1–1.3 leave the flight controller blind to a tilt: raise `gyro_cmpf_factor` step by step, re-test with a bag | flight controller roll follows the mocap roll within 3 deg during the first second |

### Phase 2 – software (in this order)
| Step | What | Where | Test | Done when |
|---|---|---|---|---|
| 2.1 | **Pre-flight checks in `take_off`:** refuse if the flight controller attitude at rest is more than `preflight_max_tilt` (2.5 deg) from level, if the mocap body is not upright (z up < 0.95), or if the heading is more than `preflight_max_yaw` (20 deg) from the controller's yaw target; the message says what to fix | `magisros/node.py` (+ the controller passes its yaw target, or a parameter) | unit tests (like `test_liftoff.py`), Gazebo | refuses a tilted / turned drone with a clear message; normal take-off unchanged |
| 2.2 | **Drift guard** was built, Gazebo-tested (hand-off at z=0.071 m instead of 0.12 m when forced, HOVER still reached), then **removed** on 27 Nov: superseded by making 2.4's cmd_pos hand-off the only path, which needs no guard (the controller has full x/y authority from the first tick, there is no blind phase left for anything to drift during) | — (deleted, `_climb_to` is gone) | — | superseded, see 2.4 |
| 2.3 | **Take-off heading = current heading:** during `TAKING_OFF` the yaw reference is the start yaw (no spin on the floor); in HOVER it turns slowly (`max_yaw_rate`) to `formation.yaw` | `mission_decision.cpp` (`setHold` with yaw), `high_level_controller.cpp`, a parameter `takeoff_yaw: hold\|formation` | Gazebo with the drone started at 90 deg | no yaw stick saturation during the take-off — **not started** (out of scope of the 2.2/2.4 fix below) |
| 2.4 | **cmd_pos hand-off, now the only take-off path** (no toggle): `magisros` publishes `cmd_pos` the instant `take_off` is accepted and never sets a climb stick; the existing swarm controller (unchanged) holds x0, y0, yaw from the first tick and climbs itself | `node.py` (+ mission side unchanged: ACTIVE on the hand-off) | unit tests pass; **Gazebo done twice** (27 Nov): cmd_pos sent immediately, logged "lift-off crossed at odom z ~0.10 m", TAKING_OFF -> HOVER in 7.2 s, pos err rms converged to 0.02-0.10 m; **still needs a real bag before trusting it on a drone** | drift at +1.2 s < 15 cm on the real drone, HOVER reached |
| 2.5 | **Attitude-offset compensation** (only if phase 1 does not fix F5): the controller subscribes to `/droneK/magisros/attitude`, computes `offset = attitude_fc - attitude_mocap` (low-pass ~2 Hz, sign convention measured from a bag with a hand-tilt test), and adds it to its roll / pitch commands (clamped +-10 deg, parameter `fc_attitude_compensation`, default off) | `subscriber.cpp`, `low_level_controller.cpp`, `attitude.cpp`, `low_level_controller.yaml` | replay of `005456` offline, Gazebo with an injected offset, real with a bag | the hidden tilt no longer saturates the commands; commanded vs measured direction < 15 deg |
| 2.6 | **(later) z without the barometer:** `z_mode: direct` exists in the controller, but `magisros` refuses `ANGLE` while armed (`command.py`); needs a safe armed ANGLE switch and a direct-throttle test | `command.py`, `low_level_controller.yaml` | Gazebo, tethered real test | climb follows the mocap z, independent of the barometer |

### Phase 3 – the test protocol (every real take-off)
1. Drone level, **nose along +x**, at the arena centre; check `localization/tools/mocap_yaw.py` reads yaw ~0, z up +1.
2. `ROS_DOMAIN_ID=<stack domain> make bag NAME=takeoff_<drone>_<n>` before `ARM`; `TAKEOFF 0.6` (the minimum since 1 Dec, `mission.takeoff_min_height`); hand on `KILL`; net or tether.
3. Afterwards: `make takeoff_metrics BAG=..` and `./docker/scripts/analyze.sh <experiment> <test>`; write the row into section 3.
4. **Accepted take-off:** hand-off in < 1.5 s, drift at the hand-off < 15 cm, peak gyro roll rate < 0.6 rad/s, HOVER reached, max distance from the
   start < 40 cm in the first 5 s.

### Phase 4 – the other drones
Same QTM body definition (level, nose +x, x forward / y left / z up), accelerometer calibration, A/B metrics, then multi-drone take-off.

## 7a. 27 Nov evening: real flight with the cmd_pos take-off (phase 2.4) — xy fixed, z oscillates

Flown for real (drone2, `real-mocap`), log `~/.magis/logs/real-mocap_20261127_100028/`, flight CSV
`flight_logs/20261127_043045/drone2.csv`. `cmd_pos` sent immediately on `take_off` (x=0.09, y=0.09, z=1.00) as designed.

* **xy: fixed.** x and y stayed within 0.06–0.12 m of the start for the whole 27 s climb — no drift at all, unlike every earlier
  real run in section 3. The early cmd_pos hand-off worked exactly as intended.
* **z: new problem.** Altitude climbed smoothly to about 0.5 m, then oscillated (~0.7–1.1 m, period roughly 1.5–2 s) for the
  rest of the flight without ever settling inside `initial_settle_pos_tol` (0.05 m); never reached `HOVER`. The operator
  disarmed manually at +27 s (`FCU disarmed (land / failsafe / crash)` in the magisros log) rather than wait for
  `takeoff_timeout` (30 s) — but **`LAND` was refused** at that point because the swarm state was never `HOVER` ("LAND needs
  HOVER"), forcing a raw disarm instead of a controlled descent.
* **Root cause (code, not tuning data):** `velocity_loop.cpp`'s z velocity setpoint was a bare `pos_kp_z * err.z()` — no
  damping term at all. x/y has a full velocity PID cascade (fast actuator: attitude/ANGLE mode); z in `z_mode: althold` has
  no inner loop, the climb-rate request goes straight to the firmware's own barometer-based ALTHOLD (`thrust.cpp altHold`,
  a slow, unseen actuator). A plain P gain around a laggy actuator is a standard oscillation recipe.
* **Fixes (uncommitted, same session):**
  1. `landCommand` no longer requires `state_ == HOVER`; it lands any drone that is `HOVER` or `TAKING_OFF` at once, and
     `LAND` is now in the "urgent" command set (never queued behind a formation/wave). Verified in Gazebo: `LAND` 1.5 s into
     a climb goes `TAKING_OFF -> LANDING -> LANDED` immediately.
  2. Added `pos_kd_z` (0.6, unitless): `vel_sp.z() = pos_kp_z * err.z() - pos_kd_z * state.velocity.z()`, damping the z
     request with the actual measured climb rate. Starting value, **not tuned on a real flight yet** — Gazebo's SITL
     althold has much less lag than the real firmware, so it never reproduced the oscillation and cannot validate the fix,
     only confirm no regression (Gazebo: TAKING_OFF -> HOVER in 8.3 s, same ~0.02-0.03 m settled tracking as before).
* **Still needed:** a real flight with `make bag` to see whether `pos_kd_z 0.6` actually damps the real oscillation, and to
  retune it if not (raise for more damping / lower `pos_kp_z` too if still marginal).

## 8. Rules learned (do not repeat)
* Never decide anything from the firmware altitude indoors (lift-off, "flying", landing): use the mocap z.
* Do not lower `liftoff_height` below ~0.08 m: a rocking drone raises its body origin by up to 2.7 cm without flying (`223516`).
* Record bags on the stack's domain (21 for `swarm_up.sh`, 0 for a hand-started `make mocap`): wrong domain = empty bag.
* Define every QTM body level with the nose along +x; check with `localization/tools/mocap_yaw.py` (yaw ~0, z up +1) before flying.
* Take off soon after `ARM` (the barometer drifts while the motors idle).
* `magisros` runs from `~/drona/pro/interiit_ariitk_drona_aviation`; the older clone `~/drona/interiit_ariitk_drona_aviation` still has the
  barometer lift-off. The start-up log line says which code runs.

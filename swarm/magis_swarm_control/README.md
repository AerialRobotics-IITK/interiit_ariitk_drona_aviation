# magis_swarm_control: how to run it

One ROS 2 node (`swarm_control_node`) flies the whole swarm. This page lists every command and the terminal it
runs in. All commands run from the repository root: `cd <the repository root>`.

Terminals used:

| Name | What it is |
|---|---|
| **T1** | Gazebo and the drones (stays open) |
| **T2** | the controller (stays open, prints the log) |
| **T3** | where you type commands to the swarm |

## 1. Build (host terminal, once and after every code change)

```bash
make build
```

## 2. Start the simulation (T1)

```bash
./docker/scripts/swarm_up.sh gazebo_camera 1,2,3,4     # Gazebo + room + camera + detector, the drones, ekf_fusion; wait for the green READY bar
```

Odometry comes from the camera + ekf_fusion, never from Gazebo ground truth. The single steps (`make camera`, `make drones`, ...) are not
commands any more: only `./docker/scripts/swarm_up.sh` starts them.

## 3. Start the controller (T2)

```bash
./docker/scripts/swarm_controller.sh
```

Expect `INIT -> PREFLIGHT` and all drones `READY_DISARMED`. Restart it after every `make build`.
Do not press Ctrl-C here until the test is over: it stops the controller.

## 4. Send commands (T3)

```bash
make dev
```

Then, inside T3, define a helper once:

```bash
cmd() { ros2 topic pub --once /swarm/command std_msgs/msg/String "{data: '$1'}"; }
```

Commands (the reply prints in **T2**, not in T3):

| Type in T3 | What it does | When it works |
|---|---|---|
| `cmd STATUS` | table of all drones | any time |
| `cmd ARM` | arm all drones | PREFLIGHT |
| `cmd TAKEOFF` | take off to `takeoff_height` (1.0 m) | ARMED |
| `cmd "TAKEOFF 1.2"` | take off to 1.2 m; accepted from `mission.takeoff_min_height` (0.60 m) up to 1.25 m (the start of the ceiling force field) | ARMED |
| `cmd "FORMATION 4 circle"` | form a circle with 4 drones, then back to HOVER | HOVER |
| `cmd "FORMATION 4 circle 0.4"` | the same with a ring of radius 0.4 m (neighbour spacing 2 r sin(pi/n) instead of `formation.spacing`); refused when the drones would be closer than the planner allows or the ring leaves the arena | HOVER |
| `cmd "FORMATION 3 line 0.6 [45]"` | a line with neighbours 0.6 m apart (centre to centre) instead of `formation.spacing`; the optional angle (deg from +x, counter-clockwise: 0 = along x, 90 = along y) replaces `line_axis` + `theta` (`line 0 45` = default gap at 45 deg); refused when the drones would be closer than the planner allows (`drone_diameter + min_gap + ds`) or an end of the line leaves the arena | HOVER |
| `cmd "FORMATION 4 line"` | form a line with 4 drones, along the axis set by `formation.line_axis` (default `x_axis`; or `y_axis`), then back to HOVER | HOVER |
| `cmd WAVE` | wave of the formation: linear = drones bob up and down in turn (needs the line), circular = the ring turns around its centre while the drones bob up and down (needs the circle formation; `wave.circle_mode`: `rotate_once` = one lap over the wave time, `continuous` = the ring equations X_i = Cx + R cos(omega t + 2 pi/N (i-1)), Y_i likewise, Z_i = z0 + A sin((N/2) omega t - phz (i-1)) with omega = `ring_omega` (pi/6), A = `ring_amplitude`, phz = `z_phase_step` (pi), R and C from the formation (R <= `ring_max_radius` 1.5 m, A <= `ring_max_amplitude` 1.0 m, drones evenly spaced), `ring_laps` laps with min-jerk speed ramps; details in `config/wave_parameters.yaml`); the type follows the existing formation (made with `FORMATION`), it is not set in a config file; without one it says `no existing formation` and does not run | HOVER |
| `cmd "WAVE bob [height] [s/cycle] [cycles]"` | ONE drone alone: smooth up and down (section 12) | HOVER, one drone in the air |
| `cmd "WAVE k [v]"` | the formation wave with a shape factor k and a speed factor v (both 1 when left out). Line: phase step between neighbours k times the yaml one (`phase_step`, or 2 pi / n; `WAVE 2` = two crests along the line), period `wave.period / v` (`WAVE 1 1.5` = 1.5x faster; refused above `max_speed`). Circle (continuous): omega_z = k (N/2) omega, ring speed v x the fastest the drones follow. Refused on the rotate_once circle | HOVER |
| `cmd "WAVE circle [radius] [s/lap] [laps]"` | ONE drone alone: horizontal circle (section 12) | HOVER, one drone in the air |
| `cmd STOP` | stop a running formation (drones hold where they are) or a wave (it ends smoothly), then HOVER | during a formation or wave |

A formation typed while another one runs is queued and runs after HOVER. Shapes: `circle`, `line` only.
`cmd LAND` lands all drones in any flying state (take-off, hover, formation, wave: a running formation or wave is stopped first). `cmd "KILL 2"` disarms drone 2 at once, `cmd KILL` disarms all (works in any state).

Wave tests: `cmd "FORMATION 4 line"`, wait for `HOVER`, then `cmd WAVE` (linear wave); `cmd "FORMATION 4 circle"`, wait for `HOVER`, then `cmd WAVE` (circular wave). `cmd WAVE` with no formation made yet is refused: `no existing formation`.

Test order: `cmd STATUS`, `cmd ARM`, wait for `ARMED`, `cmd TAKEOFF`, wait for `HOVER`, then `cmd "FORMATION 4 line"`, wait for `HOVER`, then `cmd "FORMATION 4 circle"`.
End a flight with `cmd LAND`, wait for `LANDED`, then step 6.

## 5. Look at what the drones do (T3, optional)

```bash
ros2 topic echo /drone1/odom --once
ros2 topic echo /drone1/magisros/state --once
ros2 topic echo /drone1/rpty
```

## 6. Stop

1. In T2: press **Ctrl-C** (stops the controller; the flight log is saved).
2. In the host terminal:
   ```bash
   make stop
   ```
   The flight log CSV files are in the newest folder `logs/<simulation|hardware>/flight/<date_time>/`. Graphs of a recorded test: `./docker/scripts/analyze.sh` (root README).

## 7. Typing commands directly (optional)

`ros2 launch` does not pass the keyboard to the node. To type `ARM` straight into the controller window, run the
node alone in T2 instead of the launch command:

```bash
make dev
C=install/magis_config/share/magis_config
ros2 run magis_swarm_control swarm_control_node --ros-args -p use_sim_time:=true \
  --params-file $C/swarm/mission.yaml \
  --params-file $C/swarm/high_level_controller.yaml \
  --params-file $C/swarm/wave_parameters.yaml \
  --params-file $C/safety/safety.yaml \
  --params-file $C/safety/arena.yaml \
  --params-file $C/control/low_level_controller.yaml
```

## 8. All settings live in `config/` (the ROS package `magis_config`)

The node has no built-in defaults: every number is in the repository folder `config/` (`swarm/mission.yaml`, `swarm/high_level_controller.yaml`,
`swarm/wave_parameters.yaml`, `safety/safety.yaml`, `safety/arena.yaml`, `control/low_level_controller.yaml`). A missing key stops the node and lists the key.
Change a value in the YAML, then run `make build` (the package `magis_config` installs the files to `install/magis_config/share/magis_config/`;
or use `profile:=/path/extra.yaml` on the launch command).
The simulation (`gazebo_camera`) lays `control/low_level_controller_gazebo.yaml` over the low level file with exactly this `profile:=` (`make controller`
passes it): the simulated drone climbs about three times faster per stick step than the real ones, so `stick_per_mps_z` is smaller there (a real flight never
reads that file; `analyze.py` applies it to `gazebo_camera` runs).

### Yaw: the `yaw_lock` switch (`config/control/low_level_controller.yaml`)

```yaml
low_level:
  yaw_lock: true   # true = yaw locked, false = yaw unlocked
  yaw_lock_heading_deg: 0.0   # the world heading every drone holds when locked (0 = nose along +x)
```

| `yaw_lock` | What the controller does with yaw | Log line at take-off |
|---|---|---|
| `true` (default) | **Locked.** From the take-off hand-off on, EVERY drone holds the same world heading `yaw_lock_heading_deg` (0 = nose along +x) for the whole flight: take-off, hover, formations, waves, `GOTO`, landing. A drone put down at another heading turns there at `max_yaw_rate` right after the hand-off; afterwards `yaw_kp` only corrects drift. | `drone2: yaw locked at 0 deg (nose along +x), now at 3 deg` |
| `false` | **Unlocked.** No yaw control at all: the yaw stick stays at 1500 and the firmware's own heading hold applies, which drifts. | `drone2: yaw unlocked: no yaw control, yaw stick centred` |

* `formation.yaw` (`high_level_controller.yaml`) is not used in either case.
* Roll and pitch are always computed in each drone's own heading frame from the measured yaw, so position control works at any heading.
  A wrong yaw in the odometry (e.g. a flipped marker) still spoils x/y control, locked or not.
* A drone whose controller is released and taken over again in flight turns back to `yaw_lock_heading_deg`.
* During take-off the turn starts only `yaw_lock_start_height` (0.5 m) above the take-off spot; below it the yaw stick stays centred.
* In the flight log CSV, `cmd_yaw_deg` is the heading actually held (unlocked: the measured one); `yaw_d` still shows `formation.yaw`.
* Gazebo check (1 Dec 2026, 3 drones spawned at 0 / 90 / -135 deg, take-off to 1 m, 20 s hover, land): locked, every drone stayed
  within 0.5 deg of its start heading; unlocked, two drones drifted 21 and 23 deg in about 45 s.

---

# Reference

## 9. Operator commands

Sent on `/swarm/command` (`std_msgs/String`, as in section 4), typed on stdin when the node runs with `ros2 run`
(section 7), or listed under `mission.script` in `config/swarm/mission.yaml` (`mission.script_enabled: true`, each entry
`"<COMMAND>"`, no times). Script steps run in order and each one starts only when the previous one is finished: ARM waits
for PREFLIGHT, TAKEOFF for ARMED, FORMATION / WAVE / LAND for HOVER (STOP, KILL, STATUS run at once). If a step is
refused the swarm state does not change, and the script stops with an error. A bad line is printed as an error and dropped, never thrown. Words are not case sensitive.

| Command | What it does | Works in |
|---|---|---|
| `ARM` | arms every drone (all must be `READY_DISARMED`); any failure or `arm_timeout` disarms all and returns to PREFLIGHT | PREFLIGHT |
| `TAKEOFF [h]` | every drone takes off to `h` metres (default `mission.takeoff_height`), then holds: ARMED -> TAKING_OFF -> HOVER. After magisros' hand-off (`cmd_pos`) the high level flies the climb as a minimum-jerk move from the measured position to `(x0, y0, h)` (`takeoff` in `high_level_controller.yaml`: `speed_z` 0.50 m/s, `speed_xy` 0.50 m/s, `accel_z` 1.00, `accel_xy` 0.50 m/s2; duration = the longest of `1.875 L / speed`, `sqrt(5.7735 L / accel)` and 1 s, about 3.4 s for 1 m) and sends position, velocity and acceleration feed-forward every tick. The reference carries speed caps (`ReferencePoint.max_vel_xy` / `max_vel_z`, 0 = none) that the velocity loop applies on top of `low_level.max_vel_xy` / `max_vel_z`, so the climb never asks for more than 0.5 m/s. At the end the target is the hold point; `setHold` (F1 hold, `STOP`) ends the climb. Limit: in althold mode the throttle stick is clamped to 1150..1980 us (about +0.30 m/s requested), so the real climb rate can stay below 0.5 m/s and the drone lags the reference | ARMED |
| `FORMATION <n> circle [radius]` | the first `n` hovering drones form a circle (centre, spacing, theta from `high_level_controller.yaml`; a radius in m replaces the spacing), then back to HOVER | HOVER |
| `FORMATION <n> line [gap] [angle]` | same, as a line along `formation.line_axis` (`x_axis` by default, `y_axis` also possible; `theta` rotates it); a gap in m (centre to centre) replaces the spacing, an angle in deg from +x replaces `line_axis` + `theta` | HOVER |
| `WAVE` | runs the wave that fits the existing formation (circle -> circular wave, line -> linear wave; no arguments, the values are in `wave_parameters.yaml`), then back to HOVER. With no existing formation it logs `no existing formation` and does not run | HOVER |
| `WAVE bob [height] [s/cycle] [cycles]`, `WAVE circle [radius] [s/lap] [laps]` | one drone alone, no formation (section 12) | HOVER, exactly one drone in the air |
| `STOP` | formation: the movers hold where they are. Wave: it stops smoothly (the amplitude ramps down). Then HOVER. Shown as `STOPPED by operator`, not as an error | FORMATION_MAKING_* , WAVE |
| `LAND` | lands every flying drone (controlled descent from where it is); a running formation or wave is stopped first: -> LANDING -> LANDED | any flying state |
| `GOTO <drone> <x> <y> <z>` or `GOTO <a> <b>` | test command: one hovering drone flies to the point, or to where drone `b` is. The high level plans a minimum-jerk move from the drone's hold point (duration = the longest of `1.875 L / go_to.speed`, `sqrt(5.7735 L / go_to.accel)` and 1 s; `go_to` in `high_level_controller.yaml`, 0.40 m/s and 0.40 m/s2) and sends position, velocity and acceleration feed-forward every tick; at the end the point is the hold point. A target outside the arena in z is refused, so is a second GOTO while one runs; `STOP` or any new hold point ends it. Every safety limit stays active (use it to test the collision filter and its retreat) | HOVER |
| `KILL [id]` | emergency stop: disarms drone `id` (the number in its name, e.g. `KILL 2`), or all drones without an id  | any time |
| `STATUS` | prints the swarm state and a table of all drones; not a state change | any time |

Other commands that arrive during a formation or a wave are queued and run once the swarm is back in HOVER (the queue
is listed in the status blocks). `STOP`, `KILL` and `STATUS` are never queued. Shapes other than `circle` and `line`
are refused as an unknown shape. 

## 10. Swarm and drone states

Swarm (`SwarmState`, owned by `MissionDecision`). HOVER is the hub: after a formation or a wave the drones hold for
`mission.command_hold` seconds and the swarm returns to HOVER by itself.

```
INIT --(every drone connected)--> PREFLIGHT --(ARM)--> ARMING --(all armed)--> ARMED --(TAKEOFF)--> TAKING_OFF --(steady at h)--> HOVER
                                      ^                   |
                                      +---(arm failed / arm_timeout: disarm all)

                    +--(FORMATION n circle)--> FORMATION_MAKING_CIRCLE --+
                    +--(FORMATION n line)----> FORMATION_MAKING_LINEAR --+
          HOVER <---+--(WAVE)-----------------> WAVE ------------------+  (each returns to HOVER)
            |
            +--(LAND, any flying state)--> LANDING --(all disarmed / land_timeout)--> LANDED
```

Step by step with every key: [docs/PLAN_EXECUTION.md](docs/PLAN_EXECUTION.md). Inside FORMATION_MAKING_*: PLANNING (worker thread) -> for each move group PRECHECK -> FLY_MOVE_GROUP -> SETTLE -> HOLD
(SETTLE and HOLD pass when, over `hover_hold_time` / `command_hold`, every drone's MEAN distance to its target is within `settle_tol` and
no sample is farther than `settle_peak_tol`: a drone bobbing a few cm around its slot no longer blocks them; `test/formation_settle_test.cpp`)
(`command_hold`) -> HOVER. A refused plan or too many replans (`max_replans`) goes straight back to HOVER.
A SETTLE that is not passed after `settle_timeout` (30 s) ends the formation with an issue naming the drones and their errors; every
participant holds where it is (pulled into the clear camera view) and the swarm returns to HOVER. Level 3 never parks a drone at a
`planner.park_spots` entry outside the clear camera view at the parking height (the mission clears those spots in the request,
`test/park_spots_test.cpp`): the view's force field would hold it off and SETTLE would wait for ever (2 Dec 2026). A drone that was parked stays in the parking layer when SETTLE times out; the warning names it.
(with `planner.overlap_enabled` a move group starts while the one before it still flies, as soon as every earlier mover it conflicts with is `planner.release_margin` past the conflict zone, at most `W_max` movers in the air; each group has its own progress; the SETTLE then covers all of them)
Inside WAVE: CHECK (a line for `linear`, a circle for `circular`; failure logs `not in the expected formation`) ->
RUNNING -> HOLD (`command_hold`) -> HOVER.

Drone (`FlightState`, one per drone). The drone states mirror the swarm ones:

```
DISCONNECTED -(connected)-> NOT_READY -(ok_to_arm, inside arena, odom fresh)-> READY_DISARMED -(ARM)-> READY_ARMED
READY_ARMED -(TAKEOFF)-> TAKING_OFF -(steady at h)-> HOVER
HOVER <-> FORMATION_MAKING_CIRCLE | FORMATION_MAKING_LINEAR | WAVE          HOVER -(LAND)-> LANDING -> LANDED
```

Controller per drone: `IDLE` (magisros holds the sticks) or `ACTIVE` (this node sends `rpty`); on ACTIVE -> IDLE the node
sends one all-zero `rpty`. Faults :
- **Camera cone** (`safety.camera_cone`): the overhead camera sees a cone with its base circle (`base_radius` 4 m at `base_z`) on the floor and its vertex (radius 0) at `apex_z` (3 m) over the centre of the arena. A drone's velocity setpoint is limited so it can always stop `stop_margin` inside the surface; outside the cone it is a CAMERA_CONE fault (F1).
- **Camera view geofence** (`safety.camera_view` in `config/safety/safety.yaml`, full description in `safety/magis_safety/docs/GEOFENCE.md`; on by default): the real field of view of the camera the EKF flies with, as a rectangle at the
  drone's own height (the picture shrunk by `margin_px`; the controller step (`./docker/scripts/swarm_controller.sh`) hands the profile's `cameras_file` to the launch file, which writes the
  pose and intrinsics into the node's parameters; no camera file = the measure is OFF and the node says so). It acts on the velocity setpoint of every
  ACTIVE drone in every state (HOVER, formation, wave, GOTO), so the mission simply carries on while a drone is held inside:
  (1) a **backward force field** pushes the setpoint back in, from `field_width` inside the edge, up to `push_speed` at the edge; (2) a **hard wall**
  stops the drone `stop_margin` inside the edge (the outward speed is cut so it can always stop; closer or outside it is pushed back in);
  (3) a drone **outside the usable view for `outside_return_after` s** (1 s: the field failed, wind, a bad estimate) has its horizontal setpoint
  overridden to fly to `origin` (x y, its own height kept) at `return_speed`, then the mission has it back (or after 30 s). A drone with a stale
  odometry is not acted on. A target outside the view (GOTO, a formation slot) is never reached: the drone waits at the wall. Logged as `[SAFETY] camera view: ...`.
  The geometry and the three behaviours are unit tested: `make test` (`test/camera_view_test.cpp`).
  Targets are kept out of that field too (`safety/view_fit.hpp`, `test/view_fit_test.cpp`): the **take-off hold point** (x0, y0, h) is moved
  inward to `field_width` deep when the drone was put down near the edge (`WARN droneK: take-off spot ... hold point moved N cm inward`);
  the **SPREAD** stage never pushes a drone toward the edge; a **FORMATION** whose slot lies less than `field_width` inside the view at the
  formation height is refused before anything flies, naming the line angles (or a smaller circle radius) that fit, e.g.
  `FORMATION refused: 2 slot(s) closer than field_width 0.35 m ...; fits at 0, 15, 165 deg from +x, e.g. FORMATION 4 line 0.50 0`.
  Without a camera pose (mocap) nothing is checked.
- **Camera-view ceiling** (`safety.camera_view.ceiling`, 2 Dec 2026): the top of the view, `z` 1.60 m (never closer than
  `min_below_camera` 1.0 m to the camera). From `z - field_width` (1.25 m) a downward speed pushes the drone back, the upward speed is
  cut so that it stops `stop_margin` (0.10 m) below the ceiling, and above the ceiling the drone is pushed down. A drone above the ceiling
  for `above_ceiling.persist_time` (1.0 s) gets the fault `ABOVE_CEILING` and lands at once, as for `LOW_BATTERY`. `TAKEOFF` above
  1.25 m is refused and `planner.z_max` is 1.25 m. Unit tests: `CameraViewCeiling.*` in `test/camera_view_test.cpp`.
- **Take-off planning** (`safety.takeoff_stagger`, `safety/magis_safety/` `takeoff_stagger.{hpp,cpp}`, `test/takeoff_stagger_test.cpp`):
  two drones closer than `min_gap_xy` (0.40 m, XY) on the floor never lift off in the same wave. With `mode: shift_early` (default since
  2 Dec 2026) the whole take-off is planned once at `TAKEOFF` and logged as a table: every wave except the last climbs at its spot to
  `side_height` (0.40 m), moves sideways along a line found by ray casting to a point inside the clear view, at least `min_gap_xy` from
  every final point and `max(min_gap_xy, downwash_radius)` from the climb of every later drone, and then climbs to `h`. The last wave
  (the largest; ties go to the drones nearest the camera centre) climbs straight up. The next wave is released when every launched drone
  is within `release_xy_tol` (0.10 m) of its point at its side height. When no wave order has a plan within `plan_time_budget` (2 s),
  the controller logs a warning and uses `mode: shift_late`, which plans each later wave just before it lifts off.
- **F1_FALLBACK** (odom lost, link lost, geofence (including the ceiling), outside the camera cone, low battery, crash, signal loss, disarmed in the air): the
  drone's controller goes IDLE; if the cause is still there after `safety.fault_handling.fault_persist_time` the drone lands. With
  `safety.fault_handling.fault_response: land_drone` the others carry on, with `swarm_hover` everyone hovers. In a circular wave the
  faulty drone lands at once.
  If the cause clears in time, the drone goes back to the reference it had when the fault started (z always, x/y if it drifted
  at most `safety.fault_handling.fault_return_max_xy` = 0.30 m, else x/y stay), not where the firmware let it drift (`mission/fault_hold.hpp`).
- **F2_EMERGENCY_STOP**: `KILL [id]`, disarm at once.

## 11. Status blocks

Every swarm state prints a block when it starts and another when it ends (one function, `MissionDecision::changeState`),
next to the `[FSM] from -> to (caller)` line. `t` counts seconds from the controller's first tick (and restarts if the
Gazebo clock is reset).

```
[STATE] >>> FORMATION_MAKING_CIRCLE STARTED   t=63.20 s
        previous state : HOVER  ended OK
        drones         : drone1 FORMATION_MAKING_CIRCLE | drone2 ... | drone3 ... | drone4 ...
        issues         : none

[STATE] <<< FORMATION_MAKING_CIRCLE ENDED     t=79.45 s  (16.3 s)
        result         : OK        (or: ISSUES: <list>, or: STOPPED by operator (STOP command))
        next state     : HOVER
        drones         : drone1 HOVER | ...
```

LANDED never ends, so it prints only its start block. Issues are real problems (a refused command, an arm failure, a
refused plan, a failed wave check, a timeout such as `settle_timeout`); a `STOP` typed by the operator is not one, and neither is a
queued command (it is listed on the `queued` line, and the same command typed twice in a row is queued once; "the same" counts every field, `GOTO 1 ..` and `GOTO 2 ..` are two commands (`test/command_queue_test.cpp`)).

## 12. Waves

The wave follows the **existing formation**: the mission remembers the formation of the last `FORMATION` that completed OK
(circle or line, with its drones), and `WAVE` runs the matching wave on exactly those drones. The formation is forgotten when
the drones leave it: the first move group of a new formation, `STOP` or an abort of a formation, `TAKEOFF`, `LAND`, or a
participant that faults, is killed or lands. A wave does not clear it (the drones come back to the same points), and neither
does a plan that was refused before any drone moved. With no existing formation `WAVE` logs
`ERROR WAVE refused: no existing formation (make one first with FORMATION <n> circle|line)`, stays in HOVER and counts it as an
issue of the running state.

- **linear:** the drones are in a line (`line_tol`). Each one bobs in z: `z_j = z_j0 + a(t) sin(2 pi t / period - j phase_step)`,
  x and y fixed; the amplitude ramps up and down with a min-jerk curve and ends at 0.
- **circular:** the drones are on the circle formation (`circle_tol`). Two parts run together: the ring turns
  counter-clockwise around its centre (`laps` whole laps in the wave time, minimum-jerk, so the drones start from rest
  and stop on their start points; the wave time `lap_time = 2 ramp_time + cycles period` is one number for the bob and the rotation,
  there is no separate lap time key, so both end together), and the drones bob with the same vertical sine as the linear wave (ordered by
  angle). `STOP` ramps the amplitude down and finishes the current lap smoothly (never reversing). `phase_step: 0`
  (default) = automatic `2 pi / n` (n = drones in the wave, both wave types), so the bob travels exactly once around the ring.
- Linear is refused when `2 pi A / period` is above `wave.max_speed`; circular when the combined peak speed
  `sqrt((1.875 r 2 pi laps / lap_time)^2 + (2 pi A / period)^2)` is. The type is not chosen: it follows the existing formation
  (see below).

### One drone alone: `WAVE bob`, `WAVE circle`

No formation; refused unless exactly one drone is airborne and it hovers, controlled, healthy, with fresh odometry. Values not typed come
from `wave_parameters.yaml`. Both start from the commanded hover point and end on it.

- **bob:** the linear wave with one drone (`amplitude`, `period`, `cycles`, `ramp_time`; typed values replace the first three).
- **circle** (`wave/solo_circle.*`): centre one radius from the hover point toward `formation.centre` (closer than 5 cm: toward -x),
  counter-clockwise, z and yaw fixed. Turning speed 0 -> `2 pi / lap_time` over `ramp_time` (min-jerk), constant, back to 0:
  `laps * lap_time + ramp_time` in total. `STOP` ends at the first lap whose slow-down has not begun yet. Position and velocity are fed
  forward (no centripetal acceleration, like every reference here). A fault lands the drone at once (as in the circular formation wave).
- Refused: peak speed `2 pi size / time` above `wave.max_speed`, radius below `wave.solo.min_radius`, time below `wave.solo.min_period`,
  or any point of the path outside the arena.

If every drone of a wave faults or is killed, the wave ends at once.

## 13. Odometry, launch arguments and stdin

- The odometry is whatever `/droneK/odom` carries: camera + ekf_fusion in the gazebo-camera and real-camera profiles, the lab mocap in real-mocap (`drone_odom_publisher`). The simulator's ground truth is not used.
- Launch arguments (`""` means "use the YAML"): `count`, `use_sim_time`, `z_mode` (`althold` | `direct`; DIRECT needs a
  magisros that accepts `set_mode ANGLE` in flight, so it stays `althold`), `formation` (`circle` | `line`), `wave`
  (`linear` | `circular`), `h` (take-off and formation height), `profile` (an extra YAML layered on top), `bag`
  (`true` records the tracking and state topics with `ros2 bag`).
- `ros2 launch` does not pass the keyboard to the node: send commands on `/swarm/command` (section 4). Type them directly
  only when the node runs with `ros2 run` (section 7).
- magisros: `rpty_timeout` is 0.5 s by default: when `rpty` stops arriving the sticks centre and the altitude hold keeps the drone level. The link side (`fcu.py`) reads with a 0.25 s timeout and waits 0.25 s before it reconnects.

## 14. Flight log and graphs

While a drone's controller is ACTIVE the node writes one CSV row per 50 Hz tick to `logs/<simulation|hardware>/flight/<date_time>/drone<K>.csv`
(keys `debug.flight_log_enabled` and `debug.flight_log_dir` in `config/swarm/mission.yaml`; `./docker/scripts/swarm_controller.sh` sets the folder
with the launch argument `flight_log_dir:=` from the profile: `simulation` for gazebo_camera, `hardware` for the others). `logs/` is not in git. The
terminal also prints a `[TRACK] droneK pos err rms ... max ...` line every `debug.tracking_log_period` seconds.
Graphs are made from the recording of a test with `./docker/scripts/analyze.sh <experiment> [test]` (root `docs/SCRIPTS_USAGE.md`, section 7).

## 15. File map

The controller is four colcon packages with the same include path `magis_swarm_control/<group>/...`; the three libraries are
static, plain C++17 + Eigen (a CMake guard fails on any ROS include), and exported as `magis_swarm_common::magis_swarm_common`,
`magis_low_level::magis_low_level`, `magis_safety::magis_safety`. Dependencies: common <- low_level, safety <- swarm_control.

```
swarm/magis_swarm_common/       utils: utils (structs, parameters, validate), mission_types (states, commands), math_utils
control/magis_low_level/        low_level_controller, velocity_loop, attitude, thrust (the old Cascade)
|   +-- test/yaw_lock_test.cpp    gtest of low_level.yaw_lock (make test)
|   +-- docs/results/             tuning plots of the low-level controller
safety/magis_safety/            safety_monitor (faults), separation_checker (pair margin, precheck, freeze), camera_view (geofence),
|                               retreat, start_spread, takeoff_stagger, view_fit, collision_filter
|   +-- test/                     camera_view_test, start_spread_test, retreat_test, takeoff_stagger_test (make test)
|   +-- docs/GEOFENCE.md          the camera-view geofence
swarm/magis_swarm_control/      this package
+-- CMakeLists.txt, package.xml
+-- launch/    swarm_control.launch.py    merges the YAMLs of magis_config + overrides into ONE parameter dict (Foxy workaround); reads the camera pose for the geofence
+-- docs/      PLAN_EXECUTION.md (formation plans)
+-- scripts/   ring_wave_3d.py
+-- test/      fault_hold_test, view_fit_test, formation_settle_test, park_spots_test, command_queue_test (make test)
+-- include/magis_swarm_control/  and  src/  (one .cpp per header, same sub-folders)
|   +-- mission/                  mission_decision: swarm + drone state machines, status blocks, command queue
|   +-- high_level_controller/    high_level_controller (holds, picks one reference per drone)
|   |   +-- formation_transition/ planning (shapes, Hungarian + Murty, L1-L4 paths), trajectory (min-jerk), formation_check
|   |   +-- wave/                 linear_wave, circular_wave
|   +-- ros/                      swarm_control_node (50 Hz controlTick), params, subscriber, publisher
+-- src/main.cpp                  node entry point (2-thread executor)
config/                         (the package magis_config) swarm/ control/ safety/ ... the YAMLs of section 8
```

The core (`magis_swarm_core` plus the three libraries above) is plain C++17 + Eigen and does not link ROS; only `ros/` does (`magis_swarm_ros`). Each tick runs
in this order: snapshot -> action results -> commands -> safety -> mission -> high level -> low level -> sticks and service
calls -> record and log. Planning runs on a worker thread and service calls are asynchronous, so the tick never blocks.

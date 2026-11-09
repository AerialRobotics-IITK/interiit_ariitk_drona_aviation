# magis_control

Position and velocity setpoint controller for MagisV2 / Pluto drones. You publish a `Twist`; it
flies the drone by writing `/droneK/rpty` (via [magisros](../magisros)), closing the loop on
`/droneK/odom` (Gazebo truth in `make sim_without_cam`, the overhead camera + AprilTags in `make sim_with_camera` and with
`make real ODOM=apriltag`, mocap otherwise). With camera odometry (23-30 Hz) keep `odom_timeout` (0.3 s) in mind: a drone the
camera does not see for that long gets its sticks released.

## Architecture

The reference multicopter architecture (position P, velocity PID, acceleration + yaw to
attitude, angle P, rate PID, mixer) is split where the firmware starts. MagisV2 already runs
the angle P, the angular-rate PID and the mixer (and an altitude hold) at 250 Hz / 1 kHz, and
only accepts sticks, so this package is the **outer half**, in the inertial frame:

```
 cmd_pos (Twist) ─► position P ─┐
                                ├─► velocity sp ─► velocity PID ─► accel sp (world, jerk limited)
 cmd_vel (Twist) ───────────────┘        ▲ odom                          │ rotate by yaw
                                                                          ▼
                              tilt = atan(a/g), clamp ─► roll/pitch stick (µs) ┐
 yaw P / yaw rate ─────────────────────────────────────► yaw stick (µs)        ├─► /droneK/rpty ─► firmware
 z: P / climb rate ────────────────────────────────────► throttle stick (µs)   ┘  (angle, rate, mixer, alt hold)
```

Differences from the textbook diagram, and why:

- **Stops at sticks, not thrust and body rates.** The firmware has no attitude or thrust input;
  tilt maps to a stick value through the measured map (`stick_per_deg`).
- **Vertical axis rides the firmware altitude hold.** Climb rate maps to the throttle stick;
  zero climb centres it and the firmware holds height. No z velocity PID. In **velocity mode** with no climb commanded the
  altitude where the command started is additionally **held with the odometry z** (the same P loop as position mode): the firmware's hold
  alone sagged 10 cm while the drone tilted to accelerate (found by the closed-loop test, see Status).
- **Velocity setpoint is a first-class input**, not only the output of the position loop;
  the newest of `cmd_vel` / `cmd_pos` selects the mode.
- **Anti-windup** (conditional integration), **D on the measurement** with a low-pass, a **jerk
  limit** on the acceleration setpoint, and tilt, acceleration and velocity caps. The velocity
  integrator absorbs wind and the simulated accelerometer/motor bias.
- **Safety state machine**: idle until a setpoint arrives while armed with fresh odom. Then
  stale `cmd_vel` (`setpoint_timeout`) brakes and holds position; lost odom, disarm or the
  `release` service publishes all-0 `rpty`, so the firmware levels and holds altitude.
- The core (`magis_control/core.py`) has no ROS dependency and is unit tested, including a
  point-mass simulation (step, wind, yawed frame, windup).

## Topics (relative, drone K in `/droneK`)

| Topic | Type | Meaning |
|---|---|---|
| `cmd_vel` (in) | `geometry_msgs/Twist` | `linear` = velocity setpoint m/s (`velocity_frame`: `world` ENU or `body` FLU), `angular.z` = yaw rate rad/s, CCW positive. `linear.z` = climb rate; **with 0 (or below the 3 cm/s deadband) the altitude where the command started is held with the odometry z**, as in position mode (leaving the throttle centred let the firmware's altitude hold alone sag 10 cm at 0.25 m/s) |
| `cmd_pos` (in) | `geometry_msgs/Twist` | `linear` = position setpoint m, world ENU, `angular.z` = absolute yaw rad (a Twist is used as requested; the fields are not rates here) |
| `odom` (in) | `nav_msgs/Odometry` | feedback: world pose, world-frame twist (`magis_mocap`) |
| `magisros/state` (in) | `magisros_msgs/State` | armed flag |
| `rpty` (out) | `magisros_msgs/Rpty` | sticks µs, only while active |
| `controller/release` | `std_srvs/Trigger` | stop controlling, release the sticks |
| `controller/reference/{position,velocity,acceleration}` (out) | `geometry_msgs/Vector3Stamped` | what the drone was asked to do (world ENU) |
| `controller/measured/acceleration` (out) | `geometry_msgs/Vector3Stamped` | odom velocity differentiated, low-passed (`accel_lpf_hz`) |
| `controller/error/{position,velocity,acceleration}` (out) | `geometry_msgs/Vector3Stamped` | reference − measured |
| `controller/error/yaw` (out) | `std_msgs/Float64` | yaw reference − yaw, rad, wrapped |

## Tracking error

While active, every control tick compares what you asked for with what the drone did
(`core.Tracker`, error = reference − measured, world frame). Measured position and velocity come
from `odom`, and measured acceleration is the odom velocity differentiated on the odom stamps.
The reference depends on the mode:

| | position mode (`cmd_pos`) | velocity mode (`cmd_vel`) |
|---|---|---|
| position | the `cmd_pos` you gave | `cmd_vel` integrated from where velocity mode started (where a perfect drone would be) |
| velocity | the position loop's velocity setpoint | the `cmd_vel` you gave |
| acceleration | x, y: the acceleration the controller expects: its setpoint (tilt) − `drag_ff_xy` × measured velocity; z: derivative of the z velocity reference | same |
| yaw | the `cmd_pos` yaw | yaw rate integrated |

RMS and max of each error norm (reset on each activation) are logged every `tracking_log_period`
s and when the controller goes idle:

```
tracking error over 655 samples (RMS / max): pos 0.042 / 0.118 m, vel 0.031 / 0.300 m/s, acc ...
```

**Live plot window.** `control.launch.py` also starts `error_plot`, which waits silently and
opens a window as soon as you send a `cmd_pos` / `cmd_vel`. The window has four rolling plots
(position, velocity and acceleration error in x, y, z, and yaw error), each titled with its RMS
over the visible window and the current value. After the controller goes idle, the next command
starts a fresh trace. If you closed the window, the next command reopens it. Options:
`plot:=false` (no window, e.g. headless), `plot_window:=30.0` (seconds shown). It needs a display
(`make dev` forwards X11). Without one it logs a warning and exits, and the topics still publish.
Standalone: `ros2 run magis_control error_plot --ros-args -r __ns:=/drone1`.

**Step test.** `vel_steps` sends a sequence of velocity legs (`cmd_vel`) and/or position legs
(`cmd_pos`) and records every controller tick from `controller/tracking`. That topic is a
`Float64MultiArray` with all the data above, laid out as in `core.TRACKING_FIELDS`. It also records
the firmware altitude estimate. It then prints a per-leg RMS / max table, step-response numbers for
position legs (time to 90%, overshoot, settling time, final error) and a table every 0.5 s. It writes
`vel_steps.csv` and `vel_steps.png` to `out_dir`. Legs are separated by `;`:

| Leg | Meaning |
|---|---|
| `vx,vy,vz,sec` or `v:vx,vy,vz,sec` | velocity leg, m/s, world ENU (after a final velocity leg it sends v = 0 for `settle_sec`) |
| `p:x,y,z,sec` or `p:x,y,z,yaw,sec` | position leg, m, world ENU, yaw in rad (default 0) |

The drone must be armed and airborne with the controller running:

```bash
ros2 launch magis_control control.launch.py namespace:=drone1 use_sim_time:=true max_vel_xy:=3.0 max_vel_z:=3.0
ros2 run magis_control vel_steps --ros-args -r __ns:=/drone1 -p use_sim_time:=true \
    -p steps:="3,0,0,5; 0,3,0,5; 0,0,3,5" -p out_dir:=$HOME/.magis/sitl/vel_steps
ros2 run magis_control vel_steps --ros-args -r __ns:=/drone1 -p use_sim_time:=true \
    -p steps:="p:0,0,1,4; p:5,0,1,15" -p out_dir:=$HOME/.magis/sitl/pos_steps
```

Limits to keep in mind: the firmware altitude hold maps the throttle stick to at most +1.2 / −1.0 m/s
climb (`altitudehold.cpp`), so a larger `vz` cannot be tracked. After a long climb the firmware
altitude estimate can drop by metres when the climb stops, and the drone then surges up (seen
in every Gazebo run). `magis_bringup` now publishes `/clock` at 200 Hz (`config/gazebo.yaml`).
The gazebo_ros default of 10 Hz made every `use_sim_time` timer, including this 50 Hz loop, tick at 10 Hz.

Other ways to plot: `ros2 run rqt_plot rqt_plot /drone1/controller/error/velocity/vector/x`, or record
with `ros2 bag record -e '/drone1/controller/.*' /drone1/odom` (Foxy: `ros2 bag record -a`).
`publish_tracking: false` turns the topics off.

## Results (Gazebo, SITL firmware, current defaults)

All runs: one drone in `make sim`, take off to 1 m, then `vel_steps`. Errors are reference − measured
(see [Tracking error](#tracking-error)), with |e| the norm over x, y, z.

### 1. Velocity step, 3 m/s in x, then y, then z (5 s each), tuning

Launched with `max_vel_xy:=3.0 max_vel_z:=3.0`.

| Run | Change | xy position error RMS / max | Speed after 5 s at 3 m/s | Time to 2.9 m/s |
|---|---|---|---|---|
| A | old defaults (12° tilt, 2 m/s², Kp 2, Ki 0.5) | 4.90 / 6.67 m | 2.54 m/s | never |
| B | limits: 20° tilt, 4 m/s², `vel_i_max` 3, measured tilt map | 3.77 / 4.98 m | 2.59 m/s | never |
| **C** | **B + `drag_ff_xy` 0.85, Kp 3, Ki 1 (current defaults)** | **2.46 / 2.97 m** | **2.99 m/s** | **1.56 s** |
| D | C + `vel_pos_kp` 1 (path correction) | 2.12 / 3.74 m | 3.02 / 3.68 m/s (overshoots) | 1.52 s |

- **A and B:** the acceleration setpoint sat at its cap, and then mostly went to fighting drag, so the
  gains didn't matter. The drag feedforward and the higher integrator cap fixed that.
- **Lag can't reach zero:** a drone limited to acceleration a always lags a velocity step by at least
  v²/2a (1.3 m at 3.6 m/s²), so the position error never reaches zero for step commands.
- **Path correction:** `vel_pos_kp` makes the drone catch up after the step, but it flies faster than
  commanded to do so and keeps moving after the command stops, so it is off by default.
- **z leg:** it reaches only about 1.1 m/s (firmware limit 1.2 m/s). After the climb stops, the drone
  surges about 10 m above the target (firmware altitude estimate, see above).

Before tuning (run A): x and y level off near 2.5 m/s, and the position error grows to 5–6 m.

![3 m/s step test, before tuning](docs/results/vel_3mps_before_tuning.png)

After tuning (current defaults, the same as run C): x and y reach 3 m/s in about 1.5 s, and the
position error stays near the v²/2a minimum. In the z leg the firmware caps climb at about 1.1 m/s,
and after it the drone surges up (the altitude panel shows the firmware estimate in red dropping
away from the true height).

![3 m/s step test, tuned](docs/results/vel_3mps_tuned.png)

### 2. Velocity step, vx = 0.5 m/s for 10 s, then v = 0 for 3 s

`steps:="0.5,0,0,10"`, two runs, which agree to about 0.02.

| Phase | Position error RMS / max | Velocity error RMS / max | Acceleration error RMS / max | Speed at end |
|---|---|---|---|---|
| vx = 0.5, 10 s | 0.11 / 0.19 m | 0.09 / 0.50 m/s | 0.28 / 1.92 m/s² | 0.48 m/s |
| stop, 3 s | 0.12 / 0.17 m | 0.16 / 0.49 m/s | 0.49 / 1.83 m/s² | −0.02 m/s |

- **Start:** 0.5 m/s is reached in 0.7 s (peak 0.57 m/s at 1 s).
- **Cruise:** the velocity error stays within ±0.03 m/s after 1.5 s. The position error peaks at
  0.19 m while speeding up, then the drone runs slightly fast and closes it to 0.02 m by 10 s.
- **Stop:** it overshoots to −0.10 m/s and settles in about 2 s.
- **Height and yaw:** height drifts about 0.1 m (firmware altitude hold, not corrected in velocity mode).
  Yaw error stays below 0.5°.
- The maximums are the instants the command changes. Acceleration error is about 0.1 m/s² elsewhere.

![vx = 0.5 m/s for 10 s](docs/results/vel_0p5mps.png)

### 3. Position step, A (x = 0) to B (x = 5 m)

`steps:="p:0,0,1,4; p:5,0,1,15"`, default speed cap `max_vel_xy` 1.0 m/s.

| Peak speed | Time to 90% (4.5 m) | Overshoot | Settled within 0.10 m | Settled within 0.05 m | Final error | y / z drift |
|---|---|---|---|---|---|---|
| 1.14 m/s | 4.72 s | 0.000 m | 7.0 s | 9.1 s | 0.03 m (0.00 m by 13 s) | ±0.02 / ±0.04 m |

- **Error definition:** in position mode the position error is target − position, so it starts at the
  full 5 m and falls to 0. The velocity reference is the position loop's setpoint, capped at 1 m/s and
  slowing over the last metre.
- **Cruise:** the drone cruises at 1.02–1.06 m/s (velocity error about −0.03 m/s).
- **Braking:** it brakes about 0.3 m/s behind the loop's slowdown, but doesn't overshoot B.
- **Last 10 cm:** these take about 4 s. Below about 0.1 m/s the drone moves slower than asked
  (0.02 m/s when asked for 0.12 m/s) until the integrator catches up. A higher `pos_kp_xy` or a small
  position integrator would settle faster.
- **Speed cap:** travel time is set by the 1 m/s cap. Raise `max_vel_xy` for faster moves (expect some
  overshoot at the target).

![Position step x 0 to 5 m](docs/results/pos_0_to_5m.png)

Each plot shows, top to bottom: the command or target (dashed) against the measured value, then the
position, velocity and acceleration error (x, y, z), then the yaw error, and last the altitude, with
the true height against the firmware's own estimate.

## Use

```bash
# 1. In a NEW terminal (make dev, with make sim running in another): start the controller and leave it
#    running. Do this before take_off. Simulation: add use_sim_time:=true
ros2 launch magis_control control.launch.py namespace:=drone1 use_sim_time:=true

# 2. Back in your first make dev terminal:
ros2 service call /drone1/arm std_srvs/srv/SetBool "{data: true}"
# take_off publishes a cmd_pos at once (start x, y, yaw, z = start z + altitude): the controller holds the take-off point
# from the first moment (the lift-off only drives the throttle), so the drone goes straight up, climbs and holds
ros2 service call /drone1/take_off magisros_msgs/srv/TakeOff "{altitude: 1.0}"

# go to x=1, y=0.5, z=1.2, yaw 0 (published once: position holds)
ros2 topic pub --once /drone1/cmd_pos geometry_msgs/msg/Twist "{linear: {x: 1.0, y: 0.5, z: 1.2}, angular: {z: 0.0}}"
# fly +x at 0.3 m/s (stream it, 10+ Hz: it brakes and holds after 0.5 s without messages)
ros2 topic pub -r 20 /drone1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"
ros2 service call /drone1/controller/release std_srvs/srv/Trigger   # hand the sticks back
ros2 service call /drone1/land std_srvs/srv/SetBool "{data: true}"
```

Release the controller (`controller/release`) before `land`, or the sticks may fight the landing.
Parameters: `config/default.yaml` (launch accepts the common ones, e.g. `max_tilt_deg:=8.0`). On ROS 2 Humble a parameter declared as a
decimal refuses a whole number: write `-p rate:=50.0` and `rate: 50.0` in YAML, not `50` (the launch file converts for you).

## Status and test results

Flown on the **real MagisV2 firmware in Gazebo** (software in the loop), headless, by an automatic closed-loop test; not yet flown on a
real Pluto: the gains and stick maps are starting points to check there.

```bash
make test-controller                                   # one drone, odometry from Gazebo (add CAMERA=1: from the overhead camera)
make test-controller CONTROL_ARGS="vel_kp_xy:=3.0 pos_kp_xy:=1.5 vel_ki_xy:=1.0"   # any magis_control launch argument: try other gains
make test-controller DRIFT=0                            # the same drone without the simulated sensor bias and wind
make check                                             # this test + the unit tests + the camera pose test, one verdict
python3 -m pytest src/magis_control/test               # unit tests of the control law (no ROS)
```

The test (`magis_apriltag/eval_controller.py`) flies, in this order: setpoints while NOT armed (must be ignored), arm and `take_off` (it must go
**straight up**: largest distance from the start x, y), `cmd_pos` steps (+x, -x, +y, -y, a diagonal, z up and down, yaw up and down, yaw from
+3.0 to -3.0 rad across ±π), `cmd_vel` in x and in y with a stale-command stop, and finally `controller/release` and land. It judges, on
Gazebo's **truth** (not the odometry the controller sees): rise time to 90 %, overshoot, settling time, steady-state error, sideways
deviation, peak speed, braking, and the stick output. 74 checks; the limits are in `controller_report.py` (`THRESHOLDS`), report and graph
(`controller_steps.png`) in `~/.magis/sitl/eval/controller-<time>/`.

| Measured, default gains, drone drifting (accelerometer bias, wind), odometry from Gazebo | |
|---|---|
| take-off to 1 m | largest stray from the start x, y: **47 mm** (limit 80); before `take_off` started the controller at once: 98-137 mm |
| position step 0.5 m (x, y, diagonal) | rise to 90 % in 1.8-2.1 s, overshoot 0-39 mm, peak speed 0.35-0.42 m/s |
| settling (±4 cm) and steady error | 1.9-6.9 s, 0.3-36 mm: the velocity integrator takes a few seconds to cancel the drift (slow wander of a few cm) |
| z steps ±0.3 m | rise 2.7-3.1 s, overshoot 20-38 mm, steady error ≤ 12 mm (z errors under 3 cm are ignored on purpose) |
| yaw steps ±0.6 rad | rise 1.45 s, no overshoot; across ±π it turns the short way |
| `cmd_vel` 0.25 m/s | speed within 15-43 mm/s of the command, sideways drift 10-18 cm, altitude change 31-49 mm |
| `cmd_vel` stops (no message for 0.5 s) | brakes and holds: below 0.05 m/s after 1.1 s, 21-23 cm braking distance, 19-29 mm drift while holding |
| safety | setpoints ignored while disarmed; stick tilt within its limit; `release` sets all sticks to 0; lands |
| **same drone without drift** (`DRIFT=0`) | **73 of 73** (before the take-off check existed): overshoot ≤ 3.5 cm, steady error ≤ 1.3 cm, settles within 4.4 s |

An example of what the test writes (a run of the default gains; full table: [docs/controller_report.md](docs/controller_report.md)):

![cmd_pos and cmd_vel responses on the real firmware in Gazebo](docs/controller_steps.png)

**What the tests found, and what was done about it**

- *The drone drifted during take-off.* `take_off` climbed the first 0.25 m on the firmware's altitude hold with roll, pitch and yaw centred and
  only then started this controller, cold (integrator at zero) and chasing a drone that was already moving: up to 137 mm of stray.
  **Fixed in `magisros`**: `take_off` now publishes the `cmd_pos` at the take-off point at once, and while the lift-off owns the throttle the
  roll, pitch and yaw sticks come from this controller (per-channel merge in `_assemble_rc_locked`, unit tested). Result above: 47 mm, and 44 mm
  on the camera odometry.
- *Altitude sagged 9-11 cm during `cmd_vel` runs.* In velocity mode a zero climb command only centred the throttle, so just the firmware's altitude
  hold fought the lift lost while tilting; the odometry z was never used. **Fixed**: with no climb commanded the controller holds the altitude
  where the command started, with the same P loop as position mode (`Cascade.velocity_mode_climb`, unit tests added). The sag is now 3-5 cm.
- *Stiffer gains: good with Gazebo's odometry, bad with the camera's.* With `vel_kp_xy` 3.0, `pos_kp_xy` 1.5, `vel_ki_xy` 1.0 on Gazebo's 100 Hz odometry
  every step metric improved (overshoot 61 -> 49 mm, steady error 41 -> 16 mm, settling 8.2 -> 3.4 s) and the take-off stray halved (52 -> 28 mm). On the
  **camera** odometry (22 Hz, a velocity that is differenced and low-pass filtered, so it lags) the same gains **ring**: 6-8 slowly decaying swings of
  15-30 cm after every waypoint, and a flight failed; a middle set (2.5 / 1.25 / 0.75) overshoots 142 mm (6 checks fail). The original gains pass all 74
  checks on the camera odometry. **So the original gains stay the defaults.** With a fast, clean odometry (mocap) try the stiffer set with
  `CONTROL_ARGS` and judge with this test; with the camera, tune on `make test-controller CAMERA=1`.

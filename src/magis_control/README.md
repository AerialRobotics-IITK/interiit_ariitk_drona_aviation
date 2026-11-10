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
| `cmd_ref` (in, optional) | `geometry_msgs/Twist` | with `cmd_vel`: `linear` = the position m (world ENU), `angular.z` = the yaw rad the sender steers toward. Only the tracking-error reference, not used for control (`magis_formation` publishes it) |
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
| position | the `cmd_pos` you gave | `cmd_ref` if the sender publishes it (fresh within `setpoint_timeout`), else `cmd_vel` integrated from where velocity mode started (where a perfect drone would be) |
| velocity | the position loop's velocity setpoint | the `cmd_vel` you gave |
| acceleration | x, y: the acceleration the controller expects: its setpoint (tilt) − `drag_ff_xy` × measured velocity; z: derivative of the z velocity reference | same |
| yaw | the `cmd_pos` yaw | the `cmd_ref` yaw, else yaw rate integrated |

Why `cmd_ref`: a position loop outside the controller (the formation) streams small hold
corrections the controller deliberately does not act on (below the throttle and yaw deadbands).
Integrated, they drift without bound: in a formation hover the logged error grew to 1.3 m and 17°
while the drones sat within 3 cm of their slots. With `cmd_ref` the error is against the real target.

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

Results 1 to 5 were measured with the earlier 60 g model (inertia 4.5e-5 / 4.5e-5 / 9.0e-5 kg m²,
`thrust_max` 0.59 N). [Result 6](#6-pluto-12-cad-hardware-54-g-and-the-gain-sweep) repeats the step test on the 54 g CAD model.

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

### 4. Height hold in formation: throttle step and pulses

4 drones hovering in a circle (`make formation`), 25 s after the formation is complete. Before, a
climb request of 0.03–0.1 m/s jumped to the smallest throttle step (then 50 µs = 12 cm/s): the drone
shot up at ~0.12 m/s, the request flipped sign, the stick centred, and so on (a limit cycle, the z
spikes in the formation tracking window). Two changes:

- **Smaller step:** `throttle_deadband` 50 → 42 µs (the firmware's `alt_hold_deadband` is 40), so
  the smallest climb is 10 instead of 12 cm/s.
- **Pulses:** a climb rate below the smallest step is pulse modulated: every `z_pulse_period` s the
  stick is one step up, one step down or centred, chosen so the average climb is the request (first
  order sigma-delta). `z_hold_deadband` 0.03 → 0.005 m/s. `z_pulse_period: 0` turns it off.

| Setting (all 4 drones) | vz error RMS / max | height error mean / RMS / max | throttle changes/s |
|---|---|---|---|
| **before**: 50 µs, no pulses | **0.039** / 0.153 m/s | −0.9 / **1.9** / 4.5 cm | 0.8 |
| 42 µs + 0.1 s pulses (default now) | 0.047 / 0.147 m/s | −0.3 / 2.7 / 6.8 cm | 3.5 |
| 42 µs + 0.4 s pulses | 0.053 / 0.179 m/s | +0.2 / 2.4 / 8.8 cm | 1.0 |

**The pulses do not help in Gazebo.** Each pulse lifts the drone, and it drops straight back: when
the stick centres, the firmware altitude hold latches its *estimated* altitude (`AltHold = EstAlt`,
`altitudehold.cpp`), which lags the real one during the pulse, and flies back down to it. The drone
stays 3–6 cm low although the throttle pulses all the time. Pulse timing cannot fix this; the
firmware altitude hold would have to accept small climb rates. Candidate: `z_pulse_period: 0`
(the 42 µs step alone is not measured yet). On a real Pluto the estimate behaves differently: test there.

![Height hold, drone1: before vs pulses](docs/results/z_hold_throttle_pulses.png)

Top to bottom: formation climb request (dashed) and the drone's real vz, height error
(formation reference − drone), throttle stick. Measured with `GUI=false`; odom is Gazebo ground truth
without noise, so the z spikes are real motion, not measurement noise.

### 5. Direct z vs firmware altitude hold, in formation

The same 4-drone circle (`make formation Z=althold` vs `Z=direct`), errors over the whole formation
flight (moves and hover), formation command minus odom:

| `z_mode` | z error RMS / max | vz error RMS / max | xy position error RMS |
|---|---|---|---|
| `althold` | 2.7 / 8.2 cm | 0.048 / 0.176 m/s | 1.5 cm |
| **`direct`** | **0.3 / 3.8 cm** | **0.001 / 0.029 m/s** | 1.4 cm |

The drone follows the formation's height reference (the single 3 cm dip is the reference itself
stepping down: a move is planned from the height the drone had at that moment). The throttle is a
steady ~1503 µs instead of jumping between 1458 / 1500 / 1542. The hover stick in Gazebo is
1500–1503, so `hover_stick: 1500` fits the simulated Pluto; odom here is exact ground truth, so real
drones will be noisier.

![Height: firmware altitude hold vs direct z](docs/results/z_althold_vs_direct.png)

Safety paths (same run, drones hovering at 1 m):

| Event | Result |
|---|---|
| `controller/release` | magisros back to ALTHOLD in the same RC frame (firmware reports it after 0.6 s); slow sag of 3.5 cm (max 0.07 m/s), back at 1.00 m |
| controller killed (`kill -9`) | magisros back to ALTHOLD 0.6 s later (`manual_throttle_timeout` 0.5 s); sag 4.4 cm, holds at 1.01 m. Other drones unaffected |
| `land` / formation `land_all` | ALTHOLD first, then the firmware LAND: all landed at 0.58 m/s and disarmed |

The sag is the firmware altitude hold restarting its hover correction (it resets it when it is
switched on).

### 6. Pluto 1.2 CAD hardware (54 g) and the gain sweep

`magis_gazebo/models/magis_x2/hardware.yaml` now holds the Pluto 1.2 CAD values: mass 0.054 kg,
inertia 6.43e-5 / 6.61e-5 / 1.241e-4 kg m², `thrust_max` 0.53 N per motor (= mass × g, hover at about
1500 µs). `linear_drag`, the motor lag and the drift model are unchanged.

**3 m/s step** (`3,0,0,5; 0,3,0,5`, `max_vel_xy:=3.0`), one run each, position error RMS / max in m:

| Leg | 60 g model | 54 g CAD model |
|---|---|---|
| x 3 m/s, 5 s | 2.31 / 2.58 | 2.34 / 2.60 |
| y 3 m/s, 5 s | 2.79 / 3.08 | 3.02 / 3.26 |
| settle, v = 0 | 1.44 / 2.95 | 1.79 / 3.19 |

**Gain sweep on the CAD model.** Each run flies a closed square (+x, +y, −x, −y, one leg each) with the
setting below, position error RMS in m, mean of the four legs, and the settle error after the last leg:

| Setting | 3 m/s: mean / settle | 1 m/s: mean / settle |
|---|---|---|
| defaults (`drag_ff_xy` 0.85, `vel_kp_xy` 3, `vel_ki_xy` 1) | 2.46 / 1.00 | 0.40 / 0.33 (repeat run: 0.45 / 0.19) |
| `drag_ff_xy` 0.94 | 2.43 / 0.65 | 0.41 / 0.20 |
| + `vel_kp_xy` 4, `vel_ki_xy` 2 | 2.42 / 0.67 | 0.42 / 0.24 |
| + `max_accel_slew` 40 | 2.59 / 1.11 (max 5.1) | not run |
| + `vel_pos_kp` 0.5 | 2.46 / 0.76 | not run |
| `vel_kp_xy` 6, `vel_ki_xy` 3 (with `drag_ff_xy` 0.94) | not run | 0.58 / 0.42 |

- **No setting beats the defaults.** Repeating the default 1 m/s run moved single legs by up to 0.2 m,
  so differences below about 0.1 m are noise. Higher gains (`vel_kp_xy` 6) are clearly worse.
- **The step error is the acceleration lag, not the gains.** The reference jumps to full speed. The drone
  reaches 3 m/s after about 2 s (mean acceleration about 1.9 m/s², cap 3.6 m/s² from the 20° tilt
  limit), and with `vel_pos_kp: 0` that gap is never pulled back. The lag grows with v² (2.4 m at 3 m/s,
  0.4 m at 1 m/s, 0.11 m at 0.5 m/s).
- `drag_ff_xy` 0.94 (0.85 × 0.060 / 0.054, refitted to the lighter drone) cut the 3 m/s settle error
  from 1.00 to 0.65 m but is inside the noise at 1 m/s, so the default stays at 0.85.

In formation flight (0.25 m/s moves) higher velocity gains do help: `vel_kp_xy` 6, `vel_ki_xy` 4 and tracker
`kp` 2.5 cut the 4-drone line error from 1.74 to 0.61 cm RMS, see
[the formation gain sweep](../magis_formation/README.md#gain-tuning-for-formation-tracking-4-drone-line-54-g-model).
The formation error is much smaller because its reference is a smooth trajectory, see
[magis_formation](../magis_formation/README.md#result-4-drone-line-on-the-54-g-model).

### 7. Formation error plots (4 drones, line and circle)

`formation_errors` records `controller/tracking` of every drone from the moment the formation takes over
from take-off and saves a CSV and a PNG (|position error| and |velocity error| of all drones, x/y/z position
error per drone) with an RMS / max table. Error = formation reference minus drone. Headless, no display needed.

```bash
ros2 run magis_control formation_errors --ros-args -p drones:="[drone1, drone2, drone3, drone4]" \
    -p out_dir:=/tmp/formation_errors -p title:="4-drone line" -p duration:=60.0 -p use_sim_time:=true
```

`duration` is seconds of formation flight (0 = until Ctrl+C). Simulation, 54 g model, `z_mode:=direct`, drift on,
default gains, 60 s from the formation taking over.

**Line** (`-1,-1.2; 1,-1.2; -1,1.2; 1,1.2`), RMS / max:

| Drone | Position error (cm) | Velocity error (cm/s) |
|---|---|---|
| drone1 | 1.90 / 4.03 | 2.21 / 5.58 |
| drone2 | 1.36 / 3.70 | 1.74 / 3.58 |
| drone3 | 1.73 / 4.53 | 2.10 / 5.27 |
| drone4 | 1.41 / 3.68 | 1.76 / 4.20 |

![4-drone line, tracking error](docs/results/formation_line/formation_errors.png)

**Circle** (`-1.5,-1.0; 0,-1.6; 1.5,-1.0; 0,1.6`, radius 0.283 m), RMS / max:

| Drone | Position error (cm) | Velocity error (cm/s) |
|---|---|---|
| drone1 | 1.67 / 3.99 | 2.04 / 4.54 |
| drone2 | 1.35 / 3.79 | 1.78 / 3.80 |
| drone3 | 1.79 / 5.49 | 2.11 / 6.36 |
| drone4 | 1.29 / 3.69 | 1.69 / 4.34 |

![4-drone circle, tracking error](docs/results/formation_circle/formation_errors.png)

Both shapes give 1.3 to 1.9 cm position RMS, with max errors under 5.5 cm. One run each, so
differences between drones and between shapes are within noise.

## Direct z: magis_control flies the height

```
                    take-off (magisros, firmware altitude hold)
                                     │ cmd_pos, controller active
 z_mode direct, above z_direct_min_alt (0.4 m), z_direct_delay (1.5 s), |vz| < 0.3 m/s
                                     │ throttle held at 1500, magisros/set_mode ANGLE
                                     ▼
 vz setpoint (cmd_vel z, or pos_kp_z · height error) ──► PI (vel_kp_z, vel_ki_z) ──► a_z
 throttle = zero + (hover_stick − zero + stick_per_mps2_z · a_z) / cos(tilt)   clamped, slew limited
                                     │ /droneK/rpty throttle = motor power (manual throttle)
```

- **Switching:** 1500 is "hold" in altitude hold and about hover power in manual throttle
  (motor command = 1100 + 0.9 · (stick − 1000)), so the stick is held at 1500 while the mode changes
  and the loop starts from it (`start_direct`): no jump in either direction.
- **Integrator** finds the real hover throttle (battery, drone, ground effect); `hover_stick` is
  only the feedforward. **Tilt compensation** (1 / cos tilt) keeps it from sinking while it leans.
- **Limits:** `z_stick_min` / `z_stick_max` (1300 / 1800 µs) and `z_stick_slew` (800 µs/s).
- **Never a low-throttle fallback.** magisros allows manual throttle in flight only while a stick
  source is sending a throttle, and goes back to ALTHOLD with centred sticks (hold) in the same RC
  frame when it stops: release, controller idle, odom lost, `land`, or no rpty for
  `manual_throttle_timeout` (0.5 s, a dead controller). The controller follows if the firmware
  reports ALTHOLD and asks again after `z_direct_retry` s.
- **Not yet on a real Pluto.** Measure `hover_stick` there (the stick that hovers in manual
  throttle) and test over a soft floor; real drones stay on `althold` until then.

```bash
make formation Z=direct            # default in simulation; Z=althold for the firmware altitude hold
ros2 launch magis_control control.launch.py namespace:=drone1 use_sim_time:=true z_mode:=direct
```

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

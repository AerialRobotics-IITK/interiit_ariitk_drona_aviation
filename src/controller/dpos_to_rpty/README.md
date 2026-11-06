# dpos_to_rpty

Desired position → roll, pitch, yaw, throttle for Pluto / MagisV2 drones.

```
/droneK/odom ─┐
              ├─► position_controller ── attitude_cmd ──► stick_commander ── rpty ──► magisros
setpoint ─────┘   (SE(3) position loop)              (attitude → stick µs)
```

- **position_controller**: geometric SE(3) position controller (Lee et al. / Mellinger & Kumar).
  Reads odometry (position, velocity, attitude, and an acceleration estimate) and a
  `trajectory_msgs/MultiDOFJointTrajectory` setpoint and publishes a desired attitude
  (`geometry_msgs/QuaternionStamped`) and thrust.
- **stick_commander**: turns that attitude into stick values (µs) for MagisV2 in altitude hold
  (`aux1 1800`) and publishes them on `/droneK/rpty` (`magisros_msgs/Rpty`), or on
  `/droneK/magisros/rc/override` with `output.mode: rc_override`.
  Heading is held through the yaw stick (turn rate).

### Who controls thrust

In altitude hold the **firmware owns thrust**: the throttle stick commands a climb rate and the
flight controller closes climb rate → motor thrust. So the vertical feedback loop is a cascade:

```
height error ──► climb = vz_setpoint + z_kp · (z_d − z) ──► throttle stick ──► firmware: climb rate → thrust
```

The thrust the position controller computes (`controller/thrust_cmd`) is published for logging
and for vehicles that take thrust directly (e.g. PX4); on Magis only the direction of the
controller's force is used (it becomes roll and pitch). `control.use_climb_feedforward` adds
the setpoint's vertical velocity so climbs and descents along a trajectory don't lag.

Neither node has default values. Every parameter must come from a YAML file. If one is
missing or invalid, the node logs which one and exits with code 1.

## Layout

| Path | What |
|---|---|
| `include/dpos_to_rpty/position_controller.hpp` | controller maths (Eigen only, no ROS) |
| `include/dpos_to_rpty/attitude_to_sticks.hpp` | attitude → stick mapping (Eigen only, no ROS) |
| `include/dpos_to_rpty/acceleration_estimator.hpp` | acceleration from odometry velocity (Eigen only, no ROS) |
| `include/dpos_to_rpty/ros_common.hpp` | shared ROS helpers: required parameters, QoS, `{ns}` frames |
| `include/dpos_to_rpty/odometry_tracker.hpp` | odometry (+ optional accel topic) → controller state |
| `src/position_controller_node.cpp` | ROS 2 node around the controller |
| `src/stick_commander_node.cpp` | ROS 2 node around the stick mapping |
| `config/magis_sim.yaml` | both nodes, Magis Gazebo sim, shared by every drone |
| `config/drones/<drone>.yaml` | optional per-drone overrides (example: `drone2.yaml`) |
| `launch/position_controller.launch.py` | controller only (`namespace:=` supported) |
| `launch/magis_sim.launch.py` | controller + stick commander for N drones (`drones:=drone1,drone2`) |
| `launch/magis_sim_drone1.launch.py` | shortcut for `magis_sim.launch.py drones:=drone1` |
| `scripts/send_setpoint.py` | bench helper: publishes one fixed setpoint |

## Run in the simulation

```bash
make sim                     # terminal 1: Gazebo + drone1
make dev                     # terminal 2
ros2 launch dpos_to_rpty magis_sim.launch.py drones:=drone1          # or drone1,drone2,drone3
```

Arm and take off with the magisros services first (Magis README section 5), then start the setpoint:

```bash
ros2 service call /drone1/arm std_srvs/srv/SetBool "{data: true}"
ros2 service call /drone1/take_off magisros_msgs/srv/TakeOff "{altitude: 1.0}"
```

`take_off` returns at once and climbs in the background (0.4 m/s by default). Wait until the
drone holds its height (about 4 s for 1 m) before starting the setpoint, so the stick commander doesn't
take the sticks from the take-off climb. Use the same `z` as the take-off altitude.

```bash
ros2 run dpos_to_rpty send_setpoint.py --ros-args -p x:=0.5 -p y:=0.0 -p z:=1.0 \
    -p yaw_deg:=0.0 -p topic:=/drone1/setpoint -p frame:=world -p rate_hz:=20.0 \
    -p use_sim_time:=true
```

## Several drones

Every drone runs its own `position_controller` + `stick_commander` pair in its own namespace
(`/drone1/...`, `/drone2/...`), so they share nothing at runtime and one crashing does not
affect the others. A single YAML serves the whole fleet:

- the sections are keyed `/**/position_controller` and `/**/stick_commander`, which match in any namespace;
- topic names are relative (`odom` → `/droneK/odom`, `magisros/rc/override` → `/droneK/magisros/rc/override`);
- `{ns}` in a frame id is replaced by the namespace (`{ns}/base_link` → `droneK/base_link`).

If one drone differs (heavier payload, retuned gains), put only those values in
`config/drones/<drone>.yaml`; the launch file loads it after the shared file, for that drone
only. Use `overrides_dir:=/path` to keep overrides elsewhere, or `overrides_dir:=''` for none.
Start one setpoint publisher per drone (`-p topic:=/droneK/setpoint`).

## Acceleration from odometry

`nav_msgs/Odometry` has position, orientation and velocity but **no acceleration field**, so
`odom.accel_source` picks where acceleration comes from:

| `accel_source` | Acceleration is | Use when |
|---|---|---|
| `odom_derivative` | d(velocity)/dt between odometry stamps, low-passed at `odom.accel_cutoff_hz` | default; works with any odometry |
| `topic` | `geometry_msgs/AccelWithCovarianceStamped` on `topics.accel`, kinematic (gravity removed), body or world frame (`odom.accel_in_body_frame`) | an estimator already publishes it, e.g. robot_localization `accel/filtered` |
| `none` | zero | `gains.ka` must then be `[0, 0, 0]` |

The derivative uses header stamps (not arrival time), skips duplicate or out-of-order stamps,
and restarts after a gap longer than `control.state_timeout_s`. The controller does not
command until the estimate exists (two odometry messages).

The estimate is fed back through `gains.ka` (N per m/s², per axis):
`F = −kp·e_p − kv·e_v − ka·(a − a_d) + m·g·ẑ + m·a_d`. This resists accelerations the setpoint
did not ask for (gusts, payload swing). It ships at `[0, 0, 0]`: first watch
`controller/debug/accel` while flying, lower `accel_cutoff_hz` if it's noisy, then raise `ka` in
small steps (start near 0.3 × mass). In simulation you can do this live:
`ros2 param set /drone1/position_controller gains.ka "[0.018, 0.018, 0.018]"`. Too much `ka` on a
laggy estimate makes the drone oscillate.

## Safety behaviour

Whenever the stick commander stops commanding, the drone ends up on centre sticks in
altitude hold, i.e. hovering in place:

| Output | Stops because of stale input, bad input, Ctrl-C / SIGTERM, normal exit | Hard crash / `kill -9` |
|---|---|---|
| `rpty` (default) | publishes all-zero `Rpty` once = **release** | **not released: last sticks stay applied** |
| `rc_override` | publishes nothing; magisros drops the override after 0.5 s | same: expires after 0.5 s |

`/droneK/rpty` is **held** by magisros until the next message, which is why the release matters
and why a hard crash is the one case it cannot cover. If the node dies, release by hand
(`ros2 topic pub --once /drone1/rpty magisros_msgs/msg/Rpty "{roll: 0, pitch: 0, throttle: 0, yaw: 0}"`)
or disarm. If you want the crash case covered too, use `output.mode: rc_override`.

Don't let anything else publish `rpty` (or a held `drone_command`) for the same drone while the
stick commander runs: the newest source wins and the two would fight.

Kill switch at any time: `ros2 service call /drone1/arm std_srvs/srv/SetBool "{data: false}"`

## Calibration

The stick gains in `config/magis_sim.yaml` (14 µs/deg tilt, 375 µs per rad/s yaw,
430 µs per m/s climb, ±40 µs throttle deadband) come from the Magis README section 6, which
measured them in simulation. Check them on a real Pluto before flying. Keep
`sticks.max_tilt_deg` equal to the controller's `limits.max_tilt_deg`.

## Tests

```bash
colcon test --packages-select dpos_to_rpty && colcon test-result --verbose
```

`test_position_controller` covers the controller maths. `test_attitude_to_sticks` covers stick signs,
nose-relative tilt, clamps, the climb deadband and yaw wrap-around. `test_acceleration_estimator`
covers the acceleration estimate (convergence, irregular rates, gaps, duplicate stamps, frames).

Both nodes build on Foxy and on Humble or later (the required-parameter declaration sets
`dynamic_typing` only where that field exists).

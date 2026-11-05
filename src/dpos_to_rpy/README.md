# dpos_to_rpy

Desired position → roll, pitch, yaw, throttle for Pluto / MagisV2 drones.

```
/droneK/odom ─┐
              ├─► se3_controller ── attitude_cmd ──► pluto_stick_adapter ── rc/override ──► magisros
setpoint ─────┘   (SE(3) position loop)              (attitude → stick µs)
```

- **se3_controller**: geometric SE(3) position controller (Lee et al. / Mellinger & Kumar).
  Reads odometry and a `trajectory_msgs/MultiDOFJointTrajectory` setpoint and publishes a
  desired attitude (`geometry_msgs/QuaternionStamped`) and thrust.
- **pluto_stick_adapter**: turns that attitude into stick values for MagisV2 in altitude hold
  (`aux1 1800`) and publishes `magisros_msgs/OverrideRCIn`, with channels `[roll, pitch, throttle, yaw]`.
  Height is held through the throttle stick (climb rate), heading through the yaw stick (turn rate).

Neither node has default values. Every parameter must come from a YAML file. If one is
missing or invalid, the node logs which one and exits with code 1.

## Layout

| Path | What |
|---|---|
| `include/dpos_to_rpy/se3_controller.hpp` | controller maths (Eigen only, no ROS) |
| `include/dpos_to_rpy/stick_mapping.hpp` | attitude → stick mapping (Eigen only, no ROS) |
| `src/se3_controller_node.cpp` | ROS 2 node around the controller |
| `src/pluto_stick_adapter_node.cpp` | ROS 2 node around the stick mapping |
| `config/se3_controller.yaml` | controller template for a generic 1.5 kg vehicle |
| `config/magis_sim_drone1.yaml` | both nodes, Magis Gazebo sim, drone1 |
| `launch/se3_controller.launch.py` | controller only |
| `launch/magis_sim_drone1.launch.py` | controller + adapter for drone1 |
| `scripts/fixed_setpoint.py` | bench helper: publishes one fixed setpoint |

## Run in the simulation

```bash
make sim                     # terminal 1: Gazebo + drone1
make dev                     # terminal 2
ros2 launch dpos_to_rpy magis_sim_drone1.launch.py
```

Arm and take off first (Magis README section 5), with `aux1 1800, aux2 1000, aux3 1500, aux4 1500`.
The adapter only overrides the sticks, so the AUX switches come from the held `drone_command`. Then:

```bash
ros2 run dpos_to_rpy fixed_setpoint.py --ros-args -p x:=0.5 -p y:=0.0 -p z:=1.0 \
    -p yaw_deg:=0.0 -p topic:=/drone1/setpoint -p frame:=world -p rate_hz:=20.0 \
    -p use_sim_time:=true
```

## Safety behaviour

If odometry, the setpoint or the attitude command goes stale (see the `*_timeout_s` values),
or the mapping throws, the adapter **publishes nothing**. magisros drops an override after
0.5 s and falls back to the held `drone_command`, which in altitude hold means hovering in place.

## Calibration

The stick gains in `config/magis_sim_drone1.yaml` (14 µs/deg tilt, 375 µs per rad/s yaw,
430 µs per m/s climb, ±40 µs throttle deadband) come from the Magis README section 6, which
measured them in simulation. Check them on a real Pluto before flying. Keep
`sticks.max_tilt_deg` equal to the controller's `limits.max_tilt_deg`.

## Tests

```bash
colcon test --packages-select dpos_to_rpy && colcon test-result --verbose
```

`test_se3_controller` covers the controller maths. `test_stick_mapping` covers stick signs,
nose-relative tilt, clamps, the climb deadband and yaw wrap-around.

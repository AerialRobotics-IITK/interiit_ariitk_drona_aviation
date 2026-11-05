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

Arm and take off with the magisros services first (Magis README section 5), then start the setpoint:

```bash
ros2 service call /drone1/arm std_srvs/srv/SetBool "{data: true}"
ros2 service call /drone1/take_off magisros_msgs/srv/TakeOff "{altitude: 1.0}"
```

`take_off` returns at once and climbs in the background (0.4 m/s by default). Wait until the
drone holds its height (about 4 s for 1 m) before starting the setpoint, so the adapter doesn't
take the sticks from the take-off climb. Use the same `z` as the take-off altitude.

```bash
ros2 run dpos_to_rpy fixed_setpoint.py --ros-args -p x:=0.5 -p y:=0.0 -p z:=1.0 \
    -p yaw_deg:=0.0 -p topic:=/drone1/setpoint -p frame:=world -p rate_hz:=20.0 \
    -p use_sim_time:=true
```

## Safety behaviour

If odometry, the setpoint or the attitude command goes stale (see the `*_timeout_s` values),
or the mapping throws, the adapter **publishes nothing**. magisros drops an override after
0.5 s and falls back to centre sticks, which in altitude hold means hovering in place.

The adapter uses `/droneK/magisros/rc/override` on purpose. The newer `/droneK/rpty` topic is
**held** until the next message, so a crashed controller would leave its last tilt applied.

Don't publish `rpty` (or a held `drone_command`) while the adapter runs. magisros re-applies
a held `rpty` at 20 Hz and the newest source wins, so the two would fight. Release it first:
`ros2 topic pub --once /drone1/rpty magisros_msgs/msg/Rpty "{roll: 0, pitch: 0, throttle: 0, yaw: 0}"`

Kill switch at any time: `ros2 service call /drone1/arm std_srvs/srv/SetBool "{data: false}"`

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

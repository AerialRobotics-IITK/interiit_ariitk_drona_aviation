# magisros

MAVROS-like ROS 2 interface to MagisV2 / Pluto flight controllers over MSP. The
same node drives a real Pluto (`tcp://192.168.4.1:23`) or MagisV2 SITL
(`tcp://127.0.0.1:5761+10N`). It runs on ROS 2 Humble (Ubuntu 22.04): a parameter declared as a decimal
refuses a whole number there, so write `-p rpty_timeout:=1.0`, not `:=1`.

```bash
ros2 launch magisros magisros.launch.py fcu_url:=tcp://192.168.4.1:23
ros2 launch magisros magisros.launch.py namespace:=drone2 fcu_url:=tcp://127.0.0.1:5771
```

| Plugin | Topics / services |
|---|---|
| `sys_status` | `~/state` |
| `imu` | `~/imu/data`, `~/imu/mag` (FLU = REP-103 `base_link`, orientation ENU) |
| `altitude` | `~/altitude` |
| `battery` | `~/battery` |
| `rc_io` | `~/rc/in`, `~/rc/override` (expires after 0.5 s), `rpty` (`magisros_msgs/Rpty`: roll, pitch, throttle, yaw in µs, held until the next message; 0 releases a channel, all 0 releases the override; `/droneK/rpty`; parameter `rpty_timeout`, 0 = hold). Sticks only: it cannot arm |
| `command` | `arm` (`std_srvs/SetBool`), `take_off` (`magisros_msgs/TakeOff`), `land` (`std_srvs/SetBool`): relative names: `/droneK/arm`, `/droneK/take_off`, `/droneK/land` in namespace droneK, `/arm`, `/take_off`, `/land` with `plutonode`; deprecated aliases `~/cmd/arming`, `~/cmd/takeoff`, `~/cmd/land`; `~/set_mode` |
| `pluto_compat` | `drone_command` + global `/drone_command` (`pluto_index`), `drone_ap_command`, `/pluto_service`: the `plutonode` interface of `pluto_ros2_package` |

```bash
ros2 service call /drone1/arm std_srvs/srv/SetBool "{data: true}"
ros2 service call /drone1/take_off magisros_msgs/srv/TakeOff "{altitude: 1.0}"
ros2 service call /drone1/land std_srvs/srv/SetBool "{data: true}"
ros2 service call /drone1/arm std_srvs/srv/SetBool "{data: false}"   # kill switch
```

Arming is a safety switch: `take_off` is refused unless the drone was armed with `arm`.
`take_off` records the pose from `/droneK/odom` when called (refused without fresh odom, `odom_timeout`
0.3 s) and **at once** publishes `/droneK/cmd_pos` (x, y, yaw as recorded, z = start z + `altitude`). The
[magis_control](../magis_control) controller therefore holds the take-off point from the first moment: while the take-off lifts the
drone off the ground (`liftoff_height`, 0.25 m, firmware altitude hold: **the throttle only**), the roll, pitch and yaw sticks come
from the controller, so the drone goes straight up instead of drifting during the lift-off. At `liftoff_height` the controller
also takes the throttle, climbs the rest of the way and holds x/y/z/yaw (the same `cmd_pos` is sent once more). Measured in the
simulator (a drifting drone, take-offs to 1 m, Gazebo truth): the largest distance from the start x, y on the way up is **43-60 mm**
(5 take-offs, odometry from Gazebo) and 44 mm with the overhead camera's odometry; with the old sequence (controller engaged only
after the lift-off) it was **40-137 mm**. `takeoff_climb_rate` (0.2 or 0.4 m/s) made no difference. What is left is the disturbance
of the simulated drone (accelerometer bias, motor mismatch, which grows with the extra thrust of the climb) that the controller's
integrator has to learn: stiffer controller gains halve it on Gazebo's odometry, but ring with the camera's (see magis_control). Launch it in a new terminal
before calling `take_off` (`ros2 launch magis_control control.launch.py namespace:=drone1
use_sim_time:=true`, without `use_sim_time` on a real drone) and leave it running. Without a
controller the drone just hovers at lift-off height (a warning is logged).
Parameters: `allow_msg_arming` (false), `default_takeoff_altitude` (1.0 m),
`takeoff_alt_min` / `takeoff_alt_max` (0.2 / 2.5 m), `arm_timeout` (2.0 s). The `command`
plugin needs `sys_status` (armed flag) and `altitude` to confirm arming and to climb.

magisros has no position or velocity controller. It exposes the sticks (`drone_command`,
`rc/override`), the commands and the telemetry; build controllers on top
(`magis_bringup` README, section 6).

`ros2 run magisros plutonode` starts it as a drop-in for pluto_ros2_package's `plutonode`:
no namespace, `tcp://192.168.4.1:23`, `/drone_command` (pluto_index 0), `/pluto_service`.

## magis_mocap: world-frame odometry, same topics in sim and on hardware

One node serves every drone and publishes, per drone `<name>`:

| Output | Content |
|---|---|
| `/<name>/odom` (`nav_msgs/Odometry`) | `frame_id: world` (ENU), `child_frame_id: <name>/base_link` (FLU); pose in world; twist (linear + angular) in the **world** frame, mocap style |
| `/<name>/pose` (`geometry_msgs/PoseStamped`) | same pose |
| TF | `world -> <name>/base_link` |

| `source` | Input (default `input_topic`) | Use |
|---|---|---|
| `gazebo` | `nav_msgs/Odometry` `/{name}/gz/odom` | sim (Gazebo ground truth) |
| `pose` | `geometry_msgs/PoseStamped` `/vrpn_mocap/{name}/pose` | OptiTrack / Vicon (vrpn_mocap, mocap4r2, ...); velocity by differencing + low-pass (`velocity_lpf_hz`). Also the overhead camera: `magis_apriltag` publishes `/{name}/tag_pose` and runs this with `input_topic:=/{name}/tag_pose velocity_lpf_hz:=5` |
| `odom` | `nav_msgs/Odometry` `/{name}/odom_in` | any other estimator (UWB, VIO), re-framed |

```bash
ros2 run magisros magis_mocap --ros-args -p count:=4 -p source:=gazebo
ros2 run magisros magis_mocap --ros-args -p drones:="[drone1, drone2]" -p source:=pose -p input_topic:="/vrpn_mocap/{name}/pose"
```

Define the mocap rigid bodies with x forward, y left, z up and the origin at the drone
centre, and a z-up (ENU) mocap world. Use `/<name>/odom` as your controllers' feedback.

With the overhead camera ([`magis_apriltag`](../magis_apriltag/README.md)) the launch files run this node with
`source:=pose input_topic:=/{name}/tag_pose velocity_lpf_hz:=5` (`tag_bridge` publishes the tag-derived body pose), and `source:=gazebo` is
only used by `make sim_without_cam`, for testing.

## rpty: roll, pitch, throttle, yaw

`/droneK/rpty` (`magisros_msgs/msg/Rpty`, plugin `rc_io`): `roll`, `pitch`, `throttle`, `yaw`
in µs (1000..2000, 1500 = centre). The values are stored and held until the next message
(a timer re-applies them at 20 Hz) and override the sticks of a held `drone_command`; the
newest source wins. `0` releases a channel, all four `0` release the override. It has no AUX
channels and cannot arm. `rpty_timeout` (s, default 0 = hold) releases it after that long
without a message. With the controller running set `rpty_timeout` to about 0.3 (the controller
streams `rpty` at 50 Hz), so a dead controller cannot leave a stale tilt held.

```bash
ros2 topic pub -r 10 /drone1/rpty magisros_msgs/msg/Rpty "{roll: 1500, pitch: 1560, throttle: 1500, yaw: 1500}"
```

## How it flies the firmware
- RC is streamed at 50 Hz from its own thread. AUX channels hold arm and mode
  (Rx_ESP mapping: AUX3 = alt hold, AUX4 = arm).
- `drone_command` (`pluto_compat`) sets all 8 channels and, like plutonode, is **held** until
  the next one (`pluto_latch`, default true). A newer `rc/override` or the takeoff climb takes
  the sticks, and the held AUX switches stay. With `pluto_latch:=false` a command expires after
  0.5 s, and the drone then holds altitude with its arm and mode switches kept.
- Each drone listens on `/droneK/drone_command` and on `/drone_command` with
  `pluto_index == K−1` (parameter `pluto_index`, `pluto_global`). Telemetry for index 0
  goes to `/pluto_service`.
- Arm: the `arm` service sets the **arm latch**: the ARM switch (AUX4) goes to 1500 with
  throttle held low, and the service waits for the FCU to report armed. AUX4 is forced from
  the latch in `compute_rc`, the one place the final channels are built: `drone_command`
  `rc_aux4: 1500` cannot arm (unless `allow_msg_arming`), `rc_aux4: 1000` while armed disarms.
- Takeoff: refused unless armed, then a guided climb (the firmware's alt hold is
  velocity mode, `(rc-1500)/4` cm/s) on the firmware altitude estimate, then centre the stick
  to hold. `drone_command` `command_type: 1` calls the same function. The firmware's own MSP
  take-off command is never sent. A `drone_command` held from before take-off resumes after
  the climb.
- Modes: `set_mode` ALTHOLD, ANGLE (manual throttle: the throttle stick is the motor power),
  DEV_ON / DEV_OFF. ANGLE on the ground is just set (throttle from `rc/override`). **In flight**
  ANGLE is allowed only while flying and while a stick source (`rpty`) is already sending a
  throttle (used by `magis_control` `z_mode: direct`), and only as long as it keeps sending one:
  when the throttle is released, `rpty` stops for `manual_throttle_timeout` (0.5 s), the drone
  disarms or `land` is called, magisros switches back to ALTHOLD with centred sticks in the same
  RC frame, so the drone holds altitude instead of dropping to idle throttle.
- Land: the firmware's LAND command (`land` service or `command_type: 2`). When the FCU
  disarms on its own (land, failsafe, crash), or the FCU link drops, the arm latch is
  cleared and the ARM channel released, including in a held `drone_command`, so the firmware
  cannot re-arm; `arm` is needed again. `arm false` is the kill switch and works in the air.

The default plugins are `sys_status, imu, altitude, battery, rc_io, command`. `pluto_compat`
(`drone_command`) is **not** loaded by default; add it with `plugin_allowlist` to use
`drone_command` or the keyboard teleop. Choose plugins with the `plugin_allowlist` parameter. From `magis_bringup` that's
`make sim_without_cam N PLUGINS=a,b,...` / `make sim_with_camera N PLUGINS=...` / `make real PLUGINS=...` (launch argument `plugins:=`).

Python 3.10 (ROS 2 Humble, Ubuntu 22.04); no Humble-specific APIs. All parameters are declared with the
type of their default, as Humble requires.

# magisros

MAVROS-like ROS 2 interface to MagisV2 / Pluto flight controllers over MSP. The
same node drives a real Pluto (`tcp://192.168.4.1:23`) or MagisV2 SITL
(`tcp://127.0.0.1:5761+10N`).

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
| `rc_io` | `~/rc/in`, `~/rc/override` |
| `command` | `~/cmd/arming`, `~/cmd/takeoff`, `~/cmd/land`, `~/set_mode` |
| `pluto_compat` | `drone_command` + global `/drone_command` (`pluto_index`), `drone_ap_command`, `/pluto_service`: the `plutonode` interface of `pluto_ros2_package` |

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
| `gazebo` | `nav_msgs/Odometry` `/{name}/gz/odom` | sim (`sim.launch.py` starts it) |
| `pose` | `geometry_msgs/PoseStamped` `/vrpn_mocap/{name}/pose` | OptiTrack / Vicon (vrpn_mocap, mocap4r2, ...); velocity by differencing + low-pass (`velocity_lpf_hz`) |
| `odom` | `nav_msgs/Odometry` `/{name}/odom_in` | any other estimator (UWB, VIO), re-framed |

```bash
ros2 run magisros magis_mocap --ros-args -p count:=4 -p source:=gazebo
ros2 run magisros magis_mocap --ros-args -p drones:="[drone1, drone2]" -p source:=pose -p input_topic:="/vrpn_mocap/{name}/pose"
```

Define the mocap rigid bodies with x forward, y left, z up and the origin at the drone
centre, and a z-up (ENU) mocap world. Use `/<name>/odom` as your controllers' feedback.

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
- Takeoff: arm with throttle low, then a guided climb (the firmware's alt hold is
  velocity mode, `(rc-1500)/4` cm/s), then centre the stick to hold.
- Modes: `set_mode` ALTHOLD, ANGLE (manual throttle from `rc/override`; refused while armed),
  DEV_ON / DEV_OFF.
- Land: the firmware's LAND command. When the FCU disarms on its own (land,
  failsafe, crash), magisros releases the ARM channel, including in a held
  `drone_command`, so the firmware cannot re-arm.

Choose plugins with the `plugin_allowlist` parameter. From `magis_bringup` that's
`make sim N PLUGINS=a,b,...` / `make real PLUGINS=...` (launch argument `plugins:=`).

Python 3.8 (Foxy); no Foxy-specific APIs.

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
| `setpoint_velocity` | `~/setpoint_velocity/cmd_vel` (`TwistStamped`), `cmd_vel_unstamped` |
| `pluto_compat` | `drone_command`, `drone_ap_command`, `pluto_service` (from `pluto_ros2_package`) |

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
centre, and a z-up (ENU) mocap world. `setpoint_velocity` reads `/<name>/odom`.

## How it flies the firmware
- RC is streamed at 50 Hz from its own thread. AUX channels hold arm and mode
  (Rx_ESP mapping: AUX3 = alt hold, AUX4 = arm). The newest fresh stick source wins
  (`rc/override`, `setpoint_velocity`, takeoff climb); `pluto_compat` can take all 8 channels.
- Takeoff: arm with throttle low, then a guided climb (the firmware's alt hold is
  velocity mode, `(rc-1500)/4` cm/s), then centre the stick to hold.
- Modes: `set_mode` ALTHOLD, ANGLE (manual throttle from `rc/override`; refused while armed),
  DEV_ON / DEV_OFF.
- `pluto_compat`: if the `drone_command` stream stops for 0.5 s, its arm and mode switches are
  kept and the sticks centre (hold altitude); the drone does not disarm.
- Land: the firmware's LAND command. When the FCU disarms on its own (land,
  failsafe, crash) magisros releases its ARM channel so the firmware cannot re-arm.
- `setpoint_velocity` closes the horizontal loop with odometry (`odom_topic`, default
  `/<ns>/odom` from `magis_mocap`), because the firmware only takes stick angles.
  `stick_per_deg` = 14 µs per degree of tilt, measured from the firmware's angle mode
  in SITL (verify on the real drone). Measured in Gazebo: 0.3 m/s command -> 0.25 m/s
  within ~2 s, brakes on release.

Choose plugins with the `plugin_allowlist` parameter. From `magis_bringup` that's
`make sim N PLUGINS=a,b,...` / `make real PLUGINS=...` (launch argument `plugins:=`). For
example, drop `setpoint_velocity` when your own controller sends `rc/override`.

Python 3.8 (Foxy); no Foxy-specific APIs.

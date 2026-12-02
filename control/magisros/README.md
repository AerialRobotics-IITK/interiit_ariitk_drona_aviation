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
| `rc_io` | `~/rc/in`, `~/rc/override` (expires after 0.5 s), `rpty` (`magisros_msgs/Rpty`: roll, pitch, throttle, yaw in µs, held until the next message; 0 releases a channel, all 0 releases the override; `/droneK/rpty`; parameter `rpty_timeout`, default 0.5 s, 0 = hold). Sticks only: it cannot arm |
| `command` | `arm` (`std_srvs/SetBool`), `take_off` (`magisros_msgs/TakeOff`), `land` (`std_srvs/SetBool`): relative names: `/droneK/arm`, `/droneK/take_off`, `/droneK/land` in namespace droneK, `/arm`, `/take_off`, `/land` with `plutonode`; deprecated aliases `~/cmd/arming`, `~/cmd/takeoff`, `~/cmd/land`; `~/set_mode` |
| `pluto_compat` | `drone_command` + global `/drone_command` (`pluto_index`), `drone_ap_command`, `/pluto_service`: the `plutonode` interface of `pluto_ros2_package` |

```bash
ros2 service call /drone1/arm std_srvs/srv/SetBool "{data: true}"
ros2 service call /drone1/take_off magisros_msgs/srv/TakeOff "{altitude: 1.0}"
ros2 service call /drone1/land std_srvs/srv/SetBool "{data: true}"
ros2 service call /drone1/arm std_srvs/srv/SetBool "{data: false}"   # kill switch
```

Arming is a safety switch: `take_off` is refused unless the drone was armed with `arm`.
`take_off` only lifts the drone off the ground (`liftoff_height`, 0.10 m, firmware altitude hold: the throttle stick asks for a climb).
How far it has climbed is read from **odom z** (`liftoff_source: odom`, default): the lift-off is done when `odom z >= z0 + liftoff_height -
liftoff_tolerance` (0.02 m), z0 = odom z when `take_off` was called. The firmware altitude (barometer + accelerometer) is NOT used any more: indoors
it drops by about 0.8 m when the motors idle and reads +0.25 m on the floor after they stop. `liftoff_source: fc` brings the old behaviour back.
If the odom is lost for `liftoff_odom_lost` (1 s) during the climb, or the height is not reached in 10 s, no `cmd_pos` is sent and the log says why
("lift-off odom lost / timeout (odom z ..., needed ...)"). "Already flying" is odom z at least `flying_height` (0.10 m) above the floor
(odom z while disarmed), with the firmware altitude only as the fallback when there is no fresh odom.
It records the pose from `/droneK/odom` when called (refused without fresh odom, `odom_timeout`
0.3 s) and, at lift-off, publishes one `/droneK/cmd_pos` (x, y, yaw as recorded, z = start z +
`altitude`). The [magis_swarm_control](../../swarm/magis_swarm_control) controller must be running: it reads
the hand-off, climbs the rest of the way and holds x/y/z/yaw, so the drone does not drift. Launch it
in a new terminal before taking off (`ros2 launch magis_swarm_control swarm_control.launch.py
count:=4 use_sim_time:=true`, without `use_sim_time` on a real drone) and leave it running; it calls
`arm` / `take_off` / `land` itself when you send `ARM`, `TAKEOFF`, `LAND` on `/swarm/command`.
Without a controller the drone just hovers at lift-off height (a warning is logged).
`rpty_timeout` is 0.5 s by default, so magisros takes the sticks back (centred, altitude hold) if the controller dies.
Parameters: `allow_msg_arming` (false), `default_takeoff_altitude` (1.0 m),
`takeoff_alt_min` / `takeoff_alt_max` (0.2 / 2.5 m), `arm_timeout` (2.0 s). The `command`
plugin needs `sys_status` (armed flag) and `altitude` to confirm arming and to climb.

magisros has no position or velocity controller. It exposes the sticks (`drone_command`,
`rc/override`), the commands and the telemetry; build controllers on top
(`magis_bringup` README, section 6).

`ros2 run magisros plutonode` starts it as a drop-in for pluto_ros2_package's `plutonode`:
no namespace, `tcp://192.168.4.1:23`, `/drone_command` (pluto_index 0), `/pluto_service`.

## drone_odom_publisher: world-frame odometry, same topics in sim and on hardware

One node serves every drone and publishes, per drone `<name>`:

| Output | Content |
|---|---|
| `/<name>/odom` (`nav_msgs/Odometry`) | `frame_id: world` (ENU), `child_frame_id: <name>/base_link` (FLU); pose in world; twist (linear + angular) in the **world** frame, mocap style |
| `/<name>/pose` (`geometry_msgs/PoseStamped`) | same pose |
| TF | `world -> <name>/base_link` |

| `source` | Input (default `input_topic`) | Use |
|---|---|---|
| `pose` | `geometry_msgs/PoseStamped` `/vrpn_mocap/{name}/pose` | OptiTrack / Vicon (vrpn_mocap, mocap4r2, ...); velocity by differencing + low-pass (`velocity_lpf_hz`) |
| `odom` | `nav_msgs/Odometry` `/ekf2/{name}/odom` | any estimator (ekf_fusion, UWB, VIO), re-framed. ekf_fusion (mode px4: `make ekf_fusion`, in simulation and on hardware) publishes this. There is no Gazebo ground-truth source any more |
| `pose_velocity` | `PoseStamped` `/real/mocap/{name}/pose` + `TwistStamped` `/real/mocap/{name}/velocity`, both in the inertial frame (`velocity_topic`, `velocity_timeout`) | the lab mocap (Qualisys): combined into one `/droneK/odom`; no odom while the velocity is older than `velocity_timeout` |

```bash
ros2 run magisros drone_odom_publisher --ros-args -p count:=4 -p source:=odom
ros2 run magisros drone_odom_publisher --ros-args -p drones:="[drone1, drone2]" -p source:=pose -p input_topic:="/vrpn_mocap/{name}/pose"
```

Define the mocap rigid bodies with x forward, y left, z up and the origin at the drone
centre, and a z-up (ENU) mocap world. Use `/<name>/odom` as your controllers' feedback.

## rpty: roll, pitch, throttle, yaw

`/droneK/rpty` (`magisros_msgs/msg/Rpty`, plugin `rc_io`): `roll`, `pitch`, `throttle`, `yaw`
in µs (1000..2000, 1500 = centre). The values are stored and held until the next message
(a timer re-applies them at 20 Hz) and override the sticks of a held `drone_command`; the
newest source wins. `0` releases a channel, all four `0` release the override. It has no AUX
channels and cannot arm. `rpty_timeout` (s, default 0.5; 0 = hold) releases it after that long
without a message: the sticks centre and the altitude hold keeps the drone level (the controller
streams `rpty` at 50 Hz), so a dead controller cannot leave a stale tilt held. The link (`fcu.py`)
reads with a 0.25 s timeout and waits 0.25 s before it reconnects.

```bash
ros2 topic pub -r 10 /drone1/rpty magisros_msgs/msg/Rpty "{roll: 1500, pitch: 1560, throttle: 1500, yaw: 1500}"
```

## FCU link timing
The TCP link (`fcu.py`) reads with a 0.25 s socket timeout (`READ_TIMEOUT`; only the wake-up interval,
a quiet link is not an error) and retries a failed connect or a lost link every 0.25 s (`RETRY_WAIT`),
without a limit; one connect attempt gives up after 3 s. A stalled but open connection is not a lost link.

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
- Modes: `set_mode` ALTHOLD, ANGLE (manual throttle from `rc/override`; refused while armed),
  DEV_ON / DEV_OFF.
- Land: the firmware's LAND command (`land` service or `command_type: 2`). When the FCU
  disarms on its own (land, failsafe, crash), or the FCU link drops, the arm latch is
  cleared and the ARM channel released, including in a held `drone_command`, so the firmware
  cannot re-arm; `arm` is needed again. `arm false` is the kill switch and works in the air.

The default plugins are `sys_status, imu, altitude, battery, rc_io, command`. `pluto_compat`
(`drone_command`) is **not** loaded by default; add it with `plugin_allowlist` to use
`drone_command` or the keyboard teleop. Choose plugins with the `plugin_allowlist` parameter. From `magis_bringup` that's
`make drones PLUGINS=a,b,...` (launch argument `plugins:=`), in the gazebo or a real profile.

Python 3.8 (Foxy); no Foxy-specific APIs.

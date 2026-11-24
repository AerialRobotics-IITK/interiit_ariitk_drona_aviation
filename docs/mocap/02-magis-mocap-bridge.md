# 02. `magis_mocap`: the odometry bridge

Source: `src/magisros/magisros/magisros/mocap.py` (executable `magis_mocap` in package `magisros`).

It produces the same output on every platform, so controllers do not care where the pose comes from:

| Output (per drone `<name>`, e.g. `drone1`) | Type | Content |
|---|---|---|
| `/<name>/odom` | `nav_msgs/Odometry` | `frame_id` = `world` (ENU, z up), `child_frame_id` = `<name>/base_link` (FLU). Pose in world. Twist (linear and angular) in the **world** frame, mocap style. |
| `/<name>/pose` | `geometry_msgs/PoseStamped` | the same pose |
| TF | `world -> <name>/base_link` | broadcast when `publish_tf` is true |

## Sources (`source` parameter)

| `source` | Input | Default `input_topic` | Velocity |
|---|---|---|---|
| `gazebo` | `nav_msgs/Odometry` ground truth from the Gazebo p3d plugin | `/{name}/gz/odom` | from the message |
| `pose` | `geometry_msgs/PoseStamped` from a mocap system (OptiTrack / Vicon via `vrpn_mocap`, `mocap4r2`, ...) | `/vrpn_mocap/{name}/pose` | estimated by differencing + first-order low-pass (`velocity_lpf_hz`); angular velocity from `dq = q * q_prev^-1` |
| `odom` | `nav_msgs/Odometry` from another estimator (UWB, VIO, the ArUco camera EKF) | `/{name}/odom_in` (this repo) | from the message, re-framed only |

`{name}` in `input_topic` is replaced by the drone name.

## Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `count` | 1 | number of drones, named `drone1..droneN` |
| `drones` | `[""]` | explicit names, overrides `count` |
| `source` | `gazebo` | `gazebo`, `pose` or `odom` |
| `input_topic` | `""` | topic template; empty = the source's default |
| `world_frame` | `world` | frame id of the output |
| `publish_tf` | `true` | broadcast TF |
| `velocity_lpf_hz` | 15.0 | low-pass cut-off of the differenced velocity (`pose` only; 0 = off) |
| `timeout` | 0.5 s | a warning `"<name>: no <source> input"` is logged when the input stops (3 s grace before the first message) |

Input subscriptions are best-effort QoS (depth 5) so they accept both mocap streams and Gazebo's reliable topic.
Duplicate or out-of-order stamps are dropped in the `pose` source.

## Running it

```bash
ros2 run magisros magis_mocap --ros-args -p count:=4 -p source:=gazebo -p use_sim_time:=true
ros2 run magisros magis_mocap --ros-args -p drones:="[drone1, drone2]" -p source:=pose \
    -p input_topic:="/vrpn_mocap/{name}/pose"
```

* `make sim N` starts it with `source:=gazebo`.
* `make real FCU=url1,url2` starts one `magisros` per flight controller and `magis_mocap` with `source:=pose`
  (`real.launch.py` arguments `mocap`, `mocap_source`, `mocap_topic`; `MOCAP=false` turns it off).
* With cameras instead of a mocap system: `make real ... CAMERAS=true` runs `magis_mocap` with `source:=odom` so the ArUco
  `odom_in` becomes `/droneK/odom`.

## Rigid-body rules (real drones)

1. Name the Qualisys / OptiTrack rigid bodies `drone1`, `drone2`, ... (or set `mocap_topic`).
2. Define the body axes **x forward, y left, z up** with the origin at the drone centre.
3. The mocap world must be **z up (ENU)**. For a Y-up world, fix the world frame in the mocap software; `magis_mocap` does not
   convert axes. (`mocap_udp_receiver` can, via `y_up`, but that is the ground-truth path, not this one.)
4. Use `/<name>/odom` as feedback; `magisros` never feeds odom into the firmware.

## Feeding `magis_mocap` from the lab's ROS 1 mocap

`magis_mocap` expects `PoseStamped` on `/vrpn_mocap/{name}/pose`. The lab's mocap lives in ROS 1, so there are two options:

* run `mocap_udp_receiver` (path B) and point `magis_mocap` at its topic:
  `-p source:=pose -p input_topic:=/mocap/plate/pose` (single drone; the plate body is the drone), or
* for several drones, give each its own `PoseStamped` topic (Foxy has no `topic_tools` relay, so republish with a small node).

The plate pose is the raw rigid-body pose in the mocap frame (`frame_id: mocap`), so its body axes must follow rule 2.

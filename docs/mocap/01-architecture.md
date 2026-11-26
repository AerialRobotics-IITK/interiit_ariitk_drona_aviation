# 01. Architecture

## Components

| Component | Where | Language / runtime | Role |
|---|---|---|---|
| Qualisys driver (`mocap_qualisys`) | lab PC | ROS 1 | publishes `/qualisys/<body>/pose` and `/velocity` |
| `src/magis_mocap_udp/lab_pc/ros1_udp_sender_pose_velocity.py` | lab PC | ROS 1, Python 2 or 3 | the sender: pose + inertial velocity of up to 3 bodies, 100 Hz, `!I45d` |
| `rishabh_inter_iit.launch` | lab PC | roslaunch | starts the Qualisys driver and the sender (`target_ip:=` required) |
| `magis_mocap_udp/probe.py` | our PC | plain Python, no ROS | raw UDP check (`make mocap_probe`) |
| `mocap_udp_receiver` | our PC | ROS 2 Foxy | UDP -> `/real/mocap/{camera,drone1..drone4,aruco_marker1}/{pose,velocity}` |
| `mocap_extrinsics` | our PC | offline, reads a bag | camera pose in the mocap frame |
| `localization_eval` (`truth_node`, `eval_node`, report) | our PC | ROS 2 / offline | raw detection vs EKF vs mocap: live plots, CSV runs, reports (`make eval`, `make report`, `make replay`) |
| `drone_odom_publisher` | our PC | ROS 2 (`magisros`) | pose source -> `/droneK/odom`, `/droneK/pose`, TF |

## Data flow (ground truth path)

```
Qualisys -> /qualisys/{cam,pluto_1..pluto_4,marker_1}/{pose,velocity} (ROS 1, lab PC)
        -> sender: packs "!I90d" (seq + 6 bodies), 724 B ("!I45d", 364 B, for up to 3 bodies)
        -> UDP port 5555 -> our PC
        -> mocap_udp_receiver: decode, drop repeats, map clock, optional Y-up -> Z-up
        -> /real/mocap/camera, drone1..drone4, aruco_marker1 /pose  (+ /velocity per body: PoseStamped + TwistStamped, inertial frame, nothing else)
        -> ros2 bag record (make record) -> mocap_extrinsics; and live: truth_node -> eval_node (make eval)
```

Packet bodies: **body 1 = camera** (`/qualisys/cam`), **bodies 2 to 5 = the drones** (`/qualisys/pluto_1` to `pluto_4`: drone K is the
drone with ArUco id K), **body 6 = the ArUco plate on its stand** (`/qualisys/marker_1`, not on a drone), as `bodies` in
`rishabh_inter_iit.launch`. The receiver default `body_names:=camera,drone1,drone2,drone3,drone4,aruco_marker1` (slots 1 to 6) follows this.

## Frames and conventions

* Mocap world frame: whatever the lab calibrated, **Z up** expected. If it is Y-up use `MOCAP_YUP=true` (maps `x, y, z -> x, -z, y`).
  The receiver's `frame_id` is `mocap`.
* Euler angles: ZYX, roll/pitch/yaw in degrees, same convention as `aruco_detection.geometry`.
* Drone `base_link`: FLU (x forward, y left, z up). The ArUco marker lies on top of the drone, 32 mm above `base_link`
  (`MARKER_DZ`); marker +y points to the nose. `truth_node` expresses the mocap plate exactly like
  `/ekf2/droneK/odom`.
* `drone_odom_publisher` world frame is `world` (ENU, z up).

## Time

The lab PC clock is generally not synchronised with ours (offsets of tens of seconds were seen). `stamp:=auto` maps the
sender's stamp to our clock using the running minimum of (receive time - send time), so mocap timing is kept without NTP.
See [05-receiver.md](05-receiver.md).

## Network

Single UDP port 5555 (pose + velocity stream). Every `make` target runs Docker with `--network host`, so no port mapping is needed; only the host firewall matters.

## File map (what was added to this repo)

```
docs/mocap/                          this documentation
src/magis_mocap_udp/                 ROS 2 package (receiver, extrinsics, compare, probe, protocol, SE(3) math)
  lab_pc/                            files to copy to the lab PC (the sender, a UDP test sender)
  launch/mocap.launch.py             the receiver (options: magis_bringup/config/real.yaml)
  test/                              unit tests (protocol, extrinsics fit on synthetic data)
rishabh_inter_iit.launch             lab PC roslaunch file (driver + sender)
src/magis_bringup/Makefile           mocap, record, eval, runs, report, replay, mocap_extrinsics, mocap_probe targets
.gitignore                           mocap_bags/, calibration/output/, lab_pc_debug.zip
```

`drone_odom_publisher` itself (`src/magisros/magisros/magisros/drone_odom_publisher.py`) and the real drone step (`make drones`) were already in this repo.

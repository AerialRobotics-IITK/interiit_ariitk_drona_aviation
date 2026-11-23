# 01. Architecture

## Components

| Component | Where | Language / runtime | Role |
|---|---|---|---|
| Qualisys driver (`mocap_qualisys`) | lab PC | ROS 1 | publishes `/qualisys/<body>/pose` and `/velocity` |
| `ros1_udp_sender.py` / `rishabh_ros1_udp_sender.py` | lab PC | ROS 1, Python 3 | lab sender: two bodies + heave stream, fixed 100 Hz timer |
| `src/magis_mocap_udp/lab_pc/ros1_udp_sender_mocap.py` | lab PC | ROS 1, Python 2 or 3 | our sender: sends per new pose, pose topics only |
| `rishabh_inter_iit.launch` | lab PC | roslaunch | starts the Qualisys driver and the lab sender with the right topics |
| `magis_mocap_udp/probe.py` | our PC | plain Python, no ROS | raw UDP check (`make mocap_probe`) |
| `mocap_udp_receiver` | our PC | ROS 2 Foxy | UDP -> `/mocap/plate/*`, `/mocap/camera/*` |
| `ros2_udp_receiver.py` (repo root) | our PC | ROS 2 | the lab's original receiver (qualisys-style topics, heave stream) |
| `aruco_rpy` | our PC | ROS 2 | roll/pitch/yaw in degrees of `/droneK/odom_in` (and `odom_filtered` if present) |
| `mocap_extrinsics` | our PC | offline, reads a bag | camera pose in the mocap frame |
| `mocap_compare` | our PC | offline, reads a bag | accuracy of the camera vs the mocap |
| `magis_mocap` | our PC | ROS 2 (`magisros`) | pose source -> `/droneK/odom`, `/droneK/pose`, TF |

## Data flow (ground truth path)

```
Qualisys -> /qualisys/cam/pose, /qualisys/marker_1/pose (ROS 1, lab PC)
        -> sender: packs "!I30d" (seq + body1 + body2), 244 B
        -> UDP port 5555 -> our PC
        -> mocap_udp_receiver: decode, drop repeats, map clock, optional Y-up -> Z-up
        -> /mocap/plate/{pose,velocity,rpy_deg}, /mocap/camera/{...}
        -> (with cameras_mocap.yaml) /mocap/plate/{drone_pose,drone_rpy_deg}
        -> ros2 bag record (make mocap_record) -> mocap_extrinsics / mocap_compare
```

Packet bodies: **body 1 = camera** (`/qualisys/cam`, the lab sender's "mf" slot), **body 2 = plate / drone** (`/qualisys/marker_1`,
the "ship" slot). The receiver defaults (`camera_body=1`, `plate_body=2`) follow this.

## Frames and conventions

* Mocap world frame: whatever the lab calibrated, **Z up** expected. If it is Y-up use `MOCAP_YUP=true` (maps `x, y, z -> x, -z, y`).
  The receiver's `frame_id` is `mocap`.
* Euler angles: ZYX, roll/pitch/yaw in degrees, same convention as `magis_aruco.geometry`.
* Drone `base_link`: FLU (x forward, y left, z up). The ArUco marker lies on top of the drone, 32 mm above `base_link`
  (`MARKER_DZ`); marker +y points to the nose. `/mocap/plate/drone_pose` expresses the mocap plate exactly like
  `/droneK/odom_in`.
* `magis_mocap` world frame is `world` (ENU, z up).

## Time

The lab PC clock is generally not synchronised with ours (offsets of tens of seconds were seen). `stamp:=auto` maps the
sender's stamp to our clock using the running minimum of (receive time - send time), so mocap timing is kept without NTP.
See [05-receiver.md](05-receiver.md).

## Network

Single UDP port 5555 (pose/velocity stream). The lab sender additionally sends a heave stream on 5556, which only the
lab's own `ros2_udp_receiver.py` uses. Every `make` target runs Docker with `--network host`, so no port mapping is needed; only the host firewall matters.

## File map (what was added to this repo)

```
docs/mocap/                          this documentation
src/magis_mocap_udp/                 ROS 2 package (receiver, rpy node, extrinsics, compare, probe, protocol, SE(3) math)
  lab_pc/                            files to copy to the lab PC (senders, debug kit)
  launch/mocap.launch.py             receiver + aruco_rpy
  test/                              unit tests (protocol, extrinsics fit on synthetic data)
ros1_udp_sender.py                   lab sender (original)
rishabh_ros1_udp_sender.py           lab sender, topic defaults for this setup
ros2_udp_receiver.py                 lab receiver (original)
rishabh_inter_iit.launch             lab PC roslaunch file
src/magis_bringup/Makefile           mocap, mocap_record, mocap_extrinsics, mocap_compare, mocap_probe targets
.gitignore                           mocap_bags/, calibration/output/, lab_pc_debug.zip
```

`magis_mocap` itself (`src/magisros/magisros/magisros/mocap.py`) and `make real` were already in this repo.

# Mocap documentation

Everything about motion capture (mocap) in this workspace: how the position of a drone (or of an ArUco plate) gets from the
lab's Qualisys system into ROS 2, how it becomes `/droneK/odom`, and how it is used to calibrate and measure the camera
tracking.

There are **two separate mocap paths**. They are independent and can be used together.

| Path | Packages | Purpose | Doc |
|---|---|---|---|
| **A. `magis_mocap`** (odometry bridge) | `magisros` (`magisros/mocap.py`) | Turns any pose source into the drone's world-frame `/droneK/odom`, `/droneK/pose` and TF. This is what the controllers fly on. | [02](02-magis-mocap-bridge.md) |
| **B. Mocap over UDP** (ground truth) | `magis_mocap_udp`, `ros1_udp_sender.py`, `ros2_udp_receiver.py` | Brings the lab's **ROS 1** mocap into ROS 2 over plain UDP (no `ros1_bridge`) as `/mocap/plate/*` and `/mocap/camera/*`. Used to calibrate the camera extrinsics and to measure the accuracy of the ArUco tracking. | [03](03-udp-protocol.md) to [07](07-recording-analysis.md) |

```
 LAB PC (ROS 1)                                      OUR PC (ROS 2 Foxy, Docker)
 Qualisys driver /qualisys/<body>/pose
        |
 ros1_udp_sender*.py --- UDP :5555, 244 B, 100 Hz --> mocap_udp_receiver --> /mocap/plate/{pose,velocity,rpy_deg}
                                                                         \-> /mocap/camera/{pose,velocity,rpy_deg}
                                                      (path B: ground truth, calibration, accuracy)

 vrpn_mocap / mocap4r2 / Gazebo / ArUco EKF --> magis_mocap --> /droneK/odom, /droneK/pose, TF world->droneK/base_link
                                                      (path A: feedback for the controllers)
```

## Pages

| Page | Contents |
|---|---|
| [01-architecture.md](01-architecture.md) | the whole picture: nodes, topics, frames, timing, file map |
| [02-magis-mocap-bridge.md](02-magis-mocap-bridge.md) | `magis_mocap`: sources, parameters, frames, `make real`, rigid-body rules |
| [03-udp-protocol.md](03-udp-protocol.md) | the UDP packet formats, byte layout, the sender/receiver scripts in the repo root |
| [04-lab-pc-setup.md](04-lab-pc-setup.md) | the lab PC side: ROS 1 senders, the debug kit, the launch file |
| [05-receiver.md](05-receiver.md) | `mocap_udp_receiver`: topics, parameters, time stamps, health messages, `make mocap`, `make mocap_probe` |
| [06-calibration.md](06-calibration.md) | camera extrinsics in the mocap frame (`make mocap_extrinsics`) |
| [07-recording-analysis.md](07-recording-analysis.md) | `make mocap_record`, bag contents, `make mocap_compare` |
| [08-troubleshooting.md](08-troubleshooting.md) | symptom -> cause -> fix |
| [09-reference.md](09-reference.md) | every make target and variable, parameters, files, tests |

Package-level README (kept next to the code, authoritative for the tools): [`src/magis_mocap_udp/README.md`](../../src/magis_mocap_udp/README.md).

## Quick start (path B, ground truth over UDP)

```bash
# 0. once: build (magis_mocap_udp is in COLCON_PATHS)
make build

# 1. our PC: is anything arriving?  (no ROS needed)
hostname -I                      # note our IP, e.g. 192.168.1.219
sudo ufw allow 5555/udp          # if ufw is on
make mocap_probe

# 2. lab PC (ROS 1): start a sender that targets our IP
python rishabh_ros1_udp_sender.py _target_ip:=192.168.1.219
#    or  python ros1_udp_sender_mocap.py _target_ip:=192.168.1.219 _plate_pose:=/qualisys/marker_1/pose _camera_pose:=/qualisys/cam/pose

# 3. our PC: the ROS 2 receiver
make mocap                       # logs every 5 s
make run CMD="ros2 topic echo /mocap/plate/rpy_deg"

# 4. calibrate the camera in the mocap frame, then record and compare
make aruco 1 ARGS="dictionary:=CUSTOM_3X3"   # terminal A (camera node running, see 06)
make mocap_record NAME=calib     # terminal B: move the plate for 60-120 s, Ctrl-C
make mocap_extrinsics BAG=mocap_bags/calib_<date>_<time> MARKER_MM=50
make mocap_compare   BAG=mocap_bags/<test bag> MARKER_MM=50
```

## Quick start (path A, drones flying on mocap)

```bash
make real FCU=tcp://192.168.1.101:23,tcp://192.168.1.102:23     # magisros per drone + magis_mocap on /vrpn_mocap/droneK/pose
```

See [02-magis-mocap-bridge.md](02-magis-mocap-bridge.md).

## Status of this port

These pieces were ported from the `interiit_ariitk_drona_aviation` working repo into this repo. The tools are unchanged; two
differences come from this repo's older `magis_aruco`:

* `magis_aruco` here has no `world_offset` / `attitude_offset_deg` parameters and publishes no `/droneK/odom_filtered`. The
  recorder and the tools tolerate that (the topics are simply absent); the comparison then uses `odom_in` and the recomputed
  single-frame PnP. Details in [07](07-recording-analysis.md).
* `make aruco` here only starts the detector + EKF (options through `ARGS="cameras_file:=... dictionary:=CUSTOM_3X3"`, marker size
  `MARKER_CM`); it has no `CAM1`, `MARKER_MM`, `CAMERAS_FILE` or `WORLD_OFFSET` options. `MARKER_MM` works for the mocap tools only.
* `magis_mocap` with `source:=odom` reads `/droneK/odom_in` here (it reads `odom_filtered` in the working repo).

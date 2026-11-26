# Mocap documentation

Everything about motion capture (mocap) in this workspace: how the position of a drone (or of an ArUco plate) gets from the
lab's Qualisys system into ROS 2, how it becomes `/droneK/odom`, and how it is used to calibrate and measure the camera
tracking.

There are **two separate mocap paths**. They are independent and can be used together.

| Path | Packages | Purpose | Doc |
|---|---|---|---|
| **A. `drone_odom_publisher`** (odometry bridge) | `magisros` (`magisros/drone_odom_publisher.py`) | Turns any pose source into the drone's world-frame `/droneK/odom`, `/droneK/pose` and TF. This is what the controllers fly on. | [02](02-drone-odom-publisher.md) |
| **B. Mocap over UDP** (ground truth) | `magis_mocap_udp`, `lab_pc/ros1_udp_sender_pose_velocity.py` | Brings the lab's **ROS 1** mocap into ROS 2 over plain UDP (no `ros1_bridge`) as `/real/mocap/<body>/{pose,velocity}`. Used to calibrate the camera extrinsics and to measure the accuracy of the ArUco tracking. | [03](03-udp-protocol.md) to [07](07-recording-analysis.md) |

```
 LAB PC (ROS 1)                                      OUR PC (ROS 2 Foxy, Docker)
 Qualisys driver /qualisys/<body>/pose
        |
 ros1_udp_sender_pose_velocity.py --- UDP :5555, 364 B (3 bodies) or 724 B (4 to 6), 100 Hz --> mocap_udp_receiver --> /real/mocap/{camera,drone1..drone4,aruco_marker1}/{pose,velocity}
                                                      (path B: ground truth, calibration, accuracy)

 vrpn_mocap / mocap4r2 / Gazebo / ArUco EKF --> drone_odom_publisher --> /droneK/odom, /droneK/pose, TF world->droneK/base_link
                                                      (path A: feedback for the controllers)
```

## Pages

| Page | Contents |
|---|---|
| [01-architecture.md](01-architecture.md) | the whole picture: nodes, topics, frames, timing, file map |
| [02-drone-odom-publisher.md](02-drone-odom-publisher.md) | `drone_odom_publisher`: sources, parameters, frames, `make drones`, rigid-body rules |
| [03-udp-protocol.md](03-udp-protocol.md) | the UDP packet formats, byte layout, the sender/receiver scripts in the repo root |
| [04-lab-pc-setup.md](04-lab-pc-setup.md) | the lab PC side: ROS 1 senders, the debug kit, the launch file |
| [05-receiver.md](05-receiver.md) | `mocap_udp_receiver`: topics, parameters, time stamps, health messages, `make mocap`, `make mocap_probe` |
| [06-calibration.md](06-calibration.md) | camera extrinsics in the mocap frame (`make mocap_extrinsics`) |
| [07-recording-analysis.md](07-recording-analysis.md) | the accuracy test of the vision positioning: profile `real-vision-test` and `src/localization_eval` (`make record`, `make eval`, `make report`, `make replay`) |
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

# 2. lab PC (ROS 1): the Qualisys driver + the sender, targeting our IP (see 04)
roslaunch mocap_qualisys rishabh_inter_iit.launch server_address:=<QTM IP> udp_port:=-1 target_ip:=192.168.1.219

# 3. our PC: the ROS 2 receiver
make mocap                       # logs every 5 s
make run CMD="ros2 topic echo /real/mocap/aruco_marker1/pose"

# 4. calibrate the camera in the mocap frame, then run the accuracy test (profile real-vision-test)
make use real-vision-test
make aruco   # terminal A (the camera driver running, see 06)
make record NAME=calib           # terminal B: move the plate for 60-120 s, Ctrl-C
make mocap_extrinsics RUN=calib_<date>_<time>
# then the test: make mocap, camera, aruco, drones, ekf_fusion, eval (live window), make report RUN=latest   (see 07)
```

## Quick start (path A, drones flying on mocap)

**Mocap topic contract (target):** two topics per rigid body, both in the inertial frame: `/real/mocap/<body>/pose` (`PoseStamped`) and
`/real/mocap/<body>/velocity` (`TwistStamped`), since the Qualisys `odom` twist is in the body frame. The lab sender
(`lab_pc/ros1_udp_sender_pose_velocity.py`) sends both in the 3-body `!I45d` packet, the receiver publishes them, and
`drone_odom_publisher` (`source: pose_velocity`) combines the drone's two into `/droneK/odom`.

Every topic name and option is in `src/magis_bringup/config/real.yaml` (edit it there, not on the command line). One terminal
per command; each `make` target is its own Docker container, all on the host network and the same `ROS_DOMAIN_ID`:

```bash
make use real-mocap   # once: the profile of this test (steps: mocap, drones, controller)
make mocap            # terminal A: the UDP receiver -> /real/mocap/{camera,drone1..drone4,aruco_marker1}/{pose,velocity}
make drones           # terminal B: connect the drones (config/drones.yaml or FCU=...) + drone_odom_publisher:
                      #             /real/mocap/{name}/{pose,velocity} -> /droneK/odom  (only the droneK bodies; camera and plate untouched)
make dev              # terminal D: a shell to look: ros2 topic list / hz / echo
make controller      # terminal C: the controller (magis_swarm_control, use_sim_time false) on /droneK/odom
```

`make drones` and `make mocap` both run in the foreground (Ctrl-C stops them); `make stop` stops every `magis-*` container.

See [02-drone-odom-publisher.md](02-drone-odom-publisher.md).

## Status of this port

These pieces were ported from the `interiit_ariitk_drona_aviation` working repo into this repo. Two things differ:

* There is no first-stage camera EKF any more (no `/droneK/odom_in`, `odom_filtered`): the detector publishes the marker corners
  (`/real/camera/markers`) and `ekf_fusion` (mode px4) does the PnP and the filtering: `/ekf2/droneK/odom`. `localization_eval`
  compares that output and the recomputed single-frame PnP with the mocap. Details in [07](07-recording-analysis.md).
* `make aruco` only starts the detector (options through `ARGS="cameras_file:=..."`).
* `drone_odom_publisher` with `source:=odom` reads `/ekf2/droneK/odom` by default.

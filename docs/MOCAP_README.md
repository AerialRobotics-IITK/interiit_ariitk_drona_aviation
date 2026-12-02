# Lab setup and mocap: from an empty room to a flying swarm

Everything about the lab day and the lab's motion capture (mocap, Qualisys): what to bring, what goes to the lab PC, how the mocap gets into ROS 2,
how to fly on it, how to measure the camera in the mocap frame, how to test the accuracy of the camera tracking, how to connect the drones, and the
order to test. Daily commands are in [docs/SCRIPTS_USAGE.md](SCRIPTS_USAGE.md); the camera lens and pose are in [localization/calibration/README.md](../localization/calibration/README.md).

Two computers are involved. Do not mix them up:

| Name | What it is | What runs on it |
|---|---|---|
| **our PC** | the laptop with this repository, Docker, tmux | everything of this repo (`make ...`, `./docker/scripts/swarm_up.sh`), connected to the drones' WiFi |
| **lab PC** | the lab's PC with ROS 1 + QTM / Qualisys | only the mocap driver and our UDP **sender** (ROS 1). It sends the mocap to our PC |

```
 Qualisys cameras -> QTM PC -> lab PC (ROS 1: mocap_qualisys + ros1_udp_sender)
                                   |  UDP :5555 (wired lab LAN, same subnet)
                                   v
 roof camera -----------> our PC (Docker, ROS 2): ./docker/scripts/swarm_up.sh (mocap / camera / drones / ekf_fusion), ./docker/scripts/swarm_controller.sh
                                   |  WiFi, MSP over TCP port 23
                                   v
                            Pluto drones (1 to 4)
```

**Contents:** 1 Checklist · 2 Room and frames · 3 Lab PC · 4 Receiving the mocap · 5 UDP packet · 6 Flying on the mocap · 7 Camera pose in the mocap frame ·
8 Accuracy test · 9 The drones · 10 Experiments and order of the day · 11 Problems · 12 Reference

---

## 1. Checklist (print this)

**Bring**
- [ ] our PC (charged, Docker image built, `make build` done), power strip, active USB cable if the camera is the USB one
- [ ] the roof camera, mounted and calibrated: [localization/calibration/README.md](../localization/calibration/README.md)
- [ ] USB stick with the lab PC files (section 3.1)
- [ ] 1 to 4 Pluto drones with a **printed ArUco marker 1..4** on top (60 mm black square, [localization/calibration/README.md](../localization/calibration/README.md) 1.2), charged batteries, **propellers off** for the first run
- [ ] for the mocap calibration: the drone (or a plate) with the marker and the mocap balls (section 7)
- [ ] tape measure, calipers, tape, a table or box
- [ ] the WiFi name and password of the drones' router (`Ariitk` in `drones.yaml`)

**On our PC, once**
- [ ] `sudo apt install tmux v4l-utils` and Docker
- [ ] `make docker` (once), `make build` (after every `git pull`)
- [ ] `sudo ufw allow 5555/udp` (if `sudo ufw status` says active; the Jetson camera also needs 5600/udp)

---

## 2. The room and the frames

* Room 3 x 3 x 3 m. One camera on the roof centre looking straight down. Flight height about 1 m (takeoff 1.0 m, drone spacing 0.4 m).
  At 1 m below the camera it sees about x +-0.70 m and y +-0.40 m: keep the drones inside that.
* **ENU world frame:** origin on the floor at the room centre, x east (along the long image side), y north (image up), z up.
* **Drone K** means: ArUco marker K on the drone = QTM rigid body `droneK` = ROS name `/droneK` = entry `aruco_id: K` in `drones.yaml`.
* Two position sources, chosen by the experiment (section 10): the **mocap** (`real_mocap`) or the **camera** (roof camera + ArUco marker + EKF, `real_camera`).
  The camera is also checked against the mocap in the **vision test** (`vision_test`, no flight).
* The mocap and the camera each have their own frame:

| File | Frame | For |
|---|---|---|
| `config/localization/calibration/cameras_calibrated.yaml` | the room (ENU), from the board on the floor | the camera flights: the EKF flies with it |
| `config/localization/calibration/cameras_mocap.yaml` | the mocap's frame | the accuracy test and the graphs only (section 7) |

* Mocap conventions: world **Z up** (if Y-up: `MOCAP_YUP=true`, maps `x, y, z -> x, -z, y`); Euler angles ZYX in degrees; drone `base_link` is FLU (x forward, y left, z up)
  and the marker lies 32 mm above it with its +y toward the nose. The receiver's `frame_id` is `mocap`; `drone_odom_publisher` publishes in `world`.

---

## 3. Lab PC (ROS 1): the sender

### 3.1 Files (copy with a USB stick; nothing else is needed on the lab PC)

| File in this repo | Goes to (lab PC) | What it is |
|---|---|---|
| `localization/magis_mocap_udp/lab_pc/rishabh_inter_iit.launch` (in the repo) | `~/QROS2/src/motion_capture_system/mocap_qualisys/launch/` | starts the Qualisys driver **and** our sender |
| `localization/magis_mocap_udp/lab_pc/ros1_udp_sender_pose_velocity.py` | `.../mocap_qualisys/scripts/` (then `chmod +x`) | THE SENDER: pose + inertial velocity of up to 6 bodies -> UDP 5555 |
| `localization/magis_mocap_udp/lab_pc/udp_test_send.py` | anywhere | network test: sends known packets, needs no ROS |
| `localization/magis_mocap_udp/lab_pc/README.txt` | anywhere | the same instructions, for the lab PC |

### 3.2 Before you start the sender

1. ROS 1 (Melodic or Noetic) with the `mocap_qualisys` package in `~/QROS2`, QTM running and streaming.
2. In **QTM** define one rigid body each, axes x forward, y left, z up (names are fixed, or change them in the launch file):

   | QTM name | Is | Slot in the packet | Name on our PC |
   |---|---|---|---|
   | `cam` | the roof camera (mocap markers on it) | 1 | `camera` |
   | `drone1` ... `drone4` | the drones | 2 to 5 | `drone1` ... `drone4` |
   | `marker_1` | a plate with balls on its stand (old calibration way) | 6 | `charuco` |

   The slot order is fixed and must equal `body_names` in `config/real.yaml` (`camera,drone1,drone2,drone3,drone4,charuco`).
3. Find the two IPs: the **QTM PC** (`server_address`) and **our PC** (`hostname -I` there: `target_ip`).
   Both PCs on the **same subnet** (wired lab network and WiFi are often different subnets); `ping` must work both ways.

### 3.3 Install and start

```bash
cd ~/QROS2/src/motion_capture_system/mocap_qualisys
cp localization/magis_mocap_udp/lab_pc/rishabh_inter_iit.launch launch/
cp ros1_udp_sender_pose_velocity.py scripts/ && chmod +x scripts/ros1_udp_sender_pose_velocity.py
source ~/QROS2/devel/setup.bash
roslaunch mocap_qualisys localization/magis_mocap_udp/lab_pc/rishabh_inter_iit.launch server_address:=<QTM PC IP> udp_port:=-1 target_ip:=<OUR PC IP> drones:=1,2,3
```

* `target_ip` has **no default**: without it roslaunch stops with a missing-argument error.
* `drones:=1,2,3` lists the drones of **today's** experiment (1 to 4). The six slots stay fixed; a drone you do not list is an empty slot, so names never shift.
  Also `camera:=false`, `marker:=false`. The QTM names are `camera_body`, `drone_prefix`, `marker_body` in the launch file.
* Only **one** sender may run: `ps aux | grep udp_sender`. After a file change copy both files again and restart.
* The sender reads `/qualisys/<body>/pose` and `/velocity` (both inertial), **not** `/odom` (its twist is in the body frame). At start it logs one line per slot and the
  `frame_id` of every velocity; a warning "looks like a BODY frame" means the velocity is not inertial: **stop and fix it before flying**.

### 3.4 Check on the lab PC

```bash
rostopic list | grep -i qualisys                             # pose and velocity of every body
rostopic hz /qualisys/drone1/pose /qualisys/drone1/velocity  # both must publish
rostopic echo -n 1 /qualisys/drone1/velocity                 # move the drone along a room axis: the velocity stays on that axis
```

"No pose received yet" = the driver publishes nothing yet. `udp_test_send.py <our IP> 5555 10` sends known packets (body 1 fixed at 1,2,3; body 2 circling) to test the network and the format.

---

## 4. Our PC: receiving the mocap

### 4.1 Network

1. **Wired LAN to the lab network** (mocap UDP) and **WiFi to the drones' router** (`Ariitk`, `192.168.0.0/24` since 3 Dec; before: `Qualisys`, `192.168.1.0/24`). Check both subnets with `hostname -I`.
2. `sudo ufw allow 5555/udp` if ufw is active.
3. The ROS domain: `./docker/scripts/swarm_up.sh` uses `ROS_DOMAIN_ID=21`; every extra terminal needs the same (`ROS_DOMAIN_ID=21 make dev`). A shell on another domain sees no topics.
4. Look at topics with `make doctor` or inside `make dev` (`ros2 topic list | hz | echo | info`), **not** with a plain `ros2 topic ...` on the host (it has Humble and does not know our message types).

### 4.2 Step 1: raw UDP, no ROS

```bash
make mocap_probe          # same as: python3 -I localization/magis_mocap_udp/magis_mocap_udp/probe.py 5555
```
```
listening on UDP 5555. This PC's IPs: 192.168.1.219 172.17.0.1  <- the lab sender's target_ip must be one of these
  port 5555: 118 pkt/s from 192.168.1.85, 244 B | lab 2-body seq 1520: body1 (0.040, 0.050, 2.930) t=1794.. body2 (0.143, -0.479, 1.000) t=1794..
```

| Probe shows | Meaning / fix |
|---|---|
| `nothing` | nothing reaches this PC: `target_ip` not in the printed list, other subnet, firewall |
| packets but `unknown format` | another sender version: the size is printed (add it to `protocol.py`) |
| `body2 --` | body 2 is empty: the mocap lost it, or the sender has no topic for it |
| `body1` and `body2` identical | the sender reads one body twice (stale parameters; only one sender may run) |
| `body2` changes when the body moves | everything works |

The probe, the receiver and the recorder share the UDP port: only one at a time (`make stop` clears leftovers).

### 4.3 Step 2: the ROS 2 receiver

```bash
make mocap_check                                  # starts the receiver and shows a live table of every body (debug kit: monitoring/debug/README.md)
ROS_DOMAIN_ID=21 make dev                         # with an experiment running: ros2 topic echo /real/mocap/drone1/pose  (lift the drone: z must INCREASE)
```
The receiver is the `mocap` step of `./docker/scripts/swarm_up.sh real_mocap | vision_test | real_mocap_camera`; its log (every 5 s) is in the pane of that step and in `logs/system/<experiment>_<time>/`.

Healthy log: two **different** positions (a drone where you hold it, the camera near the ceiling):
```
lab 2-body from 192.168.1.73 | camera = body 1: 100 Hz at (0.040, 0.050, 2.930) | drone1 = body 2: 100 Hz at (0.120, -0.310, 0.950) | packets 500, lost 0, clock offset -24.585 s
```
`mocap_check` rows: `ok` with a position = good; `x 0 y 0 z 0 <- EMPTY slot` = body not tracked or not in `drones:=`; `NaN position` = the mocap lost the body (occluded, not labelled in QTM).

### 4.4 Topics

Node `mocap_udp_receiver` (`magis_mocap_udp/udp_receiver_node.py`), started as the `mocap` step of the experiments (`./docker/scripts/swarm_up.sh`, or `make mocap_check`) with the options of `mocap.receiver` in `config/real.yaml`.
It publishes **only** `/real/mocap/<name>/pose` (`PoseStamped`) and `/real/mocap/<name>/velocity` (`TwistStamped`), both in the inertial frame, per named slot:

| Topic | Packet body | What |
|---|---|---|
| `/real/mocap/camera/{pose,velocity}` | 1 | the camera's rigid body |
| `/real/mocap/drone1/...` to `drone4` | 2 to 5 | the rigid body of drone K |
| `/real/mocap/charuco/{pose,velocity}` | 6 | the plate on its stand (old calibration way) |

Pose and velocity are published independently, each only when its stamp is new; a body without a velocity gets only `pose`. If the QTM origin and axes are not the room frame
(ENU, origin at the floor centre), set `MOCAP_WORLD=x,y,z` and `MOCAP_WORLD_YAW=deg` (`p_room = Rz(yaw) p_mocap + offset`; attitude and velocities are rotated too).

### 4.5 Parameters and variables

| Parameter | Default | Make variable | Meaning |
|---|---|---|---|
| `port` | 5555 | `MOCAP_PORT` | UDP port |
| `bind_ip` | 0.0.0.0 | | interface |
| `body_names` | `camera,drone1,drone2,drone3,drone4,charuco` | `MOCAP_NAMES` | name per slot 1 to 6; `-` skips a slot. If the body near the ceiling is not `camera`, the names are swapped |
| `topic_prefix` | `/real/mocap` | | |
| `frame_id` | `mocap` | | |
| `stamp` | `auto` | `MOCAP_STAMP` | `auto`, `receive` or `sender` (below) |
| `dedup` | true | | drop repeated stamps (the sender re-sends the last pose at 100 Hz) |
| `y_up` | false | `MOCAP_YUP` | the QTM world is Y-up |
| `world_offset`, `world_yaw_deg` | 0, 0 | `MOCAP_WORLD`, `MOCAP_WORLD_YAW` | mocap frame -> room frame |
| `drift_ppm` | 100 | | clock drift allowance of `auto` |

Options live in `config/real.yaml`; the make variables override one run and go to every step: `./docker/scripts/swarm_up.sh real_mocap 1,2 MOCAP_YUP=true`.

| `stamp` | Behaviour |
|---|---|
| `auto` (default) | the sender's stamp moved onto our clock (running minimum of receive - send). Keeps the mocap's timing, no NTP needed |
| `receive` | our clock at arrival: adds network and sender-timer jitter (up to 10 ms) |
| `sender` | unchanged: only with chrony / NTP between the PCs |

The log's `clock offset -24.585 s` is the measured difference of the two clocks (tens of seconds are normal); it is corrected automatically.

**Health messages** (every 5 s): `NOTHING received on udp port ...`, `packets stopped N s ago`, `packets arrive but have an unknown size`, `PROBLEM: body 1 and body 2 are IDENTICAL`, `... not updating`.
It refuses to start if the port is taken ("is another receiver running? make stop"). The log also counts packets, lost packets (sequence number), repeated stamps and empty bodies.

---

## 5. The UDP packet

Code: `localization/magis_mocap_udp/magis_mocap_udp/protocol.py` (no ROS imports, also used by the probe on a bare PC).

One **body block** is 15 doubles: `pose_stamp, px, py, pz, qx, qy, qz, qw, vel_stamp, vx, vy, vz, wx, wy, wz`. Quaternion order `x y z w`; stamps are seconds since the epoch on the sender's clock.
**Pose and velocity are both inertial**: the velocity is the driver's `/velocity`, never the twist of its `odom`.

| Format | `struct` | Size | Layout |
|---|---|---|---|
| 3 bodies (up to 3 drones) | `!I45d` | 364 B | uint32 sequence + body 1 + body 2 + body 3 |
| 4 to 6 bodies (**the usual one**) | `!I90d` | 724 B | sequence + 6 bodies |

The receiver also reads older sizes (2-body `!I30d` 244 B, `30d`, 1-body `!I15d` / `15d`, pose-only `!I8d` 68 B); the size alone identifies the format and an unknown size is ignored.
A body is **skipped** when its stamp, position or quaternion is not finite (NaN for a body not there yet) or the quaternion is all zero; a NaN velocity stamp means "no velocity yet": only the pose is published.
The sender's 100 Hz timer starts sending as soon as ANY pose has arrived.

```python
from magis_mocap_udp.protocol import decode
name, seq, bodies = decode(datagram)      # bodies = [dict(stamp,p,q,vel_stamp,v,w) | None, ...]
```

---

## 6. Flying on the mocap (experiment `real_mocap`)

```bash
./docker/scripts/swarm_up.sh real_mocap 1,2,3     # terminal 1: mocap receiver, the drones (+ drone_odom_publisher); wait for the green READY bar
./docker/scripts/swarm_controller.sh              # terminal 2: the swarm controller on /droneK/odom
./docker/scripts/swarm_commands.sh                # terminal 3: ARM, TAKEOFF, ...
```

`drone_odom_publisher` (`magisros`) turns any pose source into the same output, so the controllers do not care where it comes from: `/<name>/odom` (`nav_msgs/Odometry`, `frame_id` `world`,
`child_frame_id` `<name>/base_link`, twist in the **world** frame), `/<name>/pose` and the TF `world -> <name>/base_link`.

| `source` | Input | Velocity |
|---|---|---|
| `pose_velocity` (**the lab mocap**) | `/real/mocap/{name}/pose` + `/velocity`, both inertial | the velocity topic, not estimated |
| `pose` | a `PoseStamped` (vrpn_mocap and similar), `/vrpn_mocap/{name}/pose` | differenced + low-pass (`velocity_lpf_hz`) |
| `odom` | a `nav_msgs/Odometry` (`ekf_fusion`: `/ekf2/{name}/odom`) | from the message |

* `pose_velocity` combines the newest velocity with each pose. If no velocity arrived for `velocity_timeout` (0.2 s) nothing is published, so the controller's odometry timeout lands the drone instead of flying on a stale velocity.
  Only the `droneK` bodies are read; `camera` and `charuco` are left for analysis.
* With the camera instead of a mocap, the `ekf_fusion` step runs it with `source:=odom`, so `/ekf2/droneK/odom` becomes `/droneK/odom`.
* Parameters: `count`/`drones`, `source`, `input_topic`, `velocity_topic` (`{name}` is replaced), `world_frame` (`world`), `publish_tf`, `velocity_lpf_hz` 15, `timeout` 0.5 s. Run by hand:
  `ros2 run magisros drone_odom_publisher --ros-args -p drones:="[drone1, drone2]" -p source:=pose_velocity`.
* **Rigid-body rules:** name the bodies `drone1`, `drone2`, ...; axes x forward, y left, z up, origin at the drone centre; the mocap world must be z-up (`drone_odom_publisher` does not convert axes);
  use `/<name>/odom` as feedback (`magisros` never feeds odom into the firmware).

---

## 7. Camera pose in the mocap frame (`make mocap_extrinsics`)

For the accuracy test (section 8) the camera pose must be in the **mocap frame**, so that the raw detection, the EKF and the mocap are in one frame. The mocap measures it for you: no tape measure, no board.
Result: `config/localization/calibration/cameras_mocap.yaml`. (The camera pose in the room, `cameras_calibrated.yaml`, is a different thing: [localization/calibration/README.md](../localization/calibration/README.md) section 3.)

**Idea.** Move **drone 1** (marker id 1 on it, mocap body `drone1`) under the camera. The tool always uses marker 1 and exactly two topics: `/real/mocap/drone1/pose` and the raw detection
`/raw_aruco_detection/drone1/odom` (its pose part only). A plate with balls works too: `ARGS="--mocap-topic /real/mocap/charuco/pose"`. The detection pose is in the world frame of the camera file the detector used,
so the tool converts it back with that same file (the run's `cameras_runtime.yaml`, else the nominal one). From the two streams it solves where the camera is in the mocap frame, where the marker sits on the mocap body (`T_BM`)
and the time offset between the two clocks.

**Prepare once:** lens calibrated ([localization/calibration/README.md](../localization/calibration/README.md) section 2); `make build`; the marker's black square measured with calipers (60 mm; `MARKER_CM` for the detector); a plate needs 4 to 5 reflective balls in an
**asymmetric** layout outside the marker area, 2 to 5 cm from its edge, glued flat, defined as a rigid body (pivot on the marker centre if you can: not required). If balls glint in the camera picture, use smaller ones.

**Record and solve:**

```bash
./docker/scripts/swarm_up.sh vision_test 1       # terminal 1: mocap, camera + detector, drone link, EKF; wait for READY
./docker/scripts/swarm_commands.sh               # terminal 2: pane `record`, name it calib: now move the drone for 60 to 120 s, then Ctrl-C
make mocap_extrinsics RUN=latest  # or the pane `mocap_extrinsics`; RUN=calib_<date>_<time>, `make runs` lists them
```

While recording: cover the whole floor area under the camera (at 1 m below it about +-0.7 x +-0.4 m), several heights (floor to about 1.5 m), tilt +-20 to 30 deg both ways and turn a full yaw circle
(rotation separates "where the camera is" from "where the marker sits on the body"), move slowly (under 0.5 m/s: faster frames are dropped), and never hide the balls from the mocap or the marker from the camera.
Watch `/real/camera/debug_image`: steady axes drawn on the marker = a good detection; flipping axes = the PnP ambiguity of a small or far marker.

```
  frames used: 4634 of 4735 (no mocap: 1, faster than 0.6 m/s: 88)
  time offset, final: dt = +68.5 ms;  1124 frames with a flipped / noisy rotation dropped (> 12 deg off the fit)
camera 1 in the mocap frame
  position          [-1.3937, -3.0993, 1.4087] m    (1-sigma [0.2, 0.2, 0.2] mm)
marker on the rigid body (T_BM)
  centre            [-3.1, -2.0, -11.7] mm
fit
  residual in the camera axes: sideways 6.1 mm per axis (accurate), depth 22.7 mm (a small marker's depth is noisy)
  rotation residual median 3.00 deg, p95 9.63 deg
```

**Good:** sideways residual **below about 8 mm** (the depth residual is always larger and is down-weighted on purpose), a rotation residual median of a few degrees, a few hundred frames left, **no WARNING lines**
(a warning says what was missing: more area, a higher plate, more rotation: record again). The printed 1-sigma is too optimistic; fitting the even and odd 10 s blocks of one recording separately agreed to 2.7 mm and 0.2 deg.

| Output (`config/localization/calibration/`: the two camera files; `localization/calibration/output/`, git-ignored: the report and plots) | Contents |
|---|---|
| `cameras_mocap.yaml` | a normal cameras file (intrinsics and marker section like `cameras_calibrated.yaml`) with the camera pose in the **mocap** frame, plus a `mocap:` section: `time_offset_s`, `body_to_marker` (T_BM), residuals, the bag used |
| `cameras_mocap_report.txt` | the printout above |
| `cameras_mocap_residuals.png` | residuals over time, coverage map, time-offset curve |

Options via `ARGS=`: `--pivot x,y,z` and `--pivot-sigma` (where you think the marker centre is on the body, default 0,0,0 +- 3 cm), `--max-speed 0.6`, `--time-offset` (skip the search), `--base-cameras`, `--mocap-topic`,
`--detection-topic`, `--detection-cameras FILE`, `--camera`.

**How the fit works.** For every frame *i* that saw the marker (C camera, M marker, W mocap world, B rigid body): `T_WC . T_CM(i) = T_WB(i) . T_BM`, with `T_WB(i)` the mocap pose interpolated at the exposure stamp + dt.
Unknowns: `T_WC` and `T_BM` (12 numbers). (1) frames where the marker is seen edge-on (normal more than 60 deg from the line of sight) are dropped; (2) dt by a coarse then a full-model search; (3) Umeyama, then
Levenberg-Marquardt with Huber weights, the position residual weighed **per camera axis** (sideways tightly, depth loosely: a small marker's PnP is noisy in depth); (4) rotation outliers (flipped PnP solutions, more than
max(12 deg, 2.5 x median) off) are dropped and the fit repeated up to 4 times. `test_extrinsics.py` checks it on synthetic data, also with a fifth of the frames flipped (camera within 12 mm, dt within 6 ms).

**The same from a board.** If the plate carrying the mocap body is the ChArUco board of a `make calibration_ext` session, `make board_mocap_calib BAG=logs/hardware/bags/board_calib_<time> H=<height of the body origin above the print, m>`
(`localization/calibration/mocap_board_align.py`, host python) fits the mocap frame from the board's placements: give every placement a **different heading** and record the mocap (an experiment with the mocap step running, and `make bag NAME=board_calib NOIMAGES=1`) during the whole session.

**Redo it** whenever the camera or the mocap frame changes. A `cameras_mocap.yaml` made for an older room origin no longer matches a new `cameras_calibrated.yaml`.
Notes: the camera's own body (`/real/mocap/camera/pose`) is recorded too, a sanity check (a fixed offset of a few cm and degrees is normal: the balls are not at the optical centre); mocap IR strobes can flicker in the camera picture.

---

## 8. The accuracy test of the camera tracking (profile `real-vision-test`)

Package [`localization/localization_eval`](../localization/localization_eval/README.md). In one frame (the mocap frame) it compares, for each drone's `base_link`: the **raw detection** (`/raw_aruco_detection/droneK/odom`),
the **EKF** (`/ekf2/droneK/odom`) and the **mocap truth** (`/eval/truth/droneK/odom`: the drone's own body `droneK`, each drone compared with its own body, moved to `base_link`). No flight.

```bash
./docker/scripts/swarm_up.sh vision_test 1        # terminal 1: mocap, camera + detector, drone link, EKF; wait for the green READY bar
./docker/scripts/vision_compare.sh                # terminal 2: live numbers, EKF - mocap, one pane per drone
./docker/scripts/swarm_commands.sh                # terminal 3: panes eval, record, runs, report, replay, mocap_extrinsics
make eval NAME=static_01 NOTE="drone on the floor"   # (= the pane eval) the live window: position, velocity, orientation, three curves each; a CSV is saved
make record NAME=static_01                           # (= the pane record) optional: a bag of the inputs, to replay later
```

Afterwards (no profile needed):

```bash
make runs                                   # every run: number, name, data, minutes, note, accuracy
make report RUN=latest                      # RUN=<number> | <name> | a,b ; SEGMENT=12:40 ; DRONE_N=2
make replay RUN=static_01 SET="camera.pos_noise_xy=0.003"    # the same recorded inputs through the chain again, with other settings
```

The report (`logs/hardware/vision_tests/<run>/report/`) has `summary.md` (per axis and 3D: rmse, mean, p95, max of position, velocity and the three angles, for the EKF and the raw detection, the best time shift),
`overview_droneK.png` and `errors_droneK.png`. **Needs section 7 first** (without `cameras_mocap.yaml` the steps warn and use the nominal camera pose). A large mean error usually means the detector / `ekf_fusion` steps ran with another
cameras file than the extrinsics (the profile gives both the same one). Suggested runs: static at about 9 grid points and 3 heights, 10 s each; slow hand sweeps; yaw turns; fast moves (lag); covering the marker for a moment (dropouts).
Settings: `config/localization/localization_eval/eval.yaml`.

---

## 9. The drones

### 9.1 Put each Pluto on the lab router (once per drone)

1. Connect our PC to the Pluto's own WiFi, `telnet 192.168.4.1 23`.
2. `+++AT MODE 3` (access point + station: the Pluto hotspot stays up as a way back in).
3. `+++AT STA <router ssid> <password>` and wait for `OK`. Leave telnet with `Ctrl+]` then `quit`. Power-cycle the drone.
4. Find it: `nmap -p 23 --open 192.168.0.0/24`. Reserve that IP for the drone's MAC in the router (DHCP reservation) so it does not move.
5. Write the real `ip` and `mac` in `config/drones.yaml` under its `aruco_id`. All four are filled in:

   | Drone | IP | MAC |
   |---|---|---|
   | 1 | 192.168.0.137 | 2c:f4:32:51:af:3b |
   | 2 | 192.168.0.47 | 2c:f4:32:51:a9:bf |
   | 3 (Pluto_2026_2421) | 192.168.0.225 | 2c:f4:32:51:af:93 |
   | 4 (Pluto_2026_2544) | 192.168.0.161 | 2c:f4:32:11:d8:78 |

   All four are on the `Ariitk` router since 3 Dec (SSID is case-sensitive: capital A; the lab `Qualisys` network is no longer reachable). A drone in `+++AT MODE 1` (station only) has no hotspot, so you cannot reach it directly if the
   router or the IP is wrong: use a DHCP reservation. If a drone cannot be reached at all, recreate a network with the old name and password (e.g. a phone hotspot called `Qualisys`), join the drone there, and send the AT commands over TCP port 23. You choose which drones to fly at start (`./docker/scripts/swarm_up.sh real_camera 1`); the `enabled` flag only matters for `make drones_check` / `drones_live` without a list.

### 9.2 Check them (props off)

```bash
make drones_check                 # reachable? port 23 open? IP moved (by MAC)?
make drones_live IDS=1,3          # connects magisros and shows connected / ok_to_arm / imu / attitude / altitude live
```

Our PC must be on the **router WiFi** (not the Pluto hotspot). Only **one** client may hold a drone's port 23 (close telnet or other apps; a stale `make drones_live` container blocks it: `make stop`).

---

## 10. The experiments, and the order of the day

| Experiment | Start | Position from | Flies? |
|---|---|---|---|
| Mocap test | `./docker/scripts/swarm_up.sh real_mocap 1,2,3` | the mocap | yes |
| Real camera test | `./docker/scripts/swarm_up.sh real_camera 1,3` | roof camera + ArUco + EKF | yes |
| Camera flight, mocap watching | `./docker/scripts/swarm_up.sh real_mocap_camera 1,2` | camera (the mocap is only recorded) | yes |
| Vision test | `./docker/scripts/swarm_up.sh vision_test 1,2` | camera, compared with the mocap | **no** |
| Gazebo test | `./docker/scripts/swarm_up.sh gazebo_camera 1,2` | simulated camera | simulated |

The numbers are the drones of **today** (1 to 4, each once). Terminal 1 first, wait for the green **READY** bar; then terminal 2 `./docker/scripts/swarm_controller.sh` (wait for `READY_DISARMED` on every drone),
terminal 3 `./docker/scripts/swarm_commands.sh` (`ARM`, `TAKEOFF`, `FORMATION 2 line`, `WAVE`, `LAND`). Vision test: `./docker/scripts/vision_compare.sh` and in `./docker/scripts/swarm_commands.sh` the `eval`, `record`, `report` panes.
Stop everything: `./docker/scripts/swarm_up.sh stop` (**land and disarm the real drones first**). For the mocap test the lab PC sender must run with the same drones (`drones:=1,2,3`).

**Recommended order on lab day**

1. **Network.** Both PCs on the same subnet, `ufw` open. Lab PC: sender running. Our PC: `make mocap_check` (all bodies `ok`, no `EMPTY` for the drones you use).
2. **Camera.** Mounted, `make cam_check` sees a marker; calibrated ([localization/calibration/README.md](../localization/calibration/README.md): lens, then pose in the room).
3. **Mocap frame** for the vision test: section 7.
4. **Drones, props off.** `make drones_check`, `make drones_live IDS=...`: `connected: true`, `ok_to_arm: true`.
5. **Whole chain, props off.** `./docker/scripts/swarm_up.sh real_camera 1` (or `real_mocap`), then `ROS_DOMAIN_ID=21 make doctor`: everything required must be `ok`.
6. **Vision test** (no flight): `./docker/scripts/swarm_up.sh vision_test 1`, check the EKF against the mocap, record and `report`.
7. **Flight tests** in the order of `docs/testing/README.md`: network, takeoff, hover, tracking, Hungarian / formation, wave, safety. Fly in the Gazebo first (`./docker/scripts/swarm_up.sh gazebo_camera 1,2`) if you changed anything.

---

## 11. Problems

| Symptom | Cause | Fix |
|---|---|---|
| `make mocap_probe`: `nothing` | packets do not reach our PC | `target_ip` must be one of the IPs the probe prints; same subnet (ping both ways; wired LAN vs WiFi differ); `sudo ufw allow 5555/udp`; sender says "sent ... Hz"? |
| test packets arrive, the sender's do not | the sender waits for a pose topic, or another `target_ip` | `rostopic hz /qualisys/<body>/pose`; `rosparam get /ros1_udp_sender/target_ip` |
| sender: "No pose received yet" | the Qualisys driver publishes nothing | `rostopic list \| grep -i qualisys` |
| `NO VELOCITY` for a body | no `/qualisys/<body>/velocity` for that slot | `rostopic hz /qualisys/<body>/velocity` on the lab PC |
| sender warns "looks like a BODY frame" | that velocity is not inertial | fix the topic / driver before flying |
| probe: packets, `unknown format` | another sender version | add the size to `protocol.py` |
| `EMPTY slot` for a drone | not tracked in QTM, or not in `drones:=` | check QTM; restart the sender with the right `drones:=` |
| `NaN position` | the mocap lost the body | balls hidden, body not labelled |
| receiver `PROBLEM: ... IDENTICAL` | two slots carry the same body, or two senders | check `bodies` in the launch file; `ps aux \| grep udp_sender` |
| the drone is the body near the ceiling | bodies swapped | `MOCAP_NAMES=camera,drone1,drone2,drone3,drone4,charuco` |
| z does not increase when lifted | the mocap world is Y-up | `MOCAP_YUP=true` on the experiment start (`./docker/scripts/swarm_up.sh ... MOCAP_YUP=true`) and on `make mocap_check` |
| `cannot listen on udp port 5555` | probe, receiver or recorder holds the port | `make stop` |
| `packets stopped N s ago` | sender stopped or network down | restart the sender; check the LAN |
| jittery timing / lag in the comparison | `stamp:=receive`, or `sender` without NTP | use `auto` |
| `mocap_extrinsics` WARNING lines, large residual | too little coverage | more area, more heights, tilt +-20 to 30 deg, full yaw turn, slowly, record again |
| `mocap_extrinsics`: not enough frames | marker lost, or moved faster than 0.6 m/s | slower, keep it visible, check the debug image |
| `make eval`: a large mean error | `aruco` / `ekf_fusion` ran with another cameras file than the extrinsics | check `cameras_mocap.yaml` exists, redo `make mocap_extrinsics` |
| `/droneK/odom` missing | `drone_odom_publisher` has no input | `ros2 topic hz /real/mocap/drone1/pose`; the log shows `"drone1: no pose input"` |
| `/droneK/odom` flaps between `READY_DISARMED` and `NOT_READY` | mocap link gaps (a stale velocity lands the drone) | `make mocap_check` for STALE / SLOW rows |
| odometry very noisy / rotated | velocity from differencing (`pose` source) / body axes not FLU or world not z-up | lower `velocity_lpf_hz`; redefine the body in QTM |
| `ros2 topic list` empty | wrong `ROS_DOMAIN_ID` (21 for `swarm_up.sh`) | `ROS_DOMAIN_ID=21 make dev` |
| `make doctor` row `NO PUBLISHER` | the step is not running, or the domain differs | |
| marker not detected | print size / dictionary (`drone_marker_cm`, `3x3`), no white margin, light, outside the footprint, focus changed | [localization/calibration/README.md](../localization/calibration/README.md) |
| EKF position off by a constant | the camera pose file is wrong or old | redo the pose ([localization/calibration/README.md](../localization/calibration/README.md)) and check the profile reads the right file |
| drone not reachable | our PC not on the router WiFi, IP moved (compare MAC), another client holds port 23 | `make drones_check` |
| red bar of `swarm_up.sh` | it names the drone and the missing topics | logs in `logs/system/<experiment>_<time>/` |

Quick isolation order: `udp_test_send.py` (network + format) -> `make mocap_probe` (our sender's packets) -> `make mocap_check` (the ROS 2 receiver) -> `rqt_plot` inside `make dev`.
More: `monitoring/debug/README.md`, `docs/SCRIPTS_USAGE.md` section 12.

---

## 12. Reference

**Make targets** (`docker/Makefile`, from the repo root; `make help` lists all)

| Command | What |
|---|---|
| `./docker/scripts/swarm_up.sh real_mocap\|vision_test\|real_mocap_camera <drones>` | start the experiment (the `mocap` step is the UDP receiver; options in `config/real.yaml`) |
| `./docker/scripts/swarm_up.sh real_mocap 1,2,3`, `./docker/scripts/swarm_controller.sh`, `./docker/scripts/swarm_commands.sh` | fly on the mocap (section 6) |
| `make mocap_probe` | raw UDP check, no ROS |
| `make mocap_check` | probe + receiver + a live table per body (debug kit) |
| `make record NAME=x [IMAGES=1]` | (profile real-vision-test) a bag of the inputs into `logs/hardware/vision_tests/x_<date>_<time>` |
| `make eval`, `make runs`, `make report RUN=...`, `make replay RUN=... SET=...` | the accuracy test (section 8) |
| `make mocap_extrinsics RUN=calib_... [ARGS=...]` (or `BAG=<folder>`) | -> `config/localization/calibration/cameras_mocap.yaml` |
| `make board_mocap_calib BAG=... H=...` | the same from a ChArUco board session (section 7) |
| `make bag [NAME=..] [NOIMAGES=1]` | record all topics into `logs/hardware/bags/` (`ROS_DOMAIN_ID=21 make bag` for the stack's domain) |
| `make run CMD="..."`, `make stop` | any command in a workspace container; stop all `magis-*` containers (frees the UDP port) |

Other variables: `MOCAP_FILE` (the extrinsics file, default `config/localization/calibration/cameras_mocap.yaml`), `NAME`, `RUN`, `BAG`.

**ROS interface**

| Node | Package | Topics |
|---|---|---|
| `mocap_udp_receiver` | `magis_mocap_udp` | out: `/real/mocap/<body>/{pose,velocity}` |
| `mocap_extrinsics` | `magis_mocap_udp` | offline CLI on a bag: `ros2 run magis_mocap_udp mocap_extrinsics <bag> --out ...` |
| `truth_node`, `eval_node`, `localization_report` | `localization_eval` | the live comparison, run folders, reports |
| `drone_odom_publisher` | `magisros` | in `/real/mocap/{name}/{pose,velocity}`, `/vrpn_mocap/{name}/pose` or `/ekf2/{name}/odom`; out `/{name}/odom`, `/{name}/pose`, TF |

**Files**

| Path | What |
|---|---|
| `localization/magis_mocap_udp/magis_mocap_udp/protocol.py` | packet formats, `decode` |
| `.../udp_receiver_node.py` | `mocap_udp_receiver` |
| `.../probe.py` | raw UDP probe (`python3 -I probe.py [port]`) |
| `.../extrinsics.py` | the fit of section 7 |
| `.../common.py`, `se3.py` | bag reading, `MARKER_DZ = 0.032`; SE(3) / PnP / Umeyama / Levenberg-Marquardt helpers |
| `localization/magis_mocap_udp/launch/mocap.launch.py` | the receiver (options from `config/real.yaml`) |
| `localization/magis_mocap_udp/lab_pc/` | the lab PC files (3.1) |
| `localization/magis_mocap_udp/lab_pc/rishabh_inter_iit.launch` | lab PC roslaunch: the Qualisys driver + the sender |
| `control/magisros/magisros/magisros/drone_odom_publisher.py` | `drone_odom_publisher` |
| `config/real.yaml`, `drones.yaml` | mocap options and names; drone IPs |
| `config/profiles/` | what each experiment uses |
| `config/localization/calibration/`, `localization/calibration/output/`, `~/.magis/cameras/` | calibration results; lens files |
| `logs/` (see `logs/README.md`) | start-up logs, vision-test runs, bags, flight CSVs, recorded tests (graphs with `./docker/scripts/analyze.sh`) |
| `docs/testing/` | the flight tests |

**Tests:** `make run CMD="cd localization/magis_mocap_udp && python3 -m pytest -q test"` (also outside Docker, no ROS needed: `cd localization/magis_mocap_udp && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q test`).
`test_protocol.py` round-trips every packet format; `test_extrinsics.py` solves the calibration on synthetic data (camera 4 mm, orientation 0.2 deg, time offset 2 ms); `test_sender_pose_velocity.py` checks the sender.
**Dependencies:** `rclpy`, `geometry_msgs`, `nav_msgs`, `rosidl_runtime_py`, `aruco_detection(_msgs)`, `python3-opencv`, `numpy`, `yaml`, `matplotlib` (all in the Docker image); the probe, `protocol.py` and `se3.py` need only Python + numpy; the lab PC scripts only `rospy`.

# Lab setup: the whole thing, from an empty room to a flying swarm

One page for lab day. It tells you **what to bring, what goes to the lab PC, what to do on the lab PC, how to set up and calibrate the camera,
how to connect the drones, and the order to test**. Each part links to the detailed document. Daily commands are in [README.md](README.md).

Two computers are involved. Do not mix them up:

| Name | What it is | What runs on it |
|---|---|---|
| **our PC** | the laptop with this repository, Docker, tmux | everything of this repo (`make ...`, `./swarm_up.sh`), connected to the drones' WiFi |
| **lab PC** | the lab's PC with ROS 1 + QTM / Qualisys | only the mocap driver and our UDP **sender** (ROS 1). It sends the mocap to our PC |

```
 Qualisys cameras -> QTM PC -> lab PC (ROS 1: mocap_qualisys + ros1_udp_sender)
                                   |  UDP :5555 (wired lab LAN, same subnet)
                                   v
 roof camera (USB) -----> our PC (Docker, ROS 2): ./swarm_up.sh (mocap / camera / drones / ekf_fusion), ./swarm_controller.sh
                                   |  WiFi, MSP over TCP port 23
                                   v
                            Pluto drones (1 to 4)
```

---

## 0. The checklist (print this)

**Bring**
- [ ] our PC (charged, Docker image built, `make build` done), power strip, long USB cable (active, for the roof camera)
- [ ] Logitech C920 / C920x, mounted flat on the roof, lens down (section 4)
- [ ] USB stick with the lab PC files (section 2)
- [ ] 1 to 4 Pluto drones with a **printed ArUco marker 1..4** on top (5.5 cm black square, section 5), charged batteries, **propellers off** for the first run
- [ ] printed boards: chessboard A4, ChArUco board **A2** (glued flat on a rigid board), the marker plate with mocap balls (for the mocap calibration)
- [ ] tape measure (+-2 mm), calipers, tape, a table or box (for a 1 m high board)
- [ ] the WiFi name and password of the lab router (`Qualisys` in `drones.yaml`)

**On our PC, once**
- [ ] `sudo apt install tmux v4l-utils` and Docker
- [ ] `make docker` (once), `make build` (after every `git pull`)
- [ ] `sudo ufw allow 5555/udp` (if `sudo ufw status` says active)
- [ ] udev rule for `/dev/cam1` (section 4.2)

---

## 1. The room and the frames

* Room 3 x 3 x 3 m. One camera on the roof centre `(0, 0, 3.0)` looking straight down. Flight height about 1 m (takeoff 1.0 m, drone spacing 0.4 m).
  At 1 m below the camera the camera sees x +-0.70 m and y +-0.40 m, so keep the drones inside that.
* **ENU world frame:** origin on the floor at the room centre, x east (along the long image side), y north (image up), z up.
  Tape a cross on the floor centre and an arrow towards +y before you calibrate anything.
* **Drone K** means: ArUco marker K on the drone = QTM rigid body `droneK` = ROS name `/droneK` = entry `aruco_id: K` in `drones.yaml`.
* Two position sources (you choose with the experiment, see section 8):
  **mocap** (lab motion capture, `real_mocap`) or **camera** (roof camera + ArUco marker + EKF, `real_camera`).
  The camera is also checked against the mocap in the **vision test** (`vision_test`, no flight).
* The mocap and the camera each have their own frame. For the camera tests the camera pose is measured in the ENU room frame
  (`cameras_calibrated.yaml`). For the vision test it is measured in the **mocap** frame (`cameras_mocap.yaml`). Section 6 explains which.

---

## 2. What to send to the lab PC, and what to do there

### 2.1 Files (copy with a USB stick; nothing else is needed on the lab PC)

| File in this repo | Goes to (lab PC) | What it is |
|---|---|---|
| `rishabh_inter_iit.launch` (repo root) | `~/QROS2/src/motion_capture_system/mocap_qualisys/launch/` | starts the Qualisys driver **and** our sender |
| `src/magis_mocap_udp/lab_pc/ros1_udp_sender_pose_velocity.py` | `.../mocap_qualisys/scripts/` (then `chmod +x`) | THE SENDER: pose + inertial velocity of up to 6 bodies -> UDP port 5555 |
| `src/magis_mocap_udp/lab_pc/udp_test_send.py` | anywhere (home folder) | network test: sends fake packets, needs no ROS |
| `src/magis_mocap_udp/lab_pc/README.txt` | anywhere | the same instructions as below, for the lab PC |

### 2.2 Before you start the sender, on the lab PC

1. ROS 1 (Melodic or Noetic) with the `mocap_qualisys` package in `~/QROS2`, roscore possible, QTM running and streaming.
2. In **QTM** define the rigid bodies, axes x forward, y left, z up, one body each (names are fixed, or change them in the launch file):

   | QTM name | Is | Slot in the packet | Name on our PC |
   |---|---|---|---|
   | `cam` | the roof camera (mocap markers on it) | 1 | `camera` |
   | `drone1` ... `drone4` | the drones | 2 to 5 | `drone1` ... `drone4` |
   | `marker_1` | the marker plate with balls (calibration only) | 6 | `charuco` |

   The slot order is fixed: it has to be the same as `body_names` in `src/magis_bringup/config/real.yaml`
   (`camera,drone1,drone2,drone3,drone4,charuco`).
3. Find the two IPs: the **QTM PC** (`server_address`) and **our PC** (run `hostname -I` on our PC: `target_ip`).
   Both PCs must be on the **same subnet** (the wired lab network and WiFi are often different subnets). `ping` must work both ways.

### 2.3 Install and start the sender (lab PC)

```bash
cd ~/QROS2/src/motion_capture_system/mocap_qualisys
cp rishabh_inter_iit.launch launch/
cp ros1_udp_sender_pose_velocity.py scripts/ && chmod +x scripts/ros1_udp_sender_pose_velocity.py
source ~/QROS2/devel/setup.bash
roslaunch mocap_qualisys rishabh_inter_iit.launch server_address:=<QTM PC IP> udp_port:=-1 target_ip:=<OUR PC IP> drones:=1,2,3
```

* `target_ip` has **no default**: without it roslaunch stops with a missing-argument error.
* `drones:=1,2,3` lists the drones of **today's** experiment (1 to 4). The six slots stay fixed; a drone you do not list is sent as an
  empty slot, so names never shift. Also: `camera:=false`, `marker:=false`.
* Only **one** sender may run: `ps aux | grep udp_sender`.

### 2.4 Check on the lab PC

```bash
rostopic list | grep -i qualisys                          # pose and velocity of every body
rostopic hz /qualisys/drone1/pose /qualisys/drone1/velocity      # both must publish
rostopic echo -n 1 /qualisys/drone1/velocity             # move the drone along a room axis: the velocity stays on that axis
```

At start the sender prints one line per slot and the `frame_id` of every velocity. A warning "looks like a BODY frame" means the velocity
is not inertial: **stop and fix it before flying**. The sender reads `/qualisys/<body>/pose` and `/velocity`, **not** `/odom` (its twist is in the body frame).

### 2.5 Check on our PC (does anything arrive?)

```bash
make mocap_check          # raw UDP probe (4 s), then the receiver and a live table of every body
```

Table rows: `ok` with a position = good. `x 0 y 0 z 0 <- EMPTY slot` = that body is not tracked or not listed in `drones:=`. `NaN position` = the mocap lost the body
(occluded, not labelled in QTM). Details of the table: `src/magis_bringup/debug/README.md`.

**Nothing arrives?**
1. our PC: `make stop; make mocap_probe`. Lab PC: `python udp_test_send.py <OUR PC IP> 5555 10`.
2. Test packets arrive -> the network is fine; the sender waits for a pose topic (`rostopic hz /qualisys/<body>/pose`) or targets another IP
   (`rosparam get /ros1_udp_sender/target_ip`).
3. Nothing arrives -> same subnet? `sudo ufw allow 5555/udp` on our PC? `target_ip` is one of the IPs the probe prints?

More: `docs/mocap/04-lab-pc-setup.md`, `docs/mocap/08-troubleshooting.md`.

---

## 3. Our PC: network

1. **Wired LAN to the lab network** (for the mocap UDP) and **WiFi to the drones' router** (`Qualisys` in `drones.yaml`, `192.168.1.0/24`). Check both subnets with `hostname -I`.
2. The ROS domain: `./swarm_up.sh` uses `ROS_DOMAIN_ID=21`. Every extra terminal needs the same value:
   `export ROS_DOMAIN_ID=21` (or `ROS_DOMAIN_ID=21 make dev`). A shell on another domain sees no topics.
3. Look at topics only with `make doctor` or inside `make dev`, **not** with a plain `ros2 topic ...` on the host (the host has Humble
   and does not know our message types).

---

## 4. The camera: mounting, name, driver

**Which camera:** `mode:` in `src/camera_driver/config/camera_driver.yaml` = `auto` (default: the Jetson pole camera if its UDP frames arrive, else the USB camera; `auto.order`), `udp` (the pole camera) or `usb` (the previous C920). On the command line `MODE=auto|udp|usb`.
The Jetson pole camera needs no `/dev/cam1` and no udev rule: from power-on it sends greyscale 1080p JPEG frames over **UDP on Ethernet**
(Jetson `192.168.10.2` -> this PC `192.168.10.1`, port 5600, 30 fps; address in `jetson.host`). One time on this PC: give the Ethernet port `192.168.10.1/24`
(nmcli), `net.core.rmem_max=26214400`, `sudo ufw allow 5600/udp` (commands in `src/camera_driver/README.md`). Then power the Jetson, wait about 40 s,
`ping 192.168.10.2`, `make cam_check`. Only one program may receive the stream (not with `pole_viewer.py`). Calibrate it with `experiments/jetson_camera_aruco`
(`calibrate=true`, copy the result to `~/.magis/cameras/cam1_pole.yaml`). The rest of this section (4.1 to 4.3) is for the USB camera.

### 4.1 Mount
Logitech C920x flat against the roof, **centre of the room, lens facing straight down**, long image side along x. Use an **active** USB cable.
(The cable may point to +x or -x: the pose calibration finds the heading.)

### 4.2 A fixed name `/dev/cam1`
```bash
sudo apt install v4l-utils
python3 -I calibration/check_cameras.py              # must list the Logitech and grab a frame
python3 -I calibration/check_cameras.py --udev       # prints the rule with your serial number filled in
sudo cp src/camera_driver/udev/99-c920.rules /etc/udev/rules.d/   # after putting the serial of cam1 in the file
sudo udevadm control --reload && sudo udevadm trigger
```
The camera step (and `make cam_check`) finds the USB camera by name by itself (default `C920`, `CAM_MATCH=...`); `CAM_DEVICE=/dev/videoN` overrides it. The `/dev/videoN` number changes
when you re-plug the camera, so prefer the name.

### 4.3 Camera settings
All in `src/camera_driver/config/camera_driver.yaml` (edit the file, not the commands): 1920x1080, MJPG, 30 fps, **focus locked** (`focus_absolute: 0`,
autofocus off), manual exposure 5 ms, 50 Hz power line. **Never change the focus after the intrinsics calibration**: the calibration only holds at that focus.

### 4.4 Test the camera alone (no profile needed)
```bash
make cam_check            # starts the camera + the ArUco detector, opens the picture window (rqt_image_view, markers drawn in)
                          # and shows picture rate, camera_info, which markers are in view   (VIEW=false: no window)
```
Hold a drone (marker up) in view: `markers in view: [1]` must appear. Not working: `src/magis_bringup/debug/README.md`.
Instead of the USB camera a browser webcam works for tests: `make cam_check MODE=browser`, open `http://localhost:8080`, press Start.

---

## 5. The drone markers

* **Custom 3x3 dictionary**, ids 1 to 10, black square **5.5 cm** (`drone_marker_cm` in `src/magis_bringup/config/markers.yaml`, `MARKER_DICT=3x3`). Drone N carries marker id N.
* Print: `python3 -I calibration/generate_drone_markers.py --sizes 5.5 --ids 1 2 3 4` (-> `calibration/boards/drone_markers_3x3_5.5cm_A4.pdf`).
  Print at **100 %** (no "fit to page"), check the 100 mm bar with a ruler, matt paper, keep the white margin, glue it **flat** on the drone (no wrinkles), top side up.
* If you print another size, write the measured size into `src/magis_bringup/config/markers.yaml` (`drone_marker_cm`), or for one run `make cam_check MARKER_CM=5`.

---

## 6. Camera calibration (three different things)

All tools are in `calibration/`, run with `python3 -I` (plain Python + OpenCV on the host, no ROS, no Docker). Full text: `calibration/SETUP.md`,
`calibration/README.md`, `docs/mocap/06-calibration.md`.

| # | What | Why | Result | Needed for |
|---|---|---|---|---|
| A | **Lens** (intrinsics) | focal length, principal point, distortion | `~/.magis/cameras/cam1_c920.yaml` | every camera test |
| B | **Camera pose in the ENU room frame** | `/ekf2/droneK/odom` in metric room coordinates | `calibration/output/cameras_calibrated.yaml` | `real_camera` (flight on the camera) |
| C | **Camera pose in the MOCAP frame** | compare camera/EKF with the mocap | `calibration/output/cameras_mocap.yaml` | `vision_test` (accuracy test) |

Redo A, B and C whenever the camera is moved or refocused.

### 6.0 Print the boards (once)
Print at 100 % and glue **flat** on something stiff (warped boards ruin the calibration). Boards are in `calibration/boards/`:
* `chessboard_10x7_25mm_A4.pdf` (for A)
* `charuco_7x5_70mm_A2.pdf` (for B; the A4 version is too small to pin the pose from 3 m). From an A4 printer use `charuco_7x5_70mm_A2_tiles_A4.pdf`
  (cut and glue the tiles over their neighbours using the + marks, then glue the sheet on a board).
* Measure the printed grid with calipers or a tape (columns x square size): you give it as `--square-mm` below.

### 6.1 A. Lens (intrinsics)  (easiest before mounting)
```bash
cd calibration
python3 -I calibrate_intrinsics.py --camera 1 --install      # -> ~/.magis/cameras/cam1_c920.yaml
```
Hold the chessboard 0.3 to 1 m away, flat, cover all image corners, tilt it up to 45 deg (a board facing the camera head-on cannot give the focal length). 30 views, about 2 min.
Wanted: reprojection RMS <= 0.35 px, all lines `[ok]`, fx close to 1360 px (more than 4 % off = another lens or mode). Focus is locked; **mount and fly with the same focus**.
(Alternative with the ROS tool: `make aruco_calib`, a 9x6 board of 25 mm squares, result goes to the same file.)

### 6.2 B. Camera pose in the ENU room frame (for `real_camera`)
Tape the floor cross and the +y arrow first (section 1). Then:
```bash
cd calibration
python3 -I locate_roof_camera.py --square-mm <measured>      # asks for each placement, captures, solves
```
It asks for these placements; you type the **measured** values; keep the board flat, still, fully visible:
1. board centre on the floor cross, top edge towards +y (heading 0), z = 0
2. on the floor, centre about (+0.6, +0.4), turned 30 deg
3. on the floor, centre about (-0.6, -0.4), turned -35 deg
4. (recommended) board on a table at the **flight height (~1 m)**, measure the surface height: this pins height and tilt where the drones fly.

Good result: reprojection RMS < 0.5 px, position 1-sigma a few mm, differences from the nominal pose `(0, 0, 3.0)` explained (more than 20 deg means a wrong heading entry).
Output `output/cameras_calibrated.yaml` and `corner_grow_px` (printed; the detector's corner bias, it limits the z accuracy). Tape errors go 1:1 into the odometry, so +-2 mm is fine.
`python3 -I locate_roof_camera.py --session <name> --solve-only` re-solves stored frames.

The profile `real-camera` already reads `calibration/output/cameras_calibrated.yaml`. If the file does not exist yet, the **nominal** pose is used and a warning says so.
To use `corner_grow_px` set it in the profile (`corner_grow_px:` in `src/magis_bringup/profiles/real-camera.yaml` and `real-mocap-camera.yaml`)
(read `calibration/README.md` section 3 for how it is used).

**Check B:** put a drone with its marker on the floor on a taped point, `ros2 topic echo /ekf2/drone1/odom` inside `ROS_DOMAIN_ID=21 make dev`: the reading must be that ENU point within about 1 cm.

### 6.3 C. Camera pose in the mocap frame (for `vision_test`)
The mocap measures it for you, no tape measure. Needs A, the lab sender running with `marker:=true`, the plate (marker **id 1**, 60 mm, glued flat, 4-5 reflective balls
in an **asymmetric** layout outside the marker area, 2 to 5 cm from its edge, defined as QTM rigid body `marker_1`).
```bash
./swarm_up.sh vision_test 1  # terminal 1: mocap, camera + detector, drone, EKF; wait for READY
./swarm_commands.sh           # terminal 3: pane `record`, name it calib; move the plate under the camera for 60 to 120 s, Ctrl-C
make mocap_extrinsics RUN=latest         # (or pane `mocap_extrinsics`) -> calibration/output/cameras_mocap.yaml
```
While recording: cover the whole floor area under the camera, several heights (floor to about 1.5 m), tilt +-20 to 30 deg both ways, turn a full yaw circle,
move slowly (< 0.5 m/s), never hide the balls from the mocap or the marker from the camera.
Good: sideways residual **below about 8 mm**, rotation residual median a few degrees, **no WARNING lines** (a warning says what was missing: record again).

---

## 7. The drones

### 7.1 Put each Pluto on the lab router (once per drone)
1. Connect our PC to the Pluto's own WiFi, `telnet 192.168.4.1 23`.
2. `+++AT MODE 3` (access point + station: the Pluto hotspot stays up as a way back in).
3. `+++AT STA <router ssid> <password>` and wait for `OK`. Leave telnet with `Ctrl+]` then `quit`. Power-cycle the drone.
4. Find it: `nmap -p 23 --open 192.168.1.0/24`. Reserve that IP for the drone's MAC in the router (DHCP reservation) so it does not move.
5. Write the real `ip` and `mac` in `src/magis_bringup/config/drones.yaml` under its `aruco_id`.
   All four drones are filled in now:

   | Drone | IP | MAC |
   |---|---|---|
   | 1 | 192.168.1.173 | 2c:f4:32:51:af:3b |
   | 2 | 192.168.1.77 | 2c:f4:32:51:a9:bf |
   | 3 | 192.168.1.55 | 2c:f4:32:11:f7:49 |
   | 4 (Pluto_2026_2544) | 192.168.1.142 | 2c:f4:32:11:d8:78 |

   Drone 3 is in `+++AT MODE 3` (router + its own hotspot `Pluto_2026_2543`); drones 2 and 4 are in station-only mode on the `Qualisys` router (`+++AT MODE 1`). In that mode the Pluto has no hotspot, so you cannot reach it directly if the router
   or the IP is wrong: use a DHCP reservation. You choose which drones to fly when you start (`./swarm_up.sh real_camera 1`); the `enabled` flag only matters for `make drones_check` / `drones_live` without a list.

### 7.2 Check them (props off)
```bash
make drones_check                 # reachable? port 23 open? IP moved (by MAC)?
make drones_live IDS=1,3          # connects magisros and shows connected / ok_to_arm / imu / attitude / altitude live
```
Our PC must be on the **router WiFi** (not the Pluto hotspot). Only **one** client may hold a drone's port 23 (close telnet or other apps).

---

## 8. The experiments (after everything above works)

| Experiment | Start | Position from | Flies? |
|---|---|---|---|
| Mocap test | `./swarm_up.sh real_mocap 1,2,3` | the mocap | yes |
| Real camera test | `./swarm_up.sh real_camera 1,3` | roof camera + ArUco + EKF | yes |
| Vision test | `./swarm_up.sh vision_test 1,2` | camera, compared with the mocap | **no** |
| Gazebo test | `./swarm_up.sh gazebo_camera 1,2` | simulated camera | simulated |

The numbers are the drones of **today** (1 to 4, each once). Terminal 1 first, wait for the green **READY** bar; then terminal 2 `./swarm_controller.sh`
(wait for `READY_DISARMED` on every drone), terminal 3 `./swarm_commands.sh` (`ARM`, `TAKEOFF`, `FORMATION 2 line`, `WAVE`, `LAND`). Vision test: `./vision_compare.sh`
and in `./swarm_commands.sh` the `eval`, `record`, `report` panes. Stop everything: `./swarm_up.sh stop` (**land and disarm the real drones first**).

For the mocap test the lab PC sender must run with the same drones (`drones:=1,2,3`).

---

## 9. Recommended order on lab day

1. **Network.** Both PCs on the same subnet, `ufw` open. Lab PC: sender running. Our PC: `make mocap_check` (all bodies `ok`, no `EMPTY` for the drones you use).
2. **Camera.** Mount, udev name, `make cam_check` sees a marker and shows the debug picture.
3. **Calibration.** A (lens) -> B (ENU pose) for the camera tests; C (mocap pose) for the vision test.
4. **Drones, props off.** `make drones_check`, `make drones_live IDS=...`: `connected: true`, `ok_to_arm: true`.
5. **Whole chain, props off.** `./swarm_up.sh real_camera 1` (or `real_mocap`), then in another terminal `ROS_DOMAIN_ID=21 make doctor`: everything required must be `ok`.
6. **Vision test** (no flight): `./swarm_up.sh vision_test 1`, check the EKF against the mocap, record and `report` (accuracy numbers).
7. **Flight tests** in the order of `testing/README.md`: network, takeoff, hover, tracking, Hungarian / formation, wave, safety.
   Fly in the Gazebo first (`./swarm_up.sh gazebo_camera 1,2`) if you changed anything.

---

## 10. When something is wrong

| Symptom | First thing to try |
|---|---|
| `ros2 topic list` empty | wrong `ROS_DOMAIN_ID` (21 for `swarm_up.sh`), or not inside `make dev` |
| `make doctor` row `NO PUBLISHER` | the step is not running, or the domain differs |
| nothing from the mocap | section 2.5 (`make mocap_probe`, `udp_test_send.py`, `ufw`, `target_ip`) |
| `EMPTY slot` for a drone | the body is not tracked in QTM, or not in `drones:=` on the lab PC |
| `NaN position` | the mocap lost the body (balls hidden, body not labelled) |
| no camera: `no USB camera found` | plug it in, `check_cameras.py`, `CAM_DEVICE=/dev/videoN`, `CAM_MATCH=...` |
| marker not detected | print size and dictionary (`drone_marker_cm` in `config/markers.yaml`, `3x3`), flat marker with white margin, light, the marker is inside the camera footprint, camera focus unchanged |
| EKF position off by a constant | the camera pose file is wrong or old: redo B (or C), check that the profile reads the right file |
| drone not reachable | our PC on the router WiFi, IP moved (compare MAC), another client holds port 23, `make drones_check` |
| red bar of `swarm_up.sh` | it names the drone and the missing topics; logs in `~/.magis/logs/<time>/` |

More: `docs/mocap/08-troubleshooting.md`, `src/magis_bringup/debug/README.md`, `README.md` section 11.

## 11. Where everything is

| What | Where |
|---|---|
| Daily commands, the scripts | [README.md](README.md) |
| This page's details: camera calibration | `calibration/SETUP.md`, `calibration/README.md` |
| Mocap (lab PC, UDP protocol, receiver, troubleshooting) | `docs/mocap/` |
| Lab PC files | `src/magis_mocap_udp/lab_pc/`, `rishabh_inter_iit.launch` |
| Debug commands (`cam_check`, `mocap_check`, `drones_live`, `doctor`, `bag`) | `src/magis_bringup/debug/README.md` |
| Flight tests | `testing/` |
| Drone IPs | `src/magis_bringup/config/drones.yaml` |
| Mocap names, IMU rates | `src/magis_bringup/config/real.yaml` |
| Camera driver settings | `src/camera_driver/config/camera_driver.yaml` |
| Profiles (what each experiment uses) | `src/magis_bringup/profiles/` |
| Boards and marker PDFs | `calibration/boards/` |
| Calibration results | `calibration/output/`, `~/.magis/cameras/` |
| Logs, runs, bags | `~/.magis/logs/`, `~/.magis/vision_tests/`, `~/.magis/bags/`, `flight_logs/` (CSV), `analysis/` (recorded tests; graphs with `./analyze.sh`) |

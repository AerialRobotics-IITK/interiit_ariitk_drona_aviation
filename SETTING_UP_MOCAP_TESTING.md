# Setting up mocap testing

One file with everything needed to run a mocap test day: set up the motion capture, send it to the laptop, connect the
Pluto drone, fly it on mocap, track the ArUco plate (marker) with mocap, record, and shut down.

Everything on the laptop runs from the **repo root** and **in Docker** (`make ...`). Deeper reference is linked at the end;
this file is the operating manual.

> **Safety first.** Never `ARM` / `TAKEOFF` until every check in section 7 passes. Keep the `KILL` command ready
> (section 8). Keep the drone inside the 3 x 3 m arena. Props off for all first-time checks.

---

## 1. What runs where

```
 lab PC (ROS 1 + Qualisys QTM)                        laptop (this repo, Docker)
 ------------------------------                       ------------------------------------------------------
 /qualisys/<body>/odom  --ros1_udp_sender--UDP 5555-->  mocap_udp_receiver (magis_mocap_udp)
                                                          |-- /mocap/pluto_1/odom   (body 3, drone)
                                                          |-- /mocap/plate/odom     (body 2, ArUco plate)
                                                          |-- /mocap/camera/odom    (body 1, camera)
                                                          '-- /drone1/odom_in       (drone body -> flight)
                                                        drone_odom_publisher (magisros): odom_in -> /drone1/odom, TF
                                                        swarm_control: /drone1/odom -> commands  <- /swarm/command
                                                        magisros_node <== MSP over TCP port 23 ==> Pluto drone (WiFi)
```

* **Bodies in the UDP packet:** 1 = camera, 2 = plate (ArUco), 3 = drone `pluto_1`. Any subset works; an absent body is
  just skipped, nothing waits for it.
* `make real ... MOCAP_RX=1` starts the drone bridge, the mocap bridge **and** the UDP receiver in one container
  (`magis-real`). No rosbag needed to fly.
* Two modes, do not mix them:

| Mode | Command | Use |
|---|---|---|
| **Fly on mocap** | `make real FCU=... MOCAP_RX=1` | real flight, drone position from mocap |
| **Mocap only / recording** | `make mocap` or `make mocap_record` | look at / record the mocap, plate tracking, calibration |

Both use UDP port 5555, so run **only one** of them at a time.

---

## 2. What you need

**Hardware**
* Qualisys mocap system + lab PC with ROS 1 (Melodic/Noetic), QTM and the Qualisys ROS driver
* Pluto/Magis drone (charged battery, **props off for setup**) with a mocap marker set
* ArUco plate (marker id 1 glued flat on a stiff plate) with its own mocap markers, if you test plate tracking
* Camera (C920x on the roof) with a mocap body, if you want the camera tracked
* Laptop with Docker and this repo (`make build` done)

**Network**
* Laptop on lab WiFi `Qualisys_5G` (192.168.1.x). Mocap packets come from the lab PC at **192.168.1.73**, UDP port **5555**.
* Drone connected to the **same** lab WiFi (station mode). The drone's own access point is 192.168.4.1 but the laptop
  cannot be on both WiFis at once, so for mocap flights the drone must join the lab WiFi.
* If the laptop firewall is on: `sudo ufw allow 5555/udp`.

**Software (laptop, once and after code changes)**
```bash
make build            # after editing magis_mocap_udp, magisros or launch files, then restart the container
```

---

## 3. Set up the mocap system (lab PC / QTM)

### 3.1 Define the rigid bodies in QTM

| Body | Name | Notes |
|---|---|---|
| Drone | `pluto_1` | markers on the drone, **asymmetric** layout |
| Plate | `marker_1` | markers around (not on) the printed marker, 2-5 cm from its edge |
| Camera | `cam` | optional |

**Drone rigid body axes (important, flight depends on it):**
* x **forward**, y **left**, z **up** (FLU)
* origin at the **drone centre**
* mocap world: **ENU, z up**. If the lab world is Y-up, add `MOCAP_YUP=true` to every `make` command that uses the mocap.

Put the drone on the floor, define the body there, and check in QTM that it is tracked (6DOF) while you carry it around.

### 3.2 Check the ROS 1 topics (lab PC)

```bash
roscore &                                   # if the lab setup does not run it already
rostopic list | grep -i qualisys
rostopic hz /qualisys/pluto_1/odom          # ~100 Hz
rostopic echo -n 1 /qualisys/pluto_1/odom   # must change when you move the drone
```

### 3.3 Start the sender (lab PC)

Find the laptop IP first (on the laptop): `hostname -I` (e.g. `192.168.1.219`).

Our sender (any subset of the three bodies):
```bash
cd src/magis_mocap_udp/lab_pc          # copy this folder to the lab PC with a USB stick
rosparam delete /ros1_udp_sender       # clears stale _param:= values from earlier runs
python ros1_udp_sender_mocap.py _target_ip:=<laptop IP> _pluto_odom:=/qualisys/pluto_1/odom
# with plate and camera as well:
python ros1_udp_sender_mocap.py _target_ip:=<laptop IP> _pluto_odom:=/qualisys/pluto_1/odom \
       _plate_odom:=/qualisys/marker_1/odom _camera_odom:=/qualisys/cam/odom
```

The lab's own sender also works (defaults: body 1 `/qualisys/cam/odom`, body 2 `/qualisys/marker_1/odom`, body 3
`/qualisys/pluto_1/odom`):
```bash
python rishabh_ros1_udp_sender.py _target_ip:=<laptop IP>
# or: roslaunch rishabh_inter_iit.launch      (Qualisys driver + sender; edit target_ip inside first)
```

Healthy sender output (every 5 s): `sent 100 packets/s to 192.168.1.219:5555 | pluto_1 100 Hz at 0.143 -0.479 1.000`.
`NO messages in 5 s` for a body = wrong topic name or QTM lost that body (other bodies keep flowing).

Run **one** sender only (`ps aux | grep udp_sender`).

---

## 4. Set up the Pluto drone

1. **Props off.** Charge the battery.
2. Power the drone and join it to the lab WiFi `Qualisys_5G` (station mode), the same network as the laptop.
   *(How the drone is switched from its own AP to the lab WiFi is a firmware/config step not covered by this repo's
   docs: use the procedure your team used before; the last working address was 192.168.1.173.)*
3. Find its IP from the laptop:
   ```bash
   nmap -p 23 --open 192.168.1.0/24       # the drone answers on TCP port 23 (MSP)
   ```
4. The flight URL is `tcp://<drone-ip>:23`, e.g. `tcp://192.168.1.173:23`.
5. Place the drone on the floor in the arena, heading along +x of the mocap world, **flat and still**.

---

## 5. Test mocap alone first (no drone connected)

Do this at the start of every test day. It proves the network, the packet format and the bodies.

```bash
make stop
make mocap_probe          # raw UDP check, no ROS
```
Expect packets from 192.168.1.73 and the bodies present. If `nothing` arrives, see section 11.

```bash
make stop
make mocap                # receiver: /mocap/{plate,camera,pluto_1}/{odom,rpy_deg}
```
Expect `pluto_1 = body 3: ~90 Hz` (and `plate`, `camera` if you send them). In a second terminal:

```bash
make mocap_view           # RViz, fixed frame `mocap`: arrow follows the drone
make dev                  # shell in the container for topic checks
```

Inside `make dev`:
```bash
ros2 topic list | grep mocap
ros2 topic hz /mocap/pluto_1/odom
ros2 topic echo /mocap/pluto_1/odom
ros2 topic echo /mocap/pluto_1/rpy_deg          # turn the drone: yaw must change the right way
```

---

## 6. Track the marker / plate with mocap

The plate is body 2 and shows up as `/mocap/plate/odom` and `/mocap/plate/rpy_deg`.

1. Lab PC: add `_plate_odom:=/qualisys/marker_1/odom` to the sender (section 3.3).
2. Laptop: `make stop; make mocap`. Then in `make dev`:
   ```bash
   ros2 topic hz /mocap/plate/odom
   ros2 topic echo /mocap/plate/odom
   ```
3. Lift the plate 20 cm: z must rise about +0.20 m. If z does not rise, the mocap world is Y-up: use `MOCAP_YUP=true`.
4. If the plate is the body near the ceiling, bodies 1 and 2 are swapped: `make mocap MOCAP_PLATE=1 MOCAP_CAMERA=2`.
5. If receiver warns `PROBLEM: body 1 and body 2 are IDENTICAL`: the sender reads one topic twice, because of stale ROS
   parameters on the lab PC. Run `rosparam delete /ros1_udp_sender` and restart the sender.

### 6.1 Camera + marker vs mocap (calibration and accuracy test)

Used to put the ArUco camera in the mocap frame and then measure the camera accuracy against mocap truth.

**Once, before the lab day**
* Lens intrinsics: `make aruco_calib` (checkerboard). Redo if focus or resolution changed.
* Print marker **id 1**, 5 cm (`calibration/generate_drone_markers.py`), glue it flat on the plate, measure the black square
  with calipers (that is `MARKER_MM`).
* Mocap balls on the plate: 4-5, asymmetric, outside the marker area, 2-5 cm from its edge. Define it as a rigid body while
  it lies flat.

**Record the calibration bag**
```bash
# terminal A: camera node (make real CAM1=/dev/video0 ... or aruco_cameras.launch.py) is running, then the detector:
make aruco 1 MARKER_CM=5 ARGS="dictionary:=CUSTOM_3X3"
# terminal B:
make mocap_record NAME=calib
```
Move the plate under the camera for 60-120 s: cover the whole footprint (corners and edges), several heights (floor to about
1.5 m), tilt +-20-30 degrees, a full yaw turn, **slowly** (under 0.5 m/s). Do not hide the balls or the marker. Ctrl-C ends it;
the bag is `mocap_bags/calib_<date>_<time>/`.

**Solve**
```bash
make mocap_extrinsics BAG=mocap_bags/calib_<date>_<time> MARKER_MM=50
```
Good result: reprojection RMS < 1 px, camera 1-sigma < 2-3 mm, no WARNING lines. Output:
`calibration/output/cameras_mocap.yaml`. If it exists, later `make mocap*` runs pick it up automatically.

**Test runs and analysis**
```bash
make aruco 1 ARGS="cameras_file:=$PWD/calibration/output/cameras_mocap.yaml dictionary:=CUSTOM_3X3"
make mocap_record NAME=hand_sweep            # Ctrl-C when done (IMAGES=1 also records images)
make mocap_compare BAG=mocap_bags/hand_sweep_<date>_<time> MARKER_MM=50
```
Report, CSVs and plots land in `<bag>/compare/`. Keep `MARKER_MM` the same for `mocap_extrinsics` and `mocap_compare`, and do
not move the camera between calibration and tests. Suggested runs: static at about 9 grid points and 3 heights (10 s each),
slow hand sweeps, yaw turns, fast moves, a real flight, covering the marker briefly.

Do **not** run `make aruco` while flying on mocap: it publishes camera odom on the same `/drone1/odom_in`.

---

## 7. Fly the drone with mocap (3 terminals)

Prerequisites: sections 3 (sender running), 4 (drone on lab WiFi, IP known), 5 (mocap alone verified). **Props off** until the
checks pass.

**Terminal 1: mocap receiver + drone bridge**
```bash
make stop
make real FCU=tcp://<drone-ip>:23 MOCAP_RX=1 ZERO_Z=1
```
* `ZERO_Z=1` zeroes z on the first 50 samples: the drone must sit on the floor. Alternative: `Z_OFFSET=0.05` (metres, subtracted).
* `MOCAP_RX=1` implies `MOCAP_SOURCE=odom` and `CAMERAS=false`.
* Options: `MOCAP_PORT=5555 MOCAP_PLUTO=3 MOCAP_PLATE=2 MOCAP_CAMERA=1 MOCAP_STAMP=auto|receive|sender MOCAP_YUP=false`,
  `ARGS="..."` for extra launch arguments.
* Wait for these log lines: **`FCU connected`**, **`odom input ok`**, receiver **`pluto_1 = body 3: ~90 Hz`**.
  `no odom input` = receiver not running or no packets.

**Terminal 2: swarm controller**
```bash
make dev
ros2 launch magis_swarm_control swarm_control.launch.py count:=1
```
Wait for **`READY_DISARMED`**. Controller replies print here.

**Terminal 3: checks and commands**
```bash
make dev
```

### Pre-flight checks (in terminal 3)

| Check | Command | Good |
|---|---|---|
| Raw packets arrive | `make mocap_probe` (stop terminal 1 first, same port) | packets from 192.168.1.73 |
| Drone body rate | `ros2 topic hz /mocap/pluto_1/odom` | about 90 Hz |
| Odom into the bridge | `ros2 topic hz /drone1/odom_in` | about 90 Hz |
| Odom for the controller | `ros2 topic hz /drone1/odom` | about 90 Hz |
| Position | `ros2 topic echo /drone1/odom` (`pose.pose.position`) | x, y plausible in the room, z about 0 on the floor |
| **Lift-by-hand z test** | lift the drone 20 cm and put it back | z rises about +0.20 m, then returns |
| Heading | `ros2 topic echo /mocap/pluto_1/rpy_deg` while turning it | yaw changes the right way |
| FC link | `ros2 topic echo /drone1/magisros/state` | connected; attitude changes when tilted |
| Visual | `make mocap_view` | arrow follows the drone |

Foxy `ros2 topic echo` cannot combine `--field` with `--once`.

### Commands

Send from terminal 3 (replies appear in terminal 2):
```bash
ros2 topic pub --once /swarm/command std_msgs/msg/String "{data: 'STATUS'}"
ros2 topic pub --once /swarm/command std_msgs/msg/String "{data: 'ARM'}"
ros2 topic pub --once /swarm/command std_msgs/msg/String "{data: 'TAKEOFF'}"        # or 'TAKEOFF 1.2'
ros2 topic pub --once /swarm/command std_msgs/msg/String "{data: 'LAND'}"
ros2 topic pub --once /swarm/command std_msgs/msg/String "{data: 'KILL'}"           # emergency disarm
```

Flight sequence once all checks passed and the arena is clear: `STATUS` -> props on -> `ARM` -> `TAKEOFF` (low, e.g.
`TAKEOFF 0.5` first) -> watch -> `LAND`. Flight height for the camera tests is about 1.0 m.

---

## 8. Emergency

* `KILL` on `/swarm/command` disarms immediately (the drone drops).
* Keep a terminal with the `KILL` line already typed, or a hand on the drone's own kill/RC if it has one.
* If mocap drops during flight (packets stop, body lost): `LAND` or `KILL`. Check the receiver log for
  `packets stopped N s ago`.

---

## 9. Record a flight

* **Mocap only:** `make mocap_record NAME=flight1` (receiver + bag, Ctrl-C closes the bag; wait for `pluto_1 = body 3: ~90 Hz`).
  Then for the flight use `make real FCU=... MOCAP_SOURCE=odom CAMERAS=false` (no `MOCAP_RX`, the receiver is already running).
* **While flying with `MOCAP_RX=1`:** in `make dev` run
  `ros2 bag record /mocap/pluto_1/odom /drone1/odom /tf`.
* Bags go to `mocap_bags/`. Analysis: `make mocap_compare BAG=...` (section 6.1).

Bag topics recorded by `mocap_record`: `/mocap/{pluto_1,plate,camera}/{odom,rpy_deg}`, `/mocap/plate/drone_pose`, `/cam1/markers`,
`/cam1/camera_info`, `/droneK/{odom_in,odom}`, `/tf`, `/tf_static` (`IMAGES=1` adds compressed images).

---

## 10. Shut down

```bash
make stop        # stops all magis-* containers
```
Container names are fixed (`magis-real`, `magis-mocap`). `timeout ... make x` only kills the make client, not the container:
use `make stop` / `docker stop`. Then power off the drone, stop the lab-PC sender (Ctrl-C), remove the battery.

---

## 11. Troubleshooting

Quick isolation order: `udp_test_send.py` (network + format) -> `make mocap_probe` (our sender's packets) -> `make mocap`
(ROS 2 receiver) -> `ros2 topic hz` / `rqt_plot`.

| Symptom | Cause / fix |
|---|---|
| `make mocap_probe` says `nothing` | `target_ip` on the lab PC must be one of the IPs the probe prints; same subnet (ping both ways; wired LAN vs WiFi differ); `sudo ufw allow 5555/udp`; sender printing `sent ... Hz`? |
| Test: lab PC `python udp_test_send.py <laptop IP> 5555 10` | Test packets arrive but real ones do not: sender is waiting for a topic or targets another IP (`rosparam get /ros1_udp_sender/target_ip`). Nothing arrives: network/firewall. |
| Sender: `No odom received yet on any body topic` | no odom topic has data: `rostopic hz /qualisys/pluto_1/odom`, check QTM tracking |
| `no odom input` (make real) | forgot `MOCAP_RX=1`, or no packets: `make mocap_probe` |
| `pluto_1` rate 0, other bodies fine | body number mismatch: `MOCAP_PLUTO=<n>` |
| Body shows `absent` / `body3 --` | that body is NaN/empty (not tracked, or the sender has no topic for it): harmless to the others |
| "cannot listen on udp port 5555 ... another receiver running?" | probe, `make mocap`, `mocap_record`, `make real MOCAP_RX=1` or the lab `ros2_udp_receiver.py` holds the port: `make stop` |
| Container name already in use | `make stop` |
| z off by a constant | `ZERO_Z=1` or `Z_OFFSET=<m>` |
| Axes swapped / z is not up | `MOCAP_YUP=true`, or fix the rigid body orientation (x fwd, y left, z up) |
| Plate is the body near the ceiling | `MOCAP_PLATE=1 MOCAP_CAMERA=2` |
| `packets stopped N s ago` | sender stopped or network down: restart the sender, check WiFi |
| Cannot reach drone / `FCU` never connects | laptop on the wrong WiFi, wrong IP: redo `nmap -p 23 --open 192.168.1.0/24` |
| `/drone1/odom` very noisy | lower `velocity_lpf_hz` in `drone_odom_publisher` |
| Odometry rotated | rigid body axes not FLU or mocap world not z-up |
| `make mocap_extrinsics` WARNING / RMS > 1 px | too little coverage: more area/heights/tilt, full yaw turn, slower, record again |
| Build fails half-way | never leave `__pycache__` in `src/magis_mocap_udp/lab_pc/`; delete it and `make build` again |

---

## 12. Cheat sheet

```bash
# --- lab PC ---
python ros1_udp_sender_mocap.py _target_ip:=<laptop IP> _pluto_odom:=/qualisys/pluto_1/odom \
       _plate_odom:=/qualisys/marker_1/odom _camera_odom:=/qualisys/cam/odom

# --- laptop: mocap only ---
make stop && make mocap_probe          # raw packets
make stop && make mocap                # receiver
make mocap_view                        # RViz (second terminal)
make mocap_record NAME=run1            # bag

# --- laptop: fly ---
nmap -p 23 --open 192.168.1.0/24                                   # find the drone
make stop && make real FCU=tcp://<drone-ip>:23 MOCAP_RX=1 ZERO_Z=1  # terminal 1
make dev   # then: ros2 launch magis_swarm_control swarm_control.launch.py count:=1   (terminal 2)
make dev   # then: ros2 topic pub --once /swarm/command std_msgs/msg/String "{data: 'ARM'}"   (terminal 3)
make stop                                                          # when finished
```

## 13. More detail

* `docs/RUNNING.md`: short run + check guide
* `docs/mocap/README.md`: mocap docs index (architecture, UDP protocol `!I45d` 364 B, lab-PC setup, receiver parameters,
  calibration, recording/analysis, troubleshooting, reference)
* `src/magis_mocap_udp/README.md`, `src/magis_mocap_udp/lab_pc/README.txt`: package and lab-PC kit (`run_all_checks.sh` writes a
  report you can send back)
* `make help`: every make target and variable

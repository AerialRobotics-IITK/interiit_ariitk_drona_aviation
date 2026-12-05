# Synchronized Multi-Drone Swarm Execution

This is a solution to the Drona Aviation Synchronized Multi-Drone Swarm Execution Problem Statement. Pluto drones
with MagisV2 firmware fly two tasks in a 3 x 3 x 3 m room: a line formation with a travelling wave, and a circle formation
with vertical oscillation. One roof camera tracks an ArUco marker on each drone, and a single controller flies the swarm.
The system has been tested in real life with **4** drones, the videos show **3**, and it scales up to **10** drones.

<table>
<tr><td align="center"><a href="docs/videos/takeoff.mp4"><img src="docs/videos/takeoff.gif" width="260" alt="Take-off"></a><br>Take-off</td><td align="center"><a href="docs/videos/close_takeoff.mp4"><img src="docs/videos/close_takeoff.gif" width="260" alt="Close take-off"></a><br>Close take-off</td><td align="center"><a href="docs/videos/landing.mp4"><img src="docs/videos/landing.gif" width="260" alt="Landing"></a><br>Landing</td></tr>
<tr><td align="center"><a href="docs/videos/line_formation.mp4"><img src="docs/videos/line_formation.gif" width="260" alt="Line formation"></a><br>Line formation</td><td align="center"><a href="docs/videos/line_wave.mp4"><img src="docs/videos/line_wave.gif" width="260" alt="Line wave"></a><br>Line wave</td><td align="center"><a href="docs/videos/circle_formation.mp4"><img src="docs/videos/circle_formation.gif" width="260" alt="Circle formation"></a><br>Circle formation</td></tr>
<tr><td align="center"><a href="docs/videos/circle_wave.mp4"><img src="docs/videos/circle_wave.gif" width="260" alt="Circle wave"></a><br>Circle wave</td><td align="center"><a href="docs/videos/drift_correction_1.mp4"><img src="docs/videos/drift_correction_1.gif" width="260" alt="Drift correction 1"></a><br>Drift correction 1</td><td align="center"><a href="docs/videos/drift_correction_2.mp4"><img src="docs/videos/drift_correction_2.gif" width="260" alt="Drift correction 2"></a><br>Drift correction 2</td></tr>
<tr><td align="center"><a href="docs/videos/collision.mp4"><img src="docs/videos/collision.gif" width="260" alt="Collision avoidance"></a><br>Collision avoidance</td><td align="center"><a href="docs/videos/geofence.mp4"><img src="docs/videos/geofence.gif" width="260" alt="Geofence"></a><br>Geofence</td></tr>
</table>

<p align="center">
  <img src="docs/images/graph.webp" width="900" alt="Data flow: Arducam, ArUco detector, Kalman filter, /droneK/odom, swarm controller, stick commands, magisros, Pluto 1.2 drone">
</p>

Mocap can replace the camera, detector and filter. In Gazebo, the firmware built for PC replaces the drone.

## Table of Contents

1. [Repository Structure](#1-repository-structure)
2. [Requirements](#2-requirements)
3. [Setup and Configurations](#3-setup-and-configurations)
4. [Network Setup](#4-network-setup)
5. [Quick Start](#5-quick-start)
6. [Run Simulations](#6-run-simulations)
7. [Real Drone Setup and Usage](#7-real-drone-setup-and-usage)
8. [Dashboard and Controls](#8-dashboard-and-controls)
9. [Troubleshooting](#9-troubleshooting)
10. [Results](#10-results)
11. [Acknowledgements and Licences](#11-acknowledgements-and-licences)

## 1. Repository Structure

```
.
├── swarm/          swarm controller (mission states, formations, waves), shared code, launch files
├── control/        low-level control loops, magisros drone bridge, Pluto ROS package
├── localization/   camera driver, ArUco detector, Kalman filter, mocap receiver, calibration
├── safety/         take-off planning, collision filter, geofence, fault monitor, preflight checks
├── sim/            Gazebo models and worlds, MagisV2 firmware and its PC build
├── monitoring/     web console, recording and plots, live checks
├── config/         every YAML setting
├── docker/         Makefile and run scripts
├── logs/           output of runs (not committed)
├── report/         technical and performance reports
├── docs/           guides, images and videos
├── *.sh            launchers run from here: swarm_up, swarm_controller, swarm_commands, vision_compare, analyze, run
└── Dockerfile      application image and dependencies
```

| Mission | Implementation | Folder |
|---|---|---|
| Formation and trajectories | Hungarian and Murty slot assignment, minimum-jerk paths, line and circle waves | `swarm/` |
| Collision and pre-flight checks | planned-path checks, collision braking, staggered take-off, camera-view geofence | `safety/` |
| External positioning | marker ID = drone number, camera-to-room calibration, stale data rejected after 0.3 s | `localization/` |
| Drift correction | closed-loop position control on the camera or mocap estimate | `control/` |
| Monitoring and logs | terminal and web consoles, flight CSVs, recorded runs and plots | `monitoring/`, `logs/` |
| Simulation | Gazebo with camera, detector and firmware in the loop, 1 to 10 drones | `sim/` |
| Configuration and deployment | drone IDs, addresses and parameters in YAML; Dockerfile lists the dependencies | `config/`, `Dockerfile` |

## 2. Requirements

Only these are installed on your computer. ROS 2 Foxy, Gazebo 11, OpenCV, Eigen and the rest are inside the Docker
image (`make docker`), so their versions don't matter on the host.

| On your computer | Version tested | Needed for |
|---|---|---|
| Linux with a desktop (X11) | Ubuntu 24.04 | everything |
| Docker, usable without `sudo` | 29.10 | everything |
| tmux | 3.4 | `./run.sh`, `./swarm_up.sh` |
| Python 3 with NumPy, PyYAML, OpenCV (with `aruco`) | 3.12, NumPy 1.26, PyYAML 6.0, OpenCV 4.6 | helper scripts, camera checks |
| SciPy | 1.11 | camera calibration only |
| `v4l-utils` | distribution package | USB camera only |
| Node.js | 18+ | `./run.sh test` only |
| `gcc-arm-none-eabi` | distribution package | building drone firmware only |

```bash
sudo apt-get install tmux v4l-utils python3-numpy python3-yaml python3-opencv python3-scipy
```

**Other Linux distributions** (Debian, Fedora, Arch, ...) should work: install the same packages with your package manager.
Only Ubuntu 24.04 has been tested.

**Windows** is not supported natively: the scripts are bash, and the containers use host networking and X11. WSL2 with
Ubuntu (and Docker inside WSL or Docker Desktop with the WSL backend) can run the simulation (WSLg shows Gazebo), but this
is untested. For real drones use a Linux PC: the drone TCP links, the camera UDP stream and USB cameras don't reach the
containers reliably through WSL2. **macOS** is not supported for the same reasons.

Hardware:

* Pluto 1.2 drones, each with a 6 cm ArUco marker.
* One roof camera, looking straight down from the room centre, either:
  * an Arducam camera on a Jetson Orin Nano, streaming over Ethernet (the setup used for the results), or
  * a USB webcam, such as a Logitech C920, plugged into this computer with an active USB cable (`MODE=usb`, section 7.3).
* A Wi-Fi router for the drones.
* Optional: a Qualisys motion-capture system.

An internet connection is needed to build the image.

## 3. Setup and Configurations

Commands run from the repository root.

```bash
make docker && make build        # image, then workspace and PC firmware
make test                        # unit tests
```

| Setting | File in `config/` |
|---|---|
| drone IDs, IP and MAC addresses | `drones.yaml` |
| marker sizes | `markers.yaml` |
| formation shape, spacing and planner | `swarm/high_level_controller.yaml` |
| wave amplitude, period and laps | `swarm/wave_parameters.yaml` |
| take-off, landing and mission script | `swarm/mission.yaml` |
| faults, collision filter, geofence | `safety/safety.yaml` |

Edits to existing files apply on restart; new files need `make build`. Commands are typed in `swarm_commands.sh` or published
on `/swarm/command`.

## 4. Network Setup

| Link | Address or port |
|---|---|
| drones, over the Wi-Fi router | TCP 23 on each drone, addresses in `config/drones.yaml` |
| roof camera, Jetson over Ethernet | Jetson `192.168.10.2` to computer `192.168.10.1`, UDP 5600 (a USB webcam needs no network) |
| motion capture, from the lab PC | UDP 5555 |
| web console | ports 8000 and 9090 |

**Drones.** Connect to the drone's own Wi-Fi, run `telnet 192.168.4.1 23`, send `+++AT MODE 3` and
`+++AT STA <ssid> <password>`, power-cycle it, and enter its `ip` and `mac` in `config/drones.yaml`. Reserve each address
in the router.

**Camera (Jetson + Arducam over Ethernet only; a USB webcam needs none of this).** Set up the Ethernet port once,
replacing `enp2s0` with its name (`ip link` lists the ports):

```bash
sudo nmcli con add type ethernet ifname enp2s0 con-name pole ipv4.method manual \
  ipv4.addresses 192.168.10.1/24 ipv4.never-default yes ipv6.method ignore
sudo nmcli con up pole
echo 'net.core.rmem_max=26214400' | sudo tee /etc/sysctl.d/90-pole-camera.conf && sudo sysctl --system
sudo ufw allow 5600/udp
```

**Motion capture.** Run `sudo ufw allow 5555/udp`, copy `localization/magis_mocap_udp/lab_pc/` into the lab PC's
`mocap_qualisys` package, and run there:

```bash
roslaunch mocap_qualisys abc.launch server_address:=<QTM IP> udp_port:=-1 target_ip:=<this PC> drones:=1,2,3,4
```

**Console from a second computer.** Open the address printed by `./run.sh`. Starting and stopping the swarm from
it needs the access code shown in the console pane. With `ufw`, run
`sudo ufw allow from <its IP> to any port 8000,9090 proto tcp`. Anyone who reaches port 9090 can command the drones, so use a
private network.

## 5. Quick Start

Everything runs from the repository root. The first time only (needs internet):

```bash
sudo apt-get install tmux v4l-utils python3-numpy python3-yaml python3-opencv python3-scipy
make docker          # the Docker image
make build           # the code and the PC firmware (again after every git pull)
./run.sh build       # the web console image
```

Then fly a simulated swarm from the web page:

```bash
./run.sh             # opens a tmux session and the console; open http://localhost:8000
```

1. On the page choose the use case **gazebo_camera** and the drones (for example `1,2,3,4`), press **Start**, and wait
   until every pre-flight check is green.
2. Press `A` (arm), `T` (take off), `N` (line) or `C` (circle), `W` (wave), `L` (land). Each key opens a box; press it
   again to send. `K` is the emergency stop.
3. When finished:

```bash
./run.sh stop                   # stops the swarm, the console and the tmux session
./analyze.sh gazebo_camera      # graphs of the run you just flew (section 6.2)
```

| Command | What it does |
|---|---|
| `./run.sh build` | builds the web console image (once) |
| `./run.sh` | starts the console and the swarm panes in tmux; run it again to come back to the session |
| `./run.sh stop` | stops everything (for real drones it asks first) |
| `./run.sh demo` | the web page only, with made-up data, to try the buttons |
| `./run.sh test` | tests of the console |
| `./analyze.sh <use case>` | graphs of the newest recorded run of that use case |
| `./swarm_up.sh`, `./swarm_controller.sh`, `./swarm_commands.sh` | the same system without the web page, one terminal each (section 6.1) |

The use cases, chosen on the web page or given to `./swarm_up.sh`:

| Use case | Position from | Flies? |
|---|---|---|
| `gazebo_camera` | the simulated roof camera (1 to 10 drones) | yes, in Gazebo |
| `real_camera` | the real roof camera and the ArUco markers | yes |
| `real_mocap` | the lab motion capture | yes |
| `real_mocap_camera` | the camera flies, the mocap only records for comparison | yes |
| `vision_test` | camera compared with mocap | no |

Drone number K always means ArUco marker K on the drone, the entry `aruco_id: K` in `config/drones.yaml` and `/droneK` in ROS.

## 6. Run Simulations

### 6.1 The two tasks

Start as in section 5 (`./run.sh`, use case `gazebo_camera`) or, without the web page, in three terminals:

```bash
sudo sysctl -w net.core.rmem_max=4194304 net.core.wmem_max=4194304   # buffers for the simulated camera
./swarm_up.sh gazebo_camera 1,2,3,4   # terminal 1: wait for the green READY bar
./swarm_controller.sh                 # terminal 2: controller and live status
./swarm_commands.sh                   # terminal 3: one pane per command, type it and press Enter
./swarm_up.sh stop                    # when finished
```

Send each command after the previous one has finished:

| Task | Command sequence | Motion |
|---|---|---|
| 1. Line with wave | `ARM`, `TAKEOFF`, `FORMATION 4 line`, `WAVE`, `LAND` | 0.25 m, 5 s sine travelling along the line, quarter-cycle shift between neighbours, 3 cycles |
| 2. Circle with oscillation | `ARM`, `TAKEOFF`, `FORMATION 4 circle`, `WAVE`, `LAND` | 2 turns of 12 s each, with 0.15 m up and down |

Spacing is 0.60 m at 1.0 m height. Give a run a name with `./swarm_up.sh gazebo_camera 1,2 RUN_NAME=test_one`.

### 6.2 Analyse a run

Every run started by `./run.sh` or `./swarm_up.sh` is recorded by itself into
`logs/<simulation|hardware>/<use case>/<time>[_<name>]/`. After the run:

```bash
./analyze.sh gazebo_camera              # newest run of that use case
./analyze.sh real_camera test_one       # the run whose folder name contains test_one
./analyze.sh real_camera T=10:40        # only seconds 10 to 40
./analyze.sh real_camera drones=2       # only drone 2
./analyze.sh list                       # every recorded run
```

The graphs (set point against actual position, commands, paths, sensors, EKF against mocap, and the separation between
drones) go to `<run folder>/plots/`, with the RMS and maximum errors in `plots/summary.txt`.

## 7. Real Drone Setup and Usage

Do steps 7.1 to 7.4 once, after the network setup of section 4. Then do 7.5 to 7.7 every session.

### 7.1 Drones

1. Flash the firmware: `make fw && make flash`.
2. Put each drone on the router (section 4, **Drones**) and write its `ip` and `mac` under its `aruco_id` in
   `config/drones.yaml`. Set `enabled: true` for the drones you use by default.
3. Check: `make drones_check` reports every drone reachable and warns if an address moved.

### 7.2 Markers

1. Print `localization/calibration/boards/drone_markers_3x3_6cm_A4.pdf` at 100 % (no "fit to page").
2. Glue marker K flat on drone K, top edge toward the nose.
3. Measure the black square with calipers and write it into `config/markers.yaml` (`drone_marker_cm`, default `6.0`).
   A size that is 2 % wrong puts the drone about 6 cm off in height.

### 7.3 Camera

Mount the camera flat on the roof centre, lens straight down.

* **Jetson camera over Ethernet** (default): set up the Ethernet port as in section 4, power the Jetson, wait 40 s,
  then `ping 192.168.10.2`.
* **USB camera (C920)**: plug it in with an active USB cable and add `MODE=usb` to the camera commands, or set
  `mode: usb` in `config/localization/camera_driver/camera_driver.yaml`.

With `mode: auto` (the default) the Jetson is used if its frames arrive, else the USB camera. Check the picture and the
markers with `make cam_check`.

### 7.4 Calibrate the camera

Print the boards in `localization/calibration/boards/` at 100 % and glue them flat on something stiff. Then:

```bash
make stop                 # nothing else may hold the camera
make calibrate            # lens: move the chessboard (chessboard_10x7_25mm_A4) until all bars are green,
                          #       then CALIBRATE, SAVE, close the window   (USB camera: make calibrate MODE=usb)
make calibration_ext      # pose in the room: lay the ChArUco board (charuco_7x5_85mm_drone_A1) flat on the
                          #       floor at the centre, then near the four picture corners, then raised; type done
```

On a new PC with the same camera you can skip the lens step:
`mkdir -p ~/.magis/cameras && cp config/localization/calibration/lens/cam1_*.yaml ~/.magis/cameras/`.
Repeat `make calibration_ext` whenever the camera moves. Details: `localization/calibration/README.md`.

### 7.5 Checks before each session

```bash
make cam_check                  # camera sees the markers
make drones_check               # drones reachable
make drones_live IDS=1,2,3,4    # propellers off: connected and allowed to arm
```

### 7.6 Fly

Place the drones level on the floor in the camera view, nose along +x, spread apart. Then either:

* **Web console:** `./run.sh`, open http://localhost:8000, choose `real_camera` (or `real_mocap`) and the drones,
  press **Start**, go through the pre-flight checklist and fly with the keys of section 8.
* **Terminals:** `./swarm_up.sh real_camera 1,2,3,4`, `./swarm_controller.sh`, `./swarm_commands.sh`, then the command
  sequences of section 6.1.

Keep the `KILL` pane (or the `K` key) ready. Stop with `./run.sh stop` or `./swarm_up.sh stop`.

### 7.7 Analyse

```bash
./analyze.sh real_camera        # or real_mocap, real_mocap_camera, vision_test
```

## 8. Dashboard and Controls

The web console (`./run.sh`, then http://localhost:8000) starts the same scripts and sends the same commands.

The screenshots below are from a Gazebo simulation run with two drones: line formation, wave and landing (4 December 2026).

**Pre-flight checklist** with the state of each drone:

<p align="center"><img src="docs/images/console_preflight.png" width="900" alt="Pre-flight screen with checklist, drone cards and camera feed"></p>

**Flight control** with trajectories, positions, camera feed and command buttons:

<p align="center"><img src="docs/images/console_flight.png" width="900" alt="Flight screen with 3D view, swarm state, plots and command buttons"></p>

**Flight replay** from the report screen, showing the drones' paths and height traces:

<p align="center"><img src="docs/images/console_report.png" width="900" alt="Spatial replay and height trace from the report screen"></p>

Pressing a command key opens its box; pressing it again sends the command with the values shown.

| Console key | Action | Screen |
|---|---|---|
| `A`, `T` | arm; take off | flight |
| `C`, `N` | circle formation; line formation | flight |
| `W`, `G` | wave; go to | flight |
| `S`, `L` | stop; land | flight |
| `K` | abort: asks first, `K` again confirms | all |
| `1` to `4`, `0` | choose one drone, or all drones, for abort | all |
| `Esc` | close the box or question | all |

| Terminal key (run scripts, tmux) | Action |
|---|---|
| `Ctrl-b` then an arrow key | select a pane |
| `Ctrl-b z` | enlarge the pane, and back |
| `Ctrl-b n` | next window (raw controller output) |
| `Ctrl-b d` | detach; everything keeps running |
| mouse wheel, `q` | scroll a pane; return to live output |

`KILL` (all drones) or `KILL <id>`, typed in the `KILL` pane, is the emergency stop: it cuts the motors, so flying drones fall.

Other features of the console:
* Pre-flight step 9 arms the drones, reads every sensor of every drone together for 3 s (yaw and tilt rates, gyro, accelerometer, speed, battery voltage), aborts and checks that every drone disarms. A reading no standing drone can give disarms at once and fails the step; the operator can then rerun it or choose **Force continue**.
* The Wave popup has a **Circle formation: turn the ring** option, which sends `WAVE spin`.
* The drone cards show the battery voltage next to OK or LOW.

## 9. Troubleshooting

| Symptom | Action |
|---|---|
| `STOPPED at <step>` on start-up | read the log in `logs/system/`, run `./swarm_up.sh stop`, start again |
| container or session already running | `./swarm_up.sh stop` or `make stop` |
| no topics visible | use the run scripts' domain: `ROS_DOMAIN_ID=21 make dev` |
| drone not reachable | check the router Wi-Fi and the address with `make drones_check`; only one program may hold port 23 |
| marker not detected | check print size, white margin, light, focus and that the drone is in the picture |
| position lost in flight | the marker left the camera view or was missed; check light and position |
| simulated position flickers | raise the buffers with the `sysctl` command of section 5 |
| motion-capture height does not change | the mocap world is Y-up: add `MOCAP_YUP=true` |
| no motion-capture data | check `target_ip`, subnet and firewall with `make mocap_probe` |

## 10. Results

| Setting | Test | Result |
|---|---|---|
| Software | `make build`, `make test` | 19 packages built; 87 pytest tests and 137 gtests passed |
| Simulation | filter against Gazebo truth, four drones | 3.6 mm RMS position error |
| Simulation | two drones, line and circle tasks with waves, current code (5 December) | 2.3 to 2.4 cm RMS position error in hover, 1.2 to 2.3 cm in formations, 3.1 to 3.5 cm in waves; closest centre distance 0.55 m |
| Real drone, mocap | one drone, 60 s hover | 0.03 m RMS error per axis |
| Real drone, mocap | one drone, up-down wave  | 0.02 m RMS height error |

The real flights were made with an earlier version of the code.

## 11. Acknowledgements and Licences

Built on MagisV2 firmware and the Pluto ROS package (Drona Aviation), ROS 2, Gazebo, OpenCV and Eigen. We use the
Hungarian method (Kuhn, 1955), Murty's assignment ranking (1968), DSATUR graph colouring (Brélaz, 1979), minimum-jerk
trajectories (Flash and Hogan, 1985) and a Kalman filter in the style of PX4 ekf2.

`sim/MagisV2` carries its own `LICENSE`; other packages declare GPL-3.0-or-later or Apache-2.0 in `package.xml`.

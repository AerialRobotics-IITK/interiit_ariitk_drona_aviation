# Drona Aviation Problem Statement Solution by Team 7882

This is Team 7882's solution to the Drona Aviation Synchronized Multi-Drone Swarm Execution Problem Statement. Pluto drones
with MagisV2 firmware fly two tasks in a 3 x 3 x 3 m room: a line formation with a travelling wave, and a circle formation
with vertical oscillation. One roof camera tracks an ArUco marker on each drone, and a single controller flies the swarm.
The system has been tested in real life with **4** drones, the videos show **3**, and it scales up to **10** drones.

<table>
<tr><td align="center"><a href="docs/videos/takeoff.mp4"><img src="docs/videos/takeoff.gif" width="260" alt="Take-off"></a><br>Take-off</td><td align="center"><a href="docs/videos/close_takeoff.mp4"><img src="docs/videos/close_takeoff.gif" width="260" alt="Close take-off"></a><br>Close take-off</td><td align="center"><a href="docs/videos/landing.mp4"><img src="docs/videos/landing.gif" width="260" alt="Landing"></a><br>Landing</td></tr>
<tr><td align="center"><a href="docs/videos/line_formation.mp4"><img src="docs/videos/line_formation.gif" width="260" alt="Line formation"></a><br>Line formation</td><td align="center"><a href="docs/videos/line_wave.mp4"><img src="docs/videos/line_wave.gif" width="260" alt="Line wave"></a><br>Line wave</td><td align="center"><a href="docs/videos/circle_formation.mp4"><img src="docs/videos/circle_formation.gif" width="260" alt="Circle formation"></a><br>Circle formation</td></tr>
<tr><td align="center"><a href="docs/videos/circle_wave.mp4"><img src="docs/videos/circle_wave.gif" width="260" alt="Circle wave"></a><br>Circle wave</td><td align="center"><a href="docs/videos/drift_correction_1.mp4"><img src="docs/videos/drift_correction_1.gif" width="260" alt="Drift correction 1"></a><br>Drift correction 1</td><td align="center"><a href="docs/videos/drift_correction_2.mp4"><img src="docs/videos/drift_correction_2.gif" width="260" alt="Drift correction 2"></a><br>Drift correction 2</td></tr>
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

| Component | Where | Minimum version | Other versions |
|---|---|---|---|
| Ubuntu with a desktop | host | 24.04 | |
| Docker, usable without `sudo` | host | 29.10 | newer (29.10+) |
| tmux | host | 3.4 | newer (3.4+) |
| ROS 2 | image | Foxy | Foxy only |
| Gazebo | image | 11 | 11.x only (11.11.0 used) |
| Ubuntu inside the image | image | 20.04 | 20.04 only |
| CMake | image | 3.10 | 3.10+ (3.16.3 used) |
| C++ compiler | image | C++17 | GCC 9.4.0 used |
| Python | image, host | 3.8 | 3.8+ (3.12.3 on the host) |
| OpenCV with `aruco` | image, host | 4.2 | 4.2+ (4.6.0 on the host) |
| NumPy | image, host | 1.17.4 | up to 1.x (1.26.4 on the host); not 2.x |
| SciPy (camera calibration) | host | 1.11.4 | newer (1.11.4+) |
| PyYAML | image, host | 5.3.1 | 5.3.1+ (6.0.1 on the host) |
| Matplotlib (plots) | image | 3.1.2 | 3.1.2+ |
| Eigen | image | 3.3.7 | 3.3.7+ |
| Node.js (console tests only) | host | 18 | 18+ (22 used) |
| `gcc-arm-none-eabi` (drone firmware only) | host | distribution package | |

The image versions are fixed by the `Dockerfile` and need no installation. Host minimums are the versions tested.

Hardware: Pluto 1.2 drones with a 6 cm ArUco marker each, an Arducam camera on a Jetson Orin Nano mounted at the roof, and a
Wi-Fi router. A Qualisys motion-capture system is optional. An internet connection is needed to build the image.

## 3. Setup and Configurations

Commands run from the repository root.

```bash
sudo apt-get install tmux v4l-utils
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
| roof camera, over Ethernet | Jetson `192.168.10.2` to computer `192.168.10.1`, UDP 5600 |
| motion capture, from the lab PC | UDP 5555 |
| web console | ports 8000 and 9090 |

**Drones.** Connect to the drone's own Wi-Fi, run `telnet 192.168.4.1 23`, send `+++AT MODE 3` and
`+++AT STA <ssid> <password>`, power-cycle it, and enter its `ip` and `mac` in `config/drones.yaml`. Reserve each address
in the router.

**Camera.** Set up the Ethernet port once, replacing `enp2s0` with its name:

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
roslaunch mocap_qualisys rishabh_inter_iit.launch server_address:=<QTM IP> udp_port:=-1 target_ip:=<this PC> drones:=1,2,3,4
```

**Console from a second computer.** Open the address printed by `./run.sh`. Starting and stopping the swarm from
it needs the access code shown in the console pane. With `ufw`, run
`sudo ufw allow from <its IP> to any port 8000,9090 proto tcp`. Anyone who reaches port 9090 can command the drones, so use a
private network.

## 5. Quick Start

After the setup of section 3, start a four-drone simulation:

```bash
./run.sh   # for using Dashboard, for stopping the simulation, use ./run.sh stop
```

or alternatively,

```bash
sudo sysctl -w net.core.rmem_max=4194304 net.core.wmem_max=4194304   # buffers for the simulated camera
./swarm_up.sh gazebo_camera 1,2,3,4   # terminal 1: wait for the green READY bar
./swarm_controller.sh                 # terminal 2: controller and live status
./swarm_commands.sh                   # terminal 3: one pane per command
./swarm_up.sh stop                    # when finished
```

## 6. Run Simulations

Start the simulation as in section 5. Each command is sent after the previous one has finished.

| Task | Command sequence | Motion |
|---|---|---|
| 1. Line with wave | `ARM`, `TAKEOFF`, `FORMATION 4 line`, `WAVE`, `LAND` | 0.25 m, 5 s sine travelling along the line, quarter-cycle shift between neighbours, 3 cycles |
| 2. Circle with oscillation | `ARM`, `TAKEOFF`, `FORMATION 4 circle`, `WAVE`, `LAND` | 2 turns of 12 s each, with 0.15 m up and down |

Spacing is 0.60 m at 1.0 m height. `./analyze.sh gazebo_camera` plots set point against actual position and
drone separation.

## 7. Real Drone Setup and Usage

Prepare once, after the network setup of section 4. Put the marker flat on each drone, top edge toward the nose. The
calibration boards are in `localization/calibration/boards/`.

```bash
make fw && make flash                      # firmware
make calibrate && make calibration_ext     # camera lens, then camera pose (first board placement = room origin)
```

Before each session, then fly either task with the sequences of section 6:

```bash
make cam_check                             # camera sees the markers
make drones_check                          # drones reachable
make drones_live IDS=1,2,3,4               # propellers off: connected and allowed to arm
./swarm_up.sh real_camera 1,2,3,4     # terminal 1 (real_mocap for motion capture)
./swarm_controller.sh                 # terminal 2
./swarm_commands.sh                   # terminal 3
```

Start drones level with the nose along +x and keep the `KILL` pane open.

## 8. Dashboard and Controls

The web console starts the same scripts and sends the same commands. Build it once, then start it and open
http://localhost:8000:

```bash
./run.sh build
./run.sh
```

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

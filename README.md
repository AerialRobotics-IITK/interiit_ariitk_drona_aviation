# Drona Aviation Problem Statement Solution by Team 7882

This is Team 7882's solution to the Drona Aviation Synchronized Multi-Drone Swarm Execution Problem Statement. It flies four Pluto drones with MagisV2 firmware in a 3 x 3 x 3 m room in two tasks, a line formation with a travelling wave and a circle formation with vertical oscillation. One roof camera and ArUco markers give the positions. The system is scalable upto ten drones.

<table>
<tr><td align="center"><a href="docs/videos/Kittens_Talking_480p.mp4"><img src="docs/videos/Kittens_Talking.gif" width="260" alt="Take-off"></a><br>Take-off</td><td align="center"><a href="docs/videos/Kittens_Talking_480p.mp4"><img src="docs/videos/Kittens_Talking.gif" width="260" alt="Close take-off"></a><br>Close take-off</td><td align="center"><a href="docs/videos/Kittens_Talking_480p.mp4"><img src="docs/videos/Kittens_Talking.gif" width="260" alt="Landing"></a><br>Landing</td></tr>
<tr><td align="center"><a href="docs/videos/Kittens_Talking_480p.mp4"><img src="docs/videos/Kittens_Talking.gif" width="260" alt="Line formation"></a><br>Line formation</td><td align="center"><a href="docs/videos/Kittens_Talking_480p.mp4"><img src="docs/videos/Kittens_Talking.gif" width="260" alt="Line wave"></a><br>Line wave</td><td align="center"><a href="docs/videos/Kittens_Talking_480p.mp4"><img src="docs/videos/Kittens_Talking.gif" width="260" alt="Circle formation"></a><br>Circle formation</td></tr>
<tr><td align="center"><a href="docs/videos/Kittens_Talking_480p.mp4"><img src="docs/videos/Kittens_Talking.gif" width="260" alt="Circle wave"></a><br>Circle wave</td><td align="center"><a href="docs/videos/Kittens_Talking_480p.mp4"><img src="docs/videos/Kittens_Talking.gif" width="260" alt="Collision test"></a><br>Collision test</td><td align="center"><a href="docs/videos/Kittens_Talking_480p.mp4"><img src="docs/videos/Kittens_Talking.gif" width="260" alt="Geofence"></a><br>Geofence</td></tr>
</table>

## Table of Contents

1. [Requirements](#1-requirements)
2. [Setup and Configs](#2-setup-and-configs)
3. [Quick Start](#3-quick-start)
4. [Run Simulations](#4-run-simulations)
5. [Real Drone Setup and Usage](#5-real-drone-setup-and-usage)
6. [Results](#6-results)
7. [Acknowledgements and Licences](#7-acknowledgements-and-licences)

## 1. Requirements

Requirements : Linux with a desktop (tested on Ubuntu 24.04), Docker usable without `sudo`, and an internet connection. Commands run from the repository root.

| Mission | Implementation | Folder |
|---|---|---|
| Formation and trajectories | Hungarian and Murty slot assignment, minimum-jerk paths, line and circle waves | `swarm/` |
| Collision and pre-flight checks | planned-path checks, collision braking, staggered take-off, camera-view geofence | `safety/` |
| External positioning | marker ID = drone number, camera-to-room calibration, stale data rejected after 0.3 s | `localization/` |
| Drift correction | closed-loop position control on the camera or mocap estimate | `control/` |
| Monitoring and logs | terminal and web consoles, flight CSVs, recorded runs and plots | `monitoring/`, `logs/` |
| Simulation | Gazebo with camera, detector and firmware in the loop, 1 to 10 drones | `sim/` |
| Configuration and deployment | drone IDs, addresses and parameters in YAML; Dockerfile lists the dependencies | `config/`, `Dockerfile` |



## 2. Setup and Configs

```bash
sudo apt-get install tmux v4l-utils
make docker && make build        # image (ROS 2 Foxy, Gazebo 11), then workspace and firmware
make test                        # unit tests
make docker_app                  # standalone image with the application built in
```

Settings are in `config/`; drone IDs and addresses are in `config/drones.yaml`. Edits apply on restart, and new files
need `make build`. Commands are typed in `swarm_commands.sh` or published on `/swarm/command`.

<p align="center">
  <img src="docs/images/graph.png" width="900" alt="Data flow: Arducam, ArUco detector, Kalman filter, /droneK/odom, swarm controller, stick commands, magisros, Pluto 1.2 drone">
</p>

Mocap can replace the camera, detector and filter. In Gazebo, the firmware built for PC replaces the drone.

| Command | Action |
|---|---|
| `ARM`, `TAKEOFF [height]` | arms all drones; takes off to 0.60 to 1.25 m (default 1.0) |
| `FORMATION <n> circle [radius]`, `FORMATION <n> line [gap] [angle]` | moves n drones into formation |
| `WAVE [k [v]]` | wave on the current formation; `k` changes its shape, `v` its speed |
| `STOP`, `LAND` | ends a formation or wave; lands all drones |
| `KILL [id]` | emergency stop: cuts the motors, so flying drones fall |
| `GOTO <drone> <x> <y> <z>`, `STATUS` | moves one drone; prints drone states |

## 3. Quick Start

After the setup of section 2, start a four-drone simulation:

```bash
sudo sysctl -w net.core.rmem_max=4194304 net.core.wmem_max=4194304   # buffers for the simulated camera
./docker/scripts/swarm_up.sh gazebo_camera 1,2,3,4   # terminal 1: wait for the green READY bar
./docker/scripts/swarm_controller.sh                 # terminal 2: controller and live status
./docker/scripts/swarm_commands.sh                   # terminal 3: one pane per command
./docker/scripts/swarm_up.sh stop                    # when finished
```

## 4. Run Simulations

Start the simulation as in section 3. Each command is sent after the previous one has finished.

| Task | Command sequence | Motion |
|---|---|---|
| 1. Line with wave | `ARM`, `TAKEOFF`, `FORMATION 4 line`, `WAVE`, `LAND` | 0.15 m, 4 s sine travelling along the line, 3 cycles |
| 2. Circle with oscillation | `ARM`, `TAKEOFF`, `FORMATION 4 circle`, `WAVE`, `LAND` | 2 turns of 12 s each, with 0.15 m up and down |

Spacing is 0.50 m at 1.0 m height. `./docker/scripts/analyze.sh gazebo_camera` plots set point against actual position and
drone separation. Web console: `monitoring/web/run.sh build` once, then `monitoring/web/run.sh` (http://localhost:8000).

## 5. Real Drone Setup and Usage

Prepare once:
* Join each drone to the router: connect to its Wi-Fi, `telnet 192.168.4.1 23`, send `+++AT MODE 3` and
  `+++AT STA <ssid> <password>`, power-cycle it, and enter its `ip` and `mac` in `config/drones.yaml`.
* Put the 6 cm marker flat on the drone, top edge toward the nose. Boards are in `localization/calibration/boards/`.
* Calibration needs Python 3 with OpenCV, NumPy, SciPy and PyYAML; building firmware needs `gcc-arm-none-eabi`.

```bash
make fw && make flash                      # firmware
sudo ufw allow 5600/udp                    # camera packets
sudo nmcli con add type ethernet ifname enp2s0 con-name pole ipv4.method manual \
  ipv4.addresses 192.168.10.1/24 ipv4.never-default yes ipv6.method ignore     # port to the Jetson camera
sudo nmcli con up pole
echo 'net.core.rmem_max=26214400' | sudo tee /etc/sysctl.d/90-pole-camera.conf && sudo sysctl --system
make calibrate && make calibration_ext     # camera lens, then camera pose (first board placement = room origin)
```

Before each session, then fly either task with the sequences of section 4:

```bash
make cam_check                             # camera sees the markers
make drones_check                          # drones reachable
make drones_live IDS=1,2,3,4               # propellers off: connected and allowed to arm
./docker/scripts/swarm_up.sh real_camera 1,2,3,4     # terminal 1
./docker/scripts/swarm_controller.sh                 # terminal 2
./docker/scripts/swarm_commands.sh                   # terminal 3
```

Start drones level with the nose along +x and keep the `KILL` pane open. For mocap use `real_mocap`: copy
`localization/magis_mocap_udp/lab_pc/` into the lab PC's `mocap_qualisys` package, open UDP port 5555 and run there
`roslaunch mocap_qualisys rishabh_inter_iit.launch server_address:=<QTM IP> udp_port:=-1 target_ip:=<this PC> drones:=1,2,3,4`.

## 6. Results

| Setting | Test | Result |
|---|---|---|
| Software | `make build`, `make test` | 19 packages built; 87 pytest tests and 133 gtests passed |
| Simulation | filter against Gazebo truth, four drones | 3.6 mm RMS position error |
| Real drone, mocap | one drone, 60 s hover | 0.03 m RMS error per axis |
| Real drone, mocap | one drone, up-down wave  | 0.02 m RMS height error |

The real flights were made with an earlier version of the code.

### Known issues

* No four-drone run of either task on real drones is recorded in these results.
* In take-off tests (26 and 27 November), motor start rolled one drone by up to 26°; the cause is unknown.
* With mocap there is no camera view, so no boundary applies unless `swarm.arena_enabled` is true.
* End-to-end task tests (`sim/tests/`) are not written.

## 7. Acknowledgements and Licences

Built on MagisV2 firmware and the Pluto ROS package (Drona Aviation), ROS 2, Gazebo, OpenCV and Eigen. We use the
Hungarian method (Kuhn, 1955), Murty's assignment ranking (1968), DSATUR graph colouring (Brélaz, 1979), minimum-jerk
trajectories (Flash and Hogan, 1985) and a Kalman filter in the style of PX4 ekf2.

`sim/MagisV2` carries its own `LICENSE`; other packages declare GPL-3.0-or-later or Apache-2.0 in `package.xml`.

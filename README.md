# Drona Aviation Problem Statement Solution by Team ABC

This is Team ABC's solution to the Drona Aviation Synchronized Multi-Drone Swarm Execution Problem Statement. It flies four Pluto drones with MagisV2 firmware in a 3 x 3 x 3 m room in two tasks, a line formation with a travelling wave and a circle formation with vertical oscillation. One roof camera and ArUco markers give the positions. The system is scalable upto ten drones.

| [Take-off](docs/videos/Kittens_Talking_480p.mp4) | [Line formation](docs/videos/Kittens_Talking_480p.mp4) | [Line wave](docs/videos/Kittens_Talking_480p.mp4) | [Landing](docs/videos/Kittens_Talking_480p.mp4) |
|:---:|:---:|:---:|:---:|
| [Circle formation](docs/videos/Kittens_Talking_480p.mp4) | [Circle wave](docs/videos/Kittens_Talking_480p.mp4) | [Collision test](docs/videos/Kittens_Talking_480p.mp4) | [Geofence](docs/videos/Kittens_Talking_480p.mp4) |

```
roof camera ─► ArUco detector ─► Kalman filter (+ drone IMU) ─┬─► /droneK/odom ─► swarm controller (50 Hz)
mocap (alternative) ──────────────────────────────────────────┘                          │ stick commands
        MagisV2 (real drone over Wi-Fi, or the same firmware built for PC in Gazebo) ◄─ magisros (MSP)
```

| Requirement | Implementation | Folder |
|---|---|---|
| Formation and trajectories | Hungarian and Murty slot assignment, minimum-jerk paths, line and circle waves | `swarm/` |
| Collision and pre-flight checks | planned-path checks, collision braking, staggered take-off, camera-view geofence | `safety/` |
| External positioning | marker ID = drone number, camera-to-room calibration, stale data rejected after 0.3 s | `localization/` |
| Drift correction | closed-loop position control on the camera or mocap estimate | `control/` |
| Monitoring and logs | terminal and web consoles, flight CSVs, recorded runs and plots | `monitoring/`, `logs/` |
| Simulation | Gazebo with camera, detector and firmware in the loop, 1 to 10 drones | `sim/` |
| Configuration and deployment | drone IDs, addresses and parameters in YAML; Dockerfile lists the dependencies | `config/`, `Dockerfile` |

## Table of Contents

* [Quick Start](#1-quick-start)
* [Algorithms and Papers](#2-algorithms-and-papers)
* [Setup and Config](#3-setup-and-config)
* [Run Simulations](#4-run-simulations)
* [Use on Real Drones](#5-use-on-real-drones)
* [Results](#6-results)
* [Known issues](#known-issues)

## 1. Quick Start

Needs Linux with a desktop (tested on Ubuntu 24.04), Docker usable without `sudo`, and an internet connection. Commands
run from the repository root.

```bash
sudo apt-get install tmux v4l-utils
make docker && make build        # image (ROS 2 Foxy, Gazebo 11), then workspace and firmware
make test                        # unit tests
make docker_app                  # standalone image with the application built in
```

## 2. Algorithms and Papers

* __Assignment__: Hungarian method (Kuhn, 1955), then Murty's ranking (1968) when a plan has no safe paths.
* __Trajectories__: minimum jerk (Flash and Hogan, 1985), flown in groups so that paths do not conflict.
* __Take-off__: graph colouring into groups, DSATUR (Brélaz, 1979) above 16 drones; position and heading lock.
* __Estimation__: one extended Kalman filter per drone on marker corners and IMU, in the style of PX4 ekf2.
* __Safety__: brake that stops approaching drones short of contact, push-back at the view edge, ceiling, fault landing.

## 3. Setup and Config

Settings are in `config/`; drone IDs and addresses are in `config/drones.yaml`. Edits apply on restart, and new files
need `make build`. Commands are typed in `swarm_commands.sh` or published on `/swarm/command`.

| Command | Action |
|---|---|
| `ARM`, `TAKEOFF [height]` | arms all drones; takes off to 0.60 to 1.25 m (default 1.0) |
| `FORMATION <n> circle [radius]`, `FORMATION <n> line [gap] [angle]` | moves n drones into formation |
| `WAVE [k [v]]` | wave on the current formation; `k` changes its shape, `v` its speed |
| `STOP`, `LAND` | ends a formation or wave; lands all drones |
| `KILL [id]` | emergency stop: cuts the motors, so flying drones fall |
| `GOTO <drone> <x> <y> <z>`, `STATUS` | moves one drone; prints drone states |

## 4. Run Simulations

```bash
sudo sysctl -w net.core.rmem_max=4194304 net.core.wmem_max=4194304   # buffers for the simulated camera
./docker/scripts/swarm_up.sh gazebo_camera 1,2,3,4   # terminal 1: wait for the green READY bar
./docker/scripts/swarm_controller.sh                 # terminal 2: controller and live status
./docker/scripts/swarm_commands.sh                   # terminal 3: one pane per command
./docker/scripts/swarm_up.sh stop                    # when finished
```

Each command is sent after the previous one has finished.

| Task | Command sequence | Motion |
|---|---|---|
| 1. Line with wave | `ARM`, `TAKEOFF`, `FORMATION 4 line`, `WAVE`, `LAND` | 0.15 m, 4 s sine travelling along the line, 3 cycles |
| 2. Circle with oscillation | `ARM`, `TAKEOFF`, `FORMATION 4 circle`, `WAVE`, `LAND` | 2 turns of 12 s each, with 0.15 m up and down |

Spacing is 0.50 m at 1.0 m height. `./docker/scripts/analyze.sh gazebo_camera` plots set point against actual position and
drone separation. Web console: `monitoring/web/run.sh build` once, then `monitoring/web/run.sh` (http://localhost:8000).

## 5. Use on Real Drones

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
| Software | `make build`, `make test` (4 December 2026) | 19 packages built; 87 pytest tests and 133 gtests passed |
| Simulation | filter against Gazebo truth, four drones (23 November) | 3.6 mm RMS position error |
| Real drone, mocap | one drone, 60 s hover (30 November) | 0.03 m RMS error per axis |
| Real drone, mocap | one drone, up-down wave (30 November) | 0.02 m RMS height error |

The real flights were made with an earlier version of the code.

## Known issues

* No four-drone run of either task on real drones is recorded in these results.
* In take-off tests (26 and 27 November), motor start rolled one drone by up to 26°; the cause is unknown.
* With mocap there is no camera view, so no boundary applies unless `swarm.arena_enabled` is true.
* End-to-end task tests (`sim/tests/`) are not written.

## Acknowledgements and Licence

Built on MagisV2 firmware and the Pluto ROS package (Drona Aviation), ROS 2, Gazebo, OpenCV and Eigen. `sim/MagisV2`
carries its own `LICENSE`; other packages declare GPL-3.0-or-later or Apache-2.0 in `package.xml`.

# MagisV2 SITL + Gazebo + ROS 2 Plan

Software-in-the-loop (SITL) build of MagisV2 that runs on a Linux host and flies
simulated Pluto drones in **Gazebo Classic 11**, controlled from **ROS 2 Foxy**,
including multi-drone swarms. See also
[`../Gazebo-Simulation.md`](../Gazebo-Simulation.md) for the sensor/actuator analysis.

## Decisions

| Topic | Decision |
|---|---|
| ROS / simulator | ROS 2 Foxy + Gazebo Classic 11 (Ubuntu 20.04). |
| Host environment | The dev machine is Ubuntu 24.04, so Foxy runs in an Ubuntu 20.04 container (Docker image, usable through distrobox for GUI/dev). |
| Repositories | New `magis_gazebo` repo; MagisV2 is a git submodule. MagisV2 only contains the `TARGET=SITL` layer and the shared sim packet header. |
| Firmware process | One `magis_sitl` process per drone (firmware state is global). |
| Firmware ⇄ ROS | MSP over TCP, the same protocol the Pluto app uses with the real drone, so the bridge also works against real hardware. |
| Firmware ⇄ Gazebo | UDP, lockstep (Gazebo waits for the motor reply each physics step). |
| Gazebo ⇄ ROS | `gazebo_ros_pkgs`: `/clock`, spawn, ground-truth odometry (`p3d`); not through the firmware. |

## Why the SITL is feasible

| Finding | Consequence |
|---|---|
| `main.cpp` is `init(); while(1) loop();` | A SITL `main()` calls `init()` then `loop()` per sim step. |
| `loop()` (`mw.cpp`) gates on `micros()` vs `masterConfig.looptime` (3500 µs) | If `micros()` returns *sim* time, firmware is lockstepped with Gazebo. |
| Sensor drivers are function-pointer structs (`gyro_t`, `acc_t`, `mag_t`, `baro_t`) | Fake drivers fed from Gazebo; IMU fusion, PID, mixer, alt-hold run unmodified. |
| Motor output funnels through `pwmWriteMotor()` (`flight/mixer.cpp`) | Captured with a link-time wrap. |
| Serial is a vtable (`serialPortVTable`) | UARTs become TCP sockets; default `Rx_ESP` is MSP over USART1. |
| Config is stored in MCU flash (`config/config.cpp`) | SITL stores it in `eeprom.bin`. |

## Architecture

```
              magis_swarm  (formations / trajectories)
                    │  /droneN/cmd_vel, takeoff/land/arm services
      ┌─────────────┼──────────────┐
  bridge(d1)    bridge(d2)     bridge(d3)     rclpy: velocity PID → MSP RC + commands,
      │ MSP/TCP :5761  :5771  :5781            MSP telemetry → /droneN/status
  magis_sitl    magis_sitl     magis_sitl     one process per drone, own eeprom
      │ UDP lockstep :9002  :9012  :9022
  ┌───┴────────────── Gazebo Classic 11 (one world) ──────────────┐
  │ drone1 / drone2 / drone3: MagisSitlPlugin (ModelPlugin)        │
  │   IMU + magnetometer sensors, baro from altitude, rotor model  │
  └──────────────┬─────────────────────────────────────────────────┘
                 └─ gazebo_ros: /clock, /droneN/odom (ground truth p3d)
```

### What `/cmd_vel` means

The firmware does not accept velocity setpoints. Over MSP it accepts RC sticks
(`MSP_SET_RAW_RC`: tilt angle, yaw rate, throttle = climb rate in alt-hold) and
commands (`MSP_SET_COMMAND`: `TAKE_OFF`, `LAND`, flips; `command/command.cpp`).
The bridge therefore closes the velocity loop:

```
/droneN/cmd_vel + /droneN/odom  →  velocity PID (bridge)  →  roll/pitch/yaw/throttle sticks  →  MSP
```

In simulation odometry is Gazebo ground truth. On a real drone a position source
is needed. Later option: feed position to the firmware's own position controller
as fake UWB on UART2 (`localisationType == UWB`, `flight/posControl.cpp`).

### Port allocation (drone index i = 0..N-1)

| Link | Port |
|---|---|
| UART1 / MSP (bridge) | TCP `5761 + 10·i` (`magis_sitl --port 5760+10·i`) |
| UART2 | TCP `5762 + 10·i` |
| Sim link (plugin ⇄ SITL) | UDP `9002 + 10·i` |

Per-drone state: `~/.ros/magis/<name>/eeprom.bin`.

### Lockstep

The physics step is 1 ms. Each `WorldUpdateBegin`, every drone's plugin sends one
sensor packet and blocks (with a timeout) for the motor reply. SITL sets its
virtual clock from the packet, runs `loop()`, and replies with the four motor values.
This is deterministic and independent of host load. Each extra drone adds one
round trip per step, so large swarms (more than about 10) run slower than real time.

## Repository layout

### MagisV2 (this repo): SITL target

```
Makefile                               # TARGET=SITL branch
src/main/drivers/sitl/
  sitl.h               # shared SITL state (clock, sensors, motors, serial, flash)
  sitl_system.cpp      # MCU memory map emulation, virtual clock, system.c replacement
  sitl_sensors.cpp     # ICM20948 / AK09916 / ICP-10111 / INA219 replacements
  sitl_buses.cpp       # I2C / SPI / M25P16 with no devices
  sitl_serial.cpp      # UARTs as TCP servers
  sitl_flash.cpp       # internal flash backed by a file
  sitl_motors.cpp      # pwmWriteMotor capture (--wrap)
src/main/sitl/
  sitl_main.cpp        # entry point, options, status line
  sitl_config.cpp/.h   # ideal mag calibration seed
sim/common/magis_sim_proto.h           # (Phase 2) packet definitions shared with the plugin
sim/tools/msp_rc.py                    # MSP RC test tool
```

### magis_gazebo (new repo, colcon workspace `src/`)

```
magis_gazebo/                      # clone into ~/magis_ws/src/
├── README.md
├── docker/  Dockerfile (ros:foxy + gazebo11 + gazebo_ros_pkgs)  run.sh
├── firmware/MagisV2/              # git submodule (COLCON_IGNORE)
├── magis_sim/                     # ament_cmake: Gazebo side
│   ├── CMakeLists.txt             #   also builds `make TARGET=SITL`, installs magis_sitl
│   ├── include/magis_sim/  magis_sitl_plugin.hpp  sim_link.hpp  sensor_sampler.hpp
│   │                       motor_model.hpp  frame_converter.hpp
│   ├── src/                magis_sitl_plugin.cpp  sim_link.cpp  sensor_sampler.cpp  motor_model.cpp
│   ├── urdf/ or models/magis_x2/  magis_x2.sdf.xacro  model.config  meshes/ (optional)
│   ├── worlds/  empty.world  arena.world      # 1 ms step, gazebo_ros_init for /clock
│   └── env-hooks/  (GAZEBO_MODEL_PATH / GAZEBO_PLUGIN_PATH)
├── magis_msgs/                    # FlightStatus.msg, RcChannels.msg, Command.srv
├── magis_ros_bridge/              # ament_python (Python 3.8)
│   └── magis_ros_bridge/  bridge_node.py  msp.py  velocity_controller.py
├── magis_swarm/                   # ament_python
│   └── magis_swarm/  swarm_controller.py  trajectory_manager.py  formations.py
├── magis_bringup/
│   ├── launch/  single_drone.launch.py  swarm.launch.py
│   └── config/  swarm.yaml  airframe_x2.yaml  environment.yaml
├── scripts/  start_sitl.sh
└── tests/    hover_test.py        # headless: arm, take off, hold ±10 cm for 10 s
```

Plugin components (Gazebo Classic API):

| File | Role |
|---|---|
| `magis_sitl_plugin` | `gazebo::ModelPlugin`; reads SDF params (UDP port, namespace), hooks `WorldUpdateBegin`. |
| `sim_link` | UDP socket, packet encode/decode, lockstep wait with timeout. |
| `sensor_sampler` | IMU and magnetometer from Gazebo sensors (noise models), barometer from altitude (ISA), battery model. |
| `frame_converter` | The only place with axis/sign conversion: Gazebo FLU/ENU → firmware sensor axes. |
| `motor_model` | Gazebo Classic has no multicopter motor model in core: per rotor, command → rotor speed (first-order spin-up), thrust `k_f·ω²`, drag torque `k_m·ω²`, applied to the rotor links. |

Parameters (mass, inertia, motor constants, sensor noise) live in
`airframe_x2.yaml` and are rendered into the SDF by xacro at spawn time, together
with per-drone values (namespace, ports).

## Running SITL (Phase 1, done)

```bash
make TARGET=SITL                      # -> Build/SITL/magis_sitl
./Build/SITL/magis_sitl               # options: --eeprom FILE  --port BASE  --status SEC
sim/tools/msp_rc.py --arm --throttle 1400 --duration 5   # in another terminal
```

- UART1 (ESP/MSP port) is `tcp://127.0.0.1:5761`. In `Rx_ESP` mode ARM is **AUX4**
  (1300–2100), not AUX1; the README AUX table applies to PPM/ELRS.
- Boot takes about 4 s of real time (the firmware's own baro calibration delays).
  Arming is allowed once acc/gyro calibration finishes (`calibrated=1` in the status line).
- First boot seeds an ideal magnetometer calibration (required by `MAG_ENFORCE`)
  and saves it to the eeprom file.
- A TCP port already in use is fatal; run extra instances with `--port`.
- `kill -QUIT <pid>` prints a backtrace; resolve offsets with `addr2line -fCe Build/SITL/magis_sitl`.

### How the port works

- Real STM32 StdPeriph/CMSIS headers and library are compiled for the host.
  The MCU address ranges (flash, SRAM, peripherals, Cortex-M PPB) are mapped as
  plain memory at startup (`sitl_system.cpp`), so register writes from unchanged
  code are harmless.
- Drivers that talk to chips or block on hardware are replaced under the same
  function names.
- Link-time `--wrap` captures motor output (`pwmWriteMotor`) and emulates ADC
  ready/calibration flags without touching firmware sources.
- Firmware source changes: `main()` guarded by `#ifndef SITL` (`main.cpp`) and
  `ATOMIC_BLOCK` made a plain block under `SITL` (`common/atomic.h`). The ARM build is unaffected.

## Phases

### Phase 1 — SITL builds and boots standalone ✅
**Exit (met):** `magis_sitl` boots, MSP reachable over TCP, arms/disarms via MSP,
motors follow throttle, config persists. ARM build unchanged.

### Phase 2 — Link protocol + lockstep (MagisV2)
- Versioned packets in `sim/common/magis_sim_proto.h`.
- `magis_sitl --sim udp:9002`: lockstep clock, sensor packets → `sitlSensors`,
  motor packet reply. Without `--sim` it keeps today's real-time standalone mode.
- Test without Gazebo: a small Python "fake physics" script (rigid body + thrust)
  to check the loop end to end.

### Phase 3 — Gazebo Classic model + plugin (magis_gazebo)
- Docker/distrobox Foxy environment; `colcon build` builds plugin and firmware.
- `magis_x2.sdf.xacro`: ~60 g body (measure), inertia, rotors in mixer order
  (0=RR, 1=FR, 2=RL, 3=FL), IMU/mag sensors with noise.
- Frame validation: nose-up / roll-right / yaw-right static tests; mag sent raw
  so the firmware's `CW180_DEG_FLIP` is applied exactly once.

**Exit:** single drone takes off from `msp_rc.py`, hovers in ANGLE mode, holds altitude on baro.

### Phase 4 — ROS 2 bridge
- `magis_msgs`, `bridge_node.py` (MSP client: RC stream at 50 Hz, telemetry
  `MSP_ATTITUDE`/`MSP_ALTITUDE`/`MSP_ANALOG`/`MSP_STATUS`, takeoff/land via `MSP_SET_COMMAND`).
- `velocity_controller.py`: `cmd_vel` + odom → sticks.
- `single_drone.launch.py`, `use_sim_time`.

### Phase 5 — Swarm
- `swarm.yaml` → launch N SITL processes, spawn N models, N bridges (namespaces, port offsets).
- `magis_swarm`: formation and trajectory controller publishing per-drone `cmd_vel`.
- `tests/hover_test.py` and a multi-drone smoke test, headless.

### Later
- ToF lasers (ray sensors, m→cm), optical flow, `PlutoPilot.cpp` Developer Mode
  scenarios, fake-UWB position input to the firmware's own position controller.

## Risks
- Hidden hardware busy-waits in code compiled into SITL (one found so far: ADC ready flag).
- Axis/sign errors: keep conversions in `frame_converter`, test attitude first.
- Brushed motor nonlinearity and battery sag: the thrust curve needs real data.
- Foxy is end-of-life (no security or bug fixes, Ubuntu 20.04 only); keep the
  ROS nodes free of Foxy-specific APIs so a later move to a supported distro is cheap.
- Lockstep scaling with swarm size (one round trip per drone per physics step).

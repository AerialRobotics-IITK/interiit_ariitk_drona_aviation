# MagisV2 SITL + Gazebo + ROS 2 Plan

Software-in-the-loop (SITL) build of MagisV2 that runs on a Linux host and flies
simulated Pluto drones in **Gazebo Classic 11**, controlled from **ROS 2 Foxy** (*update: the workspace now runs on ROS 2 **Humble**, Ubuntu 22.04, one Docker image with Isaac ROS 3.2 for the overhead-camera odometry; the plan below is kept as it was written*),
including multi-drone swarms. The structure follows the ArduPilot ecosystem
(SITL + `ardupilot_gazebo` + MAVROS). See also
[`../Gazebo-Simulation.md`](../Gazebo-Simulation.md) for the sensor/actuator analysis.

## Decisions

| Topic | Decision |
|---|---|
| Model | ArduPilot ecosystem structure: firmware SITL, ROS-free Gazebo plugin repo, MAVROS-like ROS bridge, bringup repo. |
| ROS / simulator | ROS 2 Foxy + Gazebo Classic 11 (Ubuntu 20.04). |
| Host environment | The dev machine is Ubuntu 24.04, so Foxy runs in an Ubuntu 20.04 container (Docker image, usable through distrobox for GUI/dev). |
| Firmware process | One `magis_sitl` process per drone (firmware state is global), started by `tools/sim_magis.py -I <instance>`. |
| Firmware ⇄ simulator | **ArduPilot JSON SITL protocol** over UDP, lockstep. |
| Firmware ⇄ ROS | **magisros** (MAVROS-like) over MSP, `fcu_url` selects real drone or SITL. Grown from [`pluto_ros2_package`](https://github.com/rubikscube05/pluto_ros2_package), keeping its `PlutoMsg` interface. |
| Gazebo ⇄ ROS | `gazebo_ros_pkgs`: `/clock`, spawn, ground-truth odometry (`p3d`); not through the firmware. |

## Ecosystem mapping

| ArduPilot | Magis | Role |
|---|---|---|
| `ardupilot` SITL + `sim_vehicle.py -I N` | **MagisV2** `TARGET=SITL` + `tools/sim_magis.py -I N` | Firmware on the host; instance N offsets ports and keeps its own eeprom. |
| JSON SITL interface (`libraries/SITL/examples/JSON`) | same protocol | Simulator-agnostic physics link. |
| `ardupilot_gazebo` (`ArduPilotPlugin`, `iris_with_ardupilot`) | **magis_gazebo** (`MagisPlugin`, `magis_x2`) | Gazebo Classic plugin, models, worlds. Plain CMake, no ROS. |
| MAVROS (`fcu_url`, plugins, `/mavros/...`) | **magisros** (`fcu_url`, plugins, `/magisros/...`) | ROS 2 ⇄ MSP. Works unchanged against a real Pluto. |
| `ardupilot_gz` + `ros2.repos` | **magis_bringup** + `magis.repos` | Launch files and workspace definition. |

## Architecture

```
   magis_swarm / user nodes / keyboard teleop (plutoserver)
        │  /droneN/magisros/setpoint_velocity/cmd_vel, rc/override, cmd/arming, cmd/takeoff ...
        │  /droneN/drone_command (PlutoMsg, compatibility)
 magisros(d1)   magisros(d2)   magisros(d3)       fcu_url: tcp://127.0.0.1:5761+10·i
        │ MSP/TCP                                  (real drone: tcp://192.168.4.1:23)
 magis_sitl -I0  magis_sitl -I1  magis_sitl -I2   one process per drone, own eeprom
        │ ArduPilot JSON / UDP :9002  :9012  :9022 (lockstep)
  ┌─────┴────────────── Gazebo Classic 11 (one world) ──────────────┐
  │ drone1/2/3: magis_x2 model + MagisPlugin (ModelPlugin)           │
  │   rotor joints/links + motor model, IMU sensor, pose/velocity    │
  └──────────────┬───────────────────────────────────────────────────┘
                 └─ gazebo_ros: /clock, /droneN/odom (ground truth p3d)
```

### Simulator link: ArduPilot JSON protocol

SITL → simulator, binary little-endian, once per physics step:

```
uint16 magic = 18458        // 16-channel packet
uint16 frame_rate           // requested physics rate, Hz
uint32 frame_count          // increments by 1 per step; lets the simulator detect restarts
uint16 pwm[16]              // 1000..2000; channels 0..3 = mixer motors 0..3
```

Simulator → SITL, one JSON object per step (newline-delimited):

```json
{"timestamp": 12.345,
 "imu": {"gyro": [p, q, r], "accel_body": [ax, ay, az]},
 "position": [n, e, d], "velocity": [vn, ve, vd],
 "quaternion": [w, x, y, z]}
```

- Frames are ArduPilot's: body FRD, world NED, SI units. `accel_body` is
  specific force (at rest: `[0, 0, -9.81]`).
- SITL converts to the firmware's board frame, which is **FLU** (derived from
  `flight/imu.cpp`: `rotateV` is `v' = v − ω×v` for a right-handed frame,
  positive roll = right side down, positive pitch = nose down, heading = `atan2(Y_left, X)`;
  yaw stick sign is handled by `yaw_control_direction`). FRD → FLU is `(x, −y, −z)`.
- SITL synthesizes the rest, as ArduPilot does: barometer from altitude (ISA),
  magnetometer from attitude and an Earth field, then writes raw chip values
  (mag through the inverse of `CW180_DEG_FLIP`: `(x, −y, −z)`).
- Lockstep: SITL sends motors for frame *k*; the simulator steps once and replies
  with the state at the new time. SITL sets its virtual clock to `timestamp`,
  runs `loop()`, and sends frame *k+1*. Gazebo never runs ahead of the firmware.
- Later extensions use ArduPilot's optional fields: `rng_1..rng_6` (ToF lasers).
- Any ArduPilot-JSON physics backend can drive `magis_sitl`: the Gazebo plugin,
  the Python test model (`tools/json_physics.py`), or the modern
  `ardupilot_gazebo` for gz-sim.

### magisros (MAVROS-like)

Node `magisros_node`, one per drone, namespace `/droneN/magisros` (default `/magisros`).

| Parameter | Example |
|---|---|
| `fcu_url` | `tcp://127.0.0.1:5761` (SITL), `tcp://192.168.4.1:23` (Pluto WiFi), `serial:///dev/ttyUSB0:115200` |
| `plugin_allowlist` | `[sys_status, imu, battery, rc_io, command, setpoint_velocity, pluto_compat]` |
| `local_position_source` | `odom` topic used by `setpoint_velocity` (Gazebo ground truth in sim; mocap/UWB on hardware) |

| Plugin | Topics / services | MSP |
|---|---|---|
| `sys_status` | `~/state` (connected, armed, mode, calibration/failsafe flags) | `MSP_STATUS`, `MSP_FC_VERSION` |
| `imu` | `~/imu/data` (`sensor_msgs/Imu`), `~/imu/mag` (`MagneticField`) | `MSP_ATTITUDE`, `MSP_RAW_IMU` |
| `altitude` | `~/altitude` (altitude, vario) | `MSP_ALTITUDE` |
| `battery` | `~/battery` (`sensor_msgs/BatteryState`) | `MSP_ANALOG` |
| `rc_io` | `~/rc/in`, `~/rc/override` | `MSP_RC`, `MSP_SET_RAW_RC` (50 Hz stream, neutral on stale override) |
| `command` | `~/cmd/arming`, `~/cmd/takeoff`, `~/cmd/land`, `~/set_mode` (ANGLE/ACRO/ALTHOLD/DEV) | AUX channels, `MSP_SET_COMMAND` |
| `setpoint_velocity` | `~/setpoint_velocity/cmd_vel` (`TwistStamped`) | velocity PID → sticks (the firmware has no velocity setpoint) |
| `pluto_compat` | `drone_command` (`PlutoMsg`), `drone_ap_command`, `pluto_service` | existing `pluto_ros2_package` interface |

Notes:
- One TCP connection per drone; magisros multiplexes the RC stream and telemetry polling.
- `pluto_ros2_package` lists `MSP_SET_POS` (216), but this firmware does not
  implement it; position input to the firmware (e.g. vision/UWB) is future work.

### Port allocation (instance i)

| Link | Port |
|---|---|
| UART1 / MSP (`magisros`) | TCP `5761 + 10·i` |
| UART2 | TCP `5762 + 10·i` |
| JSON physics link | UDP `9002 + 10·i` (simulator listens) |

Per-instance state: `<run dir>/I<i>/eeprom.bin` (`sim_magis.py` default: `~/.magis/sitl`).

## Repositories

| Repo | Contents | ROS? |
|---|---|---|
| **MagisV2** | firmware, `TARGET=SITL`, `tools/sim_magis.py`, `tools/json_physics.py`, `tools/msp_rc.py` | no |
| **magis_gazebo** | `MagisPlugin`, `magis_x2` model, worlds | no (plain CMake; also colcon-buildable) |
| **magisros** | `magisros`, `magisros_msgs`, `magisros_extras` (teleop) | yes (Foxy, Python 3.8) |
| **magis_bringup** | launch files, swarm config, `magis.repos`, Docker | yes |

```
MagisV2/
  Makefile                       # TARGET=SITL
  src/main/drivers/sitl/         # SITL HAL (see "How the port works")
  src/main/sitl/                 # sitl_main, sitl_config, sitl_json (Phase 2)
  tools/sim_magis.py             # -I N, --sim json, runs magis_sitl (like sim_vehicle.py)
  tools/json_physics.py          # minimal Python physics backend for tests
  tools/msp_rc.py

magis_gazebo/
  CMakeLists.txt
  include/MagisPlugin.hh  src/MagisPlugin.cc  src/MotorModel.cc
  models/magis_x2/  model.config  model.sdf  meshes/
  worlds/  magis_runway.world  magis_arena.world     # 1 kHz, lockstep

magisros/
  magisros/           ament_python: magisros_node, msp/, plugins/
  magisros_msgs/      State, RCIn, OverrideRCIn, Altitude, CommandBool, CommandTOL, SetMode
  magisros_extras/    keyboard teleop (from plutoserver), examples

magis_bringup/
  magis.repos                     # vcs import: MagisV2, magis_gazebo, magisros, pluto_ros2_package
  docker/  Dockerfile (ros:foxy + gazebo11 + gazebo_ros_pkgs)
  launch/  sitl.launch.py  gazebo.launch.py  single_drone.launch.py  swarm.launch.py
  config/  swarm.yaml  airframe_x2.yaml
  magis_swarm/  swarm_controller.py  formations.py
  tests/   hover_test.py
```

`MagisPlugin` SDF follows `ArduPilotPlugin`, so it reads familiar to ArduPilot users:

```xml
<plugin name="magis_plugin" filename="libMagisPlugin.so">
  <fdm_addr>127.0.0.1</fdm_addr>
  <fdm_port_in>9002</fdm_port_in>
  <lock_step>1</lock_step>
  <modelXYZToAirplaneXForwardZDown>0 0 0 3.141593 0 0</modelXYZToAirplaneXForwardZDown>
  <gazeboXYZToNED>0 0 0 3.141593 0 1.5707963</gazeboXYZToNED>
  <imuName>imu_sensor</imuName>
  <control channel="0"> <jointName>rotor_rr_joint</jointName> <multiplier>...</multiplier> <offset>-1</offset> </control>
  ...
</plugin>
```

Gazebo Classic has no multicopter motor model in core, so `MotorModel` applies per
rotor: command → rotor speed (first-order spin-up), thrust `k_f·ω²`, drag torque `k_m·ω²`.

## Running SITL

```bash
tools/sim_magis.py                    # builds, starts SITL + built-in test physics (instance 0)
tools/sim_magis.py --physics gazebo   # SITL waits for Gazebo's MagisPlugin on udp 9002
tools/sim_magis.py -n 3               # instances 0..2 (MSP 5761/5771/5781)
tools/sitl_flight_test.py             # closed-loop test: arm, climb, alt hold; PASS/FAIL

# by hand
make TARGET=SITL                      # -> Build/SITL/magis_sitl
./Build/SITL/magis_sitl -I 0 --sim json   # options: --eeprom FILE  --port BASE  --status SEC
tools/msp_rc.py --arm --althold --throttle 1600 --duration 5
```

- UART1 (ESP/MSP port) is `tcp://127.0.0.1:5761`. In `Rx_ESP` mode ARM is **AUX4**
  (1300–2100), not AUX1; the README AUX table applies to PPM/ELRS.
  `pluto_ros2_package` arms the same way (AUX4 = 1500).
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
  function names (ICM20948, AK09916, ICP-10111, INA219, I2C, SPI, M25P16,
  UART→TCP, internal flash→file).
- Link-time `--wrap` captures motor output (`pwmWriteMotor`) and emulates ADC
  ready/calibration flags without touching firmware sources.
- Firmware source changes: `main()` guarded by `#ifndef SITL` (`main.cpp`) and
  `ATOMIC_BLOCK` made a plain block under `SITL` (`common/atomic.h`). The ARM build is unaffected.

## Phases

### Phase 1 — SITL builds and boots standalone ✅
**Exit (met):** `magis_sitl` boots, MSP reachable over TCP, arms/disarms via MSP,
motors follow throttle, config persists. ARM build unchanged.

### Phase 2 — JSON physics link + lockstep (MagisV2)
- `magis_sitl --sim json:127.0.0.1:9002`: lockstep clock, JSON state → sensors
  (FRD→FLU, baro/mag synthesis), servo packet out. Without `--sim`: today's standalone mode.
- `-I N` instance option (ports, eeprom), `tools/sim_magis.py` launcher.
- `tools/json_physics.py`: minimal quad rigid-body backend.
- **Exit:** with `json_physics.py`, static attitude tests match (`MSP_ATTITUDE` vs truth
  for nose-down / right-roll / yaw), and the drone takes off and hovers from `msp_rc.py`.

**Status: done.** Results:

| Test-stand truth (NED Euler) | Firmware `MSP_ATTITUDE` |
|---|---|
| level | roll 0.0, pitch 0.0, heading 0 |
| roll 20° right | roll +20.0 |
| pitch 15° nose-up | pitch −15.0 (firmware + = nose down) |
| yaw 90° | heading 92 (mag, filter settling) |
| roll 10, pitch −10, yaw 45 | 9.9, +10.1, 45 |

`tools/sitl_flight_test.py`: arm, climb to ~1.5 m, alt hold at 1.33 m ± 4 cm for 9 s,
firmware altitude estimate within 10 cm of truth, 0° tilt, no yaw drift. Lockstep
boot is instant (firmware `delay()` advances the virtual clock).

Findings about the firmware (not SITL issues):
- **Takeoff interlock:** after arming with throttle low, `applyMultirotorAltHold()`
  forces `rcCommand[THROTTLE] = 1000` until the stick goes above 1500 *in alt hold*.
  Switching into alt hold mid-air with the stick centred cuts the motors.
  Fly the Pluto way: alt hold on (AUX3 1500), arm, throttle > 1500 to climb, centre to hold.
- **Alt hold is velocity-mode:** stick offset from 1500 commands `(rc − 1500)/4` cm/s.
- **Near the ground (< ~0.3 m)** alt hold sinks back to the ground; at 1+ m it holds.

### Phase 3 — magis_gazebo ✅
- Docker image `magis-sim:foxy` (ROS 2 Foxy + Gazebo 11.11, gcc 9.4, Python 3.8),
  native engine, host networking, host UID, NVIDIA rendering.
- `MagisPlugin` (JSON server, lockstep, rotor forces at motor positions, IMU from
  rigid-body state), `magis_x2` xacro model, `magis_empty.world` (1 kHz).
- SITL for the container is built to `Build/foxy/` (`BUILD_DIR` override; container glibc differs).

### Phase 4 — magisros ✅ (simulation verified; real-drone run pending)
- MAVROS-like node: `fcu_url`, plugins `sys_status`, `imu`, `altitude`, `battery`,
  `rc_io`, `command`, `setpoint_velocity`, `pluto_compat` (existing `PlutoMsg` teleop).
- Guided takeoff (arm, velocity-mode climb, hold) and firmware LAND.
- Still to do in `pluto_ros2_package` itself: `readSock` returning `-1` crashes
  `struct.pack`; the read thread spins; `exit(0)` on connect failure (magisros replaces plutonode).

### Phase 5 — magis_bringup + swarm ✅
- `make sim N` (workspace Makefile): Gazebo + N × (SITL + magisros) in `/drone1..N`,
  grid spawn, per-instance ports and eeprom. `make dev`, `make swarm-test N`.
- Results (RTX 3050 laptop, headless):

| Drones | Real-time factor | `swarm_takeoff.py` (1 m, 15 s hover, land) |
|---|---|---|
| 4 | 1.00 | 4/4 PASS, within ±0.16 m, all disarmed |
| 10 | 0.98 | 10/10 PASS, within ±0.15 m, all disarmed (re-verified after the Phase 6 fixes) |

Lockstep overlaps the drones: each plugin replies at the end of a physics step,
so all SITL processes compute in parallel before the next step's waits.

Findings about the firmware (real-drone relevant):
- **Hover must be near mid-throttle.** Alt hold starts from `initialThrottleHold = 1500`
  and resets its velocity integrator (`errorVelocityI = 0`) whenever the stick is
  centred. A vehicle hovering at ~1600 sank after every stick release; at ~1500 it
  holds ±5 cm. `magis_x2` therefore uses `thrust_max = 0.59` N per rotor.
- **LAND disarms, but a held ARM switch can re-arm.** After the firmware's LAND
  disarms, AUX4 still at ARM with throttle not low can re-arm through the
  "chuck to arm" path (`rc_controls.cpp`). magisros releases ARM when the FCU disarms on its own.
- Pending: `magis_swarm` formation controller on `setpoint_velocity`.

### Phase 6 — world-frame odometry, real-drone launch, fidelity fixes ✅
- `magis_mocap` (magisros): `/droneN/odom` (`world` → `droneN/base_link`, world-frame
  twist), `/droneN/pose`, TF, for every drone. Source `gazebo` in sim, `pose` (mocap
  PoseStamped, velocity by differencing) on hardware, so sim and real drones expose the
  same topics. `make real FCU=url1,url2,...` runs magisros per Pluto plus the mocap bridge.
- `mocap_arena.world` (origin at the centre, drones on a centred grid,
  `<run_dir>/swarm.yaml` with spawn positions), `model_preview.world` + `make preview`.
- `magis_x2` uses the Pluto 1.2 geometry (60 g, motors at ±46 mm, 160 mm guard span)
  with the `pluto_x` meshes.
- `make odom-check N ARGS=--fly`: frames, rate (100 Hz), TF, spawn positions, then one
  drone flies +X 0.9 m while the others must hold. 4 and 10 drones: PASS, 0 failed checks.

Simulation bugs found by the flight check (all fixed):
- **Yaw torque sign.** The mixer applies `-yaw_motor_direction * axisPID[YAW] * yaw`
  (`yaw_motor_direction = 1`), so the reaction-torque direction of each rotor is minus
  the mixer yaw column (REAR_R and FRONT_L props spin CW). Gazebo and `json_physics.py`
  used the column itself: positive yaw feedback, invisible while the sim was perfectly
  symmetric (yaw exactly 0.0), then a spin-up and crash after any disturbance.
- **Thrust frame.** `Link::AddForceAtRelativePosition` takes a world-frame force: thrust
  stayed vertical when the body tilted, so drones could never translate (hover tests
  could not see it). Now `AddLinkForce` (link frame).
- **Gyro full scale.** `icm20948GyroInit` sets `GYRO_CONFIG_1 = 0x1F` (bank 2):
  `GYRO_FS_SEL = 3`, ±2000 dps, 16.4 LSB/dps, while the driver keeps
  `gyro->scale = 1/131` (the ±250 dps value). On the real Pluto the PID and IMU code
  therefore see body rates 8× smaller than true, and the tuning is built around that.
  The SITL now emits 16.4 LSB/dps and keeps the driver's 1/131, like the hardware
  (before, it emitted 131 LSB/dps: 8× the real rate-loop gain and clipping at 250 dps).
  Worth a look on the firmware side: the comment says 16.4 but the code uses 1/131.
- Lockstep: the SITL now drains its socket and keeps the newest physics reply, so a
  reply that arrives after the 100 ms timeout cannot leave it a frame behind for good.
- `setpoint_velocity` stick gain: 14 µs per degree (measured angle-mode steady state),
  not 5.

### Later
- ToF lasers (`rng_1..rng_6`), optical flow, `PlutoPilot.cpp` Developer Mode
  scenarios, position input to the firmware's own position controller.

## Risks
- Hidden hardware busy-waits in code compiled into SITL (one found so far: ADC ready flag).
- Axis/sign errors: conversions live in one SITL file and are tested against truth.
- Brushed motor nonlinearity and battery sag: the thrust curve needs real data.
- Foxy is end-of-life (no security or bug fixes, Ubuntu 20.04 only); keep the
  ROS nodes free of Foxy-specific APIs so a later move to a supported distro is cheap.
- Lockstep scaling with swarm size: measured RTF 0.98 at 10 drones; beyond ~10, host CPU.

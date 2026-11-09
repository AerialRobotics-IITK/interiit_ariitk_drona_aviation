# Magis system design

How the pieces fit together: what runs where, how data flows from a ROS command to a
motor and back to a ROS topic, and how the SITL, the Gazebo plugin and the ROS bridge
are built. For the physics and sensor maths inside the plugin, see
[`magis_gazebo/docs/PHYSICS.md`](../../magis_gazebo/docs/PHYSICS.md).

---

## 1. Goals and the decisions they led to

| Goal | Decision |
|---|---|
| Test the **real flight firmware**, not a copy of its control laws | Build MagisV2 for the PC (**SITL**). The same source runs on the drone and in simulation. Only hardware drivers are swapped. |
| Code written in sim must **fly real drones unchanged** | One ROS bridge, **magisros**, speaks MSP to either a SITL or a real Pluto. One odometry bridge, **magis_mocap**, publishes the same `/droneK/odom` from Gazebo, from mocap, or from an overhead camera watching an AprilTag on each drone (**magis_apriltag**). |
| Reproducible results, no timing luck | **Lockstep**: the firmware only advances when the physics advances, 1 ms at a time. |
| Reuse a proven ecosystem layout | Copy ArduPilot's structure: SITL ⇄ **ArduPilot JSON protocol** ⇄ Gazebo plugin, MAVROS-like bridge, `sim_vehicle`-like tools. |
| 1 to 10 drones on a laptop | One SITL process per drone, unique ports per instance, one Gazebo world. |
| Anyone can run it | Everything in **one Docker image** (ROS 2 Humble + Gazebo 11 + Isaac ROS 3.2), driven by one **Makefile**. The Isaac ROS part is only used by `make sim_with_camera` / `make apriltag` / `make real ODOM=apriltag`. |

## 2. Components

```mermaid
flowchart LR
  subgraph user["Your code"]
    N["ROS 2 nodes<br/>(your controllers, Pluto teleop)"]
  end
  subgraph ros["ROS 2 (Humble)"]
    MR1["magisros<br/>/drone1"]
    MRN["magisros<br/>/droneN"]
    MC["magis_mocap"]
  end
  subgraph sim["Simulation (make sim_without_cam N / sim_with_camera N, or your swarm manager)"]
    S1["magis_sitl -I 0<br/>(MagisV2 firmware)"]
    SN["magis_sitl -I N-1"]
    GZ["gzserver<br/>MagisPlugin × N<br/>p3d × N"]
  end
  subgraph hw["Real drones (make real)"]
    P1["Pluto 1<br/>MagisV2 on STM32F3"]
    MOC["Mocap system<br/>(vrpn_mocap)"]
  end
  N <--> MR1 & MRN
  N <-- "/droneK/odom" --> MC
  MR1 <-- "MSP over TCP :5761" --> S1
  MRN <-- "MSP over TCP :5761+10(N-1)" --> SN
  S1 <-- "JSON over UDP :9002" --> GZ
  SN <-- "UDP :9002+10(N-1)" --> GZ
  GZ -- "/droneK/gz/odom" --> MC
  MR1 -. "MSP over WiFi TCP :23" .-> P1
  MOC -. "/vrpn_mocap/droneK/pose" .-> MC
```

| Component | Repo / path | Role |
|---|---|---|
| **MagisV2 SITL** (`magis_sitl`) | `MagisV2`, `TARGET=SITL` | the flight firmware as a Linux program: MSP over TCP, physics over UDP |
| **MagisPlugin** | `magis_gazebo/src/MagisPlugin.cc` | Gazebo model plugin: motor commands → forces, body state → JSON |
| **MagisPropVisual** | `magis_gazebo/src/MagisPropVisual.cc` | visual plugin: spins each prop mesh from the rotor commands MagisPlugin publishes on `~/<model>/rotor_<ch>` (render only) |
| **magis_x2** model, worlds | `magis_gazebo/models`, `worlds` | Pluto 1.2 geometry and meshes; mocap arena, empty world, preview world |
| **magisros** | `magisros/magisros` | ROS 2 ⇄ MSP bridge, one node per drone (MAVROS-like plugins) |
| **magis_mocap** | `magisros/magisros/mocap.py` | world-frame odometry for all drones, from Gazebo, mocap or the tag poses |
| **magis_apriltag** | `magis_apriltag` | overhead D435i + Isaac ROS AprilTag pipeline launch, `tag_bridge` (tag pose → drone pose), camera calibration, `error_monitor` |
| **overhead_camera** model, tag textures | `magis_gazebo/models` | simulated D435i colour camera; the AprilTag plate and textures of the drone model |
| **magisros_msgs** | `magisros/magisros_msgs` | State, RCIn, OverrideRCIn, Altitude; CommandBool, CommandTOL, SetMode |
| **render_model.py** | `magis_gazebo/scripts` | one drone's SDF from a model + hardware profile (drift values drawn here) |
| **bringup** | `magis_bringup` | `sim.launch.py` (`make sim_without_cam`, `make sim_with_camera`), `real.launch.py` (`make real`), Dockerfile, Makefile, user guide, these docs |
| **tools** | `MagisV2/tools` | `sim_magis.py`, `json_physics.py` (built-in physics), MSP test clients |

## 3. Processes and ports

A simulation of N drones is these processes (README section 4 has the commands).
`make sim_without_cam N` (or `sim_with_camera N`) starts them all in one container (`magis-sim`) through `sim.launch.py`; your own
swarm manager can start them itself, e.g. in a `make dev` container:

| Process | Count | Listens / connects |
|---|---|---|
| `gzserver` (+ `gzclient` for the window) | 1 | one MagisPlugin socket per drone: UDP `127.0.0.1:9002 + 10·i` |
| `magis_sitl -I i --sim json` | N | MSP server on TCP `5761 + 10·i`; UDP client to `9002 + 10·i` |
| `magisros_node` (namespace `/drone<i+1>`) | N | TCP client to `127.0.0.1:5761 + 10·i` |
| `magis_mocap` | 1 | subscribes `/droneK/gz/odom`, publishes `/droneK/odom`, `/droneK/pose`, TF |
| `render_model.py` + `spawn_entity.py` | N, short-lived | render `drone<i+1>`'s SDF (hardware profile applied) and spawn it; spawn one at a time (Gazebo pauses for each) |

Instance `i` = drone `i+1`; keep one SITL `eeprom.bin` per drone (`make sim`: `~/.magis/sitl/I<i>/`,
plus `~/.magis/sitl/swarm.yaml` with spawn positions, ports and drift values).

`sim.launch.py` renders each drone with `render_model.py` (the same code a swarm manager
uses), spawns them on a grid centred on the origin (`ceil(√N)` columns), staggered 0.5 s
apart with a 120 s spawn timeout, then starts the SITLs, magisros nodes and `magis_mocap`.

All containers use host networking, so ROS 2 discovery works between `make dev` shells
and the host. `ROS_DOMAIN_ID` separates sessions.

Real drones: one `magisros_node` per Pluto (its `fcu_url`), plus `magis_mocap source:=pose`.
No SITL, no Gazebo. `make real FCU=url1,...` starts them through `real.launch.py` (`/drone1`,
`/drone2`, ... in URL order) in a container with USB serial devices passed in.

## 4. Data flow

### 4.1 Command path: ROS → motors

```mermaid
sequenceDiagram
  participant U as Your node
  participant M as magisros (/droneK)
  participant F as MagisV2 firmware (SITL or Pluto)
  participant P as MagisPlugin
  U->>M: arm, take_off, land (services), drone_command (sticks + AUX), rc/override
  Note over M: plugins turn commands into<br/>stick values (µs);<br/>RC thread picks the newest source
  M->>F: MSP_SET_RAW_RC at 50 Hz<br/>(roll, pitch, throttle, yaw, AUX1-4)
  Note over F: rx → modes (AUX4 arm, AUX3 alt hold)<br/>angle + alt-hold PIDs → mixer
  F->>F: pwmWriteMotor(i, µs)<br/>(SITL: captured by --wrap)
  F->>P: servo packet: pwm[16], every 1 ms (UDP)
  Note over P: thrust, yaw torque, drag<br/>applied to base_link
```

1. **Your node** publishes sticks and switches (`drone_command`, `custom_msgs/PlutoMsg`,
   held until the next one like plutonode), raw sticks (`rc/override`), or calls the services
   `arm`, `take_off` and `land`. magisros has no position or velocity controller: those
   loops are yours (README section 6).
2. **magisros** turns that into the 8 RC channels:
   - `drone_command`: sticks and AUX1-3 as sent. AUX4 (arm) is **not** taken from it: it
     comes from the arm latch (section 8, "Safety interlock"). `command_type` 1 and 2 call the
     same functions as the `take_off` and `land` services.
   - `arm` service: sets the latch (ARM switch on, throttle held low) and waits for the FCU
     to report armed.
   - `take_off` service: refused unless armed; then a climb stick `1500 + 400·rate` (alt
     hold is velocity mode: `(rc − 1500)/4` cm/s), measured on the firmware altitude
     estimate, then centre.
   - `land` service: `MSP_SET_COMMAND` LAND, plus a watchdog. The firmware's take-off
     command is never sent.
3. The **RC thread** sends `MSP_SET_RAW_RC` at 50 Hz with all 8 channels. AUX channels
   hold modes; AUX4 follows the arm latch.
4. The **firmware** runs exactly as on the drone: RX → flight modes → attitude and
   altitude controllers → mixer → `pwmWriteMotor`.
5. In SITL, `pwmWriteMotor` is wrapped at link time. Each value is recorded in
   `sitlMotorOutput[]` and the real function still runs. The next lockstep step sends
   them to the plugin.
6. **MagisPlugin** turns them into forces (PHYSICS.md §4).

On a real Pluto, steps 1–4 are identical. The firmware drives the real ESC/MOSFET
outputs instead of step 5.

### 4.2 Sensor path: physics → firmware → ROS

```mermaid
sequenceDiagram
  participant P as MagisPlugin
  participant S as SITL sensor layer
  participant F as MagisV2 firmware
  participant M as magisros
  participant U as Your node
  P->>S: JSON: timestamp, gyro, accel, position, velocity, quaternion
  Note over S: frames FRD→FLU, units, ISA baro,<br/>Earth field → mag; store as register values
  S->>F: driver reads return raw counts<br/>(ICM-20948, AK09916, ICP-10111, INA219)
  Note over F: imu.cpp attitude estimate,<br/>baro + acc altitude estimate
  M->>F: MSP requests (polled)
  F->>M: MSP_ATTITUDE, RAW_IMU, ALTITUDE, STATUS, ANALOG
  M->>U: /droneK/magisros/state, imu/data, altitude, battery
```

magisros polling rates: `MSP_ATTITUDE` and `MSP_RAW_IMU` 25 Hz, `MSP_ALTITUDE` 20 Hz,
`MSP_STATUS` 5 Hz, `MSP_ANALOG` 2 Hz.

### 4.3 Odometry path: where is each drone?

```mermaid
flowchart LR
  G["Gazebo p3d plugin<br/>/droneK/gz/odom<br/>100 Hz"] --> MC["magis_mocap"]
  V["Mocap: vrpn_mocap<br/>/vrpn_mocap/droneK/pose"] --> MC
  O["Other estimator<br/>/droneK/odom_in"] --> MC
  MC --> A["/droneK/odom<br/>world → droneK/base_link"]
  MC --> B["/droneK/pose"]
  MC --> C["TF world → droneK/base_link"]
  A --> UN["your controllers"]
```

`magis_mocap` gives every consumer one contract, whatever the source:
- `frame_id: world` (ENU).
- `child_frame_id: droneK/base_link` (FLU).
- Pose in world.
- Twist in the **world** frame. For a pose-only source it's estimated by differencing
  plus a low-pass filter (`velocity_lpf_hz`, default 15 Hz).

Odometry does **not** go into the firmware. The firmware flies on its own IMU and baro,
like a Pluto without position sensors. Position-level control (velocity setpoints,
formations) closes the loop in ROS through magisros.

## 5. Lockstep timing

The firmware must never run ahead of or behind the physics. Each simulated millisecond:

```mermaid
sequenceDiagram
  participant S as magis_sitl (instance i)
  participant G as gzserver: MagisPlugin i
  Note over S: loop() done, motors in sitlMotorOutput
  S->>G: servo packet (frame k)
  Note over S: wait for the reply (100 ms timeout)
  Note over G: OnUpdateBegin: wait for the servo packet<br/>(up to timeout_ms = 1000), apply forces
  Note over G: ODE step, dt = 1 ms (all drones)
  Note over G: OnUpdateEnd: specific force, JSON
  G->>S: JSON state (sim time t + 1 ms)
  Note over S: clock += Δtimestamp (1 ms)<br/>sensors ← JSON<br/>poll MSP sockets<br/>loop() (firmware)
```

- **The firmware clock is virtual.** In lockstep mode, `micros()`/`millis()` return a
  counter that only moves when a JSON state arrives (by the timestamp difference) or
  when firmware code calls `delay()`. That makes `init()`'s long delays cost no real time.
- **Many drones.** Gazebo calls each vehicle's `OnUpdateBegin` in turn, and each waits
  for its own SITL. All replies go out together at `OnUpdateEnd`, so the N SITL
  processes compute their `loop()` in parallel. A step takes about as long as the
  slowest SITL plus the physics. Measured real-time factor: 1.0 with up to 10 drones on
  an RTX 3050 laptop.
- **Stalls.** Gazebo pauses stepping while it spawns models. A SITL whose 100 ms wait
  times out just sends again. When replies arrive, the SITL **drains** its socket and
  keeps the newest, and the plugin drains its socket and keeps the newest servo packet.
  So neither side can end up permanently a frame behind.
- **Disconnects.** If the plugin gets no servo packet for `timeout_ms`, it turns the
  motors off and stops waiting, so the world keeps running. It reconnects on the next
  packet. A frame counter going backwards is logged as a SITL restart.
- **Timeouts are logged quietly.** The SITL reports link loss only after 10 missed steps (1 s).

## 6. The SITL: running STM32 firmware on Linux

The firmware targets an STM32F303 and touches hardware registers directly. The SITL
keeps as much real code as possible and fakes only the hardware underneath.

```
   ┌──────────────────────────────────────────────────────────────┐
   │ unchanged firmware: mw.cpp, flight/*, sensors/*, rx/*,       │
   │ io/serial_msp.cpp, config/*, PlutoPilot API, command/*       │
   ├──────────────────────────────────────────────────────────────┤
   │ unchanged STM32 StdPeriph library + CMSIS headers            │
   │ (register writes land in emulated memory)                    │
   ├──────────────────────────────────────────────────────────────┤
   │ SITL layer (src/main/drivers/sitl/, src/main/sitl/)          │
   │  sitl_system   memory map, virtual clock, failureMode        │
   │  sitl_sensors  ICM-20948, AK09916, ICP-10111, INA219 drivers │
   │  sitl_buses    I2C / SPI / flash chip: present, no device    │
   │  sitl_serial   UART1/UART2 → TCP servers                     │
   │  sitl_flash    config "flash" ↔ eeprom.bin file              │
   │  sitl_motors   --wrap=pwmWriteMotor capture                  │
   │  sitl_json     ArduPilot JSON client, frames, sensor synth   │
   │  sitl_main     main(): options, instance ports, lockstep loop│
   └──────────────────────────────────────────────────────────────┘
```

Key techniques:

- **Memory map.** A constructor `mmap`s the MCU address ranges at their real addresses
  (`MAP_FIXED_NOREPLACE`):

  | Range | Address |
  |---|---|
  | flash, 256 KB | `0x08000000` |
  | system memory / unique ID | `0x1FFFF000` |
  | SRAM | `0x20000000` |
  | peripherals | `0x40000000` |
  | GPIO | `0x48000000` |
  | ADC | `0x50000000` |
  | Cortex-M private peripherals | `0xE0000000` |

  So the unmodified StdPeriph code and `#define`d register pointers just work.
- **Link-time wrapping.** `-Wl,--wrap=` intercepts a few functions without editing them:
  - `pwmWriteMotor`, to capture motor outputs.
  - `ADC_GetFlagStatus` and `ADC_GetCalibrationStatus`, which would otherwise
    busy-wait forever on emulated registers.
- **Replaced drivers.** The sensor, bus and UART drivers in `SITL_EXCLUDED_SRC` are
  swapped for SITL versions with the same API. The sensor drivers return **raw register
  counts** (PHYSICS.md §8), so the firmware's own scaling, alignment and filtering run.
- **Small source changes**, behind `#ifdef SITL`:
  - `main()` moves to `sitl_main.cpp`.
  - `ATOMIC_BLOCK` (ARM assembly) becomes a plain block.
- **Build.** `make TARGET=SITL` uses the host `g++`/`gcc` with
  `-fpermissive -fno-strict-aliasing -fwrapv -O1` and defines `-DPRIMUS_X2_v1 -DSITL`.
  It produces `Build/SITL/magis_sitl`; in Docker, `Build/humble/SITL/magis_sitl`. The ARM
  build is unaffected.
- **First-run config.** `sitlSeedMagCalibration()` writes a magnetometer calibration,
  because the firmware refuses to arm without one (`MAG_ENFORCE`).
- **Modes.** With `--sim json` the SITL runs lockstep. Without it, it runs real-time on
  its own (no physics; sensors at rest), which is useful for MSP and configuration tests.

## 7. The Gazebo plugin

`MagisPlugin` is a Gazebo Classic `ModelPlugin`. It has no ROS dependency and builds
with plain CMake or colcon.

| Part | Does |
|---|---|
| `Load` | reads SDF parameters and `<control>` rotors, binds a non-blocking UDP socket on `fdm_port_in`, hooks `WorldUpdateBegin` / `WorldUpdateEnd` |
| `ReceiveServo` | `poll` with timeout, then drains every waiting packet. It keeps the newest valid one (magic 18458, full size) and remembers the sender as the reply address. |
| `ApplyRotorForces` | motor lag, thrust (`AddLinkForce`, body frame), yaw torque, drag (PHYSICS.md §4–5) |
| `OnUpdateBegin` | lockstep wait, connect/disconnect handling, apply forces |
| `OnUpdateEnd` | specific force by velocity differencing; send JSON if this step consumed a servo packet |
| `SendState` | builds the JSON (frame conversions in PHYSICS.md §2) and `sendto` the SITL |

**The servo packet** (SITL → plugin, little-endian, packed, 40 bytes):

```
uint16 magic = 18458 | uint16 frame_rate | uint32 frame_count | uint16 pwm[16]
```

**The JSON state** (plugin → SITL, one line, ArduPilot format; extra fields are ignored):

```json
{"timestamp": 12.345,
 "imu": {"gyro": [p, q, r], "accel_body": [ax, ay, az]},
 "position": [n, e, d], "velocity": [vn, ve, vd],
 "quaternion": [w, x, y, z]}
```

Units: s, rad/s (body FRD), m/s² (specific force, body FRD), m and m/s (world NED).
The quaternion is `q_NED←FRD`. The SITL also accepts `"attitude": [roll, pitch, yaw]`
instead of `quaternion`.

Because the protocol is ArduPilot's, any JSON backend can stand in for Gazebo.
`tools/json_physics.py` is one: a pure-Python quad model for tests without Gazebo
(`make sitl-test`, `make sim-lite N`).

## 8. magisros

One node per drone, built like MAVROS: a core plus plugins.

```
MagisRosNode
├── FcuLink            tcp://host:port or serial:///dev/X:baud; reader thread, auto-reconnect,
│                      MSP v1 framing (msp.py), callbacks per message id
├── RC thread          50 Hz MSP_SET_RAW_RC; arbitration below
└── plugins            sys_status, imu, altitude, battery, rc_io, command,
                       (default set); pluto_compat is opt-in via param plugin_allowlist
```

- **RC arbitration** (`compute_rc`):
  - `drone_command` (`pluto_compat`) sets all 8 channels and is **held** until the next one,
    like plutonode (`pluto_latch`). A newer `rc/override` or takeoff climb takes the sticks,
    and the held AUX switches stay. With `pluto_latch` false it expires after 0.5 s, and
    the drone then holds altitude with its switches kept.
  - Otherwise the **newest** stick source wins: `rc/override` or the takeoff climb. A
    source is dropped after 0.5 s of silence.
  - With no source, sticks are neutral and the throttle holds (alt hold armed) or stays
    low (disarmed).
  - Throttle is forced low while arming.
  - **AUX4 is forced in `compute_rc`**: 1000 while the arm latch is false, 1500 while true,
    whatever the sources asked for.
- **AUX mapping** (Rx_ESP):
  - AUX1 1800 is neutral; 900–1300 is MAG, 1300–1700 HEADFREE.
  - AUX2 1450–1550 is developer mode.
  - AUX3 ≥ 1300 is alt hold.
  - AUX4 ≥ 1300 is ARM.
- **Safety.** `set_mode ANGLE` (manual throttle) is refused while armed: switching in flight
  would cut the throttle to idle. When the FCU disarms on its own (land, failsafe, crash)
  the arm latch is cleared, so AUX4 drops to 1000 (also in a held `drone_command`). The
  firmware could otherwise re-arm ("chuck to arm"). A land watchdog disarms if the drone
  stays below 0.15 m for 4 s after LAND.

### Safety interlock (arm, take-off, land)

Arming is a hard switch. `arm_enabled` is a latch inside the node (per node instance, false
at start). `compute_rc`, the single place that finishes the 8 channels sent to the FCU,
forces AUX4 from it, so no code path (`drone_command`, `rc/override`, `set_mode`, the climb)
can arm around it. The latch is set only by `request_arm(True)` (service `arm`, deprecated
`cmd/arming`, or `drone_command` aux4 with `allow_msg_arming`). It is cleared by `arm false`
(also `drone_command` aux4 1000 while armed), when the FCU disarms by itself, when the FCU link
drops, and at node start. `arm false` is always obeyed, also in the air.

The states come from FCU telemetry plus the node's own phase. `request_arm`,
`request_takeoff` and `request_land` (used by the services, the deprecated aliases and
`command_type`) answer as follows:

| Request | DISARMED | ARMED_ON_GROUND | TAKING_OFF | FLYING | LANDING |
|---|---|---|---|---|---|
| `arm true` | arm (needs connected and ok_to_arm) | already armed | already armed | already armed | already armed |
| `arm false` | already disarmed | disarm | disarm + WARN | disarm + WARN | disarm + WARN |
| `take_off h` | **refused: not armed, call /droneK/arm first** | start climb | refused: take-off in progress | refused: already flying | refused: landing |
| `land true` | refused: not armed | land | abort climb, land | land | already landing |
| `land false` | no-op | no-op | no-op | no-op | no-op |

With the FCU not connected every request is refused except `arm false`, which clears the latch.
`FLYING` is derived: armed, no climb or land running, firmware altitude ≥ 0.15 m. The climb
altitude is relative to the firmware altitude estimate at the call (no odometry needed). An armed
drone left on the ground is not auto-disarmed by the firmware in Rx_ESP mode (AUX arming); if it
disarms anyway the latch is cleared and `arm true` is needed again.
- **Odometry** is not fed to the firmware. Your controllers use it to close position and
  velocity loops.
- **Compatibility.** `pluto_compat` serves the `plutonode` interface of `pluto_ros2_package`:
  `/droneK/drone_command`, the global `/drone_command` routed by `pluto_index` (drone1 = 0),
  `drone_ap_command`, and telemetry to `/pluto_service`. `ros2 run magisros plutonode` is a
  drop-in for `plutonode`, so the Pluto keyboard teleop and `plutoserver` work unchanged.

## 9. Containers and the Makefile

```
make docker   → magis-sim:humble (nvidia/cuda:12.6 + ROS 2 Humble desktop + gazebo_ros_pkgs, xacro, colcon,
                                  Isaac ROS 3.2 AprilTag + RealSense driver; user "magis" with your UID)
              make docker WITH_ISAAC=0 → plain ubuntu:22.04 base, no CUDA / Isaac / RealSense
make build    → in a container: SITL into MagisV2/Build/humble, colcon build --symlink-install
make sim_without_cam N → container "magis-sim":  sim.launch.py count:=N odom_source:=gazebo   (no GPU, no Isaac)
make sim_with_camera N → container "magis-sim":  sim.launch.py count:=N odom_source:=apriltag (GPU, Isaac ROS)
make apriltag → container "magis-apriltag": apriltag.launch.py source:=realsense (USB camera passed through)
make real     → container "magis-real": real.launch.py fcu_urls:=..., serial devices passed through
                (ODOM=apriltag: + the camera and the GPU)
make dev      → container "magis-dev-<pid>": interactive shell, workspace sourced, USB serial
                devices passed through (start Gazebo, SITLs, magisros, your nodes here)
make run      → one command in a container
make preview  → renders a model headless (model_preview.world)
```

Every container gets:
- `--network host --ipc host`.
- Your UID/GID (no root-owned files).
- X11 for the GUI, and the NVIDIA GPU with PRIME variables when available (`GPU=auto`).
- The workspace and firmware mounted at the same paths.
- `~/.magis/sitl` mounted.

Container builds use their own output directories, because Ubuntu 22.04's glibc differs
from the host's.

### Odometry from an overhead camera (magis_apriltag)

```
 D435i (USB) or Gazebo camera ─► Rectify ─► Isaac AprilTag ─► /tag_detections ─► tag_bridge ─► /droneK/tag_pose ─► magis_mocap ─► /droneK/odom
```

`odom_source` of `sim.launch.py` (`gazebo` or `apriltag`) and of `real.launch.py` (`mocap` or `apriltag`)
picks the source; nothing downstream knows which. The camera is fixed overhead (default 4 m, looking
down), the tag is a tag36h11 plate on each drone (id = drone number). `tag_bridge` composes
`T_world_cam · T_cam_tag · T_tag_body` with the camera pose from a static TF (`camera_height`, or a pose
from your calibration file), keeps position and yaw (a flat tag far from the camera has a poorly
observable tilt) and rejects position jumps. Isaac ROS needs the GPU; the simulation and the real camera
run the same nodes, only the image source differs (Gazebo camera plugin vs `realsense2_camera`).
Details and limits (field of view, latency, noise): `magis_apriltag/README.md`.

## 10. Tests

| Test | Checks |
|---|---|
| `make sitl-test` | firmware + `json_physics.py`: arm, climb, alt hold, attitude truth |
| `make preview` | renders the model from three cameras to check the meshes and frames |

What the flight tests found is a good guide to what can go wrong in a SITL. None of these
were visible in hover-only tests:
- A yaw torque sign error: positive feedback, hidden by symmetry.
- Thrust applied in the world frame: no horizontal motion.
- A gyro scale 8× off the hardware.
- A velocity controller gain 3× too low.

Details in `MagisV2/docs/development/SITL-Plan.md`, Phase 6.

## 11. Extending

| To add | Where |
|---|---|
| Wind, ground effect, motor or battery models | `MagisPlugin::ApplyRotorForces` (forces), new SDF parameters |
| Sensor noise, bias, vibration | `sitlJsonStateToSensors` in `MagisV2/src/main/sitl/sitl_json.cpp` |
| ToF rangers, optical flow | extra JSON fields from the plugin + SITL drivers for `ranging_vl53l*` / `opticflow_*` |
| A new ROS feature | a magisros plugin in `magisros/plugins/` (subclass `Plugin`, poll an MSP message, publish) |
| A position / velocity / swarm controller | a ROS node reading `/droneK/odom` and sending `/droneK/drone_command` (README section 6) |
| A different airframe | a new model xacro: mass, inertia, `<control>` rotors (position, direction from the mixer, PHYSICS.md §4.4) |

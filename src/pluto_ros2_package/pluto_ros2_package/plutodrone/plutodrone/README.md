# plutodrone

ROS 2 driver for the Pluto quadcopter. It connects to the drone over a
TCP socket, exchanges MultiWii Serial Protocol (MSP) packets, and exposes
the drone through ROS 2 topics and a service.

This README explains what each file in this folder does and how the pieces
fit together.

## Files

| File | Role |
|------|------|
| `Common.py` | Low-level TCP socket connection, read, and write helpers |
| `Protocol.py` | MSP packet encoding/decoding and drone state storage |
| `Communication.py` | MSP packet parser (state machine) for incoming frames |
| `PlutoNode.py` | ROS 2 node: topics, service, and the main control loops |
| `__init__.py` | Marks this directory as a Python package (empty) |

## High-level architecture

```
ROS 2 topics                 ROS 2 node                     Drone
-----------                  -----------                    -----
/drone_command      -->  PlutoNode.read_drone_command  --+
/drone_ap_command   -->  PlutoNode.read_drone_ap_command --+
                                                           |
                              PlutoNode.write_function  <--+  send MSP requests
                                   |                            (TCP 192.168.4.1:23)
                                   v
                              Common.writeSock  ------------------------>  Flight controller

                              Common.readSock   <------------------------  Flight controller
                                   |
                                   v
                              Communication.readFrame  (MSP parser)
                                   |
                                   v
                              Protocol.evaluateCommand  (decode payload)
                                   |
                                   v
                              PlutoNode.service_function --> pluto_service (PlutoPilot)
```

There is no ROS publisher in this node: telemetry is delivered through a
service request/response instead of a topic.

## `Common.py` — socket layer

Defines the connection constants and the global `sock` object:

- `IP_ADDRESS = "192.168.4.1"`, `PORT = 23` — the drone's MSP TCP endpoint.
- `CAMERA_PORT = 9060`, `CAMERA_IP_ADDRESS = "192.168.0.1"` — reserved for
  camera access, not used by the code here.
- `connectSock()` creates a non-blocking TCP socket, starts the connection,
  then uses `select.select(..., timeout=7)` to wait until the socket becomes
  writable. On success it switches the socket back to blocking mode, stores
  it in the module-level `sock`, and returns `True`. On failure it prints a
  message and calls `exit(0)`.
- `writeSock(data)` converts `data` to bytes and sends it on the socket.
  Returns the number of bytes sent, or `-1` on error.
- `readSock(count)` receives up to `count` bytes and returns the **first
  byte** (as an int), `0` if the connection closed, or `-1` on error.

Because the socket is module-level, every module that imports `Common`
shares the same connection.

## `Protocol.py` — MSP encoding/decoding

Contains MSP command IDs, protocol state constants, module-level telemetry
variables, and the `Protocol` class.

### Telemetry state

Module-level variables hold the latest decoded values: `roll`, `pitch`,
`yaw`, `alt`, `battery`, `rssi`, IMU values (`acc_*`, `gyro_*`, `mag_*`),
RC channels (`rc_*`), firmware version, and trim values. Because they are
module-level, they are shared by every `Protocol` instance in the process.

### Packet building (`createPacketMSP`)

Builds an MSP v1 request frame:

```
$ M < <size> <command> <payload...> <checksum>
```

- `size` is the payload length.
- `checksum` is the XOR of `size`, `command`, and every payload byte.
- Returns a list of ints ready for `writeSock`.

### Sending helpers

| Method | MSP command | Purpose |
|--------|-------------|---------|
| `sendRequestMSP(data)` | – | Sends a raw packet |
| `sendRequestMSP_SET_RAW_RC(channels)` | 200 | Sends 8 RC channels as little-endian 16-bit values |
| `sendRequestMSP_SET_POS(posArray)` | 216 | Sends 4 position values |
| `sendRequestMSP_SET_COMMAND(commandType)` | 217 | Sends a flight command (take off / land) |
| `sendRequestMSP_GET_DEBUG(requests)` | – | Sends an empty request for each command ID, asking the drone to report it |
| `sendRequestMSP_SET_ACC_TRIM(roll, pitch)` | 239 | Sets accelerometer trim |
| `sendRequestMSP_ACC_TRIM()` | 240 | Requests current trim |
| `sendRequestMSP_EEPROM_WRITE()` | 250 | Persists settings to EEPROM |
| `sendMulRequestMSP_*` | – | Stubs for multi-drone support (reference undefined methods, not wired up) |

### Packet parsing (`evaluateCommand`)

Called by `Communication.readFrame()` once a full frame has been received.
Reads the payload with `read8/read16/read32` (little-endian) and stores the
decoded values into the module-level variables:

- `MSP_FC_VERSION` (3) → firmware major/minor/patch
- `MSP_RAW_IMU` (102) → accelerometer, gyro (divided by 8), magnetometer (divided by 3)
- `MSP_ATTITUDE` (108) → roll/pitch divided by 10, yaw raw
- `MSP_ALTITUDE` (109) → altitude / 10
- `MSP_ANALOG` (110) → battery / 10, RSSI
- `MSP_ACC_TRIM` (240) → trim pitch/roll
- `MSP_RC` (105) → all 8 RC channels

`returnData()` returns all telemetry values as one flat tuple, in the order
used by `PlutoNode.service_function`.

## `Communication.py` — incoming MSP frame parser

Implements a byte-at-a-time state machine that reconstructs MSP v1 frames
from the socket. It reads one byte per call from `readSock(1)` and moves
through these states:

```
IDLE -> HEADER_START '$' -> HEADER_M 'M' -> HEADER_ARROW '>' (or HEADER_ERR '!')
     -> HEADER_SIZE (payload length) -> HEADER_CMD (command byte)
     -> collect payload bytes -> checksum byte -> evaluate -> IDLE
```

- `dataSize` is the payload length and `offset` counts payload bytes.
- The checksum is XOR-accumulated as the frame is read and compared with the
  final checksum byte.
- On a valid checksum it resets `Protocol.bufferIndex` and calls
  `pro.evaluateCommand(cmd)`.
- On an invalid checksum or error (`$M!`) the frame is dropped.

`readFrame()` is blocking: it waits for each byte, so it runs in its own
thread inside `PlutoNode`.

## `PlutoNode.py` — ROS 2 node

Creates the `pluto_node` node and ties everything together.

### Constants

- Command types: `NONE_COMMAND = 0`, `TAKE_OFF = 1`, `LAND = 2`.
- Trim limits: `TRIM_MIN = -1000`, `TRIM_MAX = 1000`.
- MSP command IDs (duplicated from `Protocol.py`).

### State

- `userRC` — RC channels received from `/drone_command` (8 channels,
  defaults centered at 1500, aux channels at 1000).
- `userRCAP` — RC offsets received from `/drone_ap_command` (4 channels).
- `droneRC` — working copy actually sent to the drone.
- `command_type` / `command_type_ap` — pending take-off/land commands.
- `is_auto_pilot_on` — flag (declared but never set in this node).
- Three `threading.Lock`s guard `userRC`, `command_type`, and
  `command_type_ap`.

### Subscriptions

- `/drone_command` (`PlutoMsg`) → `read_drone_command()`:
  stores the 8 RC channels, latches a non-zero `command_type`, and applies
  incremental trim changes (`trim_roll`, `trim_pitch`) by sending
  `MSP_SET_ACC_TRIM` + `MSP_EEPROM_WRITE`.
- `/drone_ap_command` (`PlutoMsgAP`) → `read_drone_ap_command()`:
  stores 4 RC offsets and latches a non-zero AP `command_type`.

### Service client

Creates an async client for `pluto_service` (`PlutoPilot`). The drone's
telemetry is sent as the **request**; the response (RC channels) is
currently ignored.

### Startup (`create_socket`)

Calls `connectSock()` and, on success, starts three daemon-less threads via
`create_thread`:

1. `write_function` — control loop (~45 Hz, 22 ms sleep)
2. `read_function` — continuously parses incoming MSP frames
3. `service_function` — periodically sends telemetry to `pluto_service`

### `write_function` (control loop)

- Requests current accelerometer trim once at start.
- Copies `userRC` into `droneRC` under lock.
- If auto-pilot is on and `aux4` (`droneRC[7]`) is 1500, adds the
  `/drone_ap_command` offsets (`value - 1500`) to the first four channels.
- Sends `MSP_SET_RAW_RC(droneRC)`.
- Requests fresh telemetry with `MSP_GET_DEBUG([RC, ATTITUDE, RAW_IMU,
  ALTITUDE, ANALOG])`.
- Sends a pending take-off/land command if one is latched, then clears it.
- Sleeps 22 ms.

### `read_function` (reader loop)

Calls `readFrame()` forever to decode incoming MSP packets into the
`Protocol` state.

### `service_function` (telemetry bridge loop)

- Reads the latest telemetry tuple via `pro.returnData()`.
- Fills a `PlutoPilot.Request` (attitude, IMU, altitude, battery, RSSI).
- Calls `pluto_service` asynchronously every 10 ms.
- Logs an error if the call fails; otherwise ignores the response.

### `main()`

Initializes ROS 2, creates `PlutoNode`, connects the socket, spins, and
shuts ROS 2 down.

## `__init__.py`

Empty file that marks `plutodrone` as an importable Python package.

## ROS 2 interface summary

Topics subscribed:

| Topic | Type | Direction |
|-------|------|-----------|
| `/drone_command` | `custom_msgs/msg/PlutoMsg` | RC input + command/trim |
| `/drone_ap_command` | `custom_msgs/msg/PlutoMsgAP` | Auto-pilot RC offsets |

Service used:

| Service | Type | Direction |
|---------|------|-----------|
| `pluto_service` | `custom_msgs/srv/PlutoPilot` | Telemetry request, RC response |

## Running

```bash
ros2 run plutodrone plutonode
```

The node expects the drone's Wi-Fi network (`192.168.4.1`) to be reachable
and a `pluto_service` provider (see the `plutoserver` package) to be
running for telemetry to be consumed.

## Known quirks / limitations

- `connectSock()` calls `exit(0)` if the drone is unreachable, terminating
  the process instead of returning an error.
- `readSock()` returns only the first byte of each `recv`; the parser is
  written to read one byte at a time.
- `trim_roll`/`trim_pitch` are read in `read_drone_command()` but only exist
  as module globals in `Protocol.py`; they are not initialized on the node.
- `is_auto_pilot_on` is never set in this file, so the AP offset branch is
  effectively inactive unless set elsewhere.
- The `service_function` guards request construction with
  `lock_command_type`, which does not protect the telemetry tuple.
- The `sendMulRequestMSP_*` helpers reference an undefined
  `sendMulRequestMSP` method and are not used.

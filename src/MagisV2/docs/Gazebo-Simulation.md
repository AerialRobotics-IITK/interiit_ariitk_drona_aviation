# MagisV2 Firmware and Gazebo Simulation Integration

Analysis based on commit `5982032` on `main`.

## 1. Repository Overview

MagisV2 is the flight-controller firmware for the Pluto drone by Drona Aviation. It is a fork of Baseflight/Cleanflight with a custom C++ API layer for user applications.

| Item | Value |
|---|---|
| Repository | `/home/vaibhav/MagisV2` |
| Upstream | `https://github.com/DronaAviation/MagisV2` |
| License | GPL-3.0 |
| Firmware version | `3.2.2` |
| API version | `1.2.2` |
| Default target | `PRIMUS_X2_v1` |
| Other valid targets | `PRIMUSX2`, `PRIMUS_V5` |
| MCU | STM32F303xC, ARM Cortex-M4, 72 MHz |
| Flash / RAM | 256 KB / 40 KB |
| Host/SITL build | None found; build targets are ARM firmware only |

The public firmware API is exposed through `PlutoPilot.h`:

- `plutoRxConfig()` configures the receiver before startup.
- `plutoInit()` runs once at startup.
- `onLoopStart()` and `onLoopFinish()` bracket Developer Mode.
- `plutoLoop()` is called repeatedly while Developer Mode is active.

## 2. Build

The root `Makefile` is the build entry point.

```bash
make TARGET=PRIMUS_X2_v1
make TARGET=PRIMUS_X2_v1 binary
make TARGET=PRIMUS_X2_v1 flash SERIAL_DEVICE=/dev/ttyUSB0
```

Target-specific source and pin definitions live in:

```text
src/main/target/PRIMUS_X2_v1/
```

There is no host-side emulation target in the Makefile. A Gazebo integration therefore needs either a serial/HITL bridge to real firmware or a host-port of the firmware/plugin bridge.

## 3. Firmware Architecture

| Path | Responsibility |
|---|---|
| `src/main/main.cpp` | Startup, hardware initialization, calls `plutoInit()`. |
| `src/main/mw.cpp` | Main loop, sensor tasks, RX processing, periodic tasks, calls `plutoLoop()`. |
| `src/main/API/`, `src/main/API-Src/` | Public C++ user API. |
| `src/main/flight/` | IMU/DCM, PID, mixer, altitude hold, optical flow, navigation. |
| `src/main/sensors/` | Sensor detection, update, calibration, alignment. |
| `src/main/drivers/` | MCU peripherals and sensor drivers. |
| `src/main/rx/` | Receiver protocols, including CRSF/ELRS. |
| `src/main/telemetry/` | FrSky, HoTT, MSP telemetry. |
| `src/main/config/` | Runtime configuration and defaults. |
| `src/main/target/` | Board-specific pins and compile-time features. |
| `lib/main/VL53L0X_API/`, `lib/main/VL53L1X_API/` | ST ToF sensor libraries. |

### Runtime flow

1. `main.cpp` initializes clocks, GPIO, I2C, SPI, UART, sensors, and configuration.
2. `plutoInit()` runs user startup code.
3. `mw.cpp` runs the main loop.
4. Sensor reads and periodic tasks update IMU, compass, barometer, ranging, and flow state.
5. RX input updates flight commands and flight modes.
6. PID/mixer compute motor outputs.
7. `plutoLoop()` runs when Developer Mode is active.

## 4. Loop Timing and Scheduling

Default loop time from `src/main/config/config.cpp`:

```c
masterConfig.looptime = 3500; /* microseconds */
```

This is approximately **285.7 Hz**.

Periodic tasks are executed round-robin in `executePeriodicTasks()` in `src/main/mw.cpp`, normally one task per loop when new RX data is not being processed. The task enum always includes optical flow and laser ToF slots, even when those features are compiled out. With the current target, the effective periodic-task slot rate is therefore roughly `285.7 / 5 ≈ 57 Hz`.

Additional internal rates:

- Compass update: approximately 10 Hz (`COMPASS_UPDATE_FREQUENCY_10HZ`).
- Barometer task: driven by `baroUpdate()` and `CALCULATE_ALTITUDE_TASK`.
- Gyro/attitude update: in `imuUpdate()`, tied to the main loop.

## 5. Sensors

### 5.1 Enabled in the current `PRIMUS_X2_v1` target

| Sensor | Part | Bus / address | Driver | Notes |
|---|---|---|---|---|
| Accelerometer + gyro | ICM20948 | I2C | `src/main/drivers/accgyro_icm20948.cpp` | `USE_ACC_ICM20948`, `USE_GYRO_ICM20948`. |
| Magnetometer | AK09916 | I2C `0x0C` | `src/main/drivers/compass_ak09916.cpp` | Driver uses AK8963-style registers; WHO check `0x09`. Compile-time alignment `MAG_AK09916_ALIGN CW180_DEG_FLIP`. |
| Barometer | ICP-10111 | I2C `0x63` | `src/main/drivers/barometer_icp10111.cpp` | Driver returns pressure in Pa and temperature in degrees C. |

Target defines in `src/main/target/PRIMUS_X2_v1/target.h`:

```c
#define ACC
#define USE_ACC_ICM20948
#define GYRO
#define USE_GYRO_ICM20948
#define MAG
#define USE_MAG_AK09916
#define BARO
#define USE_BARO_ICP10111
```

ICM20948 scaling used by the firmware:

- Accelerometer: `acc_1G = 512 * 8 = 4096`.
- Gyroscope: `gyro->scale = 1.0f / 131.0f`, i.e. 131 LSB per degree/second.

Firmware API scaling in `src/main/API-Src/FC-Data-Sensors.cpp` further transforms gyro and mag values for `Sensor_Get()`.

### 5.2 Optional or physically present but disabled

| Hardware | Interface | Status in `PRIMUS_X2_v1` |
|---|---|---|
| VL53L0X / VL53L1X ToF lasers | I2C, XSHUT GPIOs | `LASER_TOF` and `LASER_TOF_L1x` are commented out. |
| PAW3903 optical flow | SPI | `PAW3903_SPI` is defined, but `OPTIC_FLOW` is commented out. |
| INA219 battery monitor | I2C | `INA219_Voltage` and `INA219_Current` are defined. |
| OLED display | I2C | `DISPLAY` is commented out; OLED API exists separately. |
| GPS | Serial | `GPS` is commented out. |

The `XRanging` API defines five logical laser positions:

```c
typedef enum laser_sensors {
  LEFT = 0,
  RIGHT,
  FRONT,
  BACK,
  EXTERNAL
} laser_e;
```

`getRange()` returns a distance in centimeters and `-1` when the requested laser is not initialized.

## 6. Coordinate Frames and Alignment

### 6.1 Axis indices

`src/main/common/axis.h` defines:

```c
typedef enum {
  X = 0,
  Y,
  Z,
  Net_Acc
} axis_e;
```

Flight dynamics indices are:

```c
FD_ROLL = 0, FD_PITCH, FD_YAW
```

Attitude API indices are:

```c
AG_ROLL = 0, AG_PITCH, AG_YAW
```

### 6.2 Default alignments

From `src/main/config/config.cpp`:

```c
sensorAlignmentConfig->gyro_align = ALIGN_DEFAULT;
sensorAlignmentConfig->acc_align  = ALIGN_DEFAULT;
sensorAlignmentConfig->mag_align  = ALIGN_DEFAULT;
```

Board alignment defaults to zero rotation:

```c
masterConfig.boardAlignment.rollDegrees  = 0;
masterConfig.boardAlignment.pitchDegrees = 0;
masterConfig.boardAlignment.yawDegrees   = 0;
```

However, `PRIMUS_X2_v1/target.h` overrides the magnetometer alignment:

```c
#define MAG_AK09916_ALIGN CW180_DEG_FLIP
```

`alignSensors()` in `src/main/sensors/boardalignment.cpp` applies this rotation to raw sensor axes.

### 6.3 Simulation frame caution

The reviewed files do not explicitly document a complete NED/ENU/FRD/FLU convention for the whole firmware. The firmware computes a DCM from body to earth frame internally in `src/main/flight/imu.cpp`, but the external signing convention must be validated.

For Gazebo, the usual model frame is FLU (X forward, Y left, Z up), while the firmware uses X/Y/Z integer indices and a 180-degree flip on the magnetometer. Recommended approach:

1. Keep the Gazebo model in a standard, documented frame.
2. Put all axis/sign conversion in the bridge plugin.
3. Validate with level, nose-up, roll-right, and yaw-right tests.
4. Do not apply `CW180_DEG_FLIP` twice: either publish already-aligned magnetometer data and disable the firmware alignment for simulation, or publish raw body data and let the existing firmware alignment run.

## 7. Actuators and Mixer

The target uses `BRUSHED_MOTORS` and `USE_QUAD_MIXER_ONLY`.

The quad-X mixer in `src/main/flight/mixer.cpp` is:

| Mixer index | Logical motor | Throttle | Roll | Pitch | Yaw |
|---:|---|---:|---:|---:|---:|
| 0 | `REAR_R` | 1.0 | -1.0 | 1.0 | -1.0 |
| 1 | `FRONT_R` | 1.0 | -1.0 | -1.0 | 1.0 |
| 2 | `REAR_L` | 1.0 | 1.0 | 1.0 | 1.0 |
| 3 | `FRONT_L` | 1.0 | 1.0 | -1.0 | -1.0 |

### 7.1 PRIMUS_X2_v1 output mapping

`src/main/drivers/timer.cpp` assigns the first four timer outputs as:

```c
timerHardware[0] = T5;
timerHardware[1] = T6;
timerHardware[2] = T7;
timerHardware[3] = T8;
```

`src/main/drivers/pwm_mapping.cpp` maps `PWM1..PWM4` to motor outputs for the PRIMUS targets, with `PWM5` used as PPM input and `PWM9` as servo output.

Resulting mapping:

| Mixer index | Logical motor | Timer entry | MCU pin | Timer channel | Timer comment |
|---:|---|---|---|---|---|
| 0 | `REAR_R` | `T5` | PB10 | TIM2_CH3 | Actual Motor M3 |
| 1 | `FRONT_R` | `T6` | PB11 | TIM2_CH4 | Actual Motor M4 |
| 2 | `REAR_L` | `T7` | PA1 | TIM2_CH2 | Actual Motor M2 |
| 3 | `FRONT_L` | `T8` | PA0 | TIM2_CH1 | Actual Motor M1 |

The timer source comments are somewhat inconsistent with the pin labels, so this table should be checked against the flight-controller schematic before finalizing a hardware-in-the-loop harness. The logical mixer order itself is unambiguous.

### 7.2 Gazebo actuator model

SDF has no actuator element. Model the four motors as links and revolute joints, then use one of:

- gz-sim `MulticopterMotorModel` if available in the installed Gazebo version.
- `LiftDrag` + `JointController` for a custom rotor model.
- `ApplyLinkWrench` for a simplified thrust model.

Recommended actuator names and command mapping:

| Gazebo motor | Firmware mixer index | Direction |
|---|---:|---|
| `rear_right_rotor` | 0 | Match physical propeller rotation. |
| `front_right_rotor` | 1 | Match physical propeller rotation. |
| `rear_left_rotor` | 2 | Match physical propeller rotation. |
| `front_left_rotor` | 3 | Match physical propeller rotation. |

The firmware produces brushed-motor commands, not joint velocities or `cmd_vel`. The bridge should map normalized motor output to thrust/rotor speed. Do not feed Gazebo `cmd_vel` directly into the firmware mixer.

## 8. Receiver and Telemetry

Receiver modes exposed by `src/main/API/RxConfig.h`:

```c
typedef enum {
  Rx_ESP,
  Rx_PPM,
  Rx_CAM,
  Rx_ELRS
} rx_mode_e;
```

`Rx_ESP` is the default in `PlutoPilot.cpp`. The file history comment mentions `Rx_SBUS`, but the enum does not currently contain an `Rx_SBUS` member.

CRSF/ELRS support is implemented in `src/main/rx/crsf.c`:

- USART1.
- 420000 baud, 8N1, non-inverted.
- Up to 16 channels.
- CRSF range `172..1811` mapped to RC range `988..2012`.
- Battery telemetry frame type `0x08`.

README-documented AUX defaults:

| AUX | Channel | Function |
|---|---|---|
| AUX1 | CH5 | ARM |
| AUX2 | CH6 | ANGLE / ACRO |
| AUX3 | CH7 | MAG |
| AUX4 | CH8 | Developer Mode |
| AUX5 | CH9 | ALT HOLD / THROTTLE |

For Gazebo, receiver input is not an SDF sensor. Inject RC channels through the bridge plugin or publish them on a dedicated RC-input topic.

## 9. Recommended SDF Sensor Set

Model the physical effects, not the I2C/SPI parts themselves.

### 9.1 Minimum for the current firmware target

| SDF sensor | Hardware represented | Mount | Suggested rate |
|---|---|---|---|
| `<sensor type="imu">` | ICM20948 | FC center | 200-500 Hz |
| `<sensor type="magnetometer">` | AK09916 | FC center | 50-100 Hz |
| `<sensor type="air_pressure">` | ICP-10111 | FC center | 20-50 Hz |

### 9.2 Full airframe sensor set

| SDF sensor | Quantity | Placement | Notes |
|---|---:|---|---|
| `gpu_lidar` or `lidar` | 4 | Front, back, left, right | Single-ray or narrow-FOV ToF. VL53L0X max ~2 m; VL53L1X max ~4 m. |
| `gpu_lidar` or `lidar` | 1 | External | Direction depends on the physical external module mount. |
| `camera` | 1 | Downward-facing | Used to synthesize PAW3903 optical flow. |
| `gpu_lidar` or `lidar` | 1 | Downward-facing | Height reference for optical-flow scaling. |
| Battery state | optional | Body | INA219 is not a Gazebo sensor; model voltage/current in a plugin. |
| `navsat` | optional | Body | GPS is disabled in the current target. |

### 9.3 Sensor notes

- Gazebo IMU acceleration is in `m/s^2`; angular velocity is in `rad/s`.
- Firmware accelerometer raw counts can be approximated with `raw_acc = acceleration_mps2 / 9.80665 * 4096`.
- Firmware gyro raw counts can be approximated with `raw_gyro = angular_velocity_rad_s * (180 / pi) * 131`.
- Gazebo ToF/lidar range is in meters; firmware `XRanging` uses centimeters.
- Gazebo pressure is in Pa; the ICP-10111 driver also works in Pa, but the `FC-Data.h` comment claiming `100*mb` conflicts with the direct return of `baroPressure` and should be verified before relying on it.
- The magnetometer bridge must account for `MAG_AK09916_ALIGN CW180_DEG_FLIP`.
- Optical flow has no standard SDF sensor equivalent. Use a downward camera plus height source and a custom plugin, or inject ground-truth flow directly.

## 10. Gazebo Plugin Architecture Options

### Option A: Sensor/actuator bridge plugin

A `gz::sim::System` or model plugin:

1. Reads Gazebo IMU, magnetometer, pressure, range, and camera data.
2. Converts to firmware units and alignment.
3. Sends the values to a host-side firmware build or a protocol adapter.
4. Receives four motor commands.
5. Applies them to the Gazebo rotor model.

This is the most direct approach if the firmware is ported to run on the host.

### Option B: HITL serial bridge

A Gazebo plugin or external process:

1. Converts Gazebo sensor data into the firmware's expected serial protocol.
2. Sends it to a real flight controller.
3. Receives motor outputs from the flight controller.
4. Drives the Gazebo rotor model.

This preserves the real firmware binary but requires a custom serial protocol and careful timing.

### Suggested bridge contract

| Direction | Topic | Type | Units |
|---|---|---|---|
| Gazebo to firmware | `/magis/imu` | `sensor_msgs/Imu` or gz topic | m/s^2, rad/s |
| Gazebo to firmware | `/magis/mag` | magnetic field | Tesla / firmware-scaled counts |
| Gazebo to firmware | `/magis/baro` | pressure | Pa |
| Gazebo to firmware | `/magis/tof/front` | range | m in Gazebo, cm to firmware |
| Gazebo to firmware | `/magis/tof/back` | range | m in Gazebo, cm to firmware |
| Gazebo to firmware | `/magis/tof/left` | range | m in Gazebo, cm to firmware |
| Gazebo to firmware | `/magis/tof/right` | range | m in Gazebo, cm to firmware |
| Gazebo to firmware | `/magis/tof/external` | range | m in Gazebo, cm to firmware |
| Gazebo to firmware | `/magis/flow` | optical flow | rad/s or firmware-specific counts |
| Firmware to Gazebo | `/magis/motor/rear_right` | normalized command | 0.0-1.0 |
| Firmware to Gazebo | `/magis/motor/front_right` | normalized command | 0.0-1.0 |
| Firmware to Gazebo | `/magis/motor/rear_left` | normalized command | 0.0-1.0 |
| Firmware to Gazebo | `/magis/motor/front_left` | normalized command | 0.0-1.0 |

Exact topic names and message types should be chosen to match whether the bridge uses Gazebo Transport, ROS 2, or a custom IPC layer.

## 11. Integration Checks and Known Gaps

Before using the simulation for control work:

1. Confirm the exact motor-to-GPIO mapping against the PRIMUS_X2_v1 schematic.
2. Confirm the firmware's intended body-axis convention with a static level test.
3. Confirm IMU sign conventions for nose-up, roll-right, and yaw-right.
4. Confirm whether magnetometer data is published raw or pre-aligned, and avoid applying `CW180_DEG_FLIP` twice.
5. Confirm firmware expectations for barometer pressure units.
6. Decide whether ToF and optical flow will be enabled in the firmware build; they are currently compiled out.
7. Validate CRSF channel mapping if using ELRS in the loop.
8. Validate loop timing and sensor timestamps; Gazebo and firmware may run at different rates.
9. Confirm rotor spin directions and thrust curves against the physical drone.

## 12. Primary Source Files

- `README.md`
- `Makefile`
- `PlutoPilot.cpp`, `PlutoPilot.h`
- `src/main/main.cpp`
- `src/main/mw.cpp`
- `src/main/target/PRIMUS_X2_v1/target.h`
- `src/main/config/config.cpp`
- `src/main/API/FC-Data.h`
- `src/main/API/FC-Control.h`
- `src/main/API/Motor.h`
- `src/main/API/RxConfig.h`
- `src/main/API/XRanging.h`
- `src/main/API/Localisation.h`
- `src/main/API-Src/FC-Data-Sensors.cpp`
- `src/main/API-Src/FC-Data-Estimate.cpp`
- `src/main/API-Src/XRanging.cpp`
- `src/main/API-Src/RxConfig.cpp`
- `src/main/flight/imu.cpp`
- `src/main/flight/mixer.cpp`
- `src/main/flight/opticflow.cpp`
- `src/main/sensors/initialisation.cpp`
- `src/main/sensors/acceleration.cpp`
- `src/main/sensors/gyro.cpp`
- `src/main/sensors/compass.cpp`
- `src/main/sensors/barometer.cpp`
- `src/main/sensors/boardalignment.cpp`
- `src/main/drivers/accgyro_icm20948.cpp`
- `src/main/drivers/compass_ak09916.cpp`
- `src/main/drivers/barometer_icp10111.cpp`
- `src/main/drivers/ranging_vl53l0x.cpp`
- `src/main/drivers/timer.cpp`
- `src/main/drivers/pwm_mapping.cpp`
- `src/main/rx/crsf.c`
- `lib/main/VL53L0X_API/`
- `lib/main/VL53L1X_API/`
- `graphify-out/GRAPH_REPORT.md`

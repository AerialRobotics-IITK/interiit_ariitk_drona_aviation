# magis_fusion design: a PX4-ekf2-style EKF for the Pluto swarm

The filter estimates, for each drone, the position, velocity, attitude (roll / pitch / yaw) and body rates from:
- the IMU telemetry of the flight controller;
- one overhead camera (ArUco markers);
- a downward ToF;
- optionally, the flight controller's own attitude and its barometer.

It follows PX4's `ekf2` block by block. The PX4 file for each block is named below.

## 1. Frames and conventions

| | |
|---|---|
| World | ENU (x east, y north, z up), origin on the floor at the room centre (the camera calibration's origin) |
| Body | FLU (`base_link`, REP-103) |
| Attitude | `q` rotates body vectors into the world: `v_w = R(q) v_b` (Hamilton, `Eigen::Quaterniond`) |
| Euler | ZYX: roll + = right side down, pitch + = nose down, yaw + = counter-clockwise, 0 = east |
| Attitude error | **global** (world frame) rotation vector, as in ekf2 `derivation.py`: `q_true = Exp(dθ) ⊗ q` |
| Gravity | `(0, 0, -9.80665)`; an accelerometer at rest reads `+9.81` on body z |

PX4 works in NED / FRD. Every formula below is the same physics in ENU / FLU; only signs change.

## 2. Sensors: what arrives, how fast, how good

| Sensor | Topic | Rate | Time used by the filter | Error (sim, measured vs Gazebo) | Error (real, datasheet / the magis_aruco real-camera recording) |
|---|---|---|---|---|---|
| Gyro (ICM-20948, ±2000 dps, raw `gyroADC`) | `/droneK/magisros/imu/data` | 25–100 Hz (`imu_rate`) | magisros arrival − `imu.delay` | 0.011 rad/s per sample, no delay | noise 0.015 dps/√Hz; motor vibration dominates in flight |
| Accel (`accSmooth`/8, EMA factor 8) | same | same | same | 0.07 m/s² (x, y), 0.27 (z) | 230 µg/√Hz + vibration; offset ±50 mg |
| FC attitude (`MSP_ATTITUDE`, 0.1°) | `/droneK/magisros/attitude` | 25 Hz | arrival − `fc_attitude.delay` | 0.15° RMS | complementary filter: leans under sustained acceleration |
| Camera, raw PnP of the marker centre | `/camC/markers` → PnP in the node | ~30 fps | exposure stamp | 1.3 / 1.3 / 6.5 mm; 24 ms median latency, 35 ms p95, rare 0.3–0.6 s stalls | 1.5 / 2.5 / 17 mm at rest, 30–90 mm z bias, 122 ms latency, 7–34 % frames lost in fast motion |
| Camera, the magis_aruco EKF (cascade input) | `/droneK/odom_in` | 100 Hz | its stamp ("now") | see RESULTS.md | – |
| ToF (VL53L1X, simulated) | `/droneK/magisros/tof` | 30 Hz | arrival − `tof.delay` | 5 mm (sim model) | ~5 mm + 0.5 % at a 33 ms timing budget, 27° cone |
| Baro (`MSP_ALTITUDE`) | `/droneK/magisros/altitude` | 20 Hz | arrival − `baro.delay` | – (off by default) | drifts with temperature and prop wash |

## 3. State

- **Nominal:** `q, v, p, bg, ba, bzc, bbaro`:
  - gyro bias `bg`, accelerometer bias `ba`;
  - camera z bias `bzc`, only while the ToF is valid;
  - baro offset `bbaro`.
- **Error state (17):** `[dθ(3), dv(3), dp(3), dbg(3), dba(3), dbzc, dbbaro]`, with covariance `P` (17×17).

PX4 has 24 states (plus wind, magnetic field and terrain). The Pluto has no use for those indoors.

## 4. Prediction (ekf2 `predictState` / `predictCovariance`)

magisros delivers IMU **snapshots** (not PX4's integrated delta angles). Between two samples the rates are linearly
interpolated. Each step `[ta, tb]` (split at every IMU sample and measurement time) uses the midpoint:

```
ω = (g(ta) + g(tb))/2 − bg          f = (a(ta) + a(tb))/2 − ba
a_w = R(q ⊗ Exp(ω dt/2)) f + g_w
p ← p + v dt + ½ a_w dt²            v ← v + a_w dt            q ← q ⊗ Exp(ω dt)
```

Error-state transition `F = I + A dt` (global attitude error):

```
d dθ/d dbg = −R dt      d dv/d dθ = −[R f]× dt      d dv/d dba = −R dt      d dp/d dv = I dt   (+ second-order terms)
```

Process noise, PX4 convention (per-sample σ): `var = (σ dt_imu)²` per IMU step. It is written as a density,
`σ² dt_imu · dt`, so a step split by a measurement time adds the same total. The bias random walks are `σ_b² dt`.

## 5. Updates (ekf2 `fuse()`)

All updates share one generic step:
- `S = H P Hᵀ + R`;
- a per-axis **test ratio** `ν_i² / (γ² S_ii)`: any axis above 1 rejects the measurement and is counted;
- `K = P Hᵀ S⁻¹`, with the rows of **inhibited** states zeroed;
- the **Joseph form** `P = (I−KH) P (I−KH)ᵀ + K R Kᵀ`;
- the error is injected: `q ← Exp(dθ) ⊗ q`, …, biases clamped to their limits.

| Measurement | h(x) | Notes |
|---|---|---|
| Camera position | `p + R(q)(0,0,dz) + (0,0,bzc)` | raw PnP measures the **marker centre** (`dz` = 32 mm), so the lever arm goes through the filter's attitude. xy and z are fused separately, like ekf2 EV, so a z outlier does not cost xy. R = max(PnP covariance, floor). |
| Camera yaw | `yaw(q)` | the only absolute yaw; a 3σ gate rejects the 180° ArUco flips |
| Camera velocity (cascade only) | `v` | the magis_aruco world-frame velocity |
| FC roll, pitch | `roll(q)`, `pitch(q)` | the FC's 1 kHz complementary filter, σ 0.02 rad |
| Gravity (off by default) | `Rᵀ(0,0,g) + ba` | PX4 `EKF2_IMU_CTRL` bit 2, only while `‖f‖ ≈ g` |
| ToF | `(p_z + (R m)_z − z_floor) / (R e_z)_z` | range along the tilted body axis; 3σ gate (a drone flying underneath gives a sudden short range) |
| Baro (off by default) | `p_z + bbaro` | offset initialised from the first reading |

The Jacobians of the angle-valued and ToF measurements with respect to `dθ` use central differences (exact up to
1e-6). The others are analytic.

**Inhibition** (ekf2 `_accel_bias_inhibit`, height-reference logic): a state that is not observable keeps its value
and has no covariance. `bzc` is active only while a ToF reading was fused within `tof.valid_timeout`; `bbaro` only
once the baro is initialised.

## 6. Time: delayed horizon, adaptive delay, output at "now"

- **Delayed horizon** (ekf2 `imu_delayed`): the filter runs at `t_h = now − horizon`. Every measurement is queued
  with its measurement time, and fused in time order exactly at that time, because the prediction is split there.
  A measurement older than `t_h` when it arrives is *late*: it is dropped and counted, as in ekf2.
- **Adaptive horizon** (not in PX4):
  - PX4 uses a fixed `EKF2_DELAY`;
  - here `horizon = quantile_95(camera arrival − exposure) + 5 ms`, clamped to `[the telemetry delays, 0.25 s]`.
  - **Why:** everything after the horizon is IMU dead reckoning, and the camera latency differs between sim
    (~25 ms) and the real camera (~120 ms). RESULTS.md shows a 3D error of 4.7 mm at 0.04 s versus 7.1 mm at 0.15 s.
- **Output at "now"** (`filter.output_mode`):
  - `reintegrate` (default): the horizon state integrated over the buffered IMU samples to now, on every output.
    This is exactly the EKF's own prediction.
  - `predictor`: ekf2's output predictor (`output_predictor.cpp`, Khosravian et al. 2015). It is a complementary
    filter at now, with time constants `tau_vel` / `tau_pos` and an attitude gain of `0.5 dt / delay`.
  - The two halved / doubled the error in the replays (RESULTS.md). PX4 uses the predictor because a flight
    controller cannot afford the re-integration; a PC can.

## 7. Lifecycle and safety (MoM: never fly without reliable position feedback)

```
INIT --(first camera frame + init_samples IMU, |f| ≈ g)--> TRACKING
TRACKING --(no camera > coast_warn = 0.2 s)--> COASTING   (still published, IMU bridges, diagnostics WARN)
COASTING --(no camera > coast_time = 0.5 s)--> LOST       (output STOPS -> magis_swarm_control odom timeout 0.3 s -> land)
LOST --(camera again)--> TRACKING                         (position + velocity reset to the camera, biases kept)
any --(no IMU > imu.timeout)--> LOST
```

Initialisation is ekf2's `initialiseTilt`:
- roll and pitch from the averaged accelerometer;
- yaw and position from the camera, with the lever arm removed.

## 8. The two modes the task asks to compare

| Mode | Camera input | Why it can be better | Why it can be worse |
|---|---|---|---|
| **px4** (PX4-only) | per-frame PnP (`camera/pnp_camera`) | independent measurements with honest time (exposure) and covariance: exactly what an EKF assumes | must reject the PnP outliers itself (gates) |
| **cascade** | the magis_aruco `odom_in` | already smooth, has velocity | samples are time-correlated (filtered twice, over-confident), stamped "now" (latency hidden by its prediction), inherits its track losses |

## 9. Fault injection (faults/fault_injector)

The fault injector sits between the inputs and the filter, identically in the node (`faults.yaml`, started by a
message on `/ekf2/fault_start`) and in the replay (`--fault-t0`). Per sensor it can apply:
- dropout windows;
- turning the sensor off for good;
- extra noise;
- outliers;
- bias steps;
- extra delay. For telemetry this is an **unmodelled** delay: the arrival stamp moves too.

On top of that: 180° yaw flips and a slower IMU link (decimation). `config/fault_scenarios.yaml` lists the
24-scenario campaign; the results are in RESULTS.md.

## 10. What is not done / next steps for the real drone

1. ToF on the real drone:
   - enable `LASER_TOF_L1x` in the firmware;
   - fix the VL53L1X timing budget and the interrupt clear;
   - send the range over `MSP_SONAR_ALTITUDE`;
   - add a magisros ToF plugin and the SITL range.
2. Measure the real Wi-Fi telemetry delay (MSP round trip / 2) and set `imu.delay`, `fc_attitude.delay` and
   `tof.delay` in a real-drone `profile` YAML.
3. Record a real flight with `ekf2_recorder`, then tune with `ekf2_tune.py` against the mocap-vs-camera data
   (task points 1–2).

# Two-camera ArUco tracking + EKF for the Pluto drones

**Design report and implementation plan.** Covers the simulation, Gazebo (ROS 2 Foxy, pre-Isaac baseline) and the real build with two Logitech C920x webcams.

| | |
|---|---|
| Room | 5 m (x, breadth) × 5 m (y, camera to camera) × 4 m (z, ceiling) |
| Flight envelope | z = 1.0 m nominal, 0.4 – 1.6 m, ≥ 0.5 m from the walls |
| Cameras | 2 × Logitech C920x HD Pro, 1920×1080 @ 30 fps, MJPEG |
| Marker | ArUco `DICT_4X4_50`, 3 / 4 / 5 cm (black-border side), one per drone, id = drone number |
| Software baseline | ROS 2 Foxy + Gazebo Classic 11.11 in `magis-sim:foxy`, files as of commit `3d86e99` (before the Humble / Isaac ROS / AprilTag work) |
| Simulation | [`ekf_sim.py`](ekf_sim.py): numbers and graphs in this report come from it ([results/](results/)) |
| Layout update | **Section 10**: the cameras moved from the walls to the ceiling (straight down), after the first Gazebo runs. Numbers in sections 0 to 8 are for the wall layout |
| Implementation | **Built**: `src/magis_aruco` (+ `magis_aruco_msgs`, Gazebo cameras and markers in `magis_gazebo`). How to run it: [`src/magis_aruco/README.md`](../src/magis_aruco/README.md). What differs from the plan below: section 9 |

---

## 0. Summary

**Recommendation:**
* Keep the brief's camera positions: top centre of the two facing walls at (b/2, 0, 4) and (b/2, 5, 4).
* **Pitch them 65° down instead of 58°.**
* Put a **5 cm `DICT_4X4_50` marker** on each drone.
* Fuse with the **TIGHT+X EKF**: corner pixels + online camera-rotation correction + tilt from acceleration.

What the simulation predicts for that setup:

| Metric (5 cm, wall cameras at 65°, C920x) | Value |
|---|---|
| Availability (publishable odometry) over the flight envelope | **98.6 %** |
| 3-D position RMSE (6 Monte-Carlo runs) | **27.1 ± 2.1 mm** (p95 ≈ 53 mm) |
| … where both cameras see the marker / only one | 11 mm / 30 mm |
| Yaw / tilt RMSE | 1.1° / 1.7° |
| Velocity RMSE | 0.11 m/s |
| Real-time error at the controller (100 ms latency, predicted forward) | 36 mm (53 mm without the prediction) |
| Filter consistency (NEES, ideal 3) | 3.8–6 (slightly optimistic, see §4.4) |

Marker size decides more than anything else:

| Marker | Verdict |
|---|---|
| **3 cm** | **Not viable** with C920s at 4 m: at best 55 % of the flight volume is visible and almost never by both cameras |
| **4 cm** | **Works with a margin**: 94 % availability, about 40 mm RMSE, but a single camera almost all the time (both cameras see only 1 % of the volume) |
| **5 cm** | **Recommended**: the smallest size that gives real two-camera fusion over the room centre |

Fusing corner pixels instead of PnP poses halves the error (27 vs 57 mm at 5 cm). Hand-tuned PnP fusion is about 5× worse.

The biggest real-world unknowns are measured in Phase 0 (§6.9), *before* anything is mounted: the pixels per bit cell the C920 really needs to decode, its latency, and the exposure the lighting allows. The simulation's detection limit (2 px per cell) is the main assumption; at 2.5 px/cell a 5 cm marker behaves like the 4 cm row above (§4.7).

---

## 1. What changed compared with the original brief

The brief (two wall cameras pitched at the floor centre, a solvePnP pose from each camera, fused in an EKF) is a sound start. The simulation showed that five changes matter:

| # | Brief | This design | Why (evidence) |
|---|---|---|---|
| 1 | Each camera runs `solvePnP`, then the EKF fuses the two poses | **The EKF fuses the 4 raw corner pixels of each detection** (tightly coupled: h(x) projects the marker model into the camera) | Single-view PnP of a 3–5 cm marker is poor in depth and flips between IPPE's two solutions. Fusing pixels gives the EKF the right anisotropic uncertainty for free. PnP fusion with a Jacobian covariance is **1.7–2.1× worse** at every marker size, and with a hand-tuned R **4–5× worse** (§4.3). |
| 2 | Roll, pitch and yaw are all filter states | **State = position, velocity, acceleration, yaw, yaw rate.** Tilt is computed from acceleration (thrust axis ∥ a + g) | A small flat marker barely constrains tilt. In testing, a free-attitude filter fell into the wrong pose and diverged: 64° tilt error, 36 % of updates rejected. Quadrotor physics fixes tilt from acceleration. |
| 3 | Camera extrinsics are fixed, known values | **The EKF also estimates a small rotation correction for each camera** (TIGHT+X) | 0.2° of camera rotation moves every corner by 4–5 px at 1080p. Without the correction the filter is inconsistent (NEES 100–320 against an ideal of 3) and the error is up to 1.6× larger (§4.3, 4.4). |
| 4 | Pitch θ = arctan(2h/w) (axes meet at the floor centre) | **Pitch chosen by a coverage optimiser** for the real marker, lens and flight envelope | The brief's formulas are correct for their assumptions (checked in §8), but they assume visibility is limited by FOV and a 25° skew angle. With 3–5 cm markers the binding limit is **marker size in pixels**, i.e. range. |
| 5 | Not covered | **Latency compensation, rolling-shutter time-stamping, a confidence-gated output, IPPE disambiguation** | The C920 has about 100 ms latency. Publishing the stale pose costs up to 1.5× in real-time error (§4.6). Without the gating, re-acquisition after a gap emitted 0.3 m errors flagged as valid (§4.3). |

The marker-size question has a hard answer. With a C920 at 4 m, **3 cm markers cannot cover this room**, 4 cm covers it with mostly one camera at a time, and 5 cm is the smallest size that gives real two-camera fusion. Details in §4.2.

---

## 2. Hardware facts used (Logitech C920x)

| Item | Value | Source / how to verify |
|---|---|---|
| Resolution / rate | 1920×1080 @ 30 fps; also 1280×720 @ 30 | `v4l2-ctl -d /dev/videoN --list-formats-ext` |
| Pixel format | **MJPEG required for 1080p30.** YUYV 1080p runs at about 5 fps over USB 2.0 | same command |
| Field of view | 78° diagonal → HFOV ≈ 70.4°, VFOV ≈ 43.3° | Logitech spec. fx = 1101.5 px / tan 39° ≈ **1360 px** (nominal) |
| Lens | Fixed glass, **autofocus** (the focus motor changes the intrinsics) | Autofocus must be locked off. Calibrate at the locked focus |
| Shutter | Rolling shutter. Readout ≈ 30 ms per 1080p frame (assumed in sim) | Measure: film a fast-moving vertical edge |
| Exposure | Manual exposure in 100 µs units (`exposure_time_absolute`, or `exposure_absolute` on older kernels) | `v4l2-ctl -l` |
| Latency | ≈ 100 ms exposure → frame in user space (assumed in sim, typical for UVC webcams) | **Measure (Phase 0)**: film a monitor showing a ms clock, compare |
| Interface | USB 2.0 UVC; passive cable ≤ 5 m | Use an **active** USB extension for a 4 m mount + cable run |

Software facts verified **inside the local `magis-sim:foxy` image** (not assumed):

| Item | Found |
|---|---|
| OpenCV | 4.2.0, `cv2.aruco` present, **old API** (`cv2.aruco.Dictionary_get`, `DetectorParameters_create`, `detectMarkers`, `drawMarker`); `SOLVEPNP_IPPE_SQUARE` present; built with V4L2 + GStreamer + FFMPEG |
| numpy | 1.17.4 (Python 3.8: no `X \| None` runtime syntax in node code) |
| ROS packages installed | `cv_bridge` 3.0.7, `image_transport` 2.4.0, `camera_info_manager` 2.4.0 |
| Missing (to add) | `v4l-utils` (`v4l2-ctl`), `ros-foxy-camera-calibration` (checkerboard calibrator) |
| Gazebo | 11.11.0; `libgazebo_ros_camera.so` and `libgazebo_ros_p3d.so` present |

---

## 3. The simulation ([`ekf_sim.py`](ekf_sim.py))

All scenario values sit in one block at the top of the file (`ROOM_B/W/H`, `Z_DRONE`, `Z_SPAN`, camera, marker, timing) and can also be set on the command line.

```bash
python3 ekf_sim.py                         # default: 4 cm, wall layout, optimal pitch, plots + ablation
python3 ekf_sim.py --marker 0.05 --mc 6    # 5 cm + 6 Monte-Carlo runs
python3 ekf_sim.py --study 3               # marker size x layout study, 3 seeds each
python3 ekf_sim.py --layout ceiling --ceil-axis x --angle optimal
python3 ekf_sim.py --b 5 --w 5 --h 4 --z-drone 1.0 --latency 0.12 --exposure 0.004 --px-per-cell 2.5
```

What it models:

* **Geometry.** Pinhole C920 (fx = 1360 px, 1920×1080); two cameras on opposite walls at (b/2, 0, h) and (b/2, w, h), or on the ceiling. The marker sits 32 mm above the body origin with its top edge toward the nose (the same pose as in the Gazebo model).
* **Detection.** All four corners must be in frame; the line of sight must be ≥ 25° above the marker plane; the shortest projected edge must be ≥ (4 + 2 cells) × **2 px/cell = 12 px** (and above `minMarkerPerimeterRate`). Detection also fails if motion blur exceeds one bit cell.
* **Imperfections.** Corner noise 0.5 px, plus blur-induced noise. Rolling shutter (each corner taken at its own row time). 5 ms exposure. 100 ± 5 ms latency. 5 % random dropouts, 1 % corner outliers. Unsynchronised shutters (cam2 half a frame late). Extrinsic calibration error of 0.2° per axis and 5 mm.
* **Truth.** A 90 s Lissajous flight over the room. Altitude 1.0 ± 0.6 m, yaw spinning. Attitude follows the thrust direction, as on a real quadrotor.
* **Four filters on the identical measurement stream:**
  * **TIGHT+X** (recommended): corner-pixel EKF plus online camera-rotation correction.
  * **TIGHT**: corner-pixel EKF with fixed extrinsics.
  * **LOOSE-J**: per-camera PnP → [p, yaw], with R from the PnP Jacobian.
  * **LOOSE-F**: PnP with a fixed hand-tuned R.
* **Outputs.** Metrics, `results_summary.txt` and the graphs below.

Metrics are computed only over samples where the filter reports **tracking** (output publishable), after a 2 s start-up. **Availability** is the share of all camera frames during which the output is publishable.

### EKF design (identical to what the ROS node will run)

* **State** `x = [p(3), v(3), a(3), ψ, ψ̇]` in the world frame (ENU), plus `δθ_cam1(3), δθ_cam2(3)` (TIGHT+X).
* **Process model.** Constant acceleration with white jerk (σ_j = 4 m/s³/√Hz). Yaw: white angular acceleration (3 rad/s²/√Hz). Camera corrections: random walk, 0.01°/√s.
* **Attitude.** `R_wb = R(a + g, ψ)`: body z along the thrust, heading ψ. Roll and pitch are outputs, not states.
* **Measurement.** For each detection, the 8 corner pixels. `h(x)` projects `p + R_wb·c_i` (with c_i the marker corners in the body frame) through `Exp(δθ_k)·R_wc,k`. R = (0.6 px)²·I₈ (TIGHT+X), or (0.8 px)²·I₈ (others, which absorbs calibration error).
* **Updates** are sequential per camera at each detection's own time stamp. No camera synchronisation is needed.
* **Robustness**
  * χ² gate at 99.9 % (8 dof → 26.1).
  * Re-initialise after 15 consecutive rejections, or after 1 s without updates.
  * Re-initialisation uses PnP with the IPPE solution closest to level, and a PnP-Jacobian covariance.
  * While coasting, velocity and acceleration decay toward zero (τ = 0.7 s).
* **Output gating.** Publish only when *all* of these hold:
  * an update was accepted within the last 0.3 s
  * at least 3 updates have been accepted since the last (re)initialisation
  * the largest position σ is ≤ 10 cm
* **Real-time output.** Predict the state forward from the exposure time to "now" (`p + vL + ½aL²`).

---

## 4. Simulation results

All runs: room 5×5×4 m, flight z = 1.0 ± 0.6 m (90 s, speeds up to about 0.6 m/s, yaw spinning), C920x at 1080p30 and 100 ms latency, 0.2° / 5 mm extrinsic error. Raw logs and summaries are in [results/](results/): `marker_3cm/`, `marker_4cm/`, `marker_5cm/` (full graph set each) and `study/`.

### 4.1 Coverage and camera pitch

![coverage](results/marker_5cm/fig_coverage.png)

Share of the flight volume where a level marker is detectable (FOV + 25° skew + minimum size):

| Layout (pitch / tilt) | 3 cm: ≥1 / both | 4 cm: ≥1 / both | 5 cm: ≥1 / both |
|---|---|---|---|
| wall, brief's dead centre (58°) | 25 / 0 % | 66 / 1 % | 78 / 21 % |
| wall, aim at z = 1 m (50°) | 18 / 0 % | 50 / 1 % | 61 / 19 % |
| **wall, optimised (65–70°)** | 33 / 0 % | **80 / 1 %** | **90 / 16 %** |
| ceiling, nadir (cameras at y = 1.25 / 3.75 m) | 59 / 1 % | 81 / 2 % | 81 / 2 % |
| ceiling, optimised inward tilt | 55 / 1 % | 79 / 8 % | 70 / 33 % |

* With these marker sizes the binding constraint is **range** (marker edge ≥ 12 px), not FOV and not the 25° skew limit. Per §8, the skew limit never binds in a 5 m room.
* A steeper pitch (65°) brings each camera's sharp region closer, so more of the room has ≥ 12 px markers. That buys 12 points of single-camera coverage over the brief's 58°, at the cost of some overlap.
* Ceiling cameras see straight down onto the marker (no foreshortening) and overlap more, but cover less of the volume.

### 4.2 Design study: marker size × layout (filters run, 3 seeds each, 60 s)

![study](results/study/fig_study.png)

| Marker | Layout | Volume ≥1 / both | Availability | TIGHT+X RMSE | TIGHT+X p95 | LOOSE-J RMSE |
|---|---|---|---|---|---|---|
| 3 cm | wall | 33 / 0 % | 20 % | 54 mm | 98 mm | 90 mm |
| 3 cm | ceiling, long axis x | 55 / 1 % | 69 % | 47 mm | 89 mm | 79 mm |
| 3 cm | ceiling, long axis y | 34 / 8 % | 37 % | 44 mm | 90 mm | 70 mm |
| 4 cm | wall | 80 / 1 % | 94 % | 38 mm | 72 mm | 68 mm |
| 4 cm | ceiling, long axis x | 79 / 8 % | 78 % | 38 mm | 77 mm | 65 mm |
| 4 cm | ceiling, long axis y | 52 / 33 % | 45 % | 19 mm | 29 mm | 40 mm |
| **5 cm** | **wall** | **90 / 16 %** | **98 %** | **27 mm** | **52 mm** | 54 mm |
| 5 cm | ceiling, long axis x | 70 / 33 % | 95 % | 25 mm | 56 mm | 49 mm |
| 5 cm | ceiling, long axis y | 56 / 44 % | 48 % | 21 mm | 40 mm | 35 mm |

What this shows:

* **Accuracy follows two-camera overlap; availability follows single-camera coverage.** The ceiling/y layout is the most accurate but loses the drone about half the time, so it is not usable as the only odometry source.
* **The wall layout at 65° with 5 cm is the best compromise** (98 % / 27 mm). The ceiling/x layout tilted 28° inward is equivalent (95 % / 25 mm): use it if mounting on the ceiling is easier than on the walls.
* **3 cm fails in every layout**: availability ≤ 69 %, and when visible it is mostly one camera at a time.
* TIGHT+X beats PnP fusion (LOOSE-J) in every one of the 9 cells, by 1.7–2.1×.

### 4.3 Accuracy per marker size (wall, optimised pitch; seed 7, plus 6 Monte-Carlo runs)

| | 3 cm (70°) | 4 cm (65°) | **5 cm (65°)** |
|---|---|---|---|
| detections / camera frames | 6 % | 44 % | 63 % |
| availability | 13 % | 89 % | **98.6 %** |
| TIGHT+X position RMSE (seed 7) | 55.7 mm | 38.0 mm | **25.6 mm** |
| TIGHT+X p95 / max | 112 / 177 mm | 74 / 133 mm | 53 / 105 mm |
| RMSE with 2 cameras / 1 camera | – / 56 mm | 11 / 39 mm | **11 / 30 mm** |
| per axis x / y / z | 22 / 18 / 48 mm | 16 / 17 / 30 mm | 11 / 11 / 21 mm |
| yaw / tilt RMSE | 1.6° / 2.2° | 1.4° / 1.9° | 1.1° / 1.7° |
| velocity RMSE | 0.22 m/s | 0.15 m/s | 0.11 m/s |
| **Monte-Carlo TIGHT+X** | 56 ± 4 mm | 43 ± 3 mm | **27 ± 2 mm** |
| Monte-Carlo TIGHT / LOOSE-J / LOOSE-F | 53 / 98 / 220 mm | 48 / 72 / 189 mm | 42 / 57 / 129 mm |

* **z is always the worst axis.** It is the depth direction for cameras looking down at 65°. A single camera's depth along its ray is the weak direction, which is why one-camera periods are 2–3× worse than two-camera periods.
* **Bug found and fixed by the simulation.** The first version re-initialised after a gap from one PnP solution and flagged itself as tracking at once. Single-view PnP of a 4 cm marker can be 0.2–0.3 m off along the ray, and some runs showed 0.3–1.6 m RMSE. Three changes brought the worst case from 324 mm to 20 mm with no published sample above 0.2 m:
  * IPPE solution chosen by levelness
  * PnP-Jacobian initial covariance
  * publish only after 3 updates and with position σ < 10 cm

  The ROS node must keep all three.

![errors](results/marker_5cm/fig_errors.png)

![error statistics](results/marker_5cm/fig_error_stats.png)

![trajectory](results/marker_5cm/fig_trajectory.png)

### 4.4 Filter consistency (does the covariance tell the truth?)

![consistency](results/marker_5cm/fig_consistency.png)

![monte carlo](results/marker_5cm/fig_montecarlo.png)

* **TIGHT+X**: NEES 3.8 (seed 7) and 6.0 (Monte-Carlo mean) against an ideal of 3. It is optimistic by a factor of about 1.4 in σ, which is acceptable. The remaining part comes from the unmodelled camera *translation* error (5 mm) and the lever arm's sensitivity to tilt error. For deployment: inflate `r_px_x` 0.6 → 0.8 px if the real NEES (sim: against Gazebo truth) stays above 5. NIS/dof = 0.6, so the pixel noise model itself is conservative.
* **TIGHT** (no extrinsic correction): NEES 100–320, and up to 26 % of updates gated out. The two cameras disagree by their calibration error and the filter cannot explain it.
* **LOOSE-J / LOOSE-F**: NEES 15–110. The PnP covariance does not capture IPPE flips or the extrinsic error.

### 4.5 Online camera-rotation correction

![extrinsics](results/marker_5cm/fig_extrinsics.png)

* With 5 cm markers (both cameras regularly see the drone), cam2's 0.286° calibration error is reduced to **0.06°**, and cam1 stays at its small 0.08° error.
* The common rotation of both cameras is not observable (the world frame is defined by the cameras); its prior keeps it bounded.
* With 3 cm markers there is no overlap, so the correction cannot converge (0.13 → 0.33°), and TIGHT is then as good as TIGHT+X.
* Raising the calibration error to 0.5° costs only 2.4 mm at 5 cm (ablation below).

### 4.6 Latency, exposure, rolling shutter: what matters (ablation, 5 cm)

![latency](results/marker_5cm/fig_latency.png)

![ablation](results/marker_5cm/fig_ablation.png)

| Change from baseline (5 cm, TIGHT+X) | Position RMSE | Real-time RMSE | Availability |
|---|---|---|---|
| baseline | 25.6 mm | 35.7 mm | 98.6 % |
| no rolling-shutter row stamp | 26.1 | 35.8 | 98.6 % |
| **auto exposure (20 ms)** | **46.7** | **65.7** | **52 %** |
| corner noise 1.0 px instead of 0.5 | 57.0 | 75.2 | 98.6 % |
| extrinsic error 0.5° | 28.0 | 37.3 | 98.6 % |
| latency 200 ms | 25.6 | 50.7 | 98.6 % |
| 2× faster flight | 27.1 | 40.4 | 97.6 % |
| filter ignores the 32 mm marker height | 37.5 | 47.8 | 98.6 % |

* **Exposure is the biggest controllable factor.** At 20 ms (what auto exposure picks indoors) blur exceeds a bit cell and half the detections disappear. With 5 ms the median blur is 0.65 px (p95 1.0 px).
* **Corner quality matters linearly.** Doubling corner noise doubles the error, so sub-pixel refinement, focus and matte markers are worth the effort.
* **Latency does not hurt the estimate but hurts what the controller gets.** Predicting forward reduces the real-time error from 53 to 36 mm at 100 ms. Every extra 100 ms costs about 15 mm.
* **Rolling-shutter re-stamping is a small gain (2 %)** at these speeds. Keep it (it is free), but it is not critical.
* **The marker's height above the CoM must be in the model.** Ignoring 32 mm costs 12 mm RMSE and wrecks consistency (NEES 18), because the lever arm couples with tilt.

### 4.7 How sure is the detection limit? (sensitivity)

![detection sensitivity](results/study/fig_detect_sensitivity.png)

* The simulation assumes the detector decodes a 4×4 marker at **2 px per bit cell** (12 px edge).
* If the real C920 + MJPEG + blur needs **2.5 px/cell**, a 5 cm marker behaves like a 4 cm one at 2 px/cell: 80 % coverage, no overlap. At 3 px/cell even 5 cm drops to about 50 %.
* This curve is the most important thing for Phase 0 to pin down. If the bench test shows > 2.5 px/cell, the fixes are, in order:
  1. a bigger marker (6 cm: 4×4 cells of 10 mm)
  2. lower camera mounting (e.g. 3 m: shorter range)
  3. a third or fourth camera
  4. a longer-focal-length camera instead of the C920

### 4.8 Accuracy map (single-frame Cramér-Rao bound, 5 cm, wall 65°)

![crlb](results/marker_5cm/fig_crlb.png)

The best achievable position σ from **one frame per camera** (position + yaw, tilt known as in the EKF), across the room at three altitudes:

* **Where both cameras see the marker** (the centre band at z ≤ 1 m): about **1 mm**. Opposing views triangulate: each camera's weak depth direction is the other camera's strong lateral direction.
* **Where only one camera sees it:** 30–100 mm per frame (median 45–72 mm). Depth along a single ray comes only from the apparent size of a 5 cm marker.
* The EKF's 11 mm / 30 mm (two / one camera, §4.3) sit between these bounds. Time-averaging pulls single-camera errors down. Calibration error and dynamics hold two-camera errors above the 1 mm bound.

This is why **adding overlap (more cameras, §7) is the most effective upgrade**.

### 4.9 What the simulation does **not** model

* real image formation (MJPEG artefacts, defocus, vignetting, glare)
* lens-distortion residuals
* marker flatness
* prop-wash vibration of the marker plate
* the drone's controller reacting to its own odometry
* lighting flicker
* camera translation is not estimated online

Phases 0, 4 and 5 (§6.9) exist to check exactly these: the sim numbers are targets, not guarantees.

---

## 5. Recommended setup

| Item | Choice |
|---|---|
| Cameras | 2 × C920x at the **top centre of the two facing walls**: world (0, −2.5, 4.0) facing +y and (0, +2.5, 4.0) facing −y. **Pitch 65° down** (re-run `ekf_sim.py` with your measured room if it differs: the optimiser prints the pitch) |
| Alternative | Ceiling mount at (0, ±1.25, 4.0), long image axis along x, tilted 28° inward: same accuracy (25 mm, 95 %), more overlap. Choose by what is easier to mount rigidly |
| Mode | 1920×1080 MJPEG @ 30 fps, manual exposure 3–5 ms, focus locked, gain up, flicker-free lighting ≥ 500 lux |
| Marker | **5 cm `DICT_4X4_50`** (black border), ids 1..10 = drone 1..10. Plate 6.7 cm with a white quiet zone, matte, flat, centred, top edge to the nose, 32 mm above the body origin. Ids 40–43 reserved for floor reference markers |
| Fallback marker | 4 cm if 5 cm does not fit or upsets the drone: expect ~40 mm and single-camera tracking most of the time. **Do not use 3 cm** with this camera and room |
| Estimator | TIGHT+X EKF (§3), output gated, predicted to "now", 100 Hz, `/droneK/odom_in` → `magis_mocap source:=odom` → `/droneK/odom` |
| Expected | ≈ 98 % availability, ≈ 27 mm RMSE (11 mm at the room centre), 1° yaw; ≈ 36 mm as seen by the controller |

---

## 6. Implementation plan (ROS 2 Foxy, Gazebo + real C920x)

### 6.1 Baseline and branch

* Start from the **pre-Isaac Foxy tree**: `git switch -c feature/aruco-ekf-foxy 3d86e99`. That is the `magis-sim:foxy` image, Gazebo 11, `magis_mocap`, `magis_control`, with no `magis_apriltag`, Isaac or Humble changes.
* Build and test only in `magis-sim:foxy` (`IMAGE=magis-sim:foxy`). Use `ROS_DOMAIN_ID=41` on the lab network: other groups run this project on domain 0, and foreign `/droneK/...` topics would contaminate the measurements.
* **The integration contract stays as it is.** Everything downstream reads `/droneK/odom` (nav_msgs/Odometry, `world` frame ENU with origin at the room centre, child `droneK/base_link`, twist in the world frame). `take_off`, `cmd_pos` and `magis_control` need no changes.
* **How the new odometry enters.** The EKF publishes `/droneK/odom_in`. The *existing* `magis_mocap` with `source:=odom` re-frames it to `/droneK/odom` and publishes the TF. That source already exists in the Foxy code: no edit to `mocap.py`.

### 6.2 Coordinate frames (fixed conventions)

| Frame | Definition |
|---|---|
| `world` | ENU, origin at the **centre of the room floor**, x along the 5 m breadth, y from cam1's wall toward cam2's wall, z up. Sim coordinates in `ekf_sim.py` (room corner origin) map as `world = sim − (2.5, 2.5, 0)` |
| `camK_link` | Camera body: x forward (optical axis), y left, z up (same as the repo's RealSense convention). cam1 at (0, −2.5, 4.0), rpy = (0, θ, +90°); cam2 at (0, +2.5, 4.0), rpy = (0, θ, −90°); θ > 0 is pitch down |
| `camK_optical` | OpenCV convention (x right, y down, z forward) = `camK_link` · rpy(−90°, 0, −90°) |
| `droneK/base_link` | FLU at the body origin (Gazebo link origin = CoM) |
| `marker_K` | OpenCV marker frame: x right, y toward the **top edge**, z out of the marker. Mounted with the top edge toward the nose, centred, 32 mm above `base_link`: `R_bm = [[0,1,0],[−1,0,0],[0,0,1]]`, `t_bm = (0, 0, 0.032)` |

### 6.3 New packages and files

All new code lives in **new packages**. Changes to old files are small and additive, and each one defaults to the old behaviour.

```
src/magis_aruco_msgs/                 (ament_cmake)
  msg/MarkerCorners.msg               int32 id; float64[8] corners  # TL,TR,BR,BL (u,v), undistorted pinhole px
  msg/MarkerDetections.msg            std_msgs/Header header        # stamp = mid-exposure of the marker rows
                                      uint8 camera_index            # frame_id = camK_optical
                                      float64[4] k                  # fx, fy, cx, cy of the undistorted pinhole model
                                      float32 exposure_s
                                      MarkerCorners[] markers
src/magis_aruco/                      (ament_python)
  magis_aruco/detection.py            pure Python: OpenCV 4.2 / >=4.7 API shim, detector params, sub-pixel corners,
                                      undistortPoints(P=K), rolling-shutter re-stamp, ROI tracking
  magis_aruco/ekf_core.py             pure Python port of ekf_sim.EKF (TIGHT+X), no ROS imports
  magis_aruco/geometry.py             frames, R_bm, attitude_from_acc, extrinsics YAML loader
  magis_aruco/camera_node.py          REAL: V4L2 capture (OpenCV CAP_V4L2, MJPG 1080p30) + UVC controls + detect -> MarkerDetections
  magis_aruco/image_detector_node.py  SIM: subscribes Gazebo image + camera_info -> same detection -> MarkerDetections
  magis_aruco/ekf_node.py             N drones x M cameras -> /droneK/odom_in (+ covariance), diagnostics
  magis_aruco/extrinsics_node.py      (optional) camera pose from floor reference markers -> YAML
  magis_aruco/eval_node.py            SIM: compare /droneK/odom with /droneK/gz/odom, write CSV + plots
  config/cameras_sim.yaml             extrinsics + intrinsics for the Gazebo cameras
  config/cameras_real.yaml            extrinsics (yours) + paths to the intrinsic calibration files
  config/detector.yaml                ArUco detector parameters (6.6)
  config/ekf.yaml                     EKF parameters (section 3, same names as ekf_sim.Config)
  launch/aruco_sim.launch.py          2 image_detector_node + ekf_node (included by sim.launch.py)
  launch/aruco_real.launch.py         2 camera_node + ekf_node + static TFs
  test/                               pytest: detection on rendered images, EKF vs ekf_sim replay, frames
  udev/99-c920.rules                  stable /dev/cam1, /dev/cam2 by serial number
src/magis_gazebo/ (additive)
  models/c920_camera/model.config, model.sdf.xacro       C920 sensor: 1920x1080, hfov 1.2293 rad, 30 Hz, noise
  models/magis_x2/materials/textures/aruco_4x4_50_XX.png ids 0..9 + reference ids 40..43 (generated)
  models/magis_x2/materials/scripts/magis_aruco.material  one unlit material per id
  scripts/make_aruco_textures.py                          cv2.aruco.drawMarker + 1-cell white quiet zone
  worlds/aruco_room.world                                 5 x 5 x 4 m room, walls, ceiling lights, reference markers
```

**Old files touched (all opt-in, defaults unchanged):**

| File (Foxy tree) | Change |
|---|---|
| `magis_gazebo/models/magis_x2/model.sdf.xacro` | xacro args `marker` (0/1, default 0), `marker_id` (−1 = drone number), `marker_size` (m). One `<visual>` **plane** of side `marker_size × 8/6` (marker plus a 1-cell white quiet zone) at z = 0.032, unlit material `Magis/Aruco4x4_<id>`, texture filtering anisotropic. Copy the yaw offset found for the AprilTag plane on the Humble branch (+90°: Gazebo maps the texture rotated) and **verify it against ground truth** (Phase 4 test 4.2) |
| `magis_gazebo/scripts/render_model.py` | pass `marker`, `marker_id`, `marker_size` from `hardware.yaml` (`aruco: {enabled, size, id}`) |
| `magis_gazebo/models/magis_x2/hardware.yaml` | new section `aruco: {enabled: false, size: 0.05, id: null}` |
| `magis_bringup/launch/sim.launch.py` | args `odom_source` (`gazebo` default / `aruco`), `marker_size`, `cam_layout`, `cam_pitch_deg`. When `aruco`: spawn two `c920_camera` models, include `aruco_sim.launch.py`, and start `magis_mocap` with `source:=odom input_topic:=/{name}/odom_in` (still `gazebo` otherwise) |
| `magis_bringup/Makefile` | targets `sim_aruco`, `aruco_real`, `aruco_eval`, `aruco_calib`; variables `MARKER_CM`, `CAM_LAYOUT`, `CAM_PITCH`; `--device /dev/cam1 --device /dev/cam2 --group-add video` for the real targets |
| `magis_bringup/docker/Dockerfile` | `apt install v4l-utils ros-foxy-camera-calibration`. OpenCV 4.2 with aruco is already there: **do not** pip-install `opencv-contrib-python` (it shadows the system cv2 that cv_bridge links against) |
| `real.launch.py` | **no change**: already has `mocap_source` / `mocap_topic`. Use `ARGS="mocap_source:=odom mocap_topic:=/{name}/odom_in"` |

### 6.4 Node specifications

**`camera_node` (real)**, one process per camera, so each MJPEG decode gets its own core

| Parameter | Default | Note |
|---|---|---|
| `device` | `/dev/cam1` | udev symlink by serial (`ATTRS{serial}`), so cam1/cam2 never swap |
| `camera_index` | 1 | |
| `width, height, fps, fourcc` | 1920, 1080, 30, `MJPG` | refuse to start if the driver falls back to YUYV / 5 fps |
| `intrinsics_file` | `~/.magis/cameras/cam1_c920.yaml` | `camera_calibration` output at the locked focus |
| `uvc` | see 6.5 | applied with `v4l2-ctl` at start, read back, logged; fail if not accepted |
| `latency_s` | 0.100 | measured in Phase 0. Stamp = grab time − latency + exposure/2 + row time |
| `roi_tracking` | true | search a window around the last detection (or the EKF prediction); full frame every 10th frame |
| `debug_image_hz` | 2 | downscaled JPEG on `/camK/debug/compressed`. **Never** publish raw 1080p (~190 MB/s per camera over DDS) |

Pipeline per frame:
1. `grab()`, read the clock, `retrieve()`, convert to grey.
2. `detectMarkers` (6.6), keeping ids 1..10 and 40..43.
3. `cornerSubPix`, already done by `CORNER_REFINE_SUBPIX`.
4. `undistortPoints(..., P=K)` → ideal pinhole pixels.
5. Stamp = frame stamp + mean marker row / 1080 × readout.
6. Publish `MarkerDetections`.

**`image_detector_node` (sim)** has the same core. It subscribes `/camK/image_raw` + `camera_info` (Gazebo, no distortion) and can **inject** latency, jitter and pixel noise (params `inject_latency_s`, `inject_sigma_px`) so the real conditions are exercised in sim.

**`ekf_node`**

| Topic | Type | |
|---|---|---|
| in `/cam1/markers`, `/cam2/markers` | `magis_aruco_msgs/MarkerDetections` | best effort, depth 10 |
| in `/droneK/magisros/state` | `magisros_msgs/State` | optional: zero-velocity pseudo-measurement while disarmed (helps the extrinsic correction converge before flight) |
| out `/droneK/odom_in` | `nav_msgs/Odometry` with covariance | **only while tracking** (gating, §3), at `output_rate` = 100 Hz, predicted to `now()` |
| out `/droneK/aruco_ekf/diag` | `diagnostic_msgs/DiagnosticArray` | tracking flag, cameras used, NIS, rejects, re-inits, δθ per camera, position σ |
| out TF (static) | `world → camK_link` | from the extrinsics YAML (for RViz) |

* **Order of updates.** Detections are buffered for `reorder_s` = 20 ms, then fused in time-stamp order. A late message (older than the filter time) is dropped and counted.
* **Drone mapping.** Marker id k ↔ `droneK`, with one EKF instance each. Ids 40..43 are reference markers, never drones.
* **Never** publish coasted estimates on `odom_in`. When tracking is lost, `magis_control`'s existing `odom_timeout` (0.3 s) fires and its failsafe takes over. This matches the simulation's gating.
* **Python 3.8 / numpy 1.17.** Python is fast enough for 60 updates/s × 10 drones. A 17-state numerical Jacobian is about 0.3 ms per update. Port to an analytic Jacobian only if profiling asks for it.

### 6.5 Real camera settings (C920x, per camera, at start-up)

| v4l2 control (newer kernel name / older name) | Value | Why |
|---|---|---|
| `focus_automatic_continuous` / `focus_auto` | 0 | the focus motor changes fx, fy, cx, cy |
| `focus_absolute` | fixed value sharp at 3.5 m (start near 0–10, check with a marker on the floor) | **calibrate at this value**, write it in the YAML |
| `auto_exposure` / `exposure_auto` | 1 (manual) | |
| `exposure_time_absolute` / `exposure_absolute` | 30–50 (3–5 ms) | motion blur ≤ 1 cell at 1 m/s (§4.6: 20 ms halves the availability) |
| `exposure_dynamic_framerate` / `exposure_auto_priority` | 0 | keep 30 fps in low light |
| `gain` | raise until the marker is well exposed | more noise is cheaper than blur |
| `white_balance_automatic` / `white_balance_temperature_auto` | 0 | stable grey levels |
| `power_line_frequency` | 1 (50 Hz) | India mains |
| `sharpness` | test 128 vs lower | over-sharpening halos can shift corners |

Lighting: ≥ 500–1000 lux on the drone tops from **flicker-free (DC-driven) LED panels**. A 3–5 ms exposure under 100 Hz flicker gives frame-to-frame brightness changes and rolling-shutter banding. The marker must be **matte** (laminate or matte print): specular glare from ceiling lights wipes out cells.

Use one USB root port per camera if possible (`lsusb -t`). If you see `No space left on device` with two UVC cameras on one bus, that is the isochronous bandwidth reservation: MJPEG and separate controllers fix it.

### 6.6 ArUco detector parameters (OpenCV 4.2 `DetectorParameters_create()`)

| Parameter | Value | Default | Reason |
|---|---|---|---|
| dictionary | `DICT_4X4_50` | | the fewest cells per side → the longest range. Best possible choice here |
| `minMarkerPerimeterRate` | 0.01 | 0.03 | 0.03 × 1920 = 58 px perimeter would reject every marker beyond ~2 m (sim models 0.01) |
| `maxMarkerPerimeterRate` | 0.5 | 4.0 | markers are always small: fewer false candidates |
| `adaptiveThreshWinSizeMin/Max/Step` | 3 / 23 / 10 | 3 / 23 / 10 | keep; test 3 / 13 / 5 for 3 cm |
| `polygonalApproxAccuracyRate` | 0.05 | 0.03 | small quads have quantised edges |
| `minCornerDistanceRate` | 0.05 | 0.05 | |
| `minDistanceToBorder` | 3 | 3 | |
| `perspectiveRemovePixelPerCell` | 8 | 4 | better bit sampling of tiny markers |
| `perspectiveRemoveIgnoredMarginPerCell` | 0.2 | 0.13 | |
| `errorCorrectionRate` | 0.6 | 0.6 | |
| `cornerRefinementMethod` | `CORNER_REFINE_SUBPIX` | none | sub-pixel corners (σ ≈ 0.3–0.5 px) |
| `cornerRefinementWinSize` | 2 | 5 | **must be smaller than a cell** (2–4 px here). 5 drags corners into the neighbouring cell |
| `cornerRefinementMaxIterations / MinAccuracy` | 50 / 0.01 | 30 / 0.1 | |

### 6.7 Calibration

1. **Intrinsics, per camera, at the locked focus.** `ros2 run camera_calibration cameracalibrator --size 9x6 --square 0.025 image:=/cam1/image_raw`, or OpenCV with a ChArUco board. Use 40–60 views covering the corners of the image. Target: RMS reprojection error ≤ 0.3 px. Save to `~/.magis/cameras/camK_c920.yaml` and record `focus_absolute` in it. Re-calibrate if the focus value changes.
2. **Extrinsics, initial.** Measure each optical centre with a tape or laser (±1 cm) and the pitch with an inclinometer (±0.5°). Write xyz + rpy into `cameras_real.yaml`. This is the "user supplied YAML" style used before.
3. **Extrinsics, refined (recommended).**
   * Lay 4 printed reference markers (`DICT_4X4_50` ids 40–43, 15–20 cm, flat, matte) at surveyed floor points, e.g. (±1.0, ±1.0, 0) m, visible to both cameras.
   * Run `extrinsics_node`: solvePnP on all 16 corners per camera → camera pose → YAML.
   * Target: reference-corner reprojection error < 1 px. The EKF's online correction then removes the remaining ≈ 0.1–0.3° (§4.5).
   * *(Optional tool. The earlier AprilTag work chose a hand-written YAML instead; step 2 alone works but needs the online correction.)*
4. **Marker.** Print with a laser printer and **measure the black-border side with calipers**: printers scale. Put the measured size in `hardware.yaml` / `ekf.yaml`. A 1 % size error is a 1 % range error.

### 6.8 Physical marker on the Pluto

* Plate = marker + 1 cell white quiet zone on each side: 3 cm → 4.0 cm, 4 cm → 5.33 cm, **5 cm → 6.67 cm** square.
* Material: 0.5 mm matte card or a laminated print on 1 mm foam board, ≈ 1–2 g (60 g drone).
* Centred on the shell at 32 mm above the body origin, flat (≤ 1 mm bow), with the marker's top edge toward the nose.
* The props spin at about +15 mm, below the marker, so they do not occlude it from above. Check that the guards (+28 mm) do not shadow it at oblique views.
* The marker plate must not shade the barometer vent. Verify hover thrust after fitting.

### 6.9 Phases, tests and acceptance criteria

| Phase | Work | Done when |
|---|---|---|
| **0. Bench (no ROS)** | v4l2 controls; MJPEG 1080p30 confirmed; **latency** measured (camera filming a ms clock on a monitor); detection range test of printed 3/4/5 cm markers at 1–5 m and 30–90° viewing angles; static corner σ from 300 frames | table of detection range per size → update `MIN_PX_PER_CELL` / `sigma_px` in `ekf_sim.py` and **re-run the study** before buying or mounting anything permanent |
| **1. Intrinsics** | 6.7.1 for both cameras | RMS ≤ 0.3 px, focus locked |
| **2. Messages + detection** | `magis_aruco_msgs`, `detection.py`, `camera_node`, `image_detector_node`; unit tests on synthetic renders (ekf_sim geometry → rendered marker) | corners within 0.3 px of truth on synthetic images; 30 fps sustained per camera at < 50 % of a core |
| **3. EKF node** | port `ekf_core.py` from `ekf_sim.py`; test: replay a recorded `ekf_sim` measurement stream through `ekf_core` | identical estimates (≤ 1e-9) to `ekf_sim` on the same stream; NEES 2–5 |
| **4. Gazebo** | `c920_camera` model, `aruco_room.world`, marker textures, `sim.launch.py odom_source:=aruco`; `make sim_aruco 1 MARKER_CM=5`; `aruco_eval` against `/droneK/gz/odom` | 4.1 detection at the far corners of the flight envelope (if Gazebo's texture filtering blurs a marker the sim says is detectable, note it: sim detection is then *pessimistic*); 4.2 static drone at 9 surveyed points: bias < 10 mm (this also checks the texture yaw offset); 4.3 flight: RMSE within 1.5× of `ekf_sim`'s value for the same layout and marker (§4) |
| **5. Real, static** | mount, extrinsics (6.7.2–3), drone (motors off) at 9 tape-measured floor/stand points at z = 0.4, 1.0, 1.6 m | mean error < 3 cm, yaw < 2°, tracking flag correct |
| **6. Real, flight** | `make real FCU=... ARGS="mocap_source:=odom mocap_topic:=/{name}/odom_in"` + `make aruco_real`; hover, then a 2 m square at 0.5 m/s | stable hover on camera odometry; tune `magis_control` **on camera odometry**, not on Gazebo's (lesson from the AprilTag work: gains tuned on 100 Hz truth ring on camera odometry) |
| **7. Multi-drone** | ids 1..N, one EKF each | no cross-talk; CPU budget logged |

### 6.10 Risks and mitigations

| Risk | Effect | Mitigation |
|---|---|---|
| Real decode limit is worse than 2 px/cell (MJPEG blocking, blur, defocus) | coverage drops sharply (fig_detect_sensitivity: 2.5 px/cell ≈ one marker size smaller) | Phase 0 measures it first; use 5 cm; lower the camera; or add cameras |
| Gazebo renders tiny textures blurry (mipmapping) | sim under-detects | anisotropic filtering + unlit material (as on the Humble AprilTag model); compare with ekf_sim; real tests are authoritative |
| Webcam latency 100–150 ms | controller lag, ringing | forward prediction in the EKF (§4.6); keep controller gains modest; measure latency |
| One camera sees the drone for long periods | depth error along the ray ≈ 2× (§4.3) | layout chosen for overlap at the centre of the flight area; fly the important parts there |
| Foxy is end-of-life (June 2023) | no apt updates | everything stays inside the frozen `magis-sim:foxy` image; new code uses only packages verified present (§2) |
| OpenCV API differences (4.2 in Foxy, ≥ 4.7 elsewhere) | crashes on host tests | one shim in `detection.py` (`Dictionary_get` vs `getPredefinedDictionary`, `detectMarkers` vs `ArucoDetector`) |
| Camera bumped or drooping (thermal) | bias | online δθ estimate is published in diagnostics; alarm if > 0.5° |

---

## 7. Further suggestions

1. **Do Phase 0 before anything else.** A 30-minute bench test (printed 3/4/5 cm markers, the real C920, a tape measure) replaces the simulation's two main assumptions with measurements: 2 px/cell and 0.5 px corner noise. Put the measured values in `MIN_PX_PER_CELL` / `--sigma-px` and re-run `--study`.
2. **Fuse the Pluto's IMU later (Phase 8).** `magisros` already has an IMU plugin. Accelerometer and gyro as EKF inputs (attitude → no more "tilt from acceleration" approximation, and better coasting through gaps) would improve the real-time output most of all. It costs a time-sync effort over MSP / WiFi, so it is second-stage work.
3. **A third and fourth camera.** Put them on the other two walls. Each extra camera adds overlap (fig_crlb: two views give ~1 mm per frame against 30–100 mm for one), so RMSE moves toward the 11 mm two-camera figure. The EKF already takes M cameras with no structural change: set `ekf_sim.py` up with them before buying.
4. **ROI tracking in the detector.** Searching a window around the predicted marker instead of the full 1080p frame cuts CPU by about 10× and removes false detections. It also makes 10 drones on one laptop realistic.
5. **Zero-velocity updates on the ground.** While a drone is disarmed, a "v = 0" pseudo-measurement makes the camera-rotation correction converge before take-off, so the first seconds of flight are already calibrated.
6. **Larger or different markers if the airframe allows.** A 6 cm 4×4 marker keeps 90 % single-camera coverage even if the detector needs 2.5 px/cell, and raises two-camera coverage to about 27 % (fig_detect_sensitivity). An ArUco *board* (2–4 small markers on one plate) gives more corners per detection (better tilt and depth) without needing a larger single marker.
7. **Keep the evaluation loop.** The `aruco_eval` node (sim, against `/droneK/gz/odom`) and `ekf_sim.py` share the same EKF core, so every change is checked against both. Re-tune `magis_control` on camera odometry, not on Gazebo truth.

---

## 8. Appendix: the brief's formulas, checked for this room

h = 4, w = 5, b = 5 m, C920 VFOV ψ = 43.3°.

| Quantity | Formula (brief) | Value | Comment |
|---|---|---|---|
| Dead-centre pitch | θ = arctan(2h/w) | **58.0°** | correct geometry. The optimiser picks a steeper pitch (§4.1), because range, not FOV, limits detection |
| Focus shift at z | y_f = (w/2)(1 − z/h) | 2.25 / 1.88 / 1.50 m at z = 0.4 / 1.0 / 1.6 | correct |
| Skew limit 25° | α = arctan((h − z)/y) | α < 25° only beyond y = 6.4 m at z = 1.0 | **never binding** in a 5 m room at these altitudes |
| Centre blind altitude | z > h − (w/2) tan(θ − ψ/2) | 2.16 m | correct; above the 1.6 m envelope |
| Wall dead zone | y_min = (h − z)/tan(θ + ψ/2) | 0.66 / 0.55 / 0.44 m | correct (covered by the 0.5 m wall margin) |
| **Missing: range limit** | d_max ≈ f·s·sin α / (6 cells × 2 px) | 3 cm: 3.4 sin α m, 4 cm: 4.5 sin α m, 5 cm: 5.7 sin α m | room centre from a wall camera: d = 3.9 m, α = 50° → **only 5 cm reaches it** |

The closed forms hold only on the x = b/2 plane with a level marker. The simulator instead projects all four corners for every point, attitude and camera, so it covers the whole volume.

---

## 9. As built: what was implemented and what differs from section 6

Implemented as planned: the message package, `detection.py` (OpenCV 4.2 / ≥ 4.7 shim), `ekf_core.py` (a port
of `ekf_sim.EKF` TIGHT+X, replayed against `ekf_sim` in the unit test: identical to 1e-9), `geometry.py`,
the real camera node, the detector, the EKF node with the output gating and forward prediction,
`extrinsics`, the eval node, the C920 Gazebo camera, the 5 × 5 × 4 m room with floor reference markers, the
marker plate on the drone model (opt-in), `sim.launch.py` / `real.launch.py` options and the Make targets.
Tests: `make test`, `make sim_aruco_check`, `make aruco_selftest` (README of `magis_aruco`).

| Plan (section 6) | As built | Why |
|---|---|---|
| `camera_node` captures **and** detects; `image_detector_node` for sim | `aruco_camera_node` only captures (publishes the camera's own JPEG, `/camK/image_raw/compressed`); one `aruco_detector_node` serves sim and real | The cameras start with `make real`, the detection is a separate `make aruco` that can be restarted or moved to another machine. Raw 1080p over DDS is too heavy; the JPEG is about 200 kB |
| `aruco_sim.launch.py` / `aruco_real.launch.py` | `aruco_detect.launch.py mode:=sim\|real` and `aruco_cameras.launch.py` | same split |
| `make sim_aruco`, `aruco_real`, `aruco_eval`, `aruco_calib` | `sim_aruco`, `sim_aruco_check`, `aruco` (detection), cameras start with `real`, `aruco_eval`, `aruco_extrinsics`, `aruco_calib`, `aruco_selftest`, `test` | the user asked for sim without cameras, sim with cameras, `real` starting the cameras and a separate detection |
| `mocap.py`: no edit | no edit; `make real` passes `mocap_source:=odom` when the cameras run | `source:=odom` already existed |
| Gazebo marker: copy the yaw offset of the AprilTag model | plane rotated by −π/2 (found with the ground-truth yaw: 90.2° error before) | Gazebo maps the texture 90° off |
| Drones spawn on the grid at the origin | `make sim_aruco` spawns around (0, −1.5) | a 5 cm marker on the floor at the room centre is 12 px or less: the EKF cannot initialise there reliably, so `take_off` on camera odometry needs a spot near a camera wall |
| `r_px_x` 0.6, no corner bias | in Gazebo `r_px_x` 1.0 and `corner_grow_px` 0.5 | measured: at 15 to 20 px the detected edge is 0.5 px (3 %) short of the true marker, which is 17 cm of depth error at 3.5 m. See below |
| ZUPT while disarmed (optional) | not implemented | not needed for the checks, listed in section 7 |

**Result in Gazebo** (`make sim_aruco_check`, 5 cm marker, wall cameras at 65°, drones flying a nine-waypoint
pattern on the camera odometry itself): position RMSE 36 mm for one drone (x 14, y 17, z 29 mm; p95 61 mm),
26 and 31 mm for two drones, yaw 1.6°, availability 100 %. The report's prediction is 27 mm for the filter and
36 mm as seen by the controller (100 ms latency, predicted forward). Acceptance 4.3 ("within 1.5× of `ekf_sim`")
holds against the real-time figure.

**What the Gazebo check taught, which `ekf_sim` could not:**
* **Corner bias.** The simulation assumed unbiased corners with 0.5 px noise. The real detector (OpenCV
  `CORNER_REFINE_SUBPIX`) on a 15 to 20 px marker returns corners about 0.3 to 0.5 px inside the true marker
  (checked on Gazebo frames against the exact marker pose, and on rendered frames), which an EKF turns into a
  range error of 3 %. Without compensation the z bias was −17 cm and the position RMSE 201 mm; with
  `corner_grow_px` 0.5 and 1.0 px corner noise it is 36 mm. **On the real cameras this must be measured**
  (Phase 0 / 5: a marker at a surveyed pose, compare edge length) and set. It is the first thing to check if
  the real drone shows a z bias. Apriltag-style refinement (`CORNER_REFINE_APRILTAG`) was 0.2 px short instead
  of 0.5 px but lost the marker at 11 px; subpix is kept.
* **Principal point.** Gazebo's `camera_info` says (960.5, 540.5), the rendering is symmetric about (959.5,
  539.5) in OpenCV pixel coordinates.
* **A 5 cm marker is at the edge of detectability on the floor** (14 to 17 px near the wall cameras, 11 px in
  the middle), as the coverage study says (section 4.1); in the air at z = 1 m it is 19 px.
* The camera-rotation correction states did their job: with the biased corners they took up 3° (hiding the
  problem); with the bias removed they are 0.5°. `/droneK/aruco_ekf/diag` publishes them, an alarm above 0.5°
  is already coded, but it should also be read as a hint of a corner or intrinsics problem.

---

## 10. Camera orientation update: ceiling cameras looking straight down

**Why.** With the wall layout (cameras at the top centre of the two facing walls, 65° down) a marker on the floor is
11 to 17 px wide at a grazing angle, 4.2 to 5.7 m from the nearest camera. At the 16 px (2.7 px per cell) the Gazebo
detector really needs, the floor is covered by one camera only at 39 % of positions and **0 % of the take-off grid**
of 10 drones (the 12 px figure of the first design says 100 %, which is why it looked fine). In Gazebo the drones did
start, but a floor marker that is seen by one camera at 12 px pulls the fusion: 65 to 105 mm RMSE and a ~80 mm bias
on the floor, and 2.5° yaw. A drone must be trackable from where it stands, or `take_off` on camera odometry is
refused (no fresh odom).

**What.** `ekf_sim.py --orient 1` (coverage, stationary and moving, at 16 px) compares the previous layout with a
ceiling layout found by a search over mounting (wall pitch 40 to 85°; ceiling at y = 0.2 to 0.5 of the width, tilt −40 to
+20°, long image axis x or y), scored by floor coverage in the take-off zone, floor coverage over the room, and air
coverage at 0.4 to 1.6 m. Winner (also the new default of `ekf_sim.py`, `cameras_sim.yaml` and `cameras_real.yaml`):

| | |
|---|---|
| Position | ceiling, (b/2, w/2 ∓ 0.5, 4 m): 0.5 m either side of the room centre |
| Orientation | looking straight down, tilted **5° outward** (cam1 toward −y, cam2 toward +y), long image axis (landscape) along **x** |
| Everything else | 5 cm `DICT_4X4_50`, C920x at 1080p30, EKF unchanged |

Results (`results/orientation/`, simulation at the 16 px detection limit, 5 cm marker):

| | wall 65° (previous) | ceiling, straight down +5° out (new) |
|---|---|---|
| Floor seen by ≥ 1 camera (±2 m) | 39 % (0 % of the take-off grid) | **100 %** |
| Stationary on the floor, tracked ≥ 90 % of the time, at | 37 % of positions (take-off grid 0 %) | **100 %** |
| Stationary hovering at 1 m, tracked ≥ 90 % | 86 % of positions | 71 % (the rows at \|y\| > 1.7 m are outside the view) |
| Flying (60 s Lissajous): availability / RMSE / p95 | 77 % / 39 mm / 74 mm | **82 % / 29 mm / 56 mm** |
| Gazebo, 4 drones from the spawn grid, tracked on the floor | 84 to 100 % | **100 %** |
| Gazebo, 4 drones flying: position RMSE | 44 to 60 mm | **20 to 23 mm** (yaw 0.4° vs 2.5°) |

![coverage](results/orientation/fig_orientation_coverage.png)

![stationary](results/orientation/fig_orientation_stationary.png)

![moving](results/orientation/fig_orientation_moving.png)

The Gazebo evaluation graph of one drone (stationary on the floor, hover, moving, no-estimate spans) and the summaries
of both layouts are in `results/orientation/gazebo/`.

**What it costs.** The ceiling cameras look at a patch of the room (at 1 m height about ±2.1 m in x and ±1.7 to 2 m in y
around the centre); beyond it a drone is not seen, and the two cameras overlap on the central third only (floor 33 %,
air 14 % seen by both, so single-camera tracking is the norm and the error is higher at the edges). Flights should stay
within about ±1.7 m of the centre; for the whole 5 × 5 m, add cameras (report section 7.3). The wall layout stays
available (`CAM_LAYOUT=wall`, `cameras_*_wall.yaml`, `ekf_sim.py --layout wall --angle 65`), it covers more of the air near the
walls.

**Changes.** `ekf_sim.py`: defaults (ceiling, 5°, y = 0.4 w), static-drone mode, `--orient`. `cameras_*.yaml`: general camera
poses (`nadir_tilt_deg` + `tilt_toward` + `up_hint`, or `forward` + `up_hint`, or the old `yaw_deg` + `pitch_deg`); the Gazebo
cameras are spawned with the exact roll/pitch/yaw derived from the same file, so the simulation, the EKF and the real
config cannot disagree (a unit test compares `cameras_sim.yaml` with `ekf_sim`'s layout). Real mounting: ceiling,
`position [0, ∓0.5, 4]`, edit to the tape-measured values. In Gazebo the corner compensation (`corner_grow_px`) is
now 0.25 px (0.5 px was tuned for the wall geometry), reference markers for the extrinsic tool moved to (±2, ±0.35),
where both cameras see them, and the flight check keeps its drones inside the covered area.

## 11. Depth (z) accuracy: camera spacing and the corner-bias state

**Problem.** In Gazebo the camera odometry was worst in z (RMSE 15.5 mm against 5 to 8 mm in x and y), with a z bias that changed
with altitude (+16 mm on the ground, −4 mm in flight), and with real cameras it would be worse: a camera sees depth only through
the marker's apparent size, and a detector that returns edges `g` px too short gives a depth error `Z² g / (f S)`: 0.25 px at
3 m is 6 cm. `corner_grow_px` (one fixed pixel value, tuned in Gazebo, 0 for real cameras) cannot be right at every range.

**Analysis** (`placement_study.py`: single-frame Cramér-Rao bound of x, y, z, yaw and the unknown bias `g`, same visibility rules as
`ekf_sim.py`). The bias is common to both cameras, so only triangulation separates it from the true depth. With both cameras seeing the
marker σz is about 3 mm at the room centre; with one camera 70 to 130 mm. What counts is the share of the flight volume seen by both:

| layout (cameras on the ceiling, 4 m) | floor seen | air seen (±1.5 m) | seen by both | σz bound (mean / p95) |
|---|---|---|---|---|
| default: y = ∓0.5 m, 5° outward | 100 % | 100 % | 22 % | 59 / 112 mm |
| `wide`: y = ∓1.0 m, 6° inward | 100 % | 100 % | 33 % | 48 / 107 mm |
| y = ∓1.0, 10° inward (more overlap, less coverage) | 100 % | 94 % | 50 % | 33 / 102 mm |

A differential-evolution search over position, height, tilt, heading and roll found nothing better that keeps the whole floor and air
volume in view: the 70° × 43° field of view is the limit, so two cameras can only trade coverage against overlap.

**EKF option.** `ekf_core.Ekf` has an optional extra state, the shared corner bias `g` (`estimate_corner_bias`, launch `corner_bias:=true`;
corners `g/√2` inside along the diagonals). It is updated only while both cameras are fresh (`stereo_window` 0.15 s) and held otherwise.
Off (default) it is bit-identical to `ekf_sim.py` (the replay test requires 1e-9). Offline, true bias 0.5 px, no compensation: z RMSE
75 mm without it, 29 mm with it on the wide layout, 50 mm on the default layout (too little overlap to learn quickly).

**Gazebo, `make sim_aruco_check`** (position RMSE, z RMSE per drone, all PASS unless noted):

| 2 drones | z | position |
|---|---|---|
| default layout, `corner_grow_px` 0.25 (the previous state) | 15.4 / 15.7 mm | 19.1 / 20.0 mm |
| `wide` layout, same settings | **11.4 / 11.0 mm** | **14.7 / 13.3 mm** |
| `wide`, EKF bias state on | 14.7 / 11.5 mm (on the floor: bias +8..12 mm instead of +34) | 17.8 / 13.3 mm |
| `wide`, `corner_grow_px` 0 and bias state on | 15.6 / 14.6 mm | 18.4 / 16.4 mm |
| default layout, `corner_grow_px` 0, no bias state | 38.7 / 38.6 mm (bias −36 mm) | 41.5 / 41.1 mm |
| default layout, `corner_grow_px` 0, bias state on | 24.9 / 36.6 mm | 27.5 / 39.0 mm |

| 4 drones (the spread-out pattern: each drone shifted ±1.2 m in x) | position RMSE (z RMSE), drones 2 / 3 / 4 |
|---|---|
| default layout, bias state off (the default) | 29.7 / 23.7 / 30.8 mm (28.5 / 22.0 / 27.2), PASS (an earlier run: 27 / 21 / 23 mm) |
| default layout, bias state on | 57 / 48 / 62 mm, z bias −40 mm: **FAIL** (it learned a wrong bias where the overlap is rare) |
| **`wide`, bias state off** | **21.5 / 18.6 / 15.6 mm (11.2 / 12.1 / 12.1), PASS** |
| `wide`, bias state on | 42.2 / 28.9 / 20.1 mm (39.9 / 25.3 / 16.1), PASS but worse |

(Drone 1's line was not extracted from these logs.)

**Conclusions.** (1) `CAM_LAYOUT=wide` with the bias state **off** is the best combination measured: z RMSE about 11 to 12 mm at 2 and at 4
drones, against 15 to 28 mm for the default layout. It is not the default only because that is a decision for the user; to make it the
default copy `cameras_*_wide.yaml` over `cameras_*.yaml` and set `CEIL_FRAC` 0.3, `CAM_ANGLE` "-6" in `ekf_sim.py`. (2) The EKF bias state is
opt-in and **should stay off**: on the default layout it fails the 4-drone check, on `wide` it makes z worse (it needs much more stereo
than two cameras give). (3) What fixes z on real cameras is to **measure the bias**: `calibration/calibrate_environment.py` (test marker
on the ChArUco sheet) gives `corner_grow_px` for the detector.

**Changes.** `cameras_sim_wide.yaml`, `cameras_real_wide.yaml`, `CAM_LAYOUT=wide`; `ekf_core.py` (opt-in state), `ekf_node.py`, `ekf.yaml`, launch argument
`corner_bias:=true|false`; `placement_study.py`; `src/magis_aruco/test/test_corner_bias.py`. `ekf_sim.py` is unchanged.

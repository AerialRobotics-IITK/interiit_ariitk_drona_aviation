# magis_aruco EKF: theory, tuning and noise

Reference for the filter in [`magis_aruco/ekf_core.py`](../magis_aruco/ekf_core.py). How to *run* the package: [../README.md](../README.md).
Offline evaluation on a real recording: [`bag_analysis/`](../../../bag_analysis/README.md).

**Contents**
1. [How the EKF works (theory)](#1-how-the-ekf-works-theory): measurement, constant-velocity state, gating, latency compensation
2. [How to tune it](#2-how-to-tune-it): symptom table, parameter reference
3. [Noise: what it is and what was done](#3-noise-what-it-is-and-what-was-done)

## 1. How the EKF works (theory)

Full derivation with equations (PDF): [`ekf_explained.pdf`](ekf_explained.pdf).

One `Ekf` object per drone (`ekf_core.py`, no ROS; `ekf_node.py` only wires topics to it). Marker id K feeds filter K.

### 1. The measurement: eight corner pixels
The detector gives the 4 marker corners as (u, v) on the undistorted pinhole image (`K` from `camera_info`), so one frame is an 8-vector `z`. The filter is
**tightly coupled**: it does not run PnP per frame and filter the result, it predicts the 8 pixels from the state and corrects the state with the pixel error
(innovation `y = z - h(x)`). Reasons: the pixel noise is simple (about the same on every corner), a half-hidden or blurred marker still contributes, and the
covariance of the pose comes out right by construction instead of being guessed after PnP. PnP (`pnp_world`, IPPE_SQUARE, the solution whose marker normal is closest to world-up)
is used only to *initialise* the state.

`h(x)`: the marker corners in the body frame (`marker_corners_body`: a square of side `marker_size`, `marker_dz` above `base_link`) are rotated by the drone attitude
`R_wb`, moved to the drone position `p`, transformed into the camera frame with the camera pose `(R_wc, c)` and projected, `u = fx * Xc / Zc + cx`. The Jacobian `H` is
taken numerically (`numerical_jac`, central differences), so changing the model never needs hand-derived derivatives.

### 2. The state (8 numbers per drone)
`x = [p (3), v (3), yaw, yaw_rate]` in the world (ENU) frame, plus one 3-vector of camera-rotation correction per camera (frozen with one camera, see below).
* **Roll / pitch are not states.** The drone only flies lines and circles slowly, so inside the filter it is taken as level: `R_wb = attitude_from_acc(0, yaw)` (a 10 deg tilt would move the marker, `marker_dz` = 32 mm above the body origin, 5 mm sideways: below the noise).
  The *published* roll / pitch are the smoothed per-frame PnP tilt (`RpSmoother`, section 2b).
* **Yaw** is the rotation of the marker about z, which a camera looking straight down sees directly (0.15 deg in simulation).
* Heights come from the **apparent size** of the marker; x and y from where it is. This is the root of the noise structure: lateral position is read from pixel *position*
  (1 px is about 2 mm at 1 m), depth from pixel *size* (a 0.5 px size error on a 26 px marker is about 2 % of the range, tens of mm). Expect z to be 5 to 10 times noisier than x, y.

### 2b. Roll / pitch of the output (`RpSmoother`)
With the constant-velocity model there is no acceleration state, so the attitude can no longer come from `attitude_from_acc(a, yaw)` (that gave roll = pitch = 0). Instead every
accepted frame's PnP tilt (`pnp_world(..., full=True)`) is smoothed by an exponential low-pass, `rp += (1 - exp(-dt / tau)) * (rp_meas - rp)` (angles wrapped).
`tau` is `rp_tau_rest` (1 s) while still and `rp_tau` (0.05 s) while moving, blended by the EKF's motion level exactly like `sigma_acc` (`adaptive_q`; without it, as in the sim,
`rp_tau` always). There is no model and no covariance (the odometry reports a nominal 3 deg). A complementary filter needs a gyro to blend with, which the camera does not
have; an earlier small Kalman filter on the tilt was no better on the real bag, so the simple smoother replaced it. The output yaw is the EKF's; `R = rot_zyx(roll, pitch, yaw)`.

Tuning (real bag, 60 mm marker at ~3 m, no ground truth; score = held-out one-step error vs the next raw PnP frame while moving + jitter at rest; scripts and table in
`bag_analysis/attitude_tuning/`): roll / pitch rest jitter 0.80 / 0.55 deg (raw 3.94 / 2.62), held-out RMS while moving 5.96 / 5.70 deg (one fixed 0.3 s time constant: 6.6 / 6.5
and 1.2 / 0.8 deg at rest). The *absolute* tilt is limited by the camera, not the smoothing: a 10 deg tilt of a ~28 px marker changes its edge lengths by ~0.1 px, and the
rest tilt of the marker differed by up to +-15 deg between placements on the floor. Treat roll / pitch as good to several degrees; yaw (0.26 deg rest jitter) is much better.

### 3. Prediction: a constant-velocity model
`p' = p + v dt`, `v' = v` (velocity is a random walk driven by white **acceleration** of strength `sigma_acc`, [m/s^2]; it replaced the old constant-jerk model, see `bag_analysis/REPORT.md`); yaw likewise with
`sigma_angacc` [rad/s^2]. `Q` is the exact discretisation of that continuous noise (the `qj` matrix in `predict`). The covariance is propagated `P' = F P F^T + Q`.
`sigma_acc` is **the** tuning knob of the filter: it says how fast the drone may change its velocity, i.e. how much the filter trusts "the next frame is where the model says"
versus "the next frame is where the pixels say".
* **Coasting.** If no update was accepted for `coast_time` (0.2 s), `v` and yaw rate decay with `coast_tau` (0.7 s) instead of extrapolating out of the room, and after `coast_time`
  the filter stops being `tracking()` (no `odom_filtered`; the consumer's odom timeout fires, by design).

### 4. Update, gating, recovery
Standard Kalman update in Joseph form with `R = r_px_x^2 * I (8x8)`. Before applying it the normalised innovation squared `y^T S^-1 y` is compared with the chi-square
99.9 % value for 8 degrees of freedom (26.1): a frame that does not fit (a mis-detection, a flipped IPPE ambiguity, an occlusion) is **rejected**, not averaged in.
After `reinit_after` (15) rejected frames in a row the state is re-initialised from PnP (the covariance of that PnP, inflated 4x, is the new prior); after `reacquire_after` (1 s) without any
accepted frame the next detection also re-initialises. The filter is `tracking()` (published) when it has a recent accepted update, at least `min_updates_to_track` (3) since (re)init, and a position
sigma below `max_track_sigma` (0.10 m).

### 5. Latency compensation and output
Detections carry the exposure time stamp; they are held `reorder_s` (20 ms) and fused in stamp order (later ones are dropped and counted). `odom_filtered` is published at `output_rate` (100 Hz)
by predicting the *copy* of the state forward from the last update to "now" (`latency_compensation`, at most `max_prediction_s`): the state itself is never touched by the output.

### 6. Extra states and why they are what they are
* **Camera-rotation correction** (`dtheta_cam`, 3 per camera, prior `calib_rot_deg`): lets the filter fix a slightly wrong camera orientation. It is **observable only with two or more
  cameras**. With one camera a camera rotation and a marker translation produce the same pixels (0.1 deg at 3 m is 5 mm), so the states drift with the position estimate (measured: 0.4 deg in 20 s,
  y creeping 1 mm/s while the raw corners were still). With one camera they are therefore frozen (`Ekf.est_ext`); camera pose accuracy must come from `locate_roof_camera.py`.
* **Corner bias** (`estimate_corner_bias`, off): the shared amount `g` [px] by which the detector's corners sit inside the true marker. Needs two cameras to separate from depth; leave it off.
  The static counterpart is `corner_grow_px` (the detector pushes every corner out by that much; sim 0.25, real from the calibration).
* **Adaptive process noise** (`adaptive_q`): a motion level `m` in [0, 1] built from (a) the smoothed innovation of the marker *centre* (`move_px_rest` 0.35 px to `move_px_move` 1.2 px) and (b) the
  filter's own `|v_xy|` (`move_speed_rest` 0.03 to `move_speed_move` 0.15 m/s). It rises immediately and decays by 3 % per update. The process noise used is
  `sigma_rest + (sigma - sigma_rest) * m` for acceleration and angular acceleration. The centre is used, not the depth, because depth is almost invisible in pixels, so it cannot tell "moving" from "noisy".
* **Rest damping** (`rest_damp_tau`): when `m` is low, `v` and `a` decay with that time constant, scaled by `(1 - m)`. Without it a velocity fitted to the first noisy frames of a still marker is kept for seconds
  by the small `Q`, and the position drifts along it.
* **z scaling** (`z_q_scale`): the process noise on the z axis is multiplied by it (0.3). Since z measurements are much noisier, z should lean much more on the model.

### 7. Added 2026-11: blur correction, level prior, camera watchdog

* **Blur correction** (`blur_edge_gain` 1.5, `blur_edge_onset` 0.2, `blur_exposure_s` 0.005; real mode): a moving marker is blurred, and the corner finder then loses ~1.5 px of edge per px of
  blur beyond ~0.2 px (measured on the real camera, `evaluations/realism/`). The marker's image speed between two detections gives the blur, and the corners are grown by the expected loss before the
  update. Real mocap session (held out): 3D median 38 -> 35 mm, p95 192 -> 123 mm, depth bias +23 -> -15 mm. Use it with `corner_grow_px` ~0.8 (the rest value), not 1.2.
* **Level prior** (`tilt_prior_deg` 8, `tilt_prior_rest_deg` 2, `tilt_tau` 1 s; real mode): with `estimate_tilt` the roll / pitch are free random walks, which a 25-35 px marker cannot pin down (6-12 deg of
  tilt sigma = 2-6 cm of depth sigma, so the position sigma sat at the 0.10 m `max_track_sigma` gate: drones on the floor were intermittently "not tracked"). Roll / pitch now revert to level
  (Ornstein-Uhlenbeck) with a bounded stationary sigma. A tilt of 11 deg is estimated as ~4 deg (weakly observable), the position is right. Leave it 0 for a hand-held or upright plate.
  Together: 3D median 38 -> 30 mm on the real session, tracking 92.6 -> 95.3 %.
* **Camera watchdog** (`camera_timeout_s` 0.3): the filter's clock only advances with detection messages, so when the camera or detector stopped the last pose was re-published at 100 Hz with fresh stamps for ever
  and the controller's odometry timeout never fired. No message (not even an empty one) for 0.3 s now stops `odom_filtered`. A stamp more than 1 s behind the filter (simulation reset, camera restart)
  resets the filter instead of being dropped as late for ever. `set_origin` refuses while the drone moves (`origin_max_speed`). The output covariance now grows with the prediction horizon.
* **Re-initialisation gate** (`reinit_jump_m` 0.4, `reinit_jump_window` 3 s, `reinit_jump_confirm` 30; real mode): a re-init from one detection is refused if it is further from the last good estimate than the drone could have
  flown (0.4 m + 1 m/s x the time since); 30 consecutive attempts at the same new place are accepted. A guard against a false marker or a wrong IPPE solution replacing a good track; neutral on the data available (see `evaluations/realism/REPORT.md` 9.1).
* `fy` is used as well as `fx` (a camera_info with fy != fx was treated as square).

## 2. How to tune it

Order matters: fix the *inputs* first (geometry, marker, lens), then the filter. No filter setting fixes a biased input.

| Symptom | Cause | Do |
|---|---|---|
| z different at different places for the same real height; z constantly off | **bias**, not noise: wrong `corner_grow_px`, marker size, roof height or lens | measure the printed marker (`MARKER_MM`), `make aruco_calib`, `locate_roof_camera.py` with several board positions; the filter cannot fix this |
| everything jitters, even when still (std of a few mm xy, tens of mm z) | pixel noise, small marker | bigger marker (60 mm halves the depth noise of 40 mm), 1080p, light, `r_px_x` up (1.5 to 2.0), `sigma_acc_rest` down (0.3 to 0.1) |
| still marker drifts slowly, then settles | slow state (velocity / camera correction) | one camera: states frozen (nothing to do); lower `rest_damp_tau` (1.0 to 0.5) for faster settling |
| output lags or overshoots while the drone moves | too little process noise when moving | `sigma_acc` up (3 to 6), `move_px_move` down, check `latency_compensation` is on |
| output wobbles during gentle flight | too much process noise when moving | `sigma_acc` down (3 to 1 to 2), `adaptive_q` on |
| z still noisier than you can live with | depth is size-only | `z_q_scale` down (0.1 to 0.05; below about 0.04 the z response to real climbs gets slow), marker bigger, fly closer to the camera |
| frames rejected (`rejected` counter in the diagnostics rises) | `r_px_x` too small, bad detections | `r_px_x` up; look at `nis_last` (about 8 on average when the model is right; much more = noise assumed too small) |
| tracking lost at the edges | outside the footprint (x +-0.7 h, y +-0.4 h) or marker < 12 px | fly inside, bigger marker |

How to check a change: record a bag of `/droneK/odom_filtered` and `/cam1/markers` ([section 6](../README.md#6-recording-data-rosbag)), then replay the raw corners through `Ekf` offline with different `EkfConfig` values and compare the
standard deviation and slope (mm/s) of x, y, z on the still segments, and the lag on the moving ones. The offline script only needs `ekf_core` and the camera file; no ROS is required. Always evaluate
both a still and a moving case: lowering noise always helps the first and hurts the second. `test/test_adaptive_q.py` does this on synthetic data (still marker quieter, moving marker not worse).

Parameter reference (`config/ekf.yaml`, override with `make aruco ARGS="name:=value"`):

| Parameter | Default | Meaning |
|---|---|---|
| `marker_size` / `marker_sizes` | 0.05 | black-border side [m], per drone with `MARKER_MM`; a wrong value is a direct depth error |
| `marker_dz` | 0.032 | marker plane above `base_link` [m] |
| `r_px_x` | 1.5 real / 1.0 sim | assumed corner noise [px]; the main "trust the pixels" knob |
| `r_px` | 0.8 | pixel noise assumed only for the PnP initial covariance |
| `sigma_acc` / `sigma_angacc` | 3 / 3 | process noise while manoeuvring |
| `sigma_acc_rest` / `sigma_angacc_rest` | 0.1 / 0.1 | process noise at rest (`adaptive_q`); `sigma_angacc_rest` tuned on the real bag (yaw rest jitter 0.30 -> 0.26 deg) |
| `rp_tau` / `rp_tau_rest` | 0.05 / 1.0 s | roll / pitch low-pass time constant while moving / still (`RpSmoother`) |
| `world_offset` | [0, 0, 0] m | published position = calibrated − offset; live: `ros2 param set /aruco_ekf world_offset "[x, y, z]"` |
| `attitude_offset_deg` | [0, 0, 0] deg | published roll / pitch / yaw = estimate − offset (orientation only, positions not rotated); live: `ros2 param set /aruco_ekf attitude_offset_deg "[r, p, y]"`. Both at once from drone K's pose: `make aruco_zero DRONE=K` (service `/droneK/set_origin`) |
| `move_px_rest`, `move_px_move`, `move_speed_rest`, `move_speed_move` | 0.35, 1.2, 0.03, 0.15 | thresholds of the motion level |
| `rest_damp_tau` | 1.0 | s, v/a decay at rest (0 = off) |
| `z_q_scale` | 0.3 | z process noise factor |
| `calib_rot_deg` | 0.2 | prior of the camera-rotation states (used only with 2+ cameras) |
| `reinit_after`, `reacquire_after`, `coast_time`, `coast_tau` | 15, 1.0 s, 0.2 s, 0.7 s | loss handling |
| `min_updates_to_track`, `max_track_sigma` | 3, 0.10 m | when to start / stop publishing |
| `reorder_s`, `output_rate`, `max_prediction_s` | 0.02, 100, 0.3 | timing |

## 3. Noise: what it is and what was done

With one camera the position noise is mostly **depth**: z is read from the marker's apparent size, so 0.4 px of corner noise on a 20 px marker is a 2 % size error (about 40 mm
of z per frame at 2-3 m), while x and y are 10 times better. What the software does about it (real camera, automatic in `make aruco`):

* **Adaptive process noise** (`adaptive_q`, EKF; the motion level uses the marker-centre innovation, the marker-size innovation (vertical motion) and the lateral speed): the filter is tight while a marker is still or slow (`sigma_acc_rest` 0.1, `sigma_angacc_rest` 0.1, roll / pitch `rp_tau_rest` 1 s) and opens to the full values
  (`sigma_acc` 3, `sigma_angacc` 3) as soon as the marker's centre moves faster than the prediction (`move_px_*`, `move_speed_*` in `config/ekf.yaml`). In a noise simulation
  of the real path (50 mm marker at 1080p, 0.4 px corner noise, 30 fps) a still marker went from 4 / 4 / 36 mm (x / y / z RMS) and 1.65 deg yaw to 2 / 1.5 / 19 mm and 0.6 deg,
  fast motion stayed as good as before (5 / 4 / 25 mm). With 0.8 px noise: 8 / 10 / 71 mm to 6 / 4 / 53 mm. `make aruco ARGS="adaptive_q:=false"` switches it off.
* **Camera-rotation states frozen with one camera.** The filter's per-camera rotation correction is only observable with two or more cameras; with one it is exactly
  confounded with the marker position and creeps (measured on a real recording of a still marker: 0.4 deg in 20 s, y drifting about 1 mm/s while the raw corners did not move).
  It is therefore not estimated for a single camera. Replayed on that recording: y creep 1.05 -> 0.02 mm/s, y noise 4.5 -> 0.5 mm, x 5.8 -> 2.2 mm.
* **Rest damping** (`rest_damp_tau`, 1 s): at rest the velocity decays, so a velocity fitted to the first noisy frames is not kept for seconds by the quiet process noise.
* **Less process noise on z** (`z_q_scale`, 0.3): depth is the one noisy axis (about +-5 cm per frame from the +-0.5 px size noise of a 26 px marker), so z is smoothed harder
  (still marker, 0.8 px noise: z RMS 52 -> 24 mm in simulation; z noise on the real recording 17 -> 9 mm).
* **Honest corner noise**: `r_px_x` 1.5 on real cameras (1.0 in the sim), so the filter does not believe every frame.
* Chi-square gating of every frame, re-initialisation after 15 rejected frames, coasting (velocity decays) while the marker is hidden, and no `odom_filtered` at all while not tracking.

What you can do about the rest (all of it shows up in the live plot's JITTER): a **bigger marker** (60 mm halves the depth noise of 40 mm), the camera at **1920 x 1080**, a **calibrated lens**
(`make aruco_calib`) and the **measured marker size** (`MARKER_MM`), flat matte marker on the drone, steady flicker-free light (500+ lux), fly at **1 m** or higher (closer to the camera = bigger marker),
`ARGS="r_px_x:=2.0"` for an even calmer, laggier output. Lower `sigma_acc` (3 -> 1) in `config/ekf.yaml` for a gentle-flying drone.

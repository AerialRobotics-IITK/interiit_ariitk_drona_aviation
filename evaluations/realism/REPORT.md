# Realistic camera simulation: what was done, what was found

Date 2026-11-22, branch `feature/realistic-camera-sim`. Task (from the senior): the simulation gets its odometry from an ideal camera. Make it behave like the real
ceiling camera (using the recordings), check that simulated and real errors are close, and fix the EKF on the way.
Decisions made during the work: no lab access (everything is fitted on the existing recordings); both simulation methods stay available as separate `make` targets and both use the
calibrated camera; nothing beyond the first two commits is committed.

## 1. Summary

| | before | now |
|---|---|---|
| simulation methods | one: Gazebo's ideal pinhole, nominal lens (fx 1360.9), roof (0, 0, 3) | two `make` targets, both with the calibrated camera: `make sim_aruco` (ideal picture, the previous method) and `make sim_aruco_real` (the real C920x's picture) |
| lens in the simulation | nominal, 4 % too short | fitted on the mocap recordings: fx 1415.7, principal point (966.6, 509.9), held-out reprojection 2.2 -> 1.0 px |
| camera pose in the simulation | (0, 0, 3.0), 0.5 deg tilt | the calibrated roof pose of the real room (z 3.05, 6 deg off vertical, rotated 167 deg), corrected for the lens it was computed with |
| what the EKF is told | the truth | `real_calibrated`: a calibration's lens and pose; `real_uncalibrated`: the nominal lens that `make aruco` runs with today |
| closed loop, 4 drones | ideal camera only: 100 %, ~10 mm | ideal camera 100 %, 13-15 mm; real picture 100 %, 44-50 mm (hover 26-29); uncalibrated real camera FAIL, ~91 mm |
| EKF on the real session (held out, mocap) | 3D median 38.4 mm, p95 192, tracking 92.6 % | 30.4 mm, p95 132, tracking 95.3 %, depth bias +23 -> +0.7 mm |
| EKF in the simulated real camera, fast motion | 3D median 168 mm, velocity error 0.20 m/s | 68 mm, 0.08 m/s |

## 2. What was done (in the order of the plan)

**Phase 0, baseline.** Branch created; the existing uncommitted mocap / ekf_analysis / `estimate_tilt` work committed (`77bc9e8`). Phase 1 committed as `88d131f`. Both are local, nothing is pushed.
Everything after that is uncommitted in the working tree, as requested. Left untouched on purpose: the stray lab-sender copies and `lab_check_report.txt` in the repo root.

**Phase 1, EKF bugs** (`ekf_core.py`, `ekf_node.py`, `geometry.py`, test `test_robustness.py`)
1. *Frozen odometry.* The filter's clock only advances with detection messages, so when the camera or detector stopped the last pose was re-published at 100 Hz with fresh stamps for ever: the
   controller's odometry timeout never fired. Reproduced (600 messages in 6 s after the camera stopped), fixed (0): `camera_timeout_s` 0.3.
2. `fy` was ignored (a camera_info with fy != fx was treated as square): 10.6 px error for fy +5 %, now 0.
3. The output covariance was that of the last update however far the pose was extrapolated: it now grows with the horizon (9 -> 300 mm over 0.3 s with fixed noise).
4. The header stamp was "now" even when the prediction was capped: it is the predicted time.
5. A stamp more than 1 s behind the filter (simulation reset, camera restart) was dropped as late for ever: the filter resets.
6. `set_origin` refuses while the drone moves.

**Phase 2, lab calibration and recording: not possible, skipped.** The existing recordings (two mocap sessions of 2026-11-17, three roof recordings, real frames) were used instead; see section 6 for what that costs.

**Phase 3, error model of the real camera** (`ekf_analysis/fit_camera_model.py`, `calibrate_realism.py`, `src/magis_aruco/config/camera_error_c920.yaml`, this folder's json files)
- Lens, time offset, rolling shutter, corner loss, marker size fitted by a robust least squares on the corner pixels against the mocap, each model scored on the OTHER session (`lens_fit.json`).
- The picture degradation was fitted so that the REAL detector sees what it sees on the real camera (`calibration.json`). Real image statistics were measured on real frames: black ring 91, white margin 221, floor 97 grey levels,
  noise 1.9, edge rise 2.4 px, JPEG ~406 KB.

**Phase 4, the realistic Gazebo camera** (`camera_realism.py`, `camera_degrade_node.py`, `c920_camera/model.sdf.xacro`, `aruco_room_real.world`, `sim.launch.py`, Makefile)
- Gazebo renders the true lens (SDF `<lens>` intrinsics; SDF pixel convention = OpenCV + 0.5; Gazebo's own camera_info would give the wrong principal point, so it is not used).
- The camera degrade node sits between Gazebo and the unchanged detector: motion blur of every marker from its ground-truth image velocity (the only use of the truth), softness, tone curve, noise, JPEG,
  6 % dropped frames, 40 ms latency, and it publishes the BELIEF `camera_info`. Truth and belief are separate files (`cameras_truth.yaml`, `cameras_sim.yaml`).
- The detector and EKF run as on the real drones (adaptive noise, tilt states with the level prior, blur correction, injected corner jitter 0.21 px).
- Separate make targets, both with the calibrated camera: `sim_aruco`, `sim_aruco_check` (ideal) and `sim_aruco_real`, `sim_aruco_real_check`; `CAM_PROFILE=` picks `ideal | real_calibrated | real_uncalibrated`.
- The check's pattern and the spawn grid are centred on what the tilted camera sees (`SPAWN`, default -0.08, 0.23), and the real-camera check flies the controller at 0.25 m/s, 0.6 m/s^2.

**Phase 5, simulated against real** (`ekf_analysis/record_sim.py`, `analyze_sim_run.py`, `sim_vs_real.md`): see section 4.

**Phase 6, EKF accuracy** (`ekf_core.py`, `ekf_node.py`, launch files, `test_blur_tilt.py`)
- *Blur correction*: the marker's image speed between two detections gives the blur; the corners are grown by the measured expected edge loss (1.5 px per px beyond 0.2 px).
- *Level prior*: roll / pitch revert to level with a bounded sigma (8 deg moving, 2 deg at rest) instead of free random walks.
- Both are validated on the real mocap sessions and on the simulated real camera (section 4), on by default in real mode and in `sim_aruco_real`, off elsewhere.

Small fixes found on the way: real-camera default `latency_s` 0.100 -> 0.040 (section 3, finding 2); `Image.data` assignment in `camera_node` (publish_raw) and the debug image (120 ms -> 1 ms);
`sim_aruco_check` did not pass `marker_dict` (it used the 4x4 dictionary while everything else uses the 3x3).

## 3. Findings about the real system (these matter beyond the simulation)

1. **The lens was never calibrated and it costs ~9 cm.** The nominal fx 1360.9 is 4 % short of the fitted 1415.7. The simulation with the nominal lens (`real_uncalibrated`) FAILS the check at ~91 mm (constant bias ~50 mm in y,
   55-75 mm in z); with a calibrated lens it passes at 44-50 mm. Run `make aruco_calib`. The `corner_grow_px` 1.232 of the calibration report was mostly this lens error (0.9 of the 1.23 px); after a lens
   calibration the tool will measure ~0.4-0.8, and with the blur correction use ~0.8 (about 0.9 px of the 1.23 is explained by the lens error alone).
2. **The camera stamps are 60 ms early** (stable to 1 ms over 273 s, the same in every independent fit): `latency_s` 0.100 is ~0.040. With the wrong value the EKF predicts 60 ms too far.
   Changed the default; an LED test would confirm it (not possible here).
3. **The camera blurs like a ~27 ms exposure, not the 5 ms that is set.** Detection and edge loss against the marker's image speed are those of an exposure 5.5x longer (one frame period). The marker is lost above
   ~0.4 m/s at 2 m (real roof recording: 22-34 % lost above 0.5 m/s). Either the exposure setting is not honoured (auto exposure in a dim room: the real frames run at 25-28 fps, not 30, which points the same way) or the lighting is
   too dark. More light and a really short exposure would raise the speed limit directly. Until then camera odometry needs a slow controller: the default 1 m/s controller overshoots, loses the marker and releases ("odom lost").
4. **The calibrated roof camera sees only part of the room.** It looks 6 deg off vertical (toward -x, +y) with a principal point 30 px high: at 1 m flight height it sees y > -0.45 m, so the lower 0.5 m of the room is outside
   the picture (the simulated check lost drones there until the pattern was centred). Either re-mount the camera or fly inside x in [-1.4, 1.2], y in [-0.4, 1.0].
5. The marker is printed ~2.8 % under its nominal size (fit: 58.3 mm for 60); size and corner loss are degenerate in the fit, so this is reported, not claimed.
6. Distortion terms do not generalise (held-out 1.02 -> 1.15 px) and are not used. The principal point does (1.11 -> 1.02 px).

## 4. Simulated against real

Full tables: `sim_vs_real.md` (sim side), `real_reference.json` (real side), `calibration.json` (harness against the real targets).

| quantity | real | simulated |
|---|---|---|
| corner jitter at rest | 0.22 px | 0.06 (image noise + JPEG) + 0.21 injected = 0.22 |
| edge rise 10-90 % at rest | 2.4 px | 2.5 px |
| detected edge loss at rest | 0.43 px | 0.39-0.43 px |
| P(detected) at blur 1-1.5 / 1.5-2.5 / 2.5-4 px | 0.85 / 0.40 / 0.08 | 0.96 / 0.29 / 0.00 (full Gazebo chain) |
| EKF 3D median | 30 mm (held-out session), 47 mm (calibration session), hand-moved marker | hover 26, slow 29, fast 68 mm (drone flight) |
| effect of the EKF changes | test session 38.4 -> 30.4 mm, p95 192 -> 132 | fast 168 -> 68 mm, slow 52 -> 29, velocity 0.20 -> 0.08 m/s |

The errors are of the same size and move in the same direction under the same changes. They are NOT the same experiment: the real data is a hand-moved marker seen from the side, the simulation is a flying drone seen from above,
and the real marker print and lighting are not known exactly. Where the simulation is sharper than the real camera: the detection falls off a little faster at high blur.

## 5. Closed-loop results (4 drones, `make ..._check 4`)

| target | result | availability | position RMSE | notes |
|---|---|---|---|---|
| `sim_aruco_check` | PASS | 100 % | 12.8 / 13.4 / 15.1 mm (drones 2-4) | ideal picture, calibrated camera |
| `sim_aruco_real_check` | PASS | 100 % | 49.8 / 47.0 / 43.8 mm | hover 26-29 mm, moving 61-85 mm, z bias -14...-25 mm when moving |
| `sim_aruco_real_check CAM_PROFILE=real_uncalibrated` | FAIL | 100 % | 94.3 / 91.7 / 89.8 / 91.0 mm | the cost of the nominal lens |
| `sim_aruco_real_check` with the default 1 m/s controller | FAIL | ~11 % | | overshoot, marker lost above ~0.4 m/s, odom lost |

The 60 mm limit of the check was set for the ideal camera and is unchanged. The hover bias (+15, -17 mm in x, y) is the injected calibration error of the roof pose (the report's 1 sigma: 15 / 21 mm), as designed.

## 6. What is not known / not done

- **Nothing here was verified on a real flight or with a lab calibration.** The lens, timing and blur come from two 4.5 min and 50 s recordings of a hand-moved marker and from roof recordings without ground truth.
  Held-out scoring was used, but two sessions on one day is thin.
- The effective exposure (finding 3) is inferred from blur and detection, not measured on the sensor.
- `latency_s` 0.040 comes from the fit; the mocap system's own latency is not separated from the camera's (an LED test would).
- The real-camera simulation reproduces blur and softness in the image, not rolling-shutter skew, lighting changes, glare, vibration with the propellers on, or auto-exposure drift.
- The marker size / corner loss degeneracy (finding 5) is unresolved without calipers.
- The velocity-loop gains of `magis_control` were not retuned for the 15-25 Hz camera odometry; only the speed limits were lowered.
- Only the `make` targets were exercised in Docker on this machine (12 cores, load 11-14); the simulation ran at 0.4-0.9 real time with 4 drones.

## 7. Recommendations for the real system

1. `make aruco_calib` (lens), then `locate_roof_camera.py` with the board also on a table (the report warned that one flat station leaves the tilt ambiguous).
2. Fix or accept the 6 deg camera tilt; re-mount it or fly inside the visible area.
3. Light the room and check the real exposure (`v4l2-ctl -C exposure_time_absolute`, frame rate, brightness); a short exposure is worth more than any filter.
4. Fly camera odometry at <= 0.25-0.3 m/s until (3) is done.
5. Keep `latency_s` 0.040 unless an LED test says otherwise.

## 8. Files

New: `src/magis_aruco/magis_aruco/camera_realism.py`, `camera_degrade_node.py`; `src/magis_aruco/config/camera_error_c920.yaml`; `src/magis_gazebo/worlds/aruco_room_real.world`;
`src/magis_aruco/test/test_robustness.py` (committed), `test_blur_tilt.py`; `ekf_analysis/fit_camera_model.py`, `calibrate_realism.py`, `record_sim.py`, `analyze_sim_run.py`; this folder.
Changed: `ekf_core.py`, `ekf_node.py`, `geometry.py` (Phase 1, committed) and `ekf_core.py`, `ekf_node.py`, `detector_node.py`, `camera_node.py`, `flight_check.py`, `aruco_detect.launch.py`, `aruco_cameras.launch.py`, `setup.py`,
`sim.launch.py`, `c920_camera/model.sdf.xacro`, `aruco_sim_check.sh`, `Makefile`, `compare.py` (lab analysis config), the READMEs and `CLAUDE.md` (uncommitted).
Tests: 38 in magis_aruco and 7 in magis_mocap_udp pass (run with `pytest` directly, not `make test`).

Reproduce: `make sim_aruco_real_check 4`; fits: `make run CMD="python3 ekf_analysis/fit_camera_model.py mocap_bags/calib_20261117_134936 mocap_bags/test_20261117_135757"`,
`make run CMD="python3 ekf_analysis/calibrate_realism.py"`; sim against real: `make sim_aruco_real_check 4 ODOM=gazebo` with `record_sim.py` beside it, then `analyze_sim_run.py`.

## 9. Formation flights

Added `make sim_aruco_formation_check [N]` and `make sim_aruco_real_formation_check [N]` (headless, `formation_check.py`): take-off to one altitude layer per drone, then line (x) -> circle -> circle rotated 45 deg ->
line (y) -> line (x), each held 9 s (14 s with the slow real-camera controller), measured against Gazebo truth during the last seconds. Limits: formation RMS 12 cm, shape error 10 cm, camera-odometry RMS 8 cm,
minimum 3D separation 12 cm.

| run | formation RMS | shape error | camera odometry RMS | min 3D separation | result |
|---|---|---|---|---|---|
| ideal camera, 4 drones | 2.0-2.6 cm | 0.6-1.2 cm | 0.6-1.0 cm | 0.30 m | PASS, 100 %, 7-13 mm |
| real camera, 4 drones (two runs) | 3.0-4.2 cm | 0.6-1.0 cm | 2.7-3.9 cm | 0.30 / 0.33 m | PASS, 100 %, 34-40 mm |
| real camera, **uncalibrated lens**, 4 drones | 8.4-9.2 cm | 0.8-0.9 cm | 8.2-8.4 cm | 0.26 m | FAIL: the shapes are perfect, the whole formation sits 8.4 cm off (the calibration error) |
| real camera, 6 drones, timeouts relaxed (see below) | 3.7-4.4 cm | 0.9-1.6 cm | 3.6-4.5 cm | 0.15 m | formation PASS; drone 1 (lowest layer, z 0.7) 77 mm RMSE, 146 mm while moving: FAIL of the odometry limit |

What the formation checks found:
1. **A drone above another hides its marker.** The first version kept collisions away with altitude layers but let the circle -> y-line transition pass a drone 17 cm above another with 2 cm horizontal offset: the lower marker was
   detected in 4 of 17 frames, the EKF coasted, and the drone ended 0.2-0.45 m off its slot. The planner now tries every assignment of drones to slots, simulates the straight-line paths at the controller speed and takes the one with the largest
   horizontal clearance (identity assignment 0.07 m -> planned 0.27 m for that move). After that: 0.13 m -> 0.30 m minimum 3D separation, the check passes repeatably.
2. **The roof camera limits the swarm size and the layers.** Altitude layers up to 1.4 m put the outer slots at the edge of the picture (with the default 1 m spawn grid a drone climbing to 1.4 m at x = -1.08 leaves the image: pixel
   column 1910 of 1920); the shapes and the spawn grid must fit the visible area. Seven or more drones are also limited by the marker dictionary: ids 7-10 contain pairs at Hamming distance 2 (no error correction), ids 1-6 have distance >= 3.
3. **Six drones overload this simulation, not the estimator.** With six drones the machine's load average was 12-20 on 12 cores and the EKF received only 9.8 detection frames per simulated second (about 24 on the real
   path), with gaps up to 0.83 s and 9.5 % of the time in gaps longer than 0.3 s. That trips the new camera watchdog (170 events) and the controllers' own 0.3 s odometry timeout ("odom lost: releasing rpty"); a released
   drone drifts away under the simulated drift model. With `cam_timeout:=0.8` and `odom_timeout:=0.8` the same flight passes. For many drones use a bigger machine, fewer cameras frames per drone or those timeouts.
4. `aruco_sim_check.sh` printed only the last 20 lines of the evaluation, which hid the first drones of a 6-drone swarm (here the failing one): it now prints the whole summary.

Not covered: more than 6 drones, formations that change while moving (the shapes are held), and any wind beyond the drift model of `magis_x2/hardware.yaml`.

### 9.1 Reliability of the formation check on this machine (honest tally)

Four drones, real-camera picture, default timeouts (0.3 s camera watchdog, 0.3 s controller odometry timeout), final planner:
**3 of 6 runs passed**; the three failures were (a) a 1.2 s EKF excursion of drone 4 (z +1.3 m while hovering at the top layer; formation held, camera odometry RMS 16.5 cm), (b) drone 1 lost from the first
hold (21 % availability), (c) drones 1-2 off their slots in the two circle shapes (drone 2 85 % tracked). With both timeouts relaxed to 0.8 s the same flight passed (one valid run; the second run never
started: infrastructure). The ideal camera passed every time (3 of 3 formation runs, 4 of 4 waypoint runs).

The machine is the likely common cause: its load average was 19-22 on 12 cores while the simulation ran and also with nothing running (Firefox, desktop), the detection frames reach the EKF at 10-15 per simulated
second instead of ~24, and a gap above 0.3 s releases a controller; the recorded 6-drone run measured gaps up to 0.83 s. I could not prove it for each failing run (their logs were not kept) and (a) is a genuine
EKF excursion that I could not reproduce from recordings. Recommendation: run the checks on a quiet machine; on a loaded one use `ARGS="cam_timeout:=0.8" CONTROL_ARGS="max_vel_xy:=0.25 max_accel_xy:=0.6 odom_timeout:=0.8"`.

Added as a guard after (a): `reinit_jump_m` (0.4 m, real mode and the real sim profiles; 0 elsewhere): a re-initialisation from one detection is refused if it is further from the last good estimate than the drone could
have flown since (0.4 m + 1 m/s x gap) unless 30 consecutive attempts agree. It is neutral on the data I have (real session 3D median 30.3 -> 30.4 mm, tracking 95.3 -> 94.7 %, the calibration session and the simulation
recording unchanged), so its benefit against excursion (a) is not demonstrated. Unit tests: `test_blur_tilt.py`. Occasional single-frame depth spikes of 11-28 cm (about 0.15 % of the samples) remain in the replays.


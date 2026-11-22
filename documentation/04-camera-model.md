# 4. The real camera, measured and modelled

All values live in `src/magis_aruco/config/camera_error_c920.yaml`. Nothing is a guess: each came from a fit on recordings (two mocap sessions of 2026-11-17, roof recordings of 2026-11-12/13, real frames).

## What was fitted, and by which tool

| quantity | value | tool |
|---|---|---|
| lens | fx 1415.72, cx 966.61, cy 509.88, no distortion | `ekf_analysis/fit_camera_model.py` |
| lens an independent calibration would find | fx 1412.21, cx 958.91, cy 513.30 | same (calibration session alone) |
| camera latency | 0.040 s (camera stamps 60 ms early, stable to 1 ms over 273 s) | same |
| rolling-shutter readout | detector `readout_s` 0.030 | same |
| printed marker size | ~58.3 mm for 60 (`print_scale` 0.972; degenerate with corner loss) | same |
| image softness | PSF sigma 0.8 px (edge rise 2.5 px, real 2.4) | `ekf_analysis/calibrate_realism.py` |
| noise | std 1.9 grey levels | same |
| tone | black 91, white margin 221, floor 97 | same |
| JPEG | quality 95, ~380 KB/frame (real ~406 KB) | same |
| blur | configured exposure 5 ms, effective ~27 ms (`blur_scale` 5.5) | same |
| corner jitter at rest | 0.22 px (0.06 from image + 0.21 injected) | same |
| frame drops | 6 % of intervals are 66 ms | timing statistics |

Distortion terms did not generalise (held-out 1.02 -> 1.15 px) and are not used; the principal point did (1.11 -> 1.02 px). Held-out lens reprojection improved from 2.2 to 1.0 px.

## How the simulation applies it

1. Gazebo renders the *truth* lens through SDF `<lens>` intrinsics (SDF pixel convention = OpenCV + 0.5).
2. `camera_degrade_node` (using `camera_realism.py`) reads `/<cam>_gz/image_raw`, blurs each marker from its ground-truth image velocity, adds softness, tone curve, noise, JPEG, drops frames, delays by the latency, and publishes `/<cam>/image_raw/compressed` plus the *belief* `camera_info`.
3. Detector and EKF run unchanged, configured as on the real drones.

## Profiles

- `ideal`: no degradation, exact lens and pose.
- `real_calibrated`: belief lens = a good calibration's result; belief pose = truth plus the real calibration report's 1-sigma error (15 / 21 / 1 mm, 0.4 deg). This shows as a hover bias of about +15 / -17 mm in x / y, by design.
- `real_uncalibrated`: nominal lens and nominal-lens pose (z 2.935, truth ~3.05). Fails the closed-loop check at ~91 mm.

## Re-running the fits

```bash
make run CMD="python3 ekf_analysis/fit_camera_model.py mocap_bags/calib_20261117_134936 mocap_bags/test_20261117_135757"
make run CMD="python3 ekf_analysis/calibrate_realism.py"
```
Outputs: `evaluations/realism/lens_fit.json`, `calibration.json`; the real reference in `real_reference.json`.

## Not modelled

Rolling-shutter skew, lighting changes, glare, propeller vibration, auto-exposure drift.

# 5. The EKF

Theory, state layout and the original tuning guide stay in `src/magis_aruco/docs/EKF.md`. This page is the operating summary, with the options added in this branch.

## In brief

Measurement: eight marker corner pixels per frame. State: position, velocity, plus extra states (corner bias, roll/pitch when `estimate_tilt`). Constant-velocity prediction, gated updates, latency compensation, output extrapolated to "now". Roll/pitch of the output pass through a smoother.

## Behaviour added in this branch

| feature | parameters | default real / sim | why |
|---|---|---|---|
| camera watchdog | `camera_timeout_s` | 0.3 s | stop publishing `odom_filtered` when detections stop, so the controller's timeout fires (previously odometry froze and was re-published forever) |
| blur correction | `blur_edge_gain`, `blur_edge_onset` 0.2 px, `blur_exposure_s` 0.005 | 1.5 / 0 | motion blur shrinks the detected marker (1.5 px per px of blur); the corners are grown by the expected loss from the marker's image speed |
| level prior | `tilt_prior_deg`, `tilt_prior_rest_deg` 2, `tilt_tau` 1 s | 8 / 0 (free) | a drone is nearly level; free tilt makes depth sigma 2-6 cm and the drone "not tracked". Use 0 for hand-held plates |
| re-init guard | `reinit_jump_m`, `reinit_jump_window` 3 s, `reinit_jump_confirm` 30 | 0.4 / 0 | refuse an implausible re-initialisation (false marker, wrong IPPE solution) |
| `fy` | from `camera_info` | always | non-square pixels were ignored |
| output covariance / stamp | | always | covariance grows with the extrapolation horizon; stamp = predicted time |
| clock reset | | always | stamp > 1 s behind resets the filter |
| `set_origin` | | always | refused while the drone moves |

Real mode (`make aruco`, `sim_aruco_real`) also uses `adaptive_q`, `r_px_x` 1.5, `estimate_tilt`, and the injected corner jitter. Plain `make sim_aruco` leaves tilt prior, blur correction and the re-init guard off.

## Effect

| data | before | after |
|---|---|---|
| real held-out session, 3D median / p95 / tracked | 38.4 / 191.6 mm / 92.6 % | 30.4 / 132 mm / 95.3 % |
| real depth bias | +23.1 mm | +0.7 mm |
| simulated real camera, fast motion median | 168 mm | 68 mm |
| simulated, slow motion median | 52 mm | 29 mm |
| velocity RMSE | 0.20 m/s | 0.08 m/s |

## Tuning pointers

- Override per run: `ekf_tilt_prior:=0`, `ekf_blur_gain:=0`, `cam_timeout:=0.8`.
- The 60 mm closed-loop limit was set for the ideal camera and unchanged.
- Single-frame depth spikes of 11-28 cm (~0.15 % of samples) remain in replays.
- The `magis_control` velocity gains were not retuned for 15-25 Hz camera odometry; only speed limits were lowered.

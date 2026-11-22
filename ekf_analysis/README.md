# ekf_analysis — how good is the ArUco EKF against the mocap?

```bash
make ekf_analysis BAG=mocap_bags/<bag> MARKER_MM=60          # report + 10 figures + csv
make ekf_sweep    BAG=mocap_bags/<bag> MARKER_MM=60          # rank several EKF configurations on the same data
make ekf_analysis BAG=... MARKER_MM=60 EKF="r_px_x=1.0 z_q_scale=1.0"   # try one configuration
```
Needs a bag from `make mocap_record` (with `make aruco` running) and `calibration/output/cameras_mocap.yaml`
(`make mocap_extrinsics`). A bag without `/cam1/markers` but with `/cam1/image_raw/compressed` works too: the markers are
detected offline with the live detector's parameters (`detect_offline.py`, cached as `<bag>/markers_offline.npz`). Results: `ekf_analysis/results/<bag>/report.md` (open it in VS Code / GitHub: tables + figures).

## What it compares (all in the mocap frame, truth = mocap plate moved to the drone base_link)
| source | |
|---|---|
| `raw` | single-frame PnP of every detection (what the EKF is fed) |
| `ekf` | the EKF core (`magis_aruco.ekf_core`, real-camera config of `make aruco`) **replayed offline** on the recorded detections |
| `live_in`, `live_ekf` | `/drone1/odom_in`, `/drone1/odom_filtered` as recorded live (if present) |

The EKF is a drone filter: inside it the marker is **level** (roll / pitch are not states). If the plate was held
upright (side camera), the replay runs in a virtual frame rotated so the plate's mean normal is "up" (`FRAME=auto`,
or force `FRAME=mocap|plate_up`) and rotates the results back.

## Figures
| | |
|---|---|
| fig01 | trajectory top / side view, camera |
| fig02 | x y z over time: mocap, raw, EKF |
| fig03 | errors over time (3D, depth, attitude), speed, tracking / dropouts |
| fig04 | error histograms and CDFs |
| fig05 | error vs distance, viewing angle, speed |
| fig06 | error split into depth (along the camera ray) and lateral |
| fig07 | lag, fast-motion zoom, jitter at rest |
| fig08 | EKF health: NIS vs gate, error vs the filter's own sigma |
| fig09 | velocity vs mocap |
| fig10 | depth bias vs marker tilt (level-marker model) and vs distance (scale vs offset) |

## Findings on `test_20261117_135757` (side camera, plate held upright, 60 mm marker)
- Live `odom_filtered` was **empty**: the EKF rejected every update (upright marker breaks its level-marker model).
- Replayed in the plate-up frame the EKF tracks 92 %: **lateral 12 mm** (raw 40), **attitude 7.7 deg** (raw 35, PnP tilt
  flips removed), but **depth worse** (185 vs 101 mm RMSE) - a model bias that grows with the marker's tilt from level
  (+4 % of distance at < 5 deg, +12 % at 20-30 deg). Noise tuning does not remove it (`ekf_sweep`: best 164 mm).
- Raw PnP has a **constant +45 mm depth offset** (not a scale error): calibration along the viewing direction; recalibrate
  with more tilted / varied plate poses or give the measured pivot (`make mocap_extrinsics ... ARGS="--pivot x,y,z"`).
- For a meaningful EKF test: camera looking **down**, marker **flat** (as on the drone).

## Findings on `rosbag2_2026_11_17-19_27_58` (side camera, plate upright and hand-moved, 60 mm marker, 280 s) -> `estimate_tilt`
- Live `odom_filtered` empty again: 0 updates, 4525 rejected, 338 re-inits. Cause: the EKF modelled the marker as **level**
  (roll / pitch not states), so any tilt is foreshortening it cannot explain. The replay in the mocap frame reproduces this exactly.
- New EKF option **`estimate_tilt`** (roll / pitch as random-walk states seen through the corners; on by default for `mode:=real`,
  off in the sim). Replay, same coverage (~68 % of frames):

  | | 3D RMSE | depth RMSE (bias) | lateral | lag | mocap frame (= live) |
  |---|---|---|---|---|---|
  | raw PnP | 109 mm | 100 (+61) | 44 | -7 ms | |
  | EKF before | 189 mm | 189 (+146) | 12 | -12 ms | 0 % accepted, no output |
  | EKF `estimate_tilt` | **112 mm** | 111 (+71) | **18** | -5 ms | 97 % accepted, 87 % tracked |

  Same on `test_20261117_135757`: 186 -> 106 mm. Roof-camera bag (`bag_analysis`, the drone geometry, no ground truth):
  z one-step prediction error median 40 -> 18 mm, p90 112 -> 66 mm; z lift lag 132 -> 66 ms, undershoot -31 -> -5 mm;
  rejects 2016 -> 620, re-inits 139 -> 68; cost: z jitter at rest 3.8 -> 5.6 mm.
- Noise tuning beyond that is flat: sigma_acc 0.75-3, z_q_scale 0.15-0.6, sigma_tilt 0.5-2 all land at 110-113 mm and the best
  value differs between the two bags, so the defaults stay. (`r_px_x` lower looks right from NIS 0.3 but scores worse; with
  `max_track_sigma` off, a few re-init runaways at 3 m dominate: keep it at 0.10.) The plate never stopped, so the adaptive rest /
  move thresholds could not be judged on these bags.
- What is left is the **raw depth offset**, +44 mm median, constant with distance, larger at oblique views (+37 mm at 0-10 deg,
  +70 mm at 20-30 deg): mocap extrinsics / marker-on-body offset, not the filter. Recalibrate as described above.


## Camera-model tools (2026-11-22): how the simulated camera was made realistic
| tool | what |
|---|---|
| `fit_camera_model.py CAL_BAG TEST_BAG` | lens (fx, principal point), time offset, rolling shutter, corner loss, marker size, fitted on the mocap sessions; each model is scored on the OTHER session (held out). Provenance of `src/magis_aruco/config/camera_error_c920.yaml` -> `evaluations/realism/lens_fit.json` |
| `calibrate_realism.py` | fits the picture degradation (`magis_aruco/camera_realism.py`: softness, noise, blur factor, JPEG) so that the real detector sees what it sees on the real camera: edge rise, corner jitter, detection and edge loss against blur -> `evaluations/realism/calibration.json` |
| `record_sim.py` + `analyze_sim_run.py` | record a simulation run (`make sim_aruco_real_check 4 ODOM=gazebo`) and compare it with the real camera: detection against blur, EKF error by speed, with and without the 2026-11 EKF changes -> `evaluations/realism/sim_vs_real.md` |

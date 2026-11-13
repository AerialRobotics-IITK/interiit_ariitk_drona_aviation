# bag_analysis: offline study of a real recording

Analysis of one rosbag of the real setup (single roof C920, hand-moved ArUco marker, drone 1, 35 min) and offline replay of the EKF on its detections.
Results and findings: **[REPORT.md](REPORT.md)**. There is no ground truth: the raw per-frame PnP (`/drone1/odom_in`) is the reference.

## Quick start
```bash
python3 -m venv v && v/bin/pip install numpy pandas matplotlib scipy opencv-python-headless pyyaml   # the system numpy 2 breaks the system matplotlib
./run_all.sh                                   # extract.py (bag -> csv/) and the analysis a1..a4 on the RECORDED filter -> stats/, figs/
```
The bag itself (`../rosbag2_*`, 6.7 GB) is not in git.

## Replay of the EKF (old vs new core)
```bash
export OLD_CORE=/path/to/old/ekf_core.py       # only to compare with the previous constant-jerk filter (git show <old commit>:src/magis_aruco/magis_aruco/ekf_core.py)
python3 fit_camera.py                          # live camera (K, pose) from the bag -> csv/camera_fit.json (the calibrated pose is not in the bag)
python3 a5_replay.py new                       # or: old ; key=value overrides EkfConfig fields; prints the scores
python3 tune60.py out.json && python3 show.py out.json 20      # parameter grid (multiprocessing) and its ranking
python3 fig16.py                               # old vs new on three lifts -> figs/16_z_step_old_vs_new.png, stats/replay_*.json
python3 export_cv.py                           # new filter output as csv/odom_filtered_cv.csv + ekf_diag_cv.csv
FILT_SUFFIX=_cv python3 a2_plots.py            # any of a1..a4 on the new filter: outputs get the suffix (figs/*_cv.png, stats/*_cv.*), the originals stay
```

## Files
| File | What |
|---|---|
| `extract.py`, `cdr.py` | rosbag (sqlite3) -> `csv/`, own CDR parser, stdlib only |
| `common.py` | loading, time base, `FILT_SUFFIX` switch |
| `a1_stats_regimes.py` | descriptive statistics per regime -> `stats/descriptive_stats*.csv` |
| `a2_plots.py` | figs 01-11 + `summary_stats*.json` |
| `a3_events.py` | figs 12-14 (circles, z step, spikes) |
| `a4_filter.py` | fig 15 + `filter_stats*.json` (availability, coasting, covariance honesty) |
| `a5_replay.py` | replay of detections through an EKF core + scores (availability, one-step prediction error, rest noise, circles, z lift) |
| `fit_camera.py` | recover the live camera from raw poses + corners |
| `tune.py`, `tune2.py`, `tune60.py`, `tunez.py`, `show.py` | parameter grids and their ranking |
| `attitude_tuning/` | roll / pitch smoothing (`RpSmoother`) and yaw tuning on this bag: scripts, method, results ([README](attitude_tuning/README.md)) |
| `fig16.py`, `export_cv.py` | old-vs-new figure; export of the replayed filter in the recorded csv format |
| `csv/`, `stats/`, `figs/` | data, numbers, plots (`*_cv` = new constant-velocity filter) |

# Both recordings replayed through the current magis_aruco filter

The recorded `/cam1/markers` of both bags, replayed offline through the **current** EKF (`src/magis_aruco`: constant-velocity EKF, roll / pitch
smoother, NaN-safe `pnp_world`) inside the Foxy image (OpenCV 4.2, as on the live run). One row per camera frame.

| File | What |
|---|---|
| `odom_filtered_replay_20261113.csv` | `rosbag2_2026_11_13-20_39_32` (17.6 min, 60 mm marker): live config recovered from the bag (calibrated camera pose, camera_info K fx 1360.887, live `world_offset` [0.108, -0.019, -0.029] m and `attitude_offset_deg` [1.735, 0.412, -0.252], found as an exact constant difference between the replayed and the recorded `odom_in`) |
| `odom_filtered_replay_20261112.csv` | `rosbag2_2026_11_12-19_54_20` (35.4 min, hand-moved 60 mm marker), camera from `../csv/camera_fit.json`, no offsets |
| `stats_*.json` | the numbers of the findings page (output of `analyse.py` / `analyse_old.py`) |

Columns: `stamp` (exposure time), `det` (marker detected), `acc` (EKF accepted the frame), `tracking` (the node would publish), `move` (motion level 0..1),
`nis`; filtered `x y z vx vy vz roll pitch yaw` (m, m/s, deg; the node's published values), `sig_xy sig_z` (1-sigma, m);
`px .. pyaw` = the filter's prediction for this frame made **before** fusing it (held-out); `rx .. ryaw` = the raw per-frame PnP pose (= `odom_in`); `side_px` marker side in pixels.

Reproduce (repo root; the bag itself is not in git):
```bash
cd bag_analysis/replay_current && python3 extract_20261113.py          # bag -> odom_in.csv, odom_filtered.csv, markers.csv (here)
cd ../.. && docker run --rm -v $PWD:$PWD -w $PWD magis-sim:foxy python3 bag_analysis/replay_current/replay_full.py src/magis_aruco \
    bag_analysis/replay_current/markers.csv bag_analysis/replay_current/odom_filtered_replay_20261113.csv
docker run --rm -v $PWD:$PWD -w $PWD magis-sim:foxy python3 bag_analysis/replay_current/replay_old.py src/magis_aruco \
    bag_analysis/csv/markers.csv bag_analysis/replay_current/odom_filtered_replay_20261112.csv
cd bag_analysis/replay_current && python3 analyse.py && python3 analyse_old.py     # needs pandas (the bag_analysis venv)
```
(`analyse.py` reads `new_filtered.csv`, `odom_in.csv`, `odom_filtered.csv` and `analyse_old.py` reads `old_new_filtered.csv`, all in this folder:
symlink the replay outputs to those names first, e.g. `ln -s odom_filtered_replay_20261113.csv new_filtered.csv`.)

# Roll / pitch / yaw tuning on the real bag

No ground truth: the score is the held-out one-step error (the filter's prediction vs the NEXT raw PnP frame, before that frame is fused;
its noise is independent of the estimate, so minimising it minimises the error vs the truth) during motion, plus the jitter while the marker lies still (0-6 min).
Run inside this folder with the bag_analysis venv (see ../README.md):
```
python prep.py            # per-frame PnP roll / pitch / yaw -> frames.npz
python replay_ekf.py ekf_base.csv     # full EKF replay: motion level + accepted flags per frame (tune_smooth.py needs it)
python tune_smooth.py     # RpSmoother grid (rp_tau moving x rp_tau_rest still) -> smooth.json
python tune_yaw.py        # sigma_angacc / sigma_angacc_rest grid (9 full replays in parallel) -> yaw.json
```
Result (defaults in ekf_core.EkfConfig / config/ekf.yaml), full replay, 60 mm marker at ~3 m:

| rest jitter / held-out RMS while moving [deg] | raw PnP | fixed 0.3 s low-pass | small Kalman filter (earlier) | **RpSmoother** (`rp_tau` 0.05 s, `rp_tau_rest` 1 s) |
|---|---|---|---|---|
| roll  | 3.94 / - | 1.18 / 6.64 | 0.84 / 5.98 | **0.80 / 5.96** |
| pitch | 2.62 / - | 0.82 / 6.46 | 0.60 / 5.61 | **0.55 / 5.70** |

Yaw (EKF): `sigma_angacc_rest` 0.5 -> 0.1, rest jitter 0.30 -> 0.26 deg (raw 0.52), held-out RMS 2.25 deg either way; `sigma_angacc` 3 was already best.
The simple adaptive smoother is as good as the Kalman version, so it replaced it.

The absolute tilt is only as good as the PnP of a ~28 px marker: a 10 deg tilt changes its edge lengths by ~0.1 px, and the
marker's rest tilt differed by up to +-15 deg between placements on the floor. Filtering removes the noise, not that.

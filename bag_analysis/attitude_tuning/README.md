# Roll / pitch / yaw tuning on the real bag

No ground truth: the score is the held-out one-step error (the filter's prediction vs the NEXT raw PnP frame, before that frame is fused;
its noise is independent of the estimate, so minimising it minimises the error vs the truth) during motion, plus the jitter while the marker lies still (0-6 min).
Run inside this folder with the bag_analysis venv (see ../README.md):
```
python prep.py            # per-frame PnP roll / pitch / yaw + tilt covariance -> frames.npz
python replay_ekf.py ekf_base.csv     # full EKF replay: motion level + accepted flags per frame (tune_rp.py needs it)
python tune_rp.py A2 && python tune_rp.py 2    # RpFilter grids -> stageA2.json, stage2.json
python tune_yaw.py        # sigma_angacc / sigma_angacc_rest grid (9 full replays in parallel) -> yaw.json
```
Result (defaults in ekf_core.EkfConfig / config/ekf.yaml), full replay, 60 mm marker at ~3 m:

| | raw PnP | before | tuned |
|---|---|---|---|
| roll  rest jitter / held-out RMS (moving) | 3.94 deg / - | 3.16 / 7.71 | **0.84 / 5.98** |
| pitch rest jitter / held-out RMS (moving) | 2.62 deg / - | 2.21 / 7.34 | **0.60 / 5.61** |
| yaw   rest jitter / held-out RMS (moving) | 0.52 deg / - | 0.30 / 2.25 | **0.26 / 2.25** |

The absolute tilt is only as good as the PnP of a ~28 px marker: a 10 deg tilt changes its edge lengths by ~0.1 px, and the
marker's rest tilt differed by up to +-15 deg between placements on the floor. Filtering removes the noise, not that.

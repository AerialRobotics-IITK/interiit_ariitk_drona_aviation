# Rosbag analysis — single roof camera, hand-moved ArUco marker (drone1)

Bag: `rosbag2_2026_11_12-19_54_20` (35.4 min, 6.7 GB, mostly images). Used: `/cam1/markers`, `/drone1/odom_in` (raw PnP),
`/drone1/odom_filtered` (EKF), `/drone1/aruco_ekf/diag`, `/rosout`. `/cam1/image_raw/compressed` is empty in the bag; only the 2 fps debug image was recorded.

Everything is reproducible with `./run_all.sh`. Data → `csv/`, numbers → `stats/`, plots → `figs/`.

**Caveat:** there is no ground truth. "Raw" = per-frame PnP, used as the reference for the filter; both can be biased
(see finding 6). The marker was moved by hand (arm visible in the debug frames), so tilt, speed and jerk are far from drone-like.

Timeline: 0–6 min marker static on the floor (the clean noise reference), then ~29 min of random motion: lifts to ~1 m, small circles (r ≈ 10–18 cm, 5 found), moves to random points, fast waving up to 3–5 m/s peaks.

## Headline: the camera/PnP layer is good; the EKF is what hurts

| | at rest (6 min) | moving (29 min) |
|---|---|---|
| marker lost in camera frames | 0.03 % | 7.4 % (22–34 % above 0.5 m/s) |
| raw PnP noise σ (robust) x / y / z | 1.5 / 2.5 / 16.9 mm | – |
| EKF output silent (no `odom_filtered`) | 0 % | **13.7 %** (247 gaps, median 0.56 s, max 9.1 s) |
| EKF vs raw, median abs error x / y / z | – | 7 / 10 / 57 mm |
| EKF vs raw, 3D error > 10 cm / > 30 cm | – | 29 % / 7 % |

## Findings (most important first)

1. **The EKF throws away valid detections, then publishes garbage.** In all 247 filter-silence gaps raw detections *were* arriving (3296 raw odoms during the silences).
   The gate (χ² 99.8 %, 8 DOF on the four corners with r_px_x = 0.6 px in `ekf.yaml`) rejects measurements while the hand moves
   (3512 rejected = 6.6 % of updates, 120 per motion-minute, NIS > 7.8 in 18 % of seconds and > 100 in 3 %); after 15 consecutive rejects it re-inits (210 re-inits, 313 "tracking lost" events).
   Fig 09, 15. Reject bursts coincide exactly with fast-motion periods (min 13–15, 19–20, 24–25, 27–35).
2. **Filtered error is largest just before it stops publishing** (median 3D error 62 cm in the last 50 ms, 41 cm at 100–200 ms, vs 5 cm when stable; 68 % of the > 50 cm errors are within 0.3 s of a dropout) and is also large for ~1 s after a re-init
   (Fig 14, 15). This is the coasting extrapolation of a stale / noisy velocity (|vz| up to 5.6 m/s, filtered z ranges −2.0 … +2.2 m, x up to 2.2 m — 4 % of filtered samples are outside the room; **10 % of filtered z samples are below the floor vs 2 % for raw**).
   Any controller consuming `odom_filtered` would see these spikes and the 0.5–9 s holes.
3. **Dropouts are motion blur / tilt, not geometry.** Loss rate vs speed: 0.03 % (<0.05 m/s), 4 % (0.2–0.5), 22 % (0.5–1), 34 % (1–1.5 m/s). It rises with radius too (3 % → 16 % at 0.9–1.2 m) but that is partly speed/tilt. In the one lost-while-fast debug frame I inspected (`figs/frames/fast_lost.jpg`) the marker is hand-held and visibly tilted; I could not confirm blur at the 960x540 debug resolution.
   Median dropout = 4 frames (130 ms), p95 = 17 frames, max 99 frames (3.3 s). `exposure_s` in the messages is a constant 5 ms, i.e. nominal, the real C920 auto-exposure is probably longer in this dim room (images are dark) → set manual exposure (`v4l2-ctl`) to ≤ 3–5 ms and raise gain/light.
4. **z is the weak axis (as the geometry predicts).** z comes only from the apparent marker size: `z = 3.017 − 82.85/side_px` fits the raw data (implied marker 60.9 mm, camera height 3.017 m). Median marker side is 32 px (28 px on the floor, 41 px at 1 m). σ_z = 16.9 mm at rest vs 1.5–2.5 mm in x/y, 7–10× worse; high-pass noise grows to ~30 mm when the marker is low (z < 0.5 m, small marker) and in the image corners.
   Raw |vz| median is 0.45 m/s vs |v_xy| 0.15 m/s from the same data → mostly noise. A bigger marker or a lower camera helps directly: σ_z ∝ z_cam² / (marker size).
5. **EKF z is slow and biased relative to raw.** After a lift 0 → 1 m the filtered z lags raw by ~100–150 ms (best time-shift for z = +140 ms, for x/y = 0 — x/y latency compensation is correct) and overshoots (Fig 13). `z_q_scale: 0.1` makes z sluggish. In motion filtered z is −45 mm (median) below raw with a long negative tail (p5 −400 mm).
6. **Filtered vs raw disagree at rest by a constant offset: z −34 mm (at the floor), y −6.4 mm, x −0.6 mm** (and z −54 mm at a second rest spot, −36 mm at a third, so it is systematic, not noise).
   The EKF is a flat-marker model on the same 4 corners; raw IPPE PnP leaves tilt free and is a known depth-biased estimator for small markers (28 px). Which one is right needs one ruler measurement: place the marker at a known height and compare. The measured rest height is 17 mm (filtered) / 52 mm (raw) for a marker lying on the floor, with `marker_dz` = 32 mm in the config. Neither is obviously zero.
7. **Static precision is excellent** (rest, 9 000 samples @ 25 Hz): raw σ = 1.9 / 2.4 / 16.7 mm (x/y/z), MAD-σ 1.5 / 2.5 / 16.9 mm, yaw σ 0.53°; filtered σ(MAD) = 0.56 / 0.68 / 2.4 mm, i.e. 3–7× smoother. Allan deviation of x/y/z has a slow-drift floor (~0.3 mm, 0.4 mm, 3 mm) beyond 2 s (Fig 07), tiny.
   Filtered rest data has heavy tails (kurtosis 55–80) from the first seconds / a few resets.
8. **Reported covariance is over-confident in motion.** Median reported σ_x = 17 mm; actual |error| p95 = 80 mm; z errors are within 3σ only 66 % of the time (x: 92 %). `pos_sigma_m` stays < 3 cm in the median even while the output is 60 cm off right before a dropout.
9. **Timing / pipeline.** Camera delivers 28.4 fps avg (target 30; 25.3 minimum) and frame intervals are bursty (peaks at 33, 64–68 and 100 ms → missed frames of the camera/driver, mean interval 41 ms ≈ 24 fps effective); the detector reports only ~25 fps (17 minimum, worst in fast-motion periods). Capture→`odom_in` latency is 122 ms median (100–246 ms); the EKF compensates it correctly in x/y. 338 raw gaps > 0.2 s (199 s total, max 6.2 s). Filtered stream: 100 Hz nominal, jittery (p99 16 ms).
10. **Yaw** is fine at rest (0.53°) but 139 raw frame-to-frame jumps > 10° (up to ±171°) happen in motion: IPPE ambiguity / blurred corners flipping the marker.
11. **False IDs**: 94 frames with two markers (IDs 3,4,5,7,8,9,10; 67× ID 10; median 64 px, some 10 px or > 100 px) — spurious detections on the floor boards/hand, all ID 1 is the real one. Probably harmless since the EKF only follows the configured drone IDs, but a 3×3 dictionary has little rejection margin, so keep an eye on it.
12. **Circles** (Fig 12, `stats/circle_fit_stats.csv`): 5 small hand circles detected. Radial residual of the circle fit is *worse* after filtering in all 5 (raw 20–51 mm vs filtered 24–55 mm; z std 23–163 mm raw vs 63–189 mm filtered) → the EKF does not improve (and slightly degrades) the circular path during manoeuvres.

## What to do (priority order)
1. **Do not feed the controller `odom_filtered` as is during fast motion.** Quick wins in `ekf.yaml`/real launch: raise `r_px_x` (≥ 1.5, you already do for real runs — check the launch override took effect) and loosen/robustify the gate (inflate R by the motion level / blur instead of a hard 99.8 % cut), reinit from the *latest* detection after 3–5 consecutive rejects instead of 15, never extrapolate more than ~100 ms (`coast_time` 0.3 → 0.1) and clamp |v|, |vz| and z ∈ [0, ~2.2] before publishing.
2. **Increase detectability while moving**: manual camera exposure ≤ 4 ms, more light, check the camera really runs 1080p MJPG at 30 fps without USB bandwidth drops (bursty intervals), make detector keep up (run on every frame, ROI around the last position).
3. **Fix z**: larger marker, or fuse z with an independent source (e.g. the drone's barometer/range sensor); at least fit EKF z from the flat-marker model (it is 7× smoother) but raise `z_q_scale` so it does not lag; measure the true rest height to settle the 34–54 mm EKF/raw offset and tune `corner_grow_px`/`marker_dz` accordingly.
4. Record again with the marker moved by a **drone-like profile** (≤ 1 m/s, flat) to separate hand/tilt effects from filter problems; add a tape-measure ground-truth grid (known points on the floor) so absolute accuracy can be quantified.

## Files
- `csv/odom_in.csv`, `odom_filtered.csv` (pose, velocity, yaw, covariance diag; `t` = header stamp, `bag_t` = recording time), `markers.csv` (per-marker corner pixels), `ekf_diag.csv`, `rosout.csv`, `frames_enriched.csv` (per camera frame: lost?, filtered pose/speed), `aligned_30hz.csv` (raw+filtered resampled), `debug_image_times.csv`.
- `stats/descriptive_stats.csv` (mean, median, std, variance, MAD, robust σ, IQR, percentiles, RMS, skew, kurtosis for every signal, rest and all), `summary_stats.json`, `filter_stats.json`, `circle_*.csv`.
- `figs/`: 01 overview · 02 per-minute paths · 03 3D/heatmap · 04 timing · 05 dropouts · 06 marker size/z noise · 07 static noise + Allan · 08 raw vs filtered · 09 EKF diagnostics · 10 filtered pathologies · 11 yaw · 12 circles · 13 z step · 14 spike zoom · 15 coasting/availability. `figs/frames/` = 6 debug frames (rest, lost while fast, edge, …).

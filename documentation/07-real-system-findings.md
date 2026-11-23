# 7. Findings about the real system, and what to do

## Findings

1. **The lens was never calibrated and it costs ~9 cm.** Nominal fx 1360.9 vs fitted 1415.7 (4 %). With the nominal lens the camera odometry had a bias of ~50 mm in y and 55-75 mm in z (measured earlier in a degraded-picture simulation, since removed); a calibrated lens is the fix. The `corner_grow_px` 1.232 of the calibration report was mostly lens error (about 0.9 of 1.23 px); after a lens calibration expect ~0.4-0.8, and use ~0.8 with the blur correction.
2. **Camera stamps are 60 ms early.** `latency_s` 0.100 is really ~0.040 (stable to 1 ms over 273 s, same in every independent fit). Default changed. An LED test would confirm it.
3. **The camera blurs like a ~27 ms exposure, not the 5 ms set.** The marker is lost above ~0.4 m/s at 2 m (real roof recording: 22-34 % lost above 0.5 m/s). Likely the exposure setting is not honoured (auto exposure in a dim room; real frames run at 25-28 fps, not 30) or the room is too dark. Camera odometry needs a slow controller until fixed.
4. **The calibrated roof camera sees only part of the room.** 6 deg off vertical toward -x, +y, principal point 30 px high: at 1 m it sees y > -0.45. Re-mount it, or fly inside x in [-1.4, 1.2], y in [-0.4, 1.0].
5. The marker prints ~2.8 % under nominal (58.3 mm for 60); size and corner loss are degenerate in the fit, so this is reported, not claimed.
6. Distortion terms do not generalise and are not used; the principal point does.

## Recommendations

1. Run `make aruco_calib` (lens), then `locate_roof_camera.py` with the board also on a table (one flat station leaves the tilt ambiguous).
2. Fix or accept the 6 deg tilt.
3. Light the room and check the real exposure: `v4l2-ctl -C exposure_time_absolute`, frame rate, brightness. A short exposure is worth more than any filter.
4. Fly camera odometry at <= 0.25-0.3 m/s until (3) is done.
5. Keep `latency_s` 0.040 unless an LED test says otherwise.

## Unknowns

- Effective exposure is inferred, not measured on the sensor.
- Mocap latency is not separated from camera latency.
- Marker size / corner loss degeneracy needs calipers.
- Occasional EKF excursions (one seen in a formation run) were not reproduced from recordings.

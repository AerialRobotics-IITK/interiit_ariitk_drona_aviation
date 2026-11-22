# Simulated camera chain vs the real camera

recording `rec_shadow.npz` (41226 truth samples, 1348 camera frames)

## Detection probability against blur (blur px = image speed x 5 ms, the same definition as on the real recordings)

| blur px | P(detected) sim (Gazebo chain) | n | P(detected) real (hand-moved marker, mocap) |
|---|---|---|---|
| 0-0.25 | 1.00 | 2889 | 0.99 |
| 0.25-0.5 | 1.00 | 190 | 0.99 |
| 0.5-1 | 1.00 | 202 | 0.99 |
| 1-1.5 | 0.96 | 204 | 0.85 |
| 1.5-2.5 | 0.29 | 116 | 0.40 |
| 2.5-4 | 0.00 | 22 | 0.08 |
| 4-99 | nan | 0 | 0.00 |

## EKF as in the real run (tilt prior 8 deg, blur correction 1.5), against Gazebo truth (mm; velocity in m/s)

| phase | samples | 3D median | 3D p95 | 3D RMSE | z bias (median) | velocity RMSE |
|---|---|---|---|---|---|---|
| ground | 1691 | 5.4 | 20.4 | 10.0 | +1.0 | 0.012 |
| hover (< 5 cm/s) | 2899 | 25.6 | 38.6 | 26.8 | -24.9 | 0.020 |
| slow (0.05-0.3 m/s) | 402 | 28.8 | 105.6 | 52.3 | -24.3 | 0.078 |
| fast (> 0.3 m/s) | 217 | 68.3 | 193.3 | 96.8 | -66.5 | 0.077 |

## EKF before these changes (free tilt, no blur correction), against Gazebo truth (mm; velocity in m/s)

| phase | samples | 3D median | 3D p95 | 3D RMSE | z bias (median) | velocity RMSE |
|---|---|---|---|---|---|---|
| ground | 1637 | 6.8 | 24.8 | 13.1 | +1.6 | 0.012 |
| hover (< 5 cm/s) | 2886 | 27.2 | 42.6 | 28.8 | -26.1 | 0.025 |
| slow (0.05-0.3 m/s) | 398 | 51.6 | 187.5 | 93.1 | -49.5 | 0.136 |
| fast (> 0.3 m/s) | 199 | 167.9 | 238.5 | 175.2 | -161.6 | 0.198 |

## Real camera (mocap truth, hand-moved marker; 270 s, 4.5k frames), same EKF configurations

| configuration | 3D median | 3D p95 | 3D RMSE | depth bias |
|---|---|---|---|---|
| baseline: refit lens + extrinsics, corner grow 0.84, free tilt  [test session, 270 s] | 38.4 | 191.6 | 87.2 | +23.1 |
| + blur correction 1.5  [test session] | 35.2 | 122.6 | 64.7 | -14.5 |
| + blur correction 1.5 + tilt prior 8 deg  [test session] | 30.4 | 132.0 | 69.6 | +0.7 |
| baseline  [calibration session, 50 s] | 49.3 | 139.9 | 78.5 | -25.9 |
| + blur correction 1.5 + tilt prior 8 deg  [calibration session] | 46.8 | 155.0 | 81.0 | -16.4 |

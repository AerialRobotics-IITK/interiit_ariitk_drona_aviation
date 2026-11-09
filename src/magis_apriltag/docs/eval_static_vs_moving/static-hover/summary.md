# Camera odometry vs Gazebo ground truth

Run: detector = isaac, camera_res = 1280x720x30, tag_size = 0.12, drones = ['drone1'], recorded = 2026-11-09 06:22:25, sim_seconds = 52.0, estimate_samples = 1045, truth_samples = 5204; camera at [0.0, 0.0, 4.0]

error = estimate - truth, in millimetres (yaw in degrees). *Airborne* = truth altitude above 0.50 m. A flat tag seen from far away has its worst error in z; height comes from the apparent size of the tag.

## Flying

| drone | n | rate Hz | max gap s | x RMS | y RMS | z RMS | horiz RMS | horiz p95 | horiz max | z bias | yaw RMS deg | best lag ms |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| drone1 | 889 | 20.1 | 0.14 | 0.5 | 0.5 | 11.0 | 0.7 | 1.0 | 1.4 | 7.0 | 0.12 | 0 |
| **all** | 889 |  |  | 0.5 | 0.5 | 11.0 | 0.7 | 1.0 | 1.4 | 7.0 | 0.12 |  |

## All samples (includes drones on the ground, the worst case)

| drone | n | rate Hz | max gap s | x RMS | y RMS | z RMS | horiz RMS | horiz p95 | horiz max | z bias | yaw RMS deg | best lag ms |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| drone1 | 1043 | 20.1 | 0.14 | 0.5 | 0.5 | 10.9 | 0.7 | 1.0 | 1.4 | 6.9 | 0.13 | 0 |
| **all** | 1043 |  |  | 0.5 | 0.5 | 10.9 | 0.7 | 1.0 | 1.4 | 6.9 | 0.13 |  |

`best lag` (flying samples only): the time shift of the truth that fits the estimate best; negative = the estimate is late (shows the past).

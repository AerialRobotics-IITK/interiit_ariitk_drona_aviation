# Camera odometry vs Gazebo ground truth

Run: detector = isaac, camera_res = 1280x720x30, tag_size = 0.12, drones = ['drone1'], recorded = 2026-11-09 06:23:39, sim_seconds = 47.3, estimate_samples = 959, truth_samples = 4738; camera at [0.0, 0.0, 4.0]

error = estimate - truth, in millimetres (yaw in degrees). *Airborne* = truth altitude above 0.50 m. A flat tag seen from far away has its worst error in z; height comes from the apparent size of the tag.

## Flying

| drone | n | rate Hz | max gap s | x RMS | y RMS | z RMS | horiz RMS | horiz p95 | horiz max | z bias | yaw RMS deg | best lag ms |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| drone1 | 773 | 20.3 | 0.63 | 4.0 | 3.6 | 11.1 | 5.4 | 7.7 | 59.8 | -0.2 | 1.14 | 0 |
| **all** | 773 |  |  | 4.0 | 3.6 | 11.1 | 5.4 | 7.7 | 59.8 | -0.2 | 1.14 |  |

## All samples (includes drones on the ground, the worst case)

| drone | n | rate Hz | max gap s | x RMS | y RMS | z RMS | horiz RMS | horiz p95 | horiz max | z bias | yaw RMS deg | best lag ms |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| drone1 | 958 | 20.3 | 0.63 | 3.8 | 3.5 | 11.6 | 5.1 | 7.5 | 59.8 | 0.2 | 1.17 | 0 |
| **all** | 958 |  |  | 3.8 | 3.5 | 11.6 | 5.1 | 7.5 | 59.8 | 0.2 | 1.17 |  |

`best lag` (flying samples only): the time shift of the truth that fits the estimate best; negative = the estimate is late (shows the past).

# Camera odometry vs Gazebo ground truth

Run: detector = isaac, camera_res = 1280x720x30, tag_size = 0.12, drones = ['drone1', 'drone2'], recorded = 2026-11-08 07:26:33, sim_seconds = 31.9, estimate_samples = 1434, truth_samples = 6322; camera at [0.0, 0.0, 4.0]

error = estimate - truth, in millimetres (yaw in degrees). *Airborne* = truth altitude above 0.50 m. A flat tag seen from far away has its worst error in z; height comes from the apparent size of the tag.

## Flying

| drone | n | rate Hz | max gap s | x RMS | y RMS | z RMS | horiz RMS | horiz p95 | horiz max | z bias | yaw RMS deg | best lag ms |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| drone1 | 550 | 22.7 | 0.14 | 2.4 | 2.0 | 10.5 | 3.1 | 5.5 | 15.8 | -1.3 | 0.72 | 0 |
| drone2 | 563 | 22.7 | 0.14 | 2.7 | 2.0 | 10.8 | 3.3 | 6.0 | 16.9 | 1.2 | 0.67 | 0 |
| **all** | 1113 |  |  | 2.5 | 2.0 | 10.7 | 3.2 | 5.9 | 16.9 | -0.1 | 0.70 |  |

## All samples (includes drones on the ground, the worst case)

| drone | n | rate Hz | max gap s | x RMS | y RMS | z RMS | horiz RMS | horiz p95 | horiz max | z bias | yaw RMS deg | best lag ms |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| drone1 | 717 | 22.7 | 0.14 | 2.3 | 1.8 | 10.7 | 2.9 | 5.3 | 15.8 | -0.9 | 0.64 | 0 |
| drone2 | 717 | 22.7 | 0.14 | 2.5 | 1.8 | 10.6 | 3.0 | 5.7 | 16.9 | 0.5 | 0.60 | 0 |
| **all** | 1434 |  |  | 2.4 | 1.8 | 10.6 | 3.0 | 5.5 | 16.9 | -0.2 | 0.62 |  |

`best lag` (flying samples only): the time shift of the truth that fits the estimate best; negative = the estimate is late (shows the past).

# 03. Analysis: commanded lines, trajectory figure and marker-detection loss figure

| | |
|---|---|
| Date | 2026-11-30 |
| Area | `monitoring/analysis/analyze.py` (`./docker/scripts/analyze.sh real_mocap_camera`) |
| Type | feature (analysis only, no flight code) |
| Status | run on recorded flights `20261130_014338`, `20261130_025741` and others; no number of the existing graphs changed |

## Summary
Every graph of `real_mocap_camera` that had no commanded curve now has one; each flown drone gets a trajectory figure and a
marker-detection figure.

## Motivation
* Graphs such as EKF-versus-mocap, IMU and attitude had no commanded line, so it was not visible what the drone had been told to do.
* The path figure was hard to read: one stray mocap track stretched the axes and the commands were thin dashes.
* A flight in which the camera lost the marker (the drone left the picture, or a look-alike marker took over) could only be found by reading logs.

## Changes
| Output | What it shows |
|---|---|
| all graphs of `ekf_vs_mocap_*`, `attitude_altitude`, `imu` | the commanded curve as a wide translucent ribbon under the actual curves: set point (position, velocity, height), low-level roll and pitch, reference yaw, commanded climb rate, commanded rates for the gyro, accelerometer expected from the set-point velocity. In camera axes the commanded attitude is rotated into the camera frame. |
| `droneK_trajectory.png` (new) | top view with the commanded path as a thick numbered line coloured by phase with arrows, over the EKF and mocap tracks; the camera's picture at flight height; height and distance from the command against time; phases and commands in words. The axes follow the commanded and EKF paths only. |
| `droneK_detection.png` (new) | when the camera lost the drone's marker (red bands), detections per second, the marker's pixel position (did it leave at an edge?), its size in pixels, the EKF state from the log, the list of losses. Also in `summary.txt`. |

The commanded curve is display only: it is a separate `cmd` field of a panel, never used by an error band, a phase table or the summary numbers.

A loss is decided on one tracked marker, not on the raw stream: the raw detections can hold the real marker and a look-alike with the same id in the
same frame. The tracker starts on the detection nearest the EKF, accepts only detections within 0.5 m (`GATE_M`) of the last one and takes the nearest
candidate again after 1.0 s (`REACQ_S`); a loss is a gap of more than 0.15 s (`DETECT_GAP_S`) in that track.

## How to use
```bash
./docker/scripts/analyze.sh real_mocap_camera [run]        # the figures are in analysis/real_mocap_camera/<run>/plots/
```
The detection figure needs the topic `/raw_aruco_detection/droneK/odom` in the bag; the pixel positions need the camera pose saved with the run (`params/ekf_*/camera_pose_used.yaml`).

## Verification
* `summary.txt` of run `20261130_005542` re-analysed before and after the commanded lines: identical.
* Run `20261130_014338`, drone 1: loss at 110.14 s with the marker last seen at pixel (1280, 46), near the top edge (it left the picture); the later gaps belong to a look-alike marker at the bottom of the picture (flagged by the `BACK` line).
* Run `20261130_025741`, drone 4: loss at 10.35 s in the middle of the picture while the marker's pose flipped during a tilt.

## Limitations
* The pixel position is projected from the detected position and ignores lens distortion.
* A `BACK` line means the detection returned far from where the marker was lost: the drone moved unseen, or another marker took over; check the pixel graph.
* The analysis prefers the camera-pose copy saved inside each run over today's file, so old runs keep the transform they were recorded with.

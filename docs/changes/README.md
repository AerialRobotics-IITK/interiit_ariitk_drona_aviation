# Change documents

One document per commit of a pull request: what changed, why, how to use it, how it was checked and what it does not cover.
Every document has the same sections (summary, motivation, changes, how to use, verification, limitations).

| # | Document | Area | Commit subject |
|---|---|---|---|
| 01 | [Jetson camera pose calibration and mocap alignment](01-jetson-camera-pose-calibration.md) | `calibration/` | calibration: locate_roof_camera.py reads the Jetson pole camera; flight-fit mocap alignment |
| 02 | [corner_grow_px 1.06 for the Jetson camera](02-corner-grow-px-jetson.md) | `src/magis_bringup/profiles/` | profiles: corner_grow_px 1.06 for the Jetson camera (real-camera, real-mocap-camera) |
| 03 | [Analysis: commanded lines, trajectory and detection-loss figures](03-analysis-commanded-trajectory-detection.md) | `src/magis_bringup/analysis/` | analyze: commanded lines, trajectory figure, marker-detection loss figure (real_mocap_camera) |
| 04 | [Camera-view geofence](04-camera-view-geofence.md) | `src/magis_swarm_control/` | swarm control: camera-view geofence (safety.camera_view) |

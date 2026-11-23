# Documentation (restructured)

This folder is a clean, task-ordered rewrite of the camera-odometry documentation (updated 2026-11-22: one ideal simulated camera driven by your ChArUco / mocap calibration; the realistic-camera simulation was removed). **The original docs are all still in place** (package READMEs, `src/magis_aruco/docs/EKF.md`, `calibration/`, `evaluations/`, `bag_analysis/`, `ekf_analysis/`). These pages summarise and link to them rather than replacing them; where details differ, the package README next to the code is authoritative.

| read | when you want to |
|---|---|
| [CHANGES_VS_REPO.md](CHANGES_VS_REPO.md) | see exactly what was added/changed relative to the repo |
| [01-overview.md](01-overview.md) | understand the system: room, camera, frames, data flow, topics |
| [02-quickstart.md](02-quickstart.md) | run a simulation, a check, or the real camera |
| [03-simulation.md](03-simulation.md) | the simulation: the ideal camera, using your ChArUco / mocap calibration, every option |
| [04-camera-model.md](04-camera-model.md) | camera intrinsics and extrinsics: default, ChArUco and mocap files |
| [05-ekf.md](05-ekf.md) | what the EKF does, its real-mode options, tuning |
| [06-validation-results.md](06-validation-results.md) | numbers: Gazebo vs detected vs EKF, all simulation runs |
| [07-real-system-findings.md](07-real-system-findings.md) | what the work found about the real hardware, and what to do |
| [08-reference.md](08-reference.md) | make targets, files, tests, limits, gotchas |
| [09-ros-architecture.md](09-ros-architecture.md) | the ROS structure: nodes, topics, services, what runs when, in simulation and on the real system |

Original sources by topic: ArUco package `src/magis_aruco/README.md` · EKF theory `src/magis_aruco/docs/EKF.md` · bringup/Docker `src/magis_bringup/README.md` · calibration `calibration/README.md`, `calibration/SETUP.md` · mocap tools `src/magis_mocap_udp/README.md`.

# Evaluations (one camera, 4 drones, 5 cm 3x3 markers, 1080p)


## Contents

- [Results](#results)
- [Acceptance limits and history](#acceptance-limits-and-history)

## Results

* `realism/` - **the simulated camera against the real one** (2026-11-22): how the simulation was made to behave like the real C920x, what was found about the real system, closed-loop results of `make sim_aruco[_real]_check`: [`realism/REPORT.md`](realism/REPORT.md). The numbers below were measured with the ideal camera.

* `final_roof_camera/` - the final setup (camera flat on the roof centre of the 3x3x3 m room, flight at ~1 m): `summary.txt` and one
  graph per drone (position / yaw error against Gazebo truth over the flight), from `make sim_aruco_check`-style run
  (`aruco_sim_check.sh`, GUI + rqt). Result: 4/4 drones PASS, 100 % tracked, position RMSE 10-11 mm, yaw 0.14-0.19 deg.
* `comparison_one_camera.png` / `.md` - the one-camera placements tried, same markers and drones. The off-centre cameras must tilt and
  lose drones at the edge of the view; the roof camera sees all of the flight area straight on.

* `w200_720p_6cm/` - a 720p reference run (not the camera in use): 1280x720, 6 cm markers: 4/4 PASS, 100 % tracked, 11-22 mm (5 cm at 720p FAILS: drone 4 is not detected on the floor start).

## Acceptance limits and history

Limits of the check: position RMSE <= 60 mm, yaw RMSE <= 5 deg, availability >= 50 %. The old offline two-camera design study (`external_tracking_ekf/`: report, `ekf_sim.py`, marker 3/4/5 cm and orientation graphs) was removed with the two-camera setup; it is in git history (commit `092e78d` and earlier).

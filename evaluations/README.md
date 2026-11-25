# Evaluations (one camera, 4 drones, 5 cm 3x3 markers, 1080p)

* `final_roof_camera/` - the final setup (camera flat on the roof centre of the 3x3x3 m room, flight at ~1 m): `summary.txt` and one
  graph per drone (position / yaw error against Gazebo truth over the flight), from an earlier run of the old `make sim_aruco_check` (the simulation could then also publish Gazebo truth; the pose error here is
  measured against it, available now only with `truth:=true`). Result: 4/4 drones PASS, 100 % tracked, position RMSE 10-11 mm, yaw 0.14-0.19 deg.
* `comparison_one_camera.png` / `.md` - the one-camera placements tried, same markers and drones. The off-centre cameras must tilt and
  lose drones at the edge of the view; the roof camera sees all of the flight area straight on.

Limits of the check: position RMSE <= 60 mm, yaw RMSE <= 5 deg, availability >= 50 %. The old offline two-camera design study (`external_tracking_ekf/`: report, `ekf_sim.py`, marker 3/4/5 cm and orientation graphs) was removed with the two-camera setup; it is in git history (commit `092e78d` and earlier).

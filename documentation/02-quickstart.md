# 2. Quickstart

Run from the repo root. Everything runs in Docker.

## Build and look

```bash
make build                 # build the workspace
make help                  # all targets
make stop                  # stop magis-* containers (do this after every scenario)
```

## Simulation

```bash
make sim_aruco 4           # ideal camera, 4 drones, Gazebo window
make sim_aruco 4 CAMERAS_FILE=calibration/output/cameras_calibrated.yaml   # with your ChArUco calibration (or cameras_mocap.yaml: mocap)
```

## Automatic checks (headless, PASS/FAIL)

```bash
make sim_aruco_check 4                    # waypoints
make sim_aruco_formation_check 4          # line -> circle -> circle_45 -> line_y -> line
make sim_aruco_check 4 RECORD=run.npz     # also record Gazebo / detected / EKF positions
RQT=1 make sim_aruco_check 4              # also open rqt_image_view on /cam1/debug_image
```

On a loaded machine, or with 6 drones:
`ARGS="spacing:=0.6 cam_timeout:=0.8" CONTROL_ARGS="odom_timeout:=0.8"`.

## Real hardware

```bash
make real FCU=...                              # drones
make aruco N CAM1=/dev/video0 MARKER_MM=60,50,40   # camera + detector + EKF (picks up calibrated pose automatically)
make aruco_calib                               # lens intrinsics, then locate_roof_camera.py (see calibration/SETUP.md)
make aruco_plot                                # live plot of odom_filtered
make aruco_zero                                # zero at the drone's current pose
```

## Tests

```bash
pytest src/magis_aruco/test src/magis_mocap_udp     # run pytest directly, not `make test`
```

## ROS domain tips

Domain 0 may carry a foreign `/clock`: use another `ROS_DOMAIN_ID`. If there is no `/clock`, try `DDS_UDP=1`.

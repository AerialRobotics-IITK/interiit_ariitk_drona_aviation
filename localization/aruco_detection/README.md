# aruco_detection: ArUco marker detection (the camera input of ekf_fusion)

An ArUco marker (5.5 cm, size in `config/markers.yaml`, custom 3x3 or `DICT_4X4_50`) on top of each Pluto is seen by the room camera (a Gazebo camera in
simulation, a Logitech C920x in the real room). This package finds the markers in every image and publishes their **corner
pixels**. It does no filtering and no pose estimation: `ekf_fusion` (mode px4) solves the PnP per marker and runs the
PX4-style EKF with the IMU, the ToF and the FC attitude. There is no first-stage camera EKF any more.

```
 camera_driver (real) ► /real/camera/image_raw/compressed + /real/camera/camera_info ─┐
 Gazebo camera (sim) ──► /gazebo/camera/image_raw + /gazebo/camera/camera_info ─────────┴─► detector_node
                                                                                              │
                         real: /real/camera/markers      sim: /gazebo/camera/markers   (MarkerDetections)
                                                                                              ▼
                         ekf_fusion (px4) ──► /ekf2/droneK/odom ──► drone_odom_publisher ──► /droneK/odom
```

## Commands

| What | Command |
|---|---|
| Choose the test once | `make use real-camera` or `make use gazebo-camera` |
| Simulated camera (Gazebo + room + camera), profile gazebo-camera | `make camera` (`/gazebo/camera/image_raw`, `camera_info`) |
| Real camera: **the camera driver** (usb or browser, package `camera_driver`), profile real-camera | `make camera [MODE=usb\|browser]` |
| **Marker detection**, second terminal, real or Gazebo (the profile decides) | `make aruco` |
| The drones, then the filter that makes `/droneK/odom` | `make drones`, `make ekf_fusion [TOF=true\|false]` |
| Camera pose from floor reference markers | `make aruco_extrinsics REFS=refs.yaml` |
| Camera intrinsics (checkerboard) | `make calibrate MODE=usb` |
| Unit tests | `make test` |

Variables: `MARKER_CM` (default: `drone_marker_cm` of `config/markers.yaml`, 5.5), `MARKER_DICT` (`3x3` | `4x4`), `CAM_FPS` (30), `COUNT`, `SPAWN`, `GUI=false`.

### Simulation with the camera: profile `gazebo-camera`

`make use gazebo-camera`, then `make camera` (Gazebo, the 3 x 3 x 3 m `aruco_room` with origin = centre of the floor, and one
`c920_camera`, 1920 x 1080, 70.4 deg HFOV, on the roof centre looking down, from `config/cameras_sim.yaml`), `make aruco` (this
detector in `mode:=sim`: reads `/gazebo/camera/image_raw` + `camera_info`, publishes `/gazebo/camera/markers`), `make drones` (the
drones with an ArUco marker each, id = drone number), `make ekf_fusion` (its output becomes `/droneK/odom`). The position of
the drones comes only from this camera; the Gazebo ground truth is not used.

The simulated picture is a 1080p `sensor_msgs/Image` (about 6 MB, 30 fps), about 100 UDP datagrams per frame. The camera container
therefore runs Fast DDS with `config/sim/fastdds_camera_udp.xml` (UDP only, 4 MB send and receive buffers; the host's
`net.core.rmem_max` / `wmem_max` must allow it: `sudo sysctl -w net.core.rmem_max=4194304 net.core.wmem_max=4194304`). With the default
212 kB buffers whole frames were lost and the EKF flickered between READY and COASTING (about 23 times a minute in hover; 0 with the
profile). The detector converts colour frames with `gray_from_image` (`nodes_common.py`, `cv2.cvtColor`, test
`test/test_gray_from_image.py`); the numpy sum it replaced took 21 ms per frame and gave dark pixels for whites above 219.

### Real drones: profile `real-camera`

```bash
make camera                # terminal 1: the camera driver (/real/camera/image_raw/compressed, /camera_info)
make aruco                 # terminal 2: marker detection -> /real/camera/markers
```

`make aruco` only starts the detector, for our 3x3 markers (`CUSTOM_3X3` is the default). The filter (`ekf_fusion`, mode px4) reads
`/real/camera/markers`: `make ekf_fusion TOF=false` starts it (the whole camera test: `make camera MODE=usb`, `make aruco`,
`make drones`, `make ekf_fusion TOF=...`, `make controller`). Marker id *K* is `droneK`. Which ids are kept is
`ids` in `config/detector.yaml` (drones 1..10, floor references 40..43).

**Set up the camera once**

1. *The camera driver* (stable name `/dev/cam1`, focus, exposure, gain, modes usb and browser, all settings in one config file):
   see [`../camera_driver/README.md`](../camera_driver/README.md).
2. *Intrinsics* with the focus locked: `python3 -I localization/calibration/calibrate_intrinsics.py --camera 1 --install`
   (see [`localization/calibration/README.md`](../../localization/calibration/README.md), which also measures the camera pose). The result goes to
   `~/.magis/cameras/cam1_c920.yaml`. Without it the nominal C920x (fx = 1360 px) is used and a warning appears.
3. *Where the camera is*: edit [`config/cameras_real.yaml`](../../config/localization/aruco_detection/cameras_real.yaml) (`position`, tilt), or use the
   calibrated file from `localization/calibration/`. ekf_fusion takes the camera pose from this file (`cameras_file`).
4. *Refine it (optional)*: floor reference markers (ids 40..43) at surveyed points, a copy of
   [`config/references_example.yaml`](../../config/localization/aruco_detection/references_example.yaml), `make aruco ARGS="roi_tracking:=false"`, then
   `make aruco_extrinsics REFS=your.yaml` (writes `~/.magis/cameras/cameras_refined.yaml`).
5. *The marker*: print it, measure the black border with calipers and give that size (`MARKER_CM`, and `pnp.marker_size` of
   ekf_fusion). A 1 % size error is a 1 % range error.
## Nodes

| Node | Does |
|---|---|
| `aruco_detector_node` | image -> `MarkerDetections`: sub-pixel corners, undistorted with the calibration, stamped at the marker's rolling-shutter row. ROI tracking and a rescue pass for small or blurred markers. Also `debug_image` and `debug/compressed` with the detections drawn. |
| `aruco_extrinsics` | camera pose from the floor reference markers |

Launch file: `aruco_detect.launch.py` (detectors, `mode:=sim|real`). The real camera is the `camera_driver` package (`make camera`).
Parameters: `config/detector.yaml`, `config/cameras_*.yaml`. The ROS-free modules (`detection.py`, `geometry.py`, `synthetic.py`)
are unit tested (`make test`).

## Things to know

* **Depth (z).** The camera sees depth through the marker's apparent size, so a detector that loses 0.1 px of edge costs about
  25 mm of z at 3 m. The ToF (when the drone has one) is what pins z in ekf_fusion.
* **Corner bias.** At 15 to 20 px per marker a detector returns corners about 0.3 to 0.5 px too far inside. `corner_grow_px`
  compensates (0.25 in simulation, 0 by default on the real camera: measure it with a marker at a surveyed pose).
* **Principal point.** Gazebo renders symmetric about pixel (959.5, 539.5) (its `camera_info` says (960.5, 540.5)), so the sim
  launch shifts it by -1 px. Calibrated cameras give theirs.
* **Marker texture.** Gazebo maps the texture 90 deg off; the plate is rotated by -pi/2 (`hardware.yaml` -> `aruco.yaml`) so the
  marker's top edge points to the nose.
* **Coverage.** The detector needs 12 to 16 px across the marker; beyond the camera's field of view a drone is not seen (the
  filter then goes silent and the controller's odometry timeout lands the drone).
* Foxy / OpenCV 4.2: `detection.py` has one shim for the old and new aruco API. Do not `pip install opencv-contrib-python` in
  the image.

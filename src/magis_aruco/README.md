# magis_aruco: ArUco marker detection (the camera input of magis_fusion)

An ArUco marker (5 cm, custom 3x3 or `DICT_4X4_50`) on top of each Pluto is seen by the room camera (a Gazebo camera in
simulation, a Logitech C920x in the real room). This package finds the markers in every image and publishes their **corner
pixels**. It does no filtering and no pose estimation: `magis_fusion` (mode px4) solves the PnP per marker and runs the
PX4-style EKF with the IMU, the ToF and the FC attitude. There is no first-stage camera EKF any more.

```
 camera_node (real)  ──► /real/camera/image_raw/compressed + /real/camera/camera_info ─┐
 Gazebo camera (sim) ──► /camK/image_raw + /camK/camera_info ──────────────────────────┴─► detector_node
                                                                                              │
                         real: /real/camera/markers      sim: /camK/markers   (MarkerDetections)
                                                                                              ▼
                         magis_fusion (px4) ──► /droneK/ekf2/px4/odom ──► drone_odom_publisher ──► /droneK/odom
```

## Commands

| What | Command |
|---|---|
| Simulation, **no cameras** | `make sim 4` |
| Simulation **with the camera**; the drones fly on magis_fusion | `make sim_aruco 2` |
| Same, the drones fly on Gazebo truth, camera and filter in shadow | `make sim_aruco 2 ODOM=gazebo` |
| Real drones, **starts the camera** (if `/dev/cam1` exists, or `CAM1=browser`) | `make real` |
| Real camera, **marker detection** (second terminal) | `make aruco` |
| Camera pose from floor reference markers | `make aruco_extrinsics REFS=refs.yaml` |
| Camera intrinsics (checkerboard) | `make aruco_calib CAM=1` |
| Unit tests | `make test` |

Variables: `MARKER_CM` (5), `MARKER_DICT` (`3x3` | `4x4`), `CAM_FPS` (30), `ODOM` (ekf2_px4 | gazebo), `SPAWN`, `CAM1`
(`/dev/cam1` | `browser`), `CAMERAS` (`auto` | `true` | `false`), `GUI=false`.

### Simulation with the camera: `make sim_aruco N`

Starts everything of `make sim` plus, in the 3 x 3 x 3 m `aruco_room` world (origin = centre of the floor): one `c920_camera`
(1920 x 1080, 70.4 deg HFOV) on the roof centre looking down, an ArUco marker on every drone (id = drone number), one
`aruco_detector_node`, and `magis_fusion` (`ekf2_px4`) whose output becomes `/droneK/odom` (`config/estimation.yaml`).

### Real drones: `make real` and `make aruco`

```bash
make real                  # terminal 1: drones + the camera (/real/camera/image_raw/compressed, /camera_info)
make aruco                 # terminal 2: marker detection -> /real/camera/markers
```

`make aruco` only starts the detector. The filter (`magis_fusion`, mode px4) reads `/real/camera/markers`: start it with
`profile:=<magis_fusion/config/profile_real.yaml>` so that it uses that topic. Marker id *K* is `droneK`. Which ids are kept is
`ids` in `config/detector.yaml` (drones 1..10, floor references 40..43).

**Set up the camera once**

1. *Stable name.* Edit the serial number in [`udev/99-c920.rules`](udev/99-c920.rules), copy it to `/etc/udev/rules.d/` and
   reload, so the camera is `/dev/cam1`.
2. *Intrinsics* with the focus locked: `python3 -I calibration/calibrate_intrinsics.py --camera 1 --install`
   (see [`calibration/README.md`](../../calibration/README.md), which also measures the camera pose). The result goes to
   `~/.magis/cameras/cam1_c920.yaml`. Without it the nominal C920x (fx = 1360 px) is used and a warning appears.
3. *Where the camera is*: edit [`config/cameras_real.yaml`](config/cameras_real.yaml) (`position`, tilt), or use the
   calibrated file from `calibration/`. magis_fusion takes the camera pose from this file (`cameras_file`).
4. *Refine it (optional)*: floor reference markers (ids 40..43) at surveyed points, a copy of
   [`config/references_example.yaml`](config/references_example.yaml), `make aruco ARGS="roi_tracking:=false"`, then
   `make aruco_extrinsics REFS=your.yaml` (writes `~/.magis/cameras/cameras_refined.yaml`).
5. *The marker*: print it, measure the black border with calipers and give that size (`MARKER_CM`, and `pnp.marker_size` of
   magis_fusion). A 1 % size error is a 1 % range error.
6. *Camera controls* (focus, manual exposure, gain, 50 Hz power line) are applied and read back by `aruco_camera_node` at
   start-up; if the driver does not accept one it refuses to start. Tune with `exposure`, `gain`, `focus`
   (`ARGS="exposure:=30"`) or `strict:=false`. Use flicker-free lighting and a matte marker.

## Nodes

| Node | Does |
|---|---|
| `aruco_camera_node` (real) | V4L2 capture, MJPEG 1080p30, UVC controls; publishes the compressed image and `camera_info`, stamps each frame at its estimated mid-exposure (`latency_s`, default 0.1). |
| `aruco_browser_camera_node` | the same through a browser page (`CAM1=browser`, for containers without `/dev/video`). |
| `aruco_detector_node` | image -> `MarkerDetections`: sub-pixel corners, undistorted with the calibration, stamped at the marker's rolling-shutter row. ROI tracking and a rescue pass for small or blurred markers. Also `debug_image` and `debug/compressed` with the detections drawn. |
| `aruco_extrinsics` | camera pose from the floor reference markers |

Launch files: `aruco_detect.launch.py` (detectors, `mode:=sim|real`), `aruco_cameras.launch.py` (the real camera).
Parameters: `config/detector.yaml`, `config/cameras_*.yaml`. The ROS-free modules (`detection.py`, `geometry.py`, `synthetic.py`)
are unit tested (`make test`).

## Things to know

* **Depth (z).** The camera sees depth through the marker's apparent size, so a detector that loses 0.1 px of edge costs about
  25 mm of z at 3 m. The ToF (when the drone has one) is what pins z in magis_fusion.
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

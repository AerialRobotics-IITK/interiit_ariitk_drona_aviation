# Jetson camera: ArUco detection and calibration

The camera (pole camera: Jetson Orin Nano + Arducam AR2034) sends greyscale 1080p JPEG frames as **UDP** over Ethernet to this laptop
(Jetson `192.168.10.2` -> laptop `192.168.10.1`, port 5600, about 30 fps), by itself from power-on. `url=udp:5600` is the default here.
(The earlier test server `http://192.168.55.1:8080/` on the USB cable still works with `url=http://192.168.55.1:8080/`.)
Only one program can receive the UDP stream: stop `make camera`, `cam_check` and `pole_viewer.py` first.

This folder runs the repo's ArUco detector on that stream and calibrates the camera. It does **not** change the packages, the profiles or the Makefile:
the detector (`localization/aruco_detection/.../detection.py`, `pnp.py`) and the calibration helpers (`localization/calibration/calibrate_intrinsics.py`,
`localization/calibration/calib_common.py`) are imported from the repo.

```
stream.py          finds out what the server sends (MJPEG / web page / snapshots) and keeps the newest frame
detect_stream.py   the one command: detection, or calibration with calibrate=true
localization/calibration/       jetson_cam_intrinsics.yaml, report.json, captures/, undistort_preview.jpg   (written by calibrate=true)
data/<UTC time>/   one folder per detection run: detections.csv, run.txt, annotated.mp4?, frames/?
```

## Run it

OpenCV is in the Docker image, not on the host Python. From the repo root (`--network host` is needed for the cable; the display flags are for the window):

```bash
xhost +local:docker >/dev/null 2>&1
docker run --rm -it --network host --user $(id -u):$(id -g) -e HOME=/tmp \
  -e DISPLAY=$DISPLAY -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v $PWD:$PWD -w $PWD magis-sim:foxy \
  python3 localization/experiments/jetson_camera_aruco/detect_stream.py                 # detection
#                                                                  ... detect_stream.py calibrate=true   # calibration
```

(Or on the host: `pip install opencv-contrib-python numpy pyyaml`, then `python3 localization/experiments/jetson_camera_aruco/detect_stream.py`.)

Add `display=false` when there is no screen. `make run CMD='python3 localization/experiments/jetson_camera_aruco/detect_stream.py display=false'` also works (no window).

## The calibrate tag

`calibrate` is **false by default**. It is true only when you write it:

| You type | What runs |
|---|---|
| `detect_stream.py` | detection |
| `detect_stream.py calibrate=false` | detection |
| `detect_stream.py calibrate=true` (or `--calibrate`) | calibration |

The first line it prints says which mode runs.

### Calibration (`calibrate=true`)
Chessboard 10x7 squares, 25 mm (`localization/calibration/boards/chessboard_10x7_25mm_A4.pdf`; print at 100 %, glue it flat, measure a square and pass
`square_mm=` if it is not 25).
Hold the board in front of the camera. A view is stored by itself when the board is found, still, and different enough from the stored ones.
Cover all corners of the picture and tilt the board up to 45 degrees. Keys: `q`/ESC finish, `c` store now, `u` undo, `a` auto on/off.
After `views=30` it solves, drops outlier views, prints the verdict and writes `localization/calibration/jetson_cam_intrinsics.yaml` (ROS `camera_calibration`
format, the same one `aruco_detection` reads), `report.json`, the stored frames and `undistort_preview.jpg` (original | undistorted).
Good: reprojection RMS <= 0.35 px (< 0.6 acceptable), all 12 cells covered, most views tilted. The "nominal fx" line compares with a C920; a different
lens will differ, that is not an error.
Calibrate again if the camera mode, resolution, focus or lens changes: a calibration of another resolution is **not used** (it says so).

### Detection (default)
Finds the markers (default: our 3x3 dictionary `CUSTOM_3X3`, ids from `config/localization/aruco_detection/detector.yaml`), draws them, prints the ids in view once per
second and writes the data. If `localization/calibration/jetson_cam_intrinsics.yaml` exists (same resolution) the corners are undistorted first;
with `pose=true marker_cm=6` it also gives the marker position and orientation in the camera frame.

`detections.csv`: `t_unix, frame, id, x0 y0 x1 y1 x2 y2 x3 y3` (corner pixels, ArUco order TL TR BR BL, raw image pixels) and, with `pose=true`,
`tx_m ty_m tz_m` (marker centre in the camera frame, x right, y down, z forward), `dist_m`, `roll_deg pitch_deg yaw_deg` (marker orientation in the camera
frame; roll about 180 = marker facing the camera), `reproj_px`.

## All settings (`key=value`)

| Setting | Default | Meaning |
|---|---|---|
| `url` | `udp:5600` | the Jetson pole camera; or an `http://` url of the earlier test server (a web page is searched for the frame url) |
| `calibrate` | `false` | `true` = calibration |
| `dict` | `CUSTOM_3X3` | `CUSTOM_3X3`, `DICT_4X4_50`, any cv2.aruco name |
| `ids` | the detector.yaml list | e.g. `ids=1,2,3,4` |
| `marker_cm` | `6` | marker side for `pose=true` |
| `pose` | `false` | marker pose in the camera frame (needs a calibration of this resolution) |
| `display` | `true` | picture window (off by itself without a display) |
| `video` | `false` | save `annotated.mp4` |
| `frames` | `0` | save every Nth raw frame as jpg |
| `seconds` | `0` | stop after this long (0 = until `q` / Ctrl-C) |
| `out` | `data/` | where runs go |
| `board`, `square_mm`, `views`, `model`, `calfile` | see `python3 detect_stream.py help` | calibration options |

## If it does not connect
The error says what is wrong. For the UDP camera: `no frames on UDP 5600` means the Jetson is not sending to this PC. Check, in this order:
`ping 192.168.10.2` (Jetson powered, about 40 s to boot, cable connected), `ip -br addr` shows `192.168.10.1/24` on the Ethernet port,
`sudo ufw allow 5600/udp` if ufw is on, and that no other program holds the port (`make camera`, `make cam_check`, `pole_viewer.py`: "already in use").
For the earlier HTTP test server (`url=http://192.168.55.1:8080/`): `Connection refused` while the Jetson answers on port 22 means its server is not running.

## What was tested, and what was not
Tested on the real pole camera (UDP, Jetson up): the camera driver mode `jetson` receives 30 fps at 1920x1080 with 0 % frame loss and the detector runs on it
(see `localization/camera_driver/README.md`); unit tests of the packet format and reassembly; this tool's UDP source and `calibrate=true` are tested on the live stream
and on synthetic frames. The earlier HTTP source was tested with a fake server (stream format detection, detection at about 19 fps at 1280x720,
`calibrate=true` recovered fx 899.95 for a true 900 with RMS 0.135 px, `pose=true` distance within about 1 %).

## Used by the repo now
`localization/camera_driver` has a `jetson` mode (`mode: jetson` in `camera_driver.yaml`, the default) that receives the pole camera's UDP frames (the HTTP test server is mode `jetson_http`) and publishes `/real/camera/image_raw/compressed` + `camera_info`, so `make camera` / `./docker/scripts/swarm_up.sh real_camera` use it. After `calibrate=true`, copy `localization/calibration/jetson_cam_intrinsics.yaml` to `~/.magis/cameras/cam1_pole.yaml` (the `jetson.intrinsics_file` of that config). Only one program may receive the UDP stream: stop `make camera` before running this tool.

## Not done
* The camera pose in the room (extrinsics) for this camera.

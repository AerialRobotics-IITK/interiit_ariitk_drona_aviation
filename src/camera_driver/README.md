# camera_driver: the driver of the real camera

Reads the camera and publishes the raw image topics. It does nothing else: marker detection is `aruco_detection` (`make aruco`).
Two modes, the same topics, so everything after it cannot tell them apart:

| Mode | Where the frames come from | Use |
|---|---|---|
| `usb` | the camera device itself (`/dev/cam1`, V4L2), MJPEG 1080p30; focus, exposure, gain, power-line filter are set and read back | the normal case, and the one to calibrate and fly with |
| `browser` | a web page in the browser of this PC captures the webcam and posts the frames to the node (`http://localhost:8080`) | when the container cannot open `/dev/video` |

```
 USB camera ──► camera_driver_node ─────────┐
                                            ├─► /real/camera/image_raw/compressed  (CompressedImage, the camera's JPEG)
 browser webcam ──► browser_camera_driver_node ─┤   /real/camera/camera_info            (CameraInfo)
                                            └─► /real/camera/image_raw              (Image, only with publish_raw: true)
                                                        │
                                                        ▼   make aruco: the ArUco detector -> /real/camera/markers
```

## Start it (like `make mocap`)

```bash
make camera                  # the mode of config/camera_driver.yaml (usb)
make camera MODE=usb         # a USB camera
make camera MODE=browser     # a webcam through the browser: open http://localhost:8080 and press Start
```
The container uses the host network. `MODE=usb` passes the device of the config (`/dev/cam1`) into it. Stop with Ctrl-C.

Check it from a `make dev` shell:
```bash
ros2 topic hz /real/camera/image_raw/compressed       # about 30 Hz
ros2 topic echo /real/camera/camera_info --field k    # the intrinsics (Foxy: use  | head  if --field is missing)
```

## All settings: `config/camera_driver.yaml`

Everything is in that one file (topic prefix, intrinsics file, size, fps, latency, the USB device and its controls, the browser
port). The launch file (`launch/camera_driver.launch.py`) reads it, picks the node of the mode and passes only the settings of that
mode. A wrong mode, an unknown key or a missing key stops it with a message. For one run, type the value on the command line
instead of editing the file: `make camera MODE=usb CAM_DEVICE=/dev/video0`, `make camera MODE=browser CAM_PORT=8081`,
`CAM_RAW=true` (publish `image_raw`, for the calibration), `CAM_STRICT=false`.

| Setting | Default | Meaning |
|---|---|---|
| `mode` | usb | usb or browser |
| `topic_prefix` | /real/camera | the topics are `<prefix>/image_raw/compressed`, `<prefix>/camera_info`, `<prefix>/image_raw` |
| `intrinsics_file` | ~/.magis/cameras/cam1_c920.yaml | camera_calibration output (`make aruco_calib`); missing = nominal values from `hfov_deg` with a warning |
| `width`, `height`, `fps` | 1920, 1080, 30 | the camera mode (the intrinsics file must be for this size) |
| `latency_s`, `exposure_s` | 0.100, 0.005 | every frame is stamped `grab time - latency_s + exposure_s / 2`: measure `latency_s` |
| `strict` | true | refuse to start on a wrong mode, a control that did not stick, or a frame size that does not match the calibration |
| `usb.device` | /dev/cam1 | the stable name (see `udev/99-c920.rules`) or `/dev/videoN` |
| `usb.focus_absolute`, `exposure_time_absolute`, `gain`, ... | 0, 50, 100 | focus locked, manual exposure 5 ms: calibrate the intrinsics at this focus |
| `browser.port` | 8080 | the page of the browser mode |

## Set up the camera once

1. **Stable name:** edit the serial number in [`udev/99-c920.rules`](udev/99-c920.rules), copy it to `/etc/udev/rules.d/`, reload
   (instructions inside), so the camera is `/dev/cam1`.
2. **Intrinsics** with the focus locked: `make aruco_calib` (a checkerboard 9x6, 25 mm squares) writes
   `~/.magis/cameras/cam1_c920.yaml`. See also [`calibration/README.md`](../../calibration/README.md).
3. **Camera controls** (focus, manual exposure, gain, 50 Hz) are applied by `mode usb` at start-up; if the driver does not accept
   one it refuses to start. Tune them in the config (or `strict: false`). Use flicker-free lighting and a matte marker.

## Files

| File | What |
|---|---|
| `camera_driver/camera_driver_node.py` | mode usb: V4L2 capture, UVC controls, publishes the topics |
| `camera_driver/browser_camera_driver_node.py` | mode browser: the web page, receives the frames, publishes the same topics |
| `camera_driver/config.py` | reads the config: the mode, the node, its parameters (unit tested, no ROS) |
| `camera_driver/common.py` | `camera_info` from the calibration file, stamps, QoS |
| `config/camera_driver.yaml` | every setting |
| `launch/camera_driver.launch.py` | `make camera` |
| `udev/99-c920.rules` | the stable `/dev/cam1` name |
| `test/` | config and browser stamp tests |

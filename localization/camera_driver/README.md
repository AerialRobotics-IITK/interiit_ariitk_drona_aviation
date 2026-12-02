# camera_driver: the driver of the real camera

Reads the camera and publishes the raw image topics. It does nothing else: marker detection is `aruco_detection` (`make aruco`).
**Which camera runs is ONE setting: `mode:` in `config/localization/camera_driver/camera_driver.yaml`** (`auto` | `udp` (= `jetson`) | `usb` | `jetson_http` | `browser`; default `auto`). On the command line: `MODE=auto|udp|usb`, any case.
Four modes, the same topics, so everything after it cannot tell them apart:

| Mode | Where the frames come from | Use |
|---|---|---|
| `jetson` | **the Jetson pole camera (Arducam AR2034)**: greyscale 1080p JPEG frames as UDP packets over Ethernet (`192.168.10.2` -> `192.168.10.1:5600`); this node is the receiver and forwards the JPEG bytes untouched | the real camera. `jetson.host` / `bind` / `port` in the config = the receiver and the current IP |
| `jetson_http` | the earlier Jetson test server: MJPEG over HTTP on the USB cable (`http://192.168.55.1:8080/stream`), reconnects by itself | not used by default |
| `usb` | the camera device itself (`/dev/cam1`, V4L2), MJPEG 1080p30; focus, exposure, gain, power-line filter are set and read back | the normal case, and the one to calibrate and fly with |
| `browser` | a web page in the browser of this PC captures the webcam and posts the frames to the node (`http://localhost:8080`) | when the container cannot open `/dev/video` |

```
 Jetson pole camera (UDP frames) ──► jetson_camera_driver_node ─┐
 Jetson test server (HTTP MJPEG) ──► jetson_http_camera_driver_node ─┤
 USB camera ──► camera_driver_node ─────────┤
                                            ├─► /real/camera/image_raw/compressed  (CompressedImage, the camera's JPEG)
 browser webcam ──► browser_camera_driver_node ─┤   /real/camera/camera_info            (CameraInfo)
                                            └─► /real/camera/image_raw              (Image, only with publish_raw: true)
                                                        │
                                                        ▼   make aruco: the ArUco detector -> /real/camera/markers
```

## Start it (like `make mocap`)

```bash
make camera                  # the mode of config/localization/camera_driver/camera_driver.yaml (auto: udp if its frames arrive, else usb)
make camera MODE=jetson      # the Jetson pole camera (receives its UDP frames on Ethernet)
make camera MODE=jetson_http # the earlier Jetson HTTP test server
make camera MODE=usb         # the previous camera: a USB camera
make camera MODE=browser     # a webcam through the browser: open http://localhost:8080 and press Start
```
The container uses the host network. `MODE=usb` passes the device of the config (`/dev/cam1`) into it. Stop with Ctrl-C.

Check it from a `make dev` shell:
```bash
ros2 topic hz /real/camera/image_raw/compressed       # about 30 Hz
ros2 topic echo /real/camera/camera_info --field k    # the intrinsics (Foxy: use  | head  if --field is missing)
```

## Automatic choice (mode `auto`, the default)

`make camera`, `make cam_check` and `./docker/scripts/swarm_up.sh real_camera ...` decide by themselves, in the priority order of `auto.order` in the config (default `[udp, usb]`):

1. **udp**: the Jetson pole camera is used if its frames really arrive: a `PCAM` datagram from `jetson.host` on `jetson.port` within `auto.udp_wait_s` (3 s).
2. **usb**: otherwise a USB camera is used if there is one (`usb.match`, default `C920`, or `/dev/cam1`, or `CAM_DEVICE=`).
3. Neither: it stops with a message that lists both checks.

The first line printed says what was chosen and why, e.g. `camera source: usb (USB camera /dev/video2); skipped before: udp: no PCAM frames from 192.168.10.2 on UDP 5600 within 3 s`.
The check is `localization/camera_driver/host_tools/detect_camera.py` (stdlib, host side, because a USB camera has to be handed to the container with `--device`); it runs once, only for the camera commands.

* **Decided once, at start.** A feed that dies later is not replaced by the other camera (the UDP receiver keeps waiting and recovers when the packets return).
* **The Jetson needs about 40 s to boot.** Started right after power-on, `auto` falls back to USB: wait for `ping 192.168.10.2`, or force the Jetson with `MODE=udp`.
* **Only one program can hold UDP 5600.** If a `make camera` already runs, a second command in `auto` sees "UDP port busy" and moves on to USB.
* **Force a camera:** `MODE=udp` or `MODE=usb` on the command line (wins over the config), or `mode: udp|usb` in the config. Change the priority with `auto.order: [usb, udp]`.
* Running `ros2 launch camera_driver camera_driver.launch.py` directly needs a concrete `mode:=udp|usb` (`auto` is decided by make).

## The Jetson pole camera (mode `jetson`)

The Jetson Orin Nano with the Arducam AR2034 sits on the pole. From power-on it sends greyscale 1080p JPEG frames as **UDP** packets over Ethernet to this PC
(`192.168.10.2` -> `192.168.10.1`, port `5600`, about 30 fps, 320 kB per frame, 76 Mbit/s), with no login and nothing to start by hand
(`pole-camera.service` on the Jetson). In this mode `camera_driver` is the receiver: it reassembles the frames and publishes the usual topics, the JPEG bytes untouched.

```
Arducam -CSI-> Jetson (192.168.10.2) -Ethernet, UDP 5600-> this PC (192.168.10.1): jetson_camera_driver_node -> /real/camera/image_raw/compressed, camera_info
```

**One time, on this PC** (the Ethernet port name from `ip a`, here `enp2s0`):
```bash
sudo nmcli con add type ethernet ifname enp2s0 con-name pole ipv4.method manual ipv4.addresses 192.168.10.1/24 ipv4.never-default yes ipv6.method ignore
sudo nmcli con up pole
echo 'net.core.rmem_max=26214400' | sudo tee /etc/sysctl.d/90-pole-camera.conf && sudo sysctl --system     # bigger UDP buffer, else frames can be dropped
sudo ufw allow 5600/udp                                                                                     # only if ufw is active
```
Power the Jetson, wait about 40 s, `ping 192.168.10.2`, then `make cam_check` (or `make camera`).

Everything about it is in `config/localization/camera_driver/camera_driver.yaml`, section `jetson:`:

| Setting | Default | Meaning |
|---|---|---|
| `host` | `192.168.10.2` | the Jetson = **the current IP**: only packets from it are used, and `make camera` pings it. For one run: `make camera JETSON_HOST=...` |
| `bind`, `port` | `0.0.0.0`, `5600` | where this PC listens (the Jetson's `PORT` in `pole_camera.conf`). `JETSON_BIND=`, `JETSON_PORT=` for one run |
| `rcvbuf_mb` | 16 | socket receive buffer; the kernel caps it at `net.core.rmem_max` (the driver says so, with the command, if it is capped) |
| `stamp` | `arrival` | `arrival`: stamp = arrival time - `latency_s` + `exposure_s`/2 (the usb rule). `sender`: the Jetson's own capture time from the packet, only right while the clocks are synchronised |
| `intrinsics_file` | `~/.magis/cameras/cam1_pole.yaml` | the lens file of THIS camera (replaces the top-level one). Make it with `localization/experiments/jetson_camera_aruco/detect_stream.py calibrate=true` and copy `localization/calibration/jetson_cam_intrinsics.yaml` there. A calibration of another resolution stops the node (`strict`). Missing file = nominal values from `hfov_deg` and a warning (a guess for this lens) |
| `latency_s` | 0.060 | exposure -> frame at this PC (the Jetson team's default). **Not measured.** The driver logs `arrival - sender` every 5 s (about 70 ms measured, which includes the clock offset and the time to collect the 230 packets of a frame): a first number to compare, not the answer. Measure it like the C920's (mocap recording) |
| `width`, `height`, `fps`, `exposure_s`, `hfov_deg` | 1920, 1080, 30, 0.003, 70.4 | this camera's values; width/height are checked against the first frame (`strict`) |

The log shows `cam1: 30.1 fps, 321 kB/frame, frames lost 0.0 %, arrival - sender 72 ms` every 5 s, or a warning with the likely cause when nothing arrives.

* **Only ONE program can receive the stream** (the UDP port is bound): not together with the Jetson team's `pole_viewer.py`, `make cam_check` while `make camera` runs, or `localization/experiments/jetson_camera_aruco`. The driver says "already in use".
* UDP has no connection: if the Jetson is off or the cable out the driver just waits and the topics resume when the packets come back.
* The Jetson picture is greyscale (the detector reads grey anyway) and rotated 90 degrees by the mounting. Detection does not care; the camera pose calibration (`cameras_calibrated.yaml` / `cameras_mocap.yaml`) must be made again for this camera.
* The detector's `cameras_*.yaml` `intrinsics_file` is only a fallback until the first `camera_info`; the real lens data come from this node's `camera_info`.
* Back to the previous camera: `mode: usb` in the config (or `make camera MODE=usb` for one run).

## The earlier Jetson test server (mode `jetson_http`)

Before the pole camera existed the Jetson served MJPEG over HTTP on the USB cable (`http://192.168.55.1:8080/stream`). That is mode `jetson_http` (section `jetson_http:` of the config:
`host`, `port`, `path`, `timeout_s`, `retry_s`, its own `intrinsics_file` `cam1_jetson.yaml` and `latency_s`); `make camera MODE=jetson_http`, `JETSON_HTTP_HOST=` / `_PORT=` / `_PATH=` for one run.
It reconnects by itself when the stream drops. Not used any more by default.

## All settings: `config/localization/camera_driver/camera_driver.yaml`

Everything is in that one file (topic prefix, intrinsics file, size, fps, latency, the USB device and its controls, the browser
port). The launch file (`launch/camera_driver.launch.py`) reads it, picks the node of the mode and passes only the settings of that
mode. A wrong mode, an unknown key or a missing key stops it with a message. For one run, type the value on the command line
instead of editing the file: `make camera MODE=usb CAM_DEVICE=/dev/video0`, `make camera MODE=browser CAM_PORT=8081`,
`CAM_RAW=true` (publish `image_raw`, for the calibration), `CAM_STRICT=false`.

| Setting | Default | Meaning |
|---|---|---|
| `mode` | auto | auto, udp (= jetson), jetson_http, usb or browser: **which camera is used** |
| `auto.order`, `auto.udp_wait_s` | `[udp, usb]`, 3.0 | priority of mode auto, and how long to wait for UDP frames |
| `topic_prefix` | /real/camera | the topics are `<prefix>/image_raw/compressed`, `<prefix>/camera_info`, `<prefix>/image_raw` |
| `intrinsics_file` | ~/.magis/cameras/cam1_c920.yaml | camera_calibration output (`make calibrate MODE=usb`); missing = nominal values from `hfov_deg` with a warning |
| `width`, `height`, `fps` | 1920, 1080, 30 | the camera mode (the intrinsics file must be for this size) |
| `latency_s`, `exposure_s` | 0.100, 0.005 | every frame is stamped `grab time - latency_s + exposure_s / 2`: measure `latency_s` |
| `strict` | true | refuse to start on a wrong mode, a control that did not stick, or a frame size that does not match the calibration |
| `usb.device` | /dev/cam1 | the stable name (see `udev/99-c920.rules`) or `/dev/videoN` |
| `usb.focus_absolute`, `exposure_time_absolute`, `gain`, ... | 0, 50, 100 | focus locked, manual exposure 5 ms: calibrate the intrinsics at this focus |
| `browser.port` | 8080 | the page of the browser mode |

## Set up the camera once

1. **Stable name:** edit the serial number in [`udev/99-c920.rules`](udev/99-c920.rules), copy it to `/etc/udev/rules.d/`, reload
   (instructions inside), so the camera is `/dev/cam1`.
2. **Intrinsics** with the focus locked: `make calibrate MODE=usb` (a checkerboard 9x6, 25 mm squares) writes
   `~/.magis/cameras/cam1_c920.yaml`. See also [`localization/calibration/README.md`](../../localization/calibration/README.md).
3. **Camera controls** (focus, manual exposure, gain, 50 Hz) are applied by `mode usb` at start-up; if the driver does not accept
   one it refuses to start. Tune them in the config (or `strict: false`). Use flicker-free lighting and a matte marker.

## Files

| File | What |
|---|---|
| `host_tools/detect_camera.py` | mode auto: which camera is there (udp frames arriving, else usb) |
| `camera_driver/jetson_camera_driver_node.py` | mode jetson: the receiver of the pole camera's UDP frames, publishes the topics |
| `camera_driver/udp_frames.py` | the UDP packet format, frame reassembly and receiver thread, no ROS |
| `camera_driver/jetson_http_camera_driver_node.py`, `mjpeg_client.py` | mode jetson_http: the earlier HTTP MJPEG test server (client with reconnect, no ROS) |
| `camera_driver/camera_driver_node.py` | mode usb: V4L2 capture, UVC controls, publishes the topics |
| `camera_driver/browser_camera_driver_node.py` | mode browser: the web page, receives the frames, publishes the same topics |
| `camera_driver/config.py` | reads the config: the mode, the node, its parameters (unit tested, no ROS) |
| `camera_driver/common.py` | `camera_info` from the calibration file, stamps, QoS |
| `config/localization/camera_driver/camera_driver.yaml` | every setting |
| `launch/camera_driver.launch.py` | `make camera` |
| `udev/99-c920.rules` | the stable `/dev/cam1` name |
| `test/` | config, UDP frames (format, reassembly, loss, loopback), MJPEG client and browser stamp tests |

# magis_mocap_udp — mocap ground truth for the ArUco camera tracking

The lab's motion capture (Qualisys / OptiTrack) runs on a **ROS 1** PC. This package:

1. **brings the mocap into ROS 2.** A small ROS 1 script on the lab PC sends the mocap pose over UDP, and
   `mocap_udp_receiver` (our PC, Foxy) publishes it as `/mocap/plate/*` (the ArUco plate) and `/mocap/camera/*` (the camera's mocap body). No `ros1_bridge` is needed.
   It uses the lab's own packet format (`ros1_udp_sender.py` / `ros2_udp_receiver.py`).
2. **finds the camera's extrinsics in the mocap frame** (`mocap_extrinsics`). You move one ArUco plate that also carries
   mocap balls under the camera. The tool syncs the two streams in time, then solves for the camera pose in the
   mocap world and for where the marker sits on the mocap rigid body.
3. **records everything into one bag** (`make mocap_record`): mocap, marker detections, raw and filtered camera
   odometry, and x y z + roll pitch yaw of both.
4. **measures the accuracy** (`mocap_compare`): position and attitude error, bias, RMSE, p95 and lag, with CSV and plots.

```
 LAB PC (ROS 1)                                   OUR PC (ROS 2 Foxy, Docker)
 mocap driver ─ /qualisys/<body>/pose             C920 ─ make aruco ─ /cam1/markers ─ /drone1/odom_in, /odom_filtered
        │                                                                                  │
 ros1_udp_sender_mocap.py ─ UDP :5555 (244 B) ─► mocap_udp_receiver ─ /mocap/plate/pose ───┤
                                                   aruco_rpy ─ /droneK/odom_*/rpy_deg ──────┤
                                                                                    ros2 bag record
                                                                                            │
                         mocap_extrinsics (calibration bag) ──► calibration/output/cameras_mocap.yaml
                         mocap_compare    (test bags)       ──► <bag>/compare/  report, CSV, plots
```

---

## 0. Before the lab day (one time)

| What | How |
|---|---|
| Lens intrinsics | Already done with the checkerboard: `make aruco_calib` → `~/.magis/cameras/cam1_c920.yaml`. Recalibrate if the focus or resolution changed. |
| Build | `make build` (the package is in `COLCON_PATHS`). |
| Calibration plate | Print **marker id 1** (= `DRONE=1`) at a known size, e.g. 50 mm (`calibration/generate_drone_markers.py`, 3x3 dictionary, the same one you fly). Glue it **flat** on a stiff plate (acrylic or foam board). Measure the printed black square with calipers and use that number for `MARKER_MM`. |
| Mocap balls | Put 4–5 reflective balls on the plate in an **asymmetric** layout, **outside the black and white marker area**, about 2–5 cm from its edge. If the balls glint in the C920 image, use smaller balls or move them out. |
| Rigid body | In the mocap software, define the plate as one rigid body while it lies flat. If you can, put the pivot on the marker centre. It isn't required: the offset is estimated. |
| Network | Both PCs on the same LAN. Find your IP with `hostname -I`. Open the port with `sudo ufw allow 5555/udp` if ufw is on. |

## 1. Lab PC (ROS 1): start the sender

Copy **`lab_pc/ros1_udp_sender_mocap.py`** to the lab PC (a USB stick is fine; it needs only `rospy`, Python 2 or 3):

```bash
rostopic list | grep -i pose                    # find the two bodies, e.g. /qualisys/aruco_plate/pose, /qualisys/c920/pose
rostopic echo -n 1 /qualisys/aruco_plate/pose   # the plate and the camera must show DIFFERENT positions
python ros1_udp_sender_mocap.py _target_ip:=<OUR PC IP> \
       _plate_pose:=/qualisys/aruco_plate/pose _camera_pose:=/qualisys/c920/pose
```

`<OUR PC IP>` is what `hostname -I` prints on our PC (e.g. `192.168.1.219`). Both PCs must be on the **same network**.
Every 5 s the sender prints what it does:
`sent 120 Hz to 192.168.1.219:5555 (/qualisys/aruco_plate/pose 120 Hz, at 0.143 -0.479 1.000)`. If it says
**"NO messages on ..."**, the topic name is wrong or the mocap isn't tracking the plate.

Optional: `_plate_vel:=...`, `_camera_vel:=...` (velocities), `_port:=5555`. Like the lab's sender, it puts the camera in packet
body 1 and the plate in body 2, which is what the receiver expects by default (`MOCAP_PLATE=2 MOCAP_CAMERA=1`).

**With the lab's sender (`rishabh_ros1_udp_sender.py`):** it uses the same packet. Its defaults are already right:
body 1 ("mf" slot) = `/qualisys/cam`, body 2 ("ship" slot) = `/qualisys/marker_1` (the plate). Run it **without**
topic arguments:

```bash
rosparam delete /ros1_udp_sender      # remove old _param:= values: they stay on the parameter server and override the code
python rishabh_ros1_udp_sender.py
rosnode info /ros1_udp_sender         # "Subscriptions" must list /qualisys/cam/... AND /qualisys/marker_1/...
```

If **both bodies show the same pose**, the sender was given the same topic for both. The receiver detects this and
prints `PROBLEM: body 1 and body 2 are IDENTICAL`. Fix it on the lab PC with the line above; our PC can't separate them.

**Why our sender rather than the lab's?** The lab's **sends nothing until
all four of its topics publish** (millennium_falcon pose and velocity, ship_deck_platform pose and velocity). With only our
plate tracked it waits forever and prints "Waiting for all 4 body topics before sending." That is why no data arrived.
It also resends the last pose at a fixed 100 Hz, so stale poses repeat; the receiver drops those repeats. 

## 2. Our PC: check the mocap arrives

**First, raw UDP, no ROS involved:**

```bash
make mocap_probe
```
```
listening on UDP 5555. This PC's IPs: 192.168.1.219 172.17.0.1  <- the lab sender's target_ip must be one of these
  port 5555: 118 pkt/s from 192.168.1.85, 244 B | lab 2-body seq 1520: body1 (0.040, 0.050, 2.930) t=1794.. body2 (0.143, -0.479, 1.000) t=1794..
```

| Probe shows | Meaning / fix |
|---|---|
| `nothing` | Nothing reaches this PC. Check the sender's `_target_ip` is in the IP list the probe prints and that the sender says "sent ... Hz". Check both PCs are on the same subnet (ping each other). Check the firewall (`sudo ufw status`; `sudo ufw allow 5555/udp`). Wired lab network vs. WiFi: they are often different subnets. |
| packets but `unknown format` | A different sender version; the size is printed, so tell me. |
| `body2 --` | The packet arrives but body 2 (the plate) is empty: the mocap lost the plate, or the sender has no plate topic. |
| `body1` and `body2` the same numbers | The sender reads the same mocap body twice (see the lab-sender notes in step 1). |
| `body2 (x, y, z)` changing when the plate moves | Everything works; Ctrl-C and go on. |

**Then the ROS receiver:**

```bash
make mocap                                             # logs every 5 s, see below
make run CMD="ros2 topic echo /mocap/plate/rpy_deg"    # second terminal: lift the plate -> /mocap/plate/pose z must INCREASE
```

A healthy log shows **two different positions**: the plate where you hold it, and the camera near the ceiling:
```
lab 2-body from 192.168.1.73 | camera = body 1: 100 Hz at (0.040, 0.050, 2.930) | plate = body 2: 100 Hz at (0.120, -0.310, 0.950) | packets 500, lost 0, clock offset -24.585 s
```

* The receiver also explains failures: "NOTHING received", "packets stopped", "PROBLEM: body 1 and body 2 are IDENTICAL", or "plate pose not updating". If the plate is the
  one near the ceiling, the bodies are swapped: use `MOCAP_PLATE=1 MOCAP_CAMERA=2`.
* `clock offset` is how far the lab PC's clock is off from ours (here 24.6 s). It is corrected automatically.
* **z doesn't increase when you lift the plate**: the mocap world is Y-up. Add `MOCAP_YUP=true` to every `make mocap*` command.
* Stop it with Ctrl-C. `make mocap_record` starts its own receiver, and the probe, receiver and recorder can't run at the
  same time because they share the UDP port (`make stop` if one is left over).

## 3. Calibrate: camera extrinsics in the mocap frame

**Terminal A**, the camera and detector (any cameras file works here, because only the raw detections are used):

```bash
make aruco 1 CAM1=/dev/video0 MARKER_MM=50
```

**Terminal B**, record:

```bash
make mocap_record NAME=calib
```

Watch `/cam1/debug_image` (`make run CMD="ros2 run rqt_image_view rqt_image_view /cam1/debug_image"`). Each detected
marker has its **axes** drawn (x red, y green, z blue = out of the marker) and its distance to the camera. Steady axes
mean a good detection; axes flipping around show the PnP ambiguity of a small or far marker.

Then **move the plate under the camera for 60–120 s**:

* Cover the **whole camera footprint**: corners and edges, not only the centre. At 1 m below the camera the footprint is about ±0.7 m × ±0.4 m.
* Cover **several heights**, from the floor up to about 1.5 m.
* **Tilt** the plate ±20–30° in both directions and **turn** it through a full yaw circle. The rotation is what separates "where the camera is" from "where the marker sits on the body".
* Move **slowly** (under 0.5 m/s; faster frames are dropped as blurred), and pause briefly here and there.
* Keep your hands and head from hiding the balls from the mocap or the marker from the camera.

Press Ctrl-C to stop. The bag goes to `mocap_bags/calib_<date>_<time>/`. Then solve:

```bash
make mocap_extrinsics BAG=mocap_bags/calib_20261118_101500 MARKER_MM=50
```

```
  time offset, coarse (position only): +12.5 ms  (14.2 mm)
  frames used: 2830 of 2911 (no mocap: 20, faster than 0.6 m/s: 61)
  time offset, final: dt = +11.0 ms
camera 1 in the mocap frame
  position          [0.0412, 0.0533, 2.9402] m    (1-sigma [0.6, 0.7, 0.5] mm)
  optical axis      [-0.06, 0.08, -0.995]  (5.70 deg from straight down)
marker on the rigid body (T_BM)
  centre            [1.2, -3.4, 8.0] mm
fit
  corner reprojection RMS 0.45 px ...   <- the quantity that is minimised
```

**Good result:** reprojection RMS below 1 px, camera 1-sigma below 2–3 mm, and **no WARNING lines**. A warning tells
you what was missing: move over more area, lift the plate higher, or rotate it more. If you get one, record again.

Outputs (in `calibration/output/`, which is not committed):

| File | Contents |
|---|---|
| `cameras_mocap.yaml` | A normal cameras file (same intrinsics and marker section as `cameras_calibrated.yaml`), with the camera pose in the **mocap** frame, plus a `mocap:` section: `time_offset_s`, `body_to_marker` (T_BM), residuals, the bag used. |
| `cameras_mocap_report.txt` | The printout above. |
| `cameras_mocap_residuals.png` | Residuals over time, coverage map, time-offset curve. |

## 4. Record test runs (mocap + ArUco + x y z, roll pitch yaw)

Restart the camera in the **mocap frame**. Every camera topic then lives in the same frame as the mocap:

```bash
# terminal A (Ctrl-C the old one)
make aruco 1 CAM1=/dev/video0 MARKER_MM=50 CAMERAS_FILE=$PWD/calibration/output/cameras_mocap.yaml
# terminal B: one bag per test
make mocap_record NAME=static_centre      # Ctrl-C when done, then the next one:
make mocap_record NAME=hand_sweep
make mocap_record NAME=flight1 IMAGES=1   # IMAGES=1 also records the compressed camera + debug image (big)
```

Don't use `make aruco_zero`, `WORLD_OFFSET` or `ATT_OFFSET` during these runs. They shift the camera output away from
the mocap frame. `mocap_record` saves their values in `meta.yaml`, so you can check afterwards.

Suggested test runs: static at about 9 grid points (centre, edges, corners) and 3 heights, 10 s each; slow hand
sweeps; yaw turns; fast moves (lag); real flight; covering the marker for a moment (dropouts).

### What's in each bag

| Topic | Type | What |
|---|---|---|
| `/mocap/plate/pose`, `/mocap/plate/velocity`, `/mocap/plate/rpy_deg` | PoseStamped, TwistStamped, Vector3Stamped | The ArUco plate's mocap rigid body (raw), its velocity, roll / pitch / yaw in deg |
| `/mocap/camera/pose`, `/mocap/camera/velocity`, `/mocap/camera/rpy_deg` | same | The camera's mocap rigid body |
| `/mocap/plate/drone_pose`, `/mocap/plate/drone_rpy_deg` | PoseStamped, Vector3Stamped | The mocap moved to **exactly the point and axes `/drone1/odom_in` reports** (marker centre − 32 mm, FLU, nose = marker top). Present once `cameras_mocap.yaml` exists. Compare these directly, live or in the bag. |
| `/cam1/markers` | magis_aruco_msgs/MarkerDetections | Corner pixels of every detection (lets you redo everything offline) |
| `/cam1/camera_info` | CameraInfo | Intrinsics |
| `/droneK/odom_in`, `/droneK/odom_filtered`, `/droneK/odom` | Odometry | Raw per-frame PnP, EKF output, what the drone uses |
| `/droneK/odom_in/rpy_deg`, `/droneK/odom_filtered/rpy_deg` | Vector3Stamped | Their roll / pitch / yaw in deg |
| `/droneK/aruco_ekf/diag` | DiagnosticArray | EKF state |
| `/cam1/image_raw/compressed`, `/cam1/debug/compressed` | CompressedImage | Only with `IMAGES=1` |

Next to the bag: `meta.yaml` (cameras file, offsets, drones, port), `cameras_runtime.yaml` (a copy of the cameras file
`make aruco` was running with) and `receiver.log`.

Live view: `make run CMD="ros2 run rqt_plot rqt_plot /mocap/plate/drone_rpy_deg/vector/z /drone1/odom_filtered/rpy_deg/vector/z"`,
or the same for `pose.position.x` and the other fields.

## 5. Analyse

```bash
make mocap_compare BAG=mocap_bags/hand_sweep_20261118_103000 MARKER_MM=50
```

It compares three sources against the mocap (moved to base_link with T_BM, shifted by the calibrated `dt`):

* `pnp`: single-frame PnP recomputed from `/cam1/markers` with the mocap extrinsics. This is the pure measurement accuracy.
* `odom_in`: what the EKF node published raw.
* `odom_filtered`: the EKF output.

For each source it reports the bias, std, RMSE, p95 and max of x / y / z and roll / pitch / yaw, plus the **lag** against
the mocap. Output goes to `<bag>/compare/`: `report.txt`, `pnp.csv`, `odom_in.csv`, `odom_filtered.csv` (columns:
`t, aruco_x..yaw, mocap_x..yaw, err_x..err_yaw`), and `*_trajectory.png` / `*_errors.png` (histograms and an error map over
the floor).

Bags recorded while `make aruco` ran with another cameras file (e.g. `cameras_calibrated.yaml`) still work: the odometry
is converted with `cameras_runtime.yaml` from the bag folder.

## Reference

### Make targets

| Command | |
|---|---|
| `make mocap [N]` | Receiver + rpy helper, live only |
| `make mocap_record [N] NAME=x [IMAGES=1]` | Receiver + bag → `mocap_bags/x_<date>/` (N = number of drones whose topics are recorded) |
| `make mocap_extrinsics BAG=... [DRONE=1] [MARKER_MM=50] [ARGS="--pivot 0,0,0.01"]` | → `calibration/output/cameras_mocap.yaml` |
| `make mocap_compare BAG=... [DRONE=1] [MARKER_MM=50]` | → `<bag>/compare/` |
| Common variables | `MOCAP_PORT=5555`, `MOCAP_STAMP=auto\|receive\|sender`, `MOCAP_YUP=false`, `MOCAP_FILE=` (extrinsics file), `MOCAP_BAGS=mocap_bags` |

`MARKER_MM=60,50,40` works as in `make aruco`: drone K's own size is used.

### `mocap_extrinsics` options (via `ARGS=`)

`--pivot x,y,z` and `--pivot-sigma` (where you think the marker centre is on the rigid body, default 0,0,0 ± 3 cm; only
matters if the plate wasn't rotated much), `--max-speed 0.6`, `--time-offset` (skip the search),
`--base-cameras` (whose intrinsics and marker section to keep), `--mocap-topic`, `--camera`.

### Receiver parameters

`port` 5555, `bind_ip` 0.0.0.0, `plate_body` 2, `camera_body` 1, `topic_prefix` /mocap, `frame_id` mocap,
`y_up` false, `dedup` true (drop repeated stamps), `extrinsics_file`, `drift_ppm` 100, and `stamp`:

* `auto` (default): the sender's stamp mapped onto our clock by a running minimum of (receive − send). It keeps the mocap's own timing and doesn't need NTP.
* `receive`: our clock at arrival, which adds network jitter (up to 10 ms with the lab sender's timer).
* `sender`: the sender's stamp as is. Use it only with chrony / NTP between the PCs.

It reads every packet format of the lab bridge: 2-body `!I30d` (244 B), 2-body legacy `30d`, 1-body `!I15d` / `15d`, and
the old pose-only `!I8d` (68 B, `ros1_udp_sender2.py`). Empty bodies (NaN, or a zero quaternion) are skipped. Topics:
`/mocap/plate/{pose,velocity,rpy_deg}` (packet body `plate_body`, default 2), `/mocap/camera/{pose,velocity,rpy_deg}`
(`camera_body`, default 1, 0 = none) and `/mocap/plate/{drone_pose,drone_rpy_deg}` once calibrated. Make variables:
`MOCAP_PLATE`, `MOCAP_CAMERA`.

### Files

| File | Where it runs | |
|---|---|---|
| `lab_pc/ros1_udp_sender_mocap.py` | lab PC (ROS 1) | Our sender, **use this one** |
| `ros1_udp_sender.py`, `ros2_udp_receiver.py` (repo root) | lab PC / our PC | The lab's originals. Their receiver also reads our sender's packets (publishes `/qualisys/millennium_falcon/pose`) |
| `magis_mocap_udp/udp_receiver_node.py` | our PC | `mocap_udp_receiver` |
| `magis_mocap_udp/probe.py` | our PC (no ROS needed: `python3 src/magis_mocap_udp/magis_mocap_udp/probe.py`) | Raw UDP check |
| `magis_mocap_udp/protocol.py` | | Packet formats |

### How the calibration works

For every camera frame *i* that saw the marker, with C the camera, M the marker, W the mocap world and B the rigid body:

    T_WC · T_CM(i) = T_WB(i) · T_BM

T_WB(i) is the mocap pose interpolated at the camera's exposure stamp + dt. The unknowns are **T_WC** (the camera
extrinsics) and **T_BM** (the marker on the body), 12 numbers in all.

1. **dt**: a grid search for the time shift that makes the two trajectories most rigidly alike.
2. **First fit** on the PnP poses: Umeyama, then Levenberg–Marquardt with Huber reweighting. Each frame keeps whichever of the two IPPE solutions agrees with the mocap.
3. **dt refined** with the full model.
4. **Final fit** on the **corner reprojection error** in pixels. A 5 cm marker 2–3 m away has about 2 cm of depth noise per frame, skewed along the viewing ray, while its corners are sub-pixel. Minimising pixels removes the bias that a 3D-position fit picks up from that depth noise (about 1 cm in the synthetic test).

The 1-sigma values come from the Gauss–Newton covariance. `test/test_extrinsics.py` checks the whole fit on synthetic
data: the camera is recovered within 4 mm and 0.2°, and dt within 2 ms.

### Notes

* The camera's own mocap body (`/mocap/camera/pose`) is recorded too. It is the mocap's direct view of where the camera
  housing is, which is a sanity check for `mocap_extrinsics`. Expect a fixed offset of a few cm and degrees: the balls
  aren't at the optical centre.
* Mocap IR strobes can flicker in the C920 image. Check `/cam1/debug/compressed` (`RQT=1`, or `rqt_image_view`).
* All tools run in the Docker image (Foxy: numpy, OpenCV 4.2, rosbag2_py), with no extra installs. Unit tests:
  `make run CMD="cd src/magis_mocap_udp && python3 -m pytest -q test"`.

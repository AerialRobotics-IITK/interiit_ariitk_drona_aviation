# magis_mocap_udp — mocap ground truth for the ArUco camera tracking

The lab's motion capture (Qualisys / OptiTrack) runs on a **ROS 1** PC. This package:

1. **brings the mocap into ROS 2.** A small ROS 1 script on the lab PC sends the mocap pose over UDP, and
   `mocap_udp_receiver` (our PC, Foxy) publishes it as `/real/mocap/camera/pose`, `/real/mocap/aruco_marker1/pose` (the ArUco plate) and `/real/mocap/drone1/pose` (PoseStamped) with their `/velocity` (TwistStamped). No `ros1_bridge` is needed.
   The packet is the 3-body `!I45d` (pose + inertial velocity per body, see `protocol.py`).
2. **finds the camera's extrinsics in the mocap frame** (`mocap_extrinsics`). You move one ArUco plate that also carries
   mocap balls under the camera. The tool syncs the two streams in time, then solves for the camera pose in the
   mocap world and for where the marker sits on the mocap rigid body.
3. is the **truth of the accuracy test of the vision positioning**: the package `localization_eval` (profile `real-vision-test`,
   [its README](../localization_eval/README.md)) records the inputs (`make record`), compares the raw detection, the EKF and this mocap live
   and in reports (`make eval`, `make report`, `make replay`). The old `make mocap_record` and `mocap_compare` are replaced by it.

```
 LAB PC (ROS 1)                                   OUR PC (ROS 2 Foxy, Docker)
 mocap driver ─ /qualisys/<body>/pose             C920 ─ make aruco ─ /real/camera/markers ─ ekf_fusion ─ /ekf2/drone1/odom
        │                                                                                  │
 ros1_udp_sender_pose_velocity.py ─ UDP :5555 (364 B) ─► mocap_udp_receiver ─ /real/mocap/aruco_marker1/pose ┤
                                                                                    make record (bag) / make eval
                                                                                            │
                         mocap_extrinsics (calibration run) ──► calibration/output/cameras_mocap.yaml
                         localization_eval (make eval, report, replay) ──► ~/.magis/vision_tests/<run>/report/
```

---

## 0. Before the lab day (one time)

| What | How |
|---|---|
| Lens intrinsics | Already done with the checkerboard: `make aruco_calib` → `~/.magis/cameras/cam1_c920.yaml`. Recalibrate if the focus or resolution changed. |
| Build | `make build` (the package is in `COLCON_PATHS`). |
| Calibration plate | Print **marker id 1** (the calibration always uses marker 1) at a known size, 60 mm (`calibration/generate_drone_markers.py`, 3x3 dictionary, the same one you fly). Glue it **flat** on a stiff plate (acrylic or foam board). Measure the printed black square with calipers and give that size to `make aruco` (`MARKER_CM`): the PnP is done there. |
| Mocap balls | Put 4–5 reflective balls on the plate in an **asymmetric** layout, **outside the black and white marker area**, about 2–5 cm from its edge. If the balls glint in the C920 image, use smaller balls or move them out. |
| Rigid body | In the mocap software, define the plate as one rigid body while it lies flat. If you can, put the pivot on the marker centre. It isn't required: the offset is estimated. |
| Network | Both PCs on the same LAN. Find your IP with `hostname -I`. Open the port with `sudo ufw allow 5555/udp` if ufw is on. |

## 1. Lab PC (ROS 1): start the sender

Copy **`lab_pc/ros1_udp_sender_pose_velocity.py`** into the `mocap_qualisys` package (`scripts/`, then `chmod +x`) and
**`rishabh_inter_iit.launch`** (repo root) into its `launch/` folder (a USB stick is fine; the sender needs only `rospy`, Python 2 or 3).
Then, with roscore running:

```bash
rostopic list | grep -i qualisys      # cam, drone1..drone4, marker_1: each with pose, velocity (and odom, which is NOT used)
roslaunch mocap_qualisys rishabh_inter_iit.launch server_address:=<QTM PC IP> udp_port:=-1 target_ip:=<OUR PC IP>
```

`<OUR PC IP>` is what `hostname -I` prints on our PC (e.g. `192.168.1.23`); it has no default and must be given. Both PCs must
be on the **same network**. The sender reads `/qualisys/<body>/pose` and `/qualisys/<body>/velocity` (both inertial) of the bodies
`[cam, drone1, drone2, drone3, drone4, marker_1]` and sends them as packet slot 1 to 6 (`camera`, `drone1` to `drone4`,
`aruco_marker1` on our PC, `body_names` in `config/real.yaml`, the same order; marker_1 is the plate on its stand, not on a drone). To use other bodies change the `bodies` list in the launch file. At start it logs `slot 1 = cam: ...` and the
`frame_id` of every velocity; a warning says when a velocity looks like a body frame.
If it logs **"No pose received yet"**, the driver is not publishing yet.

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
make run CMD="ros2 topic echo /real/mocap/aruco_marker1/pose"    # second terminal: lift the plate -> pose.pose.position.z must INCREASE
```

A healthy log shows **two different positions**: the plate where you hold it, and the camera near the ceiling:
```
lab 2-body from 192.168.1.73 | camera = body 1: 100 Hz at (0.040, 0.050, 2.930) | plate = body 2: 100 Hz at (0.120, -0.310, 0.950) | packets 500, lost 0, clock offset -24.585 s
```

* The receiver also explains failures: "NOTHING received", "packets stopped", "PROBLEM: body 1 and body 2 are IDENTICAL", or "plate pose not updating". If the plate is the
  one near the ceiling, the bodies are swapped: use `MOCAP_NAMES=camera,drone1,drone2,drone3,drone4,aruco_marker1`.
* `clock offset` is how far the lab PC's clock is off from ours (here 24.6 s). It is corrected automatically.
* **z doesn't increase when you lift the plate**: the mocap world is Y-up. Add `MOCAP_YUP=true` to every `make mocap*` command.
* Stop it with Ctrl-C. The probe and the receiver can't run at the same time because they share the UDP port (`make stop` if one is left over).

## 3. Calibrate: camera extrinsics in the mocap frame

**Terminal A**, the camera and detector (any cameras file works here, because only the raw detections are used):

```bash
make camera                     # terminal A1: the camera driver (/real/camera/...)
make aruco                      # terminal A2: the detector
```

**Terminal B**, the receiver and the recording (profile `real-vision-test`):

```bash
make use real-vision-test
make mocap                      # terminal B1: the UDP receiver
make record NAME=calib          # terminal B2: a bag of the inputs into the run calib_<date>_<time>
```

Watch `/real/camera/debug_image` (`make run CMD="ros2 run rqt_image_view rqt_image_view /real/camera/debug_image"`). Each detected
marker has its **axes** drawn (x red, y green, z blue = out of the marker) and its distance to the camera. Steady axes
mean a good detection; axes flipping around show the PnP ambiguity of a small or far marker.

Then **move the plate under the camera for 60–120 s**:

* Cover the **whole camera footprint**: corners and edges, not only the centre. At 1 m below the camera the footprint is about ±0.7 m × ±0.4 m.
* Cover **several heights**, from the floor up to about 1.5 m.
* **Tilt** the plate ±20–30° in both directions and **turn** it through a full yaw circle. The rotation is what separates "where the camera is" from "where the marker sits on the body".
* Move **slowly** (under 0.5 m/s; faster frames are dropped as blurred), and pause briefly here and there.
* Keep your hands and head from hiding the balls from the mocap or the marker from the camera.

Press Ctrl-C to stop. The bag goes to the run folder `~/.magis/vision_tests/calib_<date>_<time>/bag/`. Then solve:

```bash
make mocap_extrinsics RUN=calib_20261118_101500     # or RUN=latest
```

```
  detections 4735; 12 seen edge-on (marker normal > 60 deg from the line of sight) are dropped
  time offset, coarse (position only): +65.0 ms  (15.7 mm)
  frames used: 4634 of 4735 (no mocap: 1, faster than 0.6 m/s: 88)
  time offset, final: dt = +68.5 ms;  1124 frames with a flipped / noisy rotation dropped (> 12 deg off the fit)
camera 1 in the mocap frame
  position          [-1.3937, -3.0993, 1.4087] m    (1-sigma [0.2, 0.2, 0.2] mm)
  optical axis      [0.7305, 0.6671, -0.1459]  (81.61 deg from straight down)
marker on the rigid body (T_BM)
  centre            [-3.1, -2.0, -11.7] mm
fit
  residual in the camera axes: sideways 6.1 mm per axis (accurate: this is the quality of the fit), depth 22.7 mm (a small marker's depth is noisy)
  rotation residual median 3.00 deg, p95 9.63 deg
```

**Good result:** the **sideways residual below about 8 mm** (the depth residual of a small marker is always larger and is down-weighted on purpose), a
rotation residual median of a few degrees, and **no WARNING lines**. The printed 1-sigma is too optimistic; the real repeatability, from fitting the even
and odd 10 s blocks of one recording separately, was 2.7 mm in position and 0.2 deg in orientation. A warning tells
you what was missing: move over more area, lift the plate higher, or rotate it more. If you get one, record again.

Outputs (in `calibration/output/`, which is not committed):

| File | Contents |
|---|---|
| `cameras_mocap.yaml` | A normal cameras file (same intrinsics and marker section as `cameras_calibrated.yaml`), with the camera pose in the **mocap** frame, plus a `mocap:` section: `time_offset_s`, `body_to_marker` (T_BM), residuals, the bag used. |
| `cameras_mocap_report.txt` | The printout above. |
| `cameras_mocap_residuals.png` | Residuals over time, coverage map, time-offset curve. |

## 4. The test runs and the analysis

Done by the profile `real-vision-test` and `src/localization_eval`: [its README](../localization_eval/README.md) and
[docs/mocap/07-recording-analysis.md](../../docs/mocap/07-recording-analysis.md). In short: `make mocap`, `make camera`, `make aruco`,
`make drones`, `make ekf_fusion` (the last three read `calibration/output/cameras_mocap.yaml`), `make eval NAME=static_01` (live window
with the raw detection, the EKF and the mocap in one graph per quantity), `make record NAME=static_01`, then `make runs`,
`make report RUN=latest`, `make replay RUN=static_01 SET="..."`. Suggested runs: static at about 9 grid points and 3 heights, 10 s each;
slow hand sweeps; yaw turns; fast moves (lag); covering the marker for a moment (dropouts).

The mocap topics this package publishes (`/real/mocap/<body>/{pose,velocity}`):

| Topic | Type | What |
|---|---|---|
| `/real/mocap/camera/pose` | `geometry_msgs/PoseStamped` (+ `/velocity`, `TwistStamped`) | packet body 1: the camera's mocap rigid body |
| `/real/mocap/aruco_marker1/pose` | `geometry_msgs/PoseStamped` (+ `/velocity`, `TwistStamped`) | packet body 6: the ArUco plate's rigid body on its stand (only for the old plate way of calibration and truth) |
| `/real/mocap/drone1/pose` ... `drone4` | `geometry_msgs/PoseStamped` (+ `/velocity`, `TwistStamped`) | packet body 2 to 5: the rigid body of drone K (QTM `droneK`) |

## Reference

### Make targets

| Command | |
|---|---|
| `make mocap` | Receiver, live only (options: `src/magis_bringup/config/real.yaml`) |
| `make drones` (profile real-mocap) | Drones + `drone_odom_publisher` on `/real/mocap/{name}/{pose,velocity}` (same config file) |
| `make record NAME=x [IMAGES=1]`, `make eval`, `make runs`, `make report RUN=...`, `make replay RUN=...` | the accuracy test (profile real-vision-test, package localization_eval) |
| `make mocap_extrinsics RUN=calib_... [ARGS="--pivot 0,0,0.01"]` (or `BAG=<folder>`; always marker 1) | → `calibration/output/cameras_mocap.yaml` |
| Common variables | `MOCAP_PORT=5555`, `MOCAP_STAMP=auto\|receive\|sender`, `MOCAP_YUP=false`, `MOCAP_FILE=` (extrinsics file) |

Inputs: exactly `/real/mocap/drone1/pose` (a plate instead: `ARGS="--mocap-topic /real/mocap/aruco_marker1/pose"`) and `/raw_aruco_detection/drone1/odom` (its pose part only), converted back to the camera frame with the camera pose file `make aruco` used (the run's `cameras_runtime.yaml`, else `cameras_real.yaml`). The marker size is the one `make aruco` used.

### `mocap_extrinsics` options (via `ARGS=`)

`--pivot x,y,z` and `--pivot-sigma` (where you think the marker centre is on the rigid body, default 0,0,0 ± 3 cm; only
matters if the plate wasn't rotated much), `--max-speed 0.6`, `--time-offset` (skip the search),
`--base-cameras` (whose intrinsics and marker section to keep), `--mocap-topic`, `--detection-topic`, `--detection-cameras FILE`, `--camera`.

### Receiver parameters

`port` 5555, `bind_ip` 0.0.0.0, `body_names` camera,drone1,drone2,drone3,drone4,aruco_marker1 (packet slot 1 to 6; `-` skips one),
`topic_prefix` /real/mocap, `frame_id` mocap, `y_up` false, `dedup` true (drop repeated stamps),
`world_offset` [0,0,0], `world_yaw_deg` 0 (mocap frame -> room frame),
`drift_ppm` 100, and `stamp`:

* `auto` (default): the sender's stamp mapped onto our clock by a running minimum of (receive − send). It keeps the mocap's own timing and doesn't need NTP.
* `receive`: our clock at arrival, which adds network jitter (up to 10 ms with the lab sender's timer).
* `sender`: the sender's stamp as is. Use it only with chrony / NTP between the PCs.

It reads every packet format of the lab bridge: 3-body `!I45d` (364 B), 2-body `!I30d` (244 B), 2-body legacy `30d`,
1-body `!I15d` / `15d`, and the old pose-only `!I8d` (68 B). Empty bodies (NaN, or a zero
quaternion) are skipped. Topics: ONLY `/real/mocap/<name>/{pose,velocity}` (PoseStamped + TwistStamped) per named slot, by default
`/real/mocap/camera/pose`, `/real/mocap/aruco_marker1/pose`, `/real/mocap/drone1/pose`. Make variable: `MOCAP_NAMES`.
Nothing else is published by the receiver. Pose and velocity are BOTH in the inertial (world) frame (this repo's convention, which every consumer here assumes): `frame_id` mocap, the pose is the position and orientation of the body, the velocity is the linear and angular velocity in the world frame, as the sender sends it (the sender must send the mocap driver's inertial `/velocity`, not the twist of its `odom`, which is in the body frame). Pose and velocity are published independently, each only when its stamp is new; a body without a velocity gets only `pose`. If the QTM origin/axes are not the room frame (ENU, origin at the floor centre), set `MOCAP_WORLD=x,y,z` and `MOCAP_WORLD_YAW=deg` (p_room = Rz(yaw) p_mocap + offset; attitude and velocities rotated too). Roll / pitch / yaw: from the quaternion (e.g. plotjuggler's quaternion-to-rpy).

### Files

| File | Where it runs | |
|---|---|---|
| `lab_pc/ros1_udp_sender_pose_velocity.py` | lab PC (ROS 1) | The sender: pose + inertial velocity of up to 6 bodies, `!I45d` (3) or `!I90d` (4 to 6) |
| `rishabh_inter_iit.launch` (repo root) | lab PC | roslaunch: the Qualisys driver + the sender (`target_ip:=` required) |
| `magis_mocap_udp/udp_receiver_node.py` | our PC | `mocap_udp_receiver` |
| `magis_mocap_udp/probe.py` | our PC (no ROS needed: `python3 src/magis_mocap_udp/magis_mocap_udp/probe.py`) | Raw UDP check |
| `magis_mocap_udp/protocol.py` | | Packet formats |

### How the calibration works

For every camera frame *i* that saw the marker, with C the camera, M the marker, W the mocap world and B the rigid body:

    T_WC · T_CM(i) = T_WB(i) · T_BM

T_WB(i) is the mocap pose interpolated at the camera's exposure stamp + dt. The unknowns are **T_WC** (the camera
extrinsics) and **T_BM** (the marker on the body), 12 numbers in all.

1. **dt**: a grid search for the time shift that makes the two trajectories most rigidly alike.
2. **Gate:** frames where the marker is seen edge-on (normal more than 60° from the line of sight) are dropped.
3. **Fit** on the detection poses: Umeyama, then Levenberg–Marquardt with Huber reweighting, the position residual weighed **per camera axis**: sideways tightly,
   depth loosely (a small marker's PnP is accurate sideways and noisy in depth, growing with the range squared).
4. **Rotation outliers** (flipped PnP solutions: more than max(12°, 2.5 × median) off the fit) are dropped and the fit repeated, up to 4 rounds; the time
   offset is searched again with the full model (wide first, then narrow).
The input is a pose per frame, not corner pixels; the corner-based fit (library function `calibrate()`) would be more accurate still.

The 1-sigma values come from the Gauss–Newton covariance. `test/test_extrinsics.py` checks the whole fit on synthetic
data, also with a fifth of the frames flipped: the camera is recovered within 12 mm, dt within 6 ms.

### Notes

* The camera's own mocap body (`/real/mocap/camera/pose`) is recorded too. It is the mocap's direct view of where the camera
  housing is, which is a sanity check for `mocap_extrinsics`. Expect a fixed offset of a few cm and degrees: the balls
  aren't at the optical centre.
* Mocap IR strobes can flicker in the C920 image. Check `/real/camera/debug/compressed` (`RQT=1`, or `rqt_image_view`).
* All tools run in the Docker image (Foxy: numpy, OpenCV 4.2, rosbag2_py), with no extra installs. Unit tests:
  `make run CMD="cd src/magis_mocap_udp && python3 -m pytest -q test"`.

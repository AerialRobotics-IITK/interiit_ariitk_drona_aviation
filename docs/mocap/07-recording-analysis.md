# 07. Recording and analysing: the accuracy test (profile `real-vision-test`)

The old `make mocap_record` and `make mocap_compare` are replaced by the profile **`real-vision-test`** and the package
[`src/localization_eval`](../../src/localization_eval/README.md). It compares, for the drone's base_link and in one frame (the mocap frame),
three things: the **raw detection** (`/raw_aruco_detection/droneK/odom`), the **EKF** (`/ekf2/droneK/odom`) and the **mocap** truth
(`/eval/truth/droneK/odom`, the mocap body `aruco_marker<K>` moved to base_link with the plate offset of the extrinsics).

```bash
make use real-vision-test
make mocap ; make camera ; make aruco ; make drones ; make ekf_fusion        # one terminal each, each checked
make eval NAME=static_01 NOTE="drone on the floor"     # the live window: position, velocity, orientation, three curves each; CSV saved
make record NAME=static_01                              # optional: a bag of the inputs, to replay later
```

Afterwards (no profile needed):

```bash
make runs                                  # every run: number, name, data, minutes, note, accuracy
make report RUN=latest                     # RUN=<number> | <name> | a,b ; SEGMENT=12:40 ; DRONE_N=2
make replay RUN=static_01 SET="camera.pos_noise_xy=0.003"   # the same recorded inputs through the chain again, with other settings
```

The report (`~/.magis/vision_tests/<run>/report/`) has `summary.md` (per axis and 3D: rmse, mean, p95, max of position, velocity and the
three angles, for the EKF and the raw detection, the best time shift, the EKF coverage), `overview_droneK.png` and `errors_droneK.png`.

**Calibration first** (once per camera position): `make record NAME=calib`, move the plate under the camera for 60 to 120 s (see
[06-calibration.md](06-calibration.md)), then `make mocap_extrinsics RUN=calib_<date>_<time>` writes
`calibration/output/cameras_mocap.yaml` (camera pose in the mocap frame, where the plate sits on its mocap body, the time offset), which the
profile gives to `make aruco`, `make ekf_fusion` and the truth. Without it the steps warn and use the nominal camera pose.

Mocap bodies: the receiver's `body_names` (`config/real.yaml`) must contain `camera` and `aruco_marker<K>` for the drones under test.
Everything else (topics, offsets, window length, thresholds): `src/localization_eval/config/eval.yaml`.

"""EKF node: marker detections of all cameras -> raw /droneK/odom_in and filtered /droneK/odom_filtered.

  raw       /droneK/odom_in        per-frame PnP pose of the marker (no filtering, no gating, one message per detection)
  filtered  /droneK/odom_filtered  EKF output (gated, latency-compensated); magis_mocap (source odom) turns it into /droneK/odom

Marker id k is drone k (one TIGHT+X filter each). Detections are held `reorder_s` and fused in
stamp order, late ones are dropped and counted. Odometry is published only while the filter is
`tracking` (gated): when tracking is lost the consumer's odom timeout fires, as designed.

  /camK/markers (MarkerDetections)  ->  /droneK/odom_in, /droneK/odom_filtered, /droneK/aruco_ekf/diag

World-frame offset: `world_offset` [x, y, z] (m) = where the origin should be, in the calibrated frame. Every published
position (odom_in, odom_filtered, the camera TF) is  p - world_offset. It can be changed while running:
  ros2 param set /aruco_ekf world_offset "[0.05, -0.12, 0.0]"
(e.g. put the drone on the spot that should be the origin and enter the position it shows now).
Attitude offset: `attitude_offset_deg` [roll, pitch, yaw] (deg). Published roll / pitch / yaw (odom_in, odom_filtered) = estimate - offset
(yaw wrapped to +-180). Set the drone level and facing the heading that should be yaw 0, enter the roll / pitch / yaw it shows now:
  ros2 param set /aruco_ekf attitude_offset_deg "[2.0, -1.5, 30.0]"
It changes the orientation only: positions are not rotated.
Zero at the current pose: service /droneK/set_origin (std_srvs/Trigger) sets both offsets from drone K's current filtered pose, so that drone
then reads position 0, 0, 0 and roll / pitch / yaw 0 (make aruco_zero [DRONE=K]). It needs the drone to be tracked.
"""
import math
import dataclasses
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped

from sensor_msgs.msg import CameraInfo

from magis_aruco_msgs.msg import MarkerDetections

from .ekf_core import Ekf, EkfConfig, InputWatch, pnp_world
from .geometry import CameraModel, load_cameras, quat_from_R, rot_zyx, wrap
from .nodes_common import DETECTION_QOS, SENSOR_QOS, stamp_to_sec, sec_to_stamp

EKF_FIELDS = ["marker_size", "marker_dz", "calib_rot_deg", "sigma_acc", "sigma_angacc", "r_px", "r_px_x",
              "reinit_after", "coast_time", "reacquire_after", "coast_tau", "min_updates_to_track",
              "max_track_sigma", "rp_tau", "rp_tau_rest", "adaptive_q", "sigma_acc_rest", "sigma_angacc_rest", "move_px_rest", "move_px_move",
              "move_speed_rest", "move_speed_move", "rest_damp_tau", "z_q_scale", "estimate_corner_bias", "corner_bias_sigma0", "corner_bias_walk", "stereo_window",
              "estimate_tilt", "sigma_tilt", "sigma_tilt_rest", "tilt_sigma0_deg",
              "tilt_prior_deg", "tilt_prior_rest_deg", "tilt_tau", "blur_edge_gain", "blur_edge_onset", "blur_exposure_s",
              "reinit_jump_m", "reinit_jump_window", "reinit_jump_confirm"]


class EkfNode(Node):
    def __init__(self):
        super().__init__("aruco_ekf")
        defaults = EkfConfig()
        for k in EKF_FIELDS:
            self.declare_parameter(k, getattr(defaults, k))
        self.declare_parameter("drones", [1])
        self.declare_parameter("marker_sizes", [0.0])     # per-drone marker side [m], parallel to `drones`; <= 0 / short = marker_size
        self.declare_parameter("cameras_file", "")
        self.declare_parameter("use_camera_info", True)
        self.declare_parameter("camera_info_shift_px", 0.0)
        self.declare_parameter("reorder_s", 0.020)
        self.declare_parameter("output_rate", 100.0)
        self.declare_parameter("latency_compensation", True)
        self.declare_parameter("max_prediction_s", 0.3)
        self.declare_parameter("camera_timeout_s", 0.3)   # no detection message (not even an empty one) for this long: stop publishing
        self.declare_parameter("origin_max_speed", 0.1)   # set_origin refuses while the drone moves faster than this [m/s]
        self.declare_parameter("publish_camera_tf", True)
        self.declare_parameter("world_offset", [0.0, 0.0, 0.0])
        self.declare_parameter("attitude_offset_deg", [0.0, 0.0, 0.0])

        cfg = EkfConfig(**{k: type(getattr(defaults, k))(self.get_parameter(k).value) for k in EKF_FIELDS})
        spec = load_cameras(self.get_parameter("cameras_file").value)["cameras"]
        self.cam_index = {c["index"]: i for i, c in enumerate(spec)}      # camera_index -> filter slot
        self.cams = [CameraModel(c["K"], c["R_wc"], c["c"], c["name"]) for c in spec]
        self.drones = [int(d) for d in self.get_parameter("drones").value]
        sizes = [float(v) for v in self.get_parameter("marker_sizes").value]
        self.marker_size = {d: (sizes[i] if i < len(sizes) and sizes[i] > 0 else cfg.marker_size)
                            for i, d in enumerate(self.drones)}
        self.filters = {d: Ekf(dataclasses.replace(cfg, marker_size=self.marker_size[d]), self.cams) for d in self.drones}
        self.reorder = float(self.get_parameter("reorder_s").value)
        self.predict_fwd = bool(self.get_parameter("latency_compensation").value)
        self.max_pred = float(self.get_parameter("max_prediction_s").value)
        self.buffer = []                  # (stamp, arrival, camera_index, {id: corners})
        self.watch = InputWatch(float(self.get_parameter("camera_timeout_s").value))
        self.n_resets = 0
        self.stats = {d: dict(pub=0, late=0, was_tracking=False) for d in self.drones}
        self.n_late = 0
        self.n_msgs = 0

        self.raw_pub = {d: self.create_publisher(Odometry, "/drone%d/odom_in" % d, 10) for d in self.drones}
        self.origin_srv = {d: self.create_service(Trigger, "/drone%d/set_origin" % d,
                                                  lambda req, res, d=d: self._set_origin(d, res)) for d in self.drones}
        self.odom_pub = {d: self.create_publisher(Odometry, "/drone%d/odom_filtered" % d, 10) for d in self.drones}
        self.cfg = cfg
        self.spec = spec
        self.world_offset = self._parse_offset(self.get_parameter("world_offset").value)
        if self.world_offset is None:
            raise ValueError("world_offset must be 3 numbers [x, y, z] (m)")
        self.att_offset = self._parse_offset(self.get_parameter("attitude_offset_deg").value)
        if self.att_offset is None:
            raise ValueError("attitude_offset_deg must be 3 numbers [roll, pitch, yaw] (deg)")
        self.add_on_set_parameters_callback(self._on_set_params)
        self.diag_pub = {d: self.create_publisher(DiagnosticArray, "/drone%d/aruco_ekf/diag" % d, 10)
                         for d in self.drones}
        for c in spec:
            self.create_subscription(MarkerDetections, "/cam%d/markers" % c["index"], self._on_detections,
                                     DETECTION_QOS)
        if self.get_parameter("use_camera_info").value:
            for c in spec:
                self.create_subscription(CameraInfo, "/cam%d/camera_info" % c["index"],
                                         lambda m, i=c["index"]: self._on_info(m, i), SENSOR_QOS)
        self.create_timer(0.005, self._drain)
        self.create_timer(1.0 / float(self.get_parameter("output_rate").value), self._publish)
        self.create_timer(1.0, self._diagnostics)
        if self.get_parameter("publish_camera_tf").value:
            self.static_tf = StaticTransformBroadcaster(self)
            self._camera_tf(spec)
        self.get_logger().info("drones %s, cameras %s, markers %s mm, latency compensation %s, world offset %s m, attitude offset %s deg" % (
            self.drones, [c["name"] for c in spec], {d: round(1e3 * v, 1) for d, v in self.marker_size.items()},
            self.predict_fwd, self.world_offset.round(4).tolist(), self.att_offset.round(3).tolist()))

    @staticmethod
    def _parse_offset(v):
        try:
            o = np.array([float(x) for x in v], dtype=float)
        except (TypeError, ValueError):
            return None
        return o if o.shape == (3,) and np.all(np.isfinite(o)) else None

    def _on_set_params(self, params):
        new = {}
        for p in params:                              # validate everything first: all or nothing
            if p.name in ("world_offset", "attitude_offset_deg"):
                o = self._parse_offset(p.value)
                if o is None:
                    return SetParametersResult(successful=False, reason="%s must be 3 numbers (%s)" % (
                        p.name, "[x, y, z] m" if p.name == "world_offset" else "[roll, pitch, yaw] deg"))
                new[p.name] = o
        if "world_offset" in new:
            self.world_offset = new["world_offset"]
            self.get_logger().info("world offset now %s m (published position = calibrated - offset)" % self.world_offset.round(4).tolist())
            if hasattr(self, "static_tf"):
                self._camera_tf(self.spec)
        if "attitude_offset_deg" in new:
            self.att_offset = new["attitude_offset_deg"]
            self.get_logger().info("attitude offset now %s deg (published roll / pitch / yaw = estimate - offset)" % self.att_offset.round(3).tolist())
        return SetParametersResult(successful=True)

    def _set_origin(self, d, res):
        """Offsets from drone d's current filtered pose (calibrated frame, no offsets): it then reads 0, 0, 0 and roll / pitch / yaw 0."""
        f = self.filters[d]
        if not f.tracking():
            res.success, res.message = False, "drone%d is not tracked: origin not changed" % d
            self.get_logger().warn(res.message)
            return res
        vmax = float(self.get_parameter("origin_max_speed").value)
        if float(np.linalg.norm(f.x[3:6])) > vmax:       # moving: the published position would jump under a flying controller
            res.success, res.message = False, "drone%d moves at %.2f m/s (> %.2f): origin not changed" % (d, float(np.linalg.norm(f.x[3:6])), vmax)
            self.get_logger().warn(res.message)
            return res
        o = f.output(f.t)
        pos = [float(v) for v in o["p"]]
        att = [float(math.degrees(v)) for v in (o["roll"], o["pitch"], o["yaw"])]
        r = self.set_parameters([Parameter("world_offset", Parameter.Type.DOUBLE_ARRAY, pos),
                                 Parameter("attitude_offset_deg", Parameter.Type.DOUBLE_ARRAY, att)])
        res.success = all(x.successful for x in r)
        res.message = ("origin = drone%d now: world_offset [%.4f, %.4f, %.4f] m, attitude_offset_deg [%.2f, %.2f, %.2f]; "
                       "to keep it next run: WORLD_OFFSET=%.4f,%.4f,%.4f ATT_OFFSET=%.2f,%.2f,%.2f" % ((d, *pos, *att, *pos, *att)))
        if not res.success:
            res.message = "setting the offsets failed: " + "; ".join(x.reason for x in r)
        self.get_logger().info(res.message)
        return res

    def _orientation(self, roll, pitch, yaw):
        """(x, y, z, w) of the published attitude: estimate - attitude_offset_deg."""
        r, p, y = np.radians(self.att_offset)
        return quat_from_R(rot_zyx(float(wrap(roll - r)), float(wrap(pitch - p)), float(wrap(yaw - y))))

    def _on_info(self, msg, index):
        """Keep the camera model's K equal to what the detector undistorts / measures with (camera_info)."""
        K = np.array(msg.k, dtype=float).reshape(3, 3)
        if msg.width == 0 or K[0, 0] <= 0:
            return
        shift = float(self.get_parameter("camera_info_shift_px").value)
        K[0, 2] += shift
        K[1, 2] += shift
        cam = self.cams[self.cam_index[index]]
        if not np.allclose(K, cam.K):
            self.get_logger().info("cam%d: K from camera_info fx %.1f cx %.1f cy %.1f (was fx %.1f)" % (
                index, K[0, 0], K[0, 2], K[1, 2], cam.K[0, 0]))
            cam.K = K

    def _camera_tf(self, spec):
        msgs = []
        for c in spec:
            t = TransformStamped()
            t.header.frame_id, t.child_frame_id = "world", "cam%d_optical" % c["index"]
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = [
                float(v) for v in np.asarray(c["c"], dtype=float) - self.world_offset]
            q = quat_from_R(c["R_wc"])
            (t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w) = q
            msgs.append(t)
        self.static_tf.sendTransform(msgs)

    def _now(self):
        return stamp_to_sec(self.get_clock().now().to_msg())

    # ---- input ---------------------------------------------------------------------
    def _on_detections(self, msg):
        if msg.camera_index not in self.cam_index:
            return
        self.n_msgs += 1
        self.watch.seen(self._now())
        found = {m.id: np.array(m.corners, dtype=float).reshape(4, 2) for m in msg.markers if m.id in self.filters}
        self.buffer.append((stamp_to_sec(msg.header.stamp), time.monotonic(), msg.camera_index, found))
        cam = self.cams[self.cam_index[msg.camera_index]]
        for d, uv in found.items():
            self._publish_raw(d, cam, uv, msg.header.stamp)

    def _publish_raw(self, d, cam, uv, stamp):
        """Unfiltered single-frame pose of drone d (PnP on the four corners), at the exposure stamp."""
        res = pnp_world(dataclasses.replace(self.cfg, marker_size=self.marker_size[d]), cam, uv, full=True)
        if res is None:
            return
        z, R, rpy = res[:3]                           # z = x, y, z, yaw; rpy = roll, pitch, yaw (pnp_world returns None if not finite)
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = "world"
        msg.child_frame_id = "drone%d/base_link" % d
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = [float(x) for x in z[:3] - self.world_offset]
        (msg.pose.pose.orientation.x, msg.pose.pose.orientation.y, msg.pose.pose.orientation.z,
         msg.pose.pose.orientation.w) = self._orientation(float(rpy[0]), float(rpy[1]), float(z[3]))
        cov = [0.0] * 36
        for i in range(3):
            for j in range(3):
                cov[6 * i + j] = float(R[i, j])
        cov[35] = float(R[3, 3])
        cov[21] = cov[28] = 1e-2
        msg.pose.covariance = cov
        self.raw_pub[d].publish(msg)

    def _drain(self):
        """Fuse detections older than reorder_s, in stamp order."""
        if not self.buffer:
            return
        now = time.monotonic()
        ready = sorted((b for b in self.buffer if now - b[1] >= self.reorder), key=lambda b: b[0])
        if not ready:
            return
        self.buffer = [b for b in self.buffer if now - b[1] < self.reorder]
        for stamp, _, cam, found in ready:
            slot = self.cam_index[cam]
            for d, f in self.filters.items():
                if self.watch.jumped(stamp, f.t):          # the clock went backwards (sim reset, camera restart): start over
                    self.n_resets += 1
                    self.get_logger().warn("drone%d: detection stamp %.2f s is %.2f s behind the filter: clock jump, filter reset" % (
                        d, stamp, f.t - stamp))
                    f.reset()
                if f.initialised() and stamp < f.t - 1e-6:
                    self.n_late += 1
                    self.stats[d]["late"] += 1
                    continue
                f.step(stamp, slot, found.get(d))

    # ---- output --------------------------------------------------------------------
    def _publish(self):
        now = self._now()
        for d, f in self.filters.items():
            tr = f.tracking()
            st = self.stats[d]
            if tr != st["was_tracking"]:
                st["was_tracking"] = tr
                self.get_logger().info("drone%d: %s" % (d, "tracking" if tr else "tracking lost (no odom_filtered)"))
            if tr and not self.watch.fresh(now):                 # camera / detector stopped: never re-publish a frozen pose
                if not st.get("starved"):
                    self.get_logger().warn("drone%d: no camera input for %.2f s: not publishing odom_filtered" % (
                        d, now - (self.watch.last_rx if self.watch.last_rx is not None else now)))
                st["starved"] = True
                continue
            st["starved"] = False
            if not tr:
                continue
            target = f.t + min(max(now - f.t, 0.0), self.max_pred) if self.predict_fwd else f.t
            o = f.output(target)
            msg = Odometry()
            sec_to_stamp(msg.header.stamp, target if self.predict_fwd else f.t)      # the time the pose is predicted to (not 'now' when capped)
            msg.header.frame_id = "world"
            msg.child_frame_id = "drone%d/base_link" % d
            p, v = o["p"], o["v"]
            q = self._orientation(o["roll"], o["pitch"], o["yaw"])
            if not (np.all(np.isfinite(p)) and np.all(np.isfinite(v)) and np.all(np.isfinite(q))):
                st["nonfinite"] = st.get("nonfinite", 0) + 1      # never publish NaN to the controllers; the consumer's odom timeout handles a gap
                self.get_logger().warn("drone%d: non-finite estimate, not published (%d so far)" % (d, st["nonfinite"]), throttle_duration_sec=2.0)
                continue
            msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = [float(x) for x in p - self.world_offset]
            (msg.pose.pose.orientation.x, msg.pose.pose.orientation.y, msg.pose.pose.orientation.z,
             msg.pose.pose.orientation.w) = q
            msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z = [float(x) for x in v]
            msg.twist.twist.angular.z = float(o["yaw_rate"])
            cov = [0.0] * 36
            for i in range(3):
                for j in range(3):
                    cov[6 * i + j] = float(o["cov_p"][i, j])
            cov[35] = o["var_yaw"]
            cov[21], cov[28] = float(o["var_rp"][0]), float(o["var_rp"][1])     # roll / pitch: EKF states (estimate_tilt) or smoothed PnP tilt (nominal 3 deg)
            msg.pose.covariance = cov
            self.odom_pub[d].publish(msg)
            st["pub"] += 1

    def _diagnostics(self):
        for d, f in self.filters.items():
            arr = DiagnosticArray()
            arr.header.stamp = self.get_clock().now().to_msg()
            s = DiagnosticStatus()
            s.name = "drone%d aruco_ekf" % d
            s.hardware_id = "drone%d" % d
            tr = f.tracking()
            s.level = DiagnosticStatus.OK if tr else DiagnosticStatus.WARN
            s.message = "tracking" if tr else "not tracking"
            kv = {"tracking": tr, "updates": f.n_upd, "rejected": f.n_rej, "reinits": f.n_reinit,
                  "late_dropped": self.stats[d]["late"], "published": self.stats[d]["pub"],
                  "nonfinite_dropped": self.stats[d].get("nonfinite", 0), "clock_resets": self.n_resets,
                  "input_age_s": "%.2f" % (self._now() - self.watch.last_rx) if self.watch.last_rx is not None else "none"}
            if f.initialised():
                kv["pos_sigma_m"] = "%.4f" % math.sqrt(np.linalg.eigvalsh(f.P[0:3, 0:3]).max())
                kv["nis_last"] = "%.1f" % (f.last_nis or 0.0)
                cb = f.corner_bias_px()
                if cb is not None:
                    kv["corner_bias_px"] = "%.3f +- %.3f" % cb
                for i, deg in enumerate(f.camera_corrections_deg()):
                    kv["cam%d_correction_deg" % (i + 1)] = "%.3f" % deg
                    if deg > 0.5:
                        s.level, s.message = DiagnosticStatus.WARN, "camera %d moved: correction %.2f deg" % (i + 1, deg)
            s.values = [KeyValue(key=str(k), value=str(v)) for k, v in kv.items()]
            arr.status.append(s)
            self.diag_pub[d].publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = EkfNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

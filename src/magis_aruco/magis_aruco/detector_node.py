"""ArUco detector node: one camera's images -> MarkerDetections (corner pixels).

  SIM   Gazebo /camK/image_raw (sensor_msgs/Image) + inject_* to rehearse real conditions
  REAL  camera_node's /camK/image_raw/compressed (MJPEG), undistorted with the calibrated intrinsics

The same code runs in both; only the parameters differ (compressed, cameras_file).

  ros2 run magis_aruco aruco_detector_node --ros-args -p camera_index:=1 -p cameras_file:=... -p compressed:=true
"""
import array
import math
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from magis_aruco_msgs.msg import MarkerCorners, MarkerDetections

from .detection import Detector, DEFAULT_PARAMS, undistort_corners
from .geometry import load_cameras
from .nodes_common import SENSOR_QOS, DETECTION_QOS, gray_from_image, sec_to_stamp, stamp_to_sec


class DetectorNode(Node):
    def __init__(self):
        super().__init__("detector")
        decl = self.declare_parameter
        decl("camera_index", 1)
        decl("cameras_file", "")
        decl("compressed", False)
        decl("image_topic", "")
        decl("ids", [1])
        decl("roi_tracking", True)
        decl("roi_full_every", 10)
        decl("roi_margin_px", 80)
        decl("debug_image_hz", 2.0)
        # debug image: draw each marker's frame (x red, y green, z blue = out of the marker), from PnP with these sizes
        decl("draw_axes", True)
        decl("marker_size", 0.05)               # [m] every marker
        decl("marker_size_ids", [0])            # per-id sizes (parallel lists), e.g. from make aruco MARKER_MM=60,50
        decl("marker_size_values", [0.0])
        decl("readout_s", 0.030)
        decl("exposure_s", 0.005)
        decl("inject_latency_s", 0.0)
        decl("inject_sigma_px", 0.0)
        decl("inject_seed", 1)
        # Rendered / printed markers measure a little smaller than geometry (anti-aliasing, blur): this moves
        # every corner outward along its diagonal so the edge grows by this many px. 0 = off. Measure it
        # with a static marker at a known pose (report 6.9 phase 0 / 5); Gazebo's renderer needs ~0.5.
        decl("corner_grow_px", 0.0)
        # Take K / distortion / size from /camK/camera_info (the yaml is the fallback until the first message).
        # Gazebo's camera_info principal point is (w+1)/2, 1 px off OpenCV's (w-1)/2: the sim launch sets -1.
        decl("use_camera_info", True)
        decl("camera_info_shift_px", 0.0)
        for k, v in DEFAULT_PARAMS.items():
            decl(k, v)

        self.idx = int(self.get_parameter("camera_index").value)
        cams = load_cameras(self.get_parameter("cameras_file").value)["cameras"]
        cam = next((c for c in cams if c["index"] == self.idx), None)
        if cam is None:
            raise RuntimeError("camera_index %d is not in %s" % (self.idx, self.get_parameter("cameras_file").value))
        self.K, self.dist = cam["K"], cam["dist"]
        self.k4 = [float(self.K[0, 0]), float(self.K[1, 1]), float(self.K[0, 2]), float(self.K[1, 2])]
        self.height = cam["height"]
        self.readout = float(self.get_parameter("readout_s").value)
        self.exposure = float(self.get_parameter("exposure_s").value)
        self.inject_latency = float(self.get_parameter("inject_latency_s").value)
        self.inject_sigma = float(self.get_parameter("inject_sigma_px").value)
        self.grow = float(self.get_parameter("corner_grow_px").value)
        self.rng = np.random.RandomState(int(self.get_parameter("inject_seed").value))
        params = {k: self.get_parameter(k).value for k in DEFAULT_PARAMS}
        self.det = Detector(params, ids=list(self.get_parameter("ids").value),
                            roi_tracking=bool(self.get_parameter("roi_tracking").value),
                            full_every=int(self.get_parameter("roi_full_every").value),
                            roi_margin=int(self.get_parameter("roi_margin_px").value))
        self.frame_id = "cam%d_optical" % self.idx
        self.compressed = bool(self.get_parameter("compressed").value)
        topic = self.get_parameter("image_topic").value or (
            "/cam%d/image_raw/compressed" % self.idx if self.compressed else "/cam%d/image_raw" % self.idx)
        self.pub = self.create_publisher(MarkerDetections, "/cam%d/markers" % self.idx, DETECTION_QOS)
        self.dbg_pub = self.create_publisher(CompressedImage, "/cam%d/debug/compressed" % self.idx, 1)
        self.dbg_raw_pub = self.create_publisher(Image, "/cam%d/debug_image" % self.idx, 1)   # raw bgr8 for rqt_image_view
        self.dbg_period = 1.0 / max(1e-3, float(self.get_parameter("debug_image_hz").value))
        self.dbg_t = 0.0
        self.draw_axes = bool(self.get_parameter("draw_axes").value)
        self.size_default = float(self.get_parameter("marker_size").value)
        self.sizes = {int(i): float(v) for i, v in zip(self.get_parameter("marker_size_ids").value,
                                                        self.get_parameter("marker_size_values").value) if v > 0}
        self.delayed = []          # (release wall time, msg) for inject_latency_s
        self.n_in = self.n_det = self.n_frames_with = 0
        self.t_proc = 0.0
        self.t0 = time.monotonic()
        if self.compressed:
            self.create_subscription(CompressedImage, topic, self._on_compressed, SENSOR_QOS)
        else:
            self.create_subscription(Image, topic, self._on_image, SENSOR_QOS)
        self.info_ok = False
        if bool(self.get_parameter("use_camera_info").value):
            self.create_subscription(CameraInfo, "/cam%d/camera_info" % self.idx, self._on_info, SENSOR_QOS)
        if self.inject_latency > 0:
            self.create_timer(0.005, self._release)
        self.create_timer(5.0, self._report)
        self.get_logger().info("cam%d: %s -> /cam%d/markers  K=fx %.1f  ids %s  roi %s%s" % (
            self.idx, topic, self.idx, self.K[0, 0], list(self.get_parameter("ids").value),
            self.det.roi_tracking, "  inject latency %.0f ms, noise %.2f px" % (
                self.inject_latency * 1e3, self.inject_sigma) if (self.inject_latency or self.inject_sigma) else ""))

    def _on_info(self, msg):
        """Intrinsics from the camera_info topic (calibrated for the real cameras, nominal in Gazebo)."""
        K = np.array(msg.k, dtype=float).reshape(3, 3)
        if msg.width == 0 or K[0, 0] <= 0:
            return                                    # uncalibrated / empty message: keep the yaml
        shift = float(self.get_parameter("camera_info_shift_px").value)
        K[0, 2] += shift
        K[1, 2] += shift
        dist = None
        if len(msg.d) >= 5 and any(abs(v) > 1e-12 for v in msg.d):
            dist = np.array(msg.d[:5], dtype=float)
        if self.info_ok and np.allclose(K, self.K) and ((dist is None) == (self.dist is None)):
            return
        if not self.info_ok:
            self.get_logger().info("cam%d: intrinsics from camera_info %dx%d fx %.1f fy %.1f cx %.1f cy %.1f%s "
                                   "(yaml had fx %.1f)" % (self.idx, msg.width, msg.height, K[0, 0], K[1, 1], K[0, 2],
                                                           K[1, 2], " +distortion" if dist is not None else "",
                                                           self.K[0, 0]))
        self.K, self.dist, self.height = K, dist, int(msg.height)
        self.k4 = [float(K[0, 0]), float(K[1, 1]), float(K[0, 2]), float(K[1, 2])]
        self.info_ok = True

    # ---- inputs --------------------------------------------------------------------
    def _on_image(self, msg):
        self._process(gray_from_image(msg), msg.header.stamp)

    def _on_compressed(self, msg):
        gray = cv2.imdecode(np.frombuffer(msg.data, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            self.get_logger().warn("cam%d: undecodable frame" % self.idx, throttle_duration_sec=5.0)
            return
        self._process(gray, msg.header.stamp)

    # ---- detection -----------------------------------------------------------------
    def _process(self, gray, stamp):
        t_start = time.monotonic()
        self.n_in += 1
        found = self.det.detect(gray)
        out = MarkerDetections()
        out.header.frame_id = self.frame_id
        out.camera_index = self.idx
        out.k = self.k4
        out.exposure_s = self.exposure
        rows = []
        for mid, corners in found:
            c = undistort_corners(corners, self.K, self.dist)
            if self.grow:
                d = c - c.mean(axis=0)
                c = c + d / np.linalg.norm(d, axis=1, keepdims=True) * (self.grow / math.sqrt(2.0))
            if self.inject_sigma > 0:
                c = c + self.rng.normal(0.0, self.inject_sigma, c.shape)
            m = MarkerCorners()
            m.id = int(mid)
            m.corners = [float(v) for v in c.ravel()]
            out.markers.append(m)
            rows.append(float(np.mean(c[:, 1])))
        # rolling shutter: the markers were exposed when their rows were read out
        t = stamp_to_sec(stamp)
        if rows:
            t += float(np.clip(np.mean(rows), 0, self.height)) / self.height * self.readout
        sec_to_stamp(out.header.stamp, t)
        self.n_det += len(found)
        self.n_frames_with += bool(found)
        if self.inject_latency > 0:
            self.delayed.append((time.monotonic() + self.inject_latency, out))
        else:
            self.pub.publish(out)
        now = time.monotonic()
        self.t_proc += now - t_start
        if now - self.dbg_t >= self.dbg_period and (self.dbg_pub.get_subscription_count() or self.dbg_raw_pub.get_subscription_count()):
            self.dbg_t = now
            self._debug_image(gray, found, stamp)

    def _release(self):
        now = time.monotonic()
        while self.delayed and self.delayed[0][0] <= now:
            self.pub.publish(self.delayed.pop(0)[1])

    def _debug_image(self, gray, found, stamp):
        h, w = gray.shape[:2]
        scale = 960.0 / w
        img = cv2.cvtColor(cv2.resize(gray, (960, int(h * scale))), cv2.COLOR_GRAY2BGR)
        for mid, c in found:
            pts = (c * scale).astype(np.int32).reshape(-1, 1, 2)
            cv2.polylines(img, [pts], True, (0, 255, 0), 1)
            cv2.putText(img, str(mid), tuple(pts[0, 0]), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
            if self.draw_axes:
                self._draw_axes(img, scale, int(mid), c)
        if self.dbg_raw_pub.get_subscription_count():
            r = Image()
            r.header.stamp, r.header.frame_id = stamp, self.frame_id
            r.height, r.width, r.encoding, r.step = img.shape[0], img.shape[1], "bgr8", img.shape[1] * 3
            buf = array.array("B")                       # array.array: ~1 ms, bytes would cost ~30 ms per debug frame in Foxy's rclpy
            buf.frombytes(img.tobytes())
            r.data = buf
            self.dbg_raw_pub.publish(r)
        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            m = CompressedImage()
            m.header.stamp, m.header.frame_id, m.format, m.data = stamp, self.frame_id, "jpeg", jpg.tobytes()
            self.dbg_pub.publish(m)

    def _draw_axes(self, img, scale, mid, corners):
        """Marker frame (OpenCV marker convention: x right, y toward the top edge, z out of the marker) from PnP on the raw
        corners with the real lens (K + distortion), axes 1.5 marker sides long, and the distance to the camera."""
        size = self.sizes.get(mid, self.size_default)
        h = size / 2.0
        obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)
        dist = self.dist if self.dist is not None else np.zeros(5)
        try:
            ok, rvec, tvec = cv2.solvePnP(obj, np.asarray(corners, np.float64).reshape(4, 1, 2), self.K, dist,
                                          flags=cv2.SOLVEPNP_IPPE_SQUARE)
        except cv2.error:
            return
        if not ok or not np.all(np.isfinite(rvec)) or not np.all(np.isfinite(tvec)):
            return
        L = 1.5 * size
        axes = np.array([[0, 0, 0], [L, 0, 0], [0, L, 0], [0, 0, L]], dtype=np.float64)
        uv, _ = cv2.projectPoints(axes, rvec, tvec, self.K, dist)
        uv = uv.reshape(-1, 2) * scale
        if not np.all(np.isfinite(uv)) or np.abs(uv).max() > 1e5:
            return
        o = tuple(int(round(v)) for v in uv[0])
        for k, col in ((3, (255, 0, 0)), (2, (0, 255, 0)), (1, (0, 0, 255))):     # z, y, x (BGR) - x drawn on top
            cv2.line(img, o, tuple(int(round(v)) for v in uv[k]), col, 2, cv2.LINE_AA)
        cv2.putText(img, "%.2fm" % float(np.linalg.norm(tvec)), (o[0] + 6, o[1] + 14), cv2.FONT_HERSHEY_SIMPLEX,
                    0.4, (0, 255, 255), 1, cv2.LINE_AA)

    def _report(self):
        dt = time.monotonic() - self.t0
        if self.n_in:
            self.get_logger().info("cam%d: %.1f frames/s, marker seen in %d%% of frames, %.1f ms per frame" % (
                self.idx, self.n_in / dt, 100 * self.n_frames_with / self.n_in, 1e3 * self.t_proc / self.n_in))
        else:
            self.get_logger().warn("cam%d: no images yet" % self.idx)
        self.t0 = time.monotonic()
        self.n_in = self.n_det = self.n_frames_with = 0
        self.t_proc = 0.0


def main(args=None):
    rclpy.init(args=args)
    node = DetectorNode()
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

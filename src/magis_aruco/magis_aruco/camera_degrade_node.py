"""Simulation only: turn Gazebo's ideal camera into the real C920x's picture, between the renderer and the (unchanged) detector.

  Gazebo  /camK_gz/image_raw (sharp, noise-free, TRUE lens, exact stamp)
      -> motion blur of every drone's marker from its ground-truth image velocity, lens softness, tone curve (printed black is grey),
         sensor noise, dropped frames, pipeline latency                                  (magis_aruco/camera_realism.py)
      -> /camK/image_raw/compressed (JPEG, like the real camera node: raw 2 MB frames get dropped by Foxy's UDP transport under load)
         +  /camK/camera_info = the BELIEF lens the detector / EKF are told

The truth lens and the belief lens differ exactly as they do in the real room (an uncalibrated or imperfectly calibrated C920x). The
stamps are exact (the real camera's stamp error is a calibration setting, latency_s, not a physical effect), the frames arrive
`latency_s` later than they were exposed. Ground-truth odometry is used ONLY to know how fast the marker moves in the image (the
physical cause of the blur); nothing downstream sees it.

  ros2 run magis_aruco aruco_camera_degrade_node --ros-args -p use_sim_time:=true -p cameras_truth_file:=... -p cameras_belief_file:=...
"""
import array
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from .camera_realism import NoisePool, Realism, degrade, jpeg_encode
from .geometry import CameraModel, load_cameras
from .nodes_common import SENSOR_QOS, gray_from_image, stamp_to_sec


class DegradeNode(Node):
    def __init__(self):
        super().__init__("camera_degrade")
        decl = self.declare_parameter
        decl("camera_index", 1)
        decl("cameras_truth_file", "")
        decl("cameras_belief_file", "")
        decl("in_topic", "")
        decl("drones", [1])
        decl("marker_size", 0.05)            # true black-square side [m] (the plate that Gazebo renders)
        decl("marker_dz", 0.032)
        decl("latency_s", 0.04)
        decl("frame_drop_prob", 0.06)
        decl("seed", 7)
        decl("floor_level", 12)
        for k, v in Realism().__dict__.items():
            decl(k, v)

        g = lambda n: self.get_parameter(n).value
        self.idx = int(g("camera_index"))
        tr = next(c for c in load_cameras(g("cameras_truth_file"))["cameras"] if c["index"] == self.idx)
        be = next(c for c in load_cameras(g("cameras_belief_file"))["cameras"] if c["index"] == self.idx)
        self.truth = CameraModel(tr["K"], tr["R_wc"], tr["c"])
        self.p = Realism(**{k: type(v)(g(k)) for k, v in Realism().__dict__.items()})
        self.size, self.dz = float(g("marker_size")), float(g("marker_dz"))
        self.latency, self.drop = float(g("latency_s")), float(g("frame_drop_prob"))
        self.rng = np.random.RandomState(int(g("seed")))
        self.noise = None
        self.drones = [int(d) for d in g("drones")]
        self.odom = {}
        for d in self.drones:
            self.create_subscription(Odometry, "/drone%d/gz/odom" % d, lambda m, d=d: self.odom.__setitem__(d, m), SENSOR_QOS)
        K = be["K"]
        self.info = CameraInfo()
        self.info.width, self.info.height = int(be["width"]), int(be["height"])
        self.info.distortion_model = "plumb_bob"
        self.info.d = [0.0] * 5
        self.info.k = [float(v) for v in K.ravel()]
        self.info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        self.info.p = [float(K[0, 0]), 0.0, float(K[0, 2]), 0.0, 0.0, float(K[1, 1]), float(K[1, 2]), 0.0, 0.0, 0.0, 1.0, 0.0]
        self.info.header.frame_id = "cam%d_optical" % self.idx
        topic = g("in_topic") or "/cam%d_gz/image_raw" % self.idx
        self.pub = self.create_publisher(CompressedImage, "/cam%d/image_raw/compressed" % self.idx, SENSOR_QOS)
        self.pub_info = self.create_publisher(CameraInfo, "/cam%d/camera_info" % self.idx, SENSOR_QOS)
        self.queue = []                       # (release time [node clock s], image)
        self.n_in = self.n_drop = self.n_out = 0
        self.t_proc = 0.0
        self.max_blur = 0.0
        self.kb = 0.0
        self.create_subscription(Image, topic, self._on_image, SENSOR_QOS)
        self.create_timer(0.004, self._release)
        self.create_timer(5.0, self._report)
        self.get_logger().info("cam%d: %s -> /cam%d/image_raw; truth fx %.1f cx %.1f cy %.1f, belief fx %.1f cx %.1f cy %.1f; latency %.0f ms, "
                               "drop %.0f %%; softness %.2f px, noise %.1f, blur x%.1f" % (
                                   self.idx, topic, self.idx, self.truth.K[0, 0], self.truth.K[0, 2], self.truth.K[1, 2], K[0, 0], K[0, 2], K[1, 2],
                                   1e3 * self.latency, 100 * self.drop, self.p.psf_sigma_px, self.p.noise_std, self.p.blur_scale))

    def _now(self):
        return stamp_to_sec(self.get_clock().now().to_msg())

    def _markers(self):
        """[(centre px, side px, velocity px/s)] of every drone from ground truth: this is the only use of the truth."""
        out = []
        now = self._now()
        for m in self.odom.values():
            if now - stamp_to_sec(m.header.stamp) > 0.3:
                continue
            q = m.pose.pose.position
            v = m.twist.twist.linear
            p = np.array([q.x, q.y, q.z + self.dz])
            vel = np.array([v.x, v.y, v.z])
            uv, z = self.truth.project(np.vstack([p, p + vel * 1e-3]))
            if z[0] < 0.2:
                continue
            out.append((uv[0], float(self.truth.K[0, 0] * self.size / z[0]), (uv[1] - uv[0]) * 1e3))
        return out

    def _on_image(self, msg):
        self.n_in += 1
        if self.rng.rand() < self.drop:
            self.n_drop += 1
            return
        t0 = time.monotonic()
        gray = gray_from_image(msg)
        if self.noise is None:
            self.noise = NoisePool(gray.shape, self.p.noise_std)
        mk = self._markers()
        img = degrade(gray, mk, self.p, self.noise)
        for c, s, v in mk:
            self.max_blur = max(self.max_blur, float(np.hypot(*v)) * self.p.exposure_s)
        out = CompressedImage()
        out.header = msg.header
        out.format = "jpeg"
        buf = array.array("B")                       # assigning bytes to a message field is slow in Foxy's rclpy (120 ms per 2 MB), an array.array is not
        buf.frombytes(jpeg_encode(img, self.p.jpeg_quality).tobytes())
        out.data = buf
        self.kb = len(out.data) / 1024.0
        self.t_proc += time.monotonic() - t0
        self.queue.append((self._now() + self.latency, out))

    def _release(self):
        now = self._now()
        while self.queue and self.queue[0][0] <= now:
            out = self.queue.pop(0)[1]
            self.info.header.stamp = out.header.stamp
            self.pub.publish(out)
            self.pub_info.publish(self.info)
            self.n_out += 1

    def _report(self):
        if self.n_in:
            self.get_logger().info("cam%d: %d frames in, %d dropped, %d out, %.1f ms per frame, %.0f KB per frame, max marker blur %.1f px (at 5 ms)" % (
                self.idx, self.n_in, self.n_drop, self.n_out, 1e3 * self.t_proc / max(self.n_in - self.n_drop, 1), self.kb, self.max_blur))
        self.n_in = self.n_drop = self.n_out = 0
        self.t_proc = self.max_blur = 0.0


def main(args=None):
    rclpy.init(args=args)
    node = DegradeNode()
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

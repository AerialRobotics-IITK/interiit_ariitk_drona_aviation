"""Camera driver, mode JETSON_HTTP (the earlier test server): a camera on a Jetson that streams MJPEG over HTTP on the USB cable
(default http://192.168.55.1:8080/stream). The real pole camera sends UDP frames instead: that is mode `jetson`
(jetson_camera_driver_node.py). This node is the RECEIVER of the HTTP stream: it reads that stream and publishes exactly the topics of the
other modes, so the detector and everything after it cannot tell the cameras apart.

Publishes (the names come from the parameter topic_prefix, default /real/camera)
  <prefix>/image_raw/compressed   sensor_msgs/CompressedImage  the Jetson's JPEG frames, bytes untouched
  <prefix>/camera_info            sensor_msgs/CameraInfo       from the calibration (intrinsics_file) or nominal
  <prefix>/image_raw              sensor_msgs/Image            only with publish_raw:=true (decoded, calibration)
Every frame is stamped  arrival time - latency_s + exposure_s / 2  (the Jetson sends no timestamp: measure latency_s).

It keeps running when the stream is lost (Jetson off, cable out) and reconnects by itself every retry_s: the topics just stop
until the Jetson is back. Only ONE program should read the Jetson stream at a time.

Normally started by  make camera MODE=jetson_http  (or mode: jetson_http in config/camera_driver.yaml); by hand:
  ros2 run camera_driver jetson_http_camera_driver_node --ros-args -p host:=192.168.55.1 -p port:=8080 -p path:=/stream
"""
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from .common import SENSOR_QOS, make_camera_info, sec_to_stamp
from .mjpeg_client import MjpegClient, jpeg_size


def frame_stamp(t_arrival, latency_s, exposure_s):
    """Estimated mid-exposure time of a frame that completed at t_arrival (s): the same rule as the usb driver."""
    return t_arrival - latency_s + exposure_s / 2.0


class JetsonHttpCameraDriverNode(Node):
    def __init__(self):
        super().__init__("camera_driver")
        decl = self.declare_parameter
        decl("host", "192.168.55.1")
        decl("port", 8080)
        decl("path", "/stream")
        decl("timeout_s", 3.0)
        decl("retry_s", 1.0)
        decl("topic_prefix", "/real/camera")
        decl("camera_index", 1)
        decl("width", 1920)
        decl("height", 1080)
        decl("fps", 25)
        decl("intrinsics_file", "")
        decl("hfov_deg", 70.4)
        decl("latency_s", 0.150)
        decl("exposure_s", 0.003)
        decl("publish_raw", False)
        decl("jpeg_quality", 90)       # not used: the Jetson's JPEG is forwarded untouched
        decl("strict", True)           # refuse to run when the stream size does not match width / height / the calibration
        g = lambda n: self.get_parameter(n).value
        self.idx = int(g("camera_index"))
        self.W, self.H = int(g("width")), int(g("height"))
        self.latency, self.exposure = float(g("latency_s")), float(g("exposure_s"))
        self.publish_raw = bool(g("publish_raw"))
        self.strict = bool(g("strict"))
        self.intrinsics, self.hfov = g("intrinsics_file"), float(g("hfov_deg"))

        self.info = None                 # built from the first frame (its real size)
        self._fatal = None
        self.n = 0
        self.t0 = time.monotonic()
        prefix = str(g("topic_prefix")).rstrip("/")
        self.pub_c = self.create_publisher(CompressedImage, prefix + "/image_raw/compressed", SENSOR_QOS)
        self.pub_i = self.create_publisher(CameraInfo, prefix + "/camera_info", 1)
        self.pub_r = self.create_publisher(Image, prefix + "/image_raw", SENSOR_QOS) if self.publish_raw else None
        self.get_logger().info("publishing %s/{image_raw/compressed,camera_info}; receiving the Jetson stream" % prefix)

        self.client = MjpegClient(g("host"), g("port"), g("path"), self._on_frame, float(g("timeout_s")), float(g("retry_s")),
                                  on_state=lambda text: self.get_logger().warn(text) if "lost" in text else self.get_logger().info(text))
        self.get_logger().info("Jetson stream: %s (waiting for it; it is reconnected automatically)" % self.client.url)
        self.client.start()
        self.create_timer(5.0, self._report)
        self.create_timer(0.2, self._check_fatal)

    # ---- called from the client's thread, once per frame
    def _on_frame(self, jpg):
        t_arrival = self.get_clock().now().nanoseconds * 1e-9
        if self.info is None and not self._first_frame(jpg):
            return
        c = CompressedImage()
        sec_to_stamp(c.header.stamp, frame_stamp(t_arrival, self.latency, self.exposure))
        c.header.frame_id = self.info.header.frame_id
        c.format = "jpeg"
        c.data = jpg
        self.pub_c.publish(c)
        self.info.header.stamp = c.header.stamp
        self.pub_i.publish(self.info)
        if self.pub_r is not None:
            img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
            if img is not None:
                m = Image()
                m.header = c.header
                m.height, m.width, m.encoding, m.step = img.shape[0], img.shape[1], "bgr8", img.shape[1] * 3
                m.data = img.tobytes()
                self.pub_r.publish(m)
        self.n += 1

    def _first_frame(self, jpg):
        if self._fatal:
            return False                                           # already refused: the main thread is stopping the node
        size = jpeg_size(jpg)
        if size is None:
            return False                                           # not a JPEG we understand: wait for the next frame
        w, h = size
        self.get_logger().info("first frame: %dx%d" % (w, h))
        if (w, h) != (self.W, self.H):
            msg = "the Jetson sends %dx%d but width/height are %dx%d in the config" % (w, h, self.W, self.H)
            if self.strict:
                self._fatal = msg + " (fix width / height, or strict: false)"
                self.get_logger().error(self._fatal)
                return False
            self.get_logger().warn(msg)
        info = make_camera_info(self.idx, w, h, self.intrinsics, self.hfov, self.get_logger())
        if info is None:                                           # the calibration file is for another size
            if self.strict:
                self._fatal = "%s is not a %dx%d calibration (calibrate again at this size, or strict: false)" % (self.intrinsics, w, h)
                self.get_logger().error(self._fatal)
                return False
            info = make_camera_info(self.idx, w, h, "", self.hfov, self.get_logger())
        self.info = info
        return True

    # ---- main thread
    def _check_fatal(self):
        if self._fatal:
            raise RuntimeError(self._fatal)

    def _report(self):
        dt = time.monotonic() - self.t0
        if self.n:
            self.get_logger().info("cam%d: %.1f fps%s" % (self.idx, self.n / dt, (", %d reconnect(s)" % self.client.reconnects) if self.client.reconnects else ""))
        elif not self.client.connected:
            self.get_logger().warn("no stream: is the Jetson on and the cable connected? (%s)" % self.client.url)
        else:
            self.get_logger().warn("connected, but no frame in the last %.0f s" % dt)
        self.n, self.t0 = 0, time.monotonic()

    def destroy_node(self):
        self.client.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = JetsonHttpCameraDriverNode()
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

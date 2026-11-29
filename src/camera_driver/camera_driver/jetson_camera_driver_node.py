"""Camera driver, mode JETSON: the pole camera (Jetson Orin Nano + Arducam AR2034) sends greyscale 1080p JPEG frames as UDP packets
over Ethernet (Jetson 192.168.10.2 -> this PC 192.168.10.1, port 5600), by itself from power-on (pole-camera.service on the Jetson).
This node is the RECEIVER: it reassembles the frames (udp_frames.py) and publishes exactly the topics of the other modes, so the
detector and everything after it cannot tell the cameras apart.

Publishes (the names come from the parameter topic_prefix, default /real/camera)
  <prefix>/image_raw/compressed   sensor_msgs/CompressedImage  the Jetson's JPEG frames, bytes untouched
  <prefix>/camera_info            sensor_msgs/CameraInfo       from the calibration (intrinsics_file) or nominal
  <prefix>/image_raw              sensor_msgs/Image            only with publish_raw:=true (decoded, calibration)
Every frame is stamped  arrival time - latency_s + exposure_s / 2   (stamp: arrival, the default), or with the Jetson's own capture
time from the packet (stamp: sender: only right when the two clocks are synchronised). The log line every 5 s shows the measured
arrival - sender offset, the number to compare with latency_s.

UDP has no connection: the node simply waits for the packets (Jetson off, cable out) and the topics resume when they come back.
Only ONE program can receive the stream (the port is bound): not together with pole_viewer.py, cam_check or another make camera.

Normally started by  make camera  (mode: jetson in config/camera_driver.yaml); by hand:
  ros2 run camera_driver jetson_camera_driver_node --ros-args -p host:=192.168.10.2 -p port:=5600
"""
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from .common import SENSOR_QOS, make_camera_info, sec_to_stamp
from .udp_frames import UdpFrameReceiver


def frame_stamp(t_arrival, latency_s, exposure_s, t_sender=None, source="arrival"):
    """Estimated mid-exposure time (s) of a frame that completed at t_arrival (the usb driver's rule), or the sender's time."""
    if source == "sender" and t_sender:
        return t_sender + exposure_s / 2.0
    return t_arrival - latency_s + exposure_s / 2.0


class JetsonCameraDriverNode(Node):
    def __init__(self):
        super().__init__("camera_driver")
        decl = self.declare_parameter
        decl("host", "192.168.10.2")
        decl("bind", "0.0.0.0")
        decl("port", 5600)
        decl("rcvbuf_mb", 16.0)
        decl("timeout_s", 3.0)
        decl("stamp", "arrival")
        decl("topic_prefix", "/real/camera")
        decl("camera_index", 1)
        decl("width", 1920)
        decl("height", 1080)
        decl("fps", 30)
        decl("intrinsics_file", "")
        decl("hfov_deg", 70.4)
        decl("latency_s", 0.060)
        decl("exposure_s", 0.003)
        decl("publish_raw", False)
        decl("jpeg_quality", 90)       # not used: the Jetson's JPEG is forwarded untouched
        decl("strict", True)           # refuse to run when the stream size does not match width / height / the calibration
        g = lambda n: self.get_parameter(n).value
        self.idx = int(g("camera_index"))
        self.W, self.H = int(g("width")), int(g("height"))
        self.latency, self.exposure = float(g("latency_s")), float(g("exposure_s"))
        self.stamp_source = str(g("stamp"))
        if self.stamp_source not in ("arrival", "sender"):
            raise ValueError("stamp must be arrival or sender (got '%s')" % self.stamp_source)
        self.timeout = float(g("timeout_s"))
        self.publish_raw = bool(g("publish_raw"))
        self.strict = bool(g("strict"))
        self.intrinsics, self.hfov = g("intrinsics_file"), float(g("hfov_deg"))
        self.host, self.port = g("host"), int(g("port"))

        self.info = None                 # built from the first frame (its real size)
        self._fatal = None
        self._reset_stats()
        self.t_start = time.monotonic()
        prefix = str(g("topic_prefix")).rstrip("/")
        self.pub_c = self.create_publisher(CompressedImage, prefix + "/image_raw/compressed", SENSOR_QOS)
        self.pub_i = self.create_publisher(CameraInfo, prefix + "/camera_info", 1)
        # RELIABLE: the ROS camera_calibration GUI subscribes reliable, a best-effort publisher would never reach it
        self.pub_r = (self.create_publisher(Image, prefix + "/image_raw", QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
                      if self.publish_raw else None)
        self._raw_slot, self._raw_event = None, threading.Event()
        if self.pub_r is not None:
            threading.Thread(target=self._raw_worker, daemon=True).start()
        self.get_logger().info("publishing %s/{image_raw/compressed,camera_info}" % prefix)

        self.rx = UdpFrameReceiver(g("bind"), self.port, self._on_frame, host=self.host, rcvbuf_mb=float(g("rcvbuf_mb")),
                                   on_state=lambda text: self.get_logger().warn(text))
        self.rx.open()                   # raises a readable OSError when the port is taken
        self.get_logger().info("receiving the Jetson camera on UDP %s:%d (packets from %s, stamp: %s, latency_s %.3f, receive buffer %.0f MB)" % (
            g("bind"), self.port, self.host or "any", self.stamp_source, self.latency, self.rx.rcvbuf / 1048576.0))
        self.rx.start()
        self.create_timer(5.0, self._report)
        self.create_timer(0.2, self._check_fatal)

    def _reset_stats(self):
        self.n, self.bytes, self.offset_sum, self.t0 = 0, 0, 0.0, time.monotonic()
        self.lost0 = getattr(self, "rx", None) and self.rx.assembler.frames_lost or 0
        self.ok0 = getattr(self, "rx", None) and self.rx.assembler.frames_ok or 0

    # ---- called from the receiver thread, once per complete frame
    def _on_frame(self, fr):
        now = time.time()
        t_arrival = self.get_clock().now().nanoseconds * 1e-9
        if self.info is None and not self._first_frame(fr):
            return
        c = CompressedImage()
        sec_to_stamp(c.header.stamp, frame_stamp(t_arrival, self.latency, self.exposure, fr.stamp, self.stamp_source))
        c.header.frame_id = self.info.header.frame_id
        c.format = "jpeg"
        c.data = fr.jpeg
        self.pub_c.publish(c)
        self.info.header.stamp = c.header.stamp
        self.pub_i.publish(self.info)
        if self.pub_r is not None:
            self._raw_slot = (fr.jpeg, c.header)          # newest frame only: decoding must never slow the UDP receiver
            self._raw_event.set()
        self.n += 1
        self.bytes += len(fr.jpeg)
        self.offset_sum += now - fr.stamp

    def _raw_worker(self):
        while rclpy.ok():
            self._raw_event.wait(1.0)
            self._raw_event.clear()
            time.sleep(0.2)                                # at most 5 raw pictures/s: the calibration needs no more, the receiver needs the CPU
            slot, self._raw_slot = self._raw_slot, None
            if slot is None:
                continue
            jpeg, header = slot
            img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_GRAYSCALE)   # the camera is greyscale: 2 MB instead of 6 MB
            if img is not None:
                m = Image()
                m.header = header
                m.height, m.width, m.encoding, m.step = img.shape[0], img.shape[1], "mono8", img.shape[1]
                m.data = img.tobytes()
                self.pub_r.publish(m)

    def _first_frame(self, fr):
        if self._fatal:
            return False                                           # already refused: the main thread is stopping the node
        w, h = fr.width, fr.height
        self.get_logger().info("first frame: %dx%d, frame %d" % (w, h, fr.frame))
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
        a = self.rx.assembler
        if self.n:
            lost = a.frames_lost - self.lost0
            seen = (a.frames_ok - self.ok0) + lost
            self.get_logger().info("cam%d: %.1f fps, %.0f kB/frame, frames lost %.1f %%, arrival - sender %.0f ms%s" % (
                self.idx, self.n / dt, self.bytes / self.n / 1000.0, 100.0 * lost / max(1, seen), 1000.0 * self.offset_sum / self.n,
                "" if self.rx.foreign == 0 else ", %d packets from another source ignored" % self.rx.foreign))
        elif self.rx.packets == 0:
            self.get_logger().warn("no packets from the Jetson (%s -> UDP %d): is it powered (it needs ~40 s to boot) and the cable connected? "
                                   "ping %s; this PC must have 192.168.10.1 on the Ethernet port (ip -br addr); with ufw: sudo ufw allow %d/udp%s" % (
                                       self.host or "?", self.port, self.host or "192.168.10.2", self.port,
                                       "" if self.rx.foreign == 0 else "; %d packets from ANOTHER address were ignored (host: %s)" % (self.rx.foreign, self.host)))
        else:
            self.get_logger().warn("packets arrive but no complete frame in the last %.0f s (%d packets, %d bad): "
                                   "receive buffer too small (rmem_max) or the link drops packets" % (dt, self.rx.packets, a.packets_bad))
        self._reset_stats()

    def destroy_node(self):
        self.rx.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    try:
        node = JetsonCameraDriverNode()
    except OSError as e:                 # e.g. the UDP port is already in use: a readable message, no traceback
        print("camera_driver (jetson): %s" % e)
        rclpy.shutdown()
        raise SystemExit(1)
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

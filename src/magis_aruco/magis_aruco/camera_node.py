"""REAL camera: V4L2 capture (MJPEG 1080p30) with the UVC controls of the report (section 6.5).

Publishes
  /camK/image_raw/compressed   sensor_msgs/CompressedImage  the camera's own JPEG frames (cheap on DDS)
  /camK/camera_info            sensor_msgs/CameraInfo       from the calibration (intrinsics_file) or nominal
  /camK/image_raw              sensor_msgs/Image            only with publish_raw:=true (calibration)
and stamps every frame with its (estimated) mid-exposure time:  grab time - latency_s + exposure_s / 2.
Detection is a separate process (aruco_detector_node), so cameras can run without it.

  ros2 run magis_aruco aruco_camera_node --ros-args -p device:=/dev/cam1 -p camera_index:=1
"""
import array
import os
import shutil
import subprocess
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from .geometry import fx_from_hfov, read_calibration_yaml
from .nodes_common import SENSOR_QOS, sec_to_stamp

# (control, value) per logical setting; the first name the driver knows is used
# (newer kernels / older kernels). Values for the C920x, see the report.
UVC_NAMES = {
    "focus_automatic_continuous": ["focus_automatic_continuous", "focus_auto"],
    "focus_absolute": ["focus_absolute"],
    "auto_exposure": ["auto_exposure", "exposure_auto"],
    "exposure_time_absolute": ["exposure_time_absolute", "exposure_absolute"],
    "exposure_dynamic_framerate": ["exposure_dynamic_framerate", "exposure_auto_priority"],
    "gain": ["gain"],
    "white_balance_automatic": ["white_balance_automatic", "white_balance_temperature_auto"],
    "power_line_frequency": ["power_line_frequency"],
    "sharpness": ["sharpness"],
}


def v4l2(device, *args):
    return subprocess.run(["v4l2-ctl", "-d", device] + list(args), stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                          universal_newlines=True, timeout=5)


def apply_uvc(device, controls, log):
    """Set each control, read it back; returns the list of controls that did not stick."""
    if not shutil.which("v4l2-ctl"):
        log.warn("v4l2-ctl not installed (apt install v4l-utils): UVC controls NOT applied")
        return list(controls)
    bad = []
    # exposure mode must be set before the exposure time
    order = sorted(controls, key=lambda k: {"focus_automatic_continuous": 0, "auto_exposure": 0}.get(k, 1))
    for key in order:
        want = int(controls[key])
        done = False
        for name in UVC_NAMES.get(key, [key]):
            r = v4l2(device, "-c", "%s=%d" % (name, want))
            if r.returncode != 0:
                continue
            got = v4l2(device, "-C", name).stdout.strip().split(":")[-1].strip()
            if got == str(want):
                log.info("%s: %s=%d" % (device, name, want))
                done = True
                break
            log.warn("%s: %s set to %d but reads back %s" % (device, name, want, got))
        if not done:
            bad.append(key)
    return bad


class CameraNode(Node):
    def __init__(self):
        super().__init__("camera")
        decl = self.declare_parameter
        decl("device", "/dev/cam1")
        decl("camera_index", 1)
        decl("width", 1920)
        decl("height", 1080)
        decl("fps", 30)
        decl("fourcc", "MJPG")
        decl("intrinsics_file", "")
        decl("hfov_deg", 70.4)
        decl("latency_s", 0.100)
        decl("exposure_s", 0.005)
        decl("publish_raw", False)
        # Max publish rate (0 = every frame). Capture always runs at full speed (frames not due are only
        # grabbed, which drains the V4L2 queue); publishing a 2.7 MB raw 720p frame 30x/s from Python is
        # slower than the camera, so frames queue up and play back stale / repeating. publish_raw defaults to 10.
        decl("publish_fps", 0.0)
        decl("jpeg_quality", 90)
        decl("strict", True)             # refuse to start on a wrong mode / UVC control that did not stick
        decl("uvc_controls", [""])       # "name=value" overrides, e.g. "gain=120"; empty list entry ignored
        decl("focus_absolute", 0)
        decl("exposure_time_absolute", 50)   # 100 us units: 50 = 5 ms
        decl("gain", 100)
        decl("power_line_frequency", 1)
        decl("sharpness", 128)
        decl("apply_uvc", True)

        g = lambda n: self.get_parameter(n).value
        self.idx = int(g("camera_index"))
        self.device = g("device")
        self.latency = float(g("latency_s"))
        self.exposure = float(g("exposure_s"))
        self.publish_raw = bool(g("publish_raw"))
        self.quality = int(g("jpeg_quality"))
        pf = float(g("publish_fps"))
        if pf <= 0 and self.publish_raw:
            pf = 10.0
        self.min_period = 1.0 / pf if pf > 0 else 0.0
        self.last_pub = 0.0
        strict = bool(g("strict"))
        W, H, FPS = int(g("width")), int(g("height")), int(g("fps"))

        if bool(g("apply_uvc")):
            controls = {"focus_automatic_continuous": 0, "focus_absolute": g("focus_absolute"), "auto_exposure": 1,
                        "exposure_time_absolute": g("exposure_time_absolute"), "exposure_dynamic_framerate": 0,
                        "gain": g("gain"), "white_balance_automatic": 0,
                        "power_line_frequency": g("power_line_frequency"), "sharpness": g("sharpness")}
            for item in g("uvc_controls"):
                if "=" in item:
                    k, v = item.split("=", 1)
                    controls[k.strip()] = int(v)
            bad = apply_uvc(self.device, controls, self.get_logger())
            if bad:
                msg = "%s: UVC controls not accepted: %s" % (self.device, ", ".join(bad))
                if strict:
                    raise RuntimeError(msg + " (set -p strict:=false to run with the camera's own settings)")
                self.get_logger().warn(msg)

        # open the device (a /dev/videoN path or an index)
        src = self.device if not self.device.isdigit() else int(self.device)
        self.cap = cv2.VideoCapture(src, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError("cannot open %s" % self.device)
        fourcc = str(g("fourcc"))
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, W)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H)
        self.cap.set(cv2.CAP_PROP_FPS, FPS)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        aw, ah = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        afps = self.cap.get(cv2.CAP_PROP_FPS)
        code = int(self.cap.get(cv2.CAP_PROP_FOURCC))
        afourcc = "".join(chr((code >> 8 * i) & 0xFF) for i in range(4))
        self.get_logger().info("%s: %dx%d @ %.0f fps, %s" % (self.device, aw, ah, afps, afourcc))
        if (aw, ah) != (W, H) or afourcc != fourcc or afps < FPS - 1:
            msg = "%s gave %dx%d %s @ %.0f fps instead of %dx%d %s @ %d" % (
                self.device, aw, ah, afourcc, afps, W, H, fourcc, FPS)
            if strict:
                raise RuntimeError(msg + " (YUYV 1080p is about 5 fps: refusing to start; strict:=false overrides)")
            self.get_logger().warn(msg)
        self.W, self.H = aw, ah
        # hand over the camera's JPEG bytes untouched when the driver allows it
        self.raw_jpeg = fourcc == "MJPG" and not self.publish_raw
        if self.raw_jpeg:
            self.cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)

        self.info = self._camera_info(g("intrinsics_file"), float(g("hfov_deg")))
        self.pub_c = self.create_publisher(CompressedImage, "/cam%d/image_raw/compressed" % self.idx, SENSOR_QOS)
        self.pub_i = self.create_publisher(CameraInfo, "/cam%d/camera_info" % self.idx, 1)
        self.pub_r = self.create_publisher(Image, "/cam%d/image_raw" % self.idx, SENSOR_QOS) if self.publish_raw else None
        self.n = 0
        self.t0 = time.monotonic()
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()
        self.create_timer(5.0, self._report)

    def _camera_info(self, path, hfov):
        info = CameraInfo()
        info.header.frame_id = "cam%d_optical" % self.idx
        info.width, info.height = self.W, self.H
        if path and os.path.isfile(os.path.expanduser(path)):
            c = read_calibration_yaml(os.path.expanduser(path))
            if (c["width"], c["height"]) != (self.W, self.H):
                raise RuntimeError("%s is a %dx%d calibration, the camera runs %dx%d" % (
                    path, c["width"], c["height"], self.W, self.H))
            fx, fy, cx, cy = c["fx"], c["fy"], c["cx"], c["cy"]
            info.d = [float(v) for v in c.get("distortion", [])]
            info.distortion_model = "plumb_bob"
            self.get_logger().info("intrinsics: %s (fx %.1f)" % (path, fx))
        else:
            fx = fy = fx_from_hfov(self.W, hfov)
            cx, cy = self.W / 2.0, self.H / 2.0
            self.get_logger().warn("no intrinsics_file: nominal fx %.1f (HFOV %.1f deg), calibrate: make aruco_calib" % (
                fx, hfov))
        info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        return info

    def _loop(self):
        while self.running and rclpy.ok():
            if not self.cap.grab():
                time.sleep(0.01)
                continue
            t_grab = self.get_clock().now().nanoseconds * 1e-9
            if self.min_period and t_grab - self.last_pub < self.min_period:
                continue                      # not due: the grab above already drained the driver queue
            self.last_pub = t_grab
            ok, frame = self.cap.retrieve()
            if not ok:
                continue
            stamp_t = t_grab - self.latency + self.exposure / 2.0
            c = CompressedImage()
            sec_to_stamp(c.header.stamp, stamp_t)
            c.header.frame_id = self.info.header.frame_id
            c.format = "jpeg"
            if frame.ndim == 2 and frame.shape[0] == 1:               # raw MJPEG buffer
                c.data = frame.tobytes()
            elif self.pub_r is None or self.pub_c.get_subscription_count() > 0:
                ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
                c.data = jpg.tobytes()
            if c.data:
                self.pub_c.publish(c)
            self.info.header.stamp = c.header.stamp
            self.pub_i.publish(self.info)
            if self.pub_r is not None:
                img = cv2.imdecode(np.frombuffer(frame.tobytes(), np.uint8), cv2.IMREAD_COLOR) if frame.ndim == 2 else frame
                m = Image()
                m.header = c.header
                m.height, m.width, m.encoding, m.step = img.shape[0], img.shape[1], "bgr8", img.shape[1] * 3
                buf = array.array("B")                       # bytes -> Image.data costs ~120 ms per 2 MB in Foxy's rclpy, an array.array ~1 ms
                buf.frombytes(img.tobytes())
                m.data = buf
                self.pub_r.publish(m)
            self.n += 1

    def _report(self):
        dt = time.monotonic() - self.t0
        self.get_logger().info("cam%d: %.1f fps" % (self.idx, self.n / dt))
        self.n, self.t0 = 0, time.monotonic()

    def destroy_node(self):
        self.running = False
        self.thread.join(timeout=1.0)
        self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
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

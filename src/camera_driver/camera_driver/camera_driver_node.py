"""Camera driver, mode USB: a USB camera read directly from its device (V4L2), MJPEG 1080p30, with the UVC controls set.

Publishes (the names come from the parameter topic_prefix, default /real/camera)
  <prefix>/image_raw/compressed   sensor_msgs/CompressedImage  the camera's own JPEG frames (cheap on DDS)
  <prefix>/camera_info            sensor_msgs/CameraInfo       from the calibration (intrinsics_file) or nominal
  <prefix>/image_raw              sensor_msgs/Image            only with publish_raw:=true (calibration)
and stamps every frame with its (estimated) mid-exposure time:  grab time - latency_s + exposure_s / 2.
Marker detection is a separate node (aruco_detection aruco_detector_node), so the camera runs without it.

Normally started by  make camera  (MODE=usb, every setting in config/camera_driver.yaml); by hand:
  ros2 run camera_driver camera_driver_node --ros-args -p device:=/dev/cam1 -p camera_index:=1
"""
import shutil
import subprocess
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from .common import SENSOR_QOS, make_camera_info, sec_to_stamp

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
            got = v4l2(device, "-C", name).stdout.strip().split(":")[-1].strip().split(" ")[0]   # menus: "1 (Manual Mode)"
            if got == str(want):
                log.info("%s: %s=%d" % (device, name, want))
                done = True
                break
            log.warn("%s: %s set to %d but reads back %s" % (device, name, want, got))
        if not done:
            bad.append(key)
    return bad


class CameraDriverNode(Node):
    def __init__(self):
        super().__init__("camera_driver")
        decl = self.declare_parameter
        decl("device", "/dev/cam1")
        decl("topic_prefix", "/real/camera")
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
        strict = bool(g("strict"))
        W, H, FPS = int(g("width")), int(g("height")), int(g("fps"))

        self.uvc = None                  # the controls, applied again once the stream runs (see _loop)
        if bool(g("apply_uvc")):
            controls = {"focus_automatic_continuous": 0, "focus_absolute": g("focus_absolute"), "auto_exposure": 1,
                        "exposure_time_absolute": g("exposure_time_absolute"), "exposure_dynamic_framerate": 0,
                        "gain": g("gain"), "white_balance_automatic": 0,
                        "power_line_frequency": g("power_line_frequency"), "sharpness": g("sharpness")}
            for item in g("uvc_controls"):
                if "=" in item:
                    k, v = item.split("=", 1)
                    controls[k.strip()] = int(v)
            self.uvc = controls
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
        prefix = str(g("topic_prefix")).rstrip("/")
        self.pub_c = self.create_publisher(CompressedImage, prefix + "/image_raw/compressed", SENSOR_QOS)
        self.pub_i = self.create_publisher(CameraInfo, prefix + "/camera_info", 1)
        self.pub_r = self.create_publisher(Image, prefix + "/image_raw", SENSOR_QOS) if self.publish_raw else None
        self.get_logger().info("publishing %s/{image_raw/compressed,camera_info}" % prefix)
        self.n = 0
        self.t0 = time.monotonic()
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()
        self.create_timer(5.0, self._report)

    def _camera_info(self, path, hfov):
        info = make_camera_info(self.idx, self.W, self.H, path, hfov, self.get_logger())
        if info is None:
            raise RuntimeError("%s is not a %dx%d calibration (the camera runs %dx%d)" % (path, self.W, self.H, self.W, self.H))
        return info

    def _loop(self):
        frames = 0
        while self.running and rclpy.ok():
            if not self.cap.grab():
                time.sleep(0.01)
                continue
            frames += 1
            if frames == 10 and self.uvc is not None:
                # a C920 sets its own exposure time (e.g. 312 = 31 ms, one frame time) when the stream starts, overwriting
                # the value applied before opening: apply the controls again now that it streams
                bad = apply_uvc(self.device, self.uvc, self.get_logger())
                self.get_logger().info("%s: UVC controls applied again after the stream started%s" % (
                    self.device, ": NOT accepted: " + ", ".join(bad) if bad else ""))
            t_grab = self.get_clock().now().nanoseconds * 1e-9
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
            else:
                ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
                c.data = jpg.tobytes()
            self.pub_c.publish(c)
            self.info.header.stamp = c.header.stamp
            self.pub_i.publish(self.info)
            if self.pub_r is not None:
                img = cv2.imdecode(np.frombuffer(c.data, np.uint8), cv2.IMREAD_COLOR) if frame.ndim == 2 else frame
                m = Image()
                m.header = c.header
                m.height, m.width, m.encoding, m.step = img.shape[0], img.shape[1], "bgr8", img.shape[1] * 3
                m.data = img.tobytes()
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
    node = CameraDriverNode()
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

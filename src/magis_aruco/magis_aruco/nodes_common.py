"""Small helpers shared by the ROS nodes."""
import numpy as np
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

SENSOR_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
DETECTION_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)


def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def sec_to_stamp(msg_stamp, t):
    msg_stamp.sec = int(t // 1)
    msg_stamp.nanosec = int(round((t - msg_stamp.sec) * 1e9))
    if msg_stamp.nanosec >= 1000000000:
        msg_stamp.sec += 1
        msg_stamp.nanosec -= 1000000000


def gray_from_image(msg):
    """sensor_msgs/Image -> uint8 grey (h, w) without cv_bridge."""
    h, w, step = msg.height, msg.width, msg.step
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    enc = msg.encoding
    if enc in ("mono8", "8UC1"):
        return buf.reshape(h, step)[:, :w]
    if enc in ("rgb8", "bgr8"):
        img = buf.reshape(h, step)[:, :w * 3].reshape(h, w, 3).astype(np.uint16)
        r, b = (0, 2) if enc == "rgb8" else (2, 0)
        return ((img[:, :, r] * 299 + img[:, :, 1] * 587 + img[:, :, b] * 114) // 1000).astype(np.uint8)
    if enc in ("rgba8", "bgra8"):
        img = buf.reshape(h, step)[:, :w * 4].reshape(h, w, 4).astype(np.uint16)
        r, b = (0, 2) if enc == "rgba8" else (2, 0)
        return ((img[:, :, r] * 299 + img[:, :, 1] * 587 + img[:, :, b] * 114) // 1000).astype(np.uint8)
    raise ValueError("unsupported image encoding '%s'" % enc)

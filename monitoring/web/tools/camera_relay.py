#!/usr/bin/env python3
"""The simulated camera for the page: Gazebo publishes raw pictures, which are far too big for a web page.

    camera_relay.py <raw image topic> <jpeg topic> <width px> <frames per second>

The raw topic is only subscribed while somebody (rosbridge, for an open page) subscribes the JPEG topic. The pictures
keep their aspect ratio; marker positions are scaled by the page with the camera_info width.
"""
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image

TO_BGR = {"rgb8": cv2.COLOR_RGB2BGR, "bgr8": None, "mono8": cv2.COLOR_GRAY2BGR}


class Relay(Node):
    def __init__(self, source, target, width, fps):
        super().__init__("drona_web_camera_relay")
        self.source, self.width, self.period = source, width, 1.0 / fps
        self.sub, self.last, self.bad = None, 0.0, set()
        self.pub = self.create_publisher(CompressedImage, target, 1)
        self.create_timer(1.0, self.watch)

    def watch(self):
        wanted = self.pub.get_subscription_count() > 0
        if wanted and self.sub is None:
            self.sub = self.create_subscription(Image, self.source, self.on_image, qos_profile_sensor_data)
            self.get_logger().info("a page is watching: %s" % self.source)
        elif not wanted and self.sub is not None:
            self.destroy_subscription(self.sub)
            self.sub = None
            self.get_logger().info("nobody is watching: camera not read")

    def on_image(self, msg):
        now = time.monotonic()
        # a little early is on time: the frames of a 30 fps camera do not fall exactly on the period
        if now - self.last < 0.9 * self.period:
            return
        self.last = now
        if msg.encoding not in TO_BGR:
            if msg.encoding not in self.bad:
                self.bad.add(msg.encoding)
                self.get_logger().error("picture encoding %s is not handled" % msg.encoding)
            return
        channels = 1 if msg.encoding == "mono8" else 3
        rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        image = rows[:, : msg.width * channels].reshape(msg.height, msg.width, channels)
        if msg.width > self.width:
            image = cv2.resize(image, (self.width, round(msg.height * self.width / msg.width)),
                               interpolation=cv2.INTER_AREA)
        if TO_BGR[msg.encoding] is not None:
            image = cv2.cvtColor(image, TO_BGR[msg.encoding])
        ok, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            out = CompressedImage()
            out.header = msg.header
            out.format = "jpeg"
            out.data = jpeg.tobytes()
            self.pub.publish(out)


def main():
    if len(sys.argv) != 5:
        sys.exit(__doc__)
    rclpy.init()
    node = Relay(sys.argv[1], sys.argv[2], int(sys.argv[3]), float(sys.argv[4]))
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

#!/usr/bin/env python3
"""Rate of a topic, any message type, any QoS (make hz T=/topic).

Foxy's `ros2 topic hz` subscribes RELIABLE, so it never connects to a BEST-EFFORT publisher (the camera and detector topics) and prints
nothing. A best-effort subscription receives from both kinds of publisher. Run inside the container (it knows our message types).

  topic_hz.py /topic [seconds]       prints the average rate and the longest gap once a second; stops after `seconds` (default: never)
"""
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message


def main(argv):
    if len(argv) < 2:
        print(__doc__)
        return 2
    topic = argv[1]
    limit = float(argv[2]) if len(argv) > 2 else None
    rclpy.init()
    node = rclpy.create_node("topic_hz_%d" % int(time.time() * 1000 % 100000))
    deadline = time.time() + 10.0
    types = []
    while not types and time.time() < deadline:                  # wait until somebody publishes it, to learn the type
        types = dict(node.get_topic_names_and_types()).get(topic, [])
        rclpy.spin_once(node, timeout_sec=0.2)
    if not types:
        print("nothing publishes %s (is the step running? same ROS_DOMAIN_ID?)" % topic)
        return 1
    stamps = []
    node.create_subscription(get_message(types[0]), topic, lambda m: stamps.append(time.time()), qos_profile_sensor_data)
    print("%s  [%s]" % (topic, types[0]))
    start = last = time.time()
    while rclpy.ok() and (limit is None or time.time() - start < limit):
        rclpy.spin_once(node, timeout_sec=0.1)
        now = time.time()
        if now - last >= 1.0:
            recent = [t for t in stamps if now - t <= 1.0]
            gaps = [b - a for a, b in zip(stamps[-60:], stamps[-59:])]
            print("average rate: %6.2f Hz   longest gap in the last messages: %.0f ms   (%d messages in total)" % (
                len(recent), 1e3 * max(gaps) if gaps else 0.0, len(stamps)))
            last = now
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))

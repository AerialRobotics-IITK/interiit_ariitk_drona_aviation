"""bag_player_node: plays a ROS 2 bag (sqlite3) in time order AND publishes /clock from the bag time.

Foxy's `ros2 bag play` has no --clock, so the nodes of make replay (use_sim_time) could not follow the bag. This player publishes
/clock = the recording time of the message about to be published, so the filter sees the same timing as in the original run.

  ros2 run localization_eval bag_player_node --ros-args -p bag:=<folder> -p rate:=1.0
Ends (and exits) when the last message has been published. Every message is published RELIABLE (best-effort subscribers accept it).
"""
import glob
import os
import sqlite3
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rosgraph_msgs.msg import Clock
from rosidl_runtime_py.utilities import get_message

QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=200)


def to_clock(t_ns):
    msg = Clock()
    msg.clock.sec = int(t_ns // 1000000000)
    msg.clock.nanosec = int(t_ns % 1000000000)
    return msg


class BagPlayer(Node):
    def __init__(self):
        super().__init__("bag_player_node")
        self.declare_parameter("bag", "")
        self.declare_parameter("rate", 1.0)
        self.declare_parameter("lead_in_s", 2.0)             # /clock runs alone this long before the first message
        bag = os.path.expanduser(self.get_parameter("bag").value)
        self.rate = float(self.get_parameter("rate").value)
        self.lead = float(self.get_parameter("lead_in_s").value)
        files = sorted(glob.glob(os.path.join(bag, "*.db3"))) if os.path.isdir(bag) else [bag]
        if not files:
            raise RuntimeError("no .db3 in %s" % bag)
        self.dbs = [sqlite3.connect(f) for f in files]
        self.types, self.pubs = {}, {}
        for db in self.dbs:
            for tid, name, typ in db.execute("SELECT id, name, type FROM topics"):
                self.types[(id(db), tid)] = (name, get_message(typ))
                if name not in self.pubs:
                    self.pubs[name] = self.create_publisher(get_message(typ), name, QOS)
        self.clock = self.create_publisher(Clock, "/clock", 10)
        first = [db.execute("SELECT MIN(timestamp) FROM messages").fetchone()[0] for db in self.dbs]
        last = [db.execute("SELECT MAX(timestamp) FROM messages").fetchone()[0] for db in self.dbs]
        self.t0, self.t1 = min(v for v in first if v is not None), max(v for v in last if v is not None)
        self.get_logger().info("playing %s: %d topics, %.1f s at x%.1f" % (bag, len(self.pubs), (self.t1 - self.t0) * 1e-9, self.rate))

    def _first_stamp(self):
        """ns: the smallest header stamp among the first messages. The recorder stamps messages with the WALL clock, while the stamps
        inside are the clock of the run: the same on the real drone, Gazebo's simulation time (slower than wall time, and a different
        epoch) in a simulated run. So /clock must follow the stamps INSIDE the messages (the newest one played so far), not the bag
        times, or the filters see every message as billions of seconds old, or drifting away."""
        first = None
        for db in self.dbs:
            for tid, ts, data in db.execute("SELECT topic_id, timestamp, data FROM messages ORDER BY timestamp LIMIT 3000"):
                head = getattr(deserialize_message(bytes(data), self.types[(id(db), tid)][1]), "header", None)
                if head is not None and (head.stamp.sec or head.stamp.nanosec):
                    st = head.stamp.sec * 1000000000 + head.stamp.nanosec
                    first = st if first is None else min(first, st)
        if first is None:
            first = self.t0
        self.get_logger().info("first message stamp: %.3f s" % (first * 1e-9))
        return first

    def run(self):
        # one ordered stream over all the files
        rows = []
        for db in self.dbs:
            rows.append(iter(db.execute("SELECT topic_id, timestamp, data FROM messages ORDER BY timestamp")))
        import heapq
        streams = [((ts, k, tid, data) for tid, ts, data in it) for k, it in enumerate(rows)]
        merged = heapq.merge(*streams)
        clk = self._first_stamp() - 1000000000                      # ns, the clock the nodes follow: the newest header stamp played so far
        wall0 = time.monotonic()
        lead_end = wall0 + self.lead
        while time.monotonic() < lead_end and rclpy.ok():                      # /clock alone first, so the nodes start before the data
            self.clock.publish(to_clock(clk))
            time.sleep(0.01)
        wall0 = time.monotonic()
        count, last_clock = 0, 0.0
        for ts, k, tid, data in merged:
            if not rclpy.ok():
                break
            due = wall0 + (ts - self.t0) * 1e-9 / self.rate         # the PACE follows the recording times
            while True:
                now = time.monotonic()
                if now >= due:
                    break
                if now - last_clock >= 0.002:
                    self.clock.publish(to_clock(clk))
                    last_clock = now
                time.sleep(0.0005)
            name, cls = self.types[(id(self.dbs[k]), tid)]
            msg = deserialize_message(bytes(data), cls)
            head = getattr(msg, "header", None)
            if head is not None:                                      # the CLOCK follows the stamps inside (see _first_stamp)
                clk = max(clk, head.stamp.sec * 1000000000 + head.stamp.nanosec)
            self.clock.publish(to_clock(clk))
            self.pubs[name].publish(msg)
            count += 1
        self.clock.publish(to_clock(clk))
        self.get_logger().info("done: %d messages" % count)
        time.sleep(1.0)


def main(args=None):
    rclpy.init(args=args)
    node = BagPlayer()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

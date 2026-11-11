"""tag_bridge: Isaac ROS AprilTag detections -> one world-frame pose per drone.

  /tag_detections (isaac_ros_apriltag_interfaces/AprilTagDetectionArray, tag pose in the camera frame)
      -> /droneK/tag_pose (geometry_msgs/PoseStamped, frame `world`, the drone BODY pose)

magis_mocap (source:=pose) turns /droneK/tag_pose into /droneK/odom, /droneK/pose and the TF, the same
topics a mocap system or Gazebo gives, so magis_control and take_off do not change.

Tag id -> drone: by default tag k is droneK (k = 1..count). Set `drones` and `tag_ids` for another
mapping. Any tag with another id is ignored (counted in the status line).

  ros2 run magis_apriltag tag_bridge --ros-args -p count:=4
"""
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from magis_apriltag import core
from magis_apriltag.params import number, numbers


def _T_from_msg(t):
    q = t.rotation
    p = t.translation
    return core.pose_to_T((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))


class TagBridge(Node):
    def __init__(self):
        super().__init__("tag_bridge")
        self.declare_parameter("count", 1)
        self.declare_parameter("drones", [""])               # names; empty = drone1..drone<count>
        self.declare_parameter("tag_ids", [-1])              # tag id per drone; empty / -1 = 1..N
        self.declare_parameter("world_frame", "world")
        self.declare_parameter("detections_topic", "/tag_detections")
        self.declare_parameter("pose_topic", "/{name}/tag_pose")
        self.declare_parameter("level_only", True)          # position + yaw only (roll = pitch = 0)
        self.declare_parameter("flip_tag_z", False)         # detector reports z OUT of the tag

        try:
            from isaac_ros_apriltag_interfaces.msg import AprilTagDetectionArray
        except ImportError as e:
            raise SystemExit("isaac_ros_apriltag_interfaces not found: this needs the Isaac ROS image "
                             "(make docker, WITH_ISAAC=1) and a sourced workspace (%s)" % e)

        names = [n for n in self.get_parameter("drones").value if n]
        ids = [i for i in self.get_parameter("tag_ids").value if i >= 0]
        if not names:
            names = ["drone%d" % (i + 1) for i in range(int(self.get_parameter("count").value))]
        if not ids:
            ids = list(range(1, len(names) + 1))
        if len(ids) != len(names):
            raise ValueError("drones (%d) and tag_ids (%d) must have the same length" % (len(names), len(ids)))
        self.id_to_name = dict(zip(ids, names))
        self.world = self.get_parameter("world_frame").value
        self.level_only = bool(self.get_parameter("level_only").value)
        self.flip = bool(self.get_parameter("flip_tag_z").value)
        self.rotz = math.radians(number(self, "tag_frame_rotz_deg", 0.0))      # the detector's tag frame turned about its z (Isaac: 180)
        self.offset = numbers(self, "tag_offset", [0.0, 0.0, 0.032])   # tag centre in the body frame, m
        tmpl = self.get_parameter("pose_topic").value
        self.pubs = {n: self.create_publisher(PoseStamped, tmpl.format(name=n), 10) for n in names}
        jump = number(self, "max_jump_m", 0.5)               # outlier gate (0 = off)
        self.gates = {n: core.JumpGate(jump) for n in names}
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self)
        self.sub = self.create_subscription(AprilTagDetectionArray, self.get_parameter("detections_topic").value,
                                            self._on_detections, 10)
        self.stats = {n: {"n": 0, "last": None, "pose": None} for n in names}
        self.ignored = {}
        self.rejected = 0
        self.warned = set()
        period = number(self, "status_period", 2.0)          # s between status lines (0 = off)
        if period > 0:
            self.create_timer(period, self._status)
        self.get_logger().info("tags -> drones: %s; world frame '%s', level_only=%s" % (
            ", ".join("%d->%s" % kv for kv in sorted(self.id_to_name.items())), self.world, self.level_only))

    def _on_detections(self, msg):
        for d in msg.detections:
            name = self.id_to_name.get(d.id)
            if name is None:
                self.ignored[d.id] = self.ignored.get(d.id, 0) + 1
                continue
            pose = d.pose
            frame = pose.header.frame_id or msg.header.frame_id
            stamp = pose.header.stamp if (pose.header.stamp.sec or pose.header.stamp.nanosec) else msg.header.stamp
            try:
                tf = self.buf.lookup_transform(self.world, frame, Time(), timeout=Duration(seconds=0.1))
            except Exception as e:     # noqa: BLE001  (tf2 raises several exception types)
                if "tf" not in self.warned:
                    self.warned.add("tf")
                    self.get_logger().warn("no TF %s -> %s yet (is the camera pose published?): %s" % (self.world, frame, e))
                continue
            p, o = pose.pose.pose.position, pose.pose.pose.orientation
            T_cam_tag = core.pose_to_T((p.x, p.y, p.z), (o.x, o.y, o.z, o.w))
            T_world_cam = _T_from_msg(tf.transform)
            flat = core.tag_flat_check(T_world_cam @ T_cam_tag)
            if flat < -0.5 and not self.flip and "flip" not in self.warned:
                self.warned.add("flip")
                self.get_logger().warn("tag %d: its z axis points UP (cos %.2f), but a tag lying face up has z into "
                                       "the tag (down). If the tag really lies flat, the detector reports z OUT of "
                                       "the tag: restart with flip_tag_z:=true." % (d.id, flat))
            pos, quat, yaw = core.body_pose(T_world_cam, T_cam_tag, self.offset, self.level_only, self.flip, self.rotz)
            if not self.gates[name].accept(pos):
                self.rejected += 1
                continue
            out = PoseStamped()
            out.header.stamp = stamp
            out.header.frame_id = self.world
            out.pose.position.x, out.pose.position.y, out.pose.position.z = (float(v) for v in pos)
            out.pose.orientation.x, out.pose.orientation.y, out.pose.orientation.z, out.pose.orientation.w = quat
            self.pubs[name].publish(out)
            st = self.stats[name]
            st["n"] += 1
            st["last"] = time.monotonic()
            st["pose"] = (pos, yaw)

    def _status(self):
        now = time.monotonic()
        parts = []
        for name, st in self.stats.items():
            if st["pose"] is None:
                parts.append("%s: not seen" % name)
                continue
            pos, yaw = st["pose"]
            age = now - st["last"]
            parts.append("%s: x %.3f y %.3f z %.3f yaw %.1f deg%s" % (
                name, pos[0], pos[1], pos[2], np.degrees(yaw), "" if age < 1.0 else "  (LOST %.0f s)" % age))
            st["n"] = 0
        extra = ""
        if self.ignored:
            extra += "   | other tags seen: %s" % ", ".join(str(i) for i in sorted(self.ignored))
        if self.rejected:
            extra += "   | %d jumps rejected" % self.rejected
        self.get_logger().info(" | ".join(parts) + extra)


def main(args=None):
    rclpy.init(args=args)
    node = TagBridge()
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

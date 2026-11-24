#!/usr/bin/env python3
"""ROS 2 UDP receiver for two-body mocap and heave prediction."""

import socket
import struct

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


class Bridge(Node):
    def __init__(self) -> None:
        super().__init__("ros2_udp_receiver")

        bind_ip = self.declare_parameter("bind_ip", "0.0.0.0").value
        body_port = int(self.declare_parameter("body_port", 5555).value)
        heave_port = int(self.declare_parameter("heave_port", 5556).value)
        frame_id = self.declare_parameter("frame_id", "map").value
        poll_period = float(self.declare_parameter("poll_period_s", 0.001).value)
        heave_len = int(self.declare_parameter("heave_len", 121).value)

        mf_pose_topic = self.declare_parameter(
            "mf_pose_topic", "/qualisys/millennium_falcon/pose"
        ).value
        mf_vel_topic = self.declare_parameter(
            "mf_vel_topic", "/qualisys/millennium_falcon/velocity"
        ).value
        ship_pose_topic = self.declare_parameter(
            "ship_pose_topic", "/qualisys/ship_deck_platform/pose"
        ).value
        ship_vel_topic = self.declare_parameter(
            "ship_vel_topic", "/qualisys/ship_deck_platform/velocity"
        ).value
        heave_topic = self.declare_parameter("heave_topic", "/heave_true_predicted").value

        self.frame_id = frame_id
        self.mf_pose_pub = self.create_publisher(PoseStamped, mf_pose_topic, 10)
        self.mf_vel_pub = self.create_publisher(TwistStamped, mf_vel_topic, 10)
        self.ship_pose_pub = self.create_publisher(PoseStamped, ship_pose_topic, 10)
        self.ship_vel_pub = self.create_publisher(TwistStamped, ship_vel_topic, 10)
        self.heave_pub = self.create_publisher(Float32MultiArray, heave_topic, 10)

        self.body_sock = self._make_socket(bind_ip, body_port)
        self.heave_sock = self._make_socket(bind_ip, heave_port)

        self.two_body_fmt = struct.Struct("!I30d")   # seq + 2x(15 doubles)
        self.two_body_legacy_fmt = struct.Struct("30d")
        self.one_body_fmt = struct.Struct("!I15d")   # backward compatibility
        self.one_body_legacy_fmt = struct.Struct("15d")
        self.heave_fmt = struct.Struct(f"!Id{heave_len}f")
        self.heave_legacy_fmt = struct.Struct(f"!d{heave_len}f")

        self._last_bad_len_warn_ns = {}

        self.timer = self.create_timer(poll_period, self.poll)
        self.get_logger().info(
            f"Listening bodies on udp://{bind_ip}:{body_port}, "
            f"heave on udp://{bind_ip}:{heave_port}"
        )
        self.get_logger().info(
            f"Publishing {mf_pose_topic}, {mf_vel_topic}, "
            f"{ship_pose_topic}, {ship_vel_topic}, {heave_topic}"
        )

    def _make_socket(self, bind_ip: str, port: int) -> socket.socket:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind((bind_ip, port))
        sock.setblocking(False)
        return sock

    def poll(self) -> None:
        self._drain_bodies()
        self._drain_heave()

    def _drain_bodies(self) -> None:
        while True:
            try:
                data, _ = self.body_sock.recvfrom(4096)
            except BlockingIOError:
                break

            try:
                if len(data) == self.two_body_fmt.size:
                    _, *vals = self.two_body_fmt.unpack(data)
                    self._publish_body_values(vals, publish_ship=True)
                elif len(data) == self.two_body_legacy_fmt.size:
                    vals = self.two_body_legacy_fmt.unpack(data)
                    self._publish_body_values(vals, publish_ship=True)
                elif len(data) == self.one_body_fmt.size:
                    _, *vals = self.one_body_fmt.unpack(data)
                    self._publish_body_values(vals, publish_ship=False)
                elif len(data) == self.one_body_legacy_fmt.size:
                    vals = self.one_body_legacy_fmt.unpack(data)
                    self._publish_body_values(vals, publish_ship=False)
                else:
                    self._warn_bad_len("bodies", len(data), self.two_body_fmt.size)
                    continue
            except struct.error as exc:
                self.get_logger().warning(f"Failed to unpack bodies packet: {exc}")
                continue

    def _publish_body_values(self, values, publish_ship):
        self._publish_pose_twist(
            self.mf_pose_pub,
            self.mf_vel_pub,
            values[0], values[1], values[2], values[3],
            values[4], values[5], values[6], values[7],
            values[8], values[9], values[10], values[11],
            values[12], values[13], values[14],
        )
        if publish_ship:
            self._publish_pose_twist(
                self.ship_pose_pub,
                self.ship_vel_pub,
                values[15], values[16], values[17], values[18],
                values[19], values[20], values[21], values[22],
                values[23], values[24], values[25], values[26],
                values[27], values[28], values[29],
            )

    def _publish_pose_twist(
        self,
        pose_pub,
        vel_pub,
        pose_time,
        px,
        py,
        pz,
        qx,
        qy,
        qz,
        qw,
        vel_time,
        vx,
        vy,
        vz,
        wx,
        wy,
        wz,
    ) -> None:
        pose_msg = PoseStamped()
        pose_msg.header.stamp = self._sec_to_ros_time(pose_time)
        pose_msg.header.frame_id = self.frame_id
        pose_msg.pose.position.x = px
        pose_msg.pose.position.y = py
        pose_msg.pose.position.z = pz
        pose_msg.pose.orientation.x = qx
        pose_msg.pose.orientation.y = qy
        pose_msg.pose.orientation.z = qz
        pose_msg.pose.orientation.w = qw
        pose_pub.publish(pose_msg)

        vel_msg = TwistStamped()
        vel_msg.header.stamp = self._sec_to_ros_time(vel_time)
        vel_msg.header.frame_id = self.frame_id
        vel_msg.twist.linear.x = vx
        vel_msg.twist.linear.y = vy
        vel_msg.twist.linear.z = vz
        vel_msg.twist.angular.x = wx
        vel_msg.twist.angular.y = wy
        vel_msg.twist.angular.z = wz
        vel_pub.publish(vel_msg)

    def _drain_heave(self) -> None:
        while True:
            try:
                data, _ = self.heave_sock.recvfrom(4096)
            except BlockingIOError:
                break

            try:
                if len(data) == self.heave_fmt.size:
                    _seq, _stamp, *heave = self.heave_fmt.unpack(data)
                elif len(data) == self.heave_legacy_fmt.size:
                    _stamp, *heave = self.heave_legacy_fmt.unpack(data)
                else:
                    self._warn_bad_len("heave", len(data), self.heave_fmt.size)
                    continue
            except struct.error as exc:
                self.get_logger().warning(f"Failed to unpack heave packet: {exc}")
                continue

            msg = Float32MultiArray()
            msg.data = heave
            self.heave_pub.publish(msg)

    def _sec_to_ros_time(self, t_sec: float):
        sec = int(t_sec)
        nanosec = int((t_sec - sec) * 1e9)
        if nanosec < 0:
            sec -= 1
            nanosec += 1_000_000_000
        now_msg = self.get_clock().now().to_msg()
        now_msg.sec = sec
        now_msg.nanosec = nanosec
        return now_msg

    def _warn_bad_len(self, stream_name: str, got: int, expected: int) -> None:
        now_ns = self.get_clock().now().nanoseconds
        last = self._last_bad_len_warn_ns.get(stream_name)
        if last is None or (now_ns - last) > 1_000_000_000:
            self.get_logger().warning(
                f"Unexpected {stream_name} packet size {got} bytes (expected {expected})"
            )
            self._last_bad_len_warn_ns[stream_name] = now_ns

    def destroy_node(self) -> bool:
        try:
            self.body_sock.close()
            self.heave_sock.close()
        finally:
            return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Bridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

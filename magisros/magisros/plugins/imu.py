"""~/imu/data, ~/imu/mag (MSP_ATTITUDE, MSP_RAW_IMU).

Firmware board frame is FLU (x forward, y left, z up), i.e. REP-103 base_link.
Attitude: roll + = right side down, pitch + = nose down, heading = degrees
clockwise from magnetic north. Orientation is published in ENU (yaw 0 = east).
"""
import math
import struct

from geometry_msgs.msg import Quaternion
from sensor_msgs.msg import Imu, MagneticField

from .. import msp
from .base import Plugin

GRAVITY = 9.80665
ACC_LSB_PER_G = 512.0         # MSP_RAW_IMU sends accSmooth / 8 (acc_1G = 4096)
GYRO_LSB_PER_DPS = 131.0      # ICM20948 scale used by the firmware
MAG_LSB_PER_GAUSS = 666.7     # AK09916 0.15 uT/LSB


def quat_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return Quaternion(w=cr * cp * cy + sr * sp * sy, x=sr * cp * cy - cr * sp * sy,
                      y=cr * sp * cy + sr * cp * sy, z=cr * cp * sy - sr * sp * cy)


class ImuPlugin(Plugin):
    name = "imu"

    def __init__(self, node):
        super().__init__(node)
        self.pub_imu = node.create_publisher(Imu, "~/imu/data", 10)
        self.pub_mag = node.create_publisher(MagneticField, "~/imu/mag", 10)
        self.orientation = None
        self.fcu.on(msp.MSP_ATTITUDE, self._on_attitude)
        self.fcu.on(msp.MSP_RAW_IMU, self._on_raw_imu)
        self.poll(msp.MSP_ATTITUDE, 25.0)
        self.poll(msp.MSP_RAW_IMU, 25.0)

    def _on_attitude(self, payload):
        roll_dd, pitch_dd, heading = struct.unpack("<hhh", payload[:6])
        roll = math.radians(roll_dd / 10.0)          # + right down == + about x (FLU)
        pitch = math.radians(pitch_dd / 10.0)        # + nose down == + about y (FLU)
        yaw = math.radians(90.0 - heading)           # ENU: CCW from east
        self.orientation = quat_from_rpy(roll, pitch, yaw)

    def _on_raw_imu(self, payload):
        ax, ay, az, gx, gy, gz, mx, my, mz = struct.unpack("<9h", payload[:18])
        msg = Imu()
        msg.header.stamp = self.stamp()
        msg.header.frame_id = self.node.frame_id
        if self.orientation is not None:
            msg.orientation = self.orientation
        else:
            msg.orientation_covariance[0] = -1.0
        k = math.radians(1.0 / GYRO_LSB_PER_DPS)
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = gx * k, gy * k, gz * k
        a = GRAVITY / ACC_LSB_PER_G
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = ax * a, ay * a, az * a
        self.pub_imu.publish(msg)

        mag = MagneticField()
        mag.header = msg.header
        t = 1e-4 / MAG_LSB_PER_GAUSS                 # gauss -> tesla
        mag.magnetic_field.x, mag.magnetic_field.y, mag.magnetic_field.z = mx * t, my * t, mz * t
        self.pub_mag.publish(mag)

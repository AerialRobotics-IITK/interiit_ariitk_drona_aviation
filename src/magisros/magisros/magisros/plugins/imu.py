"""~/imu/data, ~/imu/mag, ~/attitude (MSP_ATTITUDE, MSP_RAW_IMU).

Firmware board frame is FLU (x forward, y left, z up), i.e. REP-103 base_link.
Attitude: roll + = right side down, pitch + = nose down, heading = degrees
clockwise from magnetic north. Orientation is published in ENU (yaw 0 = east).

Topics:
  ~/imu/data   sensor_msgs/Imu, one message per MSP_RAW_IMU reply (`imu_rate` Hz). angular_velocity [rad/s] and
               linear_acceleration [m/s^2, specific force: +9.81 on z at rest] in body FLU; orientation = the latest
               MSP_ATTITUDE (may be up to 1/attitude_rate older than the IMU fields).
  ~/attitude   geometry_msgs/Vector3Stamped, one message per MSP_ATTITUDE reply (`attitude_rate` Hz): the firmware's
               own attitude estimate, x = roll, y = pitch, z = yaw (ENU, magnetic) [rad], stamped at ITS arrival, so a
               consumer can time it correctly (magis_fusion fuses it as an attitude measurement).
  ~/imu/mag    sensor_msgs/MagneticField [T].
All stamps are the host arrival time (MSP has no timestamps): subtract the link delay downstream.

Parameters:
  imu_rate       [Hz] MSP_RAW_IMU poll rate (default 25, as before). An IMU-driven estimator wants it as high as the
                 link allows (Gazebo SITL: 100 Hz is fine; real Wi-Fi: measure).
  attitude_rate  [Hz] MSP_ATTITUDE poll rate (default 25).
"""
import math
import struct

from geometry_msgs.msg import Quaternion, Vector3Stamped
from sensor_msgs.msg import Imu, MagneticField

from .. import msp
from .base import Plugin

GRAVITY = 9.80665
ACC_LSB_PER_G = 512.0         # MSP_RAW_IMU sends accSmooth / 8 (acc_1G = 4096)
# MSP_RAW_IMU sends gyroADC, the raw ICM-20948 output. The driver writes GYRO_CONFIG_1 = 0x1F (bank 2): FS_SEL = 3,
# +-2000 dps, i.e. 16.4 LSB per deg/s (ICM-20948 datasheet DS-000189 table 1). The firmware's own gyro->scale = 1/131
# (the +-250 dps value) only rescales its PID / attitude gains; the SITL reproduces the same raw scale
# (MagisV2 drivers/sitl/sitl_sensors.cpp, SITL_GYRO_LSB_PER_DPS = 16.4). Dividing by 131, as this plugin did before,
# reported body rates 8x too small.
GYRO_LSB_PER_DPS = 16.4
MAG_LSB_PER_GAUSS = 666.7     # AK09916 0.15 uT/LSB


def quat_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return Quaternion(w=cr * cp * cy + sr * sp * sy, x=sr * cp * cy - cr * sp * sy,
                      y=cr * sp * cy + sr * cp * sy, z=cr * cp * sy - sr * sp * cy)


def decode_attitude(payload):
    """MSP_ATTITUDE payload -> (roll, pitch, yaw) [rad], FLU roll/pitch, ENU yaw (CCW from east, magnetic)."""
    roll_dd, pitch_dd, heading = struct.unpack("<hhh", payload[:6])
    roll = math.radians(roll_dd / 10.0)          # + right down == + about x (FLU)
    pitch = math.radians(pitch_dd / 10.0)        # + nose down == + about y (FLU)
    yaw = math.radians(90.0 - heading)           # ENU: CCW from east
    return roll, pitch, yaw


def decode_raw_imu(payload):
    """MSP_RAW_IMU payload -> (accel [m/s^2], gyro [rad/s], mag [T]), each an (x, y, z) tuple in body FLU."""
    ax, ay, az, gx, gy, gz, mx, my, mz = struct.unpack("<9h", payload[:18])
    a = GRAVITY / ACC_LSB_PER_G
    k = math.radians(1.0 / GYRO_LSB_PER_DPS)
    t = 1e-4 / MAG_LSB_PER_GAUSS                 # gauss -> tesla
    return (ax * a, ay * a, az * a), (gx * k, gy * k, gz * k), (mx * t, my * t, mz * t)


class ImuPlugin(Plugin):
    name = "imu"

    def __init__(self, node):
        super().__init__(node)
        node.declare_parameter("imu_rate", 25.0)
        node.declare_parameter("attitude_rate", 25.0)
        imu_rate = float(node.get_parameter("imu_rate").value)
        att_rate = float(node.get_parameter("attitude_rate").value)
        self.pub_imu = node.create_publisher(Imu, "~/imu/data", 10)
        self.pub_mag = node.create_publisher(MagneticField, "~/imu/mag", 10)
        self.pub_att = node.create_publisher(Vector3Stamped, "~/attitude", 10)
        self.orientation = None
        self.fcu.on(msp.MSP_ATTITUDE, self._on_attitude)
        self.fcu.on(msp.MSP_RAW_IMU, self._on_raw_imu)
        self.poll(msp.MSP_ATTITUDE, att_rate)
        self.poll(msp.MSP_RAW_IMU, imu_rate)

    def _on_attitude(self, payload):
        roll, pitch, yaw = decode_attitude(payload)
        self.orientation = quat_from_rpy(roll, pitch, yaw)
        msg = Vector3Stamped()
        msg.header.stamp = self.stamp()
        msg.header.frame_id = self.node.frame_id
        msg.vector.x, msg.vector.y, msg.vector.z = roll, pitch, yaw
        self.pub_att.publish(msg)

    def _on_raw_imu(self, payload):
        acc, gyro, magf = decode_raw_imu(payload)
        msg = Imu()
        msg.header.stamp = self.stamp()
        msg.header.frame_id = self.node.frame_id
        if self.orientation is not None:
            msg.orientation = self.orientation
        else:
            msg.orientation_covariance[0] = -1.0
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = gyro
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = acc
        self.pub_imu.publish(msg)

        mag = MagneticField()
        mag.header = msg.header
        mag.magnetic_field.x, mag.magnetic_field.y, mag.magnetic_field.z = magf
        self.pub_mag.publish(mag)

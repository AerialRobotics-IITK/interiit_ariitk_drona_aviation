"""Compatibility with pluto_ros2_package (plutonode) topics.

  drone_command     custom_msgs/PlutoMsg     all 8 RC channels, command_type, trims
  drone_ap_command  custom_msgs/PlutoMsgAP   autopilot stick offsets (when is_auto_pilot_on
                                              and AUX4 == 1500, like plutonode)
  pluto_service     custom_msgs/PlutoPilot   telemetry client (plutoserver prints it)

Topic names are relative, so they live under the drone's namespace
(/drone1/drone_command); with no namespace they match plutonode's /drone_command.
"""
import struct

from .. import msp
from .base import Plugin


class PlutoCompatPlugin(Plugin):
    name = "pluto_compat"

    def __init__(self, node):
        from custom_msgs.msg import PlutoMsg, PlutoMsgAP   # ImportError -> plugin disabled
        from custom_msgs.srv import PlutoPilot
        super().__init__(node)
        self.PlutoPilot = PlutoPilot
        self.user = None
        self.ap = [1500, 1500, 1500, 1500]
        self.auto_pilot = False
        self.trim = [0, 0]
        self.telemetry = {}
        g = self.cb_group
        node.create_subscription(PlutoMsg, "drone_command", self._on_cmd, 10, callback_group=g)
        node.create_subscription(PlutoMsgAP, "drone_ap_command", self._on_ap, 10, callback_group=g)
        self.client = node.create_client(PlutoPilot, "pluto_service", callback_group=g)
        for cmd in (msp.MSP_ATTITUDE, msp.MSP_RAW_IMU, msp.MSP_ALTITUDE, msp.MSP_ANALOG):
            self.fcu.on(cmd, lambda p, c=cmd: self.telemetry.__setitem__(c, p))
        node.create_timer(0.1, self._send_telemetry, callback_group=g)

    def _on_cmd(self, m):
        self.auto_pilot = bool(m.is_auto_pilot_on)
        ch = [m.rc_roll, m.rc_pitch, m.rc_throttle, m.rc_yaw, m.rc_aux1, m.rc_aux2, m.rc_aux3, m.rc_aux4]
        if self.auto_pilot and ch[7] == 1500:
            for i in range(4):
                ch[i] += self.ap[i] - 1500
        self.node.set_full_override(ch)
        if m.command_type:
            self.fcu.send(msp.MSP_SET_COMMAND, struct.pack("<H", m.command_type))
        if m.trim_roll or m.trim_pitch:
            self.trim = [max(-1000, min(1000, self.trim[0] + m.trim_roll)),
                         max(-1000, min(1000, self.trim[1] + m.trim_pitch))]
            self.fcu.send(msp.MSP_SET_ACC_TRIM, struct.pack("<hh", self.trim[1], self.trim[0]))
            self.fcu.send(msp.MSP_EEPROM_WRITE)

    def _on_ap(self, m):
        self.ap = [m.rc_roll, m.rc_pitch, m.rc_throttle, m.rc_yaw]
        if m.command_type and self.auto_pilot:
            self.fcu.send(msp.MSP_SET_COMMAND, struct.pack("<H", m.command_type))

    def _send_telemetry(self):
        if not self.client.service_is_ready() or msp.MSP_ATTITUDE not in self.telemetry:
            return
        req = self.PlutoPilot.Request()
        req.roll, req.pitch, req.yaw = struct.unpack("<hhh", self.telemetry[msp.MSP_ATTITUDE][:6])
        if msp.MSP_RAW_IMU in self.telemetry:
            v = struct.unpack("<9h", self.telemetry[msp.MSP_RAW_IMU][:18])
            (req.acc_x, req.acc_y, req.acc_z, req.gyro_x, req.gyro_y, req.gyro_z,
             req.mag_x, req.mag_y, req.mag_z) = (float(x) for x in v)
        if msp.MSP_ALTITUDE in self.telemetry:
            req.alt = float(struct.unpack("<i", self.telemetry[msp.MSP_ALTITUDE][:4])[0])
        if msp.MSP_ANALOG in self.telemetry:
            req.battery = struct.unpack("<H", self.telemetry[msp.MSP_ANALOG][:2])[0] / 1000.0
        self.client.call_async(req)

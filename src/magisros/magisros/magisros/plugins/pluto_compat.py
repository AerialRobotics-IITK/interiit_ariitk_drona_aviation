"""pluto_ros2_package (plutonode) interface: fly with roll / pitch / yaw / throttle + AUX.

  drone_command     custom_msgs/PlutoMsg     all 8 RC channels, command_type (1 take off, 2 land), trims
  drone_ap_command  custom_msgs/PlutoMsgAP   autopilot stick offsets (when is_auto_pilot_on and
                                              rc_aux4 == 1500, like plutonode)
  pluto_service     custom_msgs/PlutoPilot   telemetry client (plutoserver prints it)

Each drone listens on two names:
  /droneK/drone_command            (its own namespace)
  /drone_command  with pluto_index == this drone's index   (plutonode's global topic; drone1 = 0)
Like plutonode, the last command is held until the next one (parameter pluto_latch).
Telemetry goes to /pluto_service for pluto_index 0 (plutoserver's name), else ~/pluto_service.

Arming and take-off are gated (see node.py, the arm latch):
  * rc_aux4 1500 cannot arm (it is ignored with a throttled warning; call the arm service),
    unless the parameter allow_msg_arming is true;
  * rc_aux4 1000 while armed acts as a disarm, exactly like `arm false` (teleop Space key);
  * command_type 1 = take_off(default_takeoff_altitude), 2 = land, through the same functions
    as the services. The firmware's MSP take-off command is never sent.
"""
import re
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
        node.declare_parameter("pluto_index", -1)       # -1: from the namespace (droneK -> K-1, none -> 0)
        node.declare_parameter("pluto_global", True)    # also listen to /drone_command (pluto_index filter)
        idx = int(node.get_parameter("pluto_index").value)
        if idx < 0:
            m = re.search(r"(\d+)$", node.get_namespace().strip("/"))
            idx = int(m.group(1)) - 1 if m else 0
        self.index = idx
        ns = node.get_namespace().strip("/")
        # own topics (relative: /droneK/drone_command, or /drone_command with no namespace)
        node.create_subscription(PlutoMsg, "drone_command", self._on_cmd, 10, callback_group=g)
        node.create_subscription(PlutoMsgAP, "drone_ap_command", self._on_ap, 10, callback_group=g)
        topics = ["%s/drone_command" % ("/" + ns if ns else "")]
        # plutonode's global topics, routed by pluto_index
        if ns and node.get_parameter("pluto_global").value:
            node.create_subscription(PlutoMsg, "/drone_command",
                                     lambda m: self._on_cmd(m) if m.pluto_index == self.index else None, 10,
                                     callback_group=g)
            node.create_subscription(PlutoMsgAP, "/drone_ap_command",
                                     lambda m: self._on_ap(m) if getattr(m, "pluto_index", 0) == self.index else None,
                                     10, callback_group=g)
            topics.append("/drone_command (pluto_index %d)" % idx)
        service = "/pluto_service" if idx == 0 else "pluto_service"
        self.client = node.create_client(PlutoPilot, service, callback_group=g)
        self.log.info("pluto: %s; telemetry -> %s" % (", ".join(topics), service))
        for cmd in (msp.MSP_ATTITUDE, msp.MSP_RAW_IMU, msp.MSP_ALTITUDE, msp.MSP_ANALOG):
            self.fcu.on(cmd, lambda p, c=cmd: self.telemetry.__setitem__(c, p))
        node.create_timer(0.1, self._send_telemetry, callback_group=g)

    def _handle_arm_switch(self, aux4):
        """D5: aux4 in a drone_command is a request, never a way around the arm latch."""
        node = self.node
        if aux4 >= 1300:
            if node.arm_enabled:
                return
            if node.allow_msg_arming:
                ok, why = node.request_msg_arm()
                if not ok:
                    node.warn_throttled("msg_arm", "drone_command arm refused: %s" % why)
            else:
                node.warn_throttled("msg_arm", "drone_command cannot arm; call %s" % node.arm_service_name())
        elif node.arm_enabled or node.armed:
            node.request_arm(False, source="drone_command", wait=False)    # kill switch, never blocks

    def _handle_command_type(self, command_type):
        """D6: command_type goes through the same gated functions as the services."""
        node = self.node
        if command_type == 1:
            node.request_takeoff(node.default_takeoff_altitude(), source="drone_command")
        elif command_type == 2:
            node.request_land(True, source="drone_command")
        elif command_type and node.armed:
            # other firmware commands (flips) are only forwarded to an armed FCU
            self.fcu.send(msp.MSP_SET_COMMAND, struct.pack("<H", command_type))

    def _on_cmd(self, m):
        self.auto_pilot = bool(m.is_auto_pilot_on)
        ch = [m.rc_roll, m.rc_pitch, m.rc_throttle, m.rc_yaw, m.rc_aux1, m.rc_aux2, m.rc_aux3, m.rc_aux4]
        if self.auto_pilot and ch[7] == 1500:
            for i in range(4):
                ch[i] += self.ap[i] - 1500
        self._handle_arm_switch(m.rc_aux4)
        self.node.set_full_override(ch)     # AUX4 of the final channels comes from the arm latch (node.compute_rc)
        self._handle_command_type(m.command_type)
        if m.trim_roll or m.trim_pitch:
            self.trim = [max(-1000, min(1000, self.trim[0] + m.trim_roll)),
                         max(-1000, min(1000, self.trim[1] + m.trim_pitch))]
            self.fcu.send(msp.MSP_SET_ACC_TRIM, struct.pack("<hh", self.trim[1], self.trim[0]))
            self.fcu.send(msp.MSP_EEPROM_WRITE)

    def _on_ap(self, m):
        self.ap = [m.rc_roll, m.rc_pitch, m.rc_throttle, m.rc_yaw]
        if m.command_type and self.auto_pilot:
            self._handle_command_type(m.command_type)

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

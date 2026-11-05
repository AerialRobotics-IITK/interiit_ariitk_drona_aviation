"""~/state: connection, arming and mode (MSP_STATUS, MSP_BOXIDS)."""
import struct

from magisros_msgs.msg import State

from .. import msp
from ..rc import AUX4_ARMED, AUX4_DISARMED
from .base import Plugin


class SysStatusPlugin(Plugin):
    name = "sys_status"

    def __init__(self, node):
        super().__init__(node)
        self.pub = node.create_publisher(State, "~/state", 10)
        self.box_ids = []
        self.fcu.on(msp.MSP_BOXIDS, self._on_boxids)
        self.fcu.on(msp.MSP_STATUS, self._on_status)
        self.poll(msp.MSP_STATUS, 5.0)
        self._idle = node.create_timer(1.0, self._publish_disconnected, callback_group=self.cb_group)

    def on_connect(self):
        self.fcu.send(msp.MSP_BOXIDS)

    def _on_boxids(self, payload):
        self.box_ids = list(payload)

    def _publish_disconnected(self):
        if not self.fcu.connected:
            self.node.armed = False
            msg = State()
            msg.header.stamp = self.stamp()
            msg.connected = False
            msg.mode = "UNKNOWN"
            self.pub.publish(msg)
        elif not self.box_ids:
            self.fcu.send(msp.MSP_BOXIDS)

    def _on_status(self, payload):
        if len(payload) < 10:
            return
        fsi, _i2c_errors, _sensors, boxes = struct.unpack("<HHHI", payload[:10])
        active = [msp.BOX_NAMES.get(pid, str(pid)) for i, pid in enumerate(self.box_ids) if boxes & (1 << i)]

        def bit(n):
            return bool(fsi & (1 << n))

        msg = State()
        msg.header.stamp = self.stamp()
        msg.connected = True
        msg.armed = bit(msp.FSI_ARMED)
        msg.ok_to_arm = bit(msp.FSI_OK_TO_ARM)
        msg.calibrating = bit(msp.FSI_ACCEL_GYRO_CALIBRATION)
        msg.mag_calibration_required = bit(msp.FSI_MAG_CALIBRATION)
        msg.low_battery = bit(msp.FSI_LOW_BATTERY) or bit(msp.FSI_LOW_BATTERY_IN_FLIGHT)
        msg.crash = bit(msp.FSI_CRASH)
        msg.signal_loss = bit(msp.FSI_SIGNAL_LOSS)
        mode = "ALTHOLD" if "BARO" in active else ("ANGLE" if "ANGLE" in active else "ACRO")
        if self.node.aux[1] == 1500:
            mode += "+DEV"
        msg.mode = mode
        msg.active_boxes = active
        if self.node.armed and not msg.armed and self.node.arm_switch_on():
            # FCU disarmed on its own (LAND finished, failsafe, crash): release the
            # ARM channel (also in a held Pluto drone_command), or the firmware may
            # re-arm while it is still held.
            self.node.release_arm()
            self.node.release_sticks("takeoff")
            self.log.info("FCU disarmed (land / failsafe / crash): ARM channel released")
        self.node.armed = msg.armed
        self.pub.publish(msg)

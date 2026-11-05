"""~/state: connection, arming and mode (MSP_STATUS, MSP_BOXIDS)."""
import struct

from magisros_msgs.msg import State

from .. import msp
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
            self.node.fcu_lost()        # disarmed, arm latch cleared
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
        blockers = []
        if msg.calibrating:
            blockers.append("calibrating")
        if msg.mag_calibration_required:
            blockers.append("magnetometer calibration required")
        if msg.low_battery:
            blockers.append("low battery")
        if msg.crash:
            blockers.append("crash flag set")
        if not msg.ok_to_arm and not blockers:
            blockers.append("not level")
        with self.node.state_lock:
            self.node.ok_to_arm = msg.ok_to_arm
            self.node.arm_blockers = blockers
        # armed flag; a drop from armed to disarmed (LAND finished, failsafe, crash) clears the
        # arm latch and releases the ARM channel (also in a held drone_command), so the
        # firmware cannot re-arm while it is still held
        self.node.on_fcu_state(msg.armed)
        self.pub.publish(msg)

"""~/rc/in (MSP_RC), ~/rc/override (stick override, expires) and rpty (stick override, held).

rpty (magisros_msgs/Rpty: roll, pitch, throttle, yaw in us) is stored and held until the next
message, like a drone_command: a timer re-applies it at 20 Hz so it keeps overriding the
sticks. 0 releases a channel; all four 0 releases the override. Parameter rpty_timeout (s,
default 0.5, 0 = hold until the next message) releases it when no message arrives for that long:
the sticks are then centred (roll, pitch, yaw 1500) and the throttle is left in altitude hold, so
the firmware holds level and height. The swarm controller streams rpty at 50 Hz while it flies a
drone and sends one all-zero rpty (no timeout needed) when it lets go. It carries no AUX channels, so it cannot arm: AUX4 follows the arm latch (node.compute_rc).
"""
import struct
import time

from magisros_msgs.msg import OverrideRCIn, RCIn, Rpty

from .. import msp
from .base import Plugin


class RcIoPlugin(Plugin):
    name = "rc_io"

    def __init__(self, node):
        super().__init__(node)
        node.declare_parameter("rpty_timeout", 0.5)
        self.pub = node.create_publisher(RCIn, "~/rc/in", 10)
        node.create_subscription(OverrideRCIn, "~/rc/override", self._on_override, 10, callback_group=self.cb_group)
        # relative name: /droneK/rpty (or /rpty without a namespace)
        node.create_subscription(Rpty, "rpty", self._on_rpty, 10, callback_group=self.cb_group)
        self.rpty = None            # stored [roll, pitch, throttle, yaw], None = no override
        self.rpty_time = 0.0
        node.create_timer(0.05, self._hold_rpty, callback_group=self.cb_group)
        self.fcu.on(msp.MSP_RC, self._on_rc)
        self.poll(msp.MSP_RC, 5.0)

    def _on_override(self, msg):
        roll, pitch, throttle, yaw = (int(c) for c in msg.channels)
        self.node.set_sticks("rc_override", roll or 1500, pitch or 1500, throttle or None, yaw or 1500)

    def _on_rpty(self, msg):
        vals = [int(msg.roll), int(msg.pitch), int(msg.throttle), int(msg.yaw)]
        if not any(vals):
            self.rpty = None
            self.node.release_sticks("rpty")
            return
        self.rpty = [min(2000, max(1000, v)) if v else 0 for v in vals]
        self.rpty_time = time.monotonic()
        self._apply_rpty()

    def _apply_rpty(self):
        roll, pitch, throttle, yaw = self.rpty
        self.node.set_sticks("rpty", roll or 1500, pitch or 1500, throttle or None, yaw or 1500)

    def _hold_rpty(self):
        if self.rpty is None:
            return
        timeout = float(self.node.get_parameter("rpty_timeout").value)
        if timeout > 0.0 and time.monotonic() - self.rpty_time > timeout:
            self.rpty = None
            self.node.release_sticks("rpty")
            self.node.warn_throttled("rpty_timeout", "rpty: no message for %.1f s, override released (sticks centred, altitude hold)" % timeout)
            return
        self._apply_rpty()

    def _on_rc(self, payload):
        n = len(payload) // 2
        msg = RCIn()
        msg.header.stamp = self.stamp()
        msg.channels = list(struct.unpack("<%dH" % n, payload[:2 * n]))
        self.pub.publish(msg)

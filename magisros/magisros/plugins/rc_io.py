"""~/rc/in (MSP_RC) and ~/rc/override (stick override)."""
import struct

from magisros_msgs.msg import OverrideRCIn, RCIn

from .. import msp
from .base import Plugin


class RcIoPlugin(Plugin):
    name = "rc_io"

    def __init__(self, node):
        super().__init__(node)
        self.pub = node.create_publisher(RCIn, "~/rc/in", 10)
        node.create_subscription(OverrideRCIn, "~/rc/override", self._on_override, 10, callback_group=self.cb_group)
        self.fcu.on(msp.MSP_RC, self._on_rc)
        self.poll(msp.MSP_RC, 5.0)

    def _on_override(self, msg):
        roll, pitch, throttle, yaw = (int(c) for c in msg.channels)
        self.node.set_sticks("rc_override", roll or 1500, pitch or 1500, throttle or None, yaw or 1500)

    def _on_rc(self, payload):
        n = len(payload) // 2
        msg = RCIn()
        msg.header.stamp = self.stamp()
        msg.channels = list(struct.unpack("<%dH" % n, payload[:2 * n]))
        self.pub.publish(msg)

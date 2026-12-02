"""~/altitude (MSP_ALTITUDE)."""
import struct

from magisros_msgs.msg import Altitude

from .. import msp
from .base import Plugin


class AltitudePlugin(Plugin):
    name = "altitude"

    def __init__(self, node):
        super().__init__(node)
        self.pub = node.create_publisher(Altitude, "~/altitude", 10)
        self.fcu.on(msp.MSP_ALTITUDE, self._on_altitude)
        self.poll(msp.MSP_ALTITUDE, 20.0)

    def _on_altitude(self, payload):
        alt_cm, vario_cms = struct.unpack("<ih", payload[:6])
        msg = Altitude()
        msg.header.stamp = self.stamp()
        msg.altitude = alt_cm / 100.0
        msg.vario = vario_cms / 100.0
        self.node.altitude = msg.altitude
        self.pub.publish(msg)

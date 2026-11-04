"""~/battery (MSP_ANALOG: vbat mV, current mA, mAh drawn, mAh remaining, SoC %, warning)."""
import struct

from sensor_msgs.msg import BatteryState

from .. import msp
from .base import Plugin


class BatteryPlugin(Plugin):
    name = "battery"

    def __init__(self, node):
        super().__init__(node)
        self.pub = node.create_publisher(BatteryState, "~/battery", 10)
        self.fcu.on(msp.MSP_ANALOG, self._on_analog)
        self.poll(msp.MSP_ANALOG, 2.0)

    def _on_analog(self, payload):
        if len(payload) < 10:
            return
        vbat_mv, current_ma, drawn_mah, remain_mah, soc, _warning = struct.unpack("<HHHHBB", payload[:10])
        msg = BatteryState()
        msg.header.stamp = self.stamp()
        msg.voltage = vbat_mv / 1000.0
        msg.current = -current_ma / 1000.0           # sensor_msgs: negative while discharging
        msg.charge = remain_mah / 1000.0
        msg.percentage = soc / 100.0
        msg.present = vbat_mv > 0
        msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIPO
        msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        self.pub.publish(msg)

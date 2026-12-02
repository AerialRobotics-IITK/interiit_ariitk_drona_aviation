"""Plugin base class."""
from rclpy.callback_groups import ReentrantCallbackGroup


class Plugin:
    name = "base"

    def __init__(self, node):
        self.node = node
        self.fcu = node.fcu
        self.log = node.get_logger()
        self.cb_group = ReentrantCallbackGroup()

    def poll(self, cmd, rate_hz):
        """Request an MSP message periodically (replies arrive via fcu.on handlers)."""
        def tick():
            if self.fcu.connected:
                self.fcu.send(cmd)
        return self.node.create_timer(1.0 / rate_hz, tick, callback_group=self.cb_group)

    def stamp(self):
        return self.node.get_clock().now().to_msg()

    def on_connect(self):
        pass

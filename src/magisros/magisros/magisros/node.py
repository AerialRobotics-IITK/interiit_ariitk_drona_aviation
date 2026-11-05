"""magisros_node: MAVROS-like ROS 2 interface to a MagisV2 flight controller over MSP.

One node per vehicle. Works unchanged against a real Pluto (tcp://192.168.4.1:23)
and against MagisV2 SITL (tcp://127.0.0.1:5761+10*N).

RC arbitration (the firmware is flown through sticks, like the Pluto app):
  * the node streams MSP_SET_RAW_RC at rc_rate from its own thread;
  * aux channels hold arm state and modes (command plugin);
  * stick sources (rc/override, setpoint_velocity, takeoff climb) each set
    roll/pitch/throttle/yaw with a timestamp; the newest fresh one wins;
  * pluto_compat can take over all 8 channels (existing PlutoMsg teleop).
"""
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from . import msp
from .fcu import FcuLink
from .rc import AUX1_NEUTRAL, AUX2_DEV_OFF, AUX3_ALTHOLD, AUX4_DISARMED, NEUTRAL, THROTTLE_LOW
from .plugins import PLUGINS



class MagisRosNode(Node):
    def __init__(self):
        super().__init__("magisros")
        self.declare_parameter("fcu_url", "tcp://127.0.0.1:5761")
        self.declare_parameter("plugin_allowlist", ["sys_status", "imu", "altitude", "battery", "rc_io",
                                                    "command", "setpoint_velocity", "pluto_compat"])
        self.declare_parameter("rc_rate", 50.0)
        self.declare_parameter("rc_override_timeout", 0.5)
        self.declare_parameter("frame_id", "base_link")

        self.frame_id = self.get_parameter("frame_id").value
        self.rc_timeout = float(self.get_parameter("rc_override_timeout").value)

        # vehicle state shared between plugins
        self.state_lock = threading.Lock()
        self.armed = False
        self.altitude = None          # firmware estimate, m
        self.aux = [AUX1_NEUTRAL, AUX2_DEV_OFF, AUX3_ALTHOLD, AUX4_DISARMED]
        self._sticks = {}             # source -> (t, [roll, pitch, throttle, yaw])
        self._full = None             # (t, [8 channels]) from pluto_compat
        self._force_low_until = 0.0   # arming: hold throttle low
        self.last_rc = [NEUTRAL, NEUTRAL, THROTTLE_LOW, NEUTRAL] + self.aux

        url = self.get_parameter("fcu_url").value
        self.fcu = FcuLink(url, self.get_logger(), on_connect=self._on_connect)

        self.plugins = []
        for name in self.get_parameter("plugin_allowlist").value:
            cls = PLUGINS.get(name)
            if cls is None:
                self.get_logger().warn("unknown plugin '%s'" % name)
                continue
            try:
                self.plugins.append(cls(self))
            except ImportError as e:
                self.get_logger().warn("plugin '%s' disabled: %s" % (name, e))
        self.get_logger().info("fcu_url %s, plugins: %s" % (url, ", ".join(p.name for p in self.plugins)))

        self._rc_stop = threading.Event()
        self._rc_thread = threading.Thread(target=self._rc_loop, name="rc_stream", daemon=True)
        self.fcu.start()
        self._rc_thread.start()

    # ---- RC arbitration -------------------------------------------------------
    def set_sticks(self, source, roll=NEUTRAL, pitch=NEUTRAL, throttle=None, yaw=NEUTRAL):
        """Stick command from a source; throttle None = mode default (hold / low)."""
        with self.state_lock:
            self._sticks[source] = (time.monotonic(), [roll, pitch, throttle, yaw])

    def release_sticks(self, source):
        with self.state_lock:
            self._sticks.pop(source, None)

    def set_full_override(self, channels):
        with self.state_lock:
            self._full = (time.monotonic(), list(channels))

    def set_aux(self, index, value):
        with self.state_lock:
            self.aux[index] = value

    def force_throttle_low(self, seconds):
        with self.state_lock:
            self._force_low_until = time.monotonic() + seconds

    def compute_rc(self):
        now = time.monotonic()
        with self.state_lock:
            if self._full:
                if now - self._full[0] < self.rc_timeout:
                    return list(self._full[1])
                # The full override (pluto_compat drone_command) went quiet: keep its AUX
                # switches (arm, alt hold, modes) and fall back to centred sticks, so an armed
                # drone holds altitude instead of disarming (and dropping) on a stalled stream.
                self.aux = [int(v) for v in self._full[1][4:8]]
                self._full = None
                self.get_logger().warn("drone_command stream stopped: keeping its arm/mode switches, sticks centred (holding)")
            fresh = [(t, s) for t, s in self._sticks.values() if now - t < self.rc_timeout]
            roll, pitch, throttle, yaw = max(fresh)[1] if fresh else [NEUTRAL, NEUTRAL, None, NEUTRAL]
            armed_cmd = self.aux[3] >= 1300
            althold = self.aux[2] >= 1300
            if throttle is None:
                throttle = NEUTRAL if (armed_cmd and althold and self.armed) else THROTTLE_LOW
            if now < self._force_low_until or not armed_cmd:
                throttle = THROTTLE_LOW
            return [roll, pitch, throttle, yaw] + list(self.aux)

    def _rc_loop(self):
        period = 1.0 / float(self.get_parameter("rc_rate").value)
        nxt = time.monotonic()
        while not self._rc_stop.is_set():
            rc = self.compute_rc()
            self.last_rc = rc
            if self.fcu.connected:
                self.fcu.send_raw(msp.encode_rc(rc))
            nxt += period
            delay = nxt - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                nxt = time.monotonic()

    def _on_connect(self):
        for p in self.plugins:
            p.on_connect()

    def destroy_node(self):
        self._rc_stop.set()
        self.fcu.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MagisRosNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

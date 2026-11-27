"""magisros_node: MAVROS-like ROS 2 interface to a MagisV2 flight controller over MSP.

One node per vehicle. Works unchanged against a real Pluto (tcp://192.168.4.1:23)
and against MagisV2 SITL (tcp://127.0.0.1:5761+10*N).

RC arbitration (the firmware is flown through sticks, like the Pluto app):
  * the node streams MSP_SET_RAW_RC at rc_rate from its own thread;
  * aux channels hold modes (command plugin); AUX4 (arm) is owned by the arm latch;
  * stick sources (rc/override, takeoff climb) each set roll/pitch/throttle/yaw
    with a timestamp; the newest fresh one wins;
  * pluto_compat: drone_command (custom_msgs/PlutoMsg) sets all 8 channels and, like
    plutonode, is held until the next one; a newer stick source takes the sticks only.

Safety interlock (arming is a hard switch):
  * `arm_enabled` is a latch, false at node start. Only request_arm(True) (services
    arm / cmd/arming, or drone_command aux4 when allow_msg_arming) sets it.
  * compute_rc() is the single place where the 8 channels sent to the FCU are
    finished; it forces AUX4 from the latch, so no caller can arm around it.
  * The latch is cleared on /arm false, when the FCU disarms by itself, when the FCU
    link drops and at start-up.
  * take-off, land and arm share one state machine: request_arm, request_takeoff,
    request_land. The firmware's own MSP take-off command is never sent.

Take-off hand-off: take_off only lifts the drone off the ground (liftoff_height, ALTHOLD climb). How far it has climbed is read
from odom z (liftoff_source odom, default; the firmware altitude is a barometer and unusable indoors) or from the firmware altitude (fc).
The pose from `odom` is recorded when the service is called; when lift-off is reached one
`cmd_pos` (x0, y0, z0 + altitude, yaw0) is published for the magis_control controller, which
climbs the rest of the way and holds the position, so the drone does not drift.
"""
import math
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from . import msp
from .fcu import FcuLink
from .rc import AUX1_NEUTRAL, AUX2_DEV_OFF, AUX3_ALTHOLD, AUX4_ARMED, AUX4_DISARMED, NEUTRAL, THROTTLE_LOW
from .plugins import PLUGINS

# flight states (derived from FCU telemetry plus the node's own phase)
DISARMED = "DISARMED"
ARMED_ON_GROUND = "ARMED_ON_GROUND"
TAKING_OFF = "TAKING_OFF"
FLYING = "FLYING"
LANDING = "LANDING"

# plugins loaded by default. pluto_compat (drone_command, the plutonode interface) is NOT in it:
# fly with the arm / take_off / land services and rpty. Add it with plugin_allowlist or
# PLUGINS=... (make drones); `ros2 run magisros plutonode` always includes it.
DEFAULT_PLUGINS = ["sys_status", "imu", "altitude", "battery", "rc_io", "command"]
PLUTONODE_PLUGINS = DEFAULT_PLUGINS + ["pluto_compat"]

GROUND_ALT = 0.15      # m: below this the firmware altitude estimate means "on the ground"
                       # (same threshold the land watchdog has always used)


class MagisRosNode(Node):
    def __init__(self, name="magisros", default_fcu_url="tcp://127.0.0.1:5761", default_plugins=None):
        super().__init__(name)
        self.declare_parameter("fcu_url", default_fcu_url)
        self.declare_parameter("plugin_allowlist", list(default_plugins or DEFAULT_PLUGINS))
        self.declare_parameter("rc_rate", 50.0)
        self.declare_parameter("rc_override_timeout", 0.5)
        self.declare_parameter("frame_id", "base_link")
        # pluto_ros2_package compatibility (plugin pluto_compat)
        self.declare_parameter("pluto_latch", True)     # hold the last drone_command, like plutonode
        self.pluto_latch = bool(self.get_parameter("pluto_latch").value)
        # arm / take-off / land (see request_arm, request_takeoff, request_land)
        self.declare_parameter("allow_msg_arming", False)           # True: drone_command rc_aux4 1500 arms (old behaviour)
        self.declare_parameter("default_takeoff_altitude", 1.0)     # m, used by command_type 1 and altitude 0 of cmd/takeoff
        self.declare_parameter("takeoff_alt_min", 0.2)              # m
        self.declare_parameter("takeoff_alt_max", 2.5)              # m
        self.declare_parameter("arm_timeout", 2.0)                  # s to wait for the FCU to confirm arm / disarm
        self.declare_parameter("takeoff_climb_rate", 0.4)           # m/s
        self.declare_parameter("liftoff_height", 0.10)              # m: take_off climbs this far itself, then cmd_pos takes over
                                                                    # (must be above GROUND_ALT)
        self.declare_parameter("odom_timeout", 0.3)                 # s: odom older than this is not fresh
        # where the lift-off height comes from: odom (the mocap / EKF z of /droneK/odom: the trustworthy height) or fc (the firmware
        # altitude, barometer + accelerometer: it drops by ~0.8 m when the motors idle and cannot be used indoors)
        self.declare_parameter("liftoff_source", "odom")            # odom | fc
        self.declare_parameter("liftoff_tolerance", 0.02)           # m: lift-off is done at odom z >= z0 + liftoff_height - this
        self.declare_parameter("liftoff_odom_lost", 1.0)            # s: odom lost this long during the lift-off aborts it (no cmd_pos)
        self.declare_parameter("flying_height", 0.10)               # m above the floor (odom z - z at disarm): "already flying" (odom source)

        self.frame_id = self.get_parameter("frame_id").value
        self.rc_timeout = float(self.get_parameter("rc_override_timeout").value)
        self.allow_msg_arming = bool(self.get_parameter("allow_msg_arming").value)

        ns = self.get_namespace().rstrip("/")
        self.ns_prefix = ns                              # "/drone1", or "" without a namespace
        self.tag = ns.strip("/") or self.get_name()      # log prefix: swarm logs stay readable

        # vehicle state shared between plugins and threads: everything below is guarded by state_lock
        self.state_lock = threading.Lock()
        self.armed = False            # FCU reports armed (MSP_STATUS, sys_status plugin)
        self.ok_to_arm = None         # None until the first MSP_STATUS
        self.arm_blockers = []        # why ok_to_arm is false, from MSP_STATUS flags
        self.altitude = None          # firmware estimate, m (same source the take-off climb uses)
        self.arm_enabled = False      # THE LATCH: false at start, AUX4 is forced to 1000 while false
        self._phase = None            # None (idle), TAKING_OFF or LANDING
        self._motion_gen = 0          # bumped to cancel a running climb / land watchdog
        self.aux = [AUX1_NEUTRAL, AUX2_DEV_OFF, AUX3_ALTHOLD, AUX4_DISARMED]
        self._sticks = {}             # source -> (t, [roll, pitch, throttle, yaw])
        self._full = None             # (t, [8 channels]) from pluto_compat
        self._force_low_until = 0.0   # arming: hold throttle low
        self.last_rc = [NEUTRAL, NEUTRAL, THROTTLE_LOW, NEUTRAL] + self.aux
        self.odom = None              # (t_monotonic, x, y, z, yaw) from `odom` (world ENU), for the take-off hand-off
        self.ground_z = None          # odom z while disarmed (the drone is on the floor): the reference of "flying" and of the lift-off
        self._log_lock = threading.Lock()     # guards the two log bookkeeping members below only
        self._warn_times = {}         # throttled log keys
        self._deprecated_warned = set()

        # take-off hand-off: world pose in, cmd_pos out (relative names: /droneK/odom, /droneK/cmd_pos)
        self.cmd_pos_pub = self.create_publisher(Twist, "cmd_pos", 10)
        self.create_subscription(Odometry, "odom", self._on_odom, 10)

        url = self.get_parameter("fcu_url").value
        self.fcu = FcuLink(url, self.get_logger(), on_connect=self._on_connect, on_disconnect=self._on_disconnect)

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
        self.get_logger().info("[%s] fcu_url %s, plugins: %s" % (self.tag, url, ", ".join(p.name for p in self.plugins)))
        self.get_logger().info("[%s] take-off: lift-off height read from %s, liftoff_height %.2f m, tolerance %.2f m (code: %s)" % (
            self.tag, "ODOM z" if str(self.get_parameter("liftoff_source").value) == "odom" else "the FIRMWARE altitude (barometer)",
            float(self.get_parameter("liftoff_height").value), float(self.get_parameter("liftoff_tolerance").value), __file__))

        self._rc_stop = threading.Event()
        self._rc_thread = threading.Thread(target=self._rc_loop, name="rc_stream", daemon=True)
        self.fcu.start()
        self._rc_thread.start()

    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        p = msg.pose.pose.position
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self.state_lock:
            self.odom = (time.monotonic(), p.x, p.y, p.z, yaw)
            if not self.armed:
                self.ground_z = p.z           # frozen from the moment of arming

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
        """AUX1..AUX3 (modes). AUX4 (arm) is owned by the arm latch and cannot be set here."""
        if index == 3:
            self.get_logger().warn("[%s] set_aux(3) ignored: AUX4 is driven by the arm latch" % self.tag)
            return
        with self.state_lock:
            self.aux[index] = value

    def force_throttle_low(self, seconds):
        with self.state_lock:
            self._force_low_until = time.monotonic() + seconds

    def _assemble_rc_locked(self, now, latch):
        """Sticks and switches from every source. NOT the final word on AUX4: see compute_rc."""
        aux = self.aux
        if self._full:
            t_full, full = self._full
            if self.pluto_latch or now - t_full < self.rc_timeout:
                # Pluto drone_command (pluto_compat). Like plutonode it is held until the
                # next one. A newer stick source (rc/override, takeoff climb) takes the
                # sticks; the Pluto command's AUX switches (modes) stay.
                newer = [(t, s) for t, s in self._sticks.values() if now - t < self.rc_timeout and t > t_full]
                if not newer:
                    return list(full)
                aux = [int(v) for v in full[4:8]]
            else:
                # pluto_latch false and the stream went quiet: keep its AUX switches and
                # centre the sticks, so an armed drone holds altitude instead of dropping.
                self.aux = [int(v) for v in full[4:8]]
                aux = self.aux
                self._full = None
                self.get_logger().warn("[%s] drone_command stream stopped: keeping its mode switches, sticks centred (holding)" % self.tag)
        fresh = [(t, s) for t, s in self._sticks.values() if now - t < self.rc_timeout]
        roll, pitch, throttle, yaw = max(fresh)[1] if fresh else [NEUTRAL, NEUTRAL, None, NEUTRAL]
        althold = aux[2] >= 1300
        if throttle is None:
            throttle = NEUTRAL if (latch and althold and self.armed) else THROTTLE_LOW
        if now < self._force_low_until or not latch:
            throttle = THROTTLE_LOW
        return [roll, pitch, throttle, yaw] + list(aux)

    def compute_rc(self):
        """The ONE place the 8 channels sent to the FCU are finished (the interlock).

        While the arm latch is false AUX4 is forced to 1000, whatever drone_command,
        rc/override, set_mode, the take-off climb or any other code path asked for. While it
        is true AUX4 is 1500 (a held drone_command cannot lower it: a drone_command with
        rc_aux4 1000 clears the latch when it arrives instead). The latch is read once per call.
        """
        now = time.monotonic()
        with self.state_lock:
            latch = self.arm_enabled
            rc = self._assemble_rc_locked(now, latch)
            rc[7] = AUX4_ARMED if latch else AUX4_DISARMED
            if now < self._force_low_until:
                rc[2] = THROTTLE_LOW        # arming needs throttle low, also with a held drone_command
            return rc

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

    # ---- arm latch and FCU events ----------------------------------------------
    def _set_latch_locked(self, value):
        self.arm_enabled = bool(value)
        v = AUX4_ARMED if value else AUX4_DISARMED
        self.aux[3] = v
        if self._full:
            self._full[1][7] = v

    def _cancel_motion_locked(self):
        """Stop a running climb / land watchdog and the climb sticks."""
        self._motion_gen += 1
        self._phase = None
        self._sticks.pop("takeoff", None)

    def on_fcu_state(self, fcu_armed):
        """sys_status: the FCU armed flag. A drop from armed to disarmed (land finished,
        failsafe, crash, kill switch) clears the latch and releases the ARM channel, also in
        a held drone_command, so the firmware cannot re-arm."""
        with self.state_lock:
            was = self.armed
            self.armed = bool(fcu_armed)
            dropped = was and not fcu_armed
            if dropped:
                self._set_latch_locked(False)
                self._cancel_motion_locked()
        if dropped:
            self.get_logger().info("[%s] FCU disarmed (land / failsafe / crash): arm latch cleared, ARM channel released" % self.tag)

    def fcu_lost(self):
        """FCU link lost (or never there): disarmed, latch cleared. /arm true is needed again."""
        with self.state_lock:
            was_latched = self.arm_enabled
            self.armed = False
            self._set_latch_locked(False)
            self._cancel_motion_locked()
        if was_latched:
            self.get_logger().warn("[%s] FCU link lost: arm latch cleared, call arm again after reconnect" % self.tag)

    def _on_disconnect(self):
        self.fcu_lost()

    def _on_connect(self):
        # a fresh link always starts disarmed (the latch is also cleared on disconnect)
        with self.state_lock:
            self._set_latch_locked(False)
            self._cancel_motion_locked()
        for p in self.plugins:
            p.on_connect()

    def arm_service_name(self):
        return "%s/arm" % self.ns_prefix

    def default_takeoff_altitude(self):
        return float(self.get_parameter("default_takeoff_altitude").value)

    # ---- logging helpers --------------------------------------------------------
    def warn_throttled(self, key, text, period=5.0):
        now = time.monotonic()
        with self._log_lock:        # not state_lock: this is called with state_lock held
            if now < self._warn_times.get(key, 0.0):
                return
            self._warn_times[key] = now + period
        self.get_logger().warn("[%s] %s" % (self.tag, text))

    def warn_deprecated(self, name, new):
        with self._log_lock:
            first = name not in self._deprecated_warned
            self._deprecated_warned.add(name)
        if first:
            self.get_logger().warn("[%s] %s is deprecated, use %s (same gate, it no longer arms by itself)" % (
                self.tag, name, new))

    def _result(self, source, op, ok, message):
        """Log every accepted or refused request. Message-driven callers (drone_command is
        streamed at 10 Hz and held) are throttled; service calls are logged every time."""
        text = "[%s] %s (%s): %s%s" % (self.tag, op, source, "accepted: " if ok else "REFUSED: ", message)
        if source == "service":
            if ok:
                self.get_logger().info(text)
            else:
                self.get_logger().warn(text)
        elif ok:
            self.get_logger().info(text)
        else:
            self.warn_throttled((op, message), text)
        return ok, message

    # ---- flight state -----------------------------------------------------------
    def _state_locked(self):
        if not self.armed:
            return DISARMED
        if self._phase == TAKING_OFF:
            return TAKING_OFF
        if self._phase == LANDING:
            return LANDING
        if self._flying_locked():
            return FLYING
        return ARMED_ON_GROUND

    def _odom_fresh_locked(self):
        return self.odom is not None and time.monotonic() - self.odom[0] <= float(self.get_parameter("odom_timeout").value)

    def _flying_locked(self):
        """In the air? With liftoff_source odom: odom z at least flying_height above the floor (z when it was disarmed); the firmware
        altitude (baro) is only the fallback when there is no fresh odom, because it reads +0.25 m on the floor after the motors stop."""
        if str(self.get_parameter("liftoff_source").value) == "odom" and self._odom_fresh_locked() and self.ground_z is not None:
            return self.odom[3] - self.ground_z >= float(self.get_parameter("flying_height").value)
        return self.altitude is not None and self.altitude >= GROUND_ALT

    def flight_state(self):
        with self.state_lock:
            if not self.fcu.connected:
                return DISARMED
            return self._state_locked()

    # ---- core functions: the only code that arms, takes off or lands -------------
    def request_msg_arm(self):
        """allow_msg_arming only: drone_command rc_aux4 1500 sets the latch (old behaviour)."""
        with self.state_lock:
            if not self.fcu.connected:
                return False, "FCU not connected"
            if self.arm_enabled:
                return True, "already armed"
            self._set_latch_locked(True)
            self._force_low_until = time.monotonic() + 1.0
            self._sticks.pop("takeoff", None)
        self.get_logger().info("[%s] arm via drone_command rc_aux4 (allow_msg_arming)" % self.tag)
        return True, "arm requested"

    def request_arm(self, value, source="service", wait=True):
        """arm true: close the safety switch; false: open it (kill switch, always obeyed).
        Returns (success, message)."""
        if not value:
            return self._disarm(source, wait)
        timeout = float(self.get_parameter("arm_timeout").value)
        with self.state_lock:
            if not self.fcu.connected:
                return self._result(source, "arm true", False, "FCU not connected")
            if self.armed and self.arm_enabled:
                return self._result(source, "arm true", True, "already armed")
            if self.ok_to_arm is None:
                return self._result(source, "arm true", False,
                                    "no FCU status yet (is the sys_status plugin running?)")
            if not self.armed and not self.ok_to_arm:
                why = ", ".join(self.arm_blockers) or "not level / still calibrating"
                return self._result(source, "arm true", False, "FCU not ready to arm: %s" % why)
            # arm: ARM switch on with throttle held low (the firmware arms on low throttle)
            self._sticks.pop("takeoff", None)
            self._force_low_until = time.monotonic() + 1.0
            self._set_latch_locked(True)
        if not wait:
            return self._result(source, "arm true", True, "arm requested")
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.state_lock:
                if self.armed and self.arm_enabled:
                    break
                if not self.arm_enabled:
                    return self._result(source, "arm true", False, "arming cancelled by a disarm request")
            self.fcu.send(msp.MSP_STATUS)       # do not depend on the executor to refresh the armed flag
            time.sleep(0.05)
        with self.state_lock:
            confirmed = self.armed and self.arm_enabled
            if not confirmed:
                self._set_latch_locked(False)
        if confirmed:
            return self._result(source, "arm true", True, "armed")
        return self._result(source, "arm true", False,
                            "arming refused by FCU (calibration not finished, not level, or low battery?); see state")

    def _disarm(self, source, wait):
        timeout = float(self.get_parameter("arm_timeout").value)
        with self.state_lock:
            connected = self.fcu.connected
            state = self._state_locked() if connected else DISARMED
            was_armed = self.armed
            self._set_latch_locked(False)           # AUX4 -> 1000 on the next RC frame
            self._cancel_motion_locked()
        if not connected:
            return self._result(source, "arm false", True, "FCU not connected: arm latch cleared")
        if not was_armed:
            return self._result(source, "arm false", True, "already disarmed")
        if state in (TAKING_OFF, FLYING, LANDING):
            self.get_logger().warn("[%s] DISARM while %s: motors will stop (kill switch)" % (self.tag, state))
        if not wait:
            return self._result(source, "arm false", True, "disarm requested")
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.state_lock:
                if not self.armed:
                    return self._result(source, "arm false", True, "disarmed")
            self.fcu.send(msp.MSP_STATUS)
            time.sleep(0.05)
        return self._result(source, "arm false", False, "disarm sent, but the FCU still reports armed")

    def request_takeoff(self, altitude, source="service"):
        """Climb to `altitude` metres above the take-off point (firmware altitude estimate)
        and hold. Refused unless the FCU reports armed and the arm latch is set."""
        op = "take_off"
        with self.state_lock:
            if not self.fcu.connected:
                return self._result(source, op, False, "FCU not connected")
            state = self._state_locked()
            if state == DISARMED or not self.arm_enabled:
                return self._result(source, op, False,
                                    "not armed, call %s first" % self.arm_service_name())
            if state == TAKING_OFF:
                return self._result(source, op, False, "take-off in progress")
            if state == FLYING:
                return self._result(source, op, False, "already flying")
            if state == LANDING:
                return self._result(source, op, False, "landing")
            lo = float(self.get_parameter("takeoff_alt_min").value)
            hi = float(self.get_parameter("takeoff_alt_max").value)
            try:
                height = float(altitude)
            except (TypeError, ValueError):
                height = float("nan")
            if not math.isfinite(height) or height <= 0.0:
                return self._result(source, op, False, "invalid altitude %r (must be a finite number > 0)" % (altitude,))
            if height < lo or height > hi:
                return self._result(source, op, False, "altitude %.2f m outside [%.2f, %.2f] m" % (height, lo, hi))
            aux3 = self._full[1][6] if self._full else self.aux[2]
            if aux3 < 1300:
                return self._result(source, op, False, "take-off needs ALTHOLD mode")
            use_odom = str(self.get_parameter("liftoff_source").value) == "odom"
            if not use_odom and self.altitude is None:
                return self._result(source, op, False, "no altitude estimate from the FCU yet (altitude plugin?)")
            # the hold position comes from odom: without fresh odom nothing could hold x/y
            odom_timeout = float(self.get_parameter("odom_timeout").value)
            if self.odom is None or time.monotonic() - self.odom[0] > odom_timeout:
                return self._result(source, op, False, "no fresh odom, cannot hold position (is drone_odom_publisher running?)")
            _, x0, y0, z0, yaw0 = self.odom
            hold = (x0, y0, z0 + height, yaw0)      # cmd_pos sent at lift-off (world frame, z from odom)
            # only the short lift-off is climbed here (firmware altitude hold, throttle stick), the controller does the rest.
            # How far it has climbed is read from odom z (liftoff_source odom, default) or from the firmware altitude (fc)
            lift = min(float(self.get_parameter("liftoff_height").value), height)
            tol = min(float(self.get_parameter("liftoff_tolerance").value), 0.5 * lift) if use_odom else 0.05
            target = (z0 + lift) if use_odom else (self.altitude + lift)
            rate = float(self.get_parameter("takeoff_climb_rate").value)
            self._phase = TAKING_OFF
            self._motion_gen += 1
            gen = self._motion_gen
        threading.Thread(target=self._climb_to, args=(target, rate, gen, hold, use_odom, tol), name="takeoff_climb", daemon=True).start()
        how = ("odom z %.3f m -> needs %.3f m (liftoff_source odom)" % (z0, target - tol)) if use_odom else (
            "firmware altitude %.2f m -> needs %.2f m (liftoff_source fc, barometer!)" % (self.altitude, target - tol))
        return self._result(source, op, True, "lifting off (%s), then cmd_pos to z=%.2f m" % (how, hold[2]))

    def _climb_to(self, target, rate, gen, hold, use_odom=False, tol=0.05, timeout=10.0):
        """Throttle stick up (a climb-rate request to the firmware altitude hold) until the lift-off height is reached, then ONE cmd_pos
        hands the drone to the controller. The height is odom z (use_odom: target = z0 + lift) or the firmware altitude. Nothing is
        sent when it is not reached within `timeout`, or when the odom is lost for liftoff_odom_lost seconds during the climb."""
        stick = int(1500 + 400 * max(0.15, min(rate, 1.2)))     # (rc-1500)/4 cm/s
        lost_limit = float(self.get_parameter("liftoff_odom_lost").value)
        end = time.monotonic() + timeout       # lift-off only, not the full climb
        reached = False
        lost_since = None
        reason = "timeout"
        while time.monotonic() < end:
            with self.state_lock:
                if gen != self._motion_gen or not self.armed or not self.arm_enabled:
                    return                  # cancelled (land, disarm, FCU lost): whoever did it cleaned up
                blind = False
                if use_odom:
                    if self._odom_fresh_locked():
                        lost_since = None
                        if self.odom[3] >= target - tol:
                            reached = True
                            break
                    else:
                        lost_since = lost_since or time.monotonic()
                        if time.monotonic() - lost_since > lost_limit:
                            reason = "odom lost"
                            break
                        blind = True
                else:
                    alt = self.altitude
                    if alt is not None and alt >= target - tol:
                        reached = True
                        break
                if blind:
                    self._sticks.pop("takeoff", None)      # no height feedback: centre the stick (altitude hold) until odom is back
                else:
                    # set under the lock, after the cancel check: a cancelled climb cannot leave a stale stick
                    self._sticks["takeoff"] = (time.monotonic(), [NEUTRAL, NEUTRAL, stick, NEUTRAL])
            time.sleep(0.05)
        with self.state_lock:
            if gen != self._motion_gen:
                return
            self._phase = None              # climb finished: FLYING is derived from the height
            self._sticks.pop("takeoff", None)      # stick centred: alt hold
            alt = self.altitude
            odom_z = self.odom[3] if self.odom else None
        if not reached:
            # no cmd_pos: the drone stays in the firmware altitude hold, as before
            if use_odom:
                self.get_logger().warn("[%s] take-off: lift-off %s (odom z %s, needed %.3f m), no cmd_pos sent, holding altitude" % (
                    self.tag, reason, "%.3f m" % odom_z if odom_z is not None else "unknown", target - tol))
            else:
                self.get_logger().warn("[%s] take-off: lift-off timeout at %.2f m, no cmd_pos sent, holding altitude" % (
                    self.tag, alt or 0.0))
            return
        # hand over to the controller: one cmd_pos (held by the controller), published outside state_lock
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.z = hold
        if self.cmd_pos_pub.get_subscription_count() == 0:
            self.get_logger().warn("[%s] take-off: nobody listens to cmd_pos (is the magis_control controller running?), "
                                   "hovering at lift-off height" % self.tag)
        self.cmd_pos_pub.publish(msg)
        self.get_logger().info("[%s] take-off: lift-off done at %s, cmd_pos x=%.2f y=%.2f z=%.2f yaw=%.2f" % (
            self.tag, ("z=%.3f m (odom)" % odom_z) if use_odom else ("%.2f m (firmware altitude)" % (alt or 0.0)),
            hold[0], hold[1], hold[2], hold[3]))

    def request_land(self, value=True, source="service"):
        """land true: the firmware LAND command (descends, touches down, disarms)."""
        op = "land"
        with self.state_lock:
            if not self.fcu.connected:
                return self._result(source, op, False, "FCU not connected")
            if not value:
                return self._result(source, op, True, "nothing to do")
            state = self._state_locked()
            if state == DISARMED:
                return self._result(source, op, False, "not armed")
            if state == LANDING:
                return self._result(source, op, True, "already landing")
            self._cancel_motion_locked()        # also aborts a running climb
            self._phase = LANDING
            gen = self._motion_gen
        if not self.fcu.send(msp.MSP_SET_COMMAND, bytes([msp.CMD_LAND, 0])):
            with self.state_lock:
                if gen == self._motion_gen:
                    self._phase = None
            return self._result(source, op, False, "FCU not connected")
        threading.Thread(target=self._land_watchdog, args=(gen,), name="land_watchdog", daemon=True).start()
        return self._result(source, op, True, "landing")

    def _land_watchdog(self, gen):
        """The firmware disarms after LAND; if it is still armed on the ground, disarm."""
        end = time.monotonic() + 40.0
        still_since = None
        while time.monotonic() < end:
            with self.state_lock:
                if gen != self._motion_gen or not self.armed:
                    return
                alt = self.altitude
            if alt is not None and alt < GROUND_ALT:
                still_since = still_since or time.monotonic()
                if time.monotonic() - still_since > 4.0:
                    self.get_logger().info("[%s] land: on the ground but still armed, disarming" % self.tag)
                    self.request_arm(False, source="land_watchdog")
                    return
            else:
                still_since = None
            time.sleep(0.1)

    def destroy_node(self):
        self._rc_stop.set()
        self.fcu.stop()
        super().destroy_node()


def main(args=None, **node_kwargs):
    rclpy.init(args=args)
    node = MagisRosNode(**node_kwargs)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main_plutonode(args=None):
    """`ros2 run magisros plutonode`: a drop-in for pluto_ros2_package's plutonode.

    No namespace, connects to a Pluto in AP mode (tcp://192.168.4.1:23), listens to
    /drone_command and /drone_ap_command (pluto_index 0) and calls /pluto_service.
    The arm / take_off / land services are then /arm, /take_off and /land.
    """
    main(args, name="pluto_node", default_fcu_url="tcp://192.168.4.1:23", default_plugins=PLUTONODE_PLUGINS)


if __name__ == "__main__":
    main()

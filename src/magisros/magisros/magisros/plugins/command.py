"""arm, take_off, land (and the deprecated ~/cmd/arming, ~/cmd/takeoff, ~/cmd/land), ~/set_mode.

  arm       std_srvs/SetBool           data true = arm, false = disarm (kill switch, always obeyed)
  take_off  magisros_msgs/TakeOff      altitude m above the take-off point; refused unless armed.
                                       Publishes a cmd_pos at the take-off point AT ONCE: the magis_control
                                       controller holds x, y and yaw from the first moment (the drone goes
                                       straight up), while the take-off lifts it off (liftoff_height, the
                                       throttle only); then the controller climbs the rest of the way and
                                       holds x/y/z/yaw. The controller must be running.
  land      std_srvs/SetBool           data true = firmware LAND (descends, touches down, disarms)

The service names are relative: in namespace droneK they are /droneK/arm, /droneK/take_off and
/droneK/land; with `ros2 run magisros plutonode` (no namespace) /arm, /take_off and /land.

This plugin is only a ROS wrapper. The latch, the state machine and the MSP commands are the
node's request_arm / request_takeoff / request_land, which the drone_command path (pluto_compat)
uses too. Without this plugin the gate still holds: the drone cannot be armed except through
the allow_msg_arming parameter.
"""
from std_srvs.srv import SetBool

from magisros_msgs.srv import CommandBool, CommandTOL, SetMode, TakeOff

from ..rc import AUX2_DEV_OFF, AUX2_DEV_ON, AUX3_MANUAL
from .base import Plugin


class CommandPlugin(Plugin):
    name = "command"

    def __init__(self, node):
        super().__init__(node)
        g = self.cb_group
        node.create_service(SetBool, "arm", self._arm, callback_group=g)
        node.create_service(TakeOff, "take_off", self._take_off, callback_group=g)
        node.create_service(SetBool, "land", self._land, callback_group=g)
        # deprecated aliases: same core functions, same gate
        node.create_service(CommandBool, "~/cmd/arming", self._old_arming, callback_group=g)
        node.create_service(CommandTOL, "~/cmd/takeoff", self._old_takeoff, callback_group=g)
        node.create_service(CommandTOL, "~/cmd/land", self._old_land, callback_group=g)
        node.create_service(SetMode, "~/set_mode", self._set_mode, callback_group=g)

    # ---- services -------------------------------------------------------------
    def _arm(self, req, res):
        res.success, res.message = self.node.request_arm(bool(req.data))
        return res

    def _take_off(self, req, res):
        res.success, res.message = self.node.request_takeoff(req.altitude)
        return res

    def _land(self, req, res):
        res.success, res.message = self.node.request_land(bool(req.data))
        return res

    # ---- deprecated aliases -----------------------------------------------------
    def _old_arming(self, req, res):
        self.node.warn_deprecated("~/cmd/arming", "arm (std_srvs/SetBool)")
        res.success, res.message = self.node.request_arm(bool(req.value))
        return res

    def _old_takeoff(self, req, res):
        self.node.warn_deprecated("~/cmd/takeoff", "take_off (magisros_msgs/TakeOff)")
        altitude = req.altitude if req.altitude > 0 else self.node.default_takeoff_altitude()
        res.success, res.message = self.node.request_takeoff(altitude)
        return res

    def _old_land(self, req, res):
        self.node.warn_deprecated("~/cmd/land", "land (std_srvs/SetBool)")
        res.success, res.message = self.node.request_land(True)
        return res

    def _set_mode(self, req, res):
        mode = req.mode.upper()
        if mode == "ALTHOLD":
            self.node.request_althold()
        elif mode == "ANGLE":
            # In ANGLE the throttle stick is the motor power. On the ground (disarmed) it is just
            # set. In flight it is allowed only while a stick source (rpty) already sends a
            # throttle, and only as long as it keeps sending one: without it magisros goes back
            # to ALTHOLD with centred sticks (holds). Without that rule the motors dropped to idle,
            # the drone fell, and re-entering ALTHOLD after the impact surged it up in SITL.
            if self.node.armed or self.node.arm_enabled:
                res.success, res.message = self.node.request_manual_throttle()
                return res
            self.node.set_aux(2, AUX3_MANUAL)     # throttle then comes from rc/override
        elif mode == "DEV_ON":
            self.node.set_aux(1, AUX2_DEV_ON)
        elif mode == "DEV_OFF":
            self.node.set_aux(1, AUX2_DEV_OFF)
        else:
            res.success = False
            res.message = "unknown mode '%s' (ALTHOLD, ANGLE, DEV_ON, DEV_OFF; ACRO is not reachable in Rx_ESP)" % req.mode
            return res
        # set_mode never touches AUX4: it cannot arm
        res.success, res.message = True, "mode %s" % mode
        return res

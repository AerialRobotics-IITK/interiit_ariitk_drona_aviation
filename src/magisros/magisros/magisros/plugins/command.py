"""~/cmd/arming, ~/cmd/takeoff, ~/cmd/land, ~/set_mode.

Arming follows the Pluto sequence: ARM aux (AUX4) with throttle held low.
Takeoff is a guided climb: after arming, the firmware's alt hold is velocity
mode (stick offset from 1500 = (rc-1500)/4 cm/s), and it keeps the motors at
idle until the throttle goes above 1500 once (takeoff interlock in
applyMultirotorAltHold). The climb commands a vertical speed until the
firmware altitude reaches the target, then centres the stick (hold).
Land uses the firmware's own LAND command (descends, then disarms).
"""
import threading
import time

from magisros_msgs.srv import CommandBool, CommandTOL, SetMode

from .. import msp
from ..rc import AUX2_DEV_OFF, AUX2_DEV_ON, AUX3_ALTHOLD, AUX3_MANUAL, AUX4_ARMED, AUX4_DISARMED
from .base import Plugin


class CommandPlugin(Plugin):
    name = "command"

    def __init__(self, node):
        super().__init__(node)
        node.declare_parameter("takeoff_altitude", 1.0)
        node.declare_parameter("takeoff_climb_rate", 0.4)
        node.declare_parameter("arming_timeout", 5.0)
        g = self.cb_group
        node.create_service(CommandBool, "~/cmd/arming", self._arming, callback_group=g)
        node.create_service(CommandTOL, "~/cmd/takeoff", self._takeoff, callback_group=g)
        node.create_service(CommandTOL, "~/cmd/land", self._land, callback_group=g)
        node.create_service(SetMode, "~/set_mode", self._set_mode, callback_group=g)
        self._climb = None

    # ---- helpers --------------------------------------------------------------
    def _wait(self, predicate, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if predicate():
                return True
            time.sleep(0.05)
        return predicate()

    def arm(self):
        if not self.fcu.connected:
            return False, "FCU not connected"
        if self.node.armed:
            return True, "already armed"
        self.node.release_sticks("takeoff")
        self.node.force_throttle_low(1.0)
        self.node.set_aux(3, AUX4_ARMED)
        if self._wait(lambda: self.node.armed, float(self.node.get_parameter("arming_timeout").value)):
            return True, "armed"
        self.node.set_aux(3, AUX4_DISARMED)
        return False, "arming refused by FCU (calibration not finished, not level, or low battery?); see ~/state"

    def disarm(self):
        self.node.release_sticks("takeoff")
        self.node.set_aux(3, AUX4_DISARMED)
        if self._wait(lambda: not self.node.armed, 2.0):
            return True, "disarmed"
        return False, "FCU still reports armed"

    # ---- services -------------------------------------------------------------
    def _arming(self, req, res):
        res.success, res.message = self.arm() if req.value else self.disarm()
        return res

    def _takeoff(self, req, res):
        ok, why = self.arm()
        if not ok:
            res.success, res.message = False, why
            return res
        if self.node.aux[2] != AUX3_ALTHOLD:
            res.success, res.message = False, "takeoff needs ALTHOLD mode"
            return res
        height = req.altitude if req.altitude > 0 else float(self.node.get_parameter("takeoff_altitude").value)
        base = self.node.altitude if self.node.altitude is not None else 0.0
        target = base + height
        rate = float(self.node.get_parameter("takeoff_climb_rate").value)
        self._climb = threading.Thread(target=self._climb_to, args=(target, rate), daemon=True)
        self._climb.start()
        res.success, res.message = True, "climbing to %.2f m" % target
        return res

    def _climb_to(self, target, rate):
        stick = int(1500 + 400 * max(0.15, min(rate, 1.2)))     # (rc-1500)/4 cm/s
        end = time.monotonic() + 30.0
        while time.monotonic() < end and self.node.armed:
            alt = self.node.altitude
            if alt is not None and alt >= target - 0.05:
                break
            self.node.set_sticks("takeoff", throttle=stick)
            time.sleep(0.05)
        self.node.release_sticks("takeoff")     # stick centred: alt hold
        self.log.info("takeoff: holding at %.2f m" % (self.node.altitude or 0.0))

    def _land(self, req, res):
        self.node.release_sticks("takeoff")
        if not self.node.armed:
            res.success, res.message = False, "not armed"
            return res
        res.success = self.fcu.send(msp.MSP_SET_COMMAND, bytes([msp.CMD_LAND, 0]))
        res.message = "landing" if res.success else "FCU not connected"
        if res.success:
            threading.Thread(target=self._land_watchdog, daemon=True).start()
        return res

    def _land_watchdog(self):
        """The firmware disarms after LAND; if it is still armed on the ground, disarm."""
        end = time.monotonic() + 40.0
        still_since = None
        while time.monotonic() < end and self.node.armed:
            alt = self.node.altitude
            if alt is not None and alt < 0.15:
                still_since = still_since or time.monotonic()
                if time.monotonic() - still_since > 4.0:
                    self.log.info("land: on the ground but still armed, disarming")
                    self.disarm()
                    return
            else:
                still_since = None
            time.sleep(0.1)

    def _set_mode(self, req, res):
        mode = req.mode.upper()
        if mode == "ALTHOLD":
            self.node.set_aux(2, AUX3_ALTHOLD)
        elif mode == "ANGLE":
            # In ANGLE the throttle comes only from rc/override (low without one). Switching in
            # flight cuts the motors to idle: the drone falls, and re-entering ALTHOLD after
            # the impact surged it up several metres in SITL. Only allow it on the ground.
            if self.node.armed:
                res.success = False
                res.message = "ANGLE (manual throttle) can only be set while disarmed: land first"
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
        res.success, res.message = True, "mode %s" % mode
        return res

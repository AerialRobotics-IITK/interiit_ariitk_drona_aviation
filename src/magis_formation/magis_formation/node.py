"""ROS 2 node: formation from random starts (formation_makin.md section 13) for N drones.

One node for the whole swarm (centralised). Per drone /droneK it reads odom and magisros/state,
calls arm / take_off / land / controller/release, and gives the drone's magis_control controller
SETPOINTS only (this node closes no position loop), plus cmd_ref (the reference position and yaw,
used by magis_control only for its tracking-error topics and plots, never for control):

    moving:            cmd_vel = the ideal velocity of the min-jerk profile (no error term)
    holding/arriving:  cmd_pos = the point to hold (start, slot); the controller's position mode holds it

    planner.py (C++ plan) -> scheduler.py (who may start now) -> trajectory.py (min-jerk velocity)
                                         safety.py (pre-move re-check, freeze, geofence)

Per-drone scheduling (scheduler.py): a drone whose path clashes with another waits until that drone
has ARRIVED (inside tol_goal for t_settle, checked on odom); drones that do not clash fly together.

Mission: every drone ready -> plan on the ground (refuse early) -> ~/start (or auto_start) -> arm
and take off (together, or one by one) straight up to h -> re-plan from the real airborne positions (one straight
line per drone to its slot, all at h) -> fly phase by phase,
drone by drone (scheduler.py) -> hold the formation (land_at_end: land).
Faults: frozen > t_freeze_max -> re-plan (max_replans, then land all); a drone without odom for
t_lost, or outside the geofence -> it lands, the mission stops, everyone else holds. If this node
dies, magis_control brakes and holds each drone 0.5 s after the last cmd_vel.
Services: ~/start, ~/land_all (std_srvs/Trigger).
"""
import math
import os
import threading
import time

import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist
from magisros_msgs.msg import State
from magisros_msgs.srv import TakeOff
from nav_msgs.msg import Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import SetBool, Trigger

from . import formation, planner, safety
from .scheduler import MOVE, SETTLE, WAIT, PhaseScheduler
from .trajectory import Progress, WaveTrajectory

GROUND, TAKEOFF, AIR, LANDING, DOWN = "ground", "takeoff", "air", "landing", "down"

PLANNER_DEFAULTS = {"D": 0.20, "min_gap": 0.15, "e_loc": 0.02, "e_track": 0.06, "e_drift": 0.05, "e_z": 0.05,
                    "tol_goal": 0.10, "dz_safe": 0.10, "h": 1.0, "z_min": 0.5, "z_max": 2.3, "K_max": 30,
                    "alpha": 0.3, "W_max": 10, "ds": 0.05, "park_spots": 12, "park_radius": 2.0}


class Drone:
    """ROS I/O and state of one drone."""

    def __init__(self, node, name, group):
        self.name = name
        self.pos = None
        self.yaw = 0.0
        self.t_odom = None
        self.state = None
        self.mode = GROUND
        self.hold = None                     # cmd_pos point while airborne and not moving
        self.motion = None                   # Motion while flying a path (velocity setpoints)
        self._clock = node.get_clock()
        self.pub = node.create_publisher(Twist, "/%s/cmd_vel" % name, 10)
        self.pos_pub = node.create_publisher(Twist, "/%s/cmd_pos" % name, 10)
        # reference position + yaw for magis_control's tracking error / swarm_plot (not used for control)
        self.cmd_ref_pub = node.create_publisher(Twist, "/%s/cmd_ref" % name, 10)
        # desired trajectory (ideal position + the velocity setpoint sent), for trajectory_recorder / plots
        self.ref_pub = node.create_publisher(Odometry, "/%s/formation/reference" % name, 10)
        node.create_subscription(Odometry, "/%s/odom" % name, self._on_odom, 10, callback_group=group)
        node.create_subscription(State, "/%s/magisros/state" % name, self._on_state, 10, callback_group=group)
        self.arm = node.create_client(SetBool, "/%s/arm" % name, callback_group=group)
        self.take_off = node.create_client(TakeOff, "/%s/take_off" % name, callback_group=group)
        self.land = node.create_client(SetBool, "/%s/land" % name, callback_group=group)
        self.release = node.create_client(Trigger, "/%s/controller/release" % name, callback_group=group)

    def _on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.pos = (p.x, p.y, p.z)
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.t_odom = self._clock.now().nanoseconds * 1e-9

    def _on_state(self, m):
        self.state = m

    def publish_reference(self, stamp, ref, ff, moving, yaw_ref=0.0):
        """Desired position and velocity: /droneK/formation/reference (Odometry: pose = position,
        twist = velocity setpoint, child_frame_id 'wave' while moving / 'hold') for the recorder, and
        /droneK/cmd_ref (Twist: linear = position, angular.z = yaw) for magis_control's tracking error."""
        m = Odometry()
        m.header.stamp = stamp
        m.header.frame_id = "world"
        m.child_frame_id = "wave" if moving else "hold"
        p, v = m.pose.pose.position, m.twist.twist.linear
        p.x, p.y, p.z = (float(c) for c in ref)
        v.x, v.y, v.z = (float(c) for c in ff)
        m.pose.pose.orientation.w = 1.0
        self.ref_pub.publish(m)
        r = Twist()
        r.linear.x, r.linear.y, r.linear.z = (float(c) for c in ref)
        r.angular.z = float(yaw_ref)
        self.cmd_ref_pub.publish(r)

    def send_velocity(self, v, wz=0.0):
        """Velocity setpoint (world frame) for magis_control's velocity mode."""
        m = Twist()
        m.linear.x, m.linear.y, m.linear.z = (float(c) for c in v)
        m.angular.z = float(wz)
        self.pub.publish(m)

    def send_position(self, p, yaw):
        """Position setpoint for magis_control's position mode (it holds this point)."""
        m = Twist()
        m.linear.x, m.linear.y, m.linear.z = (float(c) for c in p)
        m.angular.z = float(yaw)
        self.pos_pub.publish(m)


class Motion:
    """One drone flying one path: min-jerk timing, progress (freeze ramp)."""

    def __init__(self, path, v_max, a_max, ramp):
        self.path = [tuple(q) for q in path]
        self.traj = WaveTrajectory({0: self.path}, v_max, a_max)
        self.progress = Progress(self.traj.T, ramp)

    def sample(self):
        """(ideal position, ideal velocity) now."""
        return self.traj.sample(0, self.progress.tau, self.progress.scale)


class Formation(Node):
    def __init__(self):
        super().__init__("formation")
        dp = self.declare_parameter
        self.names = list(dp("drones", ["drone1", "drone2", "drone3", "drone4"]).value)
        self.kind = dp("formation", "circle").value          # circle | line
        self.spacing = formation.SPACING                    # fixed: 0.40 m between neighbouring drones
        self.centre = (float(dp("centre_x", 0.0).value), float(dp("centre_y", 0.0).value))
        self.theta = float(dp("theta", 0.0).value)
        self.pp = {k: dp(k, v).value for k, v in PLANNER_DEFAULTS.items()}
        self.h = float(self.pp["h"])
        self.takeoff_h = self.h                              # take off to the formation height itself
        d_safe = float(self.pp["D"]) + float(self.pp["min_gap"])            # as in the planner
        self.sp = safety.SafetyParams(
            d_safe=d_safe, d_stop=float(dp("d_stop", 0.0).value) or 0.8 * d_safe,
            dz_layer=float(self.pp["dz_safe"]) + 2.0 * float(self.pp["e_z"]),
            tol_path=float(dp("tol_path", 0.30).value),
            fence=tuple(float(v) for v in dp("geofence", [-3.0, 3.0, -3.0, 3.0]).value),
            z_min=min(float(self.pp["z_min"]), self.takeoff_h) - 0.2, z_max=float(self.pp["z_max"]) + 0.2)
        self.speed = float(dp("speed", 0.25).value)          # peak speed of a move (m/s)
        self.accel = float(dp("accel", 0.25).value)          # peak acceleration of a move (m/s^2)
        self.ramp = float(dp("freeze_ramp", 0.6).value)      # s to slow a frozen carrot to a stop
        self.yaw_ref = float(dp("yaw", 0.0).value)
        self.tol_goal = float(self.pp["tol_goal"])
        self.t_settle = float(dp("t_settle", 1.0).value)
        self.arrive_timeout = float(dp("arrive_timeout", 15.0).value)   # s in SETTLE before re-planning
        self.t_lost = float(dp("t_lost", 0.3).value)
        self.t_freeze_max = float(dp("t_freeze_max", 5.0).value)
        self.max_replans = int(dp("max_replans", 3).value)
        self.auto_start = bool(dp("auto_start", False).value)
        self.land_at_end = bool(dp("land_at_end", False).value)
        self.takeoff_timeout = float(dp("takeoff_timeout", 30.0).value)
        self.takeoff_together = bool(dp("takeoff_together", True).value)   # False: one by one
        if not 0.2 <= self.takeoff_h <= 2.5:
            raise ValueError("h must be within the take_off limits 0.2..2.5 m")
        rate = float(dp("rate", 60.0).value)
        self.cli = dp("plan_cli", "").value or os.path.join(
            get_package_prefix("magis_formation"), "lib", "magis_formation", "plan_cli")
        if self.spacing < self.sp.d_safe + float(self.pp["ds"]) - 1e-9:   # the finished formation must be safe
            raise ValueError("formation spacing %.2f m < d_safe %.2f m + ds %.2f m: lower D / min_gap" % (
                self.spacing, self.sp.d_safe, float(self.pp["ds"])))
        self.slots = formation.slots(self.kind, len(self.names), self.centre, self.theta, self.h)
        radius = formation.circle_radius(len(self.names), self.spacing) if self.kind == "circle" else None

        group = ReentrantCallbackGroup()
        self.drones = [Drone(self, n, group) for n in self.names]
        self.lock = threading.RLock()
        self.freeze_reason = ""
        self.frozen_for = 0.0
        self.abort = threading.Event()
        self.started = threading.Event()
        self.status = "starting"
        self.t_last = None
        self.create_service(Trigger, "~/start", self._on_start, callback_group=group)
        self.create_service(Trigger, "~/land_all", self._on_land_all, callback_group=group)
        self.create_timer(1.0 / rate, self.tick, callback_group=group)
        self.get_logger().info(
            "%d drones, %s formation (spacing %.2f m%s) at (%.2f, %.2f), theta %.2f, h %.2f | "
            "d_safe %.2f, d_stop %.2f, "
            "dz_layer %.2f | move: peak %.2f m/s, %.2f m/s^2" % (
                len(self.names), self.kind, self.spacing, ", radius %.3f m" % radius if radius else "",
                self.centre[0], self.centre[1], self.theta, self.h,
                self.sp.d_safe, self.sp.d_stop, self.sp.dz_layer, self.speed, self.accel))
        threading.Thread(target=self._mission_guarded, name="mission", daemon=True).start()

    # ---- helpers -----------------------------------------------------------------------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def log(self, text, level="info"):
        # one call site per severity: Foxy's rclpy refuses to log different severities from one line
        lg = self.get_logger()
        if level == "error":
            lg.error(text)
        elif level == "warn":
            lg.warn(text)
        else:
            lg.info(text)

    def fresh(self, d):
        return d.pos is not None and d.t_odom is not None and self.now() - d.t_odom <= self.t_lost

    def call(self, client, req, timeout=15.0):
        if not client.wait_for_service(timeout_sec=5.0):
            return None
        fut = client.call_async(req)
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.02)
        return fut.result() if fut.done() else None

    def plan_from(self, starts):
        pl = planner.plan(self.cli, self.pp, starts, self.slots, self.centre)
        self.log("plan from %s\n%s" % (", ".join("%s (%.2f, %.2f, %.2f)" % ((n,) + tuple(s)) for n, s in zip(
            self.names, starts)), planner.describe(pl, self.names)))
        return pl

    # ---- services ----------------------------------------------------------------------------
    def _on_start(self, _req, res):
        self.started.set()
        res.success, res.message = True, "start requested (status: %s)" % self.status
        return res

    def _on_land_all(self, _req, res):
        threading.Thread(target=self.land_all, args=("land_all service",), daemon=True).start()
        res.success, res.message = True, "landing all drones one by one"
        return res

    # ---- control loop: every tick ----------------------------------------------------------------
    def tick(self):
        t = self.now()
        dt = 0.0 if self.t_last is None else min(max(t - self.t_last, 0.0), 0.2)
        self.t_last = t
        with self.lock:
            for i, d in enumerate(self.drones):
                if d.mode == AIR and not self.fresh(d):
                    self._emergency(i, "no odom for more than %.1f s" % self.t_lost)
                elif d.mode == AIR and not safety.in_fence(d.pos, self.sp):
                    self._emergency(i, "outside the geofence / height limits at (%.2f, %.2f, %.2f)" % d.pos)
            movers = {d.name: d for d in self.drones if d.mode == AIR and d.motion is not None}
            if movers:
                air = {d.name: d.pos for d in self.drones if d.mode == AIR and d.pos is not None}
                reason = safety.freeze_reason(air, movers, {n: d.motion.path for n, d in movers.items()},
                                              None, self.sp)
                if self.abort.is_set():
                    reason = reason or "mission stopped"
                if reason and reason != self.freeze_reason:
                    self.log("freeze: %s" % reason, "warn")
                elif self.freeze_reason and not reason:
                    self.log("resume")
                self.freeze_reason = reason
                self.frozen_for = self.frozen_for + dt if reason else 0.0
                for d in movers.values():
                    d.motion.progress.step(dt, go=not reason)
            else:
                self.freeze_reason, self.frozen_for = "", 0.0
            stamp = self.get_clock().now().to_msg()
            for d in self.drones:
                if d.mode != AIR or d.pos is None:
                    continue
                if d.motion is not None and d.motion.progress.finished:
                    d.hold = d.motion.path[-1]          # profile done: the controller holds the end point
                    d.motion = None
                if d.motion is not None:
                    ref, v = d.motion.sample()
                    d.send_velocity(v, 0.0)            # the ideal velocity, nothing else
                    d.publish_reference(stamp, ref, v, True, self.yaw_ref)
                else:
                    d.send_position(d.hold, self.yaw_ref)
                    d.publish_reference(stamp, d.hold, (0.0, 0.0, 0.0), False, self.yaw_ref)

    def _emergency(self, i, why):
        d = self.drones[i]
        self.log("EMERGENCY %s: %s -> it lands, mission stopped, everyone else holds" % (d.name, why), "error")
        self.abort.set()
        self._stop_wave()
        d.mode = LANDING
        threading.Thread(target=self.land_one, args=(i,), daemon=True).start()

    def _stop_wave(self):
        """Everyone airborne holds where it is now (cmd_pos at the current position)."""
        with self.lock:
            for d in self.drones:
                d.motion = None
                if d.mode == AIR and d.pos is not None:
                    d.hold = d.pos

    # ---- mission (own thread) ------------------------------------------------------------------
    def _mission_guarded(self):
        try:
            self.mission()
        except Exception as e:                   # never leave the drones without a decision
            self.log("mission failed: %r -> holding; call ~/land_all" % (e,), "error")
            self._stop_wave()

    def mission(self):
        self.status = "waiting for drones"
        self.log("waiting for odom and FCU state of every drone ...")
        while rclpy.ok() and not self.abort.is_set():
            missing = [d.name for d in self.drones
                       if not (self.fresh(d) and d.state is not None and d.state.connected and d.state.ok_to_arm)]
            if not missing:
                break
            self.get_logger().info("not ready: %s" % ", ".join(missing), throttle_duration_sec=5.0)
            time.sleep(0.2)

        pre = self.plan_from([(d.pos[0], d.pos[1], self.takeoff_h) for d in self.drones])   # refuse before flying
        if not pre.ok:
            self.status = "refused"
            self.log("REFUSED on the ground: %s. Reposition the drones or change the formation." % pre.reason, "error")
            return
        self.status = "planned, waiting for start"
        if not self.auto_start:
            self.log("plan ready: start with  ros2 service call /formation/start std_srvs/srv/Trigger")
            while not (self.started.is_set() or self.abort.is_set()):
                time.sleep(0.1)
        if self.abort.is_set():
            return

        self.status = "taking off"
        groups = [list(range(len(self.drones)))] if self.takeoff_together else [[i] for i in range(len(self.drones))]
        for group in groups:
            failed = self.takeoff(group)
            if failed:
                self.log("take-off of %s failed: landing everyone" % ", ".join(failed), "error")
                self.land_all("take-off failure")
                return

        replans = 0
        while not self.abort.is_set():
            pl = self.plan_from([d.pos for d in self.drones])
            if not pl.ok:
                self.log("REFUSED in the air: %s -> landing everyone one by one" % pl.reason, "error")
                self.land_all("refused in the air")
                return
            self.status = "flying the plan"
            result = self.execute(pl)
            if result == "done":
                break
            if result == "abort":
                return
            replans += 1
            if replans > self.max_replans:
                self.log("%d re-plans without success -> landing everyone" % self.max_replans, "error")
                self.land_all("too many re-plans")
                return
            self.log("re-planning from the current positions (%d/%d)" % (replans, self.max_replans), "warn")

        self.status = "formation complete"
        self.log("FORMATION COMPLETE: distance to slot " + ", ".join(
            "%s %.3f m" % (d.name, math.dist(d.pos, self.slots[k])) for d, k in zip(self.drones, pl.assign)))
        if self.land_at_end:
            time.sleep(3.0)
            self.land_all("land_at_end")

    def takeoff(self, group):
        """Arm and take off the drones of `group` together, straight up to takeoff_height.
        Returns the names that failed (empty list = all airborne and steady)."""
        start = {}
        for i in group:                          # arm + take_off requests, back to back
            d = self.drones[i]
            if not self.fresh(d):
                return [d.name]
            x0, y0, z0 = d.pos
            r = self.call(d.arm, SetBool.Request(data=True))
            if r is None or not r.success:
                self.log("arm %s refused: %s" % (d.name, r and r.message), "error")
                return [d.name]
            d.mode = TAKEOFF
            r = self.call(d.take_off, TakeOff.Request(altitude=float(self.takeoff_h - z0)))
            if r is None or not r.success:
                self.log("take_off %s refused: %s" % (d.name, r and r.message), "error")
                return [d.name]
            start[i] = (x0, y0)
        end, inside = time.monotonic() + self.takeoff_timeout, {}
        while start and time.monotonic() < end and not self.abort.is_set():
            for i, (x0, y0) in list(start.items()):
                d = self.drones[i]
                up = self.fresh(d) and abs(d.pos[2] - self.takeoff_h) < 0.10
                if up and math.hypot(d.pos[0] - x0, d.pos[1] - y0) < 0.2:
                    inside.setdefault(i, time.monotonic())
                    if time.monotonic() - inside[i] > 1.0:
                        with self.lock:
                            d.hold = (x0, y0, self.takeoff_h)
                            d.mode = AIR          # from now on this node streams its setpoints
                        self.log("%s airborne at (%.2f, %.2f, %.2f)" % ((d.name,) + d.pos))
                        del start[i]
                else:
                    inside.pop(i, None)
            time.sleep(0.05)
        return [self.drones[i].name for i in start]

    def execute(self, pl):
        """Fly every phase of the plan, drone by drone. Returns 'done', 'replan' or 'abort'."""
        d_safe = self.sp.d_safe
        for ph in pl.phases:
            paths = list(ph.paths) + [[self.drones[k].hold or self.drones[k].pos]
                                      for k in range(len(ph.paths), len(self.drones))]
            sched = PhaseScheduler(paths, d_safe, d_safe, self.sp.dz_layer, float(self.pp["ds"]),
                                   int(self.pp["W_max"]), self.names)
            self.log("phase %s: %s" % (ph.name, sched.summary(self.names)))
            result = self.run_phase(sched)
            if result != "done":
                self._stop_wave()
                return result
        return "done"

    def run_phase(self, sched):
        """Start each drone when the scheduler allows it and its path is clear of everyone's REAL
        position; a drone counts as arrived when it stays inside tol_goal of its slot for t_settle."""
        inside, settle_t0, blocked_since, said = {}, {}, {}, {}
        while rclpy.ok():
            if self.abort.is_set():
                return "abort"
            now = time.monotonic()
            with self.lock:
                if self.frozen_for > self.t_freeze_max:
                    self.log("frozen for %.1f s (%s)" % (self.frozen_for, self.freeze_reason), "warn")
                    return "replan"
                for k, st in enumerate(sched.state):
                    d = self.drones[k]
                    if st == MOVE and d.motion is None:          # profile finished (tick)
                        sched.profile_done(k)
                        settle_t0[k] = now
                    elif st == SETTLE:
                        err = math.dist(d.pos, sched.paths[k][-1])
                        if err <= self.tol_goal:
                            inside.setdefault(k, now)
                            if now - inside[k] >= self.t_settle:
                                sched.arrived(k)
                                self.log("%s arrived (%.3f m from its point)" % (d.name, err))
                        else:
                            inside.pop(k, None)
                            if now - settle_t0[k] > self.arrive_timeout:
                                self.log("%s did not arrive within %.0f s (%.2f m away)" % (
                                    d.name, self.arrive_timeout, err), "warn")
                                return "replan"
                if sched.finished:
                    return "done"
                started = True
                while started:                      # start what may start; each start changes the rest
                    started = False
                    for k in sched.ready():
                        problem = self.real_check(k, sched)
                        if problem:
                            blocked_since.setdefault(k, now)
                            if said.get(k) != problem:
                                self.log("%s waits: %s" % (self.names[k], problem), "warn")
                                said[k] = problem
                            if now - blocked_since[k] > 5.0:
                                self.log("%s blocked for 5 s -> re-plan" % self.names[k], "warn")
                                return "replan"
                            continue
                        blocked_since.pop(k, None)
                        said.pop(k, None)
                        sched.start(k)
                        d = self.drones[k]
                        d.motion = Motion(sched.paths[k], self.speed, self.accel, self.ramp)
                        waiting = ["%s (%s)" % (self.names[j], sched.why_not(j)) for j, st in enumerate(sched.state)
                                   if st == WAIT and sched.why_not(j)]
                        self.log("%s starts (%.2f m, %.1f s)%s" % (
                            d.name, sched.length[k], d.motion.traj.T,
                            "; waiting: " + ", ".join(waiting) if waiting else ""))
                        started = True
                        break
            time.sleep(0.05)
        return "abort"

    def real_check(self, k, sched):
        """Section 13.2 on the real positions: drone k's path against every drone that is standing
        (not in MOVE / SETTLE: those are covered by the scheduler's path-vs-path check)."""
        others = {d.name: d.pos for j, d in enumerate(self.drones)
                  if j != k and d.pos is not None and d.mode in (AIR, TAKEOFF, LANDING)
                  and (j >= len(sched.state) or sched.state[j] not in (MOVE, SETTLE))}
        problems = safety.blocked({self.names[k]: sched.paths[k]}, others, self.sp)
        return "; ".join(problems)

    # ---- landing -------------------------------------------------------------------------------
    def land_one(self, i):
        d = self.drones[i]
        with self.lock:
            d.mode = LANDING                      # no more cmd_vel before the release
        self.call(d.release, Trigger.Request())
        r = self.call(d.land, SetBool.Request(data=True))
        self.log("land %s: %s" % (d.name, r and r.message))
        end = time.monotonic() + 40.0
        while time.monotonic() < end and d.state is not None and d.state.armed:
            time.sleep(0.1)
        d.mode = DOWN

    def land_all(self, why):
        self.abort.set()
        self._stop_wave()
        self.status = "landing all (%s)" % why
        order = sorted(range(len(self.drones)), key=lambda i: -math.dist(
            (self.drones[i].pos or (0.0, 0.0, 0.0))[:2], self.centre))
        for i in order:                           # outermost first, one by one
            if self.drones[i].mode in (AIR, TAKEOFF):
                self.land_one(i)
        self.status = "landed"
        self.log("all drones landed (%s)" % why)


def main(args=None):
    rclpy.init(args=args)
    node = Formation()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

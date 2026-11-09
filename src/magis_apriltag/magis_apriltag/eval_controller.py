"""eval_controller: closed-loop test of the position / velocity controller (magis_control) on the REAL firmware in Gazebo.

  ros2 run magis_apriltag eval_controller                       # (make test-controller)   odometry from Gazebo
  ros2 run magis_apriltag eval_controller --odom camera         # (make test-controller CAMERA=1)  odometry from the
                                                                  overhead camera + AprilTag pipeline
  ros2 run magis_apriltag eval_controller --control-args "max_tilt_deg:=8.0 vel_kp_xy:=1.5"      # try other gains

Starts the simulation (headless) with one drone and the controller, then flies, in this order:
  safety     setpoints are ignored while the drone is NOT armed (no stick output)
  take off   arm, take_off 1 m, hover
  cmd_pos    steps: +x, -x, +y, -y, a diagonal step (speed limit), z up / down, yaw up / down, yaw across +-pi (shortest way)
  cmd_vel    streamed velocity in x and in y; stop streaming: the stale command brakes and holds
  safety     the stick output never leaves the tilt limit; controller/release gives all sticks 0; land
and judges, from Gazebo's TRUTH (not from the odometry the controller sees): rise time, overshoot, settling time and
steady-state error of every step, the speed and drift of the velocity runs, with limits (THRESHOLDS below).
Writes controller_report.md / .json and controller_steps.png into the output folder; exit code 0 = everything passed.
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from magisros_msgs.msg import Rpty, State as FcuState
from magisros_msgs.srv import TakeOff
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import SetBool, Trigger

from magis_apriltag.controller_report import THRESHOLDS, _nan, markdown, plot, step_metrics, wrap
from magis_apriltag.eval_run import Procs, wait_ready

# ------------------------------------------------------------------------------------------------- the test node
class Tester(Node):
    def __init__(self, drone):
        super().__init__("controller_test", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.d = drone
        qos = QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        self.truth = None          # t, x, y, z, yaw, vx, vy, vz
        self.est = None            # x, y, z, yaw
        self.armed = False
        self.rec = None
        self.rpty_log = []         # (t, roll, pitch, throttle, yaw)
        self.rec_rpty = []
        self.create_subscription(Odometry, "/%s/gz/odom" % drone, self._on_truth, qos)
        self.create_subscription(Odometry, "/%s/odom" % drone, self._on_est, qos)
        self.create_subscription(Rpty, "/%s/rpty" % drone, self._on_rpty, 50)
        self.create_subscription(FcuState, "/%s/magisros/state" % drone, lambda m: setattr(self, "armed", bool(m.armed)), qos)
        self.pos = self.create_publisher(Twist, "/%s/cmd_pos" % drone, 10)
        self.vel = self.create_publisher(Twist, "/%s/cmd_vel" % drone, 10)
        self.cl_arm = self.create_client(SetBool, "/%s/arm" % drone)
        self.cl_takeoff = self.create_client(TakeOff, "/%s/take_off" % drone)
        self.cl_release = self.create_client(Trigger, "/%s/controller/release" % drone)
        self.cl_land = self.create_client(SetBool, "/%s/land" % drone)

    # ---- plumbing
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def _pose(m):
        q = m.pose.pose.orientation
        return (m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z,
                math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))

    def _on_truth(self, m):
        x, y, z, yaw = self._pose(m)
        v = m.twist.twist.linear
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.truth = (t, x, y, z, yaw, v.x, v.y, v.z)
        if self.rec is not None:
            e = self.est or (math.nan,) * 4
            self.rec.append(self.truth + e)

    def _on_est(self, m):
        self.est = self._pose(m)

    def _on_rpty(self, m):
        r = (self.now(), m.roll, m.pitch, m.throttle, m.yaw)
        self.rpty_log.append(r)
        if self.rec is not None:
            self.rec_rpty.append(r)

    def spin(self, secs=None, until=None, timeout=60.0):
        """Spin for `secs` of simulation time, or until `until()` is true (False after `timeout` s). Wall-time guard."""
        t0, w0 = self.now(), time.monotonic()
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)
            if until is not None and until():
                return True
            if secs is not None and self.now() - t0 >= secs:
                return True
            if secs is None and self.now() - t0 > timeout:
                return False
            if time.monotonic() - w0 > 6.0 * (secs or timeout) + 30.0:
                return False
        return False

    def call(self, client, req, timeout=15.0):
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        fut = client.call_async(req)
        self.spin(until=fut.done, timeout=timeout)
        return fut.result() if fut.done() else None

    def rec_start(self):
        self.rec, self.rec_rpty = [], []

    def rec_stop(self):
        r = np.array(self.rec) if self.rec else np.zeros((0, 12))
        self.rec = None
        return r

    def say(self, m):
        print(m, flush=True)

    # ---- commands
    def cmd_pos(self, x, y, z, yaw):
        m = Twist()
        m.linear.x, m.linear.y, m.linear.z, m.angular.z = float(x), float(y), float(z), float(yaw)
        self.pos.publish(m)

    def cmd_vel(self, vx, vy, vz=0.0, wz=0.0):
        m = Twist()
        m.linear.x, m.linear.y, m.linear.z, m.angular.z = float(vx), float(vy), float(vz), float(wz)
        self.vel.publish(m)

    def hold_here(self, secs=3.0):
        """Hold the present position (estimate) and wait until the drone has settled."""
        e = self.est
        self.cmd_pos(e[0], e[1], e[2], e[3])
        self.spin(secs)

    # ---- scenarios
    def step(self, name, dx=0.0, dy=0.0, dz=0.0, dyaw=0.0, secs=9.0, kind="xy"):
        """cmd_pos step from the present estimate; response measured on the truth along the step."""
        e0, k = self.est, self.truth
        t0 = self.now()
        self.rec_start()
        self.cmd_pos(e0[0] + dx, e0[1] + dy, e0[2] + dz, wrap(e0[3] + dyaw))
        self.spin(secs)
        r = self.rec_stop()
        t = r[:, 0] - t0
        keep = t >= 0
        r, t = r[keep], t[keep]
        res = {"name": name, "kind": kind, "t": t, "target": None, "checks": []}
        if kind == "xy":
            d = math.hypot(dx, dy)
            u = np.array([dx, dy]) / d
            along = (r[:, 1] - k[1]) * u[0] + (r[:, 2] - k[2]) * u[1]
            side = -(r[:, 1] - k[1]) * u[1] + (r[:, 2] - k[2]) * u[0]
            m = step_metrics(t, along, d, THRESHOLDS["settle_band_xy_m"])
            res.update(y=along, target=d, offaxis=float(np.abs(side).max()),
                       speed=float(np.hypot(r[:, 5], r[:, 6]).max()))
            ch = [("rise 90 %", m["rise_s"], THRESHOLDS["rise_xy_s"], "s"), ("overshoot", m["overshoot"], THRESHOLDS["overshoot_xy_m"], "m"),
                  ("settling (+-%.0f cm)" % (100 * THRESHOLDS["settle_band_xy_m"]), m["settle_s"], THRESHOLDS["settle_xy_s"], "s"), ("steady error", abs(m["final_err"]), THRESHOLDS["final_xy_m"], "m"),
                  ("sideways deviation", res["offaxis"], THRESHOLDS["offaxis_m"], "m")]
        elif kind == "z":
            y = r[:, 3] - k[3]
            m = step_metrics(t, y, dz, 0.05)     # z: the controller ignores errors below 3 cm on purpose (z_hold_deadband)
            res.update(y=y, target=dz)
            ch = [("rise 90 %", m["rise_s"], THRESHOLDS["rise_z_s"], "s"), ("overshoot", m["overshoot"], THRESHOLDS["overshoot_z_m"], "m"),
                  ("settling (+-5 cm)", m["settle_s"], THRESHOLDS["settle_z_s"], "s"), ("steady error", abs(m["final_err"]), THRESHOLDS["final_z_m"], "m")]
        else:                                                                    # yaw
            yaw = np.unwrap(r[:, 4])
            y = yaw - yaw[0]
            m = step_metrics(t, y, dyaw, 0.05)
            res.update(y=y, target=dyaw)
            ch = [("rise 90 %", m["rise_s"], THRESHOLDS["rise_yaw_s"], "s"), ("overshoot", m["overshoot"], THRESHOLDS["overshoot_yaw_rad"], "rad"),
                  ("settling (+-0.05 rad)", m["settle_s"], THRESHOLDS["settle_yaw_s"], "s"), ("steady error", abs(m["final_err"]), THRESHOLDS["final_yaw_rad"], "rad")]
        res["metrics"] = m
        res["checks"] = [(n, v, lim, u_, (not _nan(v)) and v <= lim) for n, v, lim, u_ in ch]
        if kind == "xy" and res["speed"] > 0:
            res["checks"].append(("peak speed (cap x %.2f)" % THRESHOLDS["speed_cap_factor"], res["speed"], 1.0 * THRESHOLDS["speed_cap_factor"], "m/s", res["speed"] <= THRESHOLDS["speed_cap_factor"]))
        return res

    def yaw_wrap(self, name, secs=8.0):
        """Yaw across +-pi: from +3.0 rad to -3.0 rad is 0.28 rad the short way, not 6 rad."""
        self.cmd_pos(*self.est[:3], 3.0)
        self.spin(secs)
        k = self.truth
        self.rec_start()
        self.cmd_pos(*self.est[:3], -3.0)
        self.spin(secs)
        r = self.rec_stop()
        yaw = np.unwrap(r[:, 4])
        travelled = float(np.abs(np.diff(yaw)).sum())
        short = abs(wrap(-3.0 - k[4]))
        final = abs(wrap(r[-1, 4] - (-3.0)))
        res = {"name": name, "kind": "wrap", "t": r[:, 0] - r[0, 0], "y": yaw - yaw[0], "target": None,
               "metrics": {"travelled_rad": travelled, "short_way_rad": short, "final_err": final}}
        res["checks"] = [("rotation beyond the short way", travelled - short, THRESHOLDS["wrap_extra_rad"], "rad", travelled - short <= THRESHOLDS["wrap_extra_rad"]),
                         ("steady error", final, THRESHOLDS["final_yaw_rad"], "rad", final <= THRESHOLDS["final_yaw_rad"])]
        return res

    def vel_run(self, name, vx, vy, secs=3.5, hz=20.0):
        """Stream cmd_vel, then stop streaming: the controller must brake and hold (setpoint_timeout)."""
        k = self.truth
        v_cmd = math.hypot(vx, vy)
        self.rec_start()
        t0 = self.now()
        nxt = t0
        while self.now() - t0 < secs:
            if self.now() >= nxt:
                self.cmd_vel(vx, vy)
                nxt += 1.0 / hz
            rclpy.spin_once(self, timeout_sec=0.005)
        t_stop = self.now()
        self.spin(5.0)                                                      # no more commands: brake and hold
        r = self.rec_stop()
        t = r[:, 0] - t0
        run = (t > 1.5) & (t < secs)
        along = (r[:, 5] * vx + r[:, 6] * vy) / v_cmd
        mean_v = float(along[run].mean())
        dist_side = float(np.abs(((r[:, 1] - k[1]) * (-vy) + (r[:, 2] - k[2]) * vx) / v_cmd).max())
        dz = float(np.abs(r[:, 3] - k[3]).max())
        after = r[t > (t_stop - t0)]
        sp = np.hypot(after[:, 5], after[:, 6])
        ok_idx = np.where(sp < 0.05)[0]
        brake = float((after[ok_idx[0], 0] - t_stop)) if ok_idx.size else float("nan")
        stop_pos = after[ok_idx[0], 1:3] if ok_idx.size else after[-1, 1:3]
        dist_brake = float(math.hypot(stop_pos[0] - r[t > secs - 0.05][0, 1], stop_pos[1] - r[t > secs - 0.05][0, 2]))
        tail = after[after[:, 0] > after[-1, 0] - 2.0]
        drift = float(math.hypot(tail[-1, 1] - tail[0, 1], tail[-1, 2] - tail[0, 2]))
        res = {"name": name, "kind": "vel", "t": t, "y": along, "target": v_cmd, "t_stop": t_stop - t0,
               "metrics": {"mean_speed": mean_v, "brake_s": brake, "brake_distance_m": dist_brake}, "checks": []}
        res["checks"] = [("mean speed error", abs(mean_v - v_cmd), THRESHOLDS["speed_error_ms"], "m/s", abs(mean_v - v_cmd) <= THRESHOLDS["speed_error_ms"]),
                         ("sideways drift", dist_side, THRESHOLDS["vel_other_axes_m"], "m", dist_side <= THRESHOLDS["vel_other_axes_m"]),
                         ("altitude change", dz, THRESHOLDS["vel_z_m"], "m", dz <= THRESHOLDS["vel_z_m"]),
                         ("time to stop (<0.05 m/s) after the last command", brake, THRESHOLDS["brake_s"], "s", (not _nan(brake)) and brake <= THRESHOLDS["brake_s"]),
                         ("braking distance", dist_brake, THRESHOLDS["brake_distance_m"], "m", dist_brake <= THRESHOLDS["brake_distance_m"]),
                         ("drift while holding afterwards", drift, THRESHOLDS["hold_drift_m"], "m", drift <= THRESHOLDS["hold_drift_m"])]
        return res


# ------------------------------------------------------------------------------------------------- run + report
def run_scenarios(T):
    out = []
    # ---- safety before arming: setpoints must be ignored
    T.say("[1/4] safety: setpoints while NOT armed")
    T.spin(until=lambda: T.truth is not None and T.est is not None, timeout=30)
    n0 = len(T.rpty_log)
    for _ in range(10):
        T.cmd_pos(0.0, 0.0, 1.0, 0.0)
        T.cmd_vel(0.3, 0.0)
        T.spin(0.15)
    driven = [r for r in T.rpty_log[n0:] if any(v != 0 for v in r[1:])]
    out.append({"name": "setpoints ignored while disarmed", "kind": "safety", "checks": [
        ("rpty messages with a non-zero stick", float(len(driven)), 0.0, "", len(driven) == 0)]})
    # ---- take off
    T.say("[2/4] arm, take off 1 m")
    start = T.truth
    T.rec_start()
    r = T.call(T.cl_arm, SetBool.Request(data=True))
    ok_arm = bool(r and r.success)
    r = T.call(T.cl_takeoff, TakeOff.Request(altitude=1.0)) if ok_arm else None
    ok_to = bool(r and r.success)
    reached = T.spin(until=lambda: T.truth[3] > 0.9, timeout=25) if ok_to else False
    T.spin(3.0)
    climb = T.rec_stop()
    # straight up: take_off starts the position controller at once, holding the take-off point (magisros node.py)
    stray = float(np.hypot(climb[:, 1] - start[1], climb[:, 2] - start[2]).max()) if len(climb) else float("nan")
    out.append({"name": "arm and take off", "kind": "safety", "checks": [
        ("arm service succeeded", float(ok_arm), 1.0, "", ok_arm), ("take_off accepted", float(ok_to), 1.0, "", ok_to),
        ("reached 0.9 m within 25 s", float(reached), 1.0, "", reached),
        ("take-off goes straight up: largest stray from the start x, y", stray, THRESHOLDS["takeoff_stray_m"], "m",
         (not _nan(stray)) and stray <= THRESHOLDS["takeoff_stray_m"])]})
    if not (ok_arm and ok_to and reached):
        return out
    T.hold_here(6.0)          # the velocity integrator needs a few seconds to learn the drone's bias (accelerometer, wind)
    # ---- cmd_pos
    T.say("[3/4] cmd_pos steps")
    for nm, kw in (("step +x 0.5 m", dict(dx=0.5)), ("step -x 0.5 m", dict(dx=-0.5)), ("step +y 0.5 m", dict(dy=0.5)),
                   ("step -y 0.5 m", dict(dy=-0.5)), ("diagonal step 0.4 m, 0.4 m (speed limit)", dict(dx=0.4, dy=0.4)),
                   ("diagonal back", dict(dx=-0.4, dy=-0.4))):
        out.append(T.step(nm, kind="xy", **kw))
    out.append(T.step("z step +0.3 m", dz=0.3, kind="z"))
    out.append(T.step("z step -0.3 m", dz=-0.3, kind="z"))
    out.append(T.step("yaw step +0.6 rad", dyaw=0.6, kind="yaw"))
    out.append(T.step("yaw step -0.6 rad", dyaw=-0.6, kind="yaw"))
    out.append(T.yaw_wrap("yaw across +-pi (+3.0 -> -3.0 rad)"))
    T.cmd_pos(*T.est[:3], 0.0)
    T.spin(5.0)
    # ---- cmd_vel
    T.say("[4/4] cmd_vel, then the stale-command stop")
    out.append(T.vel_run("cmd_vel +x 0.25 m/s", 0.25, 0.0))
    T.hold_here(2.0)
    out.append(T.vel_run("cmd_vel -y 0.25 m/s", 0.0, -0.25))
    T.hold_here(2.0)
    # ---- stick limit over the whole flight, release, land
    flying = [r for r in T.rpty_log if any(v != 0 for v in r[1:])]
    dev = max([max(abs(r[1] - 1500), abs(r[2] - 1500)) for r in flying] or [0])
    rr = T.call(T.cl_release, Trigger.Request())
    T.spin(1.0)
    last = T.rpty_log[-1] if T.rpty_log else None
    released = bool(rr and rr.success and last and all(v == 0 for v in last[1:]))
    rl = T.call(T.cl_land, SetBool.Request(data=True))
    landed = T.spin(until=lambda: T.truth[3] < 0.1, timeout=40)
    out.append({"name": "safety and landing", "kind": "safety", "checks": [
        ("largest roll / pitch stick deviation over the flight", float(dev), float(THRESHOLDS["stick_limit_us"]), "us", dev <= THRESHOLDS["stick_limit_us"]),
        ("controller/release gives all sticks 0", float(released), 1.0, "", released),
        ("land accepted and landed", float(bool(rl and rl.success) and landed), 1.0, "", bool(rl and rl.success) and landed)]})
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--odom", default="gazebo", choices=["gazebo", "camera"], help="odometry the controller flies on")
    ap.add_argument("--detector", default="isaac", choices=["isaac", "cpu"], help="with --odom camera")
    ap.add_argument("--camera-height", type=float, default=4.0)
    ap.add_argument("--camera-res", default="1280x720x30")
    ap.add_argument("--control-args", default="", help="launch arguments of magis_control, e.g. 'max_tilt_deg:=8.0 vel_kp_xy:=1.5'")
    ap.add_argument("--no-drift", action="store_true", help="ideal drone (no sensor bias, no wind)")
    ap.add_argument("--ready-timeout", type=float, default=240.0)
    ap.add_argument("--out", default="")
    a = ap.parse_args(argv)
    out = os.path.expanduser(a.out) if a.out else os.path.expanduser("~/.magis/sitl/eval/controller-" + time.strftime("%Y%m%d-%H%M%S"))
    os.makedirs(out, exist_ok=True)
    sim = ["ros2", "launch", "magis_bringup", "sim.launch.py", "count:=1", "gui:=false",
           "odom_source:=" + ("apriltag" if a.odom == "camera" else "gazebo")]
    if a.odom == "camera":
        sim += ["detector:=" + a.detector, "camera_height:=%s" % a.camera_height, "camera_res:=" + a.camera_res]
    if a.no_drift:
        sim.append("drift:=false")
    procs = Procs(out)
    rclpy.init()
    results, ok = [], False
    try:
        print("controller test, odometry from %s -> %s" % (a.odom, out), flush=True)
        procs.start("sim", sim)
        if not wait_ready(["drone1"], a.ready_timeout, procs):
            raise SystemExit("the simulation did not come up within %.0f s (see %s/sim.log)" % (a.ready_timeout, out))
        procs.start("controller", ["ros2", "launch", "magis_control", "control.launch.py", "namespace:=drone1",
                                   "use_sim_time:=true"] + a.control_args.split())
        time.sleep(4.0)
        T = Tester("drone1")
        try:
            results = run_scenarios(T)
        finally:
            T.destroy_node()
    finally:
        procs.stop_all()
        if rclpy.ok():
            rclpy.shutdown()
    meta = {"odom": a.odom, "control_args": a.control_args or "default", "drift": "off" if a.no_drift else "on"}
    md = markdown(results, meta)
    with open(os.path.join(out, "controller_report.md"), "w") as f:
        f.write(md)
    with open(os.path.join(out, "controller_report.json"), "w") as f:
        json.dump([{"name": r["name"], "checks": [{"check": c[0], "value": None if _nan(c[1]) else c[1], "limit": c[2], "unit": c[3], "pass": bool(c[4])} for c in r["checks"]]} for r in results], f, indent=2)
    try:
        plot(results, os.path.join(out, "controller_steps.png"))
    except Exception as e:     # noqa: BLE001
        print("no graph: %s" % e)
    print()
    print(md)
    ok = bool(results) and all(c[4] for r in results for c in r["checks"])
    print("report: %s  (controller_report.md, controller_steps.png)" % out)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()

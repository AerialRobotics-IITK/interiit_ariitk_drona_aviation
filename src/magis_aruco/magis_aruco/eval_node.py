"""Compare the camera odometry with Gazebo ground truth (simulation only).

  /droneK/odom_filtered   (EKF output, predicted to "now")    vs    /droneK/gz/odom   (Gazebo truth at 100 Hz)

Truth is interpolated at the stamp of every estimate. Statistics count samples above
`min_z` (flight), and are also split into: on the ground (take-off), hovering (speed < 5 cm/s) and moving (> 15 cm/s). Availability is the share of
truth samples above min_z that had an estimate no older than `fresh_s`.

Prints a summary every `report_period` s, and on exit (Ctrl-C, or after `duration` s) writes
CSV + summary.txt + plot to out_dir and PASSes or FAILs against max_rmse_m / max_yaw_deg / min_availability:

  ros2 run magis_aruco aruco_eval_node --ros-args -p use_sim_time:=true -p drones:=[1]
"""
import bisect
import math
import os
import signal
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

from .geometry import wrap, yaw_from_quat
from .nodes_common import stamp_to_sec, SENSOR_QOS


def _q_yaw(q):
    return yaw_from_quat(q.x, q.y, q.z, q.w)


class EvalNode(Node):
    def __init__(self):
        super().__init__("aruco_eval")
        decl = self.declare_parameter
        decl("drones", [1])
        decl("est_topic", "/drone{k}/odom_filtered")
        decl("truth_topic", "/drone{k}/gz/odom")
        decl("min_z", 0.3)
        decl("fresh_s", 0.3)
        decl("duration", 0.0)
        decl("report_period", 10.0)
        decl("out_dir", "~/.magis/aruco_eval")
        decl("max_rmse_m", 0.06)
        decl("max_yaw_deg", 5.0)
        decl("min_availability", 0.5)
        decl("min_ground_availability", 0.5)
        decl("min_samples", 200)
        g = lambda n: self.get_parameter(n).value
        self.drones = [int(d) for d in g("drones")]
        self.min_z, self.fresh = float(g("min_z")), float(g("fresh_s"))
        self.limits = dict(rmse=float(g("max_rmse_m")), yaw=float(g("max_yaw_deg")), avail=float(g("min_availability")), ground=float(g("min_ground_availability")),
                           n=int(g("min_samples")))
        self.out_dir = os.path.expanduser(g("out_dir"))
        self.duration = float(g("duration"))
        self.truth = {d: ([], []) for d in self.drones}      # times, rows [x y z yaw]
        self.est = {d: [] for d in self.drones}              # (t, x, y, z, yaw)
        self.pending = {d: [] for d in self.drones}
        self.rows = {d: [] for d in self.drones}             # resolved: t, truth(4), est(4)
        self.est_times = {d: [] for d in self.drones}
        self.result = None
        for d in self.drones:
            self.create_subscription(Odometry, g("truth_topic").format(k=d), lambda m, d=d: self._on_truth(d, m), SENSOR_QOS)
            self.create_subscription(Odometry, g("est_topic").format(k=d), lambda m, d=d: self._on_est(d, m), 10)
        self.create_timer(0.5, self._resolve)
        self.create_timer(float(g("report_period")), self._report)
        self.t_start = None
        self.done = False
        self.create_timer(1.0, self._check_duration)
        self.get_logger().info("evaluating drones %s: odom_filtered vs gz/odom, min z %.2f m, out %s" % (
            self.drones, self.min_z, self.out_dir))

    def _now(self):
        return stamp_to_sec(self.get_clock().now().to_msg())

    def _on_truth(self, d, m):
        if self.t_start is None:
            self.t_start = self._now()
        p = m.pose.pose.position
        ts, rows = self.truth[d]
        ts.append(stamp_to_sec(m.header.stamp))
        rows.append((p.x, p.y, p.z, _q_yaw(m.pose.pose.orientation)))

    def _on_est(self, d, m):
        p = m.pose.pose.position
        t = stamp_to_sec(m.header.stamp)
        self.pending[d].append((t, p.x, p.y, p.z, _q_yaw(m.pose.pose.orientation)))
        self.est_times[d].append(t)

    def _truth_at(self, d, t):
        ts, rows = self.truth[d]
        i = bisect.bisect_left(ts, t)
        if i == 0 or i >= len(ts):
            return None
        t0, t1 = ts[i - 1], ts[i]
        a = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
        r0, r1 = rows[i - 1], rows[i]
        return [r0[k] + a * (r1[k] - r0[k]) for k in range(3)] + [r0[3] + a * float(wrap(r1[3] - r0[3]))]

    def _resolve(self):
        for d in self.drones:
            ts = self.truth[d][0]
            if not ts:
                continue
            keep = []
            for e in self.pending[d]:
                if e[0] > ts[-1]:
                    keep.append(e)
                    continue
                tr = self._truth_at(d, e[0])
                if tr is not None:
                    self.rows[d].append((e[0], *tr, *e[1:]))
            self.pending[d] = keep

    # ---- statistics ------------------------------------------------------------------
    GROUND_Z = 0.12      # base_link of a drone standing on the floor is at 9 mm
    STILL_V, MOVING_V = 0.05, 0.15

    def _speed(self, d, t):
        """Truth speed [m/s] at times t (central difference over 0.2 s)."""
        ts, rows = self.truth[d]
        T = np.asarray(ts)
        P = np.array([r[:3] for r in rows]).reshape(-1, 3)
        def at(x):
            return np.stack([np.interp(x, T, P[:, k]) for k in range(3)], axis=1)
        return np.linalg.norm(at(t + 0.1) - at(t - 0.1), axis=1) / 0.2

    @staticmethod
    def _summary(e, ey, has=None):
        out = dict(n=int(len(e)), avail=None if has is None else float(has.mean()) if len(has) else 0.0)
        if len(e):
            e3 = np.linalg.norm(e, axis=1)
            out.update(rmse=float(np.sqrt(np.mean(e3 ** 2))), p95=float(np.percentile(e3, 95)), max=float(e3.max()),
                       bias=[float(v) for v in e.mean(axis=0)], axis_rmse=[float(v) for v in np.sqrt(np.mean(e ** 2, axis=0))],
                       yaw_rmse=float(np.sqrt(np.mean(ey ** 2))), yaw_bias=float(np.mean(ey)))
        return out

    def timeline(self, d):
        """Per truth sample (100 Hz): time, z, speed, fresh estimate available?"""
        self._resolve()
        ts, trows = self.truth[d]
        if len(ts) < 3:
            return None
        T = np.array(ts)
        Z = np.array([x[2] for x in trows])
        V = self._speed(d, T)
        et = np.array(sorted(self.est_times[d]))
        if len(et):
            j = np.searchsorted(et, T, side="right") - 1
            has = (j >= 0) & (T - et[np.clip(j, 0, None)] <= self.fresh)
        else:
            has = np.zeros(len(T), bool)
        return T, Z, V, has

    def stats(self, d):
        """Statistics of one drone, overall in flight (z >= min_z) and split: ground, hovering, moving."""
        out = dict(drone=d, n=0, avail=0.0, n_truth_air=0)
        tl = self.timeline(d)
        r = np.array(self.rows[d], dtype=float).reshape(-1, 9)
        if tl is not None:
            T, Z, V, has = tl
            air = Z >= self.min_z
            out["n_truth_air"] = int(air.sum())
            out["avail"] = float(has[air].mean()) if air.any() else 0.0
            classes = dict(ground=Z < self.GROUND_Z, still=air & (V < self.STILL_V), moving=air & (V >= self.MOVING_V))
        else:
            classes = {}
        if len(r):
            e = r[:, 5:8] - r[:, 1:4]
            ey = np.degrees(wrap(r[:, 8] - r[:, 4]))
            if tl is not None:
                zr, vr = r[:, 3], self._speed(d, r[:, 0])
                rmask = dict(ground=zr < self.GROUND_Z, still=(zr >= self.min_z) & (vr < self.STILL_V),
                             moving=(zr >= self.min_z) & (vr >= self.MOVING_V))
            air_r = r[:, 3] >= self.min_z
            out.update(self._summary(e[air_r], ey[air_r]))
            out["avail"] = float(has[air].mean()) if tl is not None and air.any() else 0.0
            out["n"] = int(air_r.sum())
            for k, tm in classes.items():
                sm = self._summary(e[rmask[k]], ey[rmask[k]], has[tm])
                sm["n_truth"] = int(tm.sum())
                out[k] = sm
        else:
            for k, tm in classes.items():
                out[k] = dict(n=0, avail=float(has[tm].mean()) if tm.any() else 0.0, n_truth=int(tm.sum()))
        return out

    def verdict(self, s):
        if s["n"] < self.limits["n"]:
            return False, "only %d estimates in flight (need %d): the cameras never tracked the drone" % (s["n"], self.limits["n"])
        bad = []
        if s["rmse"] > self.limits["rmse"]:
            bad.append("position RMSE %.1f mm > %.0f mm" % (1e3 * s["rmse"], 1e3 * self.limits["rmse"]))
        if s["yaw_rmse"] > self.limits["yaw"]:
            bad.append("yaw RMSE %.1f deg > %.1f deg" % (s["yaw_rmse"], self.limits["yaw"]))
        if s["avail"] < self.limits["avail"]:
            bad.append("availability %.0f %% < %.0f %%" % (100 * s["avail"], 100 * self.limits["avail"]))
        g = s.get("ground")
        if g and g.get("n_truth", 0) >= 100 and g["avail"] < self.limits["ground"]:
            bad.append("on the ground the drone is tracked only %.0f %% of the time (< %.0f %%): take-off on camera odometry "
                       "would be refused" % (100 * g["avail"], 100 * self.limits["ground"]))
        return (not bad), "; ".join(bad) or "ok"

    def line(self, s):
        if not s["n"]:
            return "drone%d: no estimate yet (truth samples in flight: %d)" % (s["drone"], s["n_truth_air"])
        def part(name, c):
            if not c or not c.get("n_truth"):
                return None
            if not c["n"]:
                return "%s: never tracked (%d samples)" % (name, c["n_truth"])
            return "%s: tracked %.0f %%, RMSE %.1f mm, bias (%.1f, %.1f, %.1f)" % (
                name, 100 * c["avail"], 1e3 * c["rmse"], *[1e3 * v for v in c["bias"]])
        lines = ["drone%d: %d estimates in flight, availability %.0f %%, position RMSE %.1f mm (x %.1f y %.1f z %.1f), p95 %.1f mm, "
                 "max %.1f mm, bias (%.1f, %.1f, %.1f) mm, yaw RMSE %.2f deg (bias %.2f)" % (
                     s["drone"], s["n"], 100 * s["avail"], 1e3 * s["rmse"], *[1e3 * v for v in s["axis_rmse"]],
                     1e3 * s["p95"], 1e3 * s["max"], *[1e3 * v for v in s["bias"]], s["yaw_rmse"], s["yaw_bias"])]
        for k, name in (("ground", "on the ground"), ("still", "hovering"), ("moving", "moving")):
            t = part(name, s.get(k))
            if t:
                lines.append("   %s" % t)
        return "\n".join(lines)

    def _report(self):
        for d in self.drones:
            self.get_logger().info(self.line(self.stats(d)))

    def _check_duration(self):
        if self.duration > 0 and self.t_start is not None and self._now() - self.t_start >= self.duration:
            self.done = True

    # ---- end ---------------------------------------------------------------------------
    def finish(self):
        os.makedirs(self.out_dir, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        lines, ok_all = [], True
        for d in self.drones:
            s = self.stats(d)
            ok, why = self.verdict(s)
            ok_all &= ok
            lines.append(self.line(s))
            lines.append("drone%d: %s (%s)" % (d, "PASS" if ok else "FAIL", why))
            with open(os.path.join(self.out_dir, "drone%d_%s.csv" % (d, stamp)), "w") as f:
                f.write("t,truth_x,truth_y,truth_z,truth_yaw,est_x,est_y,est_z,est_yaw\n")
                for row in self.rows[d]:
                    f.write(",".join("%.6f" % v for v in row) + "\n")
            self._plot(d, stamp, s)
        text = "\n".join(lines)
        with open(os.path.join(self.out_dir, "summary_%s.txt" % stamp), "w") as f:
            f.write(text + "\n")
        print("\n=== ArUco odometry vs Gazebo truth ===\n" + text + "\nfiles: %s/*_%s.*\n" % (self.out_dir, stamp), flush=True)
        self.result = ok_all
        return ok_all

    def _plot(self, d, stamp, s):
        r = np.array(self.rows[d], dtype=float).reshape(-1, 9)
        tl = self.timeline(d)
        if len(r) < 2 or tl is None:
            return
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
        except Exception:
            return
        T, Z, V, has = tl
        t0 = T[0]
        t = r[:, 0] - t0
        e = r[:, 5:8] - r[:, 1:4]
        e3 = 1e3 * np.linalg.norm(e, axis=1)
        zr, vr = r[:, 3], self._speed(d, r[:, 0])
        fig, ax = plt.subplots(4, 1, figsize=(11, 11), sharex=True, gridspec_kw=dict(height_ratios=[2, 2, 1.3, 1.1]))

        def spans(a, mask, color, label, alpha=0.18):
            idx = np.flatnonzero(np.diff(np.r_[0, mask.astype(int), 0]))
            for k, (i0, i1) in enumerate(zip(idx[::2], idx[1::2])):
                a.axvspan(T[i0] - t0, T[min(i1, len(T)) - 1] - t0, color=color, alpha=alpha, lw=0, label=label if k == 0 else None)

        air = Z >= self.min_z
        phases = ((Z < self.GROUND_Z, "#3d7fd6", "on the ground"), (air & (V < self.STILL_V), "#1baf7a", "hovering"),
                  (air & (V >= self.MOVING_V), "#eda100", "moving"))
        for k, name in enumerate("xyz"):
            ax[0].plot(T - t0, [x[k] for x in self.truth[d][1]], color="C%d" % k, lw=1.2, label="Gazebo " + name)
            ax[0].plot(t, r[:, 5 + k], "--", color="C%d" % k, lw=0.9, label="camera " + name)
        ax[0].set_ylabel("position [m]")
        ax[0].legend(ncol=6, fontsize=7, loc="upper right")
        for mask, col, lab in phases:
            for a in ax[:3]:
                spans(a, mask, col, lab if a is ax[0] else None)
        for a in ax[:3]:
            spans(a, ~has, "#d62728", "no estimate" if a is ax[0] else None, alpha=0.3)
        ax[0].legend(ncol=5, fontsize=7, loc="upper left")
        ax[1].plot(t, e3, color="#2a78d6", lw=0.8)
        ax[1].set_ylabel("3-D position error [mm]")
        ax[1].set_ylim(0, max(60, np.percentile(e3, 99.5) * 1.2))
        ax[2].plot(t, np.degrees(wrap(r[:, 8] - r[:, 4])), color="#6a3d9a", lw=0.8)
        ax[2].set_ylabel("yaw error [deg]")
        ax[3].plot(T - t0, V, color="#555555", lw=0.8)
        ax[3].set_ylabel("Gazebo speed [m/s]")
        ax[3].set_xlabel("t [s]")
        for a in ax:
            a.grid(alpha=0.3)
        cl = [("ground", "on ground"), ("still", "hovering"), ("moving", "moving")]
        txt = "   |   ".join("%s: %s" % (nm, "n/a" if not s.get(k) or not s[k].get("n_truth") else (
            "never tracked" if not s[k]["n"] else "tracked %.0f%%, RMSE %.0f mm" % (100 * s[k]["avail"], 1e3 * s[k]["rmse"])))
            for k, nm in cl)
        fig.suptitle("drone%d: camera odometry vs Gazebo truth\n%s" % (d, txt), fontsize=10)
        fig.tight_layout(rect=(0, 0, 1, 0.95))
        fig.savefig(os.path.join(self.out_dir, "drone%d_%s.png" % (d, stamp)), dpi=110)
        plt.close(fig)


def main(args=None):
    rclpy.init(args=args)
    node = EvalNode()
    # background jobs of a shell ignore SIGINT: also end (and print the summary) on SIGTERM
    signal.signal(signal.SIGTERM, lambda *_: setattr(node, "done", True))
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    ok = node.finish()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()

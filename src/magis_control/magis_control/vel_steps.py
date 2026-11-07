"""Step test: stream a sequence of cmd_vel / cmd_pos legs and record the tracking error.

  ros2 run magis_control vel_steps --ros-args -r __ns:=/drone1 \\
      -p steps:="3,0,0,5; 0,3,0,5; 0,0,3,5" -p out_dir:=/tmp/vel_steps   [-p use_sim_time:=true]
  ros2 run magis_control vel_steps --ros-args -r __ns:=/drone1 \\
      -p steps:="p:0,0,1,3; p:5,0,1,15" -p out_dir:=/tmp/pos_steps

steps, separated by ";":
  vx,vy,vz,seconds   or  v:vx,vy,vz,seconds     velocity leg, cmd_vel (world ENU, m/s)
  p:x,y,z,seconds    or  p:x,y,z,yaw,seconds    position leg, cmd_pos (world ENU, m; yaw rad, default 0)
After a final velocity leg it commands zero velocity for settle_sec (a final position leg already
holds). The drone must already be armed and airborne with magis_control running.

Records controller/tracking (one row per controller tick, see core.TRACKING_FIELDS) and the
firmware altitude estimate (magisros/altitude), then writes to out_dir:
  vel_steps.csv   every tick: leg, command, reference, measured, error, firmware altitude
  vel_steps.png   plots
and prints a per-leg RMS / max summary, step-response numbers for position legs and a table
every table_dt s.
"""
import csv
import math
import os
import time

import rclpy
from geometry_msgs.msg import Twist
from magisros_msgs.msg import Altitude
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

from .core import TRACKING_FIELDS

IDX = {n: i for i, n in enumerate(TRACKING_FIELDS)}
KINDS = (("pos", "position", "m"), ("vel", "velocity", "m/s"), ("acc", "acceleration", "m/s²"))


def parse_steps(text):
    """-> [(kind 'v' | 'p', (x, y, z), yaw, seconds)]"""
    steps = []
    for part in text.split(";"):
        part = part.strip()
        if not part:
            continue
        kind = "v"
        if part[:2] in ("v:", "p:"):
            kind, part = part[0], part[2:]
        vals = [float(x) for x in part.split(",")]
        if kind == "p" and len(vals) == 5:
            steps.append(("p", tuple(vals[:3]), vals[3], vals[4]))
        elif len(vals) == 4:
            steps.append((kind, tuple(vals[:3]), 0.0, vals[3]))
        else:
            raise ValueError("bad step %r: want vx,vy,vz,sec | p:x,y,z,sec | p:x,y,z,yaw,sec" % part)
    if not steps:
        raise ValueError("steps is empty")
    return steps


def step_name(i, step):
    kind, c, yaw, sec = step
    if kind == "p":
        return "%d: go to (%g,%g,%g) %gs" % (i, c[0], c[1], c[2], sec)
    return "%d: v=(%g,%g,%g) %gs" % (i, c[0], c[1], c[2], sec)


def vec(row, group, kind):
    i = IDX["%s_%s_x" % (group, kind)]
    return row[i:i + 3]


def norm(v):
    return math.sqrt(sum(x * x for x in v))


class VelSteps(Node):
    def __init__(self):
        super().__init__("vel_steps")
        self.steps = parse_steps(self.declare_parameter("steps", "3,0,0,5; 0,3,0,5; 0,0,3,5").value)
        self.settle = self.declare_parameter("settle_sec", 3.0).value
        self.rate = self.declare_parameter("rate", 20.0).value
        self.out_dir = os.path.expanduser(self.declare_parameter("out_dir", ".").value)
        self.table_dt = self.declare_parameter("table_dt", 0.5).value   # 0: no time table
        self.pub = {"v": self.create_publisher(Twist, "cmd_vel", 10),
                    "p": self.create_publisher(Twist, "cmd_pos", 10)}
        self.create_subscription(Float64MultiArray, "controller/tracking", self.on_tracking, 100)
        self.create_subscription(Altitude, "magisros/altitude", self.on_alt, 10)
        self.rows = []            # (leg, cmd, fw_alt, tracking data)
        self.t_start = None       # controller clock at the start of leg 1
        self.leg, self.cmd = 0, (0.0, 0.0, 0.0)
        self.fw_alt = float("nan")
        self.alt0 = None          # odom z - firmware altitude when the test starts (ground offset)
        self.settle_leg = self.steps[-1][0] == "v"
        self.has_pos = any(s[0] == "p" for s in self.steps)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_alt(self, m):
        self.fw_alt = m.altitude

    def on_tracking(self, m):
        d = list(m.data)
        if len(d) != len(TRACKING_FIELDS) or self.t_start is None:
            return
        if self.rows and d[0] <= self.rows[-1][3][0]:      # duplicate / old stamp
            return
        if self.alt0 is None and math.isfinite(self.fw_alt):
            self.alt0 = d[IDX["meas_pos_z"]] - self.fw_alt
        self.rows.append((self.leg, self.cmd, self.fw_alt, d))

    def wait(self, cond, what, timeout=30.0):
        end = time.monotonic() + timeout
        while rclpy.ok() and not cond():
            if time.monotonic() > end:
                raise RuntimeError("timed out waiting for " + what)
            rclpy.spin_once(self, timeout_sec=0.05)

    def stream(self, sec, kind, cmd, yaw=0.0):
        """Publish the command at self.rate for sec seconds of node clock (sim time with use_sim_time)."""
        end = self.now() + sec
        period = 1.0 / self.rate
        while rclpy.ok() and self.now() < end:
            t = Twist()
            t.linear.x, t.linear.y, t.linear.z = cmd
            if kind == "p":
                t.angular.z = yaw
            self.pub[kind].publish(t)
            stop = time.monotonic() + period
            while time.monotonic() < stop:
                rclpy.spin_once(self, timeout_sec=max(0.0, stop - time.monotonic()))

    def run(self):
        # with use_sim_time the clock reads 0 until /clock arrives: wait, or the first leg is skipped
        self.wait(lambda: self.now() > 0.0, "the clock (/clock in simulation)")
        self.t_start = self.now()
        for i, (kind, cmd, yaw, sec) in enumerate(self.steps):
            self.leg, self.cmd = i + 1, cmd
            self.get_logger().info("leg " + step_name(i + 1, self.steps[i]))
            self.stream(sec, kind, cmd, yaw)
        if self.settle_leg:
            self.leg, self.cmd = len(self.steps) + 1, (0.0, 0.0, 0.0)
            self.get_logger().info("settle: v = 0 for %.1f s" % self.settle)
            self.stream(self.settle, "v", self.cmd)
            self.pub["v"].publish(Twist())
        self.report()

    # ---- output ------------------------------------------------------------------------------
    def t(self, row):
        return row[3][0] - self.t_start

    def fw_z(self, row):
        return row[2] + (self.alt0 or 0.0)

    def leg_kind(self, leg):
        return self.steps[leg - 1][0] if leg <= len(self.steps) else "v"

    def step_response(self, rows):
        """Position legs: how the drone got from where it was to the target."""
        out = []
        for leg in range(1, len(self.steps) + 1):
            kind, target, _, _ = self.steps[leg - 1]
            rs = [r for r in rows if r[0] == leg]
            if kind != "p" or len(rs) < 2:
                continue
            start = vec(rs[0][3], "meas", "pos")
            d = [b - a for a, b in zip(start, target)]
            dist = norm(d)
            t0 = self.t(rs[0])
            err = [norm([b - a for a, b in zip(vec(r[3], "meas", "pos"), target)]) for r in rs]
            res = dict(leg=leg, target=target, start=start, dist=dist, final_err=err[-1],
                       peak_speed=max(norm(vec(r[3], "meas", "vel")) for r in rs))
            if dist > 0.05:
                u = [x / dist for x in d]
                prog = [sum((p - s) * k for p, s, k in zip(vec(r[3], "meas", "pos"), start, u)) for r in rs]
                res["overshoot"] = max(0.0, max(prog) - dist)
                res["t90"] = next((self.t(r) - t0 for r, p in zip(rs, prog) if p >= 0.9 * dist), None)
            for tol in (0.10, 0.05):
                # settled: the last time the error was above tol, if it is below tol at the end
                last_out = max((i for i, e in enumerate(err) if e > tol), default=-1)
                res["ts%02d" % int(tol * 100)] = (None if last_out == len(err) - 1 else
                                                  (self.t(rs[last_out + 1]) - t0 if last_out >= 0 else 0.0))
            out.append(res)
        return out

    def report(self):
        rows = [r for r in self.rows if self.t(r) >= 0.0]
        if not rows:
            self.get_logger().error("no controller/tracking data: is magis_control active (armed, airborne)?")
            return
        os.makedirs(self.out_dir, exist_ok=True)
        csv_path = os.path.join(self.out_dir, "vel_steps.csv")
        with open(csv_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_test", "leg", "cmd_kind", "cmd_x", "cmd_y", "cmd_z", "fw_alt_world"] + TRACKING_FIELDS)
            for r in rows:
                w.writerow(["%.3f" % self.t(r), r[0], "pos" if self.leg_kind(r[0]) == "p" else "vel"]
                           + ["%.4f" % v for v in r[1]] + ["%.4f" % self.fw_z(r)] + ["%.5f" % v for v in r[3]])
        names = [step_name(i + 1, s) for i, s in enumerate(self.steps)]
        if self.settle_leg:
            names.append("%d: settle v=0 %gs" % (len(self.steps) + 1, self.settle))
        line = "=" * 124
        f3 = lambda v: " ".join("%+6.2f" % x for x in v)  # noqa: E731
        print("\n" + line)
        print("PER-LEG SUMMARY   error = reference - measured, |e| = norm over x,y,z, rate %.0f Hz"
              % ((len(rows) - 1) / max(self.t(rows[-1]) - self.t(rows[0]), 1e-6)))
        print("%-26s %5s | %-19s | %-19s | %-19s | %s" % (
            "leg", "rows", "pos |e| rms / max m", "vel |e| rms / max", "acc |e| rms / max", "at leg end"))
        for leg, name in enumerate(names, start=1):
            rs = [r for r in rows if r[0] == leg]
            if not rs:
                continue
            cells = []
            for k, _, _ in KINDS:
                n = [norm(vec(r[3], "err", k)) for r in rs]
                cells.append("%8.3f / %8.3f" % (math.sqrt(sum(x * x for x in n) / len(n)), max(n)))
            if self.leg_kind(leg) == "p":
                end = "pos " + " ".join("%+.2f" % x for x in vec(rs[-1][3], "meas", "pos"))
            else:
                end = "vel " + " ".join("%+.2f" % x for x in vec(rs[-1][3], "meas", "vel"))
            print("%-26s %5d | %s | %s | %s | %s" % (name, len(rs), *cells, end))

        sr = self.step_response(rows)
        if sr:
            print("\nPOSITION STEP RESPONSE   (t from the start of the leg; settled = stays within the band)")
            print("%-4s %-22s %7s | %8s | %9s | %10s | %13s | %13s | %11s" % (
                "leg", "from -> to", "dist", "peak v", "t to 90%", "overshoot", "settle 0.10 m", "settle 0.05 m",
                "final err"))
            fmt = lambda v, u: ("%.2f %s" % (v, u)) if v is not None else "not yet"  # noqa: E731
            for s in sr:
                print("%-4d (%5.2f,%5.2f)->(%g,%g) %5.2f m | %4.2f m/s | %9s | %8.3f m | %13s | %13s | %8.3f m" % (
                    s["leg"], s["start"][0], s["start"][1], s["target"][0], s["target"][1], s["dist"],
                    s["peak_speed"], fmt(s.get("t90"), "s"), s.get("overshoot", 0.0),
                    fmt(s["ts10"], "s"), fmt(s["ts05"], "s"), s["final_err"]))

        if self.table_dt > 0.0:
            print("\nTIME TABLE (every %.1f s)   cmd = velocity (m/s) or target position (m); "
                  "fw z = firmware altitude estimate" % self.table_dt)
            print("%6s %3s | %-20s | %-20s | %-20s | %-20s | %-20s | %-20s" % (
                "t[s]", "leg", "cmd x y z", "meas pos x y z", "meas vel x y z", "pos err x y z [m]",
                "vel err x y z", "acc err x y z"))
            next_t = 0.0
            for r in rows:
                if self.t(r) + 1e-6 >= next_t:
                    next_t = math.floor(self.t(r) / self.table_dt + 1e-6) * self.table_dt + self.table_dt
                    d = r[3]
                    print("%6.2f %3d | %s | %s | %s | %s | %s | %s" % (
                        self.t(r), r[0], f3(r[1]), f3(vec(d, "meas", "pos")), f3(vec(d, "meas", "vel")),
                        f3(vec(d, "err", "pos")), f3(vec(d, "err", "vel")), f3(vec(d, "err", "acc"))))
        png = self.plot(rows)
        print(line)
        print("CSV : " + csv_path)
        if png:
            print("PLOT: " + png)

    def plot(self, rows):
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
        except Exception as e:                     # plotting is optional
            self.get_logger().warn("no matplotlib (%s): skipping the plot" % e)
            return None
        t = [self.t(r) for r in rows]
        colors = ("tab:blue", "tab:orange", "tab:green")
        n = 7 if self.has_pos else 6
        fig, axs = plt.subplots(n, 1, sharex=True, figsize=(11, 2.5 * n))
        top = list(axs)
        if self.has_pos:
            ax = top.pop(0)
            for i, a in enumerate("xyz"):
                ax.plot(t, [vec(r[3], "ref", "pos")[i] for r in rows], "--", color=colors[i], linewidth=1)
                ax.plot(t, [vec(r[3], "meas", "pos")[i] for r in rows], color=colors[i], label=a)
            ax.set_title("position: target (dashed) vs measured (odom)", loc="left", fontsize=10)
            ax.set_ylabel("m")
        ax = top.pop(0)
        for i, a in enumerate("xyz"):
            ax.plot(t, [vec(r[3], "ref", "vel")[i] for r in rows], "--", color=colors[i], linewidth=1)
            ax.plot(t, [vec(r[3], "meas", "vel")[i] for r in rows], color=colors[i], label="v" + a)
        ax.set_title("velocity: reference (dashed; cmd_vel, or the position loop's setpoint) vs measured",
                     loc="left", fontsize=10)
        ax.set_ylabel("m/s")
        for ax, (k, name, unit) in zip(top[0:3], KINDS):
            for i, a in enumerate("xyz"):
                ax.plot(t, [vec(r[3], "err", k)[i] for r in rows], color=colors[i], label=a)
            ax.set_title("%s error (reference - measured)" % name, loc="left", fontsize=10)
            ax.set_ylabel(unit)
        top[3].plot(t, [math.degrees(r[3][IDX["yaw_err"]]) for r in rows], color="tab:purple", label="yaw")
        top[3].set_title("yaw error", loc="left", fontsize=10)
        top[3].set_ylabel("deg")
        top[4].plot(t, [vec(r[3], "meas", "pos")[2] for r in rows], color="tab:green", label="odom z (truth)")
        top[4].plot(t, [self.fw_z(r) for r in rows], color="tab:red", label="firmware altitude estimate")
        top[4].plot(t, [vec(r[3], "ref", "pos")[2] for r in rows], "--", color="0.4", label="z reference")
        top[4].set_title("altitude", loc="left", fontsize=10)
        top[4].set_ylabel("m")
        edges, acc = [], 0.0
        for s in self.steps:
            acc += s[3]
            edges.append(acc)
        for ax in axs:
            ax.grid(True, alpha=0.3)
            ax.axhline(0, color="0.6", linewidth=0.8)
            ax.legend(loc="upper left", fontsize=8, ncol=3)
            for e in edges:
                ax.axvline(e, color="0.4", linestyle=":", linewidth=1)
        axs[-1].set_xlabel("time [s]   (dotted lines: leg changes)")
        fig.suptitle("step test   " + "  |  ".join(step_name(i + 1, s).split(": ", 1)[1]
                                                    for i, s in enumerate(self.steps)))
        fig.tight_layout(rect=(0, 0, 1, 0.98))
        path = os.path.join(self.out_dir, "vel_steps.png")
        fig.savefig(path, dpi=85)
        return path


def main(args=None):
    rclpy.init(args=args)
    node = VelSteps()
    try:
        node.run()
    except KeyboardInterrupt:
        node.report()
    finally:
        if not node.has_pos or node.steps[-1][0] == "v":
            node.pub["v"].publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

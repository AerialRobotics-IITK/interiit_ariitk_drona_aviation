"""Record the tracking error of every drone in a formation flight and save it as a plot.

Subscribes to /droneK/controller/tracking of all drones, keeps the rows where the controller is in
velocity mode (the formation has taken over from take-off) and, when stopped (Ctrl+C), writes to out_dir:
  formation_errors.csv   t, drone, position error x y z, velocity error x y z (reference - measured)
  formation_errors.png   |position error| and |velocity error| of every drone over time, plus x, y, z
and prints an RMS / max table per drone. Works headless (no display needed).

  ros2 run magis_control formation_errors --ros-args -p drones:="[drone1, drone2, drone3, drone4]" \\
      -p out_dir:=/tmp/formation_errors -p title:="4-drone line" -p duration:=60.0 -p use_sim_time:=true
"""
import csv
import math
import os
import signal
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

from .core import TRACKING_FIELDS

IDX = {n: i for i, n in enumerate(TRACKING_FIELDS)}
POS_ERR = [IDX["err_pos_" + a] for a in "xyz"]
VEL_ERR = [IDX["err_vel_" + a] for a in "xyz"]
VELOCITY_MODE = 1.0


class Recorder:
    """ROS-free store: rows[drone] = [(t, (ex, ey, ez), (evx, evy, evz))] from the velocity mode only."""

    def __init__(self, names):
        self.names = list(names)
        self.rows = {n: [] for n in self.names}
        self.t0 = None
        self.lock = threading.Lock()

    def add(self, name, row):
        if name not in self.rows or len(row) < len(TRACKING_FIELDS):
            return
        if row[IDX["mode"]] != VELOCITY_MODE:
            return
        with self.lock:
            t = row[IDX["t"]]
            if self.t0 is None:
                self.t0 = t
            self.rows[name].append((t - self.t0, tuple(row[i] for i in POS_ERR), tuple(row[i] for i in VEL_ERR)))

    def stats(self, name):
        """(rms_pos, max_pos, rms_vel, max_vel) of the error norms, zeros without samples."""
        r = self.rows[name]
        if not r:
            return 0.0, 0.0, 0.0, 0.0
        p = [math.sqrt(sum(v * v for v in x[1])) for x in r]
        v = [math.sqrt(sum(w * w for w in x[2])) for x in r]
        rms = lambda a: math.sqrt(sum(x * x for x in a) / len(a))   # noqa: E731
        return rms(p), max(p), rms(v), max(v)

    def table(self):
        lines = ["formation tracking error (reference - drone), RMS / max:",
                 "  %-8s %8s  %-19s %-19s" % ("drone", "samples", "position (cm)", "velocity (cm/s)")]
        for n in self.names:
            a, b, c, d = self.stats(n)
            lines.append("  %-8s %8d  %6.2f / %-9.2f %6.2f / %-9.2f" % (
                n, len(self.rows[n]), a * 100, b * 100, c * 100, d * 100))
        return lines

    def write_csv(self, path):
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "drone", "pos_err_x", "pos_err_y", "pos_err_z", "vel_err_x", "vel_err_y", "vel_err_z"])
            for n in self.names:
                for t, p, v in self.rows[n]:
                    w.writerow(["%.3f" % t, n] + ["%.5f" % x for x in p + v])

    def plot(self, path, title=""):
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        n = len(self.names)
        fig = plt.figure(figsize=(12, 9))
        gs = fig.add_gridspec(3, max(n, 1), height_ratios=(1.2, 1.2, 1.0), hspace=0.45, wspace=0.3)
        colours = plt.get_cmap("tab10").colors
        ax_p, ax_v = fig.add_subplot(gs[0, :]), fig.add_subplot(gs[1, :])
        for i, name in enumerate(self.names):
            r = self.rows[name]
            t = [x[0] for x in r]
            a, b, c, d = self.stats(name)
            col = colours[i % len(colours)]
            ax_p.plot(t, [100 * math.sqrt(sum(v * v for v in x[1])) for x in r], color=col, linewidth=1.0,
                      label="%s  RMS %.2f / max %.2f cm" % (name, a * 100, b * 100))
            ax_v.plot(t, [100 * math.sqrt(sum(v * v for v in x[2])) for x in r], color=col, linewidth=1.0,
                      label="%s  RMS %.2f / max %.2f cm/s" % (name, c * 100, d * 100))
            ax = fig.add_subplot(gs[2, i])
            for k, (axis, ac) in enumerate(zip("xyz", ("tab:red", "tab:green", "tab:blue"))):
                ax.plot(t, [100 * x[1][k] for x in r], color=ac, linewidth=0.8, label=axis)
            ax.axhline(0.0, color="0.6", linewidth=0.8)
            ax.set_title(name + " position error", fontsize=8)
            ax.set_xlabel("time [s]", fontsize=8)
            if i == 0:
                ax.set_ylabel("cm", fontsize=8)
                ax.legend(fontsize=6, ncol=3)
            ax.tick_params(labelsize=7)
            ax.grid(True, alpha=0.3)
        for ax, lab in ((ax_p, "|position error| [cm]"), (ax_v, "|velocity error| [cm/s]")):
            ax.set_ylabel(lab)
            ax.grid(True, alpha=0.3)
            ax.legend(fontsize=7, ncol=2, loc="upper right")
        ax_v.set_xlabel("time since the formation took over [s]")
        fig.suptitle("%s: tracking error, formation reference - drone" % (title or "formation"))
        fig.savefig(path, dpi=110, bbox_inches="tight")
        plt.close(fig)


def main(args=None):
    rclpy.init(args=args)
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda _s, _f: stop.set())
    node = Node("formation_errors")
    names = list(node.declare_parameter("drones", ["drone1", "drone2", "drone3", "drone4"]).value)
    out_dir = node.declare_parameter("out_dir", "formation_errors").value
    title = node.declare_parameter("title", "").value
    duration = float(node.declare_parameter("duration", 0.0).value)    # s of formation flight, 0: until Ctrl+C
    rec = Recorder(names)
    for n in names:
        node.create_subscription(Float64MultiArray, "/%s/controller/tracking" % n,
                                 lambda m, n=n: rec.add(n, m.data), 50)
    node.get_logger().info("recording the formation tracking error of %s; Ctrl+C (or duration) saves the plot to %s"
                           % (", ".join(names), out_dir))
    try:
        while rclpy.ok() and not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
            if duration > 0 and max((r[-1][0] for r in rec.rows.values() if r), default=0.0) >= duration:
                break
    finally:
        for line in rec.table():
            print(line, flush=True)
        if any(rec.rows.values()):
            os.makedirs(out_dir, exist_ok=True)
            rec.write_csv(os.path.join(out_dir, "formation_errors.csv"))
            rec.plot(os.path.join(out_dir, "formation_errors.png"), title)
            print("wrote %s/formation_errors.{csv,png}" % out_dir, flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

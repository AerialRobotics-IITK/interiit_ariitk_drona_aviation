"""Live plot of the controller tracking error. One node per drone, run in the drone's namespace.

Waits quietly until the controller publishes controller/error/... (that is, until you send a
cmd_pos or cmd_vel), then opens a window with four rolling plots: position, velocity and
acceleration error (x, y, z) and yaw error. A pause of more than restart_gap s (controller idle)
starts a fresh trace on the next command; a closed window reopens on the next command.

  ros2 run magis_control error_plot --ros-args -r __ns:=/drone1 -p window_sec:=20.0
"""
import math
import os
import threading
import time
from collections import deque

import rclpy
from geometry_msgs.msg import Vector3Stamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Float64

AXES = ("position", "velocity", "acceleration")
UNITS = {"position": "m", "velocity": "m/s", "acceleration": "m/s²", "yaw": "deg"}


class ErrorPlot(Node):
    def __init__(self):
        super().__init__("error_plot")
        self.window = self.declare_parameter("window_sec", 20.0).value
        self.restart_gap = self.declare_parameter("restart_gap", 1.0).value
        self.lock = threading.Lock()
        self.t0 = None
        self.t_last = None
        self.new_run = False                     # set when a fresh run starts (first msg / after gap)
        self.data = {k: deque() for k in AXES + ("yaw",)}
        for k in AXES:
            self.create_subscription(Vector3Stamped, "controller/error/" + k,
                                     lambda m, k=k: self.on_vec(k, m), 10)
        self.create_subscription(Float64, "controller/error/yaw", self.on_yaw, 10)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _push(self, key, values):
        t = self.now()
        with self.lock:
            if self.t_last is None or t - self.t_last > self.restart_gap or t < self.t_last:
                self.t0 = t
                for d in self.data.values():
                    d.clear()
                self.new_run = True
            self.t_last = t
            d = self.data[key]
            d.append((t - self.t0,) + values)
            while d and d[-1][0] - d[0][0] > self.window:
                d.popleft()

    def on_vec(self, key, m):
        self._push(key, (m.vector.x, m.vector.y, m.vector.z))

    def on_yaw(self, m):
        self._push("yaw", (math.degrees(m.data),))

    def snapshot(self):
        with self.lock:
            new, self.new_run = self.new_run, False
            return new, {k: list(d) for k, d in self.data.items()}


def rms_norm(rows):
    if not rows:
        return 0.0
    return math.sqrt(sum(sum(v * v for v in r[1:]) for r in rows) / len(rows))


class Window:
    def __init__(self, plt, title, window_sec):
        self.plt = plt
        self.window = window_sec
        self.fig, axs = plt.subplots(4, 1, sharex=True, figsize=(9, 9))
        self.fig.canvas.manager.set_window_title(title)
        self.axs = dict(zip(AXES + ("yaw",), axs))
        self.lines = {}
        for k, ax in self.axs.items():
            labels = ("yaw",) if k == "yaw" else ("x", "y", "z")
            self.lines[k] = [ax.plot([], [], label=lab, linewidth=1.2)[0] for lab in labels]
            ax.axhline(0.0, color="0.6", linewidth=0.8)
            ax.set_ylabel(UNITS[k])
            ax.grid(True, alpha=0.3)
            ax.legend(loc="upper left", fontsize=8, ncol=3)
        axs[-1].set_xlabel("time since command [s]")
        self.fig.suptitle(title)
        self.fig.tight_layout(rect=(0, 0, 1, 0.96), h_pad=2.0)
        plt.show(block=False)

    def alive(self):
        return self.plt.fignum_exists(self.fig.number)

    def update(self, data):
        for k, ax in self.axs.items():
            rows = data[k]
            if not rows:
                continue
            t = [r[0] for r in rows]
            for i, line in enumerate(self.lines[k]):
                line.set_data(t, [r[i + 1] for r in rows])
            ax.set_title("%s error   |e| rms %.3f %s   now %s" % (
                k, rms_norm(rows), UNITS[k], "  ".join("%+.3f" % v for v in rows[-1][1:])),
                fontsize=9, loc="left")
            ax.relim()
            ax.autoscale_view()
            ax.set_xlim(max(0.0, t[-1] - self.window), max(t[-1], 1.0))
        self.fig.canvas.draw_idle()


def main(args=None):
    rclpy.init(args=args)
    node = ErrorPlot()
    if not os.environ.get("DISPLAY") and os.name != "nt":
        node.get_logger().warn("no DISPLAY: error_plot needs a screen, exiting (topics still publish)")
        node.destroy_node()
        rclpy.shutdown()
        return
    import matplotlib
    try:
        matplotlib.use("Qt5Agg")
    except Exception:                              # fall back to whatever backend is installed
        pass
    import matplotlib.pyplot as plt

    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    title = "tracking error  %s" % (node.get_namespace().strip("/") or "drone")
    node.get_logger().info("waiting for a command (cmd_pos / cmd_vel) to open the plot")
    win = None
    try:
        while rclpy.ok():
            new, data = node.snapshot()
            if win is not None and not win.alive():
                win = None                         # closed by the user: reopen on the next command
            if win is None and new:
                win = Window(plt, title, node.window)
                node.get_logger().info("command received: plot window opened")
            if win is None:
                time.sleep(0.1)
                continue
            win.update(data)
            plt.pause(0.05)                        # ~20 fps, runs the GUI event loop
    except KeyboardInterrupt:
        pass
    finally:
        ex.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

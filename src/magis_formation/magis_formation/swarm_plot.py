"""Swarm tracking-error window: what magis_formation commands vs what every drone does.

For every drone /droneK it reads controller/tracking (magis_control, one row per control tick,
50 Hz), which pairs on the same tick
    commanded   position = cmd_ref (formation reference), velocity = cmd_vel (formation command)
    achieved    position, velocity = odom (what the drone under magis_control really did)
The window opens as soon as the first drone starts flying (its controller becomes active at
lift-off). Traces start when the formation takes over from take-off (controller in velocity mode);
until then a drone's panels say "take-off". One window: a separate block for every drone
(laid out in a grid, e.g. 2 x 2 for 4 drones, 4 x 3 for 10) and the whole formation on the right:

    +-- drone1  pos/vel RMS/max -----+ +-- drone2 ... ------------+ +-- formation (top view) ----+
    | position error cmd_ref - odom  | | position error  x y z    | |  x  target slots, outline  |
    | velocity error cmd_vel - odom  | | velocity error  x y z    | |  -  flown trail per drone  |
    +--------------------------------+ +--------------------------+ |  o  drone now + safety     |
    +-- drone3 ... ------------------+ +-- drone4 ... ------------+ |     circle (d_safe / 2)    |
    |                                | |                          | |  +  formation reference    |
    +--------------------------------+ +--------------------------+ +----------------------------+

The formation title gives the closest pair (red below d_safe) and how many drones sit in a slot.
The slots come from the same parameters as formation_node (formation, centre_x/y, theta, h).

When the node stops (Ctrl+C) it logs a per-drone RMS / max table of the formation part.

  ros2 run magis_formation swarm_plot --ros-args -p drones:="[drone1, drone2]" -p use_sim_time:=true
"""
import math
import os
import signal
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence

from magis_control.core import TRACKING_FIELDS

from . import formation

_IDX = {name: i for i, name in enumerate(TRACKING_FIELDS)}
_REF_POS = [_IDX["ref_pos_" + a] for a in "xyz"]
_REF_VEL = [_IDX["ref_vel_" + a] for a in "xyz"]
_MEAS_POS = [_IDX["meas_pos_" + a] for a in "xyz"]
_MEAS_VEL = [_IDX["meas_vel_" + a] for a in "xyz"]
VELOCITY_MODE = 1.0                  # controller/tracking 'mode': 0 position (take-off), 1 velocity


@dataclass
class Sample:
    t: float                         # s since the window's time origin
    ref_pos: tuple                   # formation reference (cmd_ref)
    pos: tuple                       # achieved (odom)
    ref_vel: tuple                   # formation command (cmd_vel)
    vel: tuple                       # achieved (odom)

    @property
    def pos_err(self) -> float:
        return math.dist(self.ref_pos, self.pos)

    @property
    def vel_err(self) -> float:
        return math.dist(self.ref_vel, self.vel)


@dataclass
class Stats:
    n: int = 0
    sq_pos: float = 0.0
    max_pos: float = 0.0
    sq_vel: float = 0.0
    max_vel: float = 0.0

    def add(self, s: Sample) -> None:
        e, v = s.pos_err, s.vel_err
        self.n += 1
        self.sq_pos += e * e
        self.sq_vel += v * v
        self.max_pos = max(self.max_pos, e)
        self.max_vel = max(self.max_vel, v)

    @property
    def rms_pos(self) -> float:
        return math.sqrt(self.sq_pos / self.n) if self.n else 0.0

    @property
    def rms_vel(self) -> float:
        return math.sqrt(self.sq_vel / self.n) if self.n else 0.0


@dataclass
class DroneTrace:
    window: deque = field(default_factory=deque)                   # rolling, for the time plots
    stats: Stats = field(default_factory=Stats)
    flying: bool = False             # controller active (take-off or formation)
    formation: bool = False          # formation has taken over (velocity mode seen)
    trail: deque = field(default_factory=lambda: deque(maxlen=20000))   # (x, y) flown, 10 Hz
    pos: Optional[tuple] = None      # latest achieved position (odom)
    ref: Optional[tuple] = None      # latest formation reference (cmd_ref)
    n_rows: int = 0


class SwarmData:
    """ROS-free store: feed controller/tracking rows, read traces and statistics."""

    def __init__(self, names: Sequence[str], window_sec: float = 60.0):
        self.names = list(names)
        self.window_sec = window_sec
        self.lock = threading.Lock()
        self.reset()

    def reset(self) -> None:
        self.t0: Optional[float] = None
        self.t_last: Optional[float] = None
        self.drones: Dict[str, DroneTrace] = {n: DroneTrace() for n in self.names}
        self.started = False         # the formation has taken over (first velocity-mode row, any drone)

    @property
    def any_flying(self) -> bool:
        return any(d.flying for d in self.drones.values())

    def add_row(self, name: str, row: Sequence[float]) -> None:
        if name not in self.drones or len(row) < len(TRACKING_FIELDS):
            return
        t = row[_IDX["t"]]
        with self.lock:
            if self.t_last is not None and t < self.t_last - 1.0:      # clock restarted (new sim)
                self.reset()
            if self.t0 is None:
                self.t0 = t
            self.t_last = t if self.t_last is None else max(self.t_last, t)
            d = self.drones[name]
            d.flying = True
            d.pos = tuple(row[i] for i in _MEAS_POS)
            if d.n_rows % 5 == 0:                                     # 50 Hz rows -> 10 Hz trail
                d.trail.append(d.pos[:2])
            d.n_rows += 1
            # Position-mode rows before the formation starts are the take-off (cmd_pos from take_off): not
            # counted. Once any drone flies a velocity profile, position-mode rows are magis_formation's own
            # cmd_pos (waiting at the start, settling into the slot, holding the formation) and count.
            if row[_IDX["mode"]] == VELOCITY_MODE:
                self.started = True
            elif not self.started:
                return
            d.formation = True
            d.ref = tuple(row[i] for i in _REF_POS)
            s = Sample(t - self.t0, tuple(row[i] for i in _REF_POS), tuple(row[i] for i in _MEAS_POS),
                       tuple(row[i] for i in _REF_VEL), tuple(row[i] for i in _MEAS_VEL))
            d.stats.add(s)
            d.window.append(s)
            while d.window and s.t - d.window[0].t > self.window_sec:
                d.window.popleft()

    def snapshot(self) -> Dict[str, dict]:
        with self.lock:
            return {n: {"window": list(d.window), "stats": Stats(**vars(d.stats)),
                        "flying": d.flying, "formation": d.formation, "trail": list(d.trail),
                        "pos": d.pos, "ref": d.ref} for n, d in self.drones.items()}

    def summary(self) -> List[str]:
        with self.lock:
            lines = ["formation tracking (formation command vs drone, %s):" % "RMS / max",
                     "  %-8s %8s  %-17s %-19s" % ("drone", "samples", "position err (m)", "velocity err (m/s)")]
            for n, d in self.drones.items():
                s = d.stats
                lines.append("  %-8s %8d  %6.3f / %-8.3f %6.3f / %-8.3f" % (
                    n, s.n, s.rms_pos, s.max_pos, s.rms_vel, s.max_vel))
            return lines


def closest_pair(positions: Dict[str, tuple]):
    """(distance, name_a, name_b) of the closest two drones (3-D), or None with fewer than two."""
    items = [(n, p) for n, p in positions.items() if p is not None]
    best = None
    for i in range(len(items)):
        for j in range(i + 1, len(items)):
            dist = math.dist(items[i][1], items[j][1])
            if best is None or dist < best[0]:
                best = (dist, items[i][0], items[j][0])
    return best


def in_slots(positions: Dict[str, tuple], slots: Sequence[tuple], tol: float) -> int:
    """How many drones are within tol of some slot (3-D)."""
    return sum(1 for p in positions.values()
               if p is not None and slots and min(math.dist(p, q) for q in slots) <= tol)


# ---- window ---------------------------------------------------------------------------------
class Window:
    """One block per drone: position error (x, y, z) above velocity error (x, y, z)."""

    AXES = ("x", "y", "z")
    COLOURS = ("tab:red", "tab:green", "tab:blue")

    def __init__(self, plt, names, window_sec, slots=(), shape="", d_safe=0.35, tol_goal=0.10):
        self.plt, self.names, self.window = plt, names, window_sec
        self.slots, self.d_safe, self.tol_goal = list(slots), d_safe, tol_goal
        n = len(names)
        cols = max(1, math.ceil(math.sqrt(n)))
        rows = math.ceil(n / cols)
        self.fig = plt.figure(figsize=(min(5.0 * cols + 6.0, 20), min(4.2 * rows, 11)))
        self.fig.canvas.manager.set_window_title("formation tracking: command vs drone")
        top = self.fig.add_gridspec(1, 2, width_ratios=(cols, 1.25), wspace=0.15)
        outer = top[0, 0].subgridspec(rows, cols, hspace=0.45, wspace=0.28)
        self._init_formation(plt, top[0, 1], shape)
        self.ax_p, self.ax_v, self.l_p, self.l_v = {}, {}, {}, {}
        for i, name in enumerate(names):
            inner = outer[i // cols, i % cols].subgridspec(2, 1, hspace=0.08)
            ap = self.fig.add_subplot(inner[0])
            av = self.fig.add_subplot(inner[1], sharex=ap)
            self.l_p[name] = [ap.plot([], [], color=c, linewidth=1.1, label=a)[0]
                              for a, c in zip(self.AXES, self.COLOURS)]
            self.l_v[name] = [av.plot([], [], color=c, linewidth=1.1, label=a)[0]
                              for a, c in zip(self.AXES, self.COLOURS)]
            for ax, unit in ((ap, "pos err [m]"), (av, "vel err [m/s]")):
                ax.axhline(0.0, color="0.6", linewidth=0.8)
                ax.set_ylabel(unit, fontsize=8)
                ax.tick_params(labelsize=7)
                ax.grid(True, alpha=0.3)
            ap.tick_params(labelbottom=False)
            ap.legend(loc="upper right", fontsize=6, ncol=3, framealpha=0.6)
            if i // cols == rows - 1 or i + cols >= n:
                av.set_xlabel("time since first lift-off [s]", fontsize=8)
            self.ax_p[name], self.ax_v[name] = ap, av
        self.fig.suptitle("formation tracking per drone: error = magis_formation command (cmd_ref, cmd_vel) "
                          "- drone (odom);  titles: RMS / max of the formation part", fontsize=10)
        self.fig.subplots_adjust(left=0.05, right=0.98, top=0.92, bottom=0.07)
        plt.show(block=False)

    def _init_formation(self, plt, cell, shape):
        from matplotlib.patches import Circle
        ax = self.ax_f = self.fig.add_subplot(cell)
        colours = plt.get_cmap("tab10").colors
        self.colour = {n: colours[i % len(colours)] for i, n in enumerate(self.names)}
        if self.slots:
            xs, ys = [q[0] for q in self.slots], [q[1] for q in self.slots]
            if shape == "circle" and len(self.slots) > 2:
                xs, ys = xs + xs[:1], ys + ys[:1]
            ax.plot(xs, ys, "--", color="0.65", linewidth=1.0, zorder=1)
            ax.plot([q[0] for q in self.slots], [q[1] for q in self.slots], "x", color="0.3",
                    markersize=8, mew=1.6, zorder=2)
        self.f_trail, self.f_now, self.f_ref, self.f_safe, self.f_text = {}, {}, {}, {}, {}
        for n in self.names:
            c = self.colour[n]
            self.f_trail[n] = ax.plot([], [], "-", color=c, linewidth=1.0, alpha=0.55, zorder=3)[0]
            self.f_ref[n] = ax.plot([], [], "+", color=c, markersize=9, mew=1.5, zorder=4)[0]
            self.f_now[n] = ax.plot([], [], "o", color=c, markersize=7, zorder=5)[0]
            self.f_safe[n] = ax.add_patch(Circle((0.0, 0.0), self.d_safe / 2.0, fill=False, color=c,
                                                 linewidth=0.9, alpha=0.8, visible=False, zorder=4))
            self.f_text[n] = ax.text(0.0, 0.0, n.replace("drone", ""), fontsize=8, color=c,
                                     visible=False, zorder=6)
        ax.set_aspect("equal", adjustable="datalim")
        ax.grid(True, alpha=0.3)
        ax.set_xlabel("x [m]", fontsize=8)
        ax.set_ylabel("y [m]", fontsize=8)
        ax.tick_params(labelsize=7)
        ax.text(0.01, 0.01, "x target slot   o drone K now (circle d_safe/2: overlap = too close)   + reference   - flown",
                transform=ax.transAxes, fontsize=6, color="0.35")

    def _update_formation(self, snap):
        ax = self.ax_f
        pos = {n: snap[n]["pos"] for n in self.names}
        for n in self.names:
            d, p = snap[n], pos[n]
            tr = d["trail"]
            self.f_trail[n].set_data([q[0] for q in tr], [q[1] for q in tr])
            self.f_now[n].set_data(([p[0]], [p[1]]) if p else ([], []))
            self.f_ref[n].set_data(([d["ref"][0]], [d["ref"][1]]) if d["ref"] else ([], []))
            self.f_safe[n].set_visible(p is not None)
            self.f_text[n].set_visible(p is not None)
            if p:
                self.f_safe[n].center = (p[0], p[1])
                self.f_text[n].set_position((p[0] + 0.05, p[1] + 0.05))
        pair = closest_pair(pos)
        k = in_slots(pos, self.slots, self.tol_goal)
        if pair:
            too_close = pair[0] < self.d_safe
            ax.set_title("formation   closest %s-%s %.2f m (d_safe %.2f)   in slot %d/%d" % (
                pair[1], pair[2], pair[0], self.d_safe, k, len(self.names)), fontsize=8, loc="left",
                color="red" if too_close else "black")
        else:
            ax.set_title("formation (top view)", fontsize=8, loc="left")
        ax.relim()
        ax.autoscale_view()

    def alive(self):
        return self.plt.fignum_exists(self.fig.number)

    def update(self, snap):
        for name in self.names:
            d = snap[name]
            w, st = d["window"], d["stats"]
            ap, av = self.ax_p[name], self.ax_v[name]
            t = [s.t for s in w]
            for k in range(3):
                self.l_p[name][k].set_data(t, [s.ref_pos[k] - s.pos[k] for s in w])
                self.l_v[name][k].set_data(t, [s.ref_vel[k] - s.vel[k] for s in w])
            if d["formation"]:
                ap.set_title("%s  pos %.3f/%.3f m  vel %.3f/%.3f m/s" % (
                    name, st.rms_pos, st.max_pos, st.rms_vel, st.max_vel), fontsize=8, loc="left")
            else:
                ap.set_title("%s   %s" % (name, "take-off, waiting for the formation" if d["flying"]
                                          else "on the ground"), fontsize=8, loc="left")
            if not w:
                ap.set_xlim(0.0, self.window)
                continue
            for ax in (ap, av):
                ax.relim()
                ax.autoscale_view()
            ap.set_xlim(max(0.0, t[-1] - self.window), max(t[-1], 1.0))
        self._update_formation(snap)
        self.fig.canvas.draw_idle()


def main(args=None):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import Float64MultiArray

    rclpy.init(args=args)
    # Ctrl+C (SIGINT) and make stop (SIGTERM) only set a flag: an exception raised while Qt is drawing
    # is swallowed by Qt, so the loop below checks the flag, leaves and prints the summary
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda _s, _f: stop.set())
    node = Node("swarm_plot")
    names = list(node.declare_parameter("drones", ["drone1", "drone2", "drone3", "drone4"]).value)
    data = SwarmData(names, float(node.declare_parameter("window_sec", 60.0).value))
    dp = lambda k, v: node.declare_parameter(k, v).value   # noqa: E731  same names as formation_node
    shape = dp("formation", "circle")
    try:
        slots = formation.slots(shape, len(names), (float(dp("centre_x", 0.0)), float(dp("centre_y", 0.0))),
                                float(dp("theta", 0.0)), float(dp("h", 1.0)))
    except ValueError as e:
        node.get_logger().warn("no target slots in the formation view: %s" % e)
        slots = []
    d_safe = float(dp("D", 0.20)) + float(dp("min_gap", 0.15))
    tol_goal = float(dp("tol_goal", 0.10))
    for n in names:
        node.create_subscription(Float64MultiArray, "/%s/controller/tracking" % n,
                                 lambda m, n=n: data.add_row(n, m.data), 50)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    log = node.get_logger()

    plt = None
    if os.environ.get("DISPLAY") or os.name == "nt":
        import matplotlib
        try:
            matplotlib.use("Qt5Agg")
        except Exception:                          # fall back to whatever backend is installed
            pass
        import matplotlib.pyplot as plt
        log.info("waiting for the first drone to fly to open the formation tracking window (%s)" % ", ".join(names))
    else:
        log.warn("no DISPLAY: no window, the per-drone summary is logged when this node stops")
    win, closed = None, False
    try:
        while rclpy.ok() and not stop.is_set():
            if plt is None:
                time.sleep(0.2)
                continue
            if win is not None and not win.alive():
                win, closed = None, True           # closed by the user: stays closed
                log.info("formation tracking window closed (summary still logged at the end)")
            if win is None and not closed and data.any_flying:
                win = Window(plt, names, data.window_sec, slots, shape, d_safe, tol_goal)
                log.info("drones flying: formation tracking window opened")
            if win is None:
                time.sleep(0.1)
                continue
            win.update(data.snapshot())
            plt.pause(0.1)                         # ~10 fps for the whole swarm, runs the GUI loop
    except KeyboardInterrupt:
        pass
    finally:
        for line in data.summary():
            print(line, flush=True)                # print: the logger may already be shut down
        ex.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

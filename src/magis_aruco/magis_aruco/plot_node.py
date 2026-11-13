#!/usr/bin/env python3
"""Live plot of the camera odometry /droneK/odom_filtered, to see what the tracker does (and how noisy it is).

  make aruco_plot                       # drone 1;  make aruco_plot DRONES=1,2,3
  ros2 run magis_aruco aruco_plot --ros-args -p drones:="[1,2]" -p window_s:=30.0

Window (one colour per drone):
  top-down map   the 3 x 3 m room, the camera's footprint at 1 m flight height, the last `trail_s` seconds and the current position
  x / y / z (m)  over the last `window_s` seconds (z = base_link height above the floor)
  yaw (deg)      and speed (m/s)
  roll / pitch (deg)   tilt of the marker (RpFilter on the per-frame PnP tilt; a 5-6 cm marker gives a few degrees of noise)
  title / text   tracking state, update rate, 1-sigma of the position from the EKF, and the JITTER: the noise of x, y, z, yaw over the last `jitter_s`
                 seconds [mm / deg] after removing the real motion (quadratic fit); the number to compare settings with (a marker lying still: a few mm)
Keys: SPACE pause, c clear. `csv:=path` also writes every sample to a CSV file, `png:=path` saves the figure every 5 s.
"""
import collections
import math
import time

import matplotlib
import numpy as np

matplotlib.use("Qt5Agg")
import matplotlib.pyplot as plt  # noqa: E402
import rclpy  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.node import Node  # noqa: E402

COLOURS = ["#1f77b4", "#d62728", "#2ca02c", "#9467bd", "#ff7f0e", "#17becf", "#8c564b", "#e377c2", "#7f7f7f", "#bcbd22"]


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def roll_pitch_of(q):
    """ZYX Euler roll, pitch [rad] (same convention as geometry.rot_zyx / rpy_from_R)."""
    roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
    return roll, pitch


class Track:
    def __init__(self, maxlen=6000):
        self.t = collections.deque(maxlen=maxlen)
        self.p = collections.deque(maxlen=maxlen)      # x, y, z
        self.yaw = collections.deque(maxlen=maxlen)    # rad, unwrapped
        self.rp = collections.deque(maxlen=maxlen)     # roll, pitch [rad]
        self.speed = collections.deque(maxlen=maxlen)
        self.sigma = 0.0
        self.last = None


class PlotNode(Node):
    def __init__(self):
        super().__init__("aruco_plot")
        self.declare_parameter("drones", [1])
        self.declare_parameter("window_s", 30.0)
        self.declare_parameter("trail_s", 10.0)
        self.declare_parameter("jitter_s", 2.0)
        self.declare_parameter("room", 3.0)
        self.declare_parameter("csv", "")
        self.declare_parameter("png", "")
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.drones = [int(d) for d in g("drones")]
        self.window, self.trail, self.jitter_s, self.room = float(g("window_s")), float(g("trail_s")), float(g("jitter_s")), float(g("room"))
        self.t0 = time.monotonic()
        self.next_png = 8.0
        self.tracks = {d: Track() for d in self.drones}
        self.paused = False
        self.png = g("png")
        self.csv = open(g("csv"), "w") if g("csv") else None
        if self.csv:
            self.csv.write("t,drone,x,y,z,roll_deg,pitch_deg,yaw_deg,vx,vy,vz,sigma_m\n")
        for d in self.drones:
            self.create_subscription(Odometry, "/drone%d/odom_filtered" % d, lambda m, d=d: self._on_odom(m, d), 20)
        self._build()

    # ---- data ----------------------------------------------------------------------
    def _on_odom(self, m, d):
        if self.paused:
            return
        t = time.monotonic() - self.t0
        tr = self.tracks[d]
        p = m.pose.pose.position
        yaw = yaw_of(m.pose.pose.orientation)
        if tr.yaw:
            yaw = tr.yaw[-1] + (yaw - tr.yaw[-1] + math.pi) % (2 * math.pi) - math.pi      # unwrap
        v = m.twist.twist.linear
        tr.t.append(t)
        tr.p.append((p.x, p.y, p.z))
        tr.yaw.append(yaw)
        roll, pitch = roll_pitch_of(m.pose.pose.orientation)
        tr.rp.append((roll, pitch))
        tr.speed.append(math.sqrt(v.x ** 2 + v.y ** 2 + v.z ** 2))
        tr.sigma = math.sqrt(max(m.pose.covariance[0], 0.0))
        tr.last = t
        if self.csv:
            self.csv.write("%.4f,%d,%.5f,%.5f,%.5f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.5f\n" % (
                t, d, p.x, p.y, p.z, math.degrees(roll), math.degrees(pitch), math.degrees(yaw), v.x, v.y, v.z, tr.sigma))

    # ---- figure --------------------------------------------------------------------
    def _build(self):
        plt.rcParams.update({"font.size": 9, "toolbar": "None"})
        self.fig = plt.figure("magis_aruco odometry", figsize=(13, 9.5))
        gs = self.fig.add_gridspec(6, 2, width_ratios=[1, 1.5], hspace=0.55, wspace=0.18, left=0.06, right=0.98, top=0.94, bottom=0.06)
        self.ax_map = self.fig.add_subplot(gs[:4, 0])
        self.ax = {k: self.fig.add_subplot(gs[i, 1]) for i, k in enumerate(("x", "y", "z", "yaw", "roll", "pitch"))}
        self.ax_txt = self.fig.add_subplot(gs[4:, 0])
        self.ax_txt.axis("off")
        h = self.room / 2.0
        m = self.ax_map
        m.set_aspect("equal")
        m.set_xlim(-h - 0.3, h + 0.3)
        m.set_ylim(-h - 0.3, h + 0.3)
        m.add_patch(plt.Rectangle((-h, -h), self.room, self.room, fill=False, ec="#d4a017", lw=2, label="room"))
        fx, fy = 0.70 * 2.0, 0.40 * 2.0               # camera footprint at 1 m flight height (2 m below the roof camera)
        m.add_patch(plt.Rectangle((-fx, -fy), 2 * fx, 2 * fy, fill=False, ec="grey", ls="--", lw=1))
        m.text(-fx, fy + 0.03, "camera view at 1 m", color="grey", fontsize=8)
        m.axhline(0, c="#dddddd", lw=0.6)
        m.axvline(0, c="#dddddd", lw=0.6)
        m.set_xlabel("x east (m)")
        m.set_ylabel("y north (m)")
        m.set_title("top-down map (last %.0f s)" % self.trail)
        self.l = {}
        for i, d in enumerate(self.drones):
            c = COLOURS[i % len(COLOURS)]
            self.l[d] = dict(
                trail=m.plot([], [], "-", c=c, lw=1.2, alpha=0.6)[0], dot=m.plot([], [], "o", c=c, ms=9, label="drone%d" % d)[0],
                **{k: self.ax[k].plot([], [], "-", c=c, lw=1.1)[0] for k in self.ax})
        m.legend(loc="lower right", fontsize=8)
        for k, lab in (("x", "x (m)"), ("y", "y (m)"), ("z", "z (m)"), ("yaw", "yaw (deg)"), ("roll", "roll (deg)"), ("pitch", "pitch (deg)")):
            self.ax[k].set_ylabel(lab)
            self.ax[k].grid(alpha=0.3)
        self.ax["pitch"].set_xlabel("seconds ago")
        self.txt = self.ax_txt.text(0.0, 1.0, "", va="top", ha="left", family="monospace", fontsize=9)
        self.fig.canvas.mpl_connect("key_press_event", self._key)
        plt.show(block=False)

    def _key(self, e):
        if e.key == " ":
            self.paused = not self.paused
        elif e.key == "c":
            for tr in self.tracks.values():
                tr.t.clear(), tr.p.clear(), tr.yaw.clear(), tr.rp.clear(), tr.speed.clear()

    def _jitter(self, tr, now):
        idx = [i for i, t in enumerate(tr.t) if now - t <= self.jitter_s]
        if len(idx) < 10:
            return None
        t = np.array([tr.t[i] for i in idx])
        t = t - t[-1]
        P = np.array([tr.p[i] for i in idx])
        y = np.degrees(np.array([tr.yaw[i] for i in idx]))
        rp = np.degrees(np.array([tr.rp[i] for i in idx]))

        def resid(v):                          # real motion removed: what is left after a quadratic fit is noise
            return float((v - np.polyval(np.polyfit(t, v, 2), t)).std())
        return (1e3 * np.array([resid(P[:, k]) for k in range(3)]), resid(y), (len(idx) - 1) / max(t[-1] - t[0], 1e-6),
                resid(rp[:, 0]), resid(rp[:, 1]))

    def redraw(self):
        now = time.monotonic() - self.t0
        lines = []
        title = []
        for i, d in enumerate(self.drones):
            tr, l = self.tracks[d], self.l[d]
            if tr.t:
                t = np.array(tr.t)
                keep = t >= now - self.window
                age = t[keep] - now
                P = np.array(tr.p)[keep]
                yaw = (np.degrees(np.array(tr.yaw))[keep] + 180.0) % 360.0 - 180.0
                jump = np.abs(np.diff(yaw, prepend=yaw[:1])) > 180.0          # break the line at the wrap
                yaw = np.where(jump, np.nan, yaw)
                RP = np.degrees(np.array(tr.rp))[keep]
                for k, series in (("x", P[:, 0]), ("y", P[:, 1]), ("z", P[:, 2]), ("yaw", yaw), ("roll", RP[:, 0]), ("pitch", RP[:, 1])):
                    l[k].set_data(age, series)
                tk = t >= now - self.trail
                Pt = np.array(tr.p)[tk]
                l["trail"].set_data(Pt[:, 0], Pt[:, 1])
                l["dot"].set_data(Pt[-1:, 0], Pt[-1:, 1])
            fresh = tr.last is not None and now - tr.last < 0.5
            j = self._jitter(tr, now) if fresh else None
            lines.append("drone%d  %s" % (d, "TRACKING" if fresh else "NOT TRACKING (no odom_filtered)"))
            if fresh and tr.p:
                x, y, z = tr.p[-1]
                lines.append("  pos  %+.3f %+.3f %+.3f m   speed %.2f m/s" % (x, y, z, tr.speed[-1]))
                r, pt = np.degrees(tr.rp[-1])
                lines.append("  roll %+.1f  pitch %+.1f  yaw %+.1f deg" % (r, pt, (math.degrees(tr.yaw[-1]) + 180.0) % 360.0 - 180.0))
                lines.append("  EKF 1-sigma %.1f mm%s" % (1e3 * tr.sigma, "" if j is None else "   rate %.0f Hz" % j[2]))
                if j is not None:
                    lines.append("  JITTER (noise, %.0f s): x %.1f y %.1f z %.1f mm" % (self.jitter_s, *j[0]))
                    lines.append("                     roll %.2f pitch %.2f yaw %.2f deg" % (j[3], j[4], j[1]))
            title.append("drone%d %s" % (d, "ok" if fresh else "LOST"))
        for k in self.ax:
            self.ax[k].set_xlim(-self.window, 0)
            self.ax[k].relim()
            self.ax[k].autoscale_view(scalex=False)
        self.txt.set_text("\n".join(lines) + ("\n\n[paused]" if self.paused else "\n\nSPACE pause, c clear"))
        self.fig.suptitle("camera odometry /droneK/odom_filtered   " + "  |  ".join(title), fontsize=11)
        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()


def main(args=None):
    rclpy.init(args=args)
    node = PlotNode()
    last = 0.0
    try:
        while rclpy.ok() and plt.fignum_exists(node.fig.number):
            rclpy.spin_once(node, timeout_sec=0.02)
            if time.monotonic() - last > 0.1:
                node.redraw()
                last = time.monotonic()
            if node.png and time.monotonic() - node.t0 > node.next_png:
                node.fig.savefig(node.png, dpi=80)
                node.next_png += 5.0
    except KeyboardInterrupt:
        pass
    finally:
        if node.csv:
            node.csv.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

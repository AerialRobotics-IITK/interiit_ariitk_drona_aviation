"""eval_node: raw detection vs EKF vs mocap truth, live.

Subscribes, for every drone K (K = ArUco id):
  /ekf2/droneK/odom                    the EKF           (nav_msgs/Odometry)
  /raw_aruco_detection/droneK/odom     the raw detection (nav_msgs/Odometry)
  /eval/truth/droneK/odom              the truth         (truth_node)
  /ekf2/droneK/diag                    the EKF status and its learned biases
  /droneK/magisros/imu/data            the drone's own IMU (accelerometer, gyro; body FLU), the EKF's prediction input
  /droneK/magisros/attitude            the flight controller's own roll / pitch / yaw, an EKF input
and does four things:
  * publishes the errors (estimate - truth, the truth interpolated to the stamp of the estimate):
      /eval/error/<ekf|raw>/droneK/<position|velocity|orientation>   Vector3Stamped (m, m/s, rad: roll pitch yaw)
  * every stats_period_s logs the running RMSE and publishes it on /eval/stats (DiagnosticArray)
  * writes the three series, the EKF status, the IMU, the FC attitude and the EKF diagnostics of every drone into run_dir as CSV
  * plot:=true opens two live windows per drone:
      1. 3 x 3: position, velocity, orientation (with the FC's roll / pitch) and the top view x-y; truth, raw, EKF in one graph; under it
         the error table: mean (= offset) and rmse of x y z, vx vy vz, roll pitch yaw over the window, and the whole-run rmse
      2. the IMU: accelerometer and gyro x y z against what the mocap says they should read, |a| against g, the EKF accelerometer bias,
         and their numbers (live.imu_window: false = no second window)
"""
import bisect
import collections
import os
import threading
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from . import config
from .core import COLUMNS, Series, expected_specific_force, window_stats
from magis_mocap_udp.se3 import quat_to_R, rpy_from_R, wrap

BEST_EFFORT = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=50)
SOURCES = ("ekf", "raw")
GRAVITY = 9.80665          # = magisros imu.py


def stamp_of(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def row_of(m):
    """Odometry -> (t, p, v, q, w); v is NaN where the message says it is unknown (twist covariance[0] < 0); w = twist.angular."""
    p, o, l, a = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear, m.twist.twist.angular
    v = np.array([l.x, l.y, l.z]) if m.twist.covariance[0] >= 0 else np.full(3, np.nan)
    return stamp_of(m.header), np.array([p.x, p.y, p.z]), v, np.array([o.x, o.y, o.z, o.w]), np.array([a.x, a.y, a.z])


class Track(object):
    """Rows (t, vector) of one stream, trimmed to keep_s seconds: the IMU, the FC attitude, the EKF biases, the window errors."""

    def __init__(self, keep_s):
        self.keep, self.t, self.y = keep_s, collections.deque(), collections.deque()

    def add(self, t, y):
        if self.t and t < self.t[-1]:
            return False
        self.t.append(t)
        self.y.append(np.asarray(y, float))
        while self.t and self.t[0] < t - self.keep:
            self.t.popleft()
            self.y.popleft()
        return True

    def since(self, t_from):
        """(t (N,), y (N,D)) newer than t_from."""
        if not self.t:
            return np.zeros(0), None
        t = np.fromiter(self.t, float)
        i = int(np.searchsorted(t, t_from))
        return t[i:], (np.stack(list(self.y)[i:]) if i < len(t) else None)


class Buffer(object):
    """Latest rows of one source: python lists (cheap append / bisect), trimmed to keep_s seconds."""

    def __init__(self, keep_s):
        self.keep, self.t, self.p, self.v, self.q, self.w = keep_s, [], [], [], [], []

    def add(self, t, p, v, q, w=None):
        if self.t and t <= self.t[-1]:
            return False
        self.t.append(t), self.p.append(p), self.v.append(v), self.q.append(q), self.w.append(np.zeros(3) if w is None else w)
        while self.t and self.t[0] < t - self.keep:
            for lst in (self.t, self.p, self.v, self.q, self.w):
                del lst[0]
        return True

    def rates(self, t_from):
        """(t, w (N,3)) newer than t_from: the body rates of the message (twist.angular)."""
        i = bisect.bisect_left(self.t, t_from)
        return np.asarray(self.t[i:], float), (np.asarray(self.w[i:], float) if i < len(self.t) else None)

    def series(self, t_from=None):
        if not self.t:
            return Series()
        i = 0 if t_from is None else bisect.bisect_left(self.t, t_from)
        return Series(self.t[i:], self.p[i:], self.v[i:], self.q[i:])

    def at(self, tq, max_gap):
        """(p, v, q) at tq by linear interpolation, or None (outside, or across a gap)."""
        i = bisect.bisect_left(self.t, tq)
        if i <= 0 or i >= len(self.t) or self.t[i] - self.t[i - 1] > max_gap:
            return None
        a = (tq - self.t[i - 1]) / max(self.t[i] - self.t[i - 1], 1e-9)
        q0, q1 = self.q[i - 1], self.q[i]
        if float(q0 @ q1) < 0:
            q1 = -q1
        q = q0 * (1 - a) + q1 * a
        return self.p[i - 1] * (1 - a) + self.p[i] * a, self.v[i - 1] * (1 - a) + self.v[i] * a, q / np.linalg.norm(q)


class Running(object):
    """Running sums of the errors of one drone and source."""

    def __init__(self):
        self.n = self.nv = 0
        self.sp = np.zeros(3)
        self.sv = np.zeros(3)
        self.sr = np.zeros(3)
        self.maxp = 0.0

    def add(self, ep, ev, er):
        self.n += 1
        self.sp += ep ** 2
        self.sr += er ** 2
        self.maxp = max(self.maxp, float(np.linalg.norm(ep)))
        if np.all(np.isfinite(ev)):
            self.nv += 1
            self.sv += ev ** 2

    def rmse(self):
        if self.n == 0:
            return None
        pos = np.sqrt(self.sp / self.n)
        vel = np.sqrt(self.sv / self.nv) if self.nv else np.full(3, np.nan)
        return pos, float(np.sqrt(np.sum(self.sp) / self.n)), vel, np.degrees(np.sqrt(self.sr / self.n)), self.maxp


class EvalNode(Node):
    def __init__(self):
        super().__init__("eval_node")
        self.declare_parameter("config", "")
        self.declare_parameter("drones", [1])
        self.declare_parameter("run_dir", "")
        self.declare_parameter("plot_drone", 0)
        self.declare_parameter("plot_drones", [0])
        cfg = config.load(self.get_parameter("config").value)
        self.cfg = cfg
        self.drones = [int(d) for d in self.get_parameter("drones").value]
        self.max_gap = float(cfg["compare"]["max_truth_gap_s"])
        self.warmup = float(cfg["compare"]["warmup_s"])
        self.window = float(cfg["live"]["window_s"])
        keep = max(self.window * 2.0, 20.0)
        self.lock = threading.Lock()
        self.buf = {(k, s): Buffer(keep) for k in self.drones for s in ("truth", "ekf", "raw")}
        self.imu = {k: Track(keep) for k in self.drones}          # [ax ay az gx gy gz]  m/s^2, rad/s, body FLU
        self.fc = {k: Track(keep) for k in self.drones}           # [roll pitch yaw] rad, the flight controller's own estimate
        self.bias = {k: Track(keep) for k in self.drones}         # [abx aby abz gbx gby gbz] the EKF's learned biases (diag, 1 Hz)
        self.ekf_diag = {}                                         # drone -> the latest diag values
        self.werr = {(k, s): Track(self.window) for k in self.drones for s in SOURCES}   # [ep ev er] of the last window
        self.pending = {(k, s): collections.deque(maxlen=400) for k in self.drones for s in SOURCES}
        self.run = {(k, s): Running() for k in self.drones for s in SOURCES}
        self.first_t, self.status, self.counts = {}, {}, collections.Counter()
        self.err_pub = {}
        self.run_dir = os.path.expanduser(self.get_parameter("run_dir").value)
        self.files = {}
        t = cfg["topics"]
        for k in self.drones:
            for s in ("truth", "ekf", "raw"):
                self.create_subscription(Odometry, config.topic(t[s], k), lambda m, k=k, s=s: self._on_odom(k, s, m), BEST_EFFORT)
                self._open_csv(k, s)
            self.create_subscription(DiagnosticArray, config.topic(t["ekf_diag"], k), lambda m, k=k: self._on_diag(k, m), 10)
            self.create_subscription(Imu, config.topic(t["imu"], k), lambda m, k=k: self._on_imu(k, m), BEST_EFFORT)
            self.create_subscription(Vector3Stamped, config.topic(t["attitude"], k), lambda m, k=k: self._on_fc(k, m), BEST_EFFORT)
            self._open_status(k)
            self._open_extra(k)
            for s in SOURCES:
                for q in ("position", "velocity", "orientation"):
                    self.err_pub[(k, s, q)] = self.create_publisher(
                        Vector3Stamped, "%s/%s/drone%d/%s" % (t["error_prefix"], s, k, q), 20)
        self.stats_pub = self.create_publisher(DiagnosticArray, t["stats"], 10)
        self.create_timer(float(cfg["stats_period_s"]), self._stats)
        self.get_logger().info("evaluating drones %s: ekf vs raw vs truth%s" % (
            self.drones, ", writing %s" % self.run_dir if self.run_dir else " (no run_dir: nothing is saved)"))

    # ---- files
    def _open_csv(self, k, s):
        if not self.run_dir:
            return
        os.makedirs(self.run_dir, exist_ok=True)
        f = open(os.path.join(self.run_dir, "%s_drone%d.csv" % (s, k)), "w")
        f.write(",".join(COLUMNS) + "\n")
        self.files[(k, s)] = f

    def _open_status(self, k):
        if self.run_dir:
            f = open(os.path.join(self.run_dir, "status_drone%d.csv" % k), "w")
            f.write("t,status\n")
            self.files[(k, "status")] = f

    def _open_extra(self, k):
        """imu_droneK.csv (magisros IMU), fc_attitude_droneK.csv (the FC's roll pitch yaw), ekf_diag_droneK.csv (the EKF's biases, 1 Hz)."""
        if not self.run_dir:
            return
        for key, name, head in (("imu", "imu", "t,ax,ay,az,gx,gy,gz"), ("fc", "fc_attitude", "t,roll,pitch,yaw"),
                                ("diag", "ekf_diag", "t,status,abx,aby,abz,gbx,gby,gbz,cam_z_bias,pos_sigma,horizon,camera_age")):
            f = open(os.path.join(self.run_dir, "%s_drone%d.csv" % (name, k)), "w")
            f.write(head + "\n")
            self.files[(k, key)] = f

    # ---- inputs
    def _on_odom(self, k, s, m):
        t, p, v, q, w = row_of(m)
        with self.lock:
            if not self.buf[(k, s)].add(t, p, v, q, w):
                return
            self.first_t.setdefault(k, t)
            self.counts[(k, s)] += 1
            f = self.files.get((k, s))
            if f is not None:
                f.write("%.6f,%s,%s,%s\n" % (t, ",".join("%.6f" % x for x in p),
                                             ",".join("" if not np.isfinite(x) else "%.6f" % x for x in v),
                                             ",".join("%.8f" % x for x in q)))
            if s == "truth":
                for src in SOURCES:
                    self._flush(k, src)
            else:
                self.pending[(k, s)].append((t, p, v, q, m.header))
                self._flush(k, s)

    def _flush(self, k, s):
        """Errors of the queued estimates whose truth has arrived (the truth is newer than the estimate stamp)."""
        truth, q = self.buf[(k, "truth")], self.pending[(k, s)]
        while q:
            t, p, v, qe, header = q[0]
            if not truth.t or truth.t[-1] < t:
                if truth.t and t - truth.t[-1] > 1.0:
                    q.popleft()                  # the truth stopped: do not wait for it
                    continue
                break
            q.popleft()
            ref = truth.at(t, self.max_gap)
            if ref is None:
                continue
            ep = p - ref[0]
            ev = v - ref[1]
            er = wrap(rpy_from_R(quat_to_R(qe)) - rpy_from_R(quat_to_R(ref[2])))
            if t - self.first_t.get(k, t) >= self.warmup:
                self.run[(k, s)].add(ep, ev, er)
            self.werr[(k, s)].add(t, np.concatenate([ep, ev, er]))
            for name, vec in (("position", ep), ("velocity", ev), ("orientation", er)):
                out = Vector3Stamped()
                out.header = header
                out.vector.x, out.vector.y, out.vector.z = (float(x) if np.isfinite(x) else float("nan") for x in vec)
                self.err_pub[(k, s, name)].publish(out)

    def _on_imu(self, k, m):
        a, g = m.linear_acceleration, m.angular_velocity
        t, row = stamp_of(m.header), (a.x, a.y, a.z, g.x, g.y, g.z)
        with self.lock:
            if not self.imu[k].add(t, row):
                return
            self.counts[(k, "imu")] += 1
            f = self.files.get((k, "imu"))
            if f is not None:
                f.write("%.6f,%s\n" % (t, ",".join("%.5f" % x for x in row)))

    def _on_fc(self, k, m):
        t, row = stamp_of(m.header), (m.vector.x, m.vector.y, m.vector.z)
        with self.lock:
            if not self.fc[k].add(t, row):
                return
            self.counts[(k, "fc")] += 1
            f = self.files.get((k, "fc"))
            if f is not None:
                f.write("%.6f,%s\n" % (t, ",".join("%.6f" % x for x in row)))

    @staticmethod
    def _diag_values(st):
        """The numbers of the EKF diag status we show: accel / gyro bias (3 each), camera z bias, position sigma, horizon, camera age."""
        kv = {x.key: x.value for x in st.values}

        def vec(key):
            try:
                v = np.array([float(x) for x in kv[key].split()])
                return v if len(v) == 3 else None
            except (KeyError, ValueError):
                return None

        def num(key):
            try:
                return float(kv[key])
            except (KeyError, ValueError):
                return float("nan")
        return dict(accel_bias=vec("accel_bias"), gyro_bias=vec("gyro_bias"), cam_z_bias=num("cam_z_bias_m"),
                    pos_sigma=num("pos_sigma_m"), horizon=num("horizon_s"), camera_age=num("camera_age_s"))

    def _on_diag(self, k, m):
        for st in m.status:
            if st.name.startswith("drone%d " % k):
                now = self.get_clock().now().nanoseconds * 1e-9
                d = self._diag_values(st)
                with self.lock:
                    self.ekf_diag[k] = d
                    if d["accel_bias"] is not None and d["gyro_bias"] is not None:
                        self.bias[k].add(now, np.concatenate([d["accel_bias"], d["gyro_bias"]]))
                    f = self.files.get((k, "diag"))
                    if f is not None:
                        ab = d["accel_bias"] if d["accel_bias"] is not None else np.full(3, np.nan)
                        gb = d["gyro_bias"] if d["gyro_bias"] is not None else np.full(3, np.nan)
                        f.write("%.6f,%s,%s,%s,%.5g,%.5g,%.5g,%.5g\n" % (
                            now, st.message, ",".join("%.5g" % x for x in ab), ",".join("%.5g" % x for x in gb),
                            d["cam_z_bias"], d["pos_sigma"], d["horizon"], d["camera_age"]))
                if self.status.get(k) != st.message:
                    self.status[k] = st.message
                    f = self.files.get((k, "status"))
                    if f is not None:
                        f.write("%.6f,%s\n" % (now, st.message))
                    self.get_logger().info("drone%d EKF: %s" % (k, st.message))

    # ---- statistics
    def _stats(self):
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        for k in self.drones:
            for s in SOURCES:
                r = self.run[(k, s)].rmse()
                if r is None:
                    continue
                pos, p3, vel, rpy, mx = r
                st = DiagnosticStatus(level=DiagnosticStatus.OK, name="drone%d %s vs truth" % (k, s),
                                      message="pos rmse %.1f mm" % (1e3 * p3))
                st.values = [KeyValue(key=n, value="%.4f" % x) for n, x in (
                    ("pos_rmse_x_m", pos[0]), ("pos_rmse_y_m", pos[1]), ("pos_rmse_z_m", pos[2]), ("pos_rmse_3d_m", p3),
                    ("pos_max_m", mx), ("vel_rmse_x", vel[0]), ("vel_rmse_y", vel[1]), ("vel_rmse_z", vel[2]),
                    ("roll_rmse_deg", rpy[0]), ("pitch_rmse_deg", rpy[1]), ("yaw_rmse_deg", rpy[2]), ("n", self.run[(k, s)].n))]
                arr.status.append(st)
                self.get_logger().info(
                    "drone%d %-3s pos rmse x %.1f y %.1f z %.1f | 3D %.1f mm (max %.0f) | vel %.1f/%.1f/%.1f cm/s | rpy %.2f/%.2f/%.2f deg  (n=%d)" % (
                        k, s, 1e3 * pos[0], 1e3 * pos[1], 1e3 * pos[2], 1e3 * p3, 1e3 * mx, 100 * vel[0], 100 * vel[1], 100 * vel[2],
                        rpy[0], rpy[1], rpy[2], self.run[(k, s)].n))
            have = [s for s in ("truth", "raw", "ekf", "imu", "fc") if self.counts[(k, s)]]
            missing = [s for s in ("truth", "raw", "ekf", "imu", "fc") if s not in have]
            if missing:
                self.get_logger().warn("drone%d: nothing received yet from %s" % (k, ", ".join(missing)))
        if arr.status:
            self.stats_pub.publish(arr)
        for f in self.files.values():
            f.flush()

    def snapshot(self, k, window_s):
        """{source: Series} of the last window_s seconds and the newest time, for the live plot."""
        with self.lock:
            newest = max([b.t[-1] for (kk, _), b in self.buf.items() if kk == k and b.t] or [0.0])
            data = {s: self.buf[(k, s)].series(newest - window_s) for s in ("truth", "raw", "ekf")}
        return data, newest

    def header_text(self, k):
        with self.lock:
            n = {s: self.counts[(k, s)] for s in ("truth", "raw", "ekf", "imu", "fc")}
        return "drone%d   EKF: %s   messages  truth %d  raw %d  ekf %d  imu %d  fc attitude %d" % (
            k, self.status.get(k, "?"), n["truth"], n["raw"], n["ekf"], n["imu"], n["fc"])

    def imu_snapshot(self, k, t_from):
        """The IMU streams newer than t_from, for plots.update_imu / update_fc (see there for the keys)."""
        with self.lock:
            ti, yi = self.imu[k].since(t_from)
            tf, yf = self.fc[k].since(t_from)
            tb, yb = self.bias[k].since(t_from)
            truth = self.buf[(k, "truth")].series(t_from)
            tw, w = self.buf[(k, "truth")].rates(t_from)
        out = dict(t=ti, acc=None if yi is None else yi[:, :3], gyro=None if yi is None else yi[:, 3:],
                   fc_t=tf, fc=yf, bias_t=tb, accel_bias=None if yb is None else yb[:, :3], w_t=tw, w=w)
        out["exp_t"], ex = expected_specific_force(truth.t, truth.v, truth.q, GRAVITY)
        out["exp_acc"] = ex if len(ex) else None
        out["truth_rp"] = truth.rpy()[:, :2] if len(truth) else None
        return out

    def window_tables(self, k, newest):
        """(text under the main window, text under the IMU window) for the last live.window_s seconds."""
        from . import plots
        t_from = newest - self.window
        with self.lock:
            st = {}
            for s in SOURCES:
                _, e = self.werr[(k, s)].since(t_from)
                st[s] = window_stats(e[:, :3], e[:, 3:6], e[:, 6:]) if e is not None else None
            run = {}
            for s in SOURCES:
                r = self.run[(k, s)].rmse()
                run[s] = None if r is None else (r[0], r[1], r[2], r[3])
            diag = dict(self.ekf_diag.get(k, {}))
            diag["status"] = self.status.get(k, "?")
        im = self.imu_snapshot(k, t_from)
        means = {}
        if im["acc"] is not None and len(im["acc"]):
            means.update(acc=im["acc"].mean(0), amag=float(np.linalg.norm(im["acc"], axis=1).mean()), gyro=im["gyro"].mean(0))
        if im["exp_acc"] is not None:
            means["exp_acc"] = im["exp_acc"].mean(0)
        if im["fc"] is not None and im["truth_rp"] is not None and len(im["fc"]):
            means.update(fc_rp=im["fc"][:, :2].mean(0), truth_rp=im["truth_rp"].mean(0))
        main = plots.table_text(self.window, st, run, imu={k2: v for k2, v in means.items() if k2 in ("fc_rp", "truth_rp")},
                                ekf={"status": diag["status"], "cam_z_bias": diag.get("cam_z_bias")})
        imu = plots.table_text(self.window, None, None, imu=means, ekf=diag)
        return main, imu

    def close(self):
        for f in self.files.values():
            f.close()


def run_plot(node, drones, cfg):
    """Two live windows per drone (each drone is compared with its own mocap body, never mixed):
      1. 3 x 3 curves (position x y z, velocity x y z, roll pitch yaw [deg] with the FC's roll / pitch), the top view x-y and, under them,
         the error table of the last window_s seconds
      2. (live.imu_window) the IMU: accelerometer and gyro against the mocap, |a| against g, the EKF accelerometer bias, their numbers
    Returns when the windows are closed."""
    import matplotlib
    matplotlib.use("Qt5Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    from . import plots
    window = float(cfg["live"]["window_s"])
    with_imu = bool(cfg["live"]["imu_window"])
    anims = []
    for drone in ([drones] if isinstance(drones, int) else drones):
        fig, axes, lines = plots.new_figure("drone%d: raw detection vs EKF vs mocap (last %.0f s)" % (drone, window), fc=True, table=True)
        ifig = ilines = None
        if with_imu:
            ifig, ilines = plots.new_imu_figure("drone%d: IMU (magisros) vs mocap (last %.0f s)" % (drone, window))
            try:
                ifig.canvas.manager.set_window_title("drone%d IMU" % drone)
                fig.canvas.manager.set_window_title("drone%d position" % drone)
            except AttributeError:
                pass

        def refresh(_, drone=drone, fig=fig, axes=axes, lines=lines, ifig=ifig, ilines=ilines):
            data, newest = node.snapshot(drone, window)
            if newest <= 0:
                return
            t_from = newest - window
            plots.update(fig, axes, lines, data, t0=newest, t_from=t_from, t_to=newest)
            im = node.imu_snapshot(drone, t_from)
            plots.update_fc(lines, im["fc_t"], im["fc"], newest, t_from, newest)
            main_text, imu_text = node.window_tables(drone, newest)
            plots.set_table(fig, main_text)
            fig.suptitle(node.header_text(drone), fontsize=10)
            fig.canvas.draw_idle()
            if ifig is not None:
                plots.update_imu(ifig, ilines, im, newest, t_from, newest)
                plots.set_table(ifig, imu_text)
                ifig.suptitle(node.header_text(drone), fontsize=10)
                ifig.canvas.draw_idle()

        anims.append(FuncAnimation(fig, refresh, interval=1000.0 / float(cfg["live"]["refresh_hz"]), cache_frame_data=False))
        fig._anim = anims[-1]
    plt.show()


def main(args=None):
    rclpy.init(args=args)
    node = EvalNode()
    plotted = [int(d) for d in node.get_parameter("plot_drones").value if int(d) > 0] or (
        [int(node.get_parameter("plot_drone").value)] if int(node.get_parameter("plot_drone").value) else [])
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        if plotted:
            threading.Thread(target=executor.spin, daemon=True).start()
            run_plot(node, plotted, node.cfg)          # returns when the windows are closed
        else:
            executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

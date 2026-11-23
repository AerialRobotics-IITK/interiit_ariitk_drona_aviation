#!/usr/bin/env python3
"""Grade every estimator in a recording against Gazebo truth (needs numpy; matplotlib for the plots; no ROS).

  ekf2_analyse.py <recording dir> [--out DIR] [--title T] [--drones 1,2]
  ekf2_analyse.py <recording dir> --extra NAME=FILE_{k}.csv ...    also grade ekf2_replay outputs ({k} = drone)

Recording = the CSV files of ekf2_recorder (include/magis_fusion/io/recording.hpp): d<K>_<label>.csv.

SOURCES (whatever the recording contains), per drone:
  pnp           raw camera: per-frame PnP of the MARKER CENTRE   position (graded against truth base_link + R (0,0,dz)),
                (published by the px4 filter)                    yaw
  aruco_ekf     the magis_aruco EKF (/droneK/odom_in)       position, velocity, yaw (+ roll/pitch from its accel)
  ekf2_px4      this package, PX4-only                           position, velocity, roll / pitch / yaw, body rates
  ekf2_cascade  this package, cascade                            idem
  odom          what the controller flew on (/droneK/odom)       position, velocity
  fc_att        the flight controller's MSP_ATTITUDE             roll / pitch (yaw is magnetic: offset removed)
  imu_gyro      raw MSP_RAW_IMU gyro                             body rates

METRICS against truth interpolated at the estimate's STAMP, only while airborne (truth z > 0.15 m):
  position x / y / z and 3D: RMSE, p95, max  -  velocity x / y / z RMSE  -  roll / pitch / yaw RMSE
  body rates p / q / r RMSE  -  HOVER (truth speed < 0.05 m/s) and MOVING (> 0.15 m/s) separately
  "incl. latency": 3D RMSE against truth at the ARRIVAL time (what a controller actually gets)
  availability: share of airborne time with an estimate younger than 0.1 s
Writes <out>/report.md, <out>/metrics.json and <out>/errors_drone<K>.png.
"""
import argparse
import glob
import json
import math
import os
import re
import sys

import numpy as np

AIRBORNE_Z = 0.15
HOVER_V, MOVING_V = 0.05, 0.15
MARKER_DZ = 0.032
ODOM_SOURCES = ("pnp", "aruco_ekf", "ekf2_px4", "ekf2_cascade", "odom")


# ------------------------------------------------------------------------------------------------ maths
def rot(q):
    """[w, x, y, z] -> 3x3 rotation (body -> world)."""
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def euler(q):
    """[w, x, y, z] -> (roll, pitch, yaw), ZYX."""
    w, x, y, z = q / np.linalg.norm(q)
    return (math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
            math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))),
            math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def rms(x):
    x = np.asarray(x, float)
    if x.ndim == 2:
        x = x[np.all(np.isfinite(x), axis=1)]
        return np.sqrt(np.mean(x ** 2, axis=0)) if len(x) else np.full(x.shape[1], np.nan)
    x = x[np.isfinite(x)]
    return float(np.sqrt(np.mean(x ** 2))) if len(x) else float("nan")


# ------------------------------------------------------------------------------------------------ loading
def read_csv(path):
    if not os.path.isfile(path) or os.path.getsize(path) == 0:
        return None
    with open(path) as f:
        lines = f.read().splitlines()[1:]
    rows = []
    for ln in lines:
        try:
            rows.append([float(v) for v in ln.split(",")])
        except ValueError:                 # a run killed mid-line
            continue
    if not rows:
        return None
    n = max(set(len(r) for r in rows), key=[len(r) for r in rows].count)
    a = np.array([r for r in rows if len(r) == n])
    return a[np.argsort(a[:, 0], kind="stable")]


def load(folder):
    """{drone: {label: array}} from d<K>_<label>.csv."""
    rec = {}
    for path in sorted(glob.glob(os.path.join(folder, "d*_*.csv"))):
        m = re.match(r"d(\d+)_(.+)\.csv$", os.path.basename(path))
        if not m:
            continue
        a = read_csv(path)
        if a is not None:
            rec.setdefault(int(m.group(1)), {})[m.group(2)] = a
    return rec


class Truth:
    """Gazebo truth (p3d: angular velocity in the WORLD frame -> rotated to body here), interpolated."""

    def __init__(self, a):
        a = a[np.argsort(a[:, 1])]
        _, idx = np.unique(a[:, 1], return_index=True)
        a = a[idx]
        self.t, self.p, self.q, self.v = a[:, 1], a[:, 2:5], a[:, 5:9], a[:, 9:12]
        self.R = np.array([rot(q) for q in self.q])
        self.w_body = np.einsum("nji,nj->ni", self.R, a[:, 12:15])
        self.rpy = np.array([euler(q) for q in self.q])

    def at(self, t):
        """p, v, rpy, w_body, body z axis at times t (NaN outside the span)."""
        t = np.asarray(t, float)
        ok = (t >= self.t[0]) & (t <= self.t[-1])
        f = lambda x: np.column_stack([np.interp(t, self.t, x[:, i]) for i in range(x.shape[1])])   # noqa: E731
        out = [f(self.p), f(self.v),
               np.column_stack([np.interp(t, self.t, np.unwrap(self.rpy[:, i])) for i in range(3)]),
               f(self.w_body), f(self.R[:, :, 2])]
        for o in out:
            o[~ok] = np.nan
        return out


# ------------------------------------------------------------------------------------------------ grading
def phases(tp, tv):
    with np.errstate(invalid="ignore"):
        air = tp[:, 2] > AIRBORNE_Z
        speed = np.linalg.norm(tv, axis=1)
        return {"all": air, "hover": air & (speed < HOVER_V), "moving": air & (speed > MOVING_V)}


def grade_odom(rows, truth, has_vel, has_rp, has_rate, marker_dz=0.0):
    if rows is None or len(rows) < 10:
        return None
    ts, arr = rows[:, 1], rows[:, 0]
    tp, tv, trpy, tw, tz = truth.at(ts)
    if marker_dz:
        tp = tp + tz * marker_dz              # the camera sees the marker centre
    ph = phases(tp, tv)
    if ph["all"].sum() < 10:
        return None
    rpy = np.array([euler(q) for q in rows[:, 5:9]])
    ep = rows[:, 2:5] - tp
    erpy = np.degrees(wrap(rpy - trpy))
    tp_arr, _, _, _, tz_arr = truth.at(arr)
    ep_arr = rows[:, 2:5] - (tp_arr + tz_arr * marker_dz)
    m = {}
    for name, sel in ph.items():
        if sel.sum() < 5:
            continue
        n3 = np.linalg.norm(ep[sel], axis=1)
        r = {"n": int(sel.sum()), "pos_rmse": rms(ep[sel]), "pos3d_rmse": rms(n3),
             "pos3d_p95": float(np.percentile(n3, 95)), "pos3d_max": float(np.max(n3)),
             "pos3d_rmse_at_arrival": rms(np.linalg.norm(ep_arr[sel], axis=1)), "yaw_rmse": rms(erpy[sel, 2])}
        if has_vel:
            r["vel_rmse"] = rms((rows[:, 9:12] - tv)[sel])
        if has_rp:
            r["rp_rmse"] = rms(erpy[sel, :2])
        if has_rate:
            r["rate_rmse"] = rms(np.degrees(rows[:, 12:15] - tw)[sel])
        m[name] = r
    t_air = truth.t[truth.p[:, 2] > AIRBORNE_Z]
    if len(t_air):
        i = np.searchsorted(arr, t_air, side="right") - 1
        age = np.where(i >= 0, t_air - arr[np.maximum(i, 0)], np.inf)
        m["availability"] = float(np.mean(age < 0.1))
    m["series"] = {"t": ts, "ep": ep, "erpy": erpy, "air": ph["all"]}
    return m


def grade_fc_att(rows, truth):
    if rows is None or len(rows) < 10:
        return None
    tp, tv, trpy, _, _ = truth.at(rows[:, 1])
    ph = phases(tp, tv)
    e = np.degrees(wrap(rows[:, 2:5] - trpy))
    air = ph["all"]
    off = math.degrees(math.atan2(np.nanmean(np.sin(np.radians(e[air, 2]))), np.nanmean(np.cos(np.radians(e[air, 2])))))
    e[:, 2] = np.degrees(wrap(np.radians(e[:, 2] - off)))
    m = {"yaw_offset_deg": off}
    for name, sel in ph.items():
        if sel.sum() >= 5:
            m[name] = {"n": int(sel.sum()), "rp_rmse": rms(e[sel, :2]), "yaw_rmse": rms(e[sel, 2])}
    m["series"] = {"t": rows[:, 1], "erpy": e, "air": air}
    return m


def grade_gyro(rows, truth):
    if rows is None or len(rows) < 10:
        return None
    tp, tv, _, tw, _ = truth.at(rows[:, 1])
    ph = phases(tp, tv)
    return {name: {"n": int(sel.sum()), "rate_rmse": rms(np.degrees(rows[sel, 2:5] - tw[sel]))}
            for name, sel in ph.items() if sel.sum() >= 5}


def latency(rows):
    if rows is None or len(rows) < 5:
        return None
    d = rows[:, 0] - rows[:, 1]
    return float(np.median(d)), float(np.percentile(d, 95)), float(np.percentile(d, 99))


def grade_drone(rec, extra=None):
    truth = Truth(rec["truth"])
    res = {}
    srcs = list(ODOM_SOURCES) + sorted(k for k in rec if k.startswith("ekf2_") and k not in ODOM_SOURCES)
    for src in srcs:
        if src in rec:
            ekf = src.startswith("ekf2")
            res[src] = grade_odom(rec[src], truth, has_vel=ekf or src in ("aruco_ekf", "odom"),
                                  has_rp=ekf or src == "aruco_ekf", has_rate=ekf,
                                  marker_dz=MARKER_DZ if src == "pnp" else 0.0)
    for name, rows in (extra or {}).items():
        res[name] = grade_odom(rows, truth, True, True, True)
    res["fc_att"] = grade_fc_att(rec.get("att"), truth)
    res["imu_gyro"] = grade_gyro(rec.get("imu"), truth)
    return res


# ------------------------------------------------------------------------------------------------ report
def fmt(x, k=1, scale=1.0):
    if x is None:
        return "–"
    if np.ndim(x):
        return " / ".join(("%." + str(k) + "f") % (v * scale) for v in x)
    if not np.isfinite(x):
        return "–"
    return ("%." + str(k) + "f") % (x * scale)


TABLE_HEAD = ["| source | phase | pos RMSE x/y/z [mm] | 3D RMSE [mm] | 3D p95 | 3D max | 3D incl. latency | "
              "vel RMSE x/y/z [cm/s] | roll/pitch RMSE [deg] | yaw RMSE [deg] | rate RMSE p/q/r [deg/s] | avail. |",
              "|---|---|---|---|---|---|---|---|---|---|---|---|"]


def table_rows(res, phase_list=("all", "hover", "moving")):
    out = []
    for src, m in res.items():
        if not m:
            continue
        for ph in phase_list:
            a = m.get(ph)
            if not a:
                continue
            out.append("| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s |" % (
                src, ph, fmt(a.get("pos_rmse"), 1, 1e3), fmt(a.get("pos3d_rmse"), 1, 1e3),
                fmt(a.get("pos3d_p95"), 1, 1e3), fmt(a.get("pos3d_max"), 1, 1e3),
                fmt(a.get("pos3d_rmse_at_arrival"), 1, 1e3), fmt(a.get("vel_rmse"), 1, 1e2),
                fmt(a.get("rp_rmse"), 2), fmt(a.get("yaw_rmse"), 2), fmt(a.get("rate_rmse"), 2),
                fmt(m.get("availability"), 3) if ph == "all" else ""))
    return out


def mean_over_drones(results):
    """Mean of each metric over drones, per source and phase (max for the max)."""
    out = {}
    for src in sorted({s for r in results.values() for s in r}):
        ms = [r[src] for r in results.values() if r.get(src)]
        if not ms:
            continue
        agg = {}
        for ph in ("all", "hover", "moving"):
            items = [m[ph] for m in ms if ph in m]
            if not items:
                continue
            keys = [k for k in items[0] if k != "n" and all(k in it for it in items)]
            agg[ph] = {k: (np.max if k == "pos3d_max" else np.mean)([np.asarray(it[k], float) for it in items], axis=0)
                       for k in keys}
        if all("availability" in m for m in ms):
            agg["availability"] = float(np.mean([m["availability"] for m in ms]))
        out[src] = agg
    return out


def report(results, lat, path_md, title):
    L = ["# %s" % title, "",
         "Errors against Gazebo truth while airborne (truth z > %.2f m). HOVER = truth speed < %.2f m/s, MOVING > "
         "%.2f m/s. `pnp` is graded at the marker centre (32 mm above base_link). Mean over drones; 3D max = the "
         "largest of all drones." % (AIRBORNE_Z, HOVER_V, MOVING_V),
         "", "## All drones", ""] + TABLE_HEAD + table_rows(mean_over_drones(results), ("all", "moving")) + [""]
    for d in sorted(results):
        L += ["## drone%d" % d, ""]
        if lat.get(d):
            L += ["Latency arrival - stamp (median / p95 / p99): " + ", ".join(
                "%s %.0f / %.0f / %.0f ms" % (k, v[0] * 1e3, v[1] * 1e3, v[2] * 1e3)
                for k, v in lat[d].items() if v), ""]
        L += TABLE_HEAD + table_rows(results[d]) + [""]
    with open(path_md, "w") as f:
        f.write("\n".join(L) + "\n")
    return "\n".join(L)


def to_json(x):
    if isinstance(x, dict):
        return {str(k): to_json(v) for k, v in x.items() if k != "series"}
    if isinstance(x, (list, tuple)):
        return [to_json(v) for v in x]
    if isinstance(x, np.ndarray):
        return [float(v) for v in x]
    if isinstance(x, (np.floating, float)):
        return float(x)
    return x


def plots(results, out_dir):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return []
    colors = {"pnp": "#9aa0a6", "aruco_ekf": "#e8710a", "ekf2_px4": "#1a73e8", "ekf2_cascade": "#188038",
              "fc_att": "#a142f4", "odom": "#202124"}
    files = []
    for d, res in results.items():
        fig, ax = plt.subplots(6, 1, figsize=(13, 16), sharex=True)
        names = ["x [mm]", "y [mm]", "z [mm]", "roll [deg]", "pitch [deg]", "yaw [deg]"]
        t0 = min(m["series"]["t"][0] for m in res.values() if m and "series" in m)
        for src, m in res.items():
            if not m or "series" not in m or src == "odom":
                continue
            s = m["series"]
            t = s["t"] - t0
            col = colors.get(src)
            if "ep" in s:
                for i in range(3):
                    ax[i].plot(t, np.where(s["air"], s["ep"][:, i] * 1e3, np.nan), lw=0.6, label=src, color=col)
            for i in range(3):
                if src in ("pnp", "aruco_ekf") and i < 2:
                    continue                  # no roll / pitch measurement
                ax[3 + i].plot(t, np.where(s["air"], s["erpy"][:, i], np.nan), lw=0.6, label=src, color=col)
        for a, n in zip(ax, names):
            a.set_ylabel("error " + n)
            a.grid(alpha=0.3)
        for i in range(3):
            ax[i].set_ylim(-60, 60)
        for a in (ax[0], ax[3], ax[5]):
            a.legend(loc="upper right", ncol=5, fontsize=8)
        ax[-1].set_xlabel("time [s]")
        fig.suptitle("drone%d: estimate - Gazebo truth (airborne only)" % d)
        fig.tight_layout()
        f = os.path.join(out_dir, "errors_drone%d.png" % d)
        fig.savefig(f, dpi=100)
        plt.close(fig)
        files.append(f)
    return files


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recording")
    ap.add_argument("--out", default=None)
    ap.add_argument("--title", default=None)
    ap.add_argument("--drones", default="")
    ap.add_argument("--extra", nargs="*", default=[], help="NAME=FILE_{k}.csv (ODOM rows, e.g. ekf2_replay --out)")
    ap.add_argument("--no-plots", action="store_true")
    a = ap.parse_args(argv)
    out = a.out or a.recording
    os.makedirs(out, exist_ok=True)
    rec = {d: r for d, r in load(a.recording).items() if "truth" in r}
    if a.drones:
        rec = {d: r for d, r in rec.items() if d in [int(x) for x in a.drones.split(",")]}
    if not rec:
        print("no recording with truth in %s" % a.recording)
        return 1
    extra = dict(e.split("=", 1) for e in a.extra)
    results, lat = {}, {}
    for d, r in sorted(rec.items()):
        ex = {n: read_csv(p.format(k=d)) for n, p in extra.items()}
        results[d] = grade_drone(r, {n: v for n, v in ex.items() if v is not None})
        lat[d] = {k: latency(r.get(k)) for k in ("pnp", "aruco_ekf", "imu", "att", "tof", "ekf2_px4", "ekf2_cascade")}
    title = a.title or "ekf2 evaluation: %s" % os.path.basename(os.path.normpath(a.recording))
    text = report(results, lat, os.path.join(out, "report.md"), title)
    with open(os.path.join(out, "metrics.json"), "w") as f:
        json.dump({"per_drone": to_json(results), "mean": to_json(mean_over_drones(results)),
                   "latency": to_json(lat)}, f, indent=1)
    files = [] if a.no_plots else plots(results, out)
    print(text)
    print("report: %s  plots: %s" % (os.path.join(out, "report.md"), " ".join(files)))
    return 0


if __name__ == "__main__":
    sys.exit(main())

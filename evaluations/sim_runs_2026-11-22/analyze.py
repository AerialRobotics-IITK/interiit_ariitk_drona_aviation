#!/usr/bin/env python3
"""Gazebo truth vs detected (odom_in, raw per-frame PnP) vs EKF (odom_filtered) for every recorded run in data/*.npz.
Writes plots/*.png, stats.csv and stats.json.   python3 analyze.py   (numpy + matplotlib only)"""
import glob, json, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
os.makedirs(f"{HERE}/plots", exist_ok=True)
FLIGHT_Z = 0.1          # truth z above this = in flight (like aruco_eval_node)
CAM_FPS = 30.0
COL = {"gz": "k", "det": "tab:orange", "ekf": "tab:blue"}


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


def errors(gz, s):
    """error of s (rows t,x,y,z,yaw) against gz interpolated at s's stamps; only samples inside the recording."""
    if len(s) == 0:
        return np.zeros((0, 7))
    t = s[:, 0]
    ok = (t >= gz[0, 0]) & (t <= gz[-1, 0])
    s = s[ok]
    g = np.stack([np.interp(s[:, 0], gz[:, 0], gz[:, i]) for i in (1, 2, 3)], 1)
    gy = np.interp(s[:, 0], gz[:, 0], np.unwrap(gz[:, 4]))
    e = s[:, 1:4] - g
    # truth speed over +-0.1 s
    sp = np.linalg.norm(np.stack([np.interp(s[:, 0] + .1, gz[:, 0], gz[:, i]) - np.interp(s[:, 0] - .1, gz[:, 0], gz[:, i]) for i in (1, 2, 3)], 1), axis=1) / .2
    return np.column_stack([s[:, 0], e, np.degrees(wrap(s[:, 4] - gy)), g[:, 2], sp])      # t, ex, ey, ez, eyaw, truth z, truth speed


def stats(e, dur, phase=None):
    e = e[e[:, 5] > FLIGHT_Z]
    if phase == "hover":
        e = e[e[:, 6] < 0.05]
    elif phase == "moving":
        e = e[e[:, 6] >= 0.05]
    if len(e) == 0:
        return dict(n=0, rate_hz=0, rmse_mm=np.nan, p50_mm=np.nan, p95_mm=np.nan, max_mm=np.nan, x_mm=np.nan, y_mm=np.nan, z_mm=np.nan,
                    bias_x_mm=np.nan, bias_y_mm=np.nan, bias_z_mm=np.nan, yaw_rmse_deg=np.nan)
    d3 = np.linalg.norm(e[:, 1:4], axis=1) * 1000
    rm = lambda v: float(np.sqrt(np.mean(v ** 2)) * 1000)
    return dict(n=int(len(e)), rate_hz=len(e) / dur, rmse_mm=float(np.sqrt(np.mean(d3 ** 2))), p50_mm=float(np.median(d3)),
                p95_mm=float(np.percentile(d3, 95)), max_mm=float(d3.max()), x_mm=rm(e[:, 1]), y_mm=rm(e[:, 2]), z_mm=rm(e[:, 3]),
                bias_x_mm=float(e[:, 1].mean() * 1000), bias_y_mm=float(e[:, 2].mean() * 1000), bias_z_mm=float(e[:, 3].mean() * 1000),
                yaw_rmse_deg=float(np.sqrt(np.mean(e[:, 4] ** 2))))


def main():
    out = {}
    rows = []
    for f in sorted(glob.glob(f"{HERE}/data/*.npz")):
        run = os.path.basename(f)[:-4]
        z = np.load(f)
        drones = sorted({int(k.split("_")[1]) for k in z.files})
        out[run] = {}
        if not any((z["gz_%d" % d][:, 3] > FLIGHT_Z).any() for d in drones if len(z["gz_%d" % d])):
            print("%s: no drone took off, skipped" % run)
            continue
        # --- time series: x y z per drone, truth / detected / EKF ---
        fig, ax = plt.subplots(3, len(drones), figsize=(4.2 * len(drones), 7.5), sharex=True, squeeze=False)
        fig2, ax2 = plt.subplots(2, len(drones), figsize=(4.2 * len(drones), 5.5), sharex=True, squeeze=False)
        fig3, ax3 = plt.subplots(1, 2, figsize=(12, 5.5))
        for j, d in enumerate(drones):
            gz, det, ekf = z["gz_%d" % d], z["det_%d" % d], z["ekf_%d" % d]
            fl = gz[gz[:, 3] > FLIGHT_Z]
            if len(fl) == 0:
                continue
            t0, t1 = fl[0, 0], fl[-1, 0]
            dur = t1 - t0
            ed, ee = errors(gz, det), errors(gz, ekf)
            out[run][d] = dict(duration_s=dur, detected=stats(ed, dur), ekf=stats(ee, dur))
            for sig, e in (("detected", ed), ("ekf", ee)):
                out[run][d][sig]["hover_rmse_mm"] = stats(e, dur, "hover")["rmse_mm"]
                out[run][d][sig]["moving_rmse_mm"] = stats(e, dur, "moving")["rmse_mm"]
                tt = e[e[:, 5] > FLIGHT_Z][:, 0]
                bins = np.arange(t0, t1, 0.2)
                out[run][d][sig]["coverage_pct"] = 100 * float(np.mean(np.histogram(tt, bins)[0] > 0))      # share of 0.2 s windows with an estimate
                out[run][d][sig]["max_gap_s"] = float(np.max(np.diff(tt))) if len(tt) > 1 else float("nan")
            for sig, st in out[run][d].items():
                if sig in ("detected", "ekf"):
                    rows.append((run, d, sig, dur, st))
            m = lambda s: s[(s[:, 0] >= t0 - 3) & (s[:, 0] <= t1 + 3)]
            for i, nm in enumerate("xyz"):
                a = ax[i, j]
                a.plot(m(gz)[:, 0] - t0, m(gz)[:, i + 1], color=COL["gz"], lw=1.6, label="Gazebo truth")
                a.plot(m(det)[:, 0] - t0, m(det)[:, i + 1], ".", color=COL["det"], ms=1.5, label="detected (odom_in)")
                a.plot(m(ekf)[:, 0] - t0, m(ekf)[:, i + 1], color=COL["ekf"], lw=.9, label="EKF (odom_filtered)")
                a.grid(alpha=.3)
                if j == 0: a.set_ylabel(nm + " [m]")
            ax[0, j].set_title("drone%d" % d); ax[2, j].set_xlabel("time since take-off [s]")
            for e, c, nm in ((ed, COL["det"], "detected"), (ee, COL["ekf"], "EKF")):
                e = e[e[:, 5] > FLIGHT_Z]
                ax2[0, j].plot(e[:, 0] - t0, np.linalg.norm(e[:, 1:4], axis=1) * 1000, ".-" if nm == "detected" else "-", color=c, ms=1.5, lw=.7, label=nm)
                ax2[1, j].plot(e[:, 0] - t0, e[:, 4], ".-" if nm == "detected" else "-", color=c, ms=1.5, lw=.7, label=nm)
                ax3[1].plot(np.sort(np.linalg.norm(e[:, 1:4], axis=1) * 1000), np.linspace(0, 1, len(e)), color=c, ls="-" if d % 2 else "--", lw=1,
                            label="%s d%d" % (nm, d) if d <= 2 else None)
            ax2[0, j].set_title("drone%d" % d); ax2[0, j].grid(alpha=.3); ax2[1, j].grid(alpha=.3); ax2[1, j].set_xlabel("time since take-off [s]")
            if j == 0: ax2[0, j].set_ylabel("3D error [mm]"); ax2[1, j].set_ylabel("yaw error [deg]")
            ax3[0].plot(fl[:, 1], fl[:, 2], color="k", lw=.6, alpha=.6)
            ax3[0].plot(m(det)[:, 1], m(det)[:, 2], ".", color=COL["det"], ms=1)
            ax3[0].plot(m(ekf)[:, 1], m(ekf)[:, 2], color=COL["ekf"], lw=.6)
        h, l = ax[0, 0].get_legend_handles_labels(); fig.legend(h, l, loc="upper right", ncol=3, markerscale=6)
        fig.suptitle(run + ": position over time", x=0.02, ha="left", y=1.0); fig.tight_layout(rect=(0, 0, 1, .96)); fig.savefig(f"{HERE}/plots/{run}_xyz.png", dpi=110)
        h, l = ax2[0, 0].get_legend_handles_labels(); fig2.legend(h, l, loc="upper right", ncol=2, markerscale=6)
        fig2.suptitle(run + ": error against Gazebo truth", x=0.02, ha="left", y=1.0); fig2.tight_layout(rect=(0, 0, 1, .95)); fig2.savefig(f"{HERE}/plots/{run}_error.png", dpi=110)
        ax3[0].plot([-1.5, 1.5, 1.5, -1.5, -1.5], [-1.5, -1.5, 1.5, 1.5, -1.5], "y-", lw=2)
        ax3[0].set_aspect("equal"); ax3[0].set_xlabel("x [m]"); ax3[0].set_ylabel("y [m]"); ax3[0].set_title("XY: truth (black), detected (orange), EKF (blue); yellow = 3x3 m boundary")
        ax3[1].set_xlabel("3D error [mm]"); ax3[1].set_ylabel("cumulative fraction"); ax3[1].set_xlim(0, 150); ax3[1].grid(alpha=.3)
        ax3[1].set_title("error CDF (orange = detected, blue = EKF)")
        fig3.suptitle(run); fig3.tight_layout(); fig3.savefig(f"{HERE}/plots/{run}_xy_cdf.png", dpi=110)
        plt.close("all")

    keys = ["n", "rate_hz", "coverage_pct", "max_gap_s", "hover_rmse_mm", "moving_rmse_mm", "rmse_mm", "p50_mm", "p95_mm", "max_mm", "x_mm", "y_mm", "z_mm", "bias_x_mm", "bias_y_mm", "bias_z_mm", "yaw_rmse_deg"]
    with open(f"{HERE}/stats.csv", "w") as fh:
        fh.write("run,drone,signal,flight_s," + ",".join(keys) + "\n")
        for run, d, sig, dur, st in rows:
            fh.write("%s,%d,%s,%.1f,%s\n" % (run, d, sig, dur, ",".join("%.3g" % st[k] for k in keys)))
    json.dump(out, open(f"{HERE}/stats.json", "w"), indent=1)

    # summary bars: RMSE and p95 per run, detected vs EKF (mean over drones)
    runs = [r for r in sorted(out) if out[r]]
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.5))
    w = .38
    for i, (k, tt) in enumerate((("rmse_mm", "3D RMSE [mm]"), ("p95_mm", "3D p95 [mm]"), ("yaw_rmse_deg", "yaw RMSE [deg]"))):
        for o, sig, c in ((-w / 2, "detected", COL["det"]), (w / 2, "ekf", COL["ekf"])):
            ax[i].bar(np.arange(len(runs)) + o, [np.nanmean([out[r][d][sig][k] for d in out[r]]) for r in runs], w, color=c, label=sig)
        ax[i].set_xticks(range(len(runs))); ax[i].set_xticklabels(runs, rotation=30, ha="right", fontsize=8); ax[i].set_title(tt); ax[i].grid(alpha=.3, axis="y")
    ax[0].legend(); fig.tight_layout(); fig.savefig(f"{HERE}/plots/summary.png", dpi=110)
    print(open(f"{HERE}/stats.csv").read())


if __name__ == "__main__":
    main()

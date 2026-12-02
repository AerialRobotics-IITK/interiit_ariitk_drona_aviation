"""The report of a run: errors of the raw detection and of the EKF against the mocap truth, plots and a summary.

  localization_report RUN [RUN2,...] [--segment 12:40] [--drone K] [--max-gap 0.1]
  (make report RUN=latest | RUN=3 | RUN=static_01 | RUN=a,b  [SEGMENT=12:40])

Reads the CSVs of the run (eval_node, or make replay) and writes <run>/report/: summary.md, summary.json, overview_droneK.png (the
3 x 3 figure of the live window over the whole run), errors_droneK.png (the error of raw and EKF in time). With several runs it also
prints one table of the headline numbers.
"""
import argparse
import glob
import json
import os
import sys

import numpy as np

from . import core, runs

AXES3 = ("x", "y", "z")
RPY = ("roll", "pitch", "yaw")


def drones_in(run):
    found = set()
    for path in glob.glob(os.path.join(run, "*_drone*.csv")):
        base = os.path.basename(path)[:-4]
        if base.split("_")[0] in ("ekf", "raw", "truth"):
            found.add(int(base.rsplit("drone", 1)[1]))
    return sorted(found)


def load(run, k):
    data = {s: core.load_csv(os.path.join(run, "%s_drone%d.csv" % (s, k))) for s in ("truth", "raw", "ekf")}
    status = []
    try:
        with open(os.path.join(run, "status_drone%d.csv" % k)) as f:
            next(f)
            status = [line.strip().split(",", 1) for line in f if line.strip()]
    except (IOError, OSError, StopIteration):
        pass
    return data, status


def analyse(data, max_gap, segment=None):
    """-> (summary dict, errors dict per source, t_start, t_end, data clipped)."""
    starts = [s.t[0] for s in data.values() if len(s)]
    ends = [s.t[-1] for s in data.values() if len(s)]
    if not starts:
        raise RuntimeError("the run has no data")
    t_start, t_end = min(starts), max(ends)
    if segment:
        t_start, t_end = t_start + segment[0], min(t_end, t_start + segment[1])
        data = {k: v.clip(t_start, t_end) for k, v in data.items()}
    out = {"duration_s": float(t_end - t_start), "samples": {k: int(len(v)) for k, v in data.items()}}
    out["rate_hz"] = {k: float(len(v) / max(t_end - t_start, 1e-9)) for k, v in data.items()}
    errs = {}
    for s in ("raw", "ekf"):
        e = core.errors(data[s], data["truth"], max_gap)
        errs[s] = e
        out[s] = {"position": core.stats(e["ep"]), "velocity": core.stats(e["ev"]), "orientation_deg": core.stats(np.degrees(e["er"]))}
        lag = core.estimate_lag(data[s], data["truth"], max_gap=max_gap)
        out[s]["lag"] = None if lag is None else {"shift_s": lag[0], "rmse_at_shift_m": lag[1], "rmse_at_zero_m": lag[2]}
    out["ekf_coverage"] = core.coverage(data["ekf"].t, t_start, t_end)
    return out, errs, t_start, t_end, data


def _mm(x):
    return "%.1f" % (1e3 * x)


def markdown(run, k, summ, status, segment):
    L = ["# %s, drone%d%s" % (os.path.basename(run), k, "  (segment %s s)" % ":".join(map(str, segment)) if segment else ""), "",
         "duration %.1f s; messages truth %d, raw %d, ekf %d (rates %.0f / %.0f / %.0f Hz); the EKF covered %.0f %% of the run" % (
             summ["duration_s"], summ["samples"]["truth"], summ["samples"]["raw"], summ["samples"]["ekf"], summ["rate_hz"]["truth"],
             summ["rate_hz"]["raw"], summ["rate_hz"]["ekf"], 100 * summ["ekf_coverage"]), ""]
    bad = [s for s in status if s[1] != "TRACKING"]
    if bad:
        L += ["EKF status changes away from TRACKING: %d (%s)" % (len(bad), ", ".join(sorted(set(s[1] for s in bad)))), ""]
    L += ["Error = estimate - truth (truth interpolated to the stamp of the estimate). Position in mm, velocity in cm/s, angles in deg.", ""]
    for s, title in (("ekf", "EKF"), ("raw", "raw detection (single-frame PnP, velocity = difference of frames)")):
        d = summ[s]
        L += ["## %s" % title, "", "| | rmse | mean | p95 | max |", "|---|---|---|---|---|"]
        if d["position"]:
            for n in AXES3 + ("norm",):
                v = d["position"][n]
                L.append("| position %s [mm] | %s | %s | %s | %s |" % (n if n != "norm" else "3D", _mm(v["rmse"]), _mm(v["mean"]), _mm(v["p95"]), _mm(v["max"])))
        if d["velocity"]:
            for n in AXES3 + ("norm",):
                v = d["velocity"][n]
                L.append("| velocity %s [cm/s] | %.1f | %.1f | %.1f | %.1f |" % ((n if n != "norm" else "3D",) + tuple(100 * v[q] for q in ("rmse", "mean", "p95", "max"))))
        if d["orientation_deg"]:
            for n, name in zip(AXES3, RPY):
                v = d["orientation_deg"][n]
                L.append("| %s [deg] | %.2f | %.2f | %.2f | %.2f |" % (name, v["rmse"], v["mean"], v["p95"], v["max"]))
        L.append("")
        if d["lag"]:
            g = d["lag"]
            L += ["time shift that fits best: %+.0f ms (3D position rmse %s mm there, %s mm without the shift). A large shift means the stamps "
                  "of this source and of the mocap are not on the same clock, and part of the moving error is timing." % (
                      1e3 * g["shift_s"], _mm(g["rmse_at_shift_m"]), _mm(g["rmse_at_zero_m"]) if g["rmse_at_zero_m"] is not None else "?"), ""]
    if summ["ekf"]["position"] and abs(summ["ekf"]["position"]["norm"]["mean"]) > 0.03:
        L += ["NOTE: the mean 3D error of the EKF is large (%s mm): look for a frame or offset problem (cameras file = camera pose in the mocap "
              "frame? plate offset T_BM?), not for noise." % _mm(summ["ekf"]["position"]["norm"]["mean"]), ""]
    return "\n".join(L)


def figures(out_dir, k, data, errs, t_start, t_end):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from . import plots
    fig, axes, lines = plots.new_figure("drone%d: raw detection vs EKF vs mocap" % k)
    plots.update(fig, axes, lines, data, t0=t_start, t_from=t_start, t_to=t_end)
    fig.savefig(os.path.join(out_dir, "overview_drone%d.png" % k), dpi=110)
    plt.close(fig)
    fig, ax = plt.subplots(3, 3, figsize=(15, 9), sharex=True)
    fig.suptitle("drone%d: error against the mocap (estimate - truth)" % k, fontsize=11)
    titles = ["position error %s [mm]" % a for a in AXES3] + ["velocity error %s [cm/s]" % a for a in AXES3] + ["%s error [deg]" % a for a in RPY]
    for s in ("raw", "ekf"):
        e = errs[s]
        if len(e["t"]) == 0:
            continue
        label, colour, ls, lw, ms = plots.STYLE[s]
        cols = [1e3 * e["ep"][:, i] for i in range(3)] + [100 * e["ev"][:, i] for i in range(3)] + [np.degrees(e["er"][:, i]) for i in range(3)]
        for i in range(9):
            ax.ravel()[i].plot(e["t"] - t_start, cols[i], ls, color=colour, lw=lw * 0.8, marker="." if ms else None, ms=ms,
                               label=label if i == 0 else None)
    for i, a in enumerate(ax.ravel()):
        a.set_title(titles[i], fontsize=9, loc="left")
        a.axhline(0, color="#888888", lw=0.6)
        a.grid(True, alpha=0.3)
        a.tick_params(labelsize=8)
    for a in ax[2]:
        a.set_xlabel("time [s]", fontsize=8)
    ax[0, 0].legend(fontsize=8)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(os.path.join(out_dir, "errors_drone%d.png" % k), dpi=110)
    plt.close(fig)


def report_run(run, drone=None, segment=None, max_gap=0.1, quiet=False):
    ids = [drone] if drone else drones_in(run)
    if not ids:
        raise RuntimeError("%s has no CSV data yet: run make eval NAME=... while testing, or make replay RUN=..." % run)
    out_dir = os.path.join(run, "report" + ("_%s" % "-".join(map(str, segment)) if segment else ""))
    os.makedirs(out_dir, exist_ok=True)
    doc, md = {"run": os.path.basename(run), "segment": segment, "drones": {}}, []
    for k in ids:
        data, status = load(run, k)
        summ, errs, t0, t1, clipped = analyse(data, max_gap, segment)
        doc["drones"]["drone%d" % k] = summ
        md.append(markdown(run, k, summ, status, segment))
        figures(out_dir, k, clipped, errs, t0, t1)
    with open(os.path.join(out_dir, "summary.json"), "w") as f:
        json.dump(doc, f, indent=1)
    with open(os.path.join(out_dir, "summary.md"), "w") as f:
        f.write("\n\n".join(md) + "\n")
    if not quiet:
        print("\n\n".join(md))
        print("\nwritten: %s  (summary.md, summary.json, overview_drone*.png, errors_drone*.png)" % out_dir)
    return doc


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", help="run folder | latest | number | name; several separated by commas")
    ap.add_argument("--segment", default="", help="from:to seconds after the start of the run, e.g. 12:40")
    ap.add_argument("--drone", type=int, default=0)
    ap.add_argument("--max-gap", type=float, default=0.1)
    a = ap.parse_args(argv)
    seg = None
    if a.segment:
        lo, hi = a.segment.split(":")
        seg = [float(lo), float(hi)]
    refs = [r for r in a.run.split(",") if r]
    docs = [report_run(runs.resolve(r), a.drone or None, seg, a.max_gap, quiet=len(refs) > 1) for r in refs]
    if len(refs) > 1:
        print("%-36s %-7s %8s %8s %8s %8s %8s" % ("run", "drone", "ekf pos", "raw pos", "ekf vel", "ekf yaw", "ekf cov"))
        print("%-36s %-7s %8s %8s %8s %8s %8s" % ("", "", "rmse mm", "rmse mm", "cm/s", "deg", "%"))
        for doc in docs:
            for name, d in doc["drones"].items():
                e, r = d["ekf"], d["raw"]
                print("%-36s %-7s %8s %8s %8s %8s %8.0f" % (
                    doc["run"], name, _mm(e["position"]["norm"]["rmse"]) if e["position"] else "-",
                    _mm(r["position"]["norm"]["rmse"]) if r["position"] else "-",
                    "%.1f" % (100 * e["velocity"]["norm"]["rmse"]) if e["velocity"] else "-",
                    "%.2f" % e["orientation_deg"]["z"]["rmse"] if e["orientation_deg"] else "-", 100 * d["ekf_coverage"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())

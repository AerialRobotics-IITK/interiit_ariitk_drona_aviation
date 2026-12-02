#!/usr/bin/env python3
"""Offline tuning of the ekf2 filter on recordings: runs the C++ ekf2_replay in parallel over the CPU cores.

  ekf2_tune.py <recording dir> [more dirs] --mode px4 --grid filter.output_mode=reintegrate,predictor \
               imu.accel_noise=0.2,0.35,0.7
  ekf2_tune.py <recording dir> --mode px4 --descent imu.accel_noise imu.gyro_noise camera.pos_noise_xy ...
  ekf2_tune.py ... --set camera.vel_noise=0.1          fixed overrides for every run

Every configuration is replayed on every drone of every recording (same code and time conventions as the online
node) and graded against Gazebo truth (ekf2_analyse.grade_odom). One line per configuration, MEAN over all drones:
3D position RMSE all / moving and max [mm], per-axis position [mm], |velocity RMSE| [cm/s], roll / pitch / yaw
[deg], body-rate RMSE [deg/s], availability, late frames, score.

--descent: coordinate descent on the score (lower is better) = 3D position RMSE [m] + 0.1 |velocity RMSE| [m/s]
+ 0.01 |roll, pitch RMSE| [deg] (1 cm = 10 cm/s = 1 deg, roughly what each costs the controller), multiplicative
steps x0.5 / x2 then x0.7 / x1.4, from the YAML (+ --set). Prints the best overrides to paste into config/ekf2.yaml.
"""
import argparse
import itertools
import json
import os
import subprocess
import sys
import tempfile
from multiprocessing.pool import ThreadPool

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ekf2_analyse as an  # noqa: E402


def find_replay():
    here = os.path.dirname(os.path.abspath(__file__))
    cands = [os.path.join(here, "ekf2_replay")]
    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(":"):
        cands.append(os.path.join(prefix, "lib", "ekf_fusion", "ekf2_replay"))
    cands.append(os.path.join(os.getcwd(), "build", "ekf_fusion", "ekf2_replay"))
    for c in cands:
        if os.path.isfile(c) and os.access(c, os.X_OK):
            return c
    raise SystemExit("ekf2_replay not found (build ekf_fusion first)")


def find_config():
    here = os.path.dirname(os.path.abspath(__file__))
    # the settings are the package magis_config: the repo's config/localization/ekf_fusion, else the installed copy
    for c in (os.path.join(here, "..", "..", "..", "config", "localization", "ekf_fusion"),):
        if os.path.isfile(os.path.join(c, "ekf2.yaml")):
            return os.path.normpath(c)
    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(":"):
        c = os.path.join(prefix, "share", "magis_config", "localization", "ekf_fusion")
        if os.path.isfile(os.path.join(c, "ekf2.yaml")):
            return c
    raise SystemExit("config/localization/ekf_fusion not found (package magis_config)")


class Recordings:
    """Every drone of every recording folder, with its graded truth."""

    def __init__(self, folders, drones=None):
        self.items = []                     # (folder, drone, Truth)
        for folder in folders:
            for d, r in sorted(an.load(folder).items()):
                if "truth" in r and (not drones or d in drones):
                    self.items.append((folder, d, an.Truth(r["truth"])))


def replay_one(args):
    """One ekf2_replay run -> (metrics dict or None, counters dict)."""
    replay, config, folder, drone, mode, sets, faults, fault_t0, truth = args
    with tempfile.NamedTemporaryFile(suffix=".csv", delete=False) as tmp:
        out = tmp.name
    cmd = [replay, "--recording", folder, "--drone", str(drone), "--mode", mode, "--config", config, "--out", out]
    if sets:
        cmd += ["--set"] + ["%s=%s" % kv for kv in sets.items()]
    if faults:
        cmd += ["--faults", faults]
    if fault_t0:
        cmd += ["--fault-t0", fault_t0]
    p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
    try:
        if p.returncode != 0:
            return None, {"error": p.stderr.strip()[-400:]}
        counters = json.loads(p.stdout.strip().splitlines()[-1])
        rows = an.read_csv(out)
        return an.grade_odom(rows, truth, True, True, True), counters
    finally:
        os.unlink(out)


def score(m):
    a = m["all"]
    return a["pos3d_rmse"] + 0.1 * float(np.linalg.norm(a["vel_rmse"])) + 0.01 * float(np.linalg.norm(a["rp_rmse"]))


def evaluate(pool, recs, replay, config, mode, sets_list, faults=None, fault_t0=None):
    """[sets] -> [mean metrics] over every drone of every recording."""
    jobs = [(replay, config, f, d, mode, s, faults, fault_t0, t) for s in sets_list for (f, d, t) in recs.items]
    res = pool.map(replay_one, jobs)
    n = len(recs.items)
    out = []
    for i in range(len(sets_list)):
        chunk = res[i * n:(i + 1) * n]
        ms = [m for m, _ in chunk if m and "all" in m]
        cs = [c for _, c in chunk]
        if len(ms) < n:
            errs = [c.get("error") for c in cs if "error" in c]
            out.append({"failed": True, "n": len(ms), "error": errs[0] if errs else "no output while airborne"})
            continue
        agg = {"score": float(np.mean([score(m) for m in ms])),
               "pos3d": np.mean([m["all"]["pos3d_rmse"] for m in ms]),
               "moving": np.mean([m.get("moving", m["all"])["pos3d_rmse"] for m in ms]),
               "max": np.max([m["all"]["pos3d_max"] for m in ms]),
               "xyz": np.mean([m["all"]["pos_rmse"] for m in ms], axis=0),
               "vel": np.mean([np.linalg.norm(m["all"]["vel_rmse"]) for m in ms]),
               "vel_xyz": np.mean([m["all"]["vel_rmse"] for m in ms], axis=0),
               "rp": np.mean([m["all"]["rp_rmse"] for m in ms], axis=0),
               "yaw": np.mean([m["all"]["yaw_rmse"] for m in ms]),
               "rate": np.mean([m["all"]["rate_rmse"] for m in ms], axis=0),
               "avail": np.mean([m.get("availability", 0.0) for m in ms]),
               "late": int(sum(c["cam_pos"]["late"] for c in cs)),
               "rejected": int(sum(c["cam_pos"]["rejected"] for c in cs)),
               "resets": int(sum(c["resets"] for c in cs))}
        out.append(agg)
    return out


def fmt(m):
    if m.get("failed"):
        return "FAILED (%d drones ok): %s" % (m["n"], m.get("error", ""))
    return ("3D %5.2f mov %5.2f max %6.1f mm | xyz %4.1f/%4.1f/%4.1f | vel %4.2f cm/s | rp %.2f/%.2f yaw %.2f deg | "
            "rate %.2f/%.2f/%.2f | avail %.3f late %d | score %.5f" % (
                m["pos3d"] * 1e3, m["moving"] * 1e3, m["max"] * 1e3, *(m["xyz"] * 1e3), m["vel"] * 100, *m["rp"],
                m["yaw"], *m["rate"], m["avail"], m["late"], m["score"]))


def current_value(config, mode, key):
    """The YAML value of a key for a mode (modes.yaml first)."""
    import yaml
    flat = {}
    for name in ("ekf2.yaml", "modes.yaml"):
        with open(os.path.join(config, name)) as f:
            for node in (yaml.safe_load(f) or {}).values():
                an_flat = {}

                def walk(prefix, v):
                    if isinstance(v, dict):
                        for k, s in v.items():
                            walk(prefix + "." + k if prefix else k, s)
                    else:
                        an_flat[prefix] = v
                walk("", node.get("ros__parameters", {}))
                flat.update(an_flat)
    return flat.get("modes.%s.%s" % (mode, key), flat.get(key))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recordings", nargs="+")
    ap.add_argument("--mode", required=True, choices=("px4",))
    ap.add_argument("--config", default=None)
    ap.add_argument("--set", nargs="*", default=[])
    ap.add_argument("--grid", nargs="*", default=[])
    ap.add_argument("--descent", nargs="*", default=[])
    ap.add_argument("--drones", default="")
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    a = ap.parse_args(argv)
    replay, config = find_replay(), a.config or find_config()
    recs = Recordings(a.recordings, [int(x) for x in a.drones.split(",")] if a.drones else None)
    base = dict(s.split("=", 1) for s in a.set)
    print("%d drone recordings, mode %s, replay %s" % (len(recs.items), a.mode, replay), flush=True)
    with ThreadPool(a.jobs) as pool:
        if a.grid:
            axes = [(g.split("=")[0], g.split("=")[1].split(",")) for g in a.grid]
            sets_list = [dict(base, **{k: v for (k, _), v in zip(axes, combo)})
                         for combo in itertools.product(*[v for _, v in axes])]
            for s, m in zip(sets_list, evaluate(pool, recs, replay, config, a.mode, sets_list)):
                print("%-60s %s" % (" ".join("%s=%s" % (k, v) for k, v in s.items() if k not in base), fmt(m)),
                      flush=True)
        if a.descent:
            best = dict(base)
            best_m = evaluate(pool, recs, replay, config, a.mode, [best])[0]
            print("start: %s" % fmt(best_m), flush=True)
            for factors in ((0.5, 2.0), (0.7, 1.4)):
                for k in a.descent:
                    cur = float(best.get(k, current_value(config, a.mode, k)))
                    trials = [dict(best, **{k: "%.6g" % (cur * f)}) for f in factors]
                    for t, m in zip(trials, evaluate(pool, recs, replay, config, a.mode, trials)):
                        print("  %-28s %-10s %s" % (k, t[k], fmt(m)), flush=True)
                        if not m.get("failed") and m["score"] < best_m["score"] - 1e-7:
                            best, best_m = t, m
            print("best: %s" % fmt(best_m))
            print("best overrides: " + " ".join("%s=%s" % kv for kv in best.items()))
    return 0


if __name__ == "__main__":
    sys.exit(main())

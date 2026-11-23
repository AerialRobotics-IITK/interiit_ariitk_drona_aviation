#!/usr/bin/env python3
"""Offline fault campaign: every scenario of config/fault_scenarios.yaml, replayed with ekf2_replay on every drone of
the recordings, for each filter mode, graded against Gazebo truth after the fault clock starts.

  ekf2_fault_campaign.py <recording dir> [more] [--modes px4 cascade] [--only NAME ...] [--out report.md]

The fault clock starts 5 s after the drone first rises above 0.5 m (ekf2_replay --fault-t0 auto); everything after
that (formations, waves, landing) is graded. Columns (mean over drones): 3D position RMSE all / moving and the max
over drones [mm], |velocity RMSE| [cm/s], roll / pitch and yaw RMSE [deg], availability (share of the airborne time
with an output younger than 0.1 s: the filter goes silent on purpose when it has no position reference), camera
frames late / rejected, position resets (re-acquisitions), samples the injector dropped / altered.
"""
import argparse
import json
import os
import subprocess
import sys
import tempfile
from multiprocessing.pool import ThreadPool

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ekf2_analyse as an  # noqa: E402
from ekf2_tune import Recordings, find_config, find_replay  # noqa: E402


def run(args):
    replay, config, folder, drone, mode, sets, truth = args
    with tempfile.NamedTemporaryFile(suffix=".csv", delete=False) as tmp:
        out = tmp.name
    cmd = [replay, "--recording", folder, "--drone", str(drone), "--mode", mode, "--config", config, "--out", out,
           "--fault-t0", "auto", "--set", "faults.enabled=true"] + list(sets)
    p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
    try:
        if p.returncode != 0:
            return None, {"error": p.stderr.strip()[-300:]}
        c = json.loads(p.stdout.strip().splitlines()[-1])
        rows = an.read_csv(out)
        if rows is not None:
            rows = rows[rows[:, 1] >= c["fault_t0"]]
        # availability is measured from the fault start: a copy of truth restricted to it
        t = an.Truth.__new__(an.Truth)
        sel = truth.t >= c["fault_t0"]
        for k in ("t", "p", "q", "v", "R", "w_body", "rpy"):
            setattr(t, k, getattr(truth, k)[sel])
        return an.grade_odom(rows, t, True, True, True) if rows is not None and len(rows) > 10 else {}, c
    finally:
        os.unlink(out)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recordings", nargs="+")
    ap.add_argument("--modes", nargs="*", default=["px4", "cascade"])
    ap.add_argument("--only", nargs="*", default=[])
    ap.add_argument("--config", default=None)
    ap.add_argument("--out", default=None)
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    a = ap.parse_args(argv)
    replay, config = find_replay(), a.config or find_config()
    with open(os.path.join(config, "fault_scenarios.yaml")) as f:
        scenarios = yaml.safe_load(f)["scenarios"]
    if a.only:
        scenarios = [s for s in scenarios if s["name"] in a.only]
    recs = Recordings(a.recordings)
    L = ["# Fault campaign", "",
         "Recordings: %s (%d drone flights). Fault clock: 5 s after take-off; graded from there to the landing. "
         "Mean over drones (3D max: the largest)." % (", ".join(os.path.basename(os.path.normpath(r))
                                                          for r in a.recordings), len(recs.items)), ""]
    with ThreadPool(a.jobs) as pool:
        for mode in a.modes:
            L += ["## mode %s" % mode, "",
                  "| scenario | what | 3D RMSE [mm] | moving | 3D max | vel [cm/s] | roll/pitch [deg] | yaw [deg] | "
                  "avail. | cam late / rejected | resets | injector dropped / altered |",
                  "|---|---|---|---|---|---|---|---|---|---|---|---|"]
            for sc in scenarios:
                jobs = [(replay, config, f, d, mode, sc["sets"], t) for (f, d, t) in recs.items]
                res = pool.map(run, jobs)
                ms = [m for m, _ in res if m and "all" in m]
                cs = [c for _, c in res if "error" not in c]
                errs = [c["error"] for _, c in res if "error" in c]
                if errs:
                    print("%s %s: %s" % (mode, sc["name"], errs[0]), flush=True)
                if ms:
                    pos = np.mean([m["all"]["pos3d_rmse"] for m in ms]) * 1e3
                    mov = np.mean([m["moving"]["pos3d_rmse"] for m in ms if "moving" in m]) * 1e3
                    mx = np.max([m["all"]["pos3d_max"] for m in ms]) * 1e3
                    vel = np.mean([np.linalg.norm(m["all"]["vel_rmse"]) for m in ms]) * 1e2
                    rp = np.mean([m["all"]["rp_rmse"] for m in ms], axis=0)
                    yaw = np.mean([m["all"]["yaw_rmse"] for m in ms])
                    av = np.mean([m.get("availability", 0.0) for m in ms])
                    nums = "%.1f | %.1f | %.0f | %.1f | %.2f / %.2f | %.2f | %.3f" % (pos, mov, mx, vel, rp[0], rp[1],
                                                                                      yaw, av)
                else:
                    nums = "– | – | – | – | – | – | 0.000"
                late = sum(c["cam_pos"]["late"] for c in cs)
                rej = sum(c["cam_pos"]["rejected"] for c in cs)
                resets = sum(c["resets"] for c in cs)
                dropped = sum(c["fault_dropped"] for c in cs)
                altered = sum(c["fault_altered"] for c in cs)
                line = "| %s | %s | %s | %d / %d | %d | %d / %d |" % (sc["name"], sc["what"], nums, late, rej, resets,
                                                                      dropped, altered)
                L.append(line)
                print(mode, line, flush=True)
            L.append("")
    text = "\n".join(L) + "\n"
    out = a.out or os.path.join(a.recordings[0], "fault_campaign.md")
    with open(out, "w") as f:
        f.write(text)
    print("written %s" % out)
    return 0


if __name__ == "__main__":
    sys.exit(main())

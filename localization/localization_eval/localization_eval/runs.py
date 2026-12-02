"""The runs of the vision test: one folder per run in logs/hardware/vision_tests of the repo (no ROS).

  <NAME>_<date>_<time>/   meta.yaml  ekf_drone1.csv raw_drone1.csv truth_drone1.csv status_drone1.csv  bag/  report/

  localization_runs new NAME [--note TEXT] [--set key=value ...] [--reuse MINUTES]   -> prints the run folder (created, meta.yaml)
  localization_runs list                                                           the runs, newest last, with the headline accuracy
  localization_runs path REF                                                       REF = folder | latest | number of `list` | NAME
"""
import argparse
import datetime
import glob
import json
import os
import shutil
import subprocess
import sys

import yaml


def base_dir():
    """MAGIS_VISION_TESTS (set by the Makefile), else <MAGIS_WS>/logs/hardware/vision_tests, else ~/.magis/vision_tests."""
    if os.environ.get("MAGIS_VISION_TESTS"):
        return os.path.expanduser(os.environ["MAGIS_VISION_TESTS"])
    if os.environ.get("MAGIS_WS"):
        return os.path.join(os.environ["MAGIS_WS"], "logs", "hardware", "vision_tests")
    return os.path.expanduser("~/.magis/vision_tests")


def all_runs():
    base = base_dir()
    if not os.path.isdir(base):
        return []
    runs = [os.path.join(base, d) for d in os.listdir(base) if os.path.isfile(os.path.join(base, d, "meta.yaml"))]
    return sorted(runs, key=lambda p: os.path.basename(p).rsplit("_", 2)[-2:])


def git_commit():
    try:
        return subprocess.check_output(["git", "-C", os.environ.get("MAGIS_WS", "."), "rev-parse", "--short", "HEAD"],
                                       stderr=subprocess.DEVNULL, universal_newlines=True).strip()
    except Exception:
        return ""


def new_run(name, note="", meta=None, reuse_minutes=0, without=""):
    """Create the folder (or, with reuse_minutes, return the newest folder of this name made that recently and, with `without`
    (csv | bag), that does not hold that kind of data yet: make eval and make record then share one run folder)."""
    base = base_dir()
    os.makedirs(base, exist_ok=True)
    if reuse_minutes:
        for path in reversed(all_runs()):
            if os.path.basename(path).rsplit("_", 2)[0] == name:
                made = datetime.datetime.fromtimestamp(os.path.getmtime(os.path.join(path, "meta.yaml")))
                has = {"csv": bool(glob.glob(os.path.join(path, "ekf_drone*.csv"))), "bag": os.path.isdir(os.path.join(path, "bag"))}
                if datetime.datetime.now() - made < datetime.timedelta(minutes=reuse_minutes) and not has.get(without, False):
                    return path
                break
    path = os.path.join(base, "%s_%s" % (name, datetime.datetime.now().strftime("%Y%m%d_%H%M%S")))
    os.makedirs(path)
    doc = {"name": name, "date": datetime.datetime.now().isoformat(timespec="seconds"), "note": note, "git": git_commit()}
    doc.update(meta or {})
    with open(os.path.join(path, "meta.yaml"), "w") as f:
        yaml.safe_dump(doc, f, sort_keys=False)
    # the files the run was made with, so that make replay / the report can be repeated later
    for key, name in (("cameras_file", "cameras_runtime.yaml"), ("extrinsics_file", "extrinsics_runtime.yaml")):
        src = os.path.expanduser(str(doc.get(key, "")))
        if src and os.path.isfile(src):
            shutil.copy(src, os.path.join(path, name))
    return path


def resolve(ref):
    """folder | latest | number (as printed by list) | name -> run folder."""
    if os.path.isdir(os.path.expanduser(ref)) and os.path.isfile(os.path.join(os.path.expanduser(ref), "meta.yaml")):
        return os.path.abspath(os.path.expanduser(ref))
    runs = all_runs()
    if not runs:
        raise RuntimeError("no runs in %s" % base_dir())
    if ref == "latest":
        return runs[-1]
    if ref.isdigit() and 1 <= int(ref) <= len(runs):
        return runs[int(ref) - 1]
    named = [r for r in runs if os.path.basename(r) == ref or os.path.basename(r).rsplit("_", 2)[0] == ref]
    if named:
        return named[-1]
    raise RuntimeError("no run '%s' (try: make runs)" % ref)


def summary_line(path):
    try:
        with open(os.path.join(path, "report", "summary.json")) as f:
            doc = json.load(f)
        d = next(iter(doc["drones"].values()))
        return "ekf pos %.1f mm  raw pos %.1f mm" % (1e3 * d["ekf"]["position"]["norm"]["rmse"], 1e3 * d["raw"]["position"]["norm"]["rmse"])
    except Exception:
        return "(no report yet: make report RUN=...)"


def list_runs():
    runs = all_runs()
    if not runs:
        print("no runs yet in %s  (make eval NAME=..., make record NAME=...)" % base_dir())
        return
    print("%3s  %-34s %-9s %-4s %-50s %s" % ("#", "run", "data", "min", "note", "accuracy"))
    for i, path in enumerate(runs, start=1):
        with open(os.path.join(path, "meta.yaml")) as f:
            meta = yaml.safe_load(f) or {}
        data = ",".join(k for k, pat in (("csv", "ekf_drone*.csv"), ("bag", "bag")) if glob.glob(os.path.join(path, pat)))
        dur = ""
        try:
            with open(glob.glob(os.path.join(path, "ekf_drone*.csv"))[0]) as f:
                rows = f.readlines()
            dur = "%.1f" % ((float(rows[-1].split(",")[0]) - float(rows[1].split(",")[0])) / 60.0)
        except Exception:
            pass
        print("%3d  %-34s %-9s %-4s %-50s %s" % (i, os.path.basename(path), data, dur, str(meta.get("note", ""))[:50], summary_line(path)))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd")
    n = sub.add_parser("new")
    n.add_argument("name")
    n.add_argument("--note", default="")
    n.add_argument("--set", action="append", default=[], metavar="key=value")
    n.add_argument("--reuse", type=int, default=0, help="reuse the newest folder of this name made in the last N minutes")
    n.add_argument("--without", default="", choices=["", "csv", "bag"], help="... but only if it has no data of this kind yet")
    sub.add_parser("list")
    p = sub.add_parser("path")
    p.add_argument("ref")
    a = ap.parse_args(argv)
    if a.cmd == "new":
        meta = dict(kv.split("=", 1) for kv in a.set)
        print(new_run(a.name, a.note, meta, a.reuse, a.without))
    elif a.cmd == "list":
        list_runs()
    elif a.cmd == "path":
        print(resolve(a.ref))
    else:
        ap.print_help()
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())

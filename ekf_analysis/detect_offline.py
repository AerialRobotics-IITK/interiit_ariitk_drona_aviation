"""Re-create /cam1/markers from the recorded /cam1/image_raw/compressed of a bag (a bag recorded without the markers topic).

  python3 ekf_analysis/detect_offline.py BAG [--dictionary CUSTOM_3X3] [--grow 1.232] [--ids 1]
  -> BAG/markers_offline.npz  (loaded automatically by analyze_ekf.py / sweep_ekf.py when the bag has no /cam1/markers)

Same detector, parameters and stamping as the live detector_node: ROI tracking, corner_grow_px, K from /cam1/camera_info,
stamp = frame stamp + rolling-shutter row time (readout 30 ms). Detector parameters default to what the bag's
/parameter_events say the live detector ran with.
"""
import argparse
import math
import os
import sqlite3
import sys
import types

import cv2
import numpy as np


def _param_events(db):
    """{param name: value} of /detector_cam1 from /parameter_events (if recorded)."""
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    row = db.execute("SELECT id, type FROM topics WHERE name = '/parameter_events'").fetchone()
    out = {}
    if not row:
        return out
    cls = get_message(row[1])
    for (data,) in db.execute("SELECT data FROM messages WHERE topic_id = ?", (row[0],)):
        m = deserialize_message(bytes(data), cls)
        if m.node != "/detector_cam1":
            continue
        for p in list(m.new_parameters) + list(m.changed_parameters):
            v = p.value
            out[p.name] = {1: v.bool_value, 2: v.integer_value, 3: v.double_value, 4: v.string_value,
                           7: list(v.integer_array_value), 8: list(v.double_array_value)}.get(v.type)
    return out


def detect_bag(bag, dictionary=None, grow=None, ids=None, readout=None, verbose=True):
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    from magis_aruco.detection import DEFAULT_PARAMS, Detector
    from magis_mocap_udp.common import bag_files

    files = bag_files(bag)
    db0 = sqlite3.connect(files[0])
    live = _param_events(db0)
    db0.close()
    params = {k: live[k] for k in DEFAULT_PARAMS if live.get(k) is not None}
    if dictionary:
        params["dictionary"] = dictionary
    grow = float(live.get("corner_grow_px", 0.0) if grow is None else grow)
    ids = ids or live.get("ids") or [1]
    readout = float(live.get("readout_s", 0.030) if readout is None else readout)
    det = Detector(params, ids=ids, roi_tracking=bool(live.get("roi_tracking", True)),
                   full_every=int(live.get("roi_full_every", 10)), roi_margin=int(live.get("roi_margin_px", 80)))
    if verbose:
        print("offline detection: dictionary %s, ids %s, corner_grow %.3f px, readout %.0f ms" % (
            params.get("dictionary", DEFAULT_PARAMS["dictionary"]), ids, grow, readout * 1e3))
    K = None
    t_out, k_out, corners = [], [], []
    n = 0
    for f in files:
        db = sqlite3.connect(f)
        tops = {name: (tid, typ) for tid, name, typ in db.execute("SELECT id, name, type FROM topics")}
        if K is None and "/cam1/camera_info" in tops:
            tid, typ = tops["/cam1/camera_info"]
            r = db.execute("SELECT data FROM messages WHERE topic_id = ? LIMIT 1", (tid,)).fetchone()
            ci = deserialize_message(bytes(r[0]), get_message(typ))
            K = np.array(ci.k, float).reshape(3, 3)
            height = int(ci.height)
            if len(ci.d) and any(abs(v) > 1e-12 for v in ci.d):
                sys.exit("camera_info has distortion: add undistort_corners here")
        if "/cam1/image_raw/compressed" not in tops:
            continue
        tid, typ = tops["/cam1/image_raw/compressed"]
        cls = get_message(typ)
        for (data,) in db.execute("SELECT data FROM messages WHERE topic_id = ? ORDER BY timestamp", (tid,)):
            m = deserialize_message(bytes(data), cls)
            gray = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_GRAYSCALE)
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            n += 1
            if gray is None:
                continue
            found = det.detect(gray)
            cs = {}
            rows = []
            for mid, c in found:
                if grow:
                    d = c - c.mean(axis=0)
                    c = c + d / np.linalg.norm(d, axis=1, keepdims=True) * (grow / math.sqrt(2.0))
                cs[int(mid)] = c
                rows.append(float(np.mean(c[:, 1])))
            if rows:
                t += float(np.clip(np.mean(rows), 0, height)) / height * readout
            t_out.append(t)
            corners.append(cs)
            if verbose and n % 500 == 0:
                print("  %d frames, marker in %.0f %%" % (n, 100.0 * np.mean([bool(c) for c in corners])), flush=True)
        db.close()
    if K is None:
        sys.exit("no /cam1/camera_info in the bag")
    all_ids = sorted({i for c in corners for i in c})
    arr = {"t": np.array(t_out), "k": np.array([K[0, 0], K[1, 1], K[0, 2], K[1, 2]]), "ids": np.array(all_ids)}
    for i in all_ids:
        arr["c%d" % i] = np.array([c.get(i, np.full((4, 2), np.nan)) for c in corners])
    return arr


def as_messages(arr):
    """npz -> [(t, MarkerDetections-like)] with .header.stamp, .k, .markers[].id/.corners (what the analysis reads)."""
    out = []
    ids = [int(i) for i in arr["ids"]]
    k = [float(v) for v in arr["k"]]
    for j, t in enumerate(arr["t"]):
        sec = int(math.floor(t))
        hdr = types.SimpleNamespace(stamp=types.SimpleNamespace(sec=sec, nanosec=int(round((t - sec) * 1e9))))
        mk = [types.SimpleNamespace(id=i, corners=list(arr["c%d" % i][j].ravel())) for i in ids
              if np.isfinite(arr["c%d" % i][j]).all()]
        out.append((float(t), types.SimpleNamespace(header=hdr, k=k, markers=mk)))
    return out


def load_or_detect(bag, verbose=True):
    """Markers of a bag without /cam1/markers: BAG/markers_offline.npz (detected now if missing)."""
    path = os.path.join(bag, "markers_offline.npz")
    if not os.path.isfile(path):
        arr = detect_bag(bag, verbose=verbose)
        np.savez_compressed(path, **arr)
        if verbose:
            print("saved %s" % path)
    return as_messages(dict(np.load(path)))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag")
    ap.add_argument("--dictionary", default=None)
    ap.add_argument("--grow", type=float, default=None)
    ap.add_argument("--ids", default="")
    a = ap.parse_args(argv)
    bag = os.path.abspath(a.bag.rstrip("/"))
    arr = detect_bag(bag, a.dictionary, a.grow, [int(v) for v in a.ids.split(",") if v] or None)
    path = os.path.join(bag, "markers_offline.npz")
    np.savez_compressed(path, **arr)
    print("%d frames, ids %s -> %s" % (len(arr["t"]), list(arr["ids"]), path))


if __name__ == "__main__":
    main()

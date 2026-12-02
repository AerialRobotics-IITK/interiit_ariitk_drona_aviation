#!/usr/bin/env python3
"""ArUco detection (and the camera calibration) on the Jetson camera feed.

    python3 detect_stream.py                       detection (calibrate is FALSE unless you write calibrate=true)
    python3 detect_stream.py calibrate=true        camera calibration with the chessboard instead

Settings are `key=value` words (like swarm_up.sh); `--key=value` works too and a bare `--calibrate` means calibrate=true.

  url=udp:5600                      the Jetson pole camera (UDP frames over Ethernet: Jetson 192.168.10.2 -> this PC 192.168.10.1:5600).
                                    http://... also works (the earlier test server; MJPEG / page / snapshot is found out automatically)
  calibrate=false                   true: calibration mode (see below), anything else: detection mode
  dict=CUSTOM_3X3                   CUSTOM_3X3 (our drone markers, ids 1..10) | DICT_4X4_50 | any cv2.aruco name
  ids=1,2,3,4                       only these marker ids (default: the ids of config/localization/aruco_detection/detector.yaml)
  marker_cm=6                       marker side, for pose=true
  pose=false                        true: marker position / orientation in the camera frame (needs the calibration file)
  display=true                      show the picture window (also off without a display)
  video=false                       true: save annotated.mp4
  seconds=0                         stop after this long (0 = until q / ESC / Ctrl-C)
  frames=0                          save every Nth raw frame as jpg (0 = none)
  out=<here>/data                   where runs are written (one folder per run)

calibration mode only:
  board=chessboard_10x7_25mm_A4.yaml   board file of localization/calibration/boards/ (or a path)
  square_mm=                           measured square size when the print differs from the design
  views=30                             views to collect
  model=standard                       radial2 | standard | full
  calfile=<here>/calibration/jetson_cam_intrinsics.yaml    result (and the file detection mode reads)

Detection writes data/<UTC time>/{detections.csv, run.txt, annotated.mp4?, frames/?}.
Calibration writes localization/calibration/jetson_cam_intrinsics.yaml (ROS camera_calibration format, readable by aruco_detection),
localization/calibration/report.json, localization/calibration/captures/<time>/*.png and localization/calibration/undistort_preview.jpg.
"""
import csv
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(REPO, "localization", "calibration"))
sys.path.insert(0, os.path.join(REPO, "localization", "aruco_detection"))

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

import calib_common as cc  # noqa: E402  (repo: localization/calibration/)
import calibrate_intrinsics as ci  # noqa: E402  (repo: localization/calibration/, its solver and capture helpers are reused)
from aruco_detection import pnp  # noqa: E402  (repo: localization/aruco_detection)
from aruco_detection.detection import Detector, undistort_corners  # noqa: E402
from aruco_detection.geometry import rpy_from_R  # noqa: E402
from stream import StreamError, open_stream  # noqa: E402

DETECTOR_YAML = os.path.join(REPO, "config", "localization", "aruco_detection", "detector.yaml")
DEFAULTS = dict(
    url="udp:5600", calibrate=False, dict="CUSTOM_3X3", ids="", marker_cm=6.0, pose=False, display=True,
    video=False, seconds=0.0, frames=0, out=os.path.join(HERE, "data"),
    board="chessboard_10x7_25mm_A4.yaml", square_mm=0.0, views=30, model="standard",
    calfile=os.path.join(HERE, "calibration", "jetson_cam_intrinsics.yaml"),
)


# ------------------------------------------------------------------------------------------------------
def parse_args(argv):
    """key=value words -> settings. calibrate is False unless the words say true (calibrate=true / --calibrate)."""
    cfg = dict(DEFAULTS)
    for tok in argv:
        t = tok[2:] if tok.startswith("--") else tok
        if t in ("h", "help"):
            print(__doc__)
            sys.exit(0)
        key, eq, val = t.partition("=")
        key = key.replace("-", "_")
        if key not in DEFAULTS:
            sys.exit("unknown setting '%s' (python3 detect_stream.py help)" % tok)
        if not eq:
            if isinstance(DEFAULTS[key], bool):
                val = "true"                       # a bare --calibrate / --pose
            else:
                sys.exit("setting '%s' needs a value: %s=..." % (key, key))
        want = DEFAULTS[key]
        if isinstance(want, bool):
            cfg[key] = val.strip().lower() in ("true", "1", "yes", "on")
        elif isinstance(want, int):
            cfg[key] = int(float(val))
        elif isinstance(want, float):
            cfg[key] = float(val)
        else:
            cfg[key] = val
    return cfg


def detector_settings(cfg):
    """Detector parameters of the repo's detector.yaml (ROS parameter file), plus our dictionary / ids."""
    with open(DETECTOR_YAML) as f:
        doc = yaml.safe_load(f)
    p = dict(doc["/**"]["ros__parameters"])
    ids = [int(i) for i in cfg["ids"].split(",") if i.strip()] if cfg["ids"] else list(p.pop("ids", []))
    p.pop("ids", None)
    for k in ("roi_tracking", "roi_full_every", "roi_margin_px", "debug_image_hz", "readout_s", "exposure_s"):
        p.pop(k, None)
    p["dictionary"] = cfg["dict"]
    return p, ids


def load_calibration(path, size, log):
    """-> (K, dist) or (None, None). A calibration of another resolution is not used."""
    if not os.path.isfile(path):
        log("calibration: none (%s missing): corners stay in raw pixels. Make it with  python3 detect_stream.py calibrate=true" % path)
        return None, None
    K, dist, csize, extra = cc.read_intrinsics_yaml(path)
    if tuple(csize) != tuple(size):
        log("calibration: %s is for %dx%d but the stream is %dx%d: NOT used (calibrate again)" % (path, *csize, *size))
        return None, None
    log("calibration: %s (fx %.1f, rms %s px)" % (path, K[0, 0], extra.get("rms_px", "?")))
    return K, dist


def draw(frame, found, fps, extra=None):
    img = frame.copy()
    for mid, c in found:
        pts = c.astype(int).reshape(-1, 1, 2)
        cv2.polylines(img, [pts], True, (0, 255, 0), 2)
        cv2.circle(img, tuple(pts[0, 0]), 5, (0, 0, 255), -1)             # corner 0 = top-left of the marker
        label = "id %d" % mid + ((" " + extra[mid]) if extra and mid in extra else "")
        x, y = int(c[:, 0].min()), int(c[:, 1].min())
        cv2.putText(img, label, (x, max(20, y - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(img, label, (x, max(20, y - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2, cv2.LINE_AA)
    cv2.putText(img, "%.1f fps  ids %s" % (fps, sorted(i for i, _ in found)), (15, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(img, "%.1f fps  ids %s" % (fps, sorted(i for i, _ in found)), (15, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2, cv2.LINE_AA)
    return img


def show_scaled(win, img, width=1280):
    h, w = img.shape[:2]
    if w > width:
        img = cv2.resize(img, None, fx=width / w, fy=width / w, interpolation=cv2.INTER_AREA)
    cv2.imshow(win, img)


# ------------------------------------------------------------------------------------------------------
def run_detection(cfg, src, log=print):
    params, ids = detector_settings(cfg)
    det = Detector(params, ids=ids or None, roi_tracking=True)
    frame, seq = src.read(timeout=3.0)
    h, w = frame.shape[:2]
    K, dist = load_calibration(cfg["calfile"], (w, h), log)
    if cfg["pose"] and K is None:
        log("pose=true needs a calibration of this stream size: pose is OFF")
        cfg["pose"] = False
    run_dir = os.path.join(cfg["out"], time.strftime("%Y%m%d_%H%M%S", time.gmtime()))
    os.makedirs(run_dir, exist_ok=True)
    gui = cfg["display"] and cc.have_display()
    if cfg["display"] and not gui:
        log("no display: window off (display=false to silence this)")
    writer = None
    if cfg["video"]:
        writer = cv2.VideoWriter(os.path.join(run_dir, "annotated.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 15.0, (w, h))
    if cfg["frames"]:
        os.makedirs(os.path.join(run_dir, "frames"), exist_ok=True)
    cols = ["t_unix", "frame", "id"] + ["%s%d" % (a, i) for i in range(4) for a in "xy"]
    if cfg["pose"]:
        cols += ["tx_m", "ty_m", "tz_m", "dist_m", "roll_deg", "pitch_deg", "yaw_deg", "reproj_px"]
    f_csv = open(os.path.join(run_dir, "detections.csv"), "w", newline="")
    wr = csv.writer(f_csv)
    wr.writerow(cols)
    with open(os.path.join(run_dir, "run.txt"), "w") as f:
        f.write("url: %s\nstream: %s\nresolution: %dx%d\ndictionary: %s\nids: %s\nmarker_cm: %s\npose: %s\ncalibration: %s\nstarted_utc: %s\n" % (
            src.url, src.kind, w, h, cfg["dict"], ids, cfg["marker_cm"], cfg["pose"],
            cfg["calfile"] if K is not None else "none", time.strftime("%Y-%m-%d %H:%M:%S", time.gmtime())))
    log("detection: dictionary %s, ids %s%s -> %s" % (cfg["dict"], ids or "all", ", pose on" if cfg["pose"] else "", run_dir))
    log("keys in the window: q / ESC = stop, s = save this frame")
    t0, n_frames, n_det, last_print, per_id = time.time(), 0, 0, 0.0, {}
    size_m = cfg["marker_cm"] / 100.0
    try:
        while not src._stop.is_set():
            if cfg["seconds"] and time.time() - t0 > cfg["seconds"]:
                break
            frame, seq = src.read(last_seq=seq, timeout=1.0)
            if frame is None:
                if src.error:
                    raise StreamError("the stream stopped: %s" % src.error)
                continue
            t_frame = time.time()
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            found = det.detect(gray)
            n_frames += 1
            labels = {}
            for mid, c in found:
                cu = undistort_corners(c, K, dist) if K is not None else c
                row = [round(t_frame, 3), seq, mid] + [round(float(v), 2) for v in c.reshape(-1)]
                if cfg["pose"]:
                    best = pnp.choose(pnp.pnp_solutions(cu, K, size_m))
                    if best is None:
                        row += [""] * 8
                    else:
                        R, t, err = best
                        rpy = np.degrees(rpy_from_R(R))
                        row += [round(float(t[0]), 4), round(float(t[1]), 4), round(float(t[2]), 4), round(float(np.linalg.norm(t)), 4),
                                round(float(rpy[0]), 1), round(float(rpy[1]), 1), round(float(rpy[2]), 1), round(err, 2)]
                        labels[mid] = "%.2f m" % float(np.linalg.norm(t))
                wr.writerow(row)
                per_id[mid] = per_id.get(mid, 0) + 1
                n_det += 1
            if n_frames % 30 == 0:
                f_csv.flush()
            if cfg["frames"] and n_frames % cfg["frames"] == 0:
                cv2.imwrite(os.path.join(run_dir, "frames", "f%06d.jpg" % seq), frame)
            if time.time() - last_print > 1.0:
                last_print = time.time()
                log("%6.1f s  %5.1f fps  ids in view: %s" % (last_print - t0, n_frames / max(1e-6, last_print - t0), sorted(i for i, _ in found) or "-"))
            if gui or writer is not None:
                img = draw(frame, found, n_frames / max(1e-6, time.time() - t0), labels)
                if writer is not None:
                    writer.write(img)
                if gui:
                    show_scaled("jetson camera aruco (q = stop)", img)
                    k = cv2.waitKey(1) & 0xFF
                    if k in (ord("q"), 27):
                        break
                    if k == ord("s"):
                        p = os.path.join(run_dir, "frame_%s.jpg" % time.strftime("%H%M%S"))
                        cv2.imwrite(p, frame)
                        log("saved %s" % p)
    except KeyboardInterrupt:
        log("\nstopped by the user")
    finally:
        f_csv.close()
        if writer is not None:
            writer.release()
        if gui:
            cv2.destroyAllWindows()
    dt = max(1e-6, time.time() - t0)
    log("\n%d frames in %.1f s (%.1f fps), %d detections %s" % (n_frames, dt, n_frames / dt, n_det, dict(sorted(per_id.items()))))
    with open(os.path.join(run_dir, "run.txt"), "a") as f:
        f.write("frames: %d\nduration_s: %.1f\nfps: %.1f\ndetections: %d\nper_id: %s\n" % (n_frames, dt, n_frames / dt, n_det, dict(sorted(per_id.items()))))
    log("data: %s" % run_dir)
    return run_dir


# ------------------------------------------------------------------------------------------------------
def run_calibration(cfg, src, log=print):
    """Chessboard intrinsics of the Jetson camera: the capture rules and the solver are those of localization/calibration/calibrate_intrinsics.py,
    only the frames come from the stream."""
    bpath = cfg["board"] if os.path.isfile(cfg["board"]) else os.path.join(cc.BOARD_DIR, cfg["board"])
    board, _ = cc.load_board(bpath)
    if cfg["square_mm"]:
        board.square_m = cfg["square_mm"] / 1e3
    log("board: %s" % board.describe())
    frame, seq = src.read(timeout=3.0)
    h, w = frame.shape[:2]
    size = (w, h)
    gui = cfg["display"] and cc.have_display()
    col = ci.Collector(size)
    n_target, auto, det, last_det_t, last_store = cfg["views"], True, None, 0.0, 0.0
    min_corners = 12
    win = "calibrate jetson camera (q = finish, c = store now, u = undo, a = auto on/off)"
    log("collecting %d views: hold the printed board in view, tilt it up to 45 deg, cover the corners of the picture" % n_target)
    if not gui:
        log("no display: views are stored automatically, Ctrl-C finishes early")
    t_end = time.time() + 900
    try:
        while time.time() < t_end and len(col.views) < n_target:
            frame, seq = src.read(last_seq=seq, timeout=1.0)
            if frame is None:
                if src.error:
                    raise StreamError("the stream stopped: %s" % src.error)
                continue
            now = time.time()
            msg = ci.hint(col)
            if now - last_det_t > 0.2:
                last_det_t = now
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                det = board.detect(gray)
                if det is not None and len(det[1]) >= min_corners:
                    v = ci.view_from_detection(board, det)
                    still, nov = col.still(v), col.novelty(v)
                    if auto and still and nov > col.min_dist and now - last_store > 0.8:
                        v.name = "view%03d" % len(col.views)
                        col.add(v, frame.copy())
                        last_store = now
                        log("  view %2d stored (%d corners): %s" % (len(col.views), len(v.img), ci.hint(col)))
                    elif not still:
                        msg = "hold still"
                    elif nov <= col.min_dist:
                        msg = "too similar to a stored view: " + ci.hint(col)
                else:
                    det, col.prev, msg = None, None, "board not found: " + msg
            if gui:
                cv2.imshow(win, ci.draw_overlay(frame, det, col, n_target, msg, auto))
                k = cv2.waitKey(1) & 0xFF
                if k in (ord("q"), 27):
                    break
                if k == ord("a"):
                    auto = not auto
                if k == ord("u"):
                    col.undo()
                if k == ord("c") and det is not None and len(det[1]) >= min_corners:
                    v = ci.view_from_detection(board, det)
                    v.name = "view%03d" % len(col.views)
                    col.add(v, frame.copy())
                    log("  view %2d stored by hand" % len(col.views))
    except KeyboardInterrupt:
        log("\nstopped by the user")
    finally:
        if gui:
            cv2.destroyAllWindows()
    views, frames = col.views, col.frames
    log("\n%d usable view(s), image %dx%d" % (len(views), w, h))
    if len(views) < 12:
        raise SystemExit("need at least 12 views (have %d): run  calibrate=true  again and collect more" % len(views))

    model, fix_aspect = cfg["model"], True
    res, kept = ci.calibrate_robust(views, size, model, fix_aspect, log=log)
    K0 = ci.nominal_K(size)
    cv_rms = ci.cross_validate(kept, size, model, fix_aspect)
    K = res["K"]
    log("\n=== Jetson camera: %d views kept of %d, model '%s' ===" % (len(kept), len(views), model))
    log("fx %.2f  fy %.2f  cx %.2f  cy %.2f" % (K[0, 0], K[1, 1], K[0, 2], K[1, 2]))
    verdict = ci.assess(res, kept, size, cv_rms, K0)
    for level, text in verdict:
        log("  [%-4s] %s" % (level, text))
    log("(the 'nominal fx' check is for a C920; another lens on the Jetson camera will differ: that is not an error)")

    out_dir = os.path.dirname(cfg["calfile"])
    os.makedirs(out_dir, exist_ok=True)
    extra = {"tool": "localization/experiments/jetson_camera_aruco/detect_stream.py calibrate=true", "date": time.strftime("%Y-%m-%d %H:%M:%S"),
             "url": src.url, "board": board.describe(), "views": len(kept), "rms_px": round(res["rms"], 4),
             "cross_validated_rms_px": None if cv_rms is None else round(cv_rms, 4), "model": model,
             "verdict": [t for _, t in verdict]}
    cc.write_intrinsics_yaml(cfg["calfile"], "jetson_cam", K, res["dist"], size, extra)
    log("\nwrote %s" % cfg["calfile"])
    cc.dump_json(os.path.join(out_dir, "report.json"),
                 {"K": K, "dist": res["dist"], "size": size, "rms": res["rms"], "cv_rms": cv_rms, "std": res["std"],
                  "view_err": {v.name: float(e) for v, e in zip(kept, res["view_err"])}, "extra": extra})
    cap_dir = os.path.join(out_dir, "captures", cc.stamp())
    os.makedirs(cap_dir, exist_ok=True)
    for v, f in zip(views, frames):
        cv2.imwrite(os.path.join(cap_dir, v.name + ".png"), f)
    last = frames[-1]
    both = np.hstack([last, cv2.undistort(last, K, res["dist"])])
    cv2.imwrite(os.path.join(out_dir, "undistort_preview.jpg"), cv2.resize(both, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA))
    log("frames: %s   preview (original | undistorted): %s" % (cap_dir, os.path.join(out_dir, "undistort_preview.jpg")))
    log("detection mode now uses this file automatically (and pose=true works)")


# ------------------------------------------------------------------------------------------------------
def main():
    cfg = parse_args(sys.argv[1:])
    print("mode: %s   (calibrate=%s)" % ("CALIBRATION" if cfg["calibrate"] else "detection", str(cfg["calibrate"]).lower()))
    try:
        src = open_stream(cfg["url"])
    except StreamError as e:
        sys.exit("ERROR: %s" % e)
    try:
        (run_calibration if cfg["calibrate"] else run_detection)(cfg, src)
    except StreamError as e:
        sys.exit("ERROR: %s" % e)
    finally:
        src.close()


if __name__ == "__main__":
    main()

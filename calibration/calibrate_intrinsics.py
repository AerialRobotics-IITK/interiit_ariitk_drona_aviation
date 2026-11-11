#!/usr/bin/env python3
"""Intrinsic calibration of ONE camera with a chessboard (or ChArUco board). Run it once per camera.

    python3 calibrate_intrinsics.py --camera 1                       # live, /dev/cam1 (or the 1st Logitech)
    python3 calibrate_intrinsics.py --camera 2 --device /dev/video2  # live, explicit device
    python3 calibrate_intrinsics.py --camera 1 --images 'frames/cam1/*.png'      # from saved images
    python3 calibrate_intrinsics.py --camera 1 --board boards/charuco_8x6_85mm_A1.yaml   # ChArUco instead

Live mode: the camera is opened at 1920x1080 MJPEG with the focus LOCKED (--focus, default 0 = the value of
magis_aruco's camera node: calibrate and fly at the same focus, never autofocus). Hold the printed board in front of the
camera; a view is stored automatically when the board is detected, has stopped moving and differs enough from the views
already stored. Cover the whole image, including the corners, and tilt the board (up to ~45 degrees) in all directions: a
fronto-parallel board cannot determine the focal length. Keys: q / ESC = finish, c = store this view now, u = undo last,
a = automatic capture on/off. Without a display (--no-gui) it prints progress instead.

Result: output/cam<N>_c920.yaml in the format magis_aruco reads (camera_matrix, distortion_coefficients), a JSON report and
the stored frames. `--install` also copies the YAML to ~/.magis/cameras/ (where cameras_real.yaml looks for it).
Aim for a reprojection RMS of 0.3 px or less (below 0.5 acceptable) with the cross-validated value close to it.
"""
import argparse
import glob
import math
import os
import shutil
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_common as cc  # noqa: E402

DEFAULT_BOARD = os.path.join(cc.BOARD_DIR, "chessboard_10x7_25mm_A4.yaml")


# =====================================================================================================
# Views
# =====================================================================================================
class View:
    """One detection of the board: object points (board frame, m) and image points (px)."""

    def __init__(self, obj, img, name=""):
        self.obj = np.asarray(obj, dtype=np.float32).reshape(-1, 3)
        self.img = np.asarray(img, dtype=np.float32).reshape(-1, 2)
        self.name = name

    def features(self, K0, size):
        """[cx, cy, log scale, tilt_x, tilt_y] summarising where the board is in the image and how it is tilted."""
        w, h = size
        c = self.img.mean(axis=0)
        scale = math.sqrt(float(np.ptp(self.img[:, 0]) * np.ptp(self.img[:, 1])) + 1e-9)
        tx = ty = 0.0
        if len(self.obj) >= 6:
            ok, rvec, _ = cv2.solvePnP(self.obj.astype(np.float64), self.img.astype(np.float64), K0, None)
            if ok:
                n = cv2.Rodrigues(rvec)[0][:, 2]                 # board normal in the camera frame
                tx, ty = math.degrees(math.atan2(n[0], n[2])), math.degrees(math.atan2(n[1], n[2]))
        return np.array([c[0] / w, c[1] / h, math.log(scale), tx / 30.0, ty / 30.0])

    @property
    def tilt_deg(self):
        return None


def nominal_K(size, fx_1080p=cc.NOMINAL_FX_1080P):
    w, h = size
    fx = fx_1080p * w / 1920.0
    return np.array([[fx, 0, w / 2.0], [0, fx, h / 2.0], [0, 0, 1.0]])


def tilt_of(view, K0):
    ok, rvec, _ = cv2.solvePnP(view.obj.astype(np.float64), view.img.astype(np.float64), K0, None)
    if not ok:
        return 0.0
    n = cv2.Rodrigues(rvec)[0][:, 2]
    return math.degrees(math.acos(min(1.0, abs(n[2]))))


def view_from_detection(board, det):
    """Board detection -> View (object points from the ids)."""
    corners, ids = det
    xyz = board.corner_xyz()
    return View(xyz[ids], corners)


def coverage_grid(views, size, nx=4, ny=3):
    """Number of corners per image cell, shape (ny, nx)."""
    g = np.zeros((ny, nx), int)
    w, h = size
    for v in views:
        ix = np.clip((v.img[:, 0] / w * nx).astype(int), 0, nx - 1)
        iy = np.clip((v.img[:, 1] / h * ny).astype(int), 0, ny - 1)
        np.add.at(g, (iy, ix), 1)
    return g


# =====================================================================================================
# Calibration
# =====================================================================================================
MODELS = {   # name -> (flags, description)
    "radial2": (cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K3, "k1 k2"),
    "standard": (cv2.CALIB_FIX_K3, "k1 k2 p1 p2"),
    "full": (0, "k1 k2 p1 p2 k3"),
}


def per_view_rms(views, K, dist, rvecs, tvecs):
    out = []
    for v, r, t in zip(views, rvecs, tvecs):
        p, _ = cv2.projectPoints(v.obj.astype(np.float64), r, t, K, dist)
        e = np.linalg.norm(p.reshape(-1, 2) - v.img, axis=1)
        out.append(float(math.sqrt(np.mean(e ** 2))))
    return np.array(out)


def calibrate_views(views, size, model="standard", fix_aspect=True, K0=None):
    """cv2.calibrateCamera on the views. Returns dict(K, dist, rms, view_err, std, rvecs, tvecs)."""
    flags, _ = MODELS[model]
    K0 = nominal_K(size) if K0 is None else K0
    flags |= cv2.CALIB_USE_INTRINSIC_GUESS
    if fix_aspect:
        flags |= cv2.CALIB_FIX_ASPECT_RATIO
    objs = [v.obj for v in views]
    imgs = [v.img for v in views]
    out = cv2.calibrateCameraExtended(objs, imgs, tuple(size), K0.copy(), np.zeros(5), flags=flags)
    rms, K, dist, rvecs, tvecs, std_int = out[0], out[1], out[2], out[3], out[4], out[5]
    return dict(K=K, dist=np.asarray(dist).ravel()[:5], rms=float(rms), rvecs=rvecs, tvecs=tvecs,
                std=np.asarray(std_int).ravel(), view_err=per_view_rms(views, K, dist, rvecs, tvecs))


def calibrate_robust(views, size, model="standard", fix_aspect=True, max_drop=0.25, min_views=10, log=print):
    """Calibrate, drop views whose error is an outlier (> 2.5 x the median and > 0.5 px), repeat. Returns (result, kept)."""
    kept = list(views)
    res = calibrate_views(kept, size, model, fix_aspect)
    for _ in range(4):
        err = res["view_err"]
        bad = [i for i, e in enumerate(err) if e > max(2.5 * np.median(err), 0.5)]
        if not bad or len(kept) - len(bad) < max(min_views, (1 - max_drop) * len(views)):
            break
        for i in sorted(bad, reverse=True):
            log("  dropping %s: view error %.2f px (median %.2f)" % (kept[i].name or "view %d" % i, err[i],
                                                                     float(np.median(err))))
            kept.pop(i)
        res = calibrate_views(kept, size, model, fix_aspect)
    return res, kept


def cross_validate(views, size, model, fix_aspect, folds=5):
    """K-fold: calibrate on 4/5 of the views, measure the error of the remaining ones with a pose fit (solvePnP) -> RMS px."""
    if len(views) < 2 * folds:
        return None
    idx = np.arange(len(views))
    errs = []
    for f in range(folds):
        test = idx[idx % folds == f]
        train = [views[i] for i in idx if i % folds != f]
        r = calibrate_views(train, size, model, fix_aspect)
        for i in test:
            v = views[i]
            ok, rv, tv = cv2.solvePnP(v.obj.astype(np.float64), v.img.astype(np.float64), r["K"], r["dist"],
                                      flags=cv2.SOLVEPNP_ITERATIVE)
            if not ok:
                continue
            p, _ = cv2.projectPoints(v.obj.astype(np.float64), rv, tv, r["K"], r["dist"])
            errs.append(np.mean(np.sum((p.reshape(-1, 2) - v.img) ** 2, axis=1)))
    return float(math.sqrt(np.mean(errs))) if errs else None


def assess(res, kept, size, cv_rms, K_nominal):
    """Human-readable verdict lines [(level, text)]; level in ok / warn / bad."""
    K = res["K"]
    w, h = size
    msgs = []
    rms = res["rms"]
    msgs.append(("ok" if rms <= 0.35 else "warn" if rms <= 0.6 else "bad",
                 "reprojection RMS %.3f px (<= 0.35 good, <= 0.6 acceptable)" % rms))
    if cv_rms is not None:
        msgs.append(("ok" if cv_rms <= 1.5 * rms + 0.1 else "warn",
                     "cross-validated RMS %.3f px%s" % (cv_rms, "" if cv_rms <= 1.5 * rms + 0.1 else
                                                         " (clearly above the fit: too few / too similar views)")))
    dfx = 100.0 * (K[0, 0] / K_nominal[0, 0] - 1.0)
    msgs.append(("ok" if abs(dfx) < 4 else "warn",
                 "fx = %.1f px (nominal C920x %.0f, %+.1f %%)%s" % (K[0, 0], K_nominal[0, 0], dfx,
                                                                   "" if abs(dfx) < 4 else
                                                                   ": different lens / crop / mode than assumed?")))
    off = max(abs(K[0, 2] - w / 2.0) / w, abs(K[1, 2] - h / 2.0) / h)
    msgs.append(("ok" if off < 0.03 else "warn", "principal point (%.1f, %.1f), %.1f %% from the image centre" % (
        K[0, 2], K[1, 2], 100 * off)))
    if len(res["std"]) >= 4:
        sfx = 100.0 * max(res["std"][0], res["std"][1]) / K[0, 0]       # fixed aspect ratio: the uncertainty sits in fy
        msgs.append(("ok" if sfx < 0.4 else "warn", "fx uncertainty %.2f %% (1 sigma)%s" % (
            sfx, "" if sfx < 0.4 else ": take more, more tilted views")))
    g = coverage_grid(kept, size)
    filled = float(np.mean(g > 0))
    msgs.append(("ok" if filled >= 0.99 else "warn" if filled >= 0.75 else "bad",
                 "image coverage: %.0f %% of the 4x3 cells have corners%s" % (
                     100 * filled, "" if filled >= 0.99 else " (move the board into the empty cells)")))
    tilts = [tilt_of(v, K) for v in kept]
    n_tilt = sum(t > 20 for t in tilts)
    msgs.append(("ok" if n_tilt >= max(4, 0.3 * len(kept)) else "warn",
                 "%d of %d views tilted more than 20 deg (max %.0f deg)" % (n_tilt, len(kept), max(tilts))))
    k = res["dist"]
    msgs.append(("ok", "distortion k1 %.4f k2 %.4f p1 %.5f p2 %.5f k3 %.4f" % tuple(k)))
    return msgs


# =====================================================================================================
# Capturing
# =====================================================================================================
class Collector:
    """Decides which detections become stored views."""

    def __init__(self, size, min_dist=0.15, still_px=1.2):
        self.views, self.frames = [], []
        self.size, self.K0 = size, nominal_K(size)
        self.min_dist, self.still_px = min_dist, still_px
        self.prev = None

    def still(self, v):
        """True when the board has not moved since the last detection (no motion blur)."""
        prev, self.prev = self.prev, v
        if prev is None or len(prev.img) != len(v.img):
            return False
        return float(np.mean(np.linalg.norm(prev.img - v.img, axis=1))) < self.still_px

    def novelty(self, v):
        if not self.views:
            return 9.9
        f = v.features(self.K0, self.size)
        return min(float(np.linalg.norm(f - o.features(self.K0, self.size))) for o in self.views)

    def add(self, v, frame):
        self.views.append(v)
        self.frames.append(frame)

    def undo(self):
        if self.views:
            self.views.pop()
            self.frames.pop()


def hint(col):
    """What to do next, from the stored views."""
    if len(col.views) < 3:
        return "move the board through the image, tilt it"
    g = coverage_grid(col.views, col.size)
    if (g == 0).any():
        iy, ix = np.argwhere(g == 0)[0]
        return "board to the %s %s of the image" % (("top", "middle", "bottom")[iy], ("left", "left-centre", "right-centre", "right")[ix])
    n_tilt = sum(tilt_of(v, col.K0) > 20 for v in col.views)
    if n_tilt < 0.35 * len(col.views):
        return "tilt the board more (30-45 deg)"
    return "vary the distance (closer, farther) and the tilt"


def draw_overlay(frame, det, col, n_target, msg, auto):
    img = frame.copy()
    h, w = img.shape[:2]
    if det is not None:
        for p in det[0]:
            cv2.circle(img, (int(p[0]), int(p[1])), 5, (0, 255, 0), -1)
    g = coverage_grid(col.views, col.size)
    for iy in range(g.shape[0]):
        for ix in range(g.shape[1]):
            x0, x1 = ix * w // g.shape[1], (ix + 1) * w // g.shape[1]
            y0, y1 = iy * h // g.shape[0], (iy + 1) * h // g.shape[0]
            cv2.rectangle(img, (x0, y0), (x1, y1), (0, 200, 0) if g[iy, ix] else (0, 0, 255), 2 if g[iy, ix] else 1)
    for i, t in enumerate(["views %d / %d%s" % (len(col.views), n_target, "" if auto else "   (auto capture OFF)"), msg]):
        cv2.putText(img, t, (20, 50 + 50 * i), cv2.FONT_HERSHEY_SIMPLEX, 1.4, (0, 0, 0), 6, cv2.LINE_AA)
        cv2.putText(img, t, (20, 50 + 50 * i), cv2.FONT_HERSHEY_SIMPLEX, 1.4, (255, 255, 255), 2, cv2.LINE_AA)
    s = 960.0 / w
    return cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)


def capture_live(args, board, log=print):
    dev = cc.resolve_device(args.camera, args.device)
    cap = cc.open_camera(dev, args.width, args.height, 30, "MJPG", focus=args.focus, exposure=args.exposure,
                         gain=args.gain, log=log)
    gui = not args.no_gui and cc.have_display()
    size = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
    col = Collector(size)
    auto, t_end, last_det_t, det = True, time.time() + args.seconds, 0.0, None
    last_store = 0.0
    win = "calibrate camera %s (q = finish)" % (args.camera if args.camera else dev)
    if gui:
        cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    log("collecting up to %d views (Ctrl-C or q to finish early) ..." % args.views)
    try:
        while time.time() < t_end and len(col.views) < args.views:
            frame, gray = cc.grab_gray(cap)
            if frame is None:
                log("no frame from the camera")
                break
            now = time.time()
            msg = hint(col)
            if now - last_det_t > 0.2:                       # detection at ~5 Hz: 1080p detection is slow
                last_det_t = now
                det = board.detect(gray)
                if det is not None and len(det[1]) >= args.min_corners:
                    v = view_from_detection(board, det)
                    still = col.still(v)
                    nov = col.novelty(v)
                    if auto and still and nov > col.min_dist and now - last_store > 0.8:
                        v.name = "view%03d" % len(col.views)
                        col.add(v, frame.copy())
                        last_store = now
                        log("  view %2d stored (%d corners): %s" % (len(col.views), len(v.img), hint(col)))
                    elif not still:
                        msg = "hold still"
                    elif nov <= col.min_dist:
                        msg = "too similar to a stored view: " + hint(col)
                else:
                    det = None
                    col.prev = None
                    msg = "board not found: " + msg
            if gui:
                cv2.imshow(win, draw_overlay(frame, det, col, args.views, msg, auto))
                k = cv2.waitKey(1) & 0xFF
                if k in (ord("q"), 27):
                    break
                if k == ord("a"):
                    auto = not auto
                if k == ord("u"):
                    col.undo()
                if k == ord("c") and det is not None and len(det[1]) >= args.min_corners:
                    v = view_from_detection(board, det)
                    v.name = "view%03d" % len(col.views)
                    col.add(v, frame.copy())
                    log("  view %2d stored by hand" % len(col.views))
            else:
                time.sleep(0.02)
    except KeyboardInterrupt:
        log("\nstopped by the user")
    finally:
        cap.release()
        if gui:
            cv2.destroyAllWindows()
    return col.views, col.frames, size, dev


def collect_from_images(pattern, board, min_corners, log=print):
    paths = sorted(glob.glob(os.path.expanduser(pattern)))
    if not paths:
        raise SystemExit("no images match '%s'" % pattern)
    views, size = [], None
    for p in paths:
        gray = cv2.imread(p, cv2.IMREAD_GRAYSCALE)
        if gray is None:
            continue
        if size is None:
            size = (gray.shape[1], gray.shape[0])
        elif (gray.shape[1], gray.shape[0]) != size:
            log("  skipping %s: size %dx%d differs from %dx%d" % (os.path.basename(p), gray.shape[1], gray.shape[0], *size))
            continue
        det = board.detect(gray)
        if det is None or len(det[1]) < min_corners:
            log("  %s: board not found" % os.path.basename(p))
            continue
        v = view_from_detection(board, det)
        v.name = os.path.basename(p)
        views.append(v)
    return views, size


# =====================================================================================================
# Main
# =====================================================================================================
def run(args, log=print):
    board, _ = cc.load_board(args.board)
    if args.square_mm:
        board.square_m = args.square_mm / 1e3
        if hasattr(board, "marker_m") and args.marker_mm:
            board.marker_m = args.marker_mm / 1e3
    log("board: %s" % board.describe())
    frames, dev = [], None
    if args.images:
        views, size = collect_from_images(args.images, board, args.min_corners, log)
    else:
        views, frames, size, dev = capture_live(args, board, log)
    log("\n%d usable view(s), image %dx%d" % (len(views), *size))
    if len(views) < args.min_views:
        raise SystemExit("need at least %d views (have %d): run again and collect more" % (args.min_views, len(views)))

    res, kept = calibrate_robust(views, size, args.model, not args.free_aspect, log=log)
    K0 = nominal_K(size)
    cv_rms = cross_validate(kept, size, args.model, not args.free_aspect)
    log("\n=== camera %s: %d views kept of %d, model '%s' (%s) ===" % (
        args.camera or "-", len(kept), len(views), args.model, MODELS[args.model][1]))
    K = res["K"]
    log("fx %.2f  fy %.2f  cx %.2f  cy %.2f  (1 sigma: f %.2f, cx %.2f, cy %.2f)" % (
        K[0, 0], K[1, 1], K[0, 2], K[1, 2], max(res["std"][0], res["std"][1]), res["std"][2], res["std"][3]))
    verdict = assess(res, kept, size, cv_rms, K0)
    for level, text in verdict:
        log("  [%-4s] %s" % (level, text))

    name = "cam%s" % args.camera if args.camera else "cam"
    out_dir = args.out
    os.makedirs(out_dir, exist_ok=True)
    yaml_path = os.path.join(out_dir, "%s_c920.yaml" % name)
    extra = {"tool": "calibration/calibrate_intrinsics.py", "date": time.strftime("%Y-%m-%d %H:%M:%S"),
             "board": board.describe(), "views": len(kept), "rms_px": round(res["rms"], 4),
             "cross_validated_rms_px": None if cv_rms is None else round(cv_rms, 4), "model": args.model,
             "focus_absolute": args.focus, "device": dev or "images", "verdict": [t for _, t in verdict]}
    cc.write_intrinsics_yaml(yaml_path, name, K, res["dist"], size, extra)
    log("\nwrote %s" % yaml_path)
    report = {"K": K, "dist": res["dist"], "size": size, "rms": res["rms"], "cv_rms": cv_rms, "std": res["std"],
              "view_err": {v.name: float(e) for v, e in zip(kept, res["view_err"])}, "extra": extra}
    cc.dump_json(os.path.join(out_dir, "%s_intrinsics_report.json" % name), report)
    if frames:
        cap_dir = os.path.join(out_dir, "captures", name + "_" + cc.stamp())
        os.makedirs(cap_dir, exist_ok=True)
        for v, f in zip(views, frames):
            cv2.imwrite(os.path.join(cap_dir, v.name + ".png"), f)
        log("frames stored in %s (re-run offline with --images '%s/*.png')" % (cap_dir, cap_dir))
        last = frames[-1]
        und = cv2.undistort(last, K, res["dist"])
        both = np.hstack([last, und])
        cv2.imwrite(os.path.join(out_dir, "%s_undistort_preview.jpg" % name),
                    cv2.resize(both, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA))
    if args.install:
        dst = os.path.expanduser("~/.magis/cameras")
        os.makedirs(dst, exist_ok=True)
        shutil.copy(yaml_path, os.path.join(dst, "%s_c920.yaml" % name))
        log("installed to %s/%s_c920.yaml" % (dst, name))
    else:
        log("install it with:  cp %s ~/.magis/cameras/   (or re-run with --install)" % yaml_path)
    return res, kept, verdict


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--camera", type=int, help="camera number 1 or 2 (names the result, picks /dev/camN)")
    ap.add_argument("--device", help="video device, e.g. /dev/video2 (default /dev/cam<N>)")
    ap.add_argument("--images", help="glob of saved images instead of a live camera")
    ap.add_argument("--board", default=DEFAULT_BOARD, help="board .yaml written by generate_chessboard.py / generate_charuco.py")
    ap.add_argument("--square-mm", type=float, help="measured square size if the print differs from the design")
    ap.add_argument("--marker-mm", type=float, help="measured marker size (ChArUco)")
    ap.add_argument("--views", type=int, default=30, help="views to collect (default 30)")
    ap.add_argument("--min-views", type=int, default=12)
    ap.add_argument("--min-corners", type=int, default=12)
    ap.add_argument("--seconds", type=float, default=600.0, help="give up collecting after this long")
    ap.add_argument("--width", type=int, default=1920, help="w200: 1280")
    ap.add_argument("--height", type=int, default=1080, help="w200: 720")
    ap.add_argument("--focus", type=int, default=0, help="locked focus_absolute (use the value the camera node uses)")
    ap.add_argument("--exposure", type=int, default=None, help="manual exposure in 100 us units (default: leave the camera on auto)")
    ap.add_argument("--gain", type=int, default=None)
    ap.add_argument("--model", choices=sorted(MODELS), default="standard")
    ap.add_argument("--free-aspect", action="store_true", help="let fx and fy differ (default: square pixels, fx = fy)")
    ap.add_argument("--no-gui", action="store_true")
    ap.add_argument("--out", default=cc.OUT_DIR)
    ap.add_argument("--install", action="store_true", help="copy the result to ~/.magis/cameras/")
    args = ap.parse_args()
    if args.camera is None and not args.device and not args.images:
        ap.error("give --camera N (and/or --device) or --images")
    run(args)


if __name__ == "__main__":
    main()

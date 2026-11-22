"""Fit the camera-realism parameters (magis_aruco.camera_realism) so that the simulated detector output looks like the real one.

Offline, no Gazebo: the Gazebo marker plate (unlit texture, 5/7 black square + quiet zone) is rendered 4x supersampled at a known
sub-pixel pose (what Gazebo's antialiasing does), degraded, and run through the REAL detector (same parameters as make aruco, a lead-in
frame first so that ROI tracking and the rescue search behave as live). Targets are measured on the real roof recordings:

  edge softness     10-90 % rise of the marker edge at rest      2.4 px          (levels of real frames, bag 2026_11_13)
  static jitter     std of one detected corner coordinate        0.22 px         (5 min static marker, bag 2026_11_12)
  detection         P(detected | blur px)                         see TARGET_P    (hand-moved marker, mocap-aligned: bags 2026_11_17)
  edge loss         detected side shrinks with blur by            see TARGET_LOSS (same)
where blur px = marker image speed [px/s] * 5 ms (the real exposure setting), as in the real analysis.

  python3 ekf_analysis/calibrate_realism.py [--trials 60] [--out evaluations/realism]
"""
import argparse
import itertools
import json
import math
import os
import sys
import time

import cv2
import numpy as np
import yaml

WS = os.environ.get("MAGIS_WS", os.getcwd())
sys.path.insert(0, os.path.join(WS, "src", "magis_aruco"))
from magis_aruco.camera_realism import NoisePool, Realism, degrade, jpeg_roundtrip   # noqa: E402
from magis_aruco.detection import DEFAULT_PARAMS, Detector            # noqa: E402

F, W, H, CX, CY = 1415.7, 1920, 1080, 966.6, 509.9      # the fitted real lens (ekf_analysis fit, see report)
FLOOR = 12                                               # what the sim floor renders as before the tone curve (-> ~97 real grey)
TEX = os.path.join(WS, "src/magis_gazebo/models/magis_x2/materials/textures/aruco_3x3_01.png")

# real, from the mocap-aligned fits (mean of the two sessions where they agree), x = blur px at 5 ms
TARGET_P = {(0.0, 0.5): 0.995, (0.5, 1.0): 0.99, (1.0, 1.5): 0.85, (1.5, 2.5): 0.40, (2.5, 4.0): 0.08, (4.0, 9.0): 0.0}
TARGET_LOSS = {0.37: 0.24, 0.62: 0.69, 0.87: 1.2, 1.12: 1.7, 1.37: 2.0, 1.75: 2.1}        # side shrink [px] relative to rest
TARGET_RISE, TARGET_JITTER = 2.4, 0.22


def detector_params():
    with open(os.path.join(WS, "src/magis_aruco/config/detector.yaml")) as f:
        p = yaml.safe_load(f)["/**"]["ros__parameters"]
    out = {k: p[k] for k in DEFAULT_PARAMS if k in p}
    out["dictionary"] = "CUSTOM_3X3"
    return out


def make_detector():
    return Detector(detector_params(), ids=list(range(1, 11)), roi_tracking=True, full_every=10, roi_margin=80)


def pose_corners(centre, side_px, yaw, tilt, tilt_dir):
    """Image position (OpenCV, pixel centre = integer) of the 4 plate corners of a marker with black side `side_px` px at `centre`."""
    S = 0.06
    z = F * S / side_px
    c3 = np.array([(centre[0] - CX) * z / F, (centre[1] - CY) * z / F, z])
    cy_, sy_ = math.cos(yaw), math.sin(yaw)
    Rz = np.array([[cy_, -sy_, 0], [sy_, cy_, 0], [0, 0, 1.0]])
    ax = np.array([math.cos(tilt_dir), math.sin(tilt_dir), 0.0])
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    Rt = np.eye(3) + math.sin(tilt) * K + (1 - math.cos(tilt)) * K @ K
    h = S * 7.0 / 5.0 / 2.0
    pl = np.array([[-h, -h, 0], [h, -h, 0], [h, h, 0], [-h, h, 0]])           # texture TL, TR, BR, BL on the plate
    pc = (Rt @ Rz @ pl.T).T + c3
    return pc[:, :2] / pc[:, 2:3] * F + np.array([CX, CY])


def render(tex, centre, side_px, yaw, tilt, tilt_dir, ss=4):
    """Full-frame uint8 image of the plate on the floor, and the true marker corners (TL, TR, BR, BL) in OpenCV pixel coordinates."""
    quad = pose_corners(centre, side_px, yaw, tilt, tilt_dir).astype(np.float64)
    n = tex.shape[0]
    src = np.array([[-.5, -.5], [n - .5, -.5], [n - .5, n - .5], [-.5, n - .5]], np.float64)
    Hm = cv2.getPerspectiveTransform(src.astype(np.float32), quad.astype(np.float32))
    mk = np.array([[31.5, 31.5], [191.5, 31.5], [191.5, 191.5], [31.5, 191.5]], np.float64)
    truth = cv2.perspectiveTransform(mk.reshape(1, -1, 2), Hm).reshape(4, 2)
    x0, y0 = int(math.floor(quad[:, 0].min())) - 6, int(math.floor(quad[:, 1].min())) - 6
    x1, y1 = int(math.ceil(quad[:, 0].max())) + 7, int(math.ceil(quad[:, 1].max())) + 7
    S = np.array([[ss, 0, ss * (0.5 - x0) - 0.5], [0, ss, ss * (0.5 - y0) - 0.5], [0, 0, 1.0]])
    big = cv2.warpPerspective(tex, S @ Hm, ((x1 - x0) * ss, (y1 - y0) * ss), flags=cv2.INTER_LINEAR,
                              borderMode=cv2.BORDER_CONSTANT, borderValue=FLOOR)
    small = cv2.resize(big, (x1 - x0, y1 - y0), interpolation=cv2.INTER_AREA)
    img = np.full((H, W), FLOOR, np.uint8)
    img[y0:y1, x0:x1] = small
    return img, truth


def proc(img, markers, p, noise=None):
    """What the detector gets: the degraded frame after the camera's JPEG (the degrade node publishes JPEG, like the real camera node)."""
    return jpeg_roundtrip(degrade(img, markers, p, noise), p.jpeg_quality)


def side(c):
    return float(np.mean([np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)]))


def detect_one(det, img, truth):
    for i, c in det.detect(img):
        if i == 1 and np.linalg.norm(c.mean(0) - truth.mean(0)) < 10:
            return c
    return None


def rest_metrics(p, tex, n=150, seed=3):
    """Static marker, fresh noise every frame: corner jitter, edge rise, side deficit."""
    rng = np.random.RandomState(seed)
    noise = NoisePool((H, W), p.noise_std, seed=seed)
    cen = (884.3, 367.1)
    img0, truth = render(tex, cen, 28.0, 0.4, 0.05, 0.3)
    det = make_detector()
    cs = []
    for k in range(n):
        d = proc(img0, [], p, noise)
        c = detect_one(det, d, truth)
        if c is not None:
            cs.append(c)
    cs = np.array(cs)
    jitter = float(np.mean(cs.std(0)))
    deficit = side(truth) - np.mean([side(c) for c in cs])
    # edge rise across the TL->TR outer edge of the noise-free degraded image
    d = proc(img0, [], Realism(**{**p.__dict__, "noise_std": 0.0}))
    a, b = truth[0], truth[1]
    t = (b - a) / np.linalg.norm(b - a)
    nrm = np.array([t[1], -t[0]])
    xs = np.arange(-7, 7.01, 0.1)
    prof = np.zeros_like(xs)
    for s in np.linspace(0.2, 0.8, 9):
        pts = np.array([a + (b - a) * s + nrm * x for x in xs])
        prof += cv2.remap(d.astype(np.float32), pts[:, 0].astype(np.float32).reshape(1, -1),
                          pts[:, 1].astype(np.float32).reshape(1, -1), cv2.INTER_LINEAR)[0]
    prof /= 9
    lo, hi = prof.min(), prof.max()
    lvl = lambda f: xs[np.where(np.diff(np.sign(prof - (lo + f * (hi - lo)))))[0][0]]
    rise = abs(lvl(0.9) - lvl(0.1))
    return dict(jitter_px=jitter, rise_10_90_px=float(rise), deficit_px=float(deficit), n=len(cs))


def blur_curve(p, tex, trials, seed=5, speeds=(0.0, 0.25, 0.5, 0.75, 1.0, 1.25, 1.5, 2.0, 2.5, 3.0, 4.0)):
    rng = np.random.RandomState(seed)
    noise = NoisePool((H, W), p.noise_std, seed=seed)
    out = []
    for x in speeds:
        det_n = 0
        loss, cerr = [], []
        for _ in range(trials):
            side_px = rng.uniform(24, 44)
            cen = (rng.uniform(300, 1650), rng.uniform(200, 900))
            yaw, tilt, td = rng.uniform(-math.pi, math.pi), rng.uniform(0, math.radians(15)), rng.uniform(0, 2 * math.pi)
            img, truth = render(tex, cen, side_px, yaw, tilt, td)
            det = make_detector()
            if detect_one(det, proc(img, [], p, noise), truth) is None:      # lead-in at rest: sets the tracking ROI like live
                continue
            ang = rng.uniform(0, 2 * math.pi)
            v = np.array([math.cos(ang), math.sin(ang)]) * x / p.exposure_s
            moved = proc(img, [(truth.mean(0), side_px, v)], p, noise)
            c = detect_one(det, moved, truth)
            if c is not None:
                det_n += 1
                loss.append(side(truth) - side(c))
                cerr.append(np.linalg.norm(c.mean(0) - truth.mean(0)))
        out.append(dict(x=x, p=det_n / trials, loss=float(np.median(loss)) if loss else None,
                        loss_mad=float(1.4826 * np.median(np.abs(np.array(loss) - np.median(loss)))) if loss else None,
                        centre_med=float(np.median(cerr)) if cerr else None))
    return out


def score(curve):
    """Squared error against the real detection curve and the real edge-loss slope (relative to the first bin)."""
    e_p, n_p = 0.0, 0
    for r in curve:
        for (a, b), pt in TARGET_P.items():
            if a <= r["x"] < b:
                e_p += (r["p"] - pt) ** 2
                n_p += 1
    base = next(r["loss"] for r in curve if r["x"] == 0.0 and r["loss"] is not None)
    e_l, n_l = 0.0, 0
    for xt, lt in TARGET_LOSS.items():
        near = min((r for r in curve if r["loss"] is not None), key=lambda r: abs(r["x"] - xt))
        if abs(near["x"] - xt) < 0.2:
            e_l += ((near["loss"] - base) - lt) ** 2 / 0.25
            n_l += 1
    return e_p / max(n_p, 1) * 4.0 + e_l / max(n_l, 1), e_p / max(n_p, 1), e_l / max(n_l, 1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--trials", type=int, default=40)
    ap.add_argument("--out", default=os.path.join(WS, "evaluations/realism"))
    ap.add_argument("--scales", default="1.0,1.5,2.0,2.5,3.0")
    ap.add_argument("--psf", default="0.8,1.0")
    ap.add_argument("--noise", default="1.9,3.0")
    ap.add_argument("--jpeg", type=int, default=95, help="JPEG quality of the camera stream (95 -> ~380 KB per frame, the real ones are ~406 KB)")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    tex = cv2.imread(TEX, cv2.IMREAD_GRAYSCALE)
    t0 = time.time()
    print("== 1. softness and noise at rest (targets: rise %.1f px, corner jitter %.2f px)" % (TARGET_RISE, TARGET_JITTER))
    rest = []
    for psf, nz in itertools.product([float(v) for v in a.psf.split(",")], [float(v) for v in a.noise.split(",")]):
        r = rest_metrics(Realism(psf_sigma_px=psf, noise_std=nz, jpeg_quality=a.jpeg), tex)
        r.update(psf=psf, noise=nz)
        rest.append(r)
        print("  psf %.2f noise %.1f: rise %.2f px  jitter %.3f px  deficit %.2f px (%d frames)" % (psf, nz, r["rise_10_90_px"], r["jitter_px"], r["deficit_px"], r["n"]), flush=True)
    best_rest = min(rest, key=lambda r: abs(r["rise_10_90_px"] - TARGET_RISE) / 0.3 + abs(r["jitter_px"] - TARGET_JITTER) / 0.05)
    print("  -> psf %.2f, noise %.1f" % (best_rest["psf"], best_rest["noise"]))
    print("== 2. blur: detection and edge loss against blur px, one blur_scale at a time")
    rows = []
    for k in [float(v) for v in a.scales.split(",")]:
        p = Realism(psf_sigma_px=best_rest["psf"], noise_std=best_rest["noise"], blur_scale=k, jpeg_quality=a.jpeg)
        cv_ = blur_curve(p, tex, a.trials)
        s, sp, sl = score(cv_)
        rows.append(dict(blur_scale=k, score=s, score_p=sp, score_loss=sl, curve=cv_))
        print("  blur_scale %.1f: score %.3f (detection %.3f, edge loss %.3f)   P(det): %s" % (
            k, s, sp, sl, " ".join("%.2f" % r["p"] for r in cv_)), flush=True)
        print("      loss: " + " ".join("%.2f" % r["loss"] if r["loss"] is not None else "  - " for r in cv_), flush=True)
    best = min(rows, key=lambda r: r["score"])
    print("  -> blur_scale %.1f   (%.0f s)" % (best["blur_scale"], time.time() - t0))
    # the real corner jitter has sources the pixel noise does not reproduce (JPEG blocks, vibration, flicker): the rest is injected on the corners
    jit = math.sqrt(max(TARGET_JITTER ** 2 - best_rest["jitter_px"] ** 2, 0.0))
    print("  -> corner jitter from the pixel noise %.3f px, to inject on the detected corners: %.3f px" % (best_rest["jitter_px"], jit))
    res = dict(realism=dict(psf_sigma_px=best_rest["psf"], noise_std=best_rest["noise"], blur_scale=best["blur_scale"], jpeg_quality=a.jpeg),
               corner_jitter_px=jit,
               rest=rest, blur=rows, targets=dict(P={"%g-%g" % k: v for k, v in TARGET_P.items()}, loss=TARGET_LOSS,
                                                  rise=TARGET_RISE, jitter=TARGET_JITTER))
    with open(os.path.join(a.out, "calibration.json"), "w") as f:
        json.dump(res, f, indent=1)
    print("wrote %s" % os.path.join(a.out, "calibration.json"))


if __name__ == "__main__":
    main()

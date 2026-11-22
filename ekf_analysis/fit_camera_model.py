"""Fit the real camera (lens, timing, marker print size, corner loss) to mocap-aligned recordings.  Provenance of src/magis_aruco/config/camera_error_c920.yaml.

  make run CMD="python3 ekf_analysis/fit_camera_model.py mocap_bags/calib_20261117_134936 mocap_bags/test_20261117_135757"

Per camera frame in which the marker was seen, the mocap pose of the plate (interpolated at the camera stamp + dt + row time) and a model of the camera
predict the four corner pixels; the corners the live detector measured are the data. Fitted (robust, Huber-like weights):
  camera pose in the mocap frame (6), where the marker sits on the rigid body (6), time offset dt and rolling-shutter coefficient,
  corner bias g (edge loss), focal length fx, principal point cx cy, [aspect, k1 k2 p1 p2, marker size].
Several nested models are fitted on each session in turn and scored on the OTHER one (held out) so that a parameter that does not generalise shows.
Start values: calibration/output/cameras_mocap.yaml (make mocap_extrinsics).  Writes evaluations/realism/lens_fit.json.
Result of 2026-11-22 (README of evaluations/realism): fx 1415.7 (nominal 1360.9, +4 %), cx 966.6, cy 509.9, dt +60 ms, row 31 ms, no distortion needed.
"""
import argparse
import json
import os
import sys

import cv2
import numpy as np
import yaml

WS = os.environ.get("MAGIS_WS", os.getcwd())
sys.path.insert(0, os.path.join(WS, "src", "magis_aruco"))
sys.path.insert(0, os.path.join(WS, "src", "magis_mocap_udp"))
from magis_mocap_udp.common import mocap_series, read_bag, stamp   # noqa: E402

NAMES = "rC0 rC1 rC2 tC0 tC1 tC2 rM0 rM1 rM2 tM0 tM1 tM2 dt ro g fx ar cx cy k1 k2 p1 p2 S".split()
I = {n: i for i, n in enumerate(NAMES)}
POSE = NAMES[:12]


def q2R(q):
    q = q / np.linalg.norm(q, axis=-1, keepdims=True)
    x, y, z, w = np.moveaxis(q, -1, 0)
    return np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), 2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
                     2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1).reshape(q.shape[:-1] + (3, 3))


def exp_rot(w):
    return cv2.Rodrigues(np.array(w, float).reshape(3, 1))[0]


class Session:
    def __init__(self, bag, grow, drone=1):
        data, _ = read_bag(bag, ["/mocap/plate/pose", "/cam1/markers"])
        self.tm, self.pm, qm = mocap_series(data["/mocap/plate/pose"])
        for i in range(1, len(qm)):                      # one hemisphere, so that interpolation is continuous
            if qm[i] @ qm[i - 1] < 0:
                qm[i] *= -1
        self.qm = qm
        t, uv = [], []
        for _, m in data["/cam1/markers"]:
            hit = [k for k in m.markers if k.id == drone]
            t.append(stamp(m.header))
            uv.append(np.array(hit[0].corners, float).reshape(4, 2) if hit else np.full((4, 2), np.nan))
        self.t, uv = np.array(t), np.array(uv)
        self.det = np.isfinite(uv[:, 0, 0])
        c = uv[self.det]
        d = c - c.mean(1, keepdims=True)                 # undo the live detector's corner_grow_px so that g is the whole edge loss
        self.raw = c - d / np.linalg.norm(d, axis=2, keepdims=True) * grow / 2 ** .5
        self.row = np.clip(c[..., 1].mean(1), 0, 1080) / 1080
        self.t0 = self.t[self.det] - 0.03 * self.row     # the live detector re-stamped at the marker's row (readout 30 ms)
        j = np.clip(np.searchsorted(self.tm, self.t0 + .07), 1, len(self.tm) - 1)
        self.ok = (self.tm[j] - self.tm[j - 1] < .05) & (self.t0 + .2 < self.tm[-1]) & (self.t0 - .1 > self.tm[0])
        a, _ = self.body(self.t0 + .06)
        b, _ = self.body(self.t0 + .08)
        self.v = np.linalg.norm(b - a, axis=1) / .02
        self.name = os.path.basename(bag.rstrip("/"))

    def body(self, t):
        j = np.clip(np.searchsorted(self.tm, t), 1, len(self.tm) - 1)
        a = np.clip((t - self.tm[j - 1]) / (self.tm[j] - self.tm[j - 1]), 0, 1)[:, None]
        return self.pm[j - 1] * (1 - a) + self.pm[j] * a, q2R(self.qm[j - 1] * (1 - a) + self.qm[j] * a)


def model(x, s, m, ref):
    RC0, RM0 = ref
    p = dict(zip(NAMES, x))
    pb, Rb = s.body(s.t0[m] + p["dt"] + p["ro"] * s.row[m])
    RC, RM, h = exp_rot(x[0:3]) @ RC0, exp_rot(x[6:9]) @ RM0, p["S"] / 2
    o = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]]) @ RM.T + x[9:12]
    pc = (pb[:, None] + o @ np.transpose(Rb, (0, 2, 1)) - x[3:6]) @ RC
    a, b = pc[..., 0] / pc[..., 2], pc[..., 1] / pc[..., 2]
    r = a * a + b * b
    f = 1 + p["k1"] * r + p["k2"] * r * r
    u = a * f + 2 * p["p1"] * a * b + p["p2"] * (r + 2 * a * a)
    v = b * f + p["p1"] * (r + 2 * b * b) + 2 * p["p2"] * a * b
    q = np.stack([u * p["fx"] + p["cx"], v * p["fx"] * p["ar"] + p["cy"]], -1)
    e = q - q.mean(1, keepdims=True)
    return q - e / np.linalg.norm(e, axis=2, keepdims=True) * p["g"] / 2 ** .5


def fit(sessions, free, x0, ref, max_speed=1.2):
    x = x0.copy()
    fi = [I[n] for n in free]
    step = np.array([1e-3 if n in ("dt", "ro") else .05 if n in ("g", "fx", "cx", "cy") else 1e-5 for n in free])
    masks = [s.ok & (s.v < max_speed) for s in sessions]
    res = lambda x: np.concatenate([(model(x, s, m, ref) - s.raw[m]).reshape(-1, 8) for s, m in zip(sessions, masks)])
    lam = 1e-4
    for _ in range(50):
        r = res(x)
        n = np.sqrt((r * r).mean(1))
        k = max(1.4826 * np.median(n), .2) * 1.5
        cost = lambda a: np.sum(k * k * np.log1p((a * a).mean(1) / (k * k)))
        w = np.sqrt(1 / (1 + (n / k) ** 2))[:, None]
        J = []
        for i, d in zip(fi, step):
            a, b = x.copy(), x.copy()
            a[i] += d
            b[i] -= d
            J.append(((res(a) - res(b)) / (2 * d) * w).ravel())
        J = np.array(J).T
        H, g = J.T @ J, J.T @ (r * w).ravel()
        c0, done = cost(r), True
        while lam < 1e5:
            y = x.copy()
            y[fi] += -np.linalg.solve(H + lam * np.diag(np.diag(H) + 1e-9), g)
            c1 = cost(res(y))
            if c1 < c0:
                x, lam, done = y, max(lam / 4, 1e-7), (c0 - c1) < 1e-6 * c0
                break
            lam *= 8
        if done:
            break
    return x


def median_px(x, s, ref):
    m = s.ok & (s.v < 1.2)
    r = model(x, s, m, ref) - s.raw[m]
    return float(np.median(np.sqrt((r * r).mean((1, 2)))))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("calibration_bag")
    ap.add_argument("test_bag")
    ap.add_argument("--init", default=os.path.join(WS, "calibration/output/cameras_mocap.yaml"))
    ap.add_argument("--live-corner-grow", type=float, default=1.232, help="corner_grow_px the live detector ran with in these bags")
    ap.add_argument("--out", default=os.path.join(WS, "evaluations/realism/lens_fit.json"))
    a = ap.parse_args()
    Y = yaml.safe_load(open(a.init))
    Z, M = Y["cameras"][0], Y["mocap"]
    RC0, RM0 = np.array(Z["R_wc"]).reshape(3, 3), q2R(np.array(M["body_to_marker"]["q_xyzw"]))
    x0 = np.array([0, 0, 0, *Z["position"], 0, 0, 0, *M["body_to_marker"]["t"], M["time_offset_s"], .03, a.live_corner_grow, 1360.887, 1, 960, 540, 0, 0, 0, 0, .06])
    C, T = Session(a.calibration_bag, a.live_corner_grow), Session(a.test_bag, a.live_corner_grow)
    ref = (RC0, RM0)
    ladder = [("pose only", POSE), ("+ timing", POSE + ["dt", "ro"]), ("+ corner bias", POSE + ["dt", "ro", "g"]), ("+ focal length", POSE + ["dt", "ro", "g", "fx"]),
              ("+ principal point", POSE + ["dt", "ro", "g", "fx", "ar", "cx", "cy"]), ("+ distortion", POSE + NAMES[12:23]), ("+ marker size", POSE + NAMES[12:24])]
    out = {"models": []}
    for tag, train, held in (("fit on calibration, held out: test", C, T), ("fit on test, held out: calibration", T, C)):
        print("###", tag)
        x = x0.copy()
        for name, free in ladder:
            x = fit([train], free, x, ref)
            print("  %-18s train %.2f px   held out %.2f px   fx %.1f cx %.1f cy %.1f dt %+.1f ms row %.1f ms g %.2f" % (
                name, median_px(x, train, ref), median_px(x, held, ref), x[I["fx"]], x[I["cx"]], x[I["cy"]], 1e3 * x[I["dt"]], 1e3 * x[I["ro"]], x[I["g"]]), flush=True)
            out["models"].append(dict(fit_on=train.name, model=name, held_out_px=median_px(x, held, ref), **{k: float(x[I[k]]) for k in NAMES[12:]}))
    j = fit([C, T], POSE + ["dt", "ro", "g", "fx", "cx", "cy", "S"], x0, ref)
    out["joint"] = {k: float(j[I[k]]) for k in NAMES[12:]}
    out["joint"]["camera_in_mocap"] = [float(v) for v in j[3:6]]
    print("### joint fit of both sessions:", {k: round(v, 4) for k, v in out["joint"].items() if k in ("fx", "cx", "cy", "dt", "ro", "g", "S")})
    json.dump(out, open(a.out, "w"), indent=1)
    print("wrote", a.out)


if __name__ == "__main__":
    main()

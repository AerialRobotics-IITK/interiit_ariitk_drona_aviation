"""Read a live/finished make eval run folder: raw and EKF vs truth (interpolated to each sample's time), per 5 s window + total.
Usage: python3 read_eval_run.py <run_dir> [K]"""
import sys, math
import numpy as np

d = sys.argv[1]; K = sys.argv[2] if len(sys.argv) > 2 else "3"
load = lambda n: np.genfromtxt(f"{d}/{n}_drone{K}.csv", delimiter=",", skip_header=1)
tr, ek, rw = load("truth"), load("ekf"), load("raw")
t0 = tr[0, 0]


def rpy(q):
    x, y, z, w = q.T
    return np.degrees(np.stack([np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
                                np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)),
                                np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))], 1))


def err(a):
    a = a[(a[:, 0] >= tr[0, 0]) & (a[:, 0] <= tr[-1, 0])]
    tp = np.stack([np.interp(a[:, 0], tr[:, 0], tr[:, i]) for i in (1, 2, 3)], 1)
    idx = np.clip(np.searchsorted(tr[:, 0], a[:, 0]), 0, len(tr) - 1)
    ea = rpy(a[:, 7:11]) - rpy(tr[idx, 7:11]); ea[:, 2] = (ea[:, 2] + 180) % 360 - 180
    return a[:, 0] - t0, (a[:, 1:4] - tp) * 100, ea, tp


print(f"run {d}  truth {len(tr)} ekf {len(ek)} raw {len(rw)}  duration {tr[-1,0]-t0:.0f} s")
te, ee, ea, tp = err(ek)
tr_, er, ra, _ = err(rw)
print("\n  t[s]   truth x     y     z  | EKF err dx   dy   dz cm  droll dpitch dyaw | RAW err dx   dy   dz cm  droll dpitch")
for s in np.arange(0, te[-1], 5):
    m = (te >= s) & (te < s + 5); r = (tr_ >= s) & (tr_ < s + 5)
    if not m.any(): continue
    p = tp[m].mean(0); e = ee[m].mean(0); a = ea[m].mean(0)
    rr = er[r].mean(0) if r.any() else [np.nan] * 3; raa = ra[r].mean(0) if r.any() else [np.nan] * 3
    print(f"{s:5.0f}  {p[0]:+.2f} {p[1]:+.2f} {p[2]:+.2f}  |  {e[0]:+5.1f}{e[1]:+5.1f}{e[2]:+5.1f}  {a[0]:+5.1f} {a[1]:+5.1f} {a[2]:+5.1f}"
          f" |  {rr[0]:+5.1f}{rr[1]:+5.1f}{rr[2]:+5.1f}  {raa[0]:+5.1f} {raa[1]:+5.1f}")
for name, e, a in (("EKF", ee, ea), ("RAW", er, ra)):
    rms = np.sqrt((e ** 2).mean(0)); arms = np.sqrt((a ** 2).mean(0))
    print(f"\n{name}: rms x {rms[0]:.1f} y {rms[1]:.1f} z {rms[2]:.1f} cm, 3D {np.sqrt((e**2).sum(1).mean()):.1f} cm, "
          f"p95 |xy| {np.percentile(np.hypot(e[:,0], e[:,1]), 95):.1f} cm, mean x {e[:,0].mean():+.1f} y {e[:,1].mean():+.1f} z {e[:,2].mean():+.1f} cm")
    print(f"     rms roll {arms[0]:.1f} pitch {arms[1]:.1f} yaw {arms[2]:.1f} deg, mean roll {a[:,0].mean():+.1f} pitch {a[:,1].mean():+.1f} yaw {a[:,2].mean():+.1f} deg")

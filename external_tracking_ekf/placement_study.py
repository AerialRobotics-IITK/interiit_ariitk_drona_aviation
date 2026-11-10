#!/usr/bin/env python3
"""Where should the two cameras go?  A search for the mounting that minimises the depth (z) error of the camera odometry.

Why z is the weak axis. A camera looking down measures x and y from where the marker is in the image, but z only from how
LARGE the marker looks (5 cm at 3 m is ~23 px) and, for two cameras, from the triangulation angle between them. A marker
that is detected a fraction of a pixel too small (blur, anti-aliasing, a tilted print: the "corner bias") is a depth error of
Z^2 * bias / (f * marker size): 0.25 px at 3 m is 6 cm. The bias is nearly the same in both cameras, so it can only be separated
from the true depth by TRIANGULATION: cameras far apart, looking at the drone from clearly different directions.

This script scores a layout with the single-frame Cramer-Rao bound of (x, y, z, yaw, corner bias): the bias is an unknown
nuisance parameter with a prior sigma (--sigma-g), so the bound on z includes what the bias costs. Visibility rules are those of
ekf_sim.py (all four corners inside the image, >= 16 px per edge, line of sight >= 25 deg above the marker plane).
The room frame is that of the config files: origin at the centre of the floor, x along the breadth, y between the cameras.

    python3 placement_study.py                       # compare the standard layouts and search the best one
    python3 placement_study.py --search-only --maxiter 80 --sym point
    python3 placement_study.py --height 3.5          # cameras no higher than 3.5 m (e.g. a rig)

Needs numpy and scipy (matplotlib optional, for the maps).
"""
import argparse
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))

# ---- scenario (same numbers as ekf_sim.py) ------------------------------------------------------------
W, H = 1920, 1080
HFOV = 70.4
F = (W / 2.0) / math.tan(math.radians(HFOV) / 2.0)          # 1360 px
CX, CY = W / 2.0, H / 2.0
MARKER = 0.05
MARKER_DZ = 0.032
MIN_EDGE_PX = 16.0                                          # what the Gazebo detector really needs (report section 10)
MARGIN_PX = 4.0
SKEW_MIN_DEG = 25.0
ROOM = 5.0
R_BM = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])


def look_rotation(forward, hint):
    f = np.asarray(forward, float)
    f = f / np.linalg.norm(f)
    right = np.cross(f, hint)
    right /= np.linalg.norm(right)
    return np.column_stack([right, np.cross(f, right), f])


def camera(pos, tilt_deg, az_deg, roll_deg, hfov=HFOV):
    """Optical-frame rotation + centre. The axis leans `tilt` from straight down toward compass heading `az` (0 = +x,
    90 = +y); `roll` is the heading (same compass) that ends up on the image's "up" side."""
    t, a, r = math.radians(tilt_deg), math.radians(az_deg), math.radians(roll_deg)
    fwd = [math.sin(t) * math.cos(a), math.sin(t) * math.sin(a), -math.cos(t)]
    hint = np.array([math.cos(r), math.sin(r), 0.0])
    if abs(np.dot(hint, fwd)) > 0.999:                        # degenerate: hint along the axis
        hint = np.array([-math.sin(r), math.cos(r), 0.0])
    return dict(R=look_rotation(fwd, hint), c=np.asarray(pos, float))


# ---- geometry ---------------------------------------------------------------------------------------------
_MC = np.array([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]], float) * (MARKER / 2.0)
_CB = _MC @ R_BM.T + np.array([0.0, 0.0, MARKER_DZ])        # corners in the body frame (level, yaw 0)


def corners_world(P, yaw):
    """P (N,3) base positions, yaw (N,) -> (N,4,3)."""
    cy, sy = np.cos(yaw), np.sin(yaw)
    x = _CB[None, :, 0] * cy[:, None] - _CB[None, :, 1] * sy[:, None]
    y = _CB[None, :, 0] * sy[:, None] + _CB[None, :, 1] * cy[:, None]
    z = np.broadcast_to(_CB[None, :, 2], x.shape)
    return np.stack([x, y, z], axis=-1) + P[:, None, :]


def project(cam, pts):
    pc = (pts - cam["c"]) @ cam["R"]
    z = pc[..., 2]
    uv = pc[..., :2] / z[..., None] * F + np.array([CX, CY])
    return uv, z


def visible(cam, P, pts):
    uv, z = project(cam, pts)
    ok = (z > 0.05).all(axis=1)
    ok &= (uv[..., 0] > MARGIN_PX).all(axis=1) & (uv[..., 0] < W - MARGIN_PX).all(axis=1)
    ok &= (uv[..., 1] > MARGIN_PX).all(axis=1) & (uv[..., 1] < H - MARGIN_PX).all(axis=1)
    edges = np.linalg.norm(uv - np.roll(uv, -1, axis=1), axis=2)
    ok &= edges.min(axis=1) >= MIN_EDGE_PX
    ray = cam["c"] - P
    ray /= np.linalg.norm(ray, axis=1, keepdims=True)
    ok &= np.degrees(np.arcsin(np.clip(ray[:, 2], -1, 1))) >= SKEW_MIN_DEG       # marker normal = +z
    return ok, uv


def crlb(cams, P, sigma_px, sigma_g):
    """Per point: (n cameras seeing it, sigma_z with the bias unknown, sigma_z with the bias known, sigma_xy, sigma_xyz
    with the bias unknown). The parameters are x, y, z, yaw and g, the edge shrink [px] of the detector (prior sigma_g)."""
    N = len(P)
    yaw0 = np.zeros(N)
    info = np.zeros((N, 5, 5))
    n_seen = np.zeros(N, int)
    for cam in cams:
        pts = corners_world(P, yaw0)
        ok, uv0 = visible(cam, P, pts)
        n_seen += ok
        J = np.zeros((N, 8, 5))
        eps = 1e-6
        for k in range(4):
            d = np.zeros(4)
            d[k] = eps
            plus = corners_world(P + np.r_[d[:3], 0][:3], yaw0 + d[3])
            minus = corners_world(P - np.r_[d[:3], 0][:3], yaw0 - d[3])
            J[:, :, k] = ((project(cam, plus)[0] - project(cam, minus)[0]) / (2 * eps)).reshape(N, 8)
        ctr = uv0.mean(axis=1, keepdims=True)
        u = uv0 - ctr
        u /= np.maximum(np.linalg.norm(u, axis=2, keepdims=True), 1e-9)
        J[:, :, 4] = (-u / math.sqrt(2.0)).reshape(N, 8)          # the detector's corners sit g / sqrt(2) inside along the diagonals
        J *= ok[:, None, None]
        info += np.einsum("nij,nik->njk", J, J) / sigma_px ** 2
    out = np.full((N, 5), np.nan)
    ok_pts = n_seen >= 1
    for n in np.flatnonzero(ok_pts):
        I = info[n].copy()
        I_g = I + np.diag([0, 0, 0, 0, 1.0 / sigma_g ** 2])
        try:
            C = np.linalg.inv(I_g)
            Ck = np.linalg.inv(I[:4, :4] + np.eye(4) * 1e-12)
        except np.linalg.LinAlgError:
            continue
        out[n] = [math.sqrt(C[2, 2]), math.sqrt(Ck[2, 2]), math.sqrt(C[0, 0] + C[1, 1]),
                  math.sqrt(C[0, 0] + C[1, 1] + C[2, 2]), 0.0]
    return n_seen, out[:, 0], out[:, 1], out[:, 2], out[:, 3]


# ---- scoring ---------------------------------------------------------------------------------------------
def grid(half, step, zs):
    xs = np.arange(-half, half + 1e-9, step)
    X, Y, Z = np.meshgrid(xs, xs, zs, indexing="ij")
    return np.column_stack([X.ravel(), Y.ravel(), Z.ravel()])


FLOOR_ZONE = grid(1.5, 0.375, [0.03])                        # where the drones stand before take-off
AIR = grid(1.5, 0.375, [0.4, 0.8, 1.2, 1.6])                 # the volume they fly in (|x|, |y| <= 1.5 m)
WIDE = grid(2.1, 0.3, [0.4, 0.8, 1.2, 1.6])                  # wider: nice to have
CAP = 0.25                                                    # sigma_z charged to an unseen point [m]


def evaluate(cams, sigma_px=0.7, sigma_g=0.3):
    n0, sz0, szk0, sxy0, s30 = crlb(cams, FLOOR_ZONE, sigma_px, sigma_g)
    n1, sz1, szk1, sxy1, s31 = crlb(cams, AIR, sigma_px, sigma_g)
    n2, sz2, szk2, sxy2, s32 = crlb(cams, WIDE, sigma_px, sigma_g)
    seen_air = n1 >= 1
    out = dict(
        floor_cov=float(np.mean(n0 >= 1)),
        air_cov=float(np.mean(seen_air)),
        air_stereo=float(np.mean(n1 >= 2)),
        wide_cov=float(np.mean(n2 >= 1)),
        sz=float(np.nanmean(np.where(seen_air, sz1, np.nan))) if seen_air.any() else np.nan,
        sz_known=float(np.nanmean(np.where(seen_air, szk1, np.nan))) if seen_air.any() else np.nan,
        sz_p95=float(np.nanpercentile(sz1[seen_air], 95)) if seen_air.any() else np.nan,
        sxy=float(np.nanmean(np.where(seen_air, sxy1, np.nan))) if seen_air.any() else np.nan,
        s3=float(np.nanmean(np.where(seen_air, s31, np.nan))) if seen_air.any() else np.nan,
    )
    penal = np.where(seen_air, np.minimum(np.nan_to_num(sz1, nan=CAP), CAP), CAP)
    out["objective"] = float(np.mean(penal)) + 1.0 * (1.0 - out["floor_cov"]) + 0.15 * (1.0 - out["wide_cov"]) \
        + 0.5 * max(0.0, 0.97 - out["air_cov"])
    out["maps"] = dict(air=(AIR, n1, sz1), floor=(FLOOR_ZONE, n0, sz0))
    return out


def layout_standard(name):
    if name == "ceiling_current":                # cameras_sim.yaml: (0, -+0.5, 4), 5 deg outward, image up = +y
        return [camera([0, -0.5, 4], 5, -90, 90), camera([0, 0.5, 4], 5, 90, 90)]
    if name == "wall_65":                        # the first design: top centre of the facing walls, 65 deg down
        return [camera([0, -2.5, 4], 65 * 0 + 25, 90, 0), camera([0, 2.5, 4], 25, -90, 0)]
    raise KeyError(name)


def from_params(p, sym):
    """p = [x, y, height, tilt, azimuth, roll] of camera 1; camera 2 is its image under the symmetry."""
    x, y, h, tilt, az, roll = p
    c1 = camera([x, y, h], tilt, az, roll)
    if sym == "point":                            # 180 deg turn about the vertical axis through the room centre
        c2 = camera([-x, -y, h], tilt, az + 180.0, roll + 180.0)
    elif sym == "mirror_y":                       # mirror in the plane y = 0
        c2 = camera([x, -y, h], tilt, -az, -roll)
    elif sym == "mirror_x":
        c2 = camera([-x, y, h], tilt, 180.0 - az, 180.0 - roll)
    else:
        raise ValueError(sym)
    return [c1, c2]


def describe(cams):
    out = []
    for i, cam in enumerate(cams, 1):
        f = cam["R"][:, 2]
        tilt = math.degrees(math.acos(np.clip(-f[2], -1, 1)))
        out.append("cam%d at (%+.2f, %+.2f, %.2f) m, %.1f deg from straight down toward heading %.0f deg, image 'up' toward %.0f deg" % (
            i, *cam["c"], tilt, math.degrees(math.atan2(f[1], f[0])), math.degrees(math.atan2(-cam["R"][1, 1], -cam["R"][0, 1]))))
    return out


def row(name, e):
    return "%-34s floor %3.0f%%  air %3.0f%% (stereo %3.0f%%)  wide %3.0f%%  sigma_z %5.1f mm (known bias %5.1f, p95 %5.1f)  sigma_xy %4.1f mm  3D %5.1f mm" % (
        name, 100 * e["floor_cov"], 100 * e["air_cov"], 100 * e["air_stereo"], 100 * e["wide_cov"], 1e3 * e["sz"],
        1e3 * e["sz_known"], 1e3 * e["sz_p95"], 1e3 * e["sxy"], 1e3 * e["s3"])


def search(sym, hmax, sigma_px, sigma_g, maxiter, seed, popsize=18):
    from scipy.optimize import differential_evolution
    bounds = [(-2.3, 2.3), (-2.3, 2.3), (2.8, hmax), (0.0, 50.0), (0.0, 360.0), (0.0, 360.0)]

    def f(p):
        return evaluate(from_params(p, sym), sigma_px, sigma_g)["objective"]
    res = differential_evolution(f, bounds, maxiter=maxiter, popsize=popsize, seed=seed, tol=1e-4, polish=False,
                                 mutation=(0.4, 1.0), recombination=0.8, workers=1, updating="immediate")
    return res.x, res.fun


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sym", default="all", choices=["all", "point", "mirror_y", "mirror_x"])
    ap.add_argument("--height", type=float, default=4.0, help="highest allowed camera height [m] (the ceiling)")
    ap.add_argument("--sigma-px", type=float, default=0.7, help="corner noise [px]")
    ap.add_argument("--sigma-g", type=float, default=0.3, help="prior sigma of the unknown corner bias [px]")
    ap.add_argument("--maxiter", type=int, default=40)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--search-only", action="store_true")
    ap.add_argument("--out", default=os.path.join(HERE, "results", "placement"))
    a = ap.parse_args()

    print("scenario: 5 cm marker, C920x 1920x1080 fx %.0f px, corner noise %.2f px, bias prior %.2f px, cameras <= %.1f m\n"
          % (F, a.sigma_px, a.sigma_g, a.height))
    rows = []
    if not a.search_only:
        for name in ("ceiling_current",):
            e = evaluate(layout_standard(name), a.sigma_px, a.sigma_g)
            rows.append((name, e))
            print(row(name, e))
            for d in describe(layout_standard(name)):
                print("    " + d)
    best = None
    for sym in (["point", "mirror_y", "mirror_x"] if a.sym == "all" else [a.sym]):
        x, fun = search(sym, a.height, a.sigma_px, a.sigma_g, a.maxiter, a.seed)
        cams = from_params(x, sym)
        e = evaluate(cams, a.sigma_px, a.sigma_g)
        print(row("search (%s symmetry)" % sym, e) + "   objective %.4f" % fun)
        for d in describe(cams):
            print("    " + d)
        rows.append(("search_" + sym, e))
        if best is None or fun < best[0]:
            best = (fun, sym, x, cams, e)
    fun, sym, x, cams, e = best
    print("\nbest: %s symmetry, parameters [x y height tilt azimuth roll] of cam1 = %s" % (sym, np.round(x, 3).tolist()))
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, "placement_search.txt"), "w") as f:
        f.write("sigma_px %.2f  sigma_g %.2f  max height %.1f\n" % (a.sigma_px, a.sigma_g, a.height))
        for name, ee in rows:
            f.write(row(name, ee) + "\n")
        f.write("best: %s %s\n" % (sym, np.round(x, 4).tolist()))
        for d in describe(cams):
            f.write(d + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())

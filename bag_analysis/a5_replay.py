"""Replay the recorded detections (csv/markers.csv, drone 1) through an EKF core offline and score it.
No ground truth exists, so the scores are: availability, ONE-STEP-AHEAD prediction error vs the raw PnP of the same frame (held-out),
rest jitter (first 6 min), circle radial residual (stats/circle_segments.csv), z-range sanity.
usage: python a5_replay.py [new|old] [key=value ...]   (real-run config: adaptive_q, r_px_x 1.5)"""
import sys, json, importlib.util, os, types
import numpy as np, pandas as pd
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, 'src/aruco_detection'))
from aruco_detection.geometry import CameraModel, load_cameras
import aruco_detection

def load_core(which):
    if which == 'new':
        import aruco_detection.ekf_core as m; return m
    p = os.environ.get('OLD_CORE')
    spec = importlib.util.spec_from_file_location('aruco_detection.ekf_core_old', p)
    m = importlib.util.module_from_spec(spec); m.__package__ = 'aruco_detection'; spec.loader.exec_module(m); return m

def camera():
    fit = os.path.join(HERE, 'csv/camera_fit.json')          # live camera recovered from the bag by fit_camera.py (the nominal yaml pose is not the one used live)
    if os.path.isfile(fit):
        j = json.load(open(fit)); K = np.array([[j['fx'], 0, j['cx']], [0, j['fx'], j['cy']], [0, 0, 1.0]])
        return CameraModel(K, np.array(j['R_wc']), np.array(j['c']))
    d = load_cameras(os.path.join(ROOT, 'src/aruco_detection/config/cameras_real.yaml'))['cameras'][0]
    return CameraModel(d['K'], d['R_wc'], d['c'])

def replay(which='new', t_lo=None, t_hi=None, **kw):
    core = load_core(which)
    cfgkw = dict(marker_size=0.06, adaptive_q=True, r_px_x=1.5); cfgkw.update(kw)   # the bag was recorded with a 60 mm marker (z = 3.017 - 82.85/side_px)
    cfg = core.EkfConfig(**cfgkw); f = core.Ekf(cfg, [camera()])
    mk = pd.read_csv(os.path.join(HERE, 'csv/markers.csv')); oi = pd.read_csv(os.path.join(HERE, 'csv/odom_in.csv')).dropna()
    T0 = oi.bag_t.min()
    frames = mk.groupby('stamp').first().reset_index()
    det = {r.stamp: np.array([[r.u0, r.v0], [r.u1, r.v1], [r.u2, r.v2], [r.u3, r.v3]]) for r in mk[mk.id == 1].itertuples()}
    cam = f.cams[0]
    rows = []
    for s in frames.stamp:
        ts = s - T0
        if t_lo is not None and (ts < t_lo or ts > t_hi): continue
        uv = det.get(s)
        pred = None
        if f.initialised() and uv is not None and s > f.t:
            L = s - f.t; pred = f.output(s)['p'] if True else None
        f.step(s, 0, uv)
        tr = f.tracking()
        o = f.output(f.t) if f.initialised() else None
        rows.append((ts, tr, *(o['p'] if tr else (np.nan,) * 3), *(o['v'] if tr else (np.nan,) * 3),
                     *(pred if pred is not None and tr else (np.nan,) * 3), *((core.pnp_world(cfg, cam, uv) or (np.full(4, np.nan),))[0][:3] if uv is not None else (np.nan,) * 3),
                     *((f.x[core.IYAW], f.x[core.IR], f.P[0, 0], f.P[1, 1], f.P[2, 2], f.P[core.IYAW, core.IYAW], f.P[3, 3], f.P[4, 4],
                        f.last_nis if f.last_nis is not None else np.nan, f.n_upd, f.n_rej, f.n_reinit, f.t) if f.initialised() else (np.nan,) * 13)))
    return pd.DataFrame(rows, columns='ts tr x y z vx vy vz px py pz rx ry rz yaw wz cxx cyy czz cyy_aw cvxx cvyy nis upd rej rein tf'.split()), f

def score(df):
    S = {}
    S['avail_pct'] = float(df.tr.mean() * 100)
    ok = df.px.notna() & df.rx.notna()
    e = df[ok][['px', 'py', 'pz']].values - df[ok][['rx', 'ry', 'rz']].values
    exy = np.hypot(e[:, 0], e[:, 1]); ez = np.abs(e[:, 2])
    mv = (df[ok].ts > 360).values
    S['pred_xy_mm_med_move'] = float(np.median(exy[mv]) * 1e3); S['pred_xy_mm_p90_move'] = float(np.percentile(exy[mv], 90) * 1e3)
    S['pred_xy_mm_p99_move'] = float(np.percentile(exy[mv], 99) * 1e3)
    S['pred_z_mm_med_move'] = float(np.median(ez[mv]) * 1e3); S['pred_z_mm_p90_move'] = float(np.percentile(ez[mv], 90) * 1e3)
    rest = df[(df.ts < 360) & df.tr & df.ts.gt(20)]
    S['rest_std_xyz_mm'] = [float(rest[c].std() * 1e3) for c in 'xyz']
    S['rest_vstd_mps'] = float(np.sqrt(rest.vx ** 2 + rest.vy ** 2).median())
    mvd = df[(df.ts > 360) & df.tr]
    S['z_below_floor_pct'] = float((mvd.z < -0.02).mean() * 100); S['z_above_2.2_pct'] = float((mvd.z > 2.2).mean() * 100)
    S['max_speed'] = float(np.sqrt(mvd.vx ** 2 + mvd.vy ** 2 + mvd.vz ** 2).max())
    d = df.ts.diff(); S['n_silent_gaps'] = int(((~df.tr) & df.tr.shift(1, fill_value=True)).sum())
    # z-step response: at each lift (raw z rising through 0.3 m after >1 s below 0.15) lag of the filtered z to reach 0.6 m, and the overshoot above raw
    lag, ov = [], []
    ts = df.ts.values; rz = pd.Series(df.rz.values).interpolate().bfill().values; fz = df.z.values
    base = np.median(rz[ts < 300]); i = 30
    while i < len(ts):
        if rz[i - 1] < base + 0.3 <= rz[i] and np.median(rz[i - 30:i]) < base + 0.1:
            j = np.where((ts > ts[i]) & (ts < ts[i] + 4))[0]
            r6 = j[rz[j] >= base + 0.6]; f6 = j[np.nan_to_num(fz[j], nan=-9) >= base + 0.6]
            if len(j) > 20 and len(r6) and len(f6):
                lag.append(ts[f6[0]] - ts[r6[0]]); ov.append(np.nanmax(fz[j]) - np.nanmax(rz[j]))
            i += 120
        i += 1
    S['z_lift_lag_s_med'] = float(np.median(lag)) if lag else None; S['z_lift_overshoot_mm_med'] = float(np.median(ov) * 1e3) if ov else None; S['n_lifts'] = len(lag)
    cs = pd.read_csv(os.path.join(HERE, 'stats/circle_segments.csv')); res = []
    for r in cs.itertuples():
        g = df[(df.ts > r.t0) & (df.ts < r.t1) & df.tr]
        if len(g) < 20: continue
        rad = np.hypot(g.x - r.cx, g.y - r.cy); res.append(rad.std() * 1e3)
    S['circle_radial_std_mm_mean'] = float(np.mean(res)) if res else None
    return S

if __name__ == '__main__':
    which = sys.argv[1] if len(sys.argv) > 1 else 'new'
    kw = {}
    for a in sys.argv[2:]:
        k, v = a.split('='); kw[k] = float(v) if v not in ('True', 'False') else v == 'True'
    df, f = replay(which, **kw)
    S = score(df); S['reinits'] = f.n_reinit; S['rejects'] = f.n_rej; S['updates'] = f.n_upd
    print(json.dumps(S, indent=1))

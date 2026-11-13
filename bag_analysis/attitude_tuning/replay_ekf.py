"""Full EKF replay over the bag (real-run config as a5_replay: 60 mm marker, adaptive_q, r_px_x 1.5). Per frame with a detection:
t, move level, accepted, held-out one-step yaw / position prediction, estimates."""
import os, sys, json, numpy as np, pandas as pd
BA = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, BA); sys.path.insert(0, BA + '/../src/magis_aruco')
from a5_replay import camera
import magis_aruco.ekf_core as core

def replay(**kw):
    cfgkw = dict(marker_size=0.06, adaptive_q=True, r_px_x=1.5); cfgkw.update(kw)
    cfg = core.EkfConfig(**cfgkw); f = core.Ekf(cfg, [camera()])
    mk = pd.read_csv(BA + '/csv/markers.csv'); T0 = pd.read_csv(BA + '/csv/odom_in.csv').bag_t.min()
    frames = np.sort(mk.stamp.unique())
    det = {r.stamp: np.array([[r.u0, r.v0], [r.u1, r.v1], [r.u2, r.v2], [r.u3, r.v3]]) for r in mk[mk.id == 1].itertuples()}
    out = []
    for s in frames:
        uv = det.get(s)
        pre = f.output(s) if (f.initialised() and uv is not None and s > f.t and f.tracking()) else None
        nu = f.n_upd
        f.step(s, 0, uv)
        if uv is None: continue
        o = f.output(f.t) if f.tracking() else None
        nan3 = [np.nan] * 3
        out.append([s - T0, f.move, f.n_upd > nu, *(pre['p'] if pre else nan3), pre['yaw'] if pre else np.nan,
                    *(pre and [pre['roll'], pre['pitch']] or [np.nan, np.nan]),
                    *(o['p'] if o else nan3), o['yaw'] if o else np.nan, *(o and [o['roll'], o['pitch']] or [np.nan, np.nan])])
    return pd.DataFrame(out, columns='t move acc px py pz pyaw proll ppitch x y z yaw roll pitch'.split())

if __name__ == '__main__':
    kw = {}
    for a in sys.argv[2:]:
        k, v = a.split('='); kw[k] = float(v) if v not in ('True', 'False') else v == 'True'
    replay(**kw).to_csv(sys.argv[1], index=False)

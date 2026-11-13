import sys, os; sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../src/magis_aruco"))
import json, numpy as np
from multiprocessing import Pool
import replay_ekf as R
from magis_aruco.ekf_core import wrap
D = np.load('frames.npz'); _, k = np.unique(D['t'], return_index=True); RAWYAW = dict(zip(np.round(D['t'][k], 6), D['z'][k][:, 3])); RAWP = dict(zip(np.round(D['t'][k], 6), D['z'][k][:, :3]))
def score(kw):
    df = R.replay(**kw)
    ry = np.array([RAWYAW.get(round(t, 6), np.nan) for t in df.t]); rp = np.array([RAWP.get(round(t, 6), [np.nan] * 3) for t in df.t])
    mv = (df.t > 360).values; rs = ((df.t > 20) & (df.t < 340)).values
    ey = np.degrees(wrap(ry - df.pyaw.values))[mv]; ey = ey[~np.isnan(ey)]
    exy = np.hypot(*(rp[:, :2] - df[['px', 'py']].values).T)[mv]; exy = exy[~np.isnan(exy)]
    return dict(kw=kw, yaw_pred_rms=float(np.sqrt(np.mean(np.minimum(ey ** 2, 400)))), yaw_pred_med=float(np.median(np.abs(ey))),
                yaw_rest_std=float(np.degrees(np.nanstd(df.yaw[rs]))), xy_pred_med_mm=float(np.median(exy) * 1e3), avail=float(df.yaw.notna().mean() * 100))
if __name__ == '__main__':
    grid = [dict(sigma_angacc=a, sigma_angacc_rest=r) for a in (1.0, 3.0, 10.0) for r in (0.1, 0.5, 2.0)]
    with Pool(9) as p: res = p.map(score, grid)
    res.sort(key=lambda r: r['yaw_pred_rms']); json.dump(res, open('yaw.json', 'w'), indent=1)
    for r in res: print(r)

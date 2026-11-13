"""Tune RpSmoother (rp_tau moving, rp_tau_rest still) on the bag: held-out error vs the next raw PnP tilt while moving + rest jitter."""
import os, sys, json, dataclasses, numpy as np, pandas as pd
from multiprocessing import Pool
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '../../src/magis_aruco'))
import magis_aruco.ekf_core as core
D = np.load('frames.npz'); T, RP = D['t'], D['rpy'][:, :2]
_, keep = np.unique(T, return_index=True); T, RP = T[keep], RP[keep]
E = pd.read_csv('ekf_base.csv').drop_duplicates('t').set_index('t').reindex(T, method='nearest', tolerance=1e-6)
MOVE, ACC = E.move.fillna(0).values, E.acc.fillna(False).values.astype(bool)

def score(kw):
    f = core.RpSmoother(dataclasses.replace(core.EkfConfig(adaptive_q=True), **kw))
    pred = np.full((len(T), 2), np.nan); est = np.full((len(T), 2), np.nan); last = None
    for i in range(len(T)):
        if last is not None and T[i] - last > 1.0: f.t = None
        if f.t is not None: pred[i] = f.output()[0]
        if not ACC[i]: continue
        f.set_motion(MOVE[i]); f.update(T[i], RP[i]); est[i] = f.rp; last = T[i]
    e = np.degrees(core.wrap(RP - pred)); mv = (T > 360) & ~np.isnan(e[:, 0]) & ACC; rs = (T > 20) & (T < 340)
    clip = np.sqrt(np.mean(np.minimum(e[mv] ** 2, 400), axis=0))
    return dict(kw=kw, pred_rms_clip=clip.round(2).tolist(), pred_med=np.median(np.abs(e[mv]), axis=0).round(2).tolist(),
                rest_std=np.degrees(np.nanstd(est[rs], axis=0)).round(2).tolist(), J=float(np.sum(clip ** 2)))

if __name__ == '__main__':
    grid = [dict(rp_tau=a, rp_tau_rest=b) for a in (0.0, 0.02, 0.035, 0.05, 0.075, 0.1, 0.15) for b in (0.3, 0.6, 1.0, 2.0, 4.0)]
    with Pool() as p: res = p.map(score, grid)
    res.sort(key=lambda r: r['J']); json.dump(res, open('smooth.json', 'w'), indent=1)
    for r in res[:10]: print(r['kw'], 'held-out clip', r['pred_rms_clip'], 'med', r['pred_med'], 'rest', r['rest_std'])
    print('--- fixed tau (no adaptation) for reference')
    for a in (0.05, 0.1, 0.3):
        r = score(dict(rp_tau=a, rp_tau_rest=a)); print(r['kw'], r['pred_rms_clip'], r['rest_std'])

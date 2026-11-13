import os
import sys, json, itertools, dataclasses, numpy as np
from multiprocessing import Pool
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '../../src/magis_aruco'))
import magis_aruco.ekf_core as core
D = np.load('frames.npz'); T, RP, C = D['t'], D['rpy'][:, :2], D['crp']
import pandas as pd
E = pd.read_csv('ekf_base.csv').drop_duplicates('t').set_index('t')
_, keep = np.unique(T, return_index=True); T, RP, C = T[keep], RP[keep], C[keep]
E = E.reindex(T, method='nearest', tolerance=1e-6); MOVE, ACC = E.move.fillna(0).values, E.acc.fillna(False).values.astype(bool)
BASE = core.EkfConfig(marker_size=0.06, adaptive_q=True)

def run(kw, t_lo=None, t_hi=None, keep=False):
    cfg = dataclasses.replace(BASE, **kw); f = core.RpFilter(cfg)
    pred = np.full((len(T), 2), np.nan); est = np.full((len(T), 2), np.nan); last = None
    for i in range(len(T)):
        t = T[i]
        if t_lo is not None and not (t_lo <= t <= t_hi): continue
        if last is not None and t - last > 1.0: f.t = None          # reacquire -> re-init (as Ekf.init_from)
        if f.t is not None: pred[i] = f.output(t)[0]
        if not ACC[i]: continue
        f.set_motion(MOVE[i]); f.update(t, RP[i], C[i]); est[i] = f.x[:2]; last = t
    return pred, est

def score(kw):
    pred, est = run(kw)
    e = np.degrees(core.wrap(RP - pred)); mv = (T > 360) & ~np.isnan(e[:, 0]) & ACC; rs = (T > 20) & (T < 340)
    em = e[mv]; a = np.sqrt(np.mean(em ** 2, axis=0))
    hub = np.mean(np.minimum(em ** 2, 20.0 ** 2), axis=0) ** 0.5           # clipped (IPPE flips / outliers don't dominate)
    return dict(kw=kw, pred_rms=a.tolist(), pred_rms_clip=hub.tolist(), pred_med=np.median(np.abs(em), axis=0).tolist(),
                rest_std=np.degrees(np.nanstd(est[rs], axis=0)).tolist(), J=float(np.sum(hub ** 2)))

if __name__ == '__main__':
    stage = sys.argv[1]
    if stage == '0':
        grid = [dict(rp_sigma=s, rp_sigma_rest=s, rp_rate_tau=0.0, rp_r_scale=0.45) for s in (1, 3)]
    elif stage == 'A':
        grid = [dict(rp_sigma=s, rp_sigma_rest=sr, rp_rate_tau=0.0, rp_r_scale=rs) for s in (1, 2, 3, 6, 10) for sr in (0.01, 0.03, 0.1, 0.3, 1) for rs in (0.3, 0.45, 0.7)]
        grid += [dict(rp_sigma=s, rp_sigma_rest=sr, rp_rate_tau=rt, rp_r_scale=rs) for s in (30, 100, 300) for sr in (0.3, 1, 3) for rt in (0.03, 0.07) for rs in (0.3, 0.45)]
    elif stage == 'A2':
        grid = [dict(rp_sigma=s, rp_sigma_rest=sr, rp_rate_tau=0.0, rp_r_scale=rs) for s in (0.5, 0.75, 1, 1.5) for sr in (0.001, 0.003, 0.01, 0.03) for rs in (0.5, 0.7, 1.0, 1.4)]
    elif stage == '1':
        grid = [dict(rp_sigma=s, rp_rate_tau=rt, rp_r_scale=rs) for s in (3, 10, 30, 100, 300) for rt in (0.05, 0.1, 0.2, 0.5, 2.0) for rs in (0.2, 0.3, 0.45)]
        grid += [dict(rp_sigma=s, rp_rate_tau=0.0, rp_r_scale=rs) for s in (0.3, 1, 3, 10) for rs in (0.2, 0.3, 0.45)]
    else:
        best = json.load(open('stageA2.json'))[0]['kw']
        grid = [dict(best, rp_r_floor_deg=fl, rp_level_tau=lv, rp_gate=g) for fl in (0, 0.5, 1.0, 2.0) for lv in (0, 1, 3, 10) for g in (0, 9.2, 13.8, 25)]
    with Pool() as p: res = p.map(score, grid)
    res.sort(key=lambda r: r['J']); json.dump(res, open('stage%s.json' % stage, 'w'), indent=1)
    for r in res[:8] + res[-2:]:
        print(r['kw'], 'pred_rms_clip', np.round(r['pred_rms_clip'], 2), 'rms', np.round(r['pred_rms'], 2), 'med', np.round(r['pred_med'], 2), 'rest_std', np.round(r['rest_std'], 2))

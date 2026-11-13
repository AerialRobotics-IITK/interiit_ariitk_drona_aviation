"""Grid search of the CV filter on a slice of the bag. usage: python tune.py out.json"""
import sys, json, itertools
from multiprocessing import Pool
import a5_replay as a
def job(kw):
    df, f = a.replay('new', t_lo=340, t_hi=900, **kw)
    S = a.score(df); S['rej'] = f.n_rej; S['reinit'] = f.n_reinit; S['kw'] = kw
    return S
if __name__ == '__main__':
    grid = [dict(sigma_acc=sa, r_px_x=r, coast_time=ct, reinit_after=ri, z_q_scale=zq)
            for sa in (2, 3, 5, 8) for r in (1.0, 1.5, 2.5) for ct in (0.2, 0.3) for ri in (15,) for zq in (0.3, 1.0)]
    with Pool() as p: res = p.map(job, grid)
    json.dump(res, open(sys.argv[1], 'w'))

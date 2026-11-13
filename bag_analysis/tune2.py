"""Grid search of the CV filter on a slice of the bag. usage: python tune.py out.json"""
import sys, json, itertools
from multiprocessing import Pool
import a5_replay as a
def job(kw):
    df, f = a.replay('new', t_lo=150, t_hi=900, **kw)
    S = a.score(df); S['rej'] = f.n_rej; S['reinit'] = f.n_reinit; S['kw'] = kw
    return S
if __name__ == '__main__':
    grid = [dict(sigma_acc=3.0, r_px_x=1.5, coast_time=0.2, reinit_after=8, sigma_acc_rest=sr, z_q_scale=zq, rest_damp_tau=dt)
            for sr in (0.1, 0.3, 0.6) for zq in (0.1, 0.3, 1.0) for dt in (0.0, 1.0)]
    with Pool() as p: res = p.map(job, grid)
    json.dump(res, open(sys.argv[1], 'w'))

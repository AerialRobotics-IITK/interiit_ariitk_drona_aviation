import sys, json
from multiprocessing import Pool
import a5_replay as a
def job(kw):
    df, f = a.replay('new', **kw); S = a.score(df); S['kw'] = kw; return S
if __name__ == '__main__':
    g = [dict(min_updates_to_track=m, max_track_sigma=s) for m in (1, 2, 3) for s in (0.10, 0.2)]
    with Pool() as p: r = p.map(job, g)
    for S in r: print(S['kw'], 'lag', round(S['z_lift_lag_s_med'], 3), 'ov', round(S['z_lift_overshoot_mm_med']), 'zp90', round(S['pred_z_mm_p90_move']), 'xy90', round(S['pred_xy_mm_p90_move'], 1), 'restz', round(S['rest_std_xyz_mm'][2], 2), 'av', round(S['avail_pct'], 1))

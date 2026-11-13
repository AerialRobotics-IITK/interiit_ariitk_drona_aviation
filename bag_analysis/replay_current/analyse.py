import sys, json, numpy as np, pandas as pd
def wrapd(a): return (np.asarray(a) + 180) % 360 - 180

def load(newcsv, rec_in=None, rec_f=None):
    n = pd.read_csv(newcsv); T0 = n.stamp.min(); n['t'] = n.stamp - T0
    for c in ('det', 'acc', 'tracking'): n[c] = n[c].astype(str).str.lower().eq('true')
    oi = of = None
    if rec_in:
        oi = pd.read_csv(rec_in); oi['tt'] = oi.t - T0
        of = pd.read_csv(rec_f); of['tt'] = of.t - T0
    return n, oi, of

def rpy_q(df):
    x, y, z, w = df.qx.values, df.qy.values, df.qz.values, df.qw.values
    return (np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))),
            np.degrees(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))),
            np.degrees(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))))

def still_windows(n, win=2.0, pos_std=0.004):
    """2 s windows where the raw marker barely moves (std of raw x, y < 4 mm)."""
    d = n[n.det].reset_index(drop=True); t = d.t.values; out = []; i = 0
    while i < len(d):
        j = np.searchsorted(t, t[i] + win)
        w = d.iloc[i:j]
        if len(w) > 0.8 * 30 * win and w.rx.std() < pos_std and w.ry.std() < pos_std:
            out.append((t[i], t[i] + win)); i = j
        else:
            i += 5
    return out

def jitter(n, wins, cols):
    res = {c: [] for c in cols}
    for a, b in wins:
        w = n[(n.t >= a) & (n.t < b)]
        for c in cols:
            v = w[c].dropna().values
            if len(v) > 20:
                if c.endswith(('roll', 'pitch', 'yaw')): v = wrapd(v - v.mean()) + v.mean()
                res[c].append(v.std())
    return {c: float(np.median(v)) if v else None for c, v in res.items()}

def gaps(t_ok, total):
    """runs of not-tracking: list of durations"""
    pass

def analyse(n, oi=None, of=None, label=''):
    S = {'label': label}
    S['duration_s'] = float(n.t.max()); S['frames'] = int(len(n)); S['fps'] = float(len(n) / n.t.max())
    S['det_pct'] = float(100 * n.det.mean()); S['acc_pct_of_det'] = float(100 * n.acc.sum() / n.det.sum()); S['tracking_pct'] = float(100 * n.tracking.mean())
    S['nan_new'] = int(n.loc[n.tracking, ['x', 'y', 'z', 'roll', 'pitch', 'yaw']].isna().any(axis=1).sum())
    # tracking gaps (new)
    tr = n.tracking.values; t = n.t.values; g = []; i = 0
    while i < len(tr):
        if not tr[i]:
            j = i
            while j < len(tr) and not tr[j]: j += 1
            g.append(t[min(j, len(t) - 1)] - t[i]); i = j
        else: i += 1
    g = np.array(g); S['gaps_n'] = int(len(g)); S['gaps_median_s'] = float(np.median(g)) if len(g) else 0; S['gaps_max_s'] = float(g.max()) if len(g) else 0
    S['gaps_over_1s'] = int((g > 1).sum())
    # still windows: jitter
    wins = still_windows(n); S['still_windows'] = len(wins); S['still_s'] = float(2.0 * len(wins))
    cols = ['rx', 'ry', 'rz', 'x', 'y', 'z', 'rroll', 'rpitch', 'ryaw', 'roll', 'pitch', 'yaw']
    J = jitter(n, wins, cols)
    S['jitter_raw'] = dict(x_mm=J['rx'] * 1e3, y_mm=J['ry'] * 1e3, z_mm=J['rz'] * 1e3, roll=J['rroll'], pitch=J['rpitch'], yaw=J['ryaw'])
    S['jitter_new'] = dict(x_mm=J['x'] * 1e3, y_mm=J['y'] * 1e3, z_mm=J['z'] * 1e3, roll=J['roll'], pitch=J['pitch'], yaw=J['yaw'])
    # held-out one-step error while moving (raw speed proxy: move level > 0.5)
    mv = n.det & n.px.notna() & n.rx.notna() & (n.move > 0.5)
    e = n[mv]
    exy = np.hypot(e.px - e.rx, e.py - e.ry) * 1e3; ez = np.abs(e.pz - e.rz) * 1e3
    era = {k: pd.Series(np.abs(wrapd(e['p' + k] - e['r' + k]))) for k in ('roll', 'pitch', 'yaw')}
    S['heldout_moving'] = dict(n=int(len(e)), xy_mm_med=float(exy.median()), xy_mm_p90=float(exy.quantile(0.9)), z_mm_med=float(ez.median()), z_mm_p90=float(ez.quantile(0.9)),
                               **{k + '_deg_med': float(v.median()) for k, v in era.items()}, **{k + '_deg_p90': float(v.quantile(0.9)) for k, v in era.items()})
    # baseline: previous raw frame as prediction
    d = n[n.det & n.rx.notna()]
    dd = d.diff(); okb = (dd.t < 0.05) & (d.move > 0.5)
    S['heldout_rawhold'] = dict(xy_mm_med=float((np.hypot(dd.rx, dd.ry)[okb] * 1e3).median()), z_mm_med=float((dd.rz.abs()[okb] * 1e3).median()),
                                **{k + '_deg_med': float(pd.Series(np.abs(wrapd(dd['r' + k])))[okb.values].median()) for k in ('roll', 'pitch', 'yaw')})
    # detection loss vs speed (new filter speed) and vs marker size
    n['spd'] = np.sqrt(n.vx ** 2 + n.vy ** 2 + n.vz ** 2)
    bins = [0, 0.05, 0.1, 0.2, 0.4, 0.8, 10]
    sp = n[n.tracking | n.det].copy(); sp['b'] = pd.cut(sp.spd.ffill(), bins)
    S['loss_vs_speed'] = [(str(k), float(100 * (1 - g.det.mean())), int(len(g))) for k, g in sp.groupby('b', observed=True)]
    # floor visits: still windows with z < 0.1 -> tilt / z / yaw per visit
    fl = []
    for a, b in wins:
        w = n[(n.t >= a) & (n.t < b) & n.det]
        if w.rz.median() < 0.12:
            fl.append(dict(t=a, x=w.rx.mean(), y=w.ry.mean(), z=w.rz.mean(), roll=w.rroll.mean(), pitch=w.rpitch.mean(), yaw=w.ryaw.mean(),
                           froll=w.roll.mean(), fpitch=w.pitch.mean()))
    S['floor_windows'] = len(fl)
    if fl:
        F = pd.DataFrame(fl); F['visit'] = (F.t.diff() > 10).cumsum()
        V = F.groupby('visit').agg(t=('t', 'first'), n=('t', 'size'), x=('x', 'mean'), y=('y', 'mean'), z=('z', 'mean'), roll=('roll', 'mean'), pitch=('pitch', 'mean'),
                                   froll=('froll', 'mean'), fpitch=('fpitch', 'mean'), yaw=('yaw', 'mean'))
        S['floor_visits'] = V.round(4).to_dict('records')
    # recorded vs new
    if of is not None:
        S['rec_odom_in_nan'] = int(oi[['x', 'qx']].isna().any(axis=1).sum()); S['rec_odom_in_n'] = int(len(oi))
        S['rec_filtered_nan'] = int(of[['qx', 'qy', 'qz', 'qw']].isna().any(axis=1).sum()); S['rec_filtered_n'] = int(len(of))
        nanrows = of[of.qx.isna()]
        S['rec_filtered_nan_span_s'] = [float(nanrows.tt.min()), float(nanrows.tt.max())] if len(nanrows) else None
        # coverage: fraction of 0.1 s bins with >= 1 recorded filtered msg vs new tracking
        bins_ = np.arange(0, n.t.max(), 0.1)
        has = np.zeros(len(bins_) - 1, bool); idx = np.digitize(of.tt.values, bins_) - 1; has[idx[(idx >= 0) & (idx < len(has))]] = True
        S['rec_filtered_coverage_pct'] = float(100 * has.mean())
        ok = of[of.qx.notna()].copy(); ok['froll'], ok['fpitch'], ok['fyaw'] = rpy_q(ok)
        nn = n[n.tracking][['t', 'x', 'y', 'z', 'roll', 'pitch', 'yaw']].rename(columns={'t': 'tn', 'x': 'x_new', 'y': 'y_new', 'z': 'z_new'})
        okr = ok[['tt', 'x', 'y', 'z', 'froll', 'fpitch', 'fyaw']].rename(columns={'x': 'x_rec', 'y': 'y_rec', 'z': 'z_rec'})
        m = pd.merge_asof(okr.sort_values('tt'), nn.sort_values('tn'), left_on='tt', right_on='tn', tolerance=0.04, direction='nearest').dropna(subset=['tn'])
        dp = np.sqrt((m.x_rec - m.x_new) ** 2 + (m.y_rec - m.y_new) ** 2) * 1e3
        S['rec_vs_new'] = dict(n=int(len(m)), xy_mm_med=float(dp.median()), z_mm_med=float((m.z_rec - m.z_new).abs().median() * 1e3),
                               roll_deg_med=float(np.median(np.abs(wrapd(m.froll - m.roll)))), pitch_deg_med=float(np.median(np.abs(wrapd(m.fpitch - m.pitch)))),
                               yaw_deg_med=float(np.median(np.abs(wrapd(m.fyaw - m.yaw)))))
        # recorded filter jitter in still windows
        rj = {'roll': [], 'pitch': [], 'yaw': [], 'x': [], 'y': [], 'z': []}
        for a, b in wins:
            w = ok[(ok.tt >= a) & (ok.tt < b)]
            if len(w) > 50:
                for k, c in (('roll', 'froll'), ('pitch', 'fpitch'), ('yaw', 'fyaw')): rj[k].append(np.std(wrapd(w[c] - w[c].mean())))
                for k in 'xyz': rj[k].append(w[k].std() * 1e3)
        S['jitter_rec'] = {k + ('_mm' if k in 'xyz' else ''): float(np.median(v)) if v else None for k, v in rj.items()}
    # perfect squares
    return S, wins

if __name__ == '__main__':
    n, oi, of = load('new_filtered.csv', 'odom_in.csv', 'odom_filtered.csv')
    S, wins = analyse(n, oi, of, 'new bag 2026-11-13 (17.6 min)')
    import pandas as pd
    mk = pd.read_csv('markers.csv'); mk = mk[mk.id == 1]
    uv = mk[['u0', 'v0', 'u1', 'v1', 'u2', 'v2', 'u3', 'v3']].values.reshape(-1, 4, 2)
    s = np.linalg.norm(uv - np.roll(uv, 1, 1), axis=2); S['perfect_square_frames'] = int(((s.max(1) - s.min(1)) < 0.02).sum())
    json.dump(S, open('stats_new.json', 'w'), indent=1, default=float)
    print(json.dumps(S, indent=1, default=float))

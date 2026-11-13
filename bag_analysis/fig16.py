"""Fig 16: old vs new filter on three lifts (needs OLD_CORE=path to the old ekf_core.py). Also writes stats/replay_{old_cj,new_cv}.json."""
import json, numpy as np, pandas as pd
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
import a5_replay as a
R = {}
for w in ['old', 'new']:
    df, f = a.replay(w); S = a.score(df); S.update(reinits=f.n_reinit, rejects=f.n_rej, updates=f.n_upd); R[w] = (df, S)
    json.dump(S, open('stats/replay_%s.json' % ('old_cj' if w == 'old' else 'new_cv'), 'w'), indent=1); print(w, json.dumps(S))
d0 = R['new'][0]; rz = pd.Series(d0.rz).interpolate().bfill().values; base = np.median(rz[d0.ts < 300]); lifts = []; i = 30
while i < len(d0):
    if rz[i - 1] < base + .3 <= rz[i] and np.median(rz[i - 30:i]) < base + .1: lifts.append(d0.ts.values[i]); i += 120
    i += 1
fig, ax = plt.subplots(1, 3, figsize=(16, 4.5))
for a_, e in zip(ax, [l for l in lifts if 570 < l < 640][:3] or lifts[:3]):
    for w, c, l in [('old', '#d9822b', 'old const-jerk'), ('new', '#1f6fb4', 'new const-velocity')]:
        d = R[w][0]; m = (d.ts > e - 2) & (d.ts < e + 6); a_.plot(d.ts[m] - e, d.z[m], lw=1.3, color=c, label=l)
    d = R['new'][0]; m = (d.ts > e - 2) & (d.ts < e + 6); a_.plot(d.ts[m] - e, d.rz[m], '.', ms=3, color='#c0504d', label='raw PnP')
    a_.set_title('z step at %.1f min' % (e / 60)); a_.set_xlabel('s'); a_.set_ylabel('z [m]')
ax[0].legend(); plt.savefig('figs/16_z_step_old_vs_new.png', dpi=130)

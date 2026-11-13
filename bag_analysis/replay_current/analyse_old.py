import json, numpy as np, pandas as pd, analyse as A
n, _, _ = A.load('old_new_filtered.csv')
S, wins = A.analyse(n, label='older bag 2026-11-12 (35.4 min, hand-moved marker)')
mk = pd.read_csv('../csv/markers.csv'); mk = mk[mk.id == 1]
uv = mk[['u0', 'v0', 'u1', 'v1', 'u2', 'v2', 'u3', 'v3']].values.reshape(-1, 4, 2)
s = np.linalg.norm(uv - np.roll(uv, 1, 1), axis=2); S['perfect_square_frames'] = int(((s.max(1) - s.min(1)) < 0.02).sum())
S['raw_nan_frames'] = int(n.loc[n.det, 'rx'].isna().sum())
json.dump(S, open('stats_old.json', 'w'), indent=1, default=float)
for k in ('duration_s', 'frames', 'det_pct', 'tracking_pct', 'nan_new', 'gaps_n', 'gaps_over_1s', 'gaps_max_s', 'still_s', 'jitter_raw', 'jitter_new', 'heldout_moving', 'loss_vs_speed', 'perfect_square_frames', 'raw_nan_frames', 'floor_windows'):
    print(k, S.get(k))

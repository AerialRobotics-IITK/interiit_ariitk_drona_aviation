"""Replay the bag through the new constant-velocity EKF and write csv/odom_filtered_cv.csv + csv/ekf_diag_cv.csv in the format of the recorded
csv/odom_filtered.csv / ekf_diag.csv (one row per camera frame, ~28 Hz instead of the live 100 Hz), so a1..a4 can run with FILT_SUFFIX=_cv."""
import numpy as np, pandas as pd
import a5_replay as a
df, f = a.replay('new')
oi = pd.read_csv('csv/odom_in.csv').dropna(); T0 = oi.bag_t.min()
off = (oi.bag_t - oi.t).median()                       # bag_t = stamp + capture->bag latency
d = df[df.tr].copy(); t = d.ts + T0
h = d.yaw / 2
out = pd.DataFrame(dict(t=t, x=d.x, y=d.y, z=d.z, qx=0.0, qy=0.0, qz=np.sin(h), qw=np.cos(h), vx=d.vx, vy=d.vy, vz=d.vz, wx=0.0, wy=0.0, wz=d.wz,
                        cxx=d.cxx, cyy=d.cyy, czz=d.czz, cyawyaw=d.cyy_aw, cvxx=d.cvxx, cvyy=d.cvyy, bag_t=t + off))
out.to_csv('csv/odom_filtered_cv.csv', index=False)
g = df[df.tf.notna()]
dg = pd.DataFrame(dict(bag_t=g.tf + off + 0.0, stamp=g.tf, level=0, msg=np.where(g.tr, 'tracking', 'lost'), tracking=g.tr, updates=g.upd, rejected=g.rej,
                       reinits=g.rein, late_dropped=0, published=0, pos_sigma_m=np.sqrt(np.maximum(g.cxx, 0)), nis_last=g.nis, cam1_correction_deg=0.0))
dg = dg.iloc[::28]; dg.to_csv('csv/ekf_diag_cv.csv', index=False)
print(len(out), len(dg))

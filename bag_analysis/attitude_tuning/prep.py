import os
import sys, numpy as np, pandas as pd
BA=os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, BA); sys.path.insert(0, BA+'/../src/magis_aruco')
from a5_replay import camera
import magis_aruco.ekf_core as core
cam = camera(); cfg = core.EkfConfig(marker_size=0.06)
mk = pd.read_csv(BA+'/csv/markers.csv'); T0 = pd.read_csv(BA+'/csv/odom_in.csv').bag_t.min()
mk = mk[mk.id == 1].sort_values('stamp')
T=[];Z=[];RP=[];C=[]
for r in mk.itertuples():
    uv = np.array([[r.u0,r.v0],[r.u1,r.v1],[r.u2,r.v2],[r.u3,r.v3]])
    res = core.pnp_world(cfg, cam, uv, full=True)
    if res is None: continue
    T.append(r.stamp-T0); Z.append(res[0]); RP.append(res[2]); C.append(res[3])
np.savez('frames.npz', t=np.array(T), z=np.array(Z), rpy=np.array(RP), crp=np.array(C))
C=np.array(C); RP=np.array(RP); T=np.array(T)
rest=(T>20)&(T<340)
print('predicted sigma (r_px 0.8) roll/pitch at rest deg', np.degrees(np.sqrt(np.median(C[rest][:,0,0]))), np.degrees(np.sqrt(np.median(C[rest][:,1,1]))))
d=np.diff(RP[rest][:,:2],axis=0); print('frame-to-frame diff std/sqrt2 (white part) deg', np.degrees(d.std(0)/np.sqrt(2)))

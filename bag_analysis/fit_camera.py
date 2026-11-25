"""Recover the LIVE camera of the bag (the calibrated pose/intrinsics are not in it) by fitting K, R_wc, c so that the live raw poses (csv/odom_in.csv,
60 mm marker) project onto the detected corners (csv/markers.csv). Writes csv/camera_fit.json; a5_replay.py uses it so replayed filters are in the live frame."""
import json, numpy as np, pandas as pd
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot
import a5_replay as a
from aruco_detection.geometry import marker_corners_body, attitude_from_acc
cam0 = a.camera()
oi = pd.read_csv('csv/odom_in.csv').dropna().sort_values('t'); mk = pd.read_csv('csv/markers.csv'); mk = mk[mk.id == 1]
m = pd.merge_asof(mk.sort_values('stamp'), oi, left_on='stamp', right_on='t', tolerance=0.002, direction='nearest', suffixes=('', '_o')).dropna(subset=['x'])
m = m.iloc[::max(1, len(m) // 6000)]
cb = marker_corners_body(0.06, 0.032)
P = []; U = []
for r in m.itertuples():
    yaw = 2 * np.arctan2(r.qz, r.qw)
    P.append(np.array([r.x, r.y, r.z]) + cb @ attitude_from_acc([0, 0, 0], yaw).T)
    U.append(np.array([[r.u0, r.v0], [r.u1, r.v1], [r.u2, r.v2], [r.u3, r.v3]]))
P = np.array(P); U = np.array(U)
def proj(q):
    R = Rot.from_rotvec(q[:3]).as_matrix() @ cam0.R_wc; c = cam0.c + q[3:6]; f, cx, cy = q[6], q[7], q[8]
    pc = (P - c) @ R
    return np.stack([pc[..., 0] / pc[..., 2] * f + cx, pc[..., 1] / pc[..., 2] * f + cy], -1)
q0 = np.r_[0, 0, np.pi, 0, 0, 0.0, cam0.K[0, 0], cam0.K[0, 2], cam0.K[1, 2]]
res = least_squares(lambda q: (proj(q) - U).ravel(), q0, loss='soft_l1', f_scale=2.0)
q = res.x; r = (proj(q) - U).reshape(-1, 2); print('rms px', np.sqrt((r ** 2).mean()), 'median |r|', np.median(np.linalg.norm(r, axis=1)), 'params', q)
R = Rot.from_rotvec(q[:3]).as_matrix() @ cam0.R_wc
json.dump(dict(R_wc=R.tolist(), c=(cam0.c + q[3:6]).tolist(), fx=q[6], cx=q[7], cy=q[8]), open('csv/camera_fit.json', 'w'), indent=1)

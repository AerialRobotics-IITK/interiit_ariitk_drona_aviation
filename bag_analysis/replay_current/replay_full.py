"""Replay /cam1/markers through the CURRENT magis_aruco EKF (real-run config of the live run: calibrated camera pose, camera_info K,
60 mm marker, adaptive_q, r_px_x 1.5, the live world / attitude offsets). One row per camera frame. Run in the Foxy image (OpenCV 4.2)."""
import sys, csv, math, numpy as np
sys.path.insert(0, sys.argv[1])
import magis_aruco.ekf_core as core
from magis_aruco.geometry import load_cameras, CameraModel, rpy_from_R, wrap
c = load_cameras('calibration/output/cameras_calibrated.yaml')['cameras'][0]
cam = CameraModel(np.array([[1360.887, 0, 960.0], [0, 1360.887, 540.0], [0, 0, 1.0]]), c['R_wc'], c['c'])
cfg = core.EkfConfig(marker_size=0.06, adaptive_q=True, r_px_x=1.5)
OFF = np.array([0.108, -0.019, -0.029]); AOFF = np.radians([1.735, 0.412, -0.252])
f = core.Ekf(cfg, [cam])
frames = {}
for r in csv.DictReader(open(sys.argv[2])):
    s = float(r['stamp']); frames.setdefault(s, None)
    if r['id'] == '1': frames[s] = np.array([[float(r['u%d' % i]), float(r['v%d' % i])] for i in range(4)])
nan = [float('nan')]
w = csv.writer(open(sys.argv[3], 'w', newline=''))
w.writerow('stamp det acc tracking move nis x y z vx vy vz roll pitch yaw sig_xy sig_z '
           'px py pz proll ppitch pyaw rx ry rz rroll rpitch ryaw side_px'.split())
for s in sorted(frames):
    uv = frames[s]
    raw = core.pnp_world(cfg, cam, uv, full=True) if uv is not None else None
    pre = f.output(s) if (f.initialised() and f.tracking() and s > f.t) else None
    nu = f.n_upd
    f.step(s, 0, uv)
    tr = f.tracking()
    o = f.output(f.t) if tr else None
    def att(oo): return list(np.degrees(wrap(np.array([oo['roll'], oo['pitch'], oo['yaw']]) - AOFF)))
    row = [s, uv is not None, f.n_upd > nu, tr, f.move, f.last_nis if f.last_nis is not None else nan[0]]
    row += (list(o['p'] - OFF) + list(o['v']) + att(o) + [math.sqrt(max(o['cov_p'][0, 0], o['cov_p'][1, 1])), math.sqrt(o['cov_p'][2, 2])]) if o else nan * 11
    row += (list(pre['p'] - OFF) + att(pre)) if pre else nan * 6
    if raw is not None:
        row += list(raw[0][:3] - OFF) + list(np.degrees(wrap(np.array(raw[2]) - AOFF)))
    else:
        row += nan * 6
    row += [float(np.mean(np.linalg.norm(uv - np.roll(uv, 1, 0), axis=1)))] if uv is not None else nan
    w.writerow(row)

"""One camera: the camera-rotation states are confounded with the marker position, so they must stay frozen (they used to creep on a still marker)."""
import numpy as np

from magis_aruco.ekf_core import Ekf, EkfConfig, iext
from test_adaptive_q import CAM, still, attitude_from_acc, marker_corners_body


def test_extrinsic_states_stay_zero_with_one_camera():
    cfg = EkfConfig(marker_size=0.06, r_px_x=1.5, adaptive_q=True)
    f = Ekf(cfg, [CAM])
    cb = marker_corners_body(cfg.marker_size, cfg.marker_dz)
    rng = np.random.RandomState(0)
    for i in range(600):
        p, yaw = still(i / 30)
        uv, _ = CAM.project(p + cb @ attitude_from_acc(np.array([0, 0, 9.81]), yaw).T)
        f.step(i / 30, 0, uv + rng.normal(0, 0.5, uv.shape))
    assert np.abs(f.x[iext(0)]).max() == 0.0

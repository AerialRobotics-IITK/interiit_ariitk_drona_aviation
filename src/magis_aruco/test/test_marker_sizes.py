import dataclasses

import numpy as np

from magis_aruco.ekf_core import EkfConfig, Ekf
from magis_aruco.geometry import CameraModel, look_rotation


def test_per_drone_marker_size_changes_the_body_corners():
    K = np.array([[1360.0, 0, 960], [0, 1360.0, 540], [0, 0, 1]])
    cam = CameraModel(K, look_rotation([0.0, 0.01, -1.0], (0, 1.0, 0)), np.array([0.0, 0.0, 3.0]))
    cfg = EkfConfig()
    big = Ekf(dataclasses.replace(cfg, marker_size=0.06), [cam])
    small = Ekf(dataclasses.replace(cfg, marker_size=0.04), [cam])
    assert np.isclose(np.ptp(big.cb[:, 0]) / np.ptp(small.cb[:, 0]), 1.5)

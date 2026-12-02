import os

import numpy as np

from aruco_detection.geometry import CameraModel, load_cameras, marker_corners_body, rot_zyx
from aruco_detection.pnp import raw_pose

CAMS = os.path.join(os.path.dirname(__file__), "..", "..", "..", "config", "localization", "aruco_detection", "cameras_sim.yaml")


def _camera():
    cam = load_cameras(CAMS)["cameras"][0]
    return CameraModel(cam["K"], cam["R_wc"], cam["c"]), cam


def test_raw_pose_recovers_the_base_link_of_a_drone_seen_from_the_roof():
    model, cam = _camera()
    for p, rpy in (([0.0, 0.0, 1.0], (0, 0, 0)), ([0.3, -0.2, 1.2], (0.05, -0.04, 0.8)), ([-0.4, 0.3, 0.9], (0.0, 0.1, -2.5))):
        R = rot_zyx(*rpy)
        uv, _ = model.project(np.asarray(p) + marker_corners_body(0.05) @ R.T)
        R_wb, p_wb, err = raw_pose(uv, cam["K"], 0.05, cam["R_wc"], cam["c"])
        assert np.allclose(p_wb, p, atol=2e-3), (p_wb, p)
        assert np.allclose(R_wb, R, atol=2e-2)
        assert err < 0.1


def test_a_noisy_detection_gives_a_millimetre_scale_error():
    model, cam = _camera()
    rng = np.random.RandomState(1)
    R = rot_zyx(0.0, 0.0, 0.5)
    p = np.array([0.1, 0.2, 1.0])
    uv, _ = model.project(p + marker_corners_body(0.05) @ R.T)
    errs = [np.linalg.norm(raw_pose(uv + rng.normal(0, 0.3, uv.shape), cam["K"], 0.05, cam["R_wc"], cam["c"])[1] - p)
            for _ in range(50)]
    assert np.mean(errs) < 0.02


def test_unusable_corners_give_none():
    _, cam = _camera()
    assert raw_pose(np.full((4, 2), np.nan), cam["K"], 0.05, cam["R_wc"], cam["c"]) is None


def test_camera_frame_pose_matches_the_world_pose_and_inverts():
    from aruco_detection.pnp import base_link_in_camera, base_link_pose, choose, marker_in_camera, pnp_solutions
    model, cam = _camera()
    R = rot_zyx(0.04, -0.03, 0.9)
    p = np.array([0.2, -0.1, 1.1])
    uv, _ = model.project(p + marker_corners_body(0.05) @ R.T)
    R_cm, t_cm, _ = choose(pnp_solutions(uv, cam["K"], 0.05))
    R_cb, p_cb = base_link_in_camera(R_cm, t_cm)
    # camera frame -> world with the camera pose gives the world pose of the base link
    R_wb, p_wb = base_link_pose(R_cm, t_cm, cam["R_wc"], cam["c"])
    assert np.allclose(cam["R_wc"] @ R_cb, R_wb) and np.allclose(cam["R_wc"] @ p_cb + cam["c"], p_wb)
    # and the inverse recovers the marker pose in the camera
    R2, t2 = marker_in_camera(R_cb, p_cb)
    assert np.allclose(R2, R_cm) and np.allclose(t2, t_cm)

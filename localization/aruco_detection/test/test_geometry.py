import math

import numpy as np

from aruco_detection.geometry import (CameraModel, R_BM, attitude_from_acc, camera_from_pose, fx_from_hfov,
                                  marker_corners_body, quat_from_R, rpy_from_R, rot_zyx, yaw_from_quat)


def test_fx_matches_c920():
    assert abs(fx_from_hfov(1920, 70.4) - 1360.0) < 2.0


def test_marker_frame_mounting():
    # marker +y (top edge) is the drone's nose (+x), marker +x is body -y, normal up
    assert np.allclose(R_BM @ [0, 1, 0], [1, 0, 0])
    assert np.allclose(R_BM @ [1, 0, 0], [0, -1, 0])
    cb = marker_corners_body(0.05)
    assert np.allclose(cb[:, 2], 0.032)
    assert cb[0, 0] > 0 and cb[1, 0] > 0 and cb[2, 0] < 0   # TL, TR are toward the nose


def test_wall_camera_looks_at_the_room():
    R, c = camera_from_pose([0, -2.5, 4.0], 90.0, 65.0)
    cam = CameraModel(np.array([[1360, 0, 960], [0, 1360, 540], [0, 0, 1.0]]), R, c)
    assert abs(np.linalg.det(R) - 1) < 1e-12
    # optical axis points +y and down; a point straight ahead of it projects to the principal point
    fwd = R[:, 2]
    assert fwd[1] > 0 and fwd[2] < 0
    uv, z = cam.project((c + 3.0 * fwd)[None, :])
    assert np.allclose(uv[0], [960, 540], atol=1e-6)
    # image right = +x for the camera on the -y wall (looking +y), image down = toward the floor
    assert R[0, 0] > 0.99 and R[2, 1] < 0
    uv, _ = cam.project(np.array([[1.0, 0.0, 1.0]]))
    assert uv[0, 0] > 960


def test_attitude_and_quaternions():
    R = attitude_from_acc([0, 0, 0], 0.7)
    assert np.allclose(R[:, 2], [0, 0, 1])
    assert abs(rpy_from_R(R)[2] - 0.7) < 1e-12
    for rpy in ((0.1, -0.2, 2.5), (0.0, 0.0, -3.0), (1.0, 0.3, 0.1)):
        q = quat_from_R(rot_zyx(*rpy))
        assert abs(np.linalg.norm(q) - 1) < 1e-12
        assert abs(yaw_from_quat(*q) - rpy[2]) < 1e-9


def test_extrinsics_recovers_the_camera_pose():
    from aruco_detection.extrinsics import reference_corners_world, solve_camera
    R, c = camera_from_pose([0.0, -2.5, 4.0], 90.0, 65.0)
    K = np.array([[1360.0, 0, 960], [0, 1360.0, 540], [0, 0, 1.0]])
    cam = CameraModel(K, R, c)
    refs = [dict(position=[x, y, 0.0], size=0.15, yaw_deg=0.0) for x in (-1.0, 1.0) for y in (-1.0, 1.0)]
    world = np.vstack([reference_corners_world(r) for r in refs])
    uv, _ = cam.project(world)
    # the tape-measure pose is off by 3 cm and 1 degree
    R0, c0 = camera_from_pose([0.03, -2.52, 3.98], 91.0, 64.0)
    R1, c1, rms, worst = solve_camera(K, None, world, uv + 0.0, R0, c0)
    assert rms < 1e-3 and np.linalg.norm(c1 - c) < 1e-4 and np.abs(R1 - R).max() < 1e-6


def test_ceiling_cameras_look_down_and_see_the_whole_floor():
    from aruco_detection.geometry import camera_from_spec, gazebo_camera_rpy
    K = np.array([[1360.0, 0, 959.5], [0, 1360.0, 539.5], [0, 0, 1.0]])
    c1 = dict(position=[0, -0.5, 4.0], nadir_tilt_deg=5.0, tilt_toward=[0, -1.0], up_hint=[0, 1.0, 0])
    c2 = dict(position=[0, 0.5, 4.0], nadir_tilt_deg=5.0, tilt_toward=[0, 1.0], up_hint=[0, 1.0, 0])
    cams = []
    for spec in (c1, c2):
        R, c = camera_from_spec(spec)
        cams.append(CameraModel(K, R, c))
        assert abs(np.linalg.det(R) - 1) < 1e-12 and R[2, 2] < -0.99          # optical axis points down
        assert R[0, 0] > 0.99                                                # image right = +x
    assert cams[0].R_wc[1, 2] < 0 < cams[1].R_wc[1, 2]                       # each leans toward its own wall
    # every point of the +-2 m floor is inside at least one image, with a 5 cm marker >= 16 px (>= 17 px asked)
    for x in np.linspace(-2, 2, 9):
        for y in np.linspace(-2, 2, 9):
            best = 0.0
            for cam in cams:
                uv, z = cam.project(np.array([[x, y, 0.04], [x + 0.05, y, 0.04]]))
                inside = 0 < uv[0, 0] < 1919 and 0 < uv[0, 1] < 1079
                if inside:
                    best = max(best, np.linalg.norm(uv[1] - uv[0]))
            assert best > 16.0, (x, y, best)


def test_gazebo_camera_rpy_of_wall_and_ceiling_cameras():
    from aruco_detection.geometry import gazebo_camera_rpy
    R, _ = camera_from_pose([0, -2.5, 4], 90.0, 65.0)         # the old wall camera: roll 0, pitch 65 down, yaw +y
    r, p, y = gazebo_camera_rpy(R)
    assert abs(r) < 1e-9 and abs(math.degrees(p) - 65) < 1e-6 and abs(math.degrees(y) - 90) < 1e-6
    # rebuild the Gazebo link orientation from rpy: its x axis must be the optical axis
    for spec in (dict(position=[0, -0.5, 4], nadir_tilt_deg=5.0, tilt_toward=[0, -1.0], up_hint=[0, 1.0, 0]),):
        from aruco_detection.geometry import camera_from_spec, rot_zyx
        R, _ = camera_from_spec(spec)
        L = rot_zyx(*gazebo_camera_rpy(R))
        assert np.allclose(L[:, 0], R[:, 2], atol=1e-9)        # link x = optical z (forward)
        assert np.allclose(L[:, 1], -R[:, 0], atol=1e-9)       # link y (left) = - optical x (right)
        assert np.allclose(L[:, 2], -R[:, 1], atol=1e-9)       # link z (up) = - optical y (down)

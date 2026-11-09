import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from magis_apriltag import core  # noqa: E402


def _cam_down(h=3.0, xy=(0.0, 0.0)):
    """Optical frame of a camera at height h looking straight down (camera_link rpy 0, pi/2, 0)."""
    T_world_link = core.make_T(core.rpy_to_R(0.0, math.pi / 2, 0.0), [xy[0], xy[1], h])
    T_link_opt = core.make_T(core.rpy_to_R(-math.pi / 2, 0.0, -math.pi / 2), [0, 0, 0])
    return T_world_link @ T_link_opt


def _detect(T_world_cam, drone_pos, yaw, tag_offset):
    """What the detector would report for a drone at (pos, yaw) level, tag flat on top."""
    R_world_body = core.yaw_R(yaw)
    R_body_tag = core.R_TAG_BODY.T
    T_world_tag = core.make_T(R_world_body @ R_body_tag, np.asarray(drone_pos) + R_world_body @ np.asarray(tag_offset))
    return core.inv_T(T_world_cam) @ T_world_tag


def test_quat_rpy_roundtrip():
    for rpy in [(0.1, -0.4, 2.0), (-1.2, 0.3, -2.9), (0.0, 0.0, 0.0), (3.0, 0.2, 0.1)]:
        R = core.rpy_to_R(*rpy)
        assert np.allclose(core.quat_to_R(core.R_to_quat(R)), R, atol=1e-9)
        assert np.allclose(core.rpy_to_R(*core.R_to_rpy(R)), R, atol=1e-9)


def test_optical_frame_looks_down():
    R = _cam_down()[:3, :3]
    assert np.allclose(R[:, 2], [0, 0, -1])      # optical z (forward) = world down
    assert np.allclose(R[:, 0], [0, -1, 0])      # image right = world -y
    assert np.allclose(R[:, 1], [-1, 0, 0])      # image down  = world -x  (image up = world +x)


def test_body_pose_recovers_drone():
    T_wc = _cam_down(3.0, (0.2, -0.1))
    off = (0.0, 0.0, 0.032)
    for pos, yaw in [((0.0, 0.0, 1.0), 0.0), ((0.7, -0.4, 1.2), 1.0), ((-1.0, 0.5, 0.3), -2.5), ((0.1, 0.1, 0.0), 3.0)]:
        T_ct = _detect(T_wc, pos, yaw, off)
        p, q, y = core.body_pose(T_wc, T_ct, off)
        assert np.allclose(p, pos, atol=1e-9), (p, pos)
        assert abs(math.atan2(math.sin(y - yaw), math.cos(y - yaw))) < 1e-9
        assert np.allclose(core.quat_to_R(q), core.yaw_R(yaw), atol=1e-9)


def test_level_only_ignores_tilt_noise():
    T_wc = _cam_down()
    off = (0.0, 0.0, 0.032)
    T_ct = _detect(T_wc, (0.5, 0.2, 1.0), 0.7, off)
    T_ct = T_ct @ core.make_T(core.rpy_to_R(0.15, -0.1, 0.0), np.zeros(3))      # tilt error in the pose
    p, q, y = core.body_pose(T_wc, T_ct, off, level_only=True)
    assert np.allclose(core.quat_to_R(q), core.yaw_R(y), atol=1e-9)             # level
    assert abs(y - 0.7) < 0.2


def test_isaac_tag_frame_turned_by_pi_is_corrected():
    """Measured with Isaac ROS AprilTag 3.2: its tag frame is ours turned 180 deg about the tag's z axis (R = diag(-1, -1, 1) for a
    drone with its nose up). Without the correction every yaw is off by 180 deg; with tag_rotz = pi the drone is recovered exactly."""
    T_wc = _cam_down(4.0)
    off = (0.0, 0.0, 0.032)
    for pos, yaw in [((0.4, -0.3, 1.0), 0.0), ((-0.5, 0.2, 0.01), 0.7), ((0.0, 0.0, 0.5), -2.0)]:
        T_mine = _detect(T_wc, pos, yaw, off)
        T_isaac = T_mine @ core.make_T(core.yaw_R(math.pi), np.zeros(3))
        _, _, wrong = core.body_pose(T_wc, T_isaac, off)
        assert abs(abs(math.atan2(math.sin(wrong - yaw), math.cos(wrong - yaw))) - math.pi) < 1e-9     # uncorrected: off by exactly 180 deg
        p, q, y = core.body_pose(T_wc, T_isaac, off, tag_rotz=math.pi)
        assert np.allclose(p, pos, atol=1e-9)
        assert abs(math.atan2(math.sin(y - yaw), math.cos(y - yaw))) < 1e-9


def test_flat_check_and_flip():
    T_wc = _cam_down()
    T_ct = _detect(T_wc, (0, 0, 1.0), 0.3, (0, 0, 0.032))
    assert core.tag_flat_check(T_wc @ T_ct) > 0.99
    # a detector with z OUT of the tag reports the frame rotated 180 deg about x
    T_flipped = T_ct @ core.make_T(np.diag([1.0, -1.0, -1.0]), np.zeros(3))
    p, q, y = core.body_pose(T_wc, T_flipped, (0, 0, 0.032), flip_tag_z=True)
    assert np.allclose(p, (0, 0, 1.0), atol=1e-9) and abs(y - 0.3) < 1e-9


def test_jump_gate():
    g = core.JumpGate(max_jump=0.5, recover=3)
    assert g.accept([0, 0, 1])
    assert g.accept([0.1, 0, 1])
    assert not g.accept([2, 0, 1]) and not g.accept([2, 0, 1])
    assert g.accept([2, 0, 1])                      # third in a row: the drone really is there
    assert g.accept([2.1, 0, 1])

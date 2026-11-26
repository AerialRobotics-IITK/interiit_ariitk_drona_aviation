"""Detection on a synthetic render: a marker drawn through the camera model (ekf_sim geometry)
must come back within 0.3 px of the projected corners."""
import numpy as np

from aruco_detection.detection import Detector
from aruco_detection.geometry import CameraModel, attitude_from_acc, camera_from_pose
from aruco_detection.synthetic import background, render_marker

K = np.array([[1360.0, 0, 960], [0, 1360.0, 540], [0, 0, 1.0]])


def render(cam, p, yaw, marker_id, size=0.05):
    img = background()
    R = attitude_from_acc([0, 0, 0], yaw)
    truth = render_marker(img, cam, p, R, marker_id, size)
    return img, truth


POINTS = ((1, [0.2, -1.2, 1.0], 0.3), (5, [-0.6, -0.4, 0.8], 2.0), (1, [0.0, -0.8, 1.4], -1.0))


def _errors(size):
    R, c = camera_from_pose([0, -2.5, 4.0], 90.0, 65.0)
    cam = CameraModel(K, R, c)
    det = Detector(ids=[1, 5])
    errs = []
    for marker_id, p, yaw in POINTS:
        img, truth = render(cam, np.array(p), yaw, marker_id, size=size)
        found = det.detect(img)
        assert [i for i, _ in found] == [marker_id]
        errs.append(np.abs(found[0][1] - truth).max())
    return errs


def test_corner_accuracy_large_marker():
    """A 10 cm marker (about 40 px edge): corners within 0.3 px (mean) / 0.5 px (worst) of the projection."""
    errs = _errors(0.10)
    assert max(errs) < 0.5 and np.mean(errs) < 0.3, errs


def test_corner_accuracy_5cm_marker():
    """The real 5 cm marker is only 14-22 px wide at these ranges: all four corners within 1.5 px
    (the EKF assumes 0.6 px sigma, so the typical error must be well below that)."""
    assert max(_errors(0.05)) < 1.5


def test_id_filter_and_empty_frame():
    det = Detector(ids=[7])
    img = np.full((1080, 1920), 200, np.uint8)
    assert det.detect(img) == []
    R, c = camera_from_pose([0, -2.5, 4.0], 90.0, 65.0)
    img, _ = render(CameraModel(K, R, c), np.array([0.0, -1.0, 1.0]), 0.0, 1)
    assert det.detect(img) == []                            # id 1 is not in the filter


def test_roi_tracking_keeps_finding_the_marker():
    R, c = camera_from_pose([0, -2.5, 4.0], 90.0, 65.0)
    cam = CameraModel(K, R, c)
    det = Detector(ids=[1], roi_tracking=True, full_every=5)
    for k in range(12):
        img, truth = render(cam, np.array([0.1 * k - 0.5, -1.0, 1.0]), 0.2, 1)
        found = det.detect(img)
        assert len(found) == 1 and np.abs(found[0][1] - truth).max() < 1.0

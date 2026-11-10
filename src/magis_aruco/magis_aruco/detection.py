"""ArUco detection for both the OpenCV 4.2 API (ROS Foxy image) and OpenCV >= 4.7 (no ROS imports).

Detector(params).detect(gray) -> [(id, corners (4,2) float, ArUco order TL TR BR BL)]
"""
import cv2
import numpy as np

_HAVE_NEW_API = hasattr(cv2.aruco, "ArucoDetector")

DEFAULT_PARAMS = {
    "dictionary": "DICT_4X4_50",
    "minMarkerPerimeterRate": 0.01,
    "maxMarkerPerimeterRate": 0.5,
    "adaptiveThreshWinSizeMin": 3,
    "adaptiveThreshWinSizeMax": 23,
    "adaptiveThreshWinSizeStep": 10,
    "polygonalApproxAccuracyRate": 0.05,
    "minCornerDistanceRate": 0.05,
    "minDistanceToBorder": 3,
    "perspectiveRemovePixelPerCell": 8,
    "perspectiveRemoveIgnoredMarginPerCell": 0.2,
    "errorCorrectionRate": 0.6,
    "cornerRefinementMethod": "CORNER_REFINE_SUBPIX",
    "cornerRefinementWinSize": 2,
    "cornerRefinementMaxIterations": 50,
    "cornerRefinementMinAccuracy": 0.01,
}


def get_dictionary(name):
    d = getattr(cv2.aruco, name)
    return cv2.aruco.getPredefinedDictionary(d) if _HAVE_NEW_API else cv2.aruco.Dictionary_get(d)


def make_parameters(params):
    p = cv2.aruco.DetectorParameters() if _HAVE_NEW_API else cv2.aruco.DetectorParameters_create()
    for k, v in params.items():
        if k == "dictionary":
            continue
        if k == "cornerRefinementMethod" and isinstance(v, str):
            v = getattr(cv2.aruco, v)
        setattr(p, k, v)
    return p


def draw_marker(dictionary_name, marker_id, side_px):
    """The marker bitmap (black border included), uint8 side_px x side_px."""
    d = get_dictionary(dictionary_name)
    if hasattr(cv2.aruco, "generateImageMarker"):
        return cv2.aruco.generateImageMarker(d, marker_id, side_px)
    return cv2.aruco.drawMarker(d, marker_id, side_px)


class Detector:
    """detectMarkers with the tuned parameters, an id filter and optional ROI tracking: look in a
    window around the last detections and do a full-frame search every `full_every` frames."""

    def __init__(self, params=None, ids=None, roi_tracking=False, full_every=10, roi_margin=80, roi_max_id=39):
        merged = dict(DEFAULT_PARAMS)
        merged.update(params or {})
        self.dictionary = get_dictionary(merged["dictionary"])
        self.parameters = make_parameters(merged)
        self._new = _HAVE_NEW_API
        self.detector = cv2.aruco.ArucoDetector(self.dictionary, self.parameters) if self._new else None
        self.ids = set(ids) if ids else None
        self.roi_tracking = roi_tracking
        self.full_every = max(1, int(full_every))
        self.roi_margin = int(roi_margin)
        self.roi_max_id = int(roi_max_id)   # only drone markers steer the ROI (static references: ids above)
        self._n = 0
        self._last = {}     # id -> (4,2) corners of the previous detection

    def _detect(self, gray):
        if self._new:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.parameters)
        out = []
        if ids is not None:
            for c, i in zip(corners, ids.ravel()):
                out.append((int(i), np.asarray(c, dtype=float).reshape(4, 2)))
        return out

    def detect(self, gray):
        self._n += 1
        h, w = gray.shape[:2]
        found = None
        steer = [c for i, c in self._last.items() if i <= self.roi_max_id]
        if self.roi_tracking and steer and self._n % self.full_every:
            pts = np.vstack(steer)
            m = self.roi_margin + int(np.ptp(pts, axis=0).max())
            x0, y0 = max(0, int(pts[:, 0].min()) - m), max(0, int(pts[:, 1].min()) - m)
            x1, y1 = min(w, int(pts[:, 0].max()) + m), min(h, int(pts[:, 1].max()) + m)
            if x1 - x0 > 32 and y1 - y0 > 32:
                found = [(i, c + np.array([x0, y0])) for i, c in self._detect(gray[y0:y1, x0:x1])]
        if found is None or not found:
            found = self._detect(gray)       # no ROI, or nothing in it: look at the whole frame
        if self.ids is not None:
            found = [(i, c) for i, c in found if i in self.ids]
        self._last = {i: c for i, c in found}
        return found


def undistort_corners(corners, K, dist):
    """Pixel corners -> ideal pinhole pixels (same K). No-op without distortion."""
    if dist is None or not np.any(dist):
        return corners
    pts = cv2.undistortPoints(corners.reshape(-1, 1, 2).astype(np.float64), K, dist, P=K)
    return pts.reshape(-1, 2)

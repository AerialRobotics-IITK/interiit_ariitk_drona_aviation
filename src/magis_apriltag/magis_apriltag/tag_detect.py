"""tag36h11 detection with OpenCV, plus a rescue for small tags. No ROS in here (cv2 + numpy), unit tested.

A tag only ~20 pixels wide (8 cm at 4 m: 2.3 pixels per cell) decodes or not depending on the sub-pixel phase between its
cell grid and the pixel grid: shift the image by a quarter pixel and a tag that was lost is found. OpenCV reports the square
candidates it could not decode ("rejected"); for every SMALL rejected candidate this crops the area, upscales it (cubic) and
detects again, which recovers those tags at a negligible cost (one or two small crops, not a second pass over the image).
"""
import math

import numpy as np

MIN_SIDE, MAX_SIDE = 8.0, 60.0         # px: only candidates of tag size are tried again (the arena's 1 m grid squares are ~225 px)


def detect(cv2, gray, dictionary, params, rescue=True):
    """-> list of (tag id, corners (4, 2) in image pixels, clockwise from the tag's top left), found + rescued."""
    corners, ids, rejected = cv2.aruco.detectMarkers(gray, dictionary, parameters=params)
    found = {}
    if ids is not None:
        for c, i in zip(corners, np.ravel(ids)):
            found[int(i)] = c.reshape(4, 2).astype(np.float64)
    if rescue and rejected is not None and len(rejected):
        h, w = gray.shape[:2]
        for r in rejected:
            q = r.reshape(4, 2)
            side = max(float(np.linalg.norm(q[k] - q[(k + 1) % 4])) for k in range(4))
            if not (MIN_SIDE <= side <= MAX_SIDE):
                continue
            cx, cy = q.mean(axis=0)
            if any(math.hypot(*(c.mean(axis=0) - (cx, cy))) < side for c in found.values()):
                continue                                     # that is a tag we already have
            pad = side * 0.75
            x0, y0 = int(max(cx - side / 2 - pad, 0)), int(max(cy - side / 2 - pad, 0))
            x1, y1 = int(min(cx + side / 2 + pad, w)), int(min(cy + side / 2 + pad, h))
            if x1 - x0 < 16 or y1 - y0 < 16:
                continue
            f = float(min(6, max(2, math.ceil(90.0 / side))))
            up = cv2.resize(gray[y0:y1, x0:x1], None, fx=f, fy=f, interpolation=cv2.INTER_CUBIC)
            c2, ids2, _ = cv2.aruco.detectMarkers(up, dictionary, parameters=params)
            if ids2 is None:
                continue
            for cc, ii in zip(c2, np.ravel(ids2)):
                if int(ii) not in found:                     # back to image pixels (pixel centres: x = (x' + 0.5) / f - 0.5)
                    found[int(ii)] = (cc.reshape(4, 2).astype(np.float64) + 0.5) / f - 0.5 + np.array([x0, y0])
    return sorted(found.items())

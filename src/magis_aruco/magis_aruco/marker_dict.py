"""Custom 3x3-cell ArUco dictionary for the drone markers (CUSTOM_3X3): 5x5 cells with the border.

A 4x4 marker (6x6 cells) is 36 cells, this one 25: at the same physical size every cell has 1.44x the pixels,
which is what limits detection of a small marker at a distance. 3x3 has only 512 codes, so the 10 drone ids are
chosen for the largest Hamming distance over all four rotations (greedy, deterministic) and no error correction
is used (maxCorrectionBits = 0). Keep the detector's id filter on: it removes the few false positives.

  get_dictionary("CUSTOM_3X3")   -> cv2.aruco.Dictionary (old and new OpenCV API)
  CODES                          -> {id: 3x3 bit matrix}  (1 = white cell), ids 1..10
"""
import cv2
import numpy as np

N_IDS = 10
SIZE = 3


def _rot(b, k):
    return np.rot90(b, -k)


def _bits(code):
    return np.array([(code >> (SIZE * SIZE - 1 - i)) & 1 for i in range(SIZE * SIZE)], dtype=np.uint8).reshape(SIZE, SIZE)


def _dist(a, b):
    return min(int(np.sum(a != _rot(b, k))) for k in range(4))


def _select():
    cands = [_bits(c) for c in range(1, 2 ** (SIZE * SIZE) - 1)]
    # balanced (4-5 white cells) and not (nearly) symmetric under rotation
    cands = [b for b in cands if 4 <= b.sum() <= 5 and min(int(np.sum(b != _rot(b, k))) for k in (1, 2, 3)) >= 3]
    chosen = [cands[0]]
    while len(chosen) < N_IDS:
        free = [c for c in cands if not any((c == o).all() for o in chosen)]
        score = [min(_dist(c, o) for o in chosen) for c in free]
        chosen.append(free[int(np.argmax(score))])        # first one with the largest distance: deterministic
    return chosen


CODES = {i + 1: b for i, b in enumerate(_select())}
_NEW = hasattr(cv2.aruco, "ArucoDetector")


def _byte_list(bits):
    if _NEW:
        return cv2.aruco.Dictionary.getByteListFromBits(bits)
    return cv2.aruco.Dictionary_getByteListFromBits(bits)


def custom_dictionary():
    """Ids 1..10 are the drones; id 0 is an unused placeholder (the all-white-ish pattern is never drawn)."""
    placeholder = np.array([[1, 1, 1], [1, 0, 1], [1, 1, 1]], dtype=np.uint8)
    byte_list = np.vstack([_byte_list(placeholder)] + [_byte_list(CODES[i]) for i in range(1, N_IDS + 1)])
    if _NEW:
        return cv2.aruco.Dictionary(byte_list, SIZE, 0)
    d = cv2.aruco.Dictionary_create(1, SIZE)
    d.bytesList = byte_list
    d.markerSize = SIZE
    d.maxCorrectionBits = 0
    return d

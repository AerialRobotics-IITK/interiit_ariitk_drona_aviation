"""What a real C920x does to the picture that Gazebo's ideal pinhole camera does not (no ROS imports).

Gazebo renders a sharp, noise-free, full-contrast image at one instant. The real camera (measured on the roof recordings, see
ekf_analysis/calibrate_realism.py and src/magis_aruco/config/camera_error_c920.yaml):

  * exposes for a few ms, so a moving marker is blurred along its image velocity; the blur shrinks the detected marker and, past
    ~1.5 px, makes the detector lose it (99 % detected below 1 px of blur, 44 % at 1.5-2.5 px, 7 % at 2.5-4 px)
  * is soft even at rest (edge rise 10-90 % = 2.4 px, i.e. a Gaussian of ~0.9 px), has about 1.9 grey levels of noise
  * does not make black black: printed marker black reads ~91, the white margin ~221 (floor ~97)

`degrade()` applies, in this order: motion blur (marker ROIs), lens / sensor softness, the tone curve, sensor noise.
Nothing here knows about drones or Gazebo: the node (camera_degrade_node) feeds it image positions and velocities.
"""
import dataclasses
import math

import cv2
import numpy as np


@dataclasses.dataclass
class Realism:
    psf_sigma_px: float = 0.9        # Gaussian softness of the lens + sensor + JPEG, at rest (full frame)
    noise_std: float = 1.9           # grey levels of sensor noise (after the tone curve)
    black_level: float = 91.0        # what Gazebo's pure black reads in the real image
    white_level: float = 221.0       # what Gazebo's pure white reads
    exposure_s: float = 0.005        # effective exposure: blur length = image speed * exposure
    blur_scale: float = 1.0          # multiplies the blur length (fitted against the real detection curve)
    roi_margin_px: int = 40
    jpeg_quality: int = 95           # the real camera sends MJPEG (~406 KB per 1080p frame; quality 95 of a simulated frame is ~380 KB); 0 = no JPEG

    @classmethod
    def from_dict(cls, d):
        names = {f.name for f in dataclasses.fields(cls)}
        return cls(**{k: v for k, v in (d or {}).items() if k in names})


def tone_lut(p):
    x = np.arange(256, dtype=np.float32) / 255.0
    return np.clip(p.black_level + x * (p.white_level - p.black_level), 0, 255).astype(np.uint8)


def line_kernel(length, angle):
    """Normalised line PSF of `length` px along `angle` (rad), odd size."""
    n = int(math.ceil(length)) | 1
    n = max(n, 3)
    c = n // 2
    dx, dy = math.cos(angle) * length / 2.0, math.sin(angle) * length / 2.0
    # anti-aliased line: draw at 8x then area-average
    big = np.zeros((n * 8, n * 8), np.float32)
    cv2.line(big, (int(round((c + 0.5 - dx) * 8)), int(round((c + 0.5 - dy) * 8))),
             (int(round((c + 0.5 + dx) * 8)), int(round((c + 0.5 + dy) * 8))), 1.0, 8, cv2.LINE_AA)
    k = cv2.resize(big, (n, n), interpolation=cv2.INTER_AREA)
    return k / float(k.sum())


def motion_blur_roi(img, centre, size_px, vel_px_s, p):
    """Blur the neighbourhood of one marker along its image velocity (in place). Returns the blur length [px]."""
    length = float(np.hypot(*vel_px_s)) * p.exposure_s * p.blur_scale
    if length < 0.3:
        return length
    h, w = img.shape[:2]
    m = int(1.2 * size_px + length + p.roi_margin_px)
    x0, y0 = max(0, int(centre[0]) - m), max(0, int(centre[1]) - m)
    x1, y1 = min(w, int(centre[0]) + m), min(h, int(centre[1]) + m)
    if x1 - x0 < 8 or y1 - y0 < 8:
        return length
    k = line_kernel(max(length, 1.0), math.atan2(vel_px_s[1], vel_px_s[0]))
    img[y0:y1, x0:x1] = cv2.filter2D(img[y0:y1, x0:x1], -1, k, borderType=cv2.BORDER_REPLICATE)
    return length


def jpeg_encode(img, quality):
    """JPEG bytes of a grey frame (what the C920x's MJPEG stream and /camK/image_raw/compressed carry)."""
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
    if not ok:
        raise RuntimeError("JPEG encoding failed")
    return buf


def jpeg_roundtrip(img, quality):
    return cv2.imdecode(jpeg_encode(img, quality), cv2.IMREAD_GRAYSCALE) if quality > 0 else img


class NoisePool:
    """A few frames of Gaussian noise, picked and flipped at random: fresh-looking noise at ~2 ms per 1080p frame."""

    def __init__(self, shape, std, n=6, seed=1):
        rng = np.random.RandomState(seed)
        self.pool = [np.round(rng.normal(0.0, std, shape)).astype(np.int8) for _ in range(n)]
        self.rng = np.random.RandomState(seed + 1)

    def add(self, img):
        n = self.pool[self.rng.randint(len(self.pool))]
        if self.rng.rand() < 0.5:
            n = n[::-1]
        if self.rng.rand() < 0.5:
            n = n[:, ::-1]
        return np.clip(img.astype(np.int16) + n, 0, 255).astype(np.uint8)


def degrade(gray, markers, p, noise=None):
    """gray: uint8 (h, w) as rendered. markers: [(centre_px (2,), side_px, velocity_px_s (2,))]. Returns the 'real camera' image.
    The marker blur is applied first (it is the exposure), then the softness, the tone curve and the noise."""
    img = np.ascontiguousarray(gray)
    for c, s, v in markers:
        motion_blur_roi(img, c, s, v, p)
    if p.psf_sigma_px > 0.05:
        img = cv2.GaussianBlur(img, (0, 0), p.psf_sigma_px)
    img = cv2.LUT(img, tone_lut(p))
    if noise is not None and p.noise_std > 0:
        img = noise.add(img)
    return img

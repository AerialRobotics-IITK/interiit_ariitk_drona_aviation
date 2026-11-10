#!/usr/bin/env python3
"""
Two-camera ArUco (DICT_4X4_50, 4 cm) external tracking -> EKF fusion: offline simulation.

What this script does
---------------------
1. Builds the room / camera geometry (two cameras at the top of opposite walls,
   facing each other, pitched down).
2. Runs a coverage study over the flight volume for three pitch strategies
   (floor-centre "dead centre", aim-at-nominal-altitude, and swept optimum),
   plus a Cramer-Rao position-accuracy map for the chosen pitch.
3. Simulates a drone flying a 3-D trajectory with yaw, with roll/pitch derived
   from its acceleration (a real quadrotor tilts to accelerate).
4. Renders the 4 ArUco corners into each camera (pinhole, pixel noise,
   dropouts, corner outliers, unsynchronised 30 Hz shutters, small extrinsic
   calibration error) and applies visibility rules: in-frame, skew limit,
   minimum apparent size.
5. Runs three filters on exactly the same measurement stream:
     TIGHT  - recommended: EKF whose measurement is the 8 raw corner pixels of a
              camera; h(x) projects the marker model through the camera.
     LOOSE-J - per-camera solvePnP -> world pose; R from the PnP Jacobian
              (sigma_px^2 (J^T J)^-1), propagated to the world frame.
     LOOSE-F - per-camera solvePnP -> world pose; fixed hand-tuned R.
6. Prints RMSE / consistency metrics and writes plots next to this file.

Requirements: numpy, opencv-python (cv2). matplotlib is optional (plots).

    python3 ekf_sim.py                 # default run
    python3 ekf_sim.py --pitch floor_center --seed 3 --no-plots
    python3 ekf_sim.py --help
"""

from __future__ import annotations

import argparse
import csv
import dataclasses
import math
import os
from dataclasses import dataclass, field

import numpy as np
import cv2

try:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    HAVE_MPL = True
except Exception:  # matplotlib missing or ABI-broken: run without plots
    HAVE_MPL = False


# ==========================================================================
# SCENARIO - edit these (or pass --b/--w/--h/--z-drone/--hfov/--marker on the
# command line). Every geometric quantity below is derived from them.
# ==========================================================================
ROOM_B = 5.0  # x extent, breadth [m]
ROOM_W = 5.0  # y extent, wall-to-wall distance between the two cameras [m]
ROOM_H = 4.0  # z extent, ceiling / camera mounting height [m]
Z_DRONE = 1.0  # nominal flight altitude [m]; trajectory oscillates around it
Z_SPAN = 0.6  # +- altitude excursion of the simulated trajectory [m]
# Logitech C920x HD Pro: 1920x1080 @ 30 fps (MJPEG), 78 deg diagonal FOV
# -> fx = 1101.5 px / tan(39 deg) ~= 1360 px -> HFOV 70.4 deg, VFOV 43.3 deg.
# (nominal; replace with your checkerboard calibration at the locked focus)
HFOV_DEG = 70.4  # camera horizontal FOV [deg]
IMG_W, IMG_H = 1920, 1080  # sensor resolution [px]
ARUCO_DICT = "DICT_4X4_50"  # OpenCV predefined dictionary (4x4 data bits, 50 ids)
ARUCO_BITS = 4  # data bits per side; +2 border cells -> 6 cells across
MARKER_SIZE = 0.04  # ArUco outer black-border side [m]
MIN_PX_PER_CELL = 2.0  # decoding needs ~2 px per bit cell -> 12 px edge for 4x4
# Must match the real detector: cv2.aruco.DetectorParameters.minMarkerPerimeterRate.
# OpenCV's default 0.03 rejects small markers on high-res sensors - lower it.
MIN_PERIMETER_RATE = 0.01
# Marker mounting on the drone (see report.md, "Marker frame"): centred on the
# top shell, MARKER_DZ above the body origin, marker TOP edge toward the nose.
MARKER_DZ = 0.032  # [m] marker centre above body origin (shell top + 2 mm, as in Gazebo)
# C920x timing (rolling-shutter CMOS, UVC). Nominal values - measure yours.
EXPOSURE_S = 0.005  # manual exposure (exposure_time_absolute = 50 x 100 us)
READOUT_S = 0.030  # rolling-shutter top-to-bottom readout of a 1080p frame
LATENCY_S = 0.100  # exposure -> detection available in ROS (USB + MJPEG + detect)
CAM_LAYOUT = "ceiling"  # "ceiling" (new default, see ORIENT_SETUPS) or "wall" (the brief's / previous layout)
CAM_ANGLE = "5"  # ceiling: tilt away from straight down, toward each camera's own wall [deg]; wall: pitch down
CEIL_FRAC = 0.4  # ceiling cameras at y = CEIL_FRAC * w and (1 - CEIL_FRAC) * w (0.4 -> 0.5 m either side of the centre)


# --------------------------------------------------------------------------
# Configuration
# --------------------------------------------------------------------------
@dataclass
class Config:
    # Room: x in [0,b] breadth, y in [0,w] camera-to-camera, z in [0,h]
    b: float = ROOM_B
    w: float = ROOM_W
    h: float = ROOM_H

    # Camera intrinsics (identical cameras, square pixels, no distortion:
    # images are assumed undistorted upstream)
    img_w: int = IMG_W
    img_h: int = IMG_H
    hfov_deg: float = HFOV_DEG
    cam_rate: float = 30.0
    cam2_phase: float = 0.5  # fraction of a frame period: cameras unsynced

    # Camera layout:
    #   wall    - cameras at (b/2, 0, h) and (b/2, w, h) facing each other,
    #             pitched down by `angle` (the brief's layout)
    #   ceiling - cameras on the ceiling at (b/2, f*w, h) and (b/2, (1-f)*w, h),
    #             looking down, tilted outward by `angle` (negative = inward)
    layout: str = CAM_LAYOUT
    # angle strategy: floor_center | nominal | optimal | <degrees as number>
    # (floor_center / nominal only make sense for the wall layout)
    angle: str = CAM_ANGLE
    ceil_frac: float = CEIL_FRAC
    ceil_long_axis: str = "x"  # which world axis the 1280-px image axis lies along
    z_nominal: float = Z_DRONE  # typical flight altitude [m]
    z_span: float = Z_SPAN  # +- altitude excursion of the simulated flight

    @property
    def z_max_flight(self) -> float:  # top of the volume the coverage study serves
        return self.z_nominal + self.z_span + 0.2

    # Marker
    marker_size: float = MARKER_SIZE  # black-border side length [m]
    aruco_dict: str = ARUCO_DICT
    aruco_bits: int = ARUCO_BITS
    min_px_per_cell: float = MIN_PX_PER_CELL
    min_perimeter_rate: float = MIN_PERIMETER_RATE

    @property
    def min_marker_px(self) -> float:
        """Shortest projected marker edge that still decodes: the larger of the
        bit-cell rule and the detector's minMarkerPerimeterRate (fraction of the
        larger image side, as a perimeter)."""
        return max((self.aruco_bits + 2) * self.min_px_per_cell,
                   self.min_perimeter_rate * max(self.img_w, self.img_h) / 4)
    skew_min_deg: float = 25.0  # min elevation of line of sight above marker plane
    img_margin_px: float = 4.0

    marker_dz: float = MARKER_DZ
    exposure_s: float = EXPOSURE_S
    readout_s: float = READOUT_S
    latency_s: float = LATENCY_S
    latency_jitter_s: float = 0.005
    rs_stamp: bool = True  # stamp each detection at the marker's row time (plan step)
    reorder_s: float = 0.020  # EKF node re-order buffer
    warmup_s: float = 2.0  # statistics skip the first seconds (filter start-up)
    speed_scale: float = 1.0  # time-scale of the trajectory (2 = twice as fast)
    blur_max_cells: float = 1.0  # detection fails if motion blur exceeds this many bit cells
    model_dz_override: float | None = None  # ablation: filter assumes a different marker height
    ablation: bool = True

    # Measurement imperfections
    sigma_px: float = 0.5  # corner noise (1-sigma, px)
    p_dropout: float = 0.05  # random missed detection
    p_outlier: float = 0.01  # one corner grossly wrong
    outlier_px: float = 12.0
    calib_rot_deg: float = 0.2  # extrinsic calibration error (1-sigma per axis)
    calib_trans_m: float = 0.005

    # Filter tuning
    sigma_jerk: float = 4.0  # white-noise jerk intensity [m/s^3/sqrt(Hz)]
    sigma_angacc: float = 3.0  # yaw white-noise angular accel [rad/s^2/sqrt(Hz)]
    r_px: float = 0.8  # pixel sigma assumed by TIGHT / PnP (> true, absorbs calib err)
    r_px_x: float = 0.6  # pixel sigma assumed by TIGHT+X (calib bias is estimated)
    loose_fixed_sigma_p: float = 0.03
    loose_fixed_sigma_ang_deg: float = 2.0
    reinit_after: int = 15  # consecutive rejected frames -> re-initialise
    coast_time: float = 0.3  # no accepted update for this long -> "not tracking"
    reacquire_after: float = 1.0  # lost this long -> re-init from PnP, no gating
    coast_tau: float = 0.7  # velocity / rate decay time constant while coasting
    min_updates_to_track: int = 3  # after (re)init, publish only after this many accepted updates
    max_track_sigma: float = 0.10  # [m] publish only while the largest position 1-sigma is below this

    # stationary drone for the stationary study: (x, y, z) in room coordinates, yaw static_yaw [rad]
    static_pos: object = None
    static_yaw: float = 0.0

    # Run
    duration: float = 90.0
    seed: int = 7
    plots: bool = True
    outdir: str = field(default_factory=lambda: os.path.dirname(os.path.abspath(__file__)))

    @property
    def fx(self) -> float:
        return (self.img_w / 2) / math.tan(math.radians(self.hfov_deg) / 2)

    @property
    def vfov(self) -> float:
        return 2 * math.atan((self.img_h / 2) / self.fx)

    @property
    def K(self) -> np.ndarray:
        return np.array([[self.fx, 0, self.img_w / 2], [0, self.fx, self.img_h / 2], [0, 0, 1.0]])


# chi-square 99.9 % quantiles (avoids a scipy dependency)
CHI2_999 = {4: 18.467, 6: 22.458, 8: 26.124}

# Marker corners in the drone body frame (FLU, marker centred on body origin,
# lying in the body x-y plane, normal = body +z). Order/sign matches
# cv2.SOLVEPNP_IPPE_SQUARE's required object points.
def marker_corners_marker(s: float) -> np.ndarray:
    """Corners in the OpenCV marker frame (x right, y toward the marker's top
    edge, z out of the marker), in ArUco order TL, TR, BR, BL - exactly the
    object points cv2.SOLVEPNP_IPPE_SQUARE expects."""
    hs = s / 2
    return np.array([[-hs, hs, 0], [hs, hs, 0], [hs, -hs, 0], [-hs, -hs, 0]], dtype=float)


# Marker frame -> body frame (FLU). Top edge toward the nose: marker +y = body +x,
# marker +x = body -y, marker +z = body +z  (a -90 deg yaw).
R_BM = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])


def marker_corners_body(cfg) -> np.ndarray:
    """Marker corners in the drone body frame (mounting rotation + height offset)."""
    return marker_corners_marker(cfg.marker_size) @ R_BM.T + np.array([0.0, 0.0, cfg.marker_dz])


# --------------------------------------------------------------------------
# Rotation helpers
# --------------------------------------------------------------------------
def rot_zyx(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ Ry @ Rx


def rpy_from_R(R: np.ndarray) -> np.ndarray:
    pitch = -math.asin(max(-1.0, min(1.0, R[2, 0])))
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw = math.atan2(R[1, 0], R[0, 0])
    return np.array([roll, pitch, yaw])


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def small_rot(rng, sigma_rad: float) -> np.ndarray:
    R, _ = cv2.Rodrigues(rng.normal(0, sigma_rad, 3))
    return R


# --------------------------------------------------------------------------
# Cameras
# --------------------------------------------------------------------------
@dataclass
class Camera:
    name: str
    K: np.ndarray
    R_wc: np.ndarray  # camera->world rotation (true)
    c: np.ndarray  # camera centre in world (true)
    R_wc_est: np.ndarray  # what calibration believes
    c_est: np.ndarray
    phase: float  # shutter offset [s]

    def project(self, pw: np.ndarray, est: bool = False):
        """pw: (N,3) world points -> (N,2) pixels, (N,) depth."""
        R, c = (self.R_wc_est, self.c_est) if est else (self.R_wc, self.c)
        pc = (pw - c) @ R  # == (R^T (pw-c)^T)^T
        z = pc[:, 2]
        uv = (pc[:, :2] / z[:, None]) * self.K[0, 0] + self.K[:2, 2]
        return uv, z


def look_rotation(forward: np.ndarray, hint=(0, 0, 1.0)) -> np.ndarray:
    """OpenCV camera frame (x right, y down, z forward) expressed in world.
    right = forward x hint (hint = world up for wall cameras)."""
    f = forward / np.linalg.norm(forward)
    right = np.cross(f, hint)
    right /= np.linalg.norm(right)
    down = np.cross(f, right)
    return np.column_stack([right, down, f])


def make_cameras(cfg: Config, angle: float, rng=None, layout: str | None = None) -> list[Camera]:
    layout = layout or cfg.layout
    cams = []
    for i, sgn in enumerate([+1.0, -1.0]):
        if layout == "wall":  # facing +y / -y, pitched down by `angle`
            c = np.array([cfg.b / 2, 0.0 if sgn > 0 else cfg.w, cfg.h])
            R = look_rotation(np.array([0.0, sgn * math.cos(angle), -math.sin(angle)]))
        else:  # ceiling: looking down, tilted outward (toward own wall) by `angle`;
            # image long axis along world y
            c = np.array([cfg.b / 2, cfg.ceil_frac * cfg.w if sgn > 0 else (1 - cfg.ceil_frac) * cfg.w, cfg.h])
            hint = (1.0, 0, 0) if cfg.ceil_long_axis == "y" else (0, 1.0, 0)
            R = look_rotation(np.array([0.0, -sgn * math.sin(angle), -math.cos(angle)]), hint=hint)
        if rng is not None:
            R_est = small_rot(rng, math.radians(cfg.calib_rot_deg)) @ R
            c_est = c + rng.normal(0, cfg.calib_trans_m, 3)
        else:
            R_est, c_est = R.copy(), c.copy()
        cams.append(Camera(f"cam{i + 1}", cfg.K, R, c, R_est, c_est, i * cfg.cam2_phase / cfg.cam_rate))
    return cams


def angle_for(cfg: Config, strategy: str, layout: str | None = None) -> float:
    layout = layout or cfg.layout
    if strategy == "optimal":
        return optimise_angle(cfg, layout)
    if layout == "ceiling" and strategy in ("floor_center", "nominal"):
        raise SystemExit("floor_center / nominal are wall-layout strategies")
    if strategy == "floor_center":  # optical axes meet at (b/2, w/2, 0)
        return math.atan(2 * cfg.h / cfg.w)
    if strategy == "nominal":  # optical axes meet at (b/2, w/2, z_nominal)
        return math.atan(2 * (cfg.h - cfg.z_nominal) / cfg.w)
    return math.radians(float(strategy))


# --------------------------------------------------------------------------
# Visibility model
# --------------------------------------------------------------------------
def visible(cfg: Config, cam: Camera, p: np.ndarray, R_wb: np.ndarray, corners_b: np.ndarray):
    """Return (ok, uv) for the true (noise-free) projection."""
    pw = p + corners_b @ R_wb.T
    uv, z = cam.project(pw)
    if np.any(z < 0.05):
        return False, uv
    m = cfg.img_margin_px
    if np.any(uv[:, 0] < m) or np.any(uv[:, 0] > cfg.img_w - m) or np.any(uv[:, 1] < m) or np.any(uv[:, 1] > cfg.img_h - m):
        return False, uv
    ray = cam.c - p
    ray /= np.linalg.norm(ray)
    if math.degrees(math.asin(np.clip(R_wb[:, 2] @ ray, -1, 1))) < cfg.skew_min_deg:
        return False, uv
    edges = np.linalg.norm(uv - np.roll(uv, -1, axis=0), axis=1)
    if edges.min() < cfg.min_marker_px:
        return False, uv
    return True, uv


# --------------------------------------------------------------------------
# Coverage + Cramer-Rao analysis (design tools)
# --------------------------------------------------------------------------
def flight_grid(cfg: Config, n_xy=21, n_z=9):
    xs = np.linspace(0.3, cfg.b - 0.3, n_xy)
    ys = np.linspace(0.3, cfg.w - 0.3, n_xy)
    zs = np.linspace(max(0.2, cfg.z_nominal - cfg.z_span - 0.2), cfg.z_max_flight, n_z)
    return xs, ys, zs


def coverage(cfg: Config, angle: float, layout: str | None = None, n_xy=21, n_z=9):
    """Fraction of the flight volume seen by >=1 and by 2 cameras (level marker)."""
    cams = make_cameras(cfg, angle, layout=layout)
    cb = marker_corners_body(cfg)
    xs, ys, zs = flight_grid(cfg, n_xy, n_z)
    counts = []
    for z in zs:
        for y in ys:
            for x in xs:
                p = np.array([x, y, z])
                counts.append(sum(visible(cfg, c, p, np.eye(3), cb)[0] for c in cams))
    counts = np.array(counts)
    return (counts >= 1).mean(), (counts == 2).mean()


def optimise_angle(cfg: Config, layout: str) -> float:
    best, best_score = None, -1.0
    sweep = np.arange(15.0, 70.01, 1.0) if layout == "wall" else np.arange(-30.0, 40.01, 1.0)
    for deg in sweep:
        one, two = coverage(cfg, math.radians(deg), layout, n_xy=13, n_z=7)
        score = one + 0.5 * two  # prioritise "seen at all", then stereo overlap
        if score > best_score:
            best, best_score = deg, score
    return math.radians(best)


def numerical_jac(f, x, eps=1e-6):
    f0 = f(x)
    J = np.zeros((f0.size, x.size))
    for i in range(x.size):
        dx = np.zeros_like(x)
        dx[i] = eps
        J[:, i] = (f(x + dx) - f(x - dx)) / (2 * eps)
    return J


def crlb_position_sigma(cfg: Config, cams: list[Camera], p: np.ndarray) -> float:
    """Single-frame lower bound on 3-D position sigma [m] using all cameras that
    see a level marker at p. Parameters = position + yaw (tilt known, as in the
    EKF where it follows from the acceleration); yaw is marginalised."""
    cb = marker_corners_body(cfg)
    info = np.zeros((4, 4))
    seen = 0
    for cam in cams:
        if not visible(cfg, cam, p, np.eye(3), cb)[0]:
            continue
        seen += 1

        def h(x4, cam=cam):
            R = rot_zyx(0.0, 0.0, x4[3])
            return cam.project(x4[:3] + cb @ R.T)[0].ravel()

        J = numerical_jac(h, np.r_[p, 0.0])
        info += J.T @ J / cfg.sigma_px**2
    if seen == 0:
        return np.nan
    try:
        cov = np.linalg.inv(info)
    except np.linalg.LinAlgError:
        return np.nan
    return math.sqrt(np.trace(cov[:3, :3]))


# --------------------------------------------------------------------------
# Ground-truth trajectory
# --------------------------------------------------------------------------
def traj_pos(cfg: Config, t: float) -> np.ndarray:
    if cfg.static_pos is not None:
        return np.asarray(cfg.static_pos, dtype=float)
    # 5 s ramp from a near-ground start, then a Lissajous sweep scaled to the
    # room (stays ~0.5 m from walls) with altitude oscillating around Z_DRONE.
    t = t * cfg.speed_scale
    s = min(1.0, t / 5.0)
    s = s * s * (3 - 2 * s)
    x = cfg.b / 2 + s * (cfg.b / 2 - 0.5) * math.sin(0.23 * t)
    y = cfg.w / 2 + s * (cfg.w / 2 - 0.5) * math.sin(0.15 * t + 0.4) * math.cos(0.05 * t)
    z0 = 0.3
    z = z0 + s * (cfg.z_nominal - z0 + cfg.z_span * (0.8 * math.sin(0.08 * t - 1.2) + 0.2 * math.sin(0.7 * t)))
    return np.array([x, y, z])


def traj_yaw(t: float) -> float:
    return 0.25 * t + 0.8 * math.sin(0.3 * t)


def truth(cfg: Config, t: float, dt=1e-3):
    if cfg.static_pos is not None:
        return np.asarray(cfg.static_pos, dtype=float), np.zeros(3), attitude_from_acc(np.zeros(3), cfg.static_yaw)
    p = traj_pos(cfg, t)
    v = (traj_pos(cfg, t + dt) - traj_pos(cfg, t - dt)) / (2 * dt)
    a = (traj_pos(cfg, t + dt) - 2 * p + traj_pos(cfg, t - dt)) / dt**2
    return p, v, attitude_from_acc(a, traj_yaw(t * cfg.speed_scale))


def attitude_from_acc(a: np.ndarray, yaw: float) -> np.ndarray:
    """Quadrotor differential flatness: body z is along the thrust a + g, and
    the heading is yaw. Used for the simulated truth AND inside the EKF's
    measurement model (roll/pitch are not free states)."""
    zb = a + np.array([0, 0, 9.81])
    zb /= np.linalg.norm(zb)
    xc = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    yb = np.cross(zb, xc)
    yb /= np.linalg.norm(yb)
    xb = np.cross(yb, zb)
    return np.column_stack([xb, yb, zb])


# --------------------------------------------------------------------------
# Measurement generation
# --------------------------------------------------------------------------
@dataclass
class Frame:
    t: float
    cam: int
    uv: np.ndarray | None  # (4,2) detected corners, or None (no detection)
    t_arr: float = 0.0  # when the detection reaches the EKF (t + latency)
    blur_px: float = 0.0


def simulate_measurements(cfg: Config, cams: list[Camera], rng):
    cb = marker_corners_body(cfg)
    frames = []
    period = 1.0 / cfg.cam_rate
    for ci, cam in enumerate(cams):
        t = cam.phase  # start of exposure of image row 0
        while t < cfg.duration:
            t_mid = t + cfg.exposure_s / 2
            p, _, R = truth(cfg, t_mid)
            ok, uv = visible(cfg, cam, p, R, cb)
            stamp = t_mid
            blur = 0.0
            if ok:
                # rolling shutter: corner i is exposed when its row is read out
                row_t = t_mid + np.clip(uv[:, 1], 0, cfg.img_h) / cfg.img_h * cfg.readout_s
                for i in range(4):
                    pi_, _, Ri = truth(cfg, row_t[i])
                    uv[i] = cam.project((pi_ + Ri @ cb[i])[None, :])[0][0]
                # the driver stamps the frame (start of exposure + exposure/2);
                # the detector re-stamps at the marker's mean row (plan, step D3)
                stamp = t_mid + (np.mean(uv[:, 1]) / cfg.img_h * cfg.readout_s if cfg.rs_stamp else 0.0)
                # motion blur over the exposure: image speed of the marker centre
                pa, _, Ra = truth(cfg, stamp)
                pb, _, Rb = truth(cfg, stamp + 1e-3)
                ca = cam.project((pa + Ra @ cb.mean(0))[None, :])[0][0]
                cb_ = cam.project((pb + Rb @ cb.mean(0))[None, :])[0][0]
                blur = np.linalg.norm(cb_ - ca) / 1e-3 * cfg.exposure_s
                cell_px = np.linalg.norm(uv - np.roll(uv, -1, axis=0), axis=1).min() / (cfg.aruco_bits + 2)
                ok = blur <= cfg.blur_max_cells * cell_px
            t_arr = stamp + cfg.latency_s + abs(rng.normal(0, cfg.latency_jitter_s))
            if ok and rng.random() > cfg.p_dropout:
                sig = math.hypot(cfg.sigma_px, 0.3 * blur)  # blur smears the edge fit
                uv = uv + rng.normal(0, sig, uv.shape)
                if rng.random() < cfg.p_outlier:
                    uv[rng.integers(4)] += rng.normal(0, cfg.outlier_px, 2)
                frames.append(Frame(stamp, ci, uv, t_arr, blur))
            else:
                frames.append(Frame(stamp, ci, None, t_arr, 0.0))
            t += period
    # the EKF node runs a short re-order buffer, so detections are fused in
    # exposure-time order even though they arrive LATENCY_S late
    frames.sort(key=lambda f: f.t)
    return frames


# --------------------------------------------------------------------------
# Per-camera PnP (used by LOOSE filters and for initialisation)
# --------------------------------------------------------------------------
def pnp_world(cfg: Config, cam: Camera, uv: np.ndarray, with_cov: bool):
    cb = marker_corners_body(cfg)
    cm = marker_corners_marker(cfg.marker_size)
    # IPPE returns BOTH planar-pose solutions; for a tiny marker the wrong one
    # often has a similar reprojection error. Physical prior: a flying
    # quadrotor is nearly level, so keep the solution whose marker normal is
    # closest to world-up (unless its reprojection error is clearly worse).
    # OpenCV 4.2 (ROS Foxy) needs the reprojection-error output allocated
    n, rvecs, tvecs, errs = cv2.solvePnPGeneric(cm, uv.reshape(4, 1, 2), cam.K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE,
                                                reprojectionError=np.zeros((0, 1), dtype=np.float64))
    if not n:
        return None
    errs = np.asarray(errs, dtype=float).ravel() if errs is not None and len(errs) else np.zeros(n)
    best_i, best_tilt = 0, None
    for i in range(n):
        R_cm, _ = cv2.Rodrigues(rvecs[i])
        up = (cam.R_wc_est @ R_cm)[:, 2]  # marker normal in world
        tilt = math.acos(np.clip(up[2], -1, 1))
        if errs[i] > 3 * errs.min() + 1.0:
            continue
        if best_tilt is None or tilt < best_tilt:
            best_i, best_tilt = i, tilt
    x6 = np.r_[np.asarray(rvecs[best_i]).ravel(), np.asarray(tvecs[best_i]).ravel()]
    o_b = np.array([0.0, 0.0, cfg.marker_dz])  # marker origin in body

    def to_world(x6):
        # T_wb = T_wc * T_cm * T_mb   (marker pose -> body pose)
        R_cm, _ = cv2.Rodrigues(x6[:3])
        R_cb = R_cm @ R_BM.T
        t_cb = x6[3:] - R_cb @ o_b
        R_wb = cam.R_wc_est @ R_cb
        return np.r_[cam.R_wc_est @ t_cb + cam.c_est, rpy_from_R(R_wb)]

    sel = [0, 1, 2, 5]  # position + yaw; PnP roll/pitch are discarded
    z = to_world(x6)[sel]
    if not with_cov:
        return z, None

    def proj(x6):
        R_cm, _ = cv2.Rodrigues(x6[:3])
        pc = cm @ R_cm.T + x6[3:]
        return (pc[:, :2] / pc[:, 2:3] * cam.K[0, 0] + cam.K[:2, 2]).ravel()

    J = numerical_jac(proj, x6)
    try:
        S6 = cfg.r_px**2 * np.linalg.inv(J.T @ J)
    except np.linalg.LinAlgError:
        return None
    G = numerical_jac(lambda x: to_world(x), x6)[sel]
    # angle wrap inside the numerical derivative is harmless away from +-pi
    R = G @ S6 @ G.T + np.diag([1e-6] * 4)
    return z, R


# --------------------------------------------------------------------------
# EKF
# --------------------------------------------------------------------------
# state x = [p(3), v(3), a(3), yaw, yaw_rate]   world frame (ENU, z up)
# Roll/pitch are NOT states: a single small planar marker constrains tilt very
# weakly (and ambiguously - IPPE's two-fold flip), which made a free-attitude
# filter diverge in testing. For a quadrotor, tilt = f(a, yaw) (thrust axis),
# so estimating acceleration gives tilt for free and keeps it physical.
# mode "tight_x" appends 3 rotation-correction states per camera (online
# extrinsic refinement): R_wc = Exp(dtheta_i) R_wc_calibrated.
NX = 11
IP, IV, IACC, IYAW, IR = slice(0, 3), slice(3, 6), slice(6, 9), 9, 10


def iext(ci: int) -> slice:
    return slice(NX + 3 * ci, NX + 3 * ci + 3)


class EKF:
    def __init__(self, cfg: Config, cams: list[Camera], mode: str):
        self.cfg, self.cams, self.mode = cfg, cams, mode
        self.est_ext = mode == "tight_x"
        self.nx = NX + (3 * len(cams) if self.est_ext else 0)
        self.cb = marker_corners_body(cfg if cfg.model_dz_override is None
                                      else dataclasses.replace(cfg, marker_dz=cfg.model_dz_override))
        self.x = None
        self.P = None
        self.t = None
        self.rejects = 0
        self.t_good = None  # time of last accepted update
        self.nis = []  # (t, NIS, dof, accepted) for every gated update
        self.n_reinit = 0
        self.n_upd = 0
        self.n_rej = 0

    # ---- lifecycle --------------------------------------------------------
    def initialised(self):
        return self.x is not None

    def init_from(self, frame: Frame):
        res = pnp_world(self.cfg, self.cams[frame.cam], frame.uv, with_cov=True)
        if res is None:
            return
        z, Rz = res
        old_x, old_P = self.x, self.P
        self.n_reinit += old_x is not None
        self.x = np.zeros(self.nx)
        self.x[IP], self.x[IYAW] = z[:3], z[3]
        P = np.diag([0.10**2] * 3 + [1.0**2] * 3 + [2.0**2] * 3 + [math.radians(10) ** 2, 1.0**2])
        # single-view PnP: depth along the viewing ray is poorly known - take
        # the PnP covariance (inflated x4 in variance) instead of a round sphere
        P[:3, :3] = 4.0 * Rz[:3, :3] + np.eye(3) * 0.03**2
        P[IYAW, IYAW] = 4.0 * Rz[3, 3] + math.radians(3) ** 2
        self.P = np.zeros((self.nx, self.nx))
        self.P[:NX, :NX] = P
        self.n_since_init = 0
        if self.est_ext:
            if old_x is None:  # prior = stated calibration accuracy
                self.P[NX:, NX:] = np.eye(self.nx - NX) * max(math.radians(self.cfg.calib_rot_deg), 1e-4) ** 2
            else:  # re-acquisition: keep what was learned about the cameras
                self.x[NX:] = old_x[NX:]
                self.P[NX:, NX:] = old_P[NX:, NX:]
        self.t = frame.t
        self.t_good = frame.t
        self.rejects = 0

    def tracking(self) -> bool:
        """Publishable: a recent accepted update, a few updates since (re)init,
        and a confident position (largest 1-sigma below max_track_sigma)."""
        if not self.initialised() or self.t - self.t_good > self.cfg.coast_time:
            return False
        if self.n_since_init < self.cfg.min_updates_to_track:
            return False
        return math.sqrt(np.linalg.eigvalsh(self.P[IP, IP]).max()) <= self.cfg.max_track_sigma

    def recent_update(self) -> bool:  # drives the coasting model (independent of confidence)
        return self.initialised() and self.t - self.t_good <= self.cfg.coast_time

    def rotation(self, x=None) -> np.ndarray:
        x = self.x if x is None else x
        return attitude_from_acc(x[IACC], x[IYAW])

    # ---- predict ----------------------------------------------------------
    def predict(self, t: float):
        dt = t - self.t
        if dt <= 0:
            return
        F = np.eye(self.nx)
        F[IP, IV] = np.eye(3) * dt
        F[IP, IACC] = np.eye(3) * dt**2 / 2
        F[IV, IACC] = np.eye(3) * dt
        F[IYAW, IR] = dt
        # white-noise jerk (constant-acceleration model) per axis
        qj = np.array([[dt**5 / 20, dt**4 / 8, dt**3 / 6], [dt**4 / 8, dt**3 / 3, dt**2 / 2], [dt**3 / 6, dt**2 / 2, dt]])
        Q = np.zeros((self.nx, self.nx))
        if self.est_ext:  # extrinsics drift very slowly (thermal, bumps)
            Q[NX:, NX:] = np.eye(self.nx - NX) * (math.radians(0.01) ** 2) * dt
        for k in range(3):
            idx = [k, k + 3, k + 6]
            Q[np.ix_(idx, idx)] = qj * self.cfg.sigma_jerk**2
        Q[np.ix_([IYAW, IR], [IYAW, IR])] = np.array([[dt**3 / 3, dt**2 / 2], [dt**2 / 2, dt]]) * self.cfg.sigma_angacc**2
        if not self.recent_update():
            # Coasting with no camera: constant-acceleration extrapolation would
            # fly the estimate out of the room. Decay v, a and yaw rate toward
            # zero (Gauss-Markov); covariance keeps growing so consumers see it.
            d = math.exp(-dt / self.cfg.coast_tau)
            F[IP, IV] = np.eye(3) * self.cfg.coast_tau * (1 - d)
            F[IP, IACC] = 0
            F[IV, IV] = np.eye(3) * d
            F[IV, IACC] = 0
            F[IACC, IACC] = np.eye(3) * d
            F[IYAW, IR] = self.cfg.coast_tau * (1 - d)
            F[IR, IR] = d
        self.x = F @ self.x
        self.x[IYAW] = wrap(self.x[IYAW])
        self.P = F @ self.P @ F.T + Q
        self.t = t

    # ---- measurement models ----------------------------------------------
    def h_corners(self, x, cam: Camera, ci: int = 0):
        pw = x[IP] + self.cb @ self.rotation(x).T
        if not self.est_ext:
            return cam.project(pw, est=True)[0].ravel()
        dR, _ = cv2.Rodrigues(x[iext(ci)])
        pc = (pw - cam.c_est) @ (dR @ cam.R_wc_est)
        return (pc[:, :2] / pc[:, 2:3] * cam.K[0, 0] + cam.K[:2, 2]).ravel()

    def _kalman(self, y, H, R, dof):
        S = H @ self.P @ H.T + R
        Si = np.linalg.inv(S)
        d2 = float(y @ Si @ y)
        accepted = d2 <= CHI2_999[dof]
        self.nis.append((self.t, d2, dof, accepted))  # innovation diagnostics
        if not accepted:
            return False
        K = self.P @ H.T @ Si
        self.x = self.x + K @ y
        self.x[IYAW] = wrap(self.x[IYAW])
        I_KH = np.eye(self.nx) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T  # Joseph form
        return True

    def update(self, frame: Frame):
        cam = self.cams[frame.cam]
        if self.mode in ("tight", "tight_x"):
            ci = frame.cam
            z = frame.uv.ravel()
            hx = self.h_corners(self.x, cam, ci)
            H = numerical_jac(lambda x: self.h_corners(x, cam, ci), self.x)
            R = np.eye(8) * (self.cfg.r_px_x if self.est_ext else self.cfg.r_px) ** 2
            y = z - hx
            # yaw wrap is irrelevant here: residuals are in pixels
            ok = self._kalman(y, H, R, 8)
        else:
            res = pnp_world(self.cfg, cam, frame.uv, with_cov=(self.mode == "loose_jac"))
            if res is None:
                return
            z, R = res
            if R is None:
                sp, sa = self.cfg.loose_fixed_sigma_p, math.radians(self.cfg.loose_fixed_sigma_ang_deg)
                R = np.diag([sp**2] * 3 + [sa**2])
            H = np.zeros((4, self.nx))
            H[0:3, IP] = np.eye(3)
            H[3, IYAW] = 1.0
            y = z - H @ self.x
            y[3] = wrap(y[3])
            ok = self._kalman(y, H, R, 4)
        self.n_upd += ok
        self.n_rej += not ok
        self.rejects = 0 if ok else self.rejects + 1
        if ok:
            self.t_good = frame.t
            self.n_since_init += 1
        if self.rejects >= self.cfg.reinit_after:  # filter lost: re-acquire
            self.init_from(frame)

    def step(self, frame: Frame):
        if not self.initialised():
            if frame.uv is not None:
                self.init_from(frame)
            return
        self.predict(frame.t)
        if frame.uv is not None:
            if frame.t - self.t_good > self.cfg.reacquire_after:
                self.init_from(frame)  # stale state: gating would reject the truth
            else:
                self.update(frame)


# --------------------------------------------------------------------------
# Run one simulation
# --------------------------------------------------------------------------
BEST = "tight_x"  # reference filter for the detailed plots
FILTERS = [("tight_x", "TIGHT+X (corners + extrinsics)"), ("tight", "TIGHT (corner reprojection)"),
           ("loose_jac", "LOOSE-J (PnP + Jacobian R)"), ("loose_fixed", "LOOSE-F (PnP + fixed R)")]
LABEL = dict(FILTERS)


def design_study(cfg: Config, verbose=True):
    """Coverage of the flight volume for candidate layouts. Returns {label: (layout, angle)}."""
    cands = [("wall / floor_center", "wall", "floor_center"), ("wall / nominal", "wall", "nominal"),
             ("wall / optimal", "wall", "optimal"), ("ceiling / nadir", "ceiling", "0"),
             ("ceiling / optimal", "ceiling", "optimal")]
    out = {}
    if verbose:
        print("\nLayout study - share of flight volume where a level marker is detectable:")
    for label, layout, strat in cands:
        th = angle_for(cfg, strat, layout)
        one, two = coverage(cfg, th, layout)
        out[label] = (layout, th, one, two)
        if verbose:
            extra = ""
            if layout == "wall":
                psi = cfg.vfov
                zb = cfg.h - (cfg.w / 2) * math.tan(th - psi / 2) if th > psi / 2 else float("inf")
                extra = f"  (centre FOV blind above z={zb:.2f} m)"
            print(f"  {label:20s} angle {math.degrees(th):5.1f} deg   >=1 cam {one * 100:5.1f}%   both {two * 100:5.1f}%{extra}")
    return out


def simulate(cfg: Config, angle: float, seed: int, keys=None):
    """One Monte-Carlo run: returns cameras, frames, per-filter results."""
    rng = np.random.default_rng(seed)
    cams = make_cameras(cfg, angle, rng)
    frames = simulate_measurements(cfg, cams, rng)
    results = {}
    for key, _ in FILTERS:
        if keys is not None and key not in keys:
            continue
        ekf = EKF(cfg, cams, key)
        T, TA, X, P, TR = [], [], [], [], []
        for fr in frames:
            ekf.step(fr)
            if ekf.initialised():
                T.append(fr.t); TA.append(fr.t_arr); X.append(ekf.x.copy()); P.append(ekf.P.copy())
                TR.append(ekf.tracking())
        if not T:
            continue
        r = dict(t=np.array(T), t_arr=np.array(TA), x=np.array(X), P=np.array(P), tracked=np.array(TR),
                 n_frames=len(frames), blur=np.array([f.blur_px for f in frames if f.uv is not None]),
                 nis=np.array(ekf.nis, dtype=float).reshape(-1, 4), upd=ekf.n_upd, rej=ekf.n_rej, reinit=ekf.n_reinit)
        if ekf.est_ext:  # true correction that would make R_wc_est exact
            r["ext_true"] = np.array([cv2.Rodrigues(c.R_wc @ c.R_wc_est.T)[0].ravel() for c in cams])
        evaluate(cfg, r)
        results[key] = r
    return cams, frames, results


def evaluate(cfg: Config, r: dict):
    """Fill in error signals and scalar metrics for one filter run."""
    tru = [truth(cfg, t) for t in r["t"]]
    p_t = np.array([a[0] for a in tru])
    v_t = np.array([a[1] for a in tru])
    rpy_t = np.array([rpy_from_R(a[2]) for a in tru])
    r["p_true"], r["v_true"] = p_t, v_t
    r["err"] = r["x"][:, IP] - p_t
    r["verr"] = r["x"][:, IV] - v_t
    rpy_e = np.array([rpy_from_R(attitude_from_acc(x[IACC], x[IYAW])) for x in r["x"]])
    r["aerr"] = wrap(rpy_e - rpy_t)
    Pp = r["P"][:, IP, IP]
    r["nees"] = np.einsum("ni,nij,nj->n", r["err"], np.linalg.inv(Pp), r["err"])  # full 3x3
    m = r["tracked"]
    e3 = np.linalg.norm(r["err"], axis=1)
    r["e3"] = e3
    # --- real-time output (what the controller gets): the estimate exists only
    # at t_arr (+ re-order buffer). Compensated = predict state forward by the
    # delay with the CA model; naive = publish the stale estimate as "now".
    t_out = r["t_arr"] + cfg.reorder_s
    L = (t_out - r["t"])[:, None]
    p_now = np.array([truth(cfg, t)[0] for t in t_out])
    p_comp = r["x"][:, IP] + r["x"][:, IV] * L + 0.5 * r["x"][:, IACC] * L**2
    r["rt_err_comp"] = np.linalg.norm(p_comp - p_now, axis=1)
    r["rt_err_naive"] = np.linalg.norm(r["x"][:, IP] - p_now, axis=1)
    m = m & (r["t"] > cfg.warmup_s)  # ignore the start-up transient in the statistics
    r["tracked_eval"] = m
    tm = m if m.any() else np.ones_like(m)
    r["metrics"] = dict(
        availability=float(r["tracked"].sum() / max(1, r["n_frames"])),
        rt_rmse_comp=float(np.sqrt(np.mean(r["rt_err_comp"][tm] ** 2))),
        rt_rmse_naive=float(np.sqrt(np.mean(r["rt_err_naive"][tm] ** 2))),
        pos_rmse=float(np.sqrt(np.mean(e3[tm] ** 2))),
        pos_axis_rmse=np.sqrt(np.mean(r["err"][tm] ** 2, axis=0)),
        pos_p95=float(np.percentile(e3[tm], 95)),
        pos_max=float(e3[tm].max()),
        vel_rmse=float(np.sqrt(np.mean(np.sum(r["verr"][tm] ** 2, 1)))),
        rp_rmse_deg=float(np.degrees(np.sqrt(np.mean(r["aerr"][tm, :2] ** 2)))),
        yaw_rmse_deg=float(np.degrees(np.sqrt(np.mean(r["aerr"][tm, 2] ** 2)))),
        nees=float(np.mean(r["nees"][tm])),
        nis_norm=float(np.mean(r["nis"][r["nis"][:, 3] > 0, 1] / r["nis"][r["nis"][:, 3] > 0, 2])) if len(r["nis"]) else float("nan"),
        reject_rate=r["rej"] / max(1, r["upd"] + r["rej"]),
        reinit=r["reinit"],
    )


def cams_visible_timeline(cfg, cams, ts):
    cb = marker_corners_body(cfg)
    out = []
    for t in ts:
        p, _, R = truth(cfg, t)
        out.append(sum(visible(cfg, c, p, R, cb)[0] for c in cams))
    return np.array(out)


def print_metrics(results):
    hdr = ("filter", "avail", "pos RMSE", "x", "y", "z", "p95", "max", "vel RMSE", "r/p RMSE", "yaw RMSE",
           "NEES(3)", "NIS/dof", "gate rej")
    print("\n" + "{:28s} {:>6s} {:>9s} {:>7s} {:>7s} {:>7s} {:>7s} {:>7s} {:>9s} {:>9s} {:>9s} {:>8s} {:>8s} {:>8s}".format(*hdr))
    for key, label in FILTERS:
        if key not in results:
            continue
        m = results[key]["metrics"]
        ax = 1e3 * m["pos_axis_rmse"]
        print("{:28s} {:5.1f}% {:7.1f}mm {:5.1f}mm {:5.1f}mm {:5.1f}mm {:5.1f}mm {:5.0f}mm {:6.3f}m/s {:7.2f}° {:8.2f}° {:8.2f} {:8.2f} {:7.1f}%".format(
            label, 100 * m["availability"], 1e3 * m["pos_rmse"], *ax, 1e3 * m["pos_p95"], 1e3 * m["pos_max"],
            m["vel_rmse"], m["rp_rmse_deg"], m["yaw_rmse_deg"], m["nees"], m["nis_norm"], 100 * m["reject_rate"]))
    print("  (statistics over 'tracking' samples after the first %.0f s; consistent filter: NEES ~ 3, NIS/dof ~ 1)" % Config.warmup_s)


# ==========================================================================
# Orientation study (stationary + moving): why the cameras are mounted the way they are
# ==========================================================================
# Previous design: the brief's wall cameras at the top centre of the two facing walls, pitched 65 deg down.
# It is weak on the floor: a 5 cm marker 4.2 - 5.7 m from the nearest wall camera is 11 - 17 px, and seen at a grazing
# angle. With the ~16 px (2.7 px per cell) the Gazebo detector needs, only 39% of the floor is covered (0% of the
# take-off grid of 10 drones); in Gazebo the drones still start but with 2 - 3x the error and a 80 mm bias on the floor.
# New design: ceiling cameras 0.5 m either side of the centre, long image axis along x, 5 deg outward from nadir:
# they look straight down (range 4 m on the floor, no foreshortening) over the whole take-off area.
ORIENT_SETUPS = [
    ("wall, 65 deg down (previous)", dict(layout="wall", angle="65")),
    ("ceiling, nadir +5 deg out (new)", dict(layout="ceiling", angle="5", ceil_frac=0.4, ceil_long_axis="x")),
]
FLOOR_Z = 0.05  # marker height of a drone standing on the floor: body origin 9 mm + 32 mm marker offset ~ 4 cm


def _setup(cfg: Config, spec: dict, **extra) -> Config:
    return dataclasses.replace(cfg, **spec, **extra)


def _count_map(cfg: Config, cams, z, lim=2.0, n=21):
    cb = marker_corners_body(cfg)
    xs = np.linspace(-lim, lim, n)
    out = np.zeros((n, n))
    for iy, y in enumerate(xs):
        for ix, x in enumerate(xs):
            p = np.array([x + cfg.b / 2, y + cfg.w / 2, z])
            out[iy, ix] = sum(visible(cfg, c, p, np.eye(3), cb)[0] for c in cams)
    return out


def orientation_coverage(cfg: Config, robust_px_per_cell: float):
    """Coverage maps (number of cameras that can see a level marker) of both setups on the floor and at 1 m."""
    rows = []
    for label, spec in ORIENT_SETUPS:
        row = dict(label=label, maps={})
        for tag, ppc in (("12 px", cfg.min_px_per_cell), ("%.0f px" % ((cfg.aruco_bits + 2) * robust_px_per_cell), robust_px_per_cell)):
            c = _setup(cfg, spec, min_px_per_cell=ppc)
            cams = make_cameras(c, angle_for(c, c.angle))
            for zt, z in (("floor", FLOOR_Z), ("1 m", 1.0)):
                row["maps"][(zt, tag)] = _count_map(c, cams, z)
        rows.append(row)
    return rows


def _stationary_grid(cfg, spec, z, seed, n=7, lim=2.0, duration=7.0):
    """Static drone at an n x n grid of positions: tracking fraction and error at each."""
    c0 = _setup(cfg, spec, duration=duration, warmup_s=3.0)
    angle = angle_for(c0, c0.angle)
    xs = np.linspace(-lim, lim, n)
    trk, err, jit = np.zeros((n, n)), np.full((n, n), np.nan), np.full((n, n), np.nan)
    for iy, y in enumerate(xs):
        for ix, x in enumerate(xs):
            c = dataclasses.replace(c0, static_pos=np.array([x + cfg.b / 2, y + cfg.w / 2, z]), static_yaw=0.3)
            _, _, res = simulate(c, angle, seed + 31 * ix + 7 * iy, keys=["tight_x"])
            if "tight_x" not in res:
                continue
            r = res["tight_x"]
            sel = r["t"] > c.warmup_s
            if not sel.any():
                continue
            trk[iy, ix] = r["tracked"][sel].mean()
            m = sel & r["tracked"]
            if m.sum() > 5:
                err[iy, ix] = 1e3 * np.linalg.norm(r["err"][m].mean(0))             # bias
                jit[iy, ix] = 1e3 * np.sqrt(np.mean(np.sum((r["x"][m][:, IP] - r["x"][m][:, IP].mean(0)) ** 2, 1)))  # scatter
    return xs, trk, err, jit


def orientation_moving(cfg: Config, seed: int):
    out = []
    for label, spec in ORIENT_SETUPS:
        c = _setup(cfg, spec, duration=60.0, seed=seed)
        angle = angle_for(c, c.angle)
        cams, frames, res = simulate(c, angle, seed, keys=["tight_x"])
        r = res.get("tight_x")
        seen = cams_visible_timeline(c, cams, r["t"]) if r is not None else None
        out.append((label, c, r, seen))
    return out


def plot_orientation(cfg, cov_rows, stat, moving, outdir):
    cmap3 = matplotlib.colors.ListedColormap(["#d6d6d6", "#eda100", "#1baf7a"])
    # ---- coverage maps
    tags = list(cov_rows[0]["maps"].keys())
    fig, ax = plt.subplots(len(cov_rows), len(tags), figsize=(3.3 * len(tags), 3.2 * len(cov_rows)), squeeze=False)
    for i, row in enumerate(cov_rows):
        for j, key in enumerate(tags):
            m = row["maps"][key]
            a = ax[i, j]
            a.imshow(m, origin="lower", extent=[-2, 2, -2, 2], cmap=cmap3, vmin=0, vmax=2)
            a.set_title("%s\n%s, detect >= %s: %.0f%% seen, %.0f%% by both" % (row["label"] if j == 0 else "", key[0], key[1],
                                                                              100 * (m >= 1).mean(), 100 * (m >= 2).mean()), fontsize=8)
            a.set_xlabel("x [m]"); a.set_ylabel("y [m]")
            a.add_patch(matplotlib.patches.Rectangle((-1.5, -1.0), 3.0, 2.0, fill=False, ls="--", ec="k", lw=0.8))
    fig.suptitle("Where a level 5 cm marker can be seen: grey none, orange one camera, green both  (dashed: take-off grid of 10 drones)", fontsize=10)
    fig.tight_layout(); fig.savefig(os.path.join(outdir, "fig_orientation_coverage.png"), dpi=130); plt.close(fig)

    # ---- stationary
    fig, ax = plt.subplots(len(stat), 4, figsize=(15, 3.6 * len(stat)), squeeze=False)
    for i, (label, g) in enumerate(stat.items()):
        for j, (zt, d) in enumerate(g.items()):
            xs, trk, err, jit = d
            for k, (name, M, cm, vmin, vmax) in enumerate((("tracked [%% of time]", 100 * trk, "RdYlGn", 0, 100),
                                                          ("position bias [mm]", err, "viridis_r", 0, 60))):
                a = ax[i, 2 * j + k]
                im = a.imshow(M, origin="lower", extent=[xs[0] - (xs[1] - xs[0]) / 2, xs[-1] + (xs[1] - xs[0]) / 2] * 2,
                              cmap=cm, vmin=vmin, vmax=vmax)
                plt.colorbar(im, ax=a, fraction=0.046)
                a.set_title("%s\n%s: %s" % (label if (j == 0 and k == 0) else "", zt, name % () if "%%" in name else name), fontsize=8)
                a.set_xlabel("x [m]"); a.set_ylabel("y [m]")
    fig.suptitle("Stationary drone (7 s each, 2 s of start-up ignored): tracked share and mean position error, on the floor and hovering at 1 m", fontsize=10)
    fig.tight_layout(); fig.savefig(os.path.join(outdir, "fig_orientation_stationary.png"), dpi=130); plt.close(fig)

    # ---- moving
    fig, ax = plt.subplots(3, len(moving), figsize=(7 * len(moving), 9), squeeze=False)
    for j, (label, c, r, seen) in enumerate(moving):
        t = r["t"]; e = 1e3 * r["e3"]
        a = ax[0, j]
        a.semilogy(t, np.maximum(e, 0.5), color=SERIES["tight_x"], lw=0.9)
        _shade_lost(a, t, r["tracked"])
        a.set_ylim(1, 1000); a.set_ylabel("3-D error [mm]"); a.set_title(label + ": error while flying (grey = not tracked)", fontsize=9)
        a.grid(alpha=0.3)
        a = ax[1, j]
        a.step(t, seen, color="#555555", lw=0.8); a.set_ylim(-0.1, 2.2); a.set_yticks([0, 1, 2])
        a.set_ylabel("cameras that see the marker"); a.set_xlabel("t [s]"); a.grid(alpha=0.3)
        a = ax[2, j]
        pt = r["p_true"] - np.array([c.b / 2, c.w / 2, 0])
        ok = r["tracked"]
        sc = a.scatter(pt[ok, 0], pt[ok, 1], c=e[ok], s=6, cmap="viridis_r", vmin=0, vmax=80)
        a.scatter(pt[~ok, 0], pt[~ok, 1], c="red", s=8, marker="x", label="not tracked")
        plt.colorbar(sc, ax=a, fraction=0.046, label="error [mm]")
        a.set_aspect("equal"); a.set_xlabel("x [m]"); a.set_ylabel("y [m]"); a.legend(fontsize=7)
        m = r["metrics"]
        a.set_title("flight path: availability %.0f%%, RMSE %.0f mm, p95 %.0f mm" % (100 * m["availability"], 1e3 * m["pos_rmse"], 1e3 * m["pos_p95"]), fontsize=9)
    fig.tight_layout(); fig.savefig(os.path.join(outdir, "fig_orientation_moving.png"), dpi=130); plt.close(fig)


def run_orientation(cfg: Config, seeds: int, robust_px_per_cell: float = 2.7):
    """Compare the previous wall layout with the new ceiling layout: coverage, stationary, moving.
    Everything uses the robust detection limit (2.7 px per cell = 16 px edge), what Gazebo showed the detector needs."""
    rc = dataclasses.replace(cfg, min_px_per_cell=robust_px_per_cell, marker_size=cfg.marker_size)
    outdir = cfg.outdir
    print("Orientation study, detection limit %.1f px (%.1f px per cell), marker %.0f mm" % (
        rc.min_marker_px, robust_px_per_cell, 1e3 * rc.marker_size))
    cov = orientation_coverage(dataclasses.replace(cfg, min_px_per_cell=min(cfg.min_px_per_cell, 2.0)), robust_px_per_cell)
    for row in cov:
        for (zt, tag), m in row["maps"].items():
            print("  %-34s %-5s detect>=%s: seen %3.0f%%  by both %3.0f%%" % (row["label"], zt, tag, 100 * (m >= 1).mean(), 100 * (m >= 2).mean()))
    stat = {}
    for label, spec in ORIENT_SETUPS:
        stat[label] = {}
        for zt, z in (("floor", FLOOR_Z), ("hover 1 m", 1.0)):
            print("  stationary grid: %s, %s ..." % (label, zt), flush=True)
            stat[label][zt] = _stationary_grid(rc, spec, z, cfg.seed)
            xs, trk, err, jit = stat[label][zt]
            ok = ~np.isnan(trk)
            ctr = (np.abs(xs[None, :]) <= 1.5) & (np.abs(xs[:, None]) <= 1.0)       # take-off grid of 10 drones
            print("     tracked >= 90%% of the time at %3.0f%% of the positions (take-off grid: %3.0f%%); median bias %.1f mm, scatter %.1f mm" % (
                100 * np.mean(trk[ok] >= 0.9), 100 * np.mean(trk[ctr] >= 0.9), np.nanmedian(err), np.nanmedian(jit)))
    moving = orientation_moving(rc, cfg.seed)
    for label, c, r, seen in moving:
        m = r["metrics"]
        print("  moving, %-34s availability %.1f%%  RMSE %.1f mm  p95 %.1f mm  real-time %.1f mm" % (
            label, 100 * m["availability"], 1e3 * m["pos_rmse"], 1e3 * m["pos_p95"], 1e3 * m["rt_rmse_comp"]))
    if HAVE_MPL:
        plot_orientation(rc, cov, stat, moving, outdir)
        print("plots in", outdir)
    # text summary
    with open(os.path.join(outdir, "orientation_summary.txt"), "w") as f:
        f.write("Orientation study, detection limit %.1f px, marker %.0f mm\n" % (rc.min_marker_px, 1e3 * rc.marker_size))
        for row in cov:
            for (zt, tag), m in row["maps"].items():
                f.write("coverage %-34s %-5s detect>=%s: seen %3.0f%% by both %3.0f%%\n" % (row["label"], zt, tag, 100 * (m >= 1).mean(), 100 * (m >= 2).mean()))
        for label, d in stat.items():
            for zt, (xs, trk, err, jit) in d.items():
                ok = ~np.isnan(trk)
                f.write("stationary %-34s %-9s tracked>=90%% at %3.0f%% of positions, median bias %.1f mm scatter %.1f mm\n" % (
                    label, zt, 100 * np.mean(trk[ok] >= 0.9), np.nanmedian(err), np.nanmedian(jit)))
        for label, c, r, seen in moving:
            m = r["metrics"]
            f.write("moving %-34s availability %.1f%% RMSE %.1f mm p95 %.1f mm real-time %.1f mm\n" % (
                label, 100 * m["availability"], 1e3 * m["pos_rmse"], 1e3 * m["pos_p95"], 1e3 * m["rt_rmse_comp"]))


def run(cfg: Config, mc_runs: int = 0):
    getattr(cv2.aruco, cfg.aruco_dict)  # fail early on a typo in the dictionary name
    print(f"Marker {cfg.aruco_dict}: {cfg.marker_size * 100:.1f} cm, {cfg.aruco_bits + 2} cells across, "
          f"min detectable edge {cfg.min_marker_px:.1f} px")
    print(f"Room b={cfg.b} w={cfg.w} h={cfg.h} m | {cfg.img_w}x{cfg.img_h} HFOV {cfg.hfov_deg:.0f}° "
          f"VFOV {math.degrees(cfg.vfov):.1f}° | fx={cfg.fx:.0f}px | marker {cfg.marker_size * 100:.0f} cm | "
          f"σ_px {cfg.sigma_px}")
    study = design_study(cfg)
    angle = angle_for(cfg, cfg.angle)
    print(f"\nSimulating layout '{cfg.layout}', angle {math.degrees(angle):.1f}° ({cfg.angle}), seed {cfg.seed}")
    rng0 = np.random.default_rng(cfg.seed)
    frames0 = simulate_measurements(cfg, make_cameras(cfg, angle, rng0), rng0)
    n_det = sum(f.uv is not None for f in frames0)
    print(f"Frames: {len(frames0)}   detections: {n_det} ({100 * n_det / len(frames0):.1f}%)")
    if n_det < 0.05 * len(frames0):
        print("\nToo few detections to run the filters: the marker is too small in the image for this camera /"
              f" geometry (needs >= {cfg.min_marker_px:.0f} px edge). Use a larger marker, a longer focal length"
              " (narrower FOV / higher resolution) or bring the cameras closer.")
        write_summary(cfg, angle, study, None, None)
        return None
    cams, frames, results = simulate(cfg, angle, cfg.seed)
    print_metrics(results)

    cams_seen = cams_visible_timeline(cfg, cams, results[BEST]["t"])
    r = results[BEST]
    for n in (0, 1, 2):
        sel = (cams_seen == n) & r["tracked"]
        if sel.any():
            print(f"  TIGHT+X while {n} camera(s) can see the marker ({100 * (cams_seen == n).mean():4.1f}% of time): "
                  f"pos RMSE {1e3 * np.sqrt(np.mean(r['e3'][sel] ** 2)):.1f} mm")

    rx = results[BEST]
    est = rx["x"][-1, NX:].reshape(-1, 3)
    for ci, c in enumerate(cams):
        print(f"  {c.name} extrinsic rotation error: true {np.degrees(np.linalg.norm(rx['ext_true'][ci])):.3f}°, "
              f"after online correction {np.degrees(np.linalg.norm(rx['ext_true'][ci] - est[ci])):.3f}°")

    m = rx["metrics"]
    print(f"\nReal-time output (latency {cfg.latency_s * 1e3:.0f} ms + {cfg.reorder_s * 1e3:.0f} ms re-order buffer), TIGHT+X:")
    print(f"  stale estimate published as 'now': RMSE {1e3 * m['rt_rmse_naive']:.1f} mm")
    print(f"  predicted forward to 'now'       : RMSE {1e3 * m['rt_rmse_comp']:.1f} mm")
    if len(rx["blur"]):
        print(f"  motion blur over {cfg.exposure_s * 1e3:.0f} ms exposure: median {np.median(rx['blur']):.2f} px, "
              f"p95 {np.percentile(rx['blur'], 95):.2f} px")

    abl = run_ablation(cfg, angle) if cfg.ablation else None

    mc = None
    if mc_runs > 0:
        print(f"\nMonte-Carlo: {mc_runs} runs (new noise + new calibration error each run)")
        mc = {k: [] for k, _ in FILTERS}
        for i in range(mc_runs):
            _, _, res = simulate(cfg, angle, cfg.seed + 1000 + i)
            for k, _ in FILTERS:
                mc[k].append(res[k]["metrics"])
            print(f"  run {i + 1}/{mc_runs}: " + "  ".join(f"{k} {1e3 * res[k]['metrics']['pos_rmse']:.1f}mm" for k, _ in FILTERS))
        for k, label in FILTERS:
            v = np.array([m["pos_rmse"] for m in mc[k]]) * 1e3
            n = np.array([m["nees"] for m in mc[k]])
            print(f"  {label:28s} pos RMSE {v.mean():6.1f} ± {v.std():5.1f} mm   NEES {n.mean():7.2f}")

    write_summary(cfg, angle, study, results, mc, abl)
    if cfg.plots and HAVE_MPL:
        make_plots(cfg, cams, angle, study, results, cams_seen, mc, abl)
    elif cfg.plots:
        print("\n(matplotlib not importable - skipping plots)")
    return results


ABLATIONS = [
    ("baseline", {}),
    ("no rolling-shutter row stamp", dict(rs_stamp=False)),
    ("auto exposure (20 ms)", dict(exposure_s=0.020)),
    ("corner noise 1.0 px", dict(sigma_px=1.0)),
    ("extrinsic error 0.5°", dict(calib_rot_deg=0.5, calib_trans_m=0.01)),
    ("latency 200 ms", dict(latency_s=0.200)),
    ("2x faster flight", dict(speed_scale=2.0)),
    ("no lever arm in model", dict(_model_dz=0.0)),
]


def run_ablation(cfg: Config, angle: float):
    """TIGHT+X under one changed assumption at a time (same seed)."""
    print("\nAblation (TIGHT+X, one change at a time, same seed):")
    out = []
    for name, kw in ABLATIONS:
        kw = dict(kw)
        model_dz = kw.pop("_model_dz", None)
        c = dataclasses.replace(cfg, **kw)
        if model_dz is not None:  # truth keeps the offset, the filter model ignores it
            c = dataclasses.replace(c, model_dz_override=model_dz)
        _, _, res = simulate(c, angle, cfg.seed, keys=[BEST])
        if BEST not in res:
            print(f"  {name:32s} no track")
            continue
        m = res[BEST]["metrics"]
        out.append((name, m))
        print(f"  {name:32s} pos RMSE {1e3 * m['pos_rmse']:6.1f} mm   p95 {1e3 * m['pos_p95']:6.1f} mm   "
              f"real-time RMSE {1e3 * m['rt_rmse_comp']:6.1f} mm   avail {100 * m['availability']:5.1f}%   NEES {m['nees']:6.2f}")
    return out


STUDY_LAYOUTS = [("wall", "x", "wall (brief)"), ("ceiling", "x", "ceiling, long axis x"),
                 ("ceiling", "y", "ceiling, long axis y")]
STUDY_MARKERS = [0.03, 0.04, 0.05]


def run_study(cfg: Config, seeds: int):
    """Marker size x camera layout x seeds -> statistics + fig_study.png."""
    print(f"Design study: markers {STUDY_MARKERS} m x {len(STUDY_LAYOUTS)} layouts x {seeds} seeds, "
          f"{cfg.duration:.0f} s flights, filters TIGHT+X and LOOSE-J")
    rows = []
    for ms in STUDY_MARKERS:
        for layout, axis, label in STUDY_LAYOUTS:
            c = dataclasses.replace(cfg, marker_size=ms, layout=layout, ceil_long_axis=axis)
            th = angle_for(c, "optimal", layout)
            one, two = coverage(c, th, layout)
            for k in range(seeds):
                _, _, res = simulate(c, th, cfg.seed + 100 * k, keys=[BEST, "loose_jac"])
                row = dict(marker_cm=ms * 100, layout=label, angle_deg=math.degrees(th), seed=cfg.seed + 100 * k,
                           cov1=one, cov2=two)
                for key in (BEST, "loose_jac"):
                    m = res[key]["metrics"] if key in res else None
                    ok = m is not None and m["availability"] > 0.05
                    row[f"{key}_avail"] = m["availability"] if m else 0.0
                    row[f"{key}_rmse"] = m["pos_rmse"] if ok else float("nan")
                    row[f"{key}_p95"] = m["pos_p95"] if ok else float("nan")
                    row[f"{key}_yaw"] = m["yaw_rmse_deg"] if ok else float("nan")
                    row[f"{key}_nees"] = m["nees"] if ok else float("nan")
                    row[f"{key}_rt"] = m["rt_rmse_comp"] if ok else float("nan")
                rows.append(row)
                print(f"  {ms * 100:.0f} cm  {label:22s} {math.degrees(th):5.1f}°  cov {one * 100:3.0f}/{two * 100:3.0f}%  "
                      f"seed {row['seed']}: TIGHT+X avail {100 * row[BEST + '_avail']:5.1f}% RMSE {1e3 * row[BEST + '_rmse']:6.1f} mm | "
                      f"LOOSE-J RMSE {1e3 * row['loose_jac_rmse']:6.1f} mm", flush=True)
    path = os.path.join(cfg.outdir, "study_results.csv")
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"\nStudy table written to {path}")
    # aggregate
    print("\n{:>6s} {:24s} {:>7s} {:>7s} {:>9s} {:>14s} {:>12s} {:>14s}".format(
        "marker", "layout", "cov>=1", "cov=2", "avail", "TIGHT+X RMSE", "TIGHT+X p95", "LOOSE-J RMSE"))
    for ms in STUDY_MARKERS:
        for _, _, label in STUDY_LAYOUTS:
            g = [r for r in rows if r["marker_cm"] == ms * 100 and r["layout"] == label]
            f_ = lambda k: np.nanmean([r[k] for r in g]) if np.any(np.isfinite([r[k] for r in g])) else float("nan")
            print("{:5.0f}cm {:24s} {:6.0f}% {:6.0f}% {:8.1f}% {:11.1f} mm {:9.1f} mm {:11.1f} mm".format(
                ms * 100, label, 100 * g[0]["cov1"], 100 * g[0]["cov2"], 100 * f_(BEST + "_avail"),
                1e3 * f_(BEST + "_rmse"), 1e3 * f_(BEST + "_p95"), 1e3 * f_("loose_jac_rmse")))
    if cfg.plots and HAVE_MPL:
        plot_study(cfg, rows)
        plot_detect_sensitivity(cfg)
    return rows


def write_summary(cfg, angle, study, results, mc, abl=None):
    path = os.path.join(cfg.outdir, "results_summary.txt")
    with open(path, "w") as f:
        f.write(f"layout={cfg.layout} angle={math.degrees(angle):.1f}deg seed={cfg.seed} duration={cfg.duration}s\n")
        f.write(f"room b={cfg.b} w={cfg.w} h={cfg.h}; marker={cfg.marker_size} m; sigma_px={cfg.sigma_px}\n\n")
        for label, (_, th, one, two) in study.items():
            f.write(f"coverage {label:20s} angle={math.degrees(th):5.1f}  >=1 cam {one:.3f}  both {two:.3f}\n")
        f.write("\n")
        if results is None:
            f.write("no filter run: too few detections\n")
            return
        for k, label in FILTERS:
            if k not in results:
                continue
            m = results[k]["metrics"]
            f.write(f"{label}\n")
            for name, val in m.items():
                f.write(f"  {name:14s} {np.round(val, 5)}\n")
        if abl:
            f.write("\nAblation (TIGHT+X)\n")
            for name, m in abl:
                f.write(f"  {name:32s} pos_rmse {m['pos_rmse']:.4f}  p95 {m['pos_p95']:.4f}  rt_rmse {m['rt_rmse_comp']:.4f}"
                        f"  avail {m['availability']:.3f}  nees {m['nees']:.2f}\n")
        if mc:
            f.write("\nMonte-Carlo pos RMSE [m] per run\n")
            for k, label in FILTERS:
                f.write(f"  {k:12s} " + " ".join(f"{m['pos_rmse']:.4f}" for m in mc[k]) + "\n")
    print(f"\nSummary written to {path}")


# --------------------------------------------------------------------------
# Plots
# --------------------------------------------------------------------------
INK, INK2, GRID, MUTED = "#0b0b0b", "#52514e", "#e4e3df", "#9a9893"
SERIES = {"tight_x": "#2a78d6", "tight": "#eb6834", "loose_jac": "#1baf7a", "loose_fixed": "#eda100"}


def _style(ax, grid=True):
    if grid:
        ax.grid(True, color=GRID, lw=0.8)
    else:
        ax.grid(False)
    ax.set_axisbelow(True)
    for s_ in ("top", "right"):
        ax.spines[s_].set_visible(False)
    for s_ in ("left", "bottom"):
        ax.spines[s_].set_color(INK2)
    ax.tick_params(colors=INK2, labelsize=8)


def _shade_lost(ax, t, tracked):
    """Grey bands where the filter is coasting (no accepted update recently)."""
    lost = ~tracked
    if not lost.any():
        return
    edges = np.flatnonzero(np.diff(np.r_[0, lost.astype(int), 0]))
    for a, b_ in zip(edges[::2], edges[1::2]):
        ax.axvspan(t[a], t[min(b_, len(t) - 1)], color="#ecebe7", lw=0, zorder=0)


def chi2_pdf(x, k):
    return x ** (k / 2 - 1) * np.exp(-x / 2) / (2 ** (k / 2) * math.gamma(k / 2))


def make_plots(cfg, cams, angle, study, results, cams_seen, mc, abl=None):
    plt.rcParams.update({"font.size": 9, "axes.titlesize": 10, "axes.titleweight": "bold",
                         "axes.titlelocation": "left", "axes.labelcolor": INK2, "text.color": INK})
    out = cfg.outdir
    written = []

    def save(fig, name, **kw):
        fig.savefig(os.path.join(out, name), dpi=130, **kw)
        plt.close(fig)
        written.append(name)

    rT = results[BEST]
    t = rT["t"]

    # 1) position / attitude error vs time --------------------------------
    fig, axs = plt.subplots(6, 1, figsize=(11, 13), sharex=True, gridspec_kw=dict(height_ratios=[1, 1, 1, 1, 1, 0.45]))
    for i, axis in enumerate("xyz"):
        ax = axs[i]
        _shade_lost(ax, t, rT["tracked"])
        for key, _ in FILTERS[::-1]:
            r = results[key]
            ax.plot(r["t"], 1e3 * r["err"][:, i], color=SERIES[key], lw=1.1 if key == BEST else 0.6,
                    alpha=1.0 if key == BEST else 0.55, label=LABEL[key], zorder=3 if key == BEST else 2)
        s3 = 3e3 * np.sqrt(rT["P"][:, i, i])
        ax.plot(t, s3, color=SERIES[BEST], lw=0.8, ls="--", label="TIGHT+X ±3σ")
        ax.plot(t, -s3, color=SERIES[BEST], lw=0.8, ls="--")
        ax.set_ylabel(f"{axis} error [mm]")
        ax.set_ylim(-120, 120)
        _style(ax)
    axs[0].legend(loc="upper right", ncol=4, fontsize=8, frameon=False)
    axs[0].set_title("Position error vs truth - grey bands: TIGHT+X coasting (no camera)")
    win = int(cfg.cam_rate * 2)  # ~1 s of samples (two cameras)

    def rolling_rms(v):
        return np.sqrt(np.convolve(v**2, np.ones(win) / win, "same"))

    for j, (ax, name) in enumerate([(axs[3], "tilt err, 1 s RMS [deg]"), (axs[4], "yaw err, 1 s RMS [deg]")]):
        _shade_lost(ax, t, rT["tracked"])
        for key, _ in FILTERS[::-1]:
            r = results[key]
            y = np.linalg.norm(r["aerr"][:, :2], axis=1) if j == 0 else r["aerr"][:, 2]
            ax.plot(r["t"], np.degrees(rolling_rms(y)), color=SERIES[key], lw=1.4 if key == BEST else 1.0)
        if j == 1:
            ax.plot(t, np.degrees(np.sqrt(rT["P"][:, IYAW, IYAW])), color=SERIES[BEST], lw=0.8, ls="--",
                    label="TIGHT+X reported 1σ")
            ax.legend(frameon=False, fontsize=8, loc="upper right")
        ax.set_ylabel(name)
        ax.set_yscale("log")
        ax.set_ylim(0.1, 30)
        _style(ax)
    ax = axs[5]
    ax.fill_between(t, 0, cams_seen, step="post", color=MUTED, lw=0)
    ax.set_yticks([0, 1, 2])
    ax.set_ylabel("cams seeing")
    ax.set_xlabel("time [s]")
    _style(ax)
    fig.tight_layout()
    save(fig, "fig_errors.png")

    # 2) velocity error ----------------------------------------------------
    fig, axs = plt.subplots(3, 1, figsize=(11, 6.5), sharex=True)
    for i, axis in enumerate("xyz"):
        ax = axs[i]
        _shade_lost(ax, t, rT["tracked"])
        for key, _ in FILTERS[::-1]:
            r = results[key]
            ax.plot(r["t"], r["verr"][:, i], color=SERIES[key], lw=0.9 if key == BEST else 0.7, label=LABEL[key])
        s3 = 3 * np.sqrt(rT["P"][:, 3 + i, 3 + i])
        ax.plot(t, s3, color=SERIES[BEST], lw=0.8, ls="--", label="TIGHT+X ±3σ")
        ax.plot(t, -s3, color=SERIES[BEST], lw=0.8, ls="--")
        ax.set_ylabel(f"v{axis} err [m/s]")
        ax.set_ylim(-0.6, 0.6)
        _style(ax)
    axs[0].legend(loc="upper right", ncol=4, fontsize=8, frameon=False)
    axs[0].set_title("Velocity error vs truth (odometry twist)")
    axs[-1].set_xlabel("time [s]")
    fig.tight_layout()
    save(fig, "fig_velocity.png")

    # 3) consistency: NEES over time + NIS histograms ---------------------
    fig = plt.figure(figsize=(12, 7.5))
    gs = fig.add_gridspec(2, len(FILTERS))
    ax = fig.add_subplot(gs[0, :])
    win = 60
    lo, hi = 3 - 1.96 * math.sqrt(6 / win), 3 + 1.96 * math.sqrt(6 / win)
    ax.axhspan(lo, hi, color="#ecebe7", lw=0, label=f"95% band for {win}-sample mean (χ², 3 dof)")
    ax.axhline(3, color=INK2, lw=0.8)
    for key, _ in FILTERS[::-1]:
        r = results[key]
        nees = np.where(r["tracked"], r["nees"], np.nan)
        k = np.ones(win) / win
        sm = np.convolve(np.nan_to_num(nees, nan=0.0), k, "same") / np.maximum(np.convolve(~np.isnan(nees), k, "same"), 1e-9)
        sm[np.isnan(nees)] = np.nan
        ax.plot(r["t"], sm, color=SERIES[key], lw=1.0, label=LABEL[key])
    ax.set_yscale("log")
    ax.set_ylabel("position NEES (moving mean)")
    ax.set_xlabel("time [s]")
    ax.set_title("Filter consistency: NEES ≈ 3 means the reported covariance matches the actual error")
    ax.legend(frameon=False, fontsize=8, ncol=4, loc="upper right")
    _style(ax)
    for j, (key, _) in enumerate(FILTERS):
        ax = fig.add_subplot(gs[1, j])
        nis = results[key]["nis"]
        if len(nis):
            dof = int(nis[0, 2])
            vals = nis[:, 1]
            cap = 3 * CHI2_999[dof]
            ax.hist(np.clip(vals, 0, cap), bins=60, range=(0, cap), density=True, color=SERIES[key], alpha=0.85,
                    edgecolor="white", linewidth=0.5)
            xx = np.linspace(0.01, cap, 300)
            ax.plot(xx, chi2_pdf(xx, dof), color=INK, lw=1.2, label=f"χ² pdf, {dof} dof")
            ax.axvline(CHI2_999[dof], color=INK2, ls="--", lw=0.8, label="99.9% gate")
            ax.set_title(f"NIS - {LABEL[key].split(' (')[0]}  (mean/dof {np.mean(vals) / dof:.2f})")
            ax.legend(frameon=False, fontsize=7)
        ax.set_xlabel("NIS (clipped)")
        _style(ax)
    fig.tight_layout()
    save(fig, "fig_consistency.png")

    # 4) error statistics: CDF, by #cameras, by altitude -----------------
    fig, axs = plt.subplots(1, 3, figsize=(15, 4.4))
    ax = axs[0]
    for key, _ in FILTERS:
        r = results[key]
        e = np.sort(r["e3"][r["tracked"]]) * 1e3
        ax.plot(e, np.linspace(0, 1, len(e)), color=SERIES[key], lw=1.6, label=LABEL[key])
    ax.set_xscale("log")
    ax.set_xlabel("3-D position error [mm]")
    ax.set_ylabel("fraction of tracked samples")
    ax.set_title("Error CDF")
    ax.legend(frameon=False, fontsize=8, loc="lower right")
    _style(ax)
    ax = axs[1]
    width = 0.8 / len(FILTERS)
    for j, (key, _) in enumerate(FILTERS):
        r = results[key]
        cs = cams_visible_timeline(cfg, cams, r["t"]) if key != BEST else cams_seen
        vals = []
        for n in (0, 1, 2):
            sel = (cs == n) & r["tracked"]
            vals.append(1e3 * np.sqrt(np.mean(r["e3"][sel] ** 2)) if sel.any() else 0)
        ax.bar(np.arange(3) + (j - (len(FILTERS) - 1) / 2) * width, vals, width * 0.92, color=SERIES[key], label=LABEL[key])
    ax.set_xticks([0, 1, 2], ["0 (coasting)", "1 camera", "2 cameras"])
    ax.set_ylabel("position RMSE [mm]")
    ax.set_title("RMSE by number of cameras seeing the marker")
    ax.legend(frameon=False, fontsize=8)
    _style(ax)
    ax.grid(axis="x", visible=False)
    ax = axs[2]
    bins = np.linspace(0.2, cfg.z_max_flight, 9)
    centres = 0.5 * (bins[1:] + bins[:-1])
    for key, _ in FILTERS:
        r = results[key]
        z = r["p_true"][:, 2]
        vals = [1e3 * np.sqrt(np.mean(r["e3"][(z >= a) & (z < b_) & r["tracked"]] ** 2))
                if ((z >= a) & (z < b_) & r["tracked"]).sum() > 20 else np.nan for a, b_ in zip(bins[:-1], bins[1:])]
        ax.plot(centres, vals, color=SERIES[key], lw=2, marker="o", ms=5, label=LABEL[key])
    ax.set_xlabel("true altitude z [m]")
    ax.set_ylabel("position RMSE [mm]")
    ax.set_title("RMSE vs altitude")
    _style(ax)
    fig.tight_layout()
    save(fig, "fig_error_stats.png")

    # 4b) online extrinsic estimation -----------------------------------
    rx = results[BEST]
    fig, axs = plt.subplots(1, len(cams), figsize=(12, 3.6), sharey=True)
    comp_colors = ["#2a78d6", "#eb6834", "#1baf7a"]
    for ci, ax in enumerate(np.atleast_1d(axs)):
        sl = iext(ci)
        for k in range(3):
            est_k = np.degrees(rx["x"][:, sl][:, k])
            sd = 3 * np.degrees(np.sqrt(rx["P"][:, sl, sl][:, k, k]))
            ax.plot(rx["t"], est_k, color=comp_colors[k], lw=1.2, label=f"δθ_{'xyz'[k]} estimate")
            ax.fill_between(rx["t"], est_k - sd, est_k + sd, color=comp_colors[k], alpha=0.12, lw=0)
            ax.axhline(np.degrees(rx["ext_true"][ci, k]), color=comp_colors[k], ls="--", lw=0.9)
        ax.set_title(f"{cams[ci].name}: rotation correction (dashed = true calib error, band = ±3σ)")
        ax.set_xlabel("time [s]")
        _style(ax)
    np.atleast_1d(axs)[0].set_ylabel("deg")
    np.atleast_1d(axs)[0].legend(frameon=False, fontsize=8)
    fig.tight_layout()
    save(fig, "fig_extrinsics.png")

    # 5) trajectory ------------------------------------------------------
    fig, axs = plt.subplots(1, 2, figsize=(12, 5))
    tt = np.linspace(0, cfg.duration, 3000)
    P = np.array([truth(cfg, x)[0] for x in tt])
    est = np.where(rT["tracked"][:, None], rT["x"][:, IP], np.nan)
    for ax, (i, j, li, lj) in zip(axs, [(1, 0, "y [m]", "x [m]"), (1, 2, "y [m]", "z [m]")]):
        ax.plot(P[:, i], P[:, j], color=MUTED, lw=2.4, label="truth")
        ax.plot(est[:, i], est[:, j], color=SERIES[BEST], lw=0.8, label="TIGHT+X estimate (tracking)")
        for c in cams:
            ax.plot(c.c[i], c.c[j], marker="s", ms=9, color=INK)
            ax.annotate(c.name, (c.c[i], c.c[j]), textcoords="offset points", xytext=(6, -12), color=INK2)
        ax.set_xlabel(li)
        ax.set_ylabel(lj)
        ax.set_aspect("equal")
        _style(ax)
    axs[0].set_xlim(0, cfg.w); axs[0].set_ylim(0, cfg.b)
    axs[1].set_xlim(0, cfg.w); axs[1].set_ylim(0, cfg.h + 0.1)
    axs[0].set_title("Top view")
    axs[1].set_title("Side view (x collapsed)")
    axs[0].legend(frameon=False, loc="upper right", fontsize=8)
    fig.tight_layout()
    save(fig, "fig_trajectory.png")

    # 6) coverage per layout: side slice (x=b/2) and top slice (z=z_nom) --
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Patch

    cb = marker_corners_body(cfg)
    cmap = ListedColormap(["#f0efec", "#a9c9ef", "#2a78d6"])
    keys = list(study)
    fig, axs = plt.subplots(2, len(keys), figsize=(4 * len(keys), 7))
    ys = np.linspace(0.02, cfg.w - 0.02, 120)
    zs = np.linspace(0.0, cfg.h - 0.05, 60)
    xs = np.linspace(0.02, cfg.b - 0.02, 100)
    for col, label in enumerate(keys):
        layout, th, one, two = study[label]
        cs = make_cameras(cfg, th, layout=layout)
        g1 = np.array([[sum(visible(cfg, c, np.array([cfg.b / 2, y, z]), np.eye(3), cb)[0] for c in cs) for y in ys] for z in zs])
        g2 = np.array([[sum(visible(cfg, c, np.array([x, y, cfg.z_nominal]), np.eye(3), cb)[0] for c in cs) for y in ys] for x in xs])
        for row, (g, yy, lab) in enumerate([(g1, zs, "z [m]"), (g2, xs, "x [m]")]):
            ax = axs[row, col]
            ax.pcolormesh(ys, yy, g, cmap=cmap, vmin=-0.5, vmax=2.5, shading="auto")
            for c in cs:
                ax.plot(c.c[1], c.c[2] if row == 0 else c.c[0], marker="s", ms=7, color=INK, clip_on=False)
            ax.set_aspect("equal")
            ax.set_xlabel("y [m]")
            if col == 0:
                ax.set_ylabel(lab)
            _style(ax, grid=False)
        axs[0, col].set_title(f"{label} ({math.degrees(th):.0f}°)\n≥1: {one * 100:.0f}%   both: {two * 100:.0f}%", fontsize=9)
    axs[1, 0].annotate(f"rows: side slice x = b/2  |  top slice z = {cfg.z_nominal} m", (0, -0.35), xycoords="axes fraction", color=INK2)
    fig.legend(handles=[Patch(color=cmap(i), label=l) for i, l in enumerate(["0 cameras", "1 camera", "2 cameras"])],
               frameon=False, loc="lower right", ncol=3, fontsize=8)
    fig.suptitle("Marker detectability per layout (FOV + 25° skew limit + min marker size)", x=0.01, ha="left", fontweight="bold")
    fig.tight_layout()
    save(fig, "fig_coverage.png")

    # 7) CRLB maps -------------------------------------------------------
    plot_crlb(cfg, cams, angle)
    written.append("fig_crlb.png")

    # 7b) latency / real-time output + motion blur -----------------------
    fig, axs = plt.subplots(1, 3, figsize=(15, 4.2), gridspec_kw=dict(width_ratios=[2.2, 1, 1]))
    ax = axs[0]
    m = rT["tracked"]
    ax.plot(rT["t_arr"][m], 1e3 * rT["rt_err_naive"][m], color="#eb6834", lw=0.8, label="stale estimate published as 'now'")
    ax.plot(rT["t_arr"][m], 1e3 * rT["rt_err_comp"][m], color=SERIES[BEST], lw=0.9, label="predicted forward by the latency")
    ax.set_xlabel("time [s]")
    ax.set_ylabel("3-D error of the real-time output [mm]")
    ax.set_title(f"What the controller sees: {cfg.latency_s * 1e3:.0f} ms camera latency (TIGHT+X)")
    ax.legend(frameon=False, fontsize=8, loc="upper right")
    _style(ax)
    ax = axs[1]
    for key, col, lab in [("rt_err_naive", "#eb6834", "stale"), ("rt_err_comp", SERIES[BEST], "predicted")]:
        e = np.sort(rT[key][m]) * 1e3
        ax.plot(e, np.linspace(0, 1, len(e)), color=col, lw=1.8, label=lab)
    ax.set_xscale("log")
    ax.set_xlabel("real-time error [mm]")
    ax.set_ylabel("fraction of samples")
    ax.set_title("CDF")
    ax.legend(frameon=False, fontsize=8, loc="lower right")
    _style(ax)
    ax = axs[2]
    if len(rT["blur"]):
        ax.hist(rT["blur"], bins=40, color=SERIES[BEST], edgecolor="white", linewidth=0.5)
    ax.set_xlabel(f"motion blur over {cfg.exposure_s * 1e3:.0f} ms exposure [px]")
    ax.set_ylabel("detections")
    ax.set_title("Marker motion blur")
    _style(ax)
    fig.tight_layout()
    save(fig, "fig_latency.png")

    # 7c) ablation -------------------------------------------------------
    if abl:
        fig, axs = plt.subplots(1, 2, figsize=(13, 0.45 * len(abl) + 1.6), sharey=True)
        names = [a[0] for a in abl][::-1]
        for ax, (field, lab) in zip(axs, [("pos_rmse", "position RMSE at exposure time [mm]"),
                                         ("rt_rmse_comp", "real-time (latency-compensated) RMSE [mm]")]):
            vals = [1e3 * a[1][field] for a in abl][::-1]
            cols = [MUTED if n == "baseline" else SERIES[BEST] for n in names]
            ax.barh(names, vals, color=cols, height=0.62)
            for y, v in enumerate(vals):
                ax.text(v, y, f" {v:.1f}", va="center", fontsize=8, color=INK2)
            ax.set_xlabel(lab)
            _style(ax)
            ax.grid(axis="y", visible=False)
        axs[0].set_title("Ablation: TIGHT+X with one assumption changed (grey = baseline)")
        fig.tight_layout()
        save(fig, "fig_ablation.png")

    # 8) Monte-Carlo summary --------------------------------------------
    if mc:
        fig, axs = plt.subplots(1, 3, figsize=(14, 4))
        for ax, (field, scale, lab) in zip(axs, [("pos_rmse", 1e3, "position RMSE [mm]"), ("yaw_rmse_deg", 1, "yaw RMSE [deg]"),
                                                 ("nees", 1, "mean position NEES (ideal 3)")]):
            for j, (key, _) in enumerate(FILTERS):
                v = np.array([m[field] for m in mc[key]]) * scale
                jitter = (np.random.default_rng(j).random(len(v)) - 0.5) * 0.25
                ax.scatter(np.full(len(v), j) + jitter, v, s=22, color=SERIES[key], edgecolor="white", linewidth=0.6, zorder=3)
                ax.plot([j - 0.25, j + 0.25], [np.median(v)] * 2, color=INK, lw=1.5, zorder=4)
            ax.set_xticks(range(len(FILTERS)), [LABEL[k].split(" (")[0] for k, _ in FILTERS])
            ax.set_ylabel(lab)
            if field == "nees":
                ax.axhline(3, color=INK2, ls="--", lw=0.8)
                ax.set_yscale("log")
            _style(ax)
            ax.grid(axis="x", visible=False)
        axs[0].set_title(f"Monte-Carlo, {len(mc['tight'])} runs (dots = runs, bar = median)")
        fig.tight_layout()
        save(fig, "fig_montecarlo.png")

    print("Plots: " + ", ".join(os.path.join(out, w) for w in written))


def plot_crlb(cfg, cams, angle):
    """Single-frame Cramer-Rao position bound over the room at three altitudes."""
    from matplotlib.colors import LogNorm
    from matplotlib.patches import Patch

    xs2 = np.linspace(0.1, cfg.b - 0.1, 41)
    ys2 = np.linspace(0.1, cfg.w - 0.1, 41)
    alts = [max(0.2, cfg.z_nominal - cfg.z_span), cfg.z_nominal, cfg.z_nominal + cfg.z_span]
    fig, axs = plt.subplots(1, 3, figsize=(15, 4.8), sharey=True)
    for ax, z in zip(axs, alts):
        S = np.array([[crlb_position_sigma(cfg, cams, np.array([x, y, z])) for y in ys2] for x in xs2]) * 1e3
        ax.set_facecolor("#d9d8d4")  # not seen by any camera
        im = ax.pcolormesh(ys2, xs2, np.ma.masked_invalid(S), cmap="Blues", norm=LogNorm(vmin=2, vmax=200),
                           shading="auto")
        fin = S[np.isfinite(S)]
        if fin.size:
            ax.set_title(f"z = {z:.1f} m   (median {np.median(fin):.0f} mm, best {fin.min():.0f} mm)")
        else:
            ax.set_title(f"z = {z:.1f} m   (not seen)")
        for c in cams:
            ax.plot(c.c[1], c.c[0], marker="s", ms=7, color=INK, clip_on=False)
        ax.set_xlim(0, cfg.w); ax.set_ylim(0, cfg.b)
        ax.set_xlabel("y [m]")
        ax.set_aspect("equal")
        _style(ax, grid=False)
    axs[0].set_ylabel("x [m]")
    axs[0].legend(handles=[Patch(color="#d9d8d4", label="not seen")], frameon=False, fontsize=8, loc="lower left")
    cbar = fig.colorbar(im, ax=axs, shrink=0.85)
    cbar.set_label("single-frame 3-D position σ [mm] (log)")
    fig.suptitle(f"Cramér-Rao bound, one frame from every camera that sees the marker (position + yaw, tilt known); "
                 f"{cfg.layout} {math.degrees(angle):.0f}°, {cfg.marker_size * 100:.0f} cm, σ_px = {cfg.sigma_px}",
                 x=0.01, ha="left", fontweight="bold")
    fig.savefig(os.path.join(cfg.outdir, "fig_crlb.png"), dpi=130, bbox_inches="tight")
    plt.close(fig)


def plot_study(cfg, rows):
    plt.rcParams.update({"font.size": 9, "axes.titlesize": 10, "axes.titleweight": "bold",
                         "axes.titlelocation": "left", "axes.labelcolor": INK2, "text.color": INK})
    lay_cols = {"wall (brief)": "#2a78d6", "ceiling, long axis x": "#eb6834", "ceiling, long axis y": "#1baf7a"}
    fig, axs = plt.subplots(1, 4, figsize=(17, 4.4))
    panels = [("cov1", 100, "flight volume seen by ≥1 camera [%]", False),
              ("cov2", 100, "flight volume seen by both cameras [%]", False),
              (BEST + "_rmse", 1e3, "TIGHT+X position RMSE [mm]", True),
              ("loose_jac_rmse", 1e3, "LOOSE-J position RMSE [mm]", True)]
    nL = len(STUDY_LAYOUTS)
    wdt = 0.8 / nL
    for ax, (field, sc, lab, dots) in zip(axs, panels):
        for j, (_, _, label) in enumerate(STUDY_LAYOUTS):
            for i, ms in enumerate(STUDY_MARKERS):
                g = [r[field] * sc for r in rows if r["marker_cm"] == ms * 100 and r["layout"] == label]
                g = np.array(g, dtype=float)
                x = i + (j - (nL - 1) / 2) * wdt
                val = np.nanmean(g) if np.any(np.isfinite(g)) else 0.0
                ax.bar(x, val, wdt * 0.9, color=lay_cols[label], label=label if i == 0 else None)
                if dots and np.any(np.isfinite(g)):
                    ax.scatter(np.full(len(g), x), g, s=12, color=INK, zorder=3)
                if not np.any(np.isfinite(g)) and dots:
                    ax.text(x, 0, "no\ntrack", ha="center", va="bottom", fontsize=7, color=INK2)
        ax.set_xticks(range(len(STUDY_MARKERS)), [f"{m * 100:.0f} cm" for m in STUDY_MARKERS])
        ax.set_ylabel(lab)
        _style(ax)
        ax.grid(axis="x", visible=False)
    axs[0].legend(frameon=False, fontsize=8, loc="upper left")
    fig.suptitle(f"Design study: marker size × camera layout (2 × C920x, room {cfg.b:g}×{cfg.w:g}×{cfg.h:g} m, "
                 f"flight z = {cfg.z_nominal:g} ± {cfg.z_span:g} m; dots = seeds)", x=0.01, ha="left", fontweight="bold")
    fig.tight_layout()
    fig.savefig(os.path.join(cfg.outdir, "fig_study.png"), dpi=130)
    plt.close(fig)
    print(f"Plot: {os.path.join(cfg.outdir, 'fig_study.png')}")


def plot_detect_sensitivity(cfg):
    """Coverage vs marker size for several decode limits (px per bit cell)."""
    sizes = np.array([0.03, 0.035, 0.04, 0.045, 0.05, 0.06])
    ppcs = [1.5, 2.0, 2.5, 3.0]
    cols = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100"]
    fig, axs = plt.subplots(1, 2, figsize=(13, 4.2), sharey=True)
    for ax, (layout, axis, label) in zip(axs, [STUDY_LAYOUTS[0], STUDY_LAYOUTS[2]]):
        base = dataclasses.replace(cfg, layout=layout, ceil_long_axis=axis, marker_size=0.05)
        th = angle_for(base, "optimal", layout)
        for ppc, col in zip(ppcs, cols):
            one, two = [], []
            for ms in sizes:
                c = dataclasses.replace(base, marker_size=float(ms), min_px_per_cell=ppc)
                a, b_ = coverage(c, th, layout, n_xy=15, n_z=7)
                one.append(100 * a); two.append(100 * b_)
            ax.plot(sizes * 100, one, color=col, lw=2, marker="o", ms=5, label=f"{ppc} px/cell: ≥1 camera")
            ax.plot(sizes * 100, two, color=col, lw=1.2, ls="--", marker="o", ms=4, label=f"{ppc} px/cell: both")
        ax.set_title(f"{label} ({math.degrees(th):.0f}°)")
        ax.set_xlabel("marker size [cm]")
        _style(ax)
    axs[0].set_ylabel("flight volume covered [%]")
    axs[1].legend(frameon=False, fontsize=7, ncol=2, loc="upper left")
    fig.suptitle("Detection sensitivity: how many pixels per bit cell the detector needs (C920x, 1080p)",
                 x=0.01, ha="left", fontweight="bold")
    fig.tight_layout()
    fig.savefig(os.path.join(cfg.outdir, "fig_detect_sensitivity.png"), dpi=130)
    plt.close(fig)
    print(f"Plot: {os.path.join(cfg.outdir, 'fig_detect_sensitivity.png')}")


# --------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--layout", default=Config.layout, choices=["ceiling", "wall"])
    ap.add_argument("--angle", default=Config.angle, help="floor_center | nominal | optimal | <degrees> (ceiling: outward tilt, wall: pitch down)")
    ap.add_argument("--seed", type=int, default=Config.seed)
    ap.add_argument("--duration", type=float, default=Config.duration)
    ap.add_argument("--marker", type=float, default=Config.marker_size, help="marker side [m]")
    ap.add_argument("--sigma-px", type=float, default=Config.sigma_px)
    ap.add_argument("--hfov", type=float, default=HFOV_DEG)
    ap.add_argument("--img-w", type=int, default=IMG_W)
    ap.add_argument("--img-h", type=int, default=IMG_H)
    ap.add_argument("--px-per-cell", type=float, default=MIN_PX_PER_CELL, help="min px per ArUco bit cell to decode")
    ap.add_argument("--b", type=float, default=ROOM_B, help="room breadth (x) [m]")
    ap.add_argument("--w", type=float, default=ROOM_W, help="camera wall-to-wall distance (y) [m]")
    ap.add_argument("--h", type=float, default=ROOM_H, help="ceiling / camera height [m]")
    ap.add_argument("--z-drone", type=float, default=Z_DRONE, help="nominal flight altitude [m]")
    ap.add_argument("--z-span", type=float, default=Z_SPAN, help="+- altitude excursion [m]")
    ap.add_argument("--mc", type=int, default=0, help="extra Monte-Carlo runs (plots fig_montecarlo.png)")
    ap.add_argument("--outdir", default=None, help="where plots / summary go (default: next to this file)")
    ap.add_argument("--no-plots", action="store_true")
    ap.add_argument("--no-ablation", action="store_true", help="skip the one-change-at-a-time ablation")
    ap.add_argument("--study", type=int, default=0, metavar="SEEDS",
                    help="run the marker-size x layout design study with SEEDS seeds each (fig_study.png)")
    ap.add_argument("--ceil-axis", default="x", choices=["x", "y"], help="ceiling layout: image long axis along world x or y")
    ap.add_argument("--orient", type=int, default=0, metavar="SEEDS",
                    help="orientation study: previous wall layout vs the new ceiling layout, coverage maps, "
                         "stationary (floor + hover) and moving tracking (fig_orientation_*.png in results/orientation)")
    ap.add_argument("--latency", type=float, default=LATENCY_S)
    ap.add_argument("--exposure", type=float, default=EXPOSURE_S)
    a = ap.parse_args()
    cfg = Config(layout=a.layout, angle=a.angle, seed=a.seed, duration=a.duration, marker_size=a.marker,
                 sigma_px=a.sigma_px, hfov_deg=a.hfov, plots=not a.no_plots,
                 img_w=a.img_w, img_h=a.img_h, min_px_per_cell=a.px_per_cell, ablation=not a.no_ablation,
                 ceil_long_axis=a.ceil_axis, latency_s=a.latency, exposure_s=a.exposure, b=a.b, w=a.w, h=a.h,
                 z_nominal=a.z_drone, z_span=a.z_span)
    if a.outdir:
        cfg.outdir = a.outdir
        os.makedirs(cfg.outdir, exist_ok=True)
    if a.orient:
        if not a.outdir:
            cfg.outdir = os.path.join(cfg.outdir, "results", "orientation")
            os.makedirs(cfg.outdir, exist_ok=True)
        run_orientation(cfg, a.orient, robust_px_per_cell=max(a.px_per_cell, 2.7))
    elif a.study:
        if a.mc == 0 and a.duration == Config.duration:
            cfg.duration = 60.0
        run_study(cfg, a.study)
    else:
        run(cfg, a.mc)


if __name__ == "__main__":
    main()

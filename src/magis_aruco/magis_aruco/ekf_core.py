"""TIGHT+X EKF (no ROS), CONSTANT-VELOCITY model (the old constant-jerk model is in git history).

State  x = [p(3), v(3), yaw, yaw_rate]  (world, ENU)  + dtheta_cam(3) per camera.
The drone only flies lines and circles, so velocity is a random walk driven by white acceleration (sigma_acc).
Roll / pitch are not states: inside the filter the drone is taken as level, R_wb = attitude_from_acc(0, yaw). The published
attitude takes roll / pitch from the per-frame PnP pose instead, smoothed by RpFilter (rp_* parameters). The measurement is the 8 corner
pixels of one camera, h(x) projects the marker corners (body frame) through
Exp(dtheta_cam) * R_wc.

Optional extra state (EkfConfig.estimate_corner_bias, default OFF): the CORNER BIAS g [px], the
amount by which the detector's marker edges come out too short (blur, anti-aliasing: the corners sit g / sqrt(2) inside
along the diagonals). A camera sees depth only through the marker's apparent size, so g is a depth error of
Z^2 g / (f S) (6 cm at 3 m for g = 0.25 px); it is the same in both cameras, so it is observable only when BOTH see the
marker, from different directions. g is therefore only updated while both cameras are fresh ("stereo"), and held otherwise.
"""
import math
from dataclasses import dataclass

import cv2
import numpy as np

from .geometry import (R_BM, attitude_from_acc, marker_corners_body, marker_corners_marker,
                       rot_zyx, rpy_from_R, wrap)

NX = 8
IP, IV, IYAW, IR = slice(0, 3), slice(3, 6), 6, 7
A0 = np.zeros(3)
CHI2_999_8DOF = 26.124


def iext(ci):
    return slice(NX + 3 * ci, NX + 3 * ci + 3)


@dataclass
class EkfConfig:
    """Same names and defaults as ekf_sim.Config."""
    marker_size: float = 0.05
    marker_dz: float = 0.032
    calib_rot_deg: float = 0.2
    sigma_acc: float = 3.0
    sigma_angacc: float = 3.0
    r_px: float = 0.8          # only used for the PnP initial covariance
    r_px_x: float = 0.6
    reinit_after: int = 15
    coast_time: float = 0.2
    reacquire_after: float = 1.0
    coast_tau: float = 0.7
    min_updates_to_track: int = 3
    max_track_sigma: float = 0.10
    # Roll / pitch of the output (RpFilter, a separate small Kalman filter on the per-frame PnP tilt; not part of the EKF above).
    # Tuned on the real bag rosbag2_2026_11_12-19_54_20 (60 mm marker, 35 min): minimum held-out one-step error vs the next raw PnP tilt
    # while moving, and rest jitter 0.8 / 0.6 deg (raw PnP 3.9 / 2.6 deg). A rate state, a pull toward level and a gate all scored worse.
    rp_sigma: float = 0.75               # random-walk tilt [rad/s/sqrt(s)] while manoeuvring (rp_rate_tau 0); [rad/s^2] with a rate state
    rp_sigma_rest: float = 0.003         # ... at rest (adaptive_q: blended with the EKF motion level like sigma_acc)
    rp_rate_tau: float = 0.0             # [s] tilt-rate state decaying with this time constant (0 = no rate state: random-walk angle)
    rp_level_tau: float = 0.0            # [s] pull toward level with this time constant (0 = off)
    rp_r_scale: float = 1.4              # scales the PnP tilt covariance (corner noise r_px) used as the measurement noise
    rp_r_floor_deg: float = 1.0          # [deg] added to the measurement sigma
    rp_gate: float = 0.0                 # chi^2 (2 dof) gate against IPPE flips; 0 = off
    # Adaptive process noise (real cameras): sigma_acc / sigma_angacc are the values used while the innovations say "manoeuvring"; at rest
    # (innovations as small as the pixel noise predicts) the filter drops to the *_rest values, which removes most of the jitter of a still or
    # slowly moving marker. adaptive_q false = the fixed values above (simulation).
    adaptive_q: bool = False
    sigma_acc_rest: float = 0.1
    sigma_angacc_rest: float = 0.1      # tuned on the real bag (yaw rest jitter 0.26 deg, was 0.30 with 0.5)
    move_px_rest: float = 0.35           # smoothed |innovation of the marker centre| [px] below this = at rest
    move_px_move: float = 1.2            # ... above this = manoeuvring (full process noise). Depth is nearly invisible in pixels, the centre is not
    move_speed_rest: float = 0.03        # |v_xy| [m/s] below this = at rest, above move_speed_move = manoeuvring
    move_speed_move: float = 0.15
    rest_damp_tau: float = 1.0           # [s] at rest, v and a decay with this time constant (0 = off): kills the slow drift of a still marker
                                         # (a velocity fitted to the first noisy frames is otherwise kept for seconds by the quiet process noise)
    z_q_scale: float = 0.3               # the depth is seen only through the marker's apparent size (noisy): its process noise is scaled by this
    # shared corner-bias state (see the module doc)
    estimate_corner_bias: bool = False
    corner_bias_sigma0: float = 0.3      # prior sigma of the residual bias [px] (after corner_grow_px compensation)
    corner_bias_walk: float = 0.01       # random walk [px / sqrt(s)]
    stereo_window: float = 0.15          # both cameras updated within this long = stereo [s]


def numerical_jac(f, x, eps=1e-6):
    f0 = f(x)
    J = np.zeros((f0.size, x.size))
    for i in range(x.size):
        dx = np.zeros_like(x)
        dx[i] = eps
        J[:, i] = (f(x + dx) - f(x - dx)) / (2 * eps)
    return J


def solve_pnp_generic(obj, img, K, flags):
    """cv2.solvePnPGeneric; OpenCV 4.2 (ROS Foxy) needs the reprojection-error output allocated."""
    err = np.zeros((0, 1), dtype=np.float64)
    out = cv2.solvePnPGeneric(obj, img, K, None, flags=flags, reprojectionError=err)
    return out[0], out[1], out[2], out[3] if len(out) > 3 else None


def pnp_world(cfg, cam, uv, full=False):
    """Marker pose from one camera -> ([x, y, z, yaw], 4x4 covariance), or None.
    full=True: ([x, y, z, yaw], 4x4 covariance, [roll, pitch, yaw] of the body in world, 2x2 covariance of roll, pitch).
    IPPE returns both planar solutions: keep the one whose marker normal is closest to world-up."""
    cm = marker_corners_marker(cfg.marker_size)
    n, rvecs, tvecs, errs = solve_pnp_generic(cm, uv.reshape(4, 1, 2), cam.K, cv2.SOLVEPNP_IPPE_SQUARE)
    if not n:
        return None
    errs = np.asarray(errs, dtype=float).ravel() if errs is not None and len(errs) else np.zeros(n)
    best_i, best_tilt = 0, None
    for i in range(n):
        R_cm, _ = cv2.Rodrigues(rvecs[i])
        up = (cam.R_wc @ R_cm)[:, 2]
        tilt = math.acos(np.clip(up[2], -1, 1))
        if errs[i] > 3 * errs.min() + 1.0:
            continue
        if best_tilt is None or tilt < best_tilt:
            best_i, best_tilt = i, tilt
    x6 = np.r_[np.asarray(rvecs[best_i]).ravel(), np.asarray(tvecs[best_i]).ravel()]
    o_b = np.array([0.0, 0.0, cfg.marker_dz])

    def to_world(x6):
        R_cm, _ = cv2.Rodrigues(x6[:3])
        R_cb = R_cm @ R_BM.T
        t_cb = x6[3:] - R_cb @ o_b
        R_wb = cam.R_wc @ R_cb
        return np.r_[cam.R_wc @ t_cb + cam.c, rpy_from_R(R_wb)]

    sel = [0, 1, 2, 5]
    w6 = to_world(x6)
    z = w6[sel]

    def proj(x6):
        R_cm, _ = cv2.Rodrigues(x6[:3])
        pc = cm @ R_cm.T + x6[3:]
        return (pc[:, :2] / pc[:, 2:3] * cam.K[0, 0] + cam.K[:2, 2]).ravel()

    J = numerical_jac(proj, x6)
    try:
        S6 = cfg.r_px ** 2 * np.linalg.inv(J.T @ J)
    except np.linalg.LinAlgError:
        return None
    G6 = numerical_jac(lambda x: to_world(x), x6)
    G = G6[sel]
    R = G @ S6 @ G.T + np.diag([1e-6] * 4)
    if not full:
        return z, R
    Grp = G6[3:5]
    return z, R, w6[3:], Grp @ S6 @ Grp.T


class RpFilter:
    """Roll / pitch from the per-frame PnP tilt. State [roll, pitch, roll_rate, pitch_rate]; the rate is a damped random walk
    (white angular acceleration rp_sigma, decay rp_rate_tau), the angle optionally decays toward level (rp_level_tau). Measurement
    noise = the PnP tilt covariance (corner noise r_px) * rp_r_scale^2 + rp_r_floor^2. A tiny marker sees its tilt only through
    sub-pixel edge-length differences, so this noise is large (several degrees for a 5-6 cm marker at 2-3 m)."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.x = np.zeros(4)
        self.P = np.eye(4)
        self.t = None
        self.rejects = 0
        self.sigma = cfg.rp_sigma

    def set_motion(self, move):
        """0 at rest ... 1 manoeuvring (Ekf.motion_level); only with adaptive_q."""
        c = self.cfg
        self.sigma = c.rp_sigma_rest + (c.rp_sigma - c.rp_sigma_rest) * move if c.adaptive_q else c.rp_sigma

    def _R(self, Rrp):
        c = self.cfg
        return np.asarray(Rrp, dtype=float) * c.rp_r_scale ** 2 + np.eye(2) * math.radians(c.rp_r_floor_deg) ** 2

    def _F_Q(self, dt):
        c = self.cfg
        dr = math.exp(-dt / c.rp_rate_tau) if c.rp_rate_tau > 0 else 0.0
        g = c.rp_rate_tau * (1 - dr) if c.rp_rate_tau > 0 else 0.0          # integral of the decaying rate over dt
        la = math.exp(-dt / c.rp_level_tau) if c.rp_level_tau > 0 else 1.0
        F = np.eye(4)
        F[:2, :2] *= la
        F[:2, 2:] = np.eye(2) * g
        F[2:, 2:] = np.eye(2) * dr
        q = self.sigma ** 2
        qa = np.array([[dt ** 3 / 3, dt ** 2 / 2], [dt ** 2 / 2, dt]]) * q
        if c.rp_rate_tau <= 0:                        # no rate: random-walk angle, rp_sigma [rad/s/sqrt(s)]
            qa = np.array([[q * dt, 0.0], [0.0, 0.0]])
        Q = np.zeros((4, 4))
        for k in range(2):
            Q[np.ix_([k, k + 2], [k, k + 2])] = qa
        return F, Q

    def reset(self, t, rp, Rrp):
        self.x = np.r_[np.asarray(rp, dtype=float), 0.0, 0.0]
        self.P = np.zeros((4, 4))
        self.P[:2, :2] = self._R(Rrp)
        self.P[2:, 2:] = np.eye(2) * 1.0
        self.t = t
        self.rejects = 0

    def predict(self, t):
        dt = t - self.t
        if dt <= 0:
            return
        F, Q = self._F_Q(dt)
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        self.t = t

    def update(self, t, rp, Rrp):
        if self.t is None:
            self.reset(t, rp, Rrp)
            return True
        self.predict(t)
        y = wrap(np.asarray(rp, dtype=float) - self.x[:2])
        H = np.zeros((2, 4))
        H[:, :2] = np.eye(2)
        R = self._R(Rrp)
        S = self.P[:2, :2] + R
        Si = np.linalg.inv(S)
        if self.cfg.rp_gate > 0 and float(y @ Si @ y) > self.cfg.rp_gate:
            self.rejects += 1
            if self.rejects >= 10:                    # persistently off: the tilt really changed (or the filter is lost)
                self.reset(t, rp, Rrp)
            return False
        self.rejects = 0
        K = self.P @ H.T @ Si
        self.x = self.x + K @ y
        self.x[:2] = wrap(self.x[:2])
        I_KH = np.eye(4) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T
        return True

    def output(self, t_out):
        """(roll, pitch) predicted to t_out (state untouched) and their variances."""
        if self.t is None:
            return np.zeros(2), np.full(2, 1e-2)
        L = max(0.0, t_out - self.t)
        if L == 0:
            return self.x[:2].copy(), np.diag(self.P)[:2].copy()
        F, Q = self._F_Q(L)
        return (F @ self.x)[:2], np.diag(F @ self.P @ F.T + Q)[:2]


class Ekf:
    """One drone. `cams` are CameraModel objects with the CALIBRATED poses (the filter estimates
    a small rotation correction on top)."""

    def __init__(self, cfg, cams):
        self.cfg, self.cams = cfg, list(cams)
        self.ig = NX + 3 * len(self.cams) if cfg.estimate_corner_bias else None     # index of the corner-bias state
        self.nx = NX + 3 * len(self.cams) + (1 if self.ig is not None else 0)
        self.t_cam = [-1e9] * len(self.cams)          # last accepted update per camera
        self.cb = marker_corners_body(cfg.marker_size, cfg.marker_dz)
        # the camera-rotation correction is observable only with >= 2 cameras; with one it is exactly confounded with the marker position
        # and creeps (0.4 deg in 20 s on a still marker, dragging y along), so it is frozen
        self.est_ext = len(self.cams) > 1
        self.x = None
        self.P = None
        self.t = None
        self.rejects = 0
        self.t_good = None
        self.n_since_init = 0
        self.last_nis = None
        self.n_reinit = 0
        self.n_upd = 0
        self.n_rej = 0
        self.size_ema = 0.0                           # smoothed |innovation of the marker's apparent size| [px] (= depth motion)
        self.cen_ema = 0.0                            # smoothed |innovation of the marker's centre| [px]
        self.rpf = RpFilter(cfg)                      # roll, pitch of the output (from PnP, not EKF states)
        self.move = 0.0                               # 0 at rest ... 1 manoeuvring (adaptive_q)

    def motion_level(self):
        """0 at rest ... 1 manoeuvring. The marker centre moves in the image by 1 px per ~2 mm, so its innovation (and the lateral
        speed) tell about motion long before the nearly invisible depth does; the level decays slowly (a drone that stops is still
        braking) and rises at once."""
        c = self.cfg
        a = min(1.0, max(0.0, (max(self.cen_ema, self.size_ema) - c.move_px_rest) / max(c.move_px_move - c.move_px_rest, 1e-6)))
        v = float(np.linalg.norm(self.x[IV][:2])) if self.x is not None else 0.0
        b = min(1.0, max(0.0, (v - c.move_speed_rest) / max(c.move_speed_move - c.move_speed_rest, 1e-6)))
        self.move = max(a, b, self.move * 0.97)
        return self.move

    # ---- lifecycle --------------------------------------------------------
    def initialised(self):
        return self.x is not None

    def init_from(self, t, ci, uv):
        res = pnp_world(self.cfg, self.cams[ci], uv, full=True)
        if res is None:
            return
        z, Rz, rpy, Rrp = res
        self.rpf.reset(t, rpy[:2], Rrp)
        old_x, old_P = self.x, self.P
        self.n_reinit += old_x is not None
        self.x = np.zeros(self.nx)
        self.x[IP], self.x[IYAW] = z[:3], z[3]
        P = np.diag([0.10 ** 2] * 3 + [1.0 ** 2] * 3 + [math.radians(10) ** 2, 1.0 ** 2])
        P[:3, :3] = 4.0 * Rz[:3, :3] + np.eye(3) * 0.03 ** 2
        P[IYAW, IYAW] = 4.0 * Rz[3, 3] + math.radians(3) ** 2
        self.P = np.zeros((self.nx, self.nx))
        self.P[:NX, :NX] = P
        self.n_since_init = 0
        if old_x is None:
            self.P[NX:, NX:] = np.eye(self.nx - NX) * max(math.radians(self.cfg.calib_rot_deg), 1e-4) ** 2
            if self.ig is not None:
                self.P[self.ig, self.ig] = self.cfg.corner_bias_sigma0 ** 2
        else:
            self.x[NX:] = old_x[NX:]
            self.P[NX:, NX:] = old_P[NX:, NX:]
        self.t = t
        self.t_good = t
        self.rejects = 0

    def tracking(self):
        """Publishable: a recent accepted update, a few updates since (re)init, confident position."""
        if not self.initialised() or self.t - self.t_good > self.cfg.coast_time:
            return False
        if self.n_since_init < self.cfg.min_updates_to_track:
            return False
        return math.sqrt(np.linalg.eigvalsh(self.P[IP, IP]).max()) <= self.cfg.max_track_sigma

    def recent_update(self):
        return self.initialised() and self.t - self.t_good <= self.cfg.coast_time

    def rotation(self, x=None):
        x = self.x if x is None else x
        return attitude_from_acc(A0, x[IYAW])

    # ---- predict ----------------------------------------------------------
    def predict(self, t):
        dt = t - self.t
        if dt <= 0:
            return
        F = np.eye(self.nx)
        F[IP, IV] = np.eye(3) * dt
        F[IYAW, IR] = dt
        qj = np.array([[dt ** 3 / 3, dt ** 2 / 2], [dt ** 2 / 2, dt]])
        Q = np.zeros((self.nx, self.nx))
        Q[NX:, NX:] = np.eye(self.nx - NX) * (math.radians(0.01) ** 2) * dt
        if self.ig is not None:
            Q[self.ig, self.ig] = self.cfg.corner_bias_walk ** 2 * dt
        sj, sa = self.cfg.sigma_acc, self.cfg.sigma_angacc
        if self.cfg.adaptive_q:
            m = self.motion_level()
            sj = self.cfg.sigma_acc_rest + (sj - self.cfg.sigma_acc_rest) * m
            sa = self.cfg.sigma_angacc_rest + (sa - self.cfg.sigma_angacc_rest) * m
        for k in range(3):
            idx = [k, k + 3]
            Q[np.ix_(idx, idx)] = qj * (sj * (self.cfg.z_q_scale if k == 2 else 1.0)) ** 2
        if self.cfg.adaptive_q and self.cfg.rest_damp_tau > 0 and self.recent_update():
            d = math.exp(-dt * (1.0 - self.move) / self.cfg.rest_damp_tau)
            F[IV, IV] = np.eye(3) * d
        Q[np.ix_([IYAW, IR], [IYAW, IR])] = np.array([[dt ** 3 / 3, dt ** 2 / 2], [dt ** 2 / 2, dt]]) * sa ** 2
        if not self.recent_update():
            # coasting: decay v and yaw rate toward zero instead of flying out of the room
            d = math.exp(-dt / self.cfg.coast_tau)
            F[IP, IV] = np.eye(3) * self.cfg.coast_tau * (1 - d)
            F[IV, IV] = np.eye(3) * d
            F[IYAW, IR] = self.cfg.coast_tau * (1 - d)
            F[IR, IR] = d
        self.x = F @ self.x
        self.x[IYAW] = wrap(self.x[IYAW])
        self.P = F @ self.P @ F.T + Q
        self.t = t

    # ---- measurement ------------------------------------------------------
    def h_corners(self, x, ci):
        cam = self.cams[ci]
        pw = x[IP] + self.cb @ self.rotation(x).T
        dR, _ = cv2.Rodrigues(x[iext(ci)])
        pc = (pw - cam.c) @ (dR @ cam.R_wc)
        uv = pc[:, :2] / pc[:, 2:3] * cam.K[0, 0] + cam.K[:2, 2]
        if self.ig is not None:                       # the detector's corners sit g / sqrt(2) inside, along the diagonals
            d = uv - uv.mean(axis=0)
            uv = uv - d / np.linalg.norm(d, axis=1, keepdims=True) * (x[self.ig] / math.sqrt(2.0))
        return uv.ravel()

    def _kalman(self, y, H, R, hold_bias=False, radial=None):
        S = H @ self.P @ H.T + R
        Si = np.linalg.inv(S)
        d2 = float(y @ Si @ y)
        accepted = d2 <= CHI2_999_8DOF
        self.last_nis = d2
        cen = float(np.hypot(y[0::2].mean(), y[1::2].mean())) if y.size == 8 else 0.0
        self.cen_ema += 0.3 * (cen - self.cen_ema)
        if radial is not None:                        # corners moving outward / inward together = marker rising / sinking (centre does not move)
            self.size_ema += 0.3 * (abs(float((y.reshape(4, 2) * radial).sum(axis=1).mean())) - self.size_ema)
        if not accepted:
            return False
        K = self.P @ H.T @ Si
        if not self.est_ext:
            K[NX:NX + 3 * len(self.cams), :] = 0.0
        if hold_bias and self.ig is not None:
            K[self.ig, :] = 0.0                       # a single camera cannot tell the bias from the depth
        self.x = self.x + K @ y
        self.x[IYAW] = wrap(self.x[IYAW])
        I_KH = np.eye(self.nx) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T
        return True

    def update(self, t, ci, uv):
        z = uv.ravel()
        hx = self.h_corners(self.x, ci)
        H = numerical_jac(lambda x: self.h_corners(x, ci), self.x)
        R = np.eye(8) * self.cfg.r_px_x ** 2
        stereo = any(t - self.t_cam[j] <= self.cfg.stereo_window for j in range(len(self.cams)) if j != ci)
        d = hx.reshape(4, 2) - hx.reshape(4, 2).mean(axis=0)
        ok = self._kalman(z - hx, H, R, hold_bias=not stereo, radial=d / np.linalg.norm(d, axis=1, keepdims=True))
        if ok:
            self.t_cam[ci] = t
        self.n_upd += ok
        self.n_rej += not ok
        self.rejects = 0 if ok else self.rejects + 1
        if ok:
            self.t_good = t
            self.n_since_init += 1
            self._update_rp(t, ci, uv)
        if self.rejects >= self.cfg.reinit_after:
            self.init_from(t, ci, uv)

    def _update_rp(self, t, ci, uv):
        """Per-frame PnP roll / pitch into RpFilter (they only go to the output attitude)."""
        res = pnp_world(self.cfg, self.cams[ci], uv, full=True)
        if res is not None:
            self.rpf.set_motion(self.move)
            self.rpf.update(t, res[2][:2], res[3])

    def step(self, t, ci, uv=None):
        """One camera frame at stamp t (uv = (4,2) corners or None for 'camera alive, no detection')."""
        if not self.initialised():
            if uv is not None:
                self.init_from(t, ci, uv)
            return
        self.predict(t)
        if uv is not None:
            if t - self.t_good > self.cfg.reacquire_after:
                self.init_from(t, ci, uv)
            else:
                self.update(t, ci, uv)

    # ---- output -----------------------------------------------------------
    def output(self, t_out):
        """Estimate predicted forward to t_out (the filter state is not touched):
        dict(p, v, a, roll, pitch, yaw, yaw_rate, R, cov_p (3x3), var_yaw, var_rp (2)). roll / pitch: RpFilter."""
        L = max(0.0, t_out - self.t)
        p = self.x[IP] + self.x[IV] * L
        v = self.x[IV]
        a = np.zeros(3)
        yaw = float(wrap(self.x[IYAW] + self.x[IR] * L))
        rp, var_rp = self.rpf.output(t_out)
        roll, pitch = float(rp[0]), float(rp[1])
        return dict(p=p, v=v, a=a, roll=roll, pitch=pitch, yaw=yaw, yaw_rate=float(self.x[IR]), R=rot_zyx(roll, pitch, yaw),
                    var_rp=var_rp, cov_p=self.P[IP, IP] + np.eye(3) * 0.0, var_yaw=float(self.P[IYAW, IYAW]),
                    age=max(0.0, t_out - self.t_good))

    def corner_bias_px(self):
        """(estimate, sigma) of the shared corner bias [px], or None when it is not estimated."""
        if self.ig is None or not self.initialised():
            return None
        return float(self.x[self.ig]), math.sqrt(max(float(self.P[self.ig, self.ig]), 0.0))

    def camera_corrections_deg(self):
        return [np.degrees(np.linalg.norm(self.x[iext(i)])) for i in range(len(self.cams))]

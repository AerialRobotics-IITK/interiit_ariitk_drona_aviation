"""Rotation / pose helpers, the camera <-> mocap hand-eye solver and marker PnP (numpy + OpenCV only, no ROS).

Frames
  W  mocap world (whatever the lab's mocap uses; Qualisys / OptiTrack-with-Z-up = z up)
  B  mocap rigid body (the reflective balls on the ArUco plate; its pivot / axes are whatever the lab defined)
  C  camera optical frame (OpenCV: x right, y down, z forward)
  M  ArUco marker frame (OpenCV: x right, y toward the marker's top edge, z out of the marker), origin = marker centre

Model (one equation per camera frame i in which the marker was seen):
  T_WC * T_CM(i) = T_WB(i) * T_BM          T_WC = camera extrinsics in mocap, T_BM = where the marker sits on the rigid body
T_CM comes from PnP on the four corners, T_WB from the mocap; T_WC and T_BM are the 12 unknowns.
"""
import math

import numpy as np

# ---------------------------------------------------------------------------------- rotations


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]], dtype=float)


def exp_so3(w):
    w = np.asarray(w, dtype=float)
    th = np.linalg.norm(w)
    if th < 1e-12:
        return np.eye(3) + skew(w)
    k = skew(w / th)
    return np.eye(3) + math.sin(th) * k + (1 - math.cos(th)) * k @ k


def log_so3(R):
    """Batched: (..., 3, 3) -> (..., 3) rotation vectors."""
    R = np.asarray(R, dtype=float)
    tr = np.clip((np.trace(R, axis1=-2, axis2=-1) - 1) / 2, -1.0, 1.0)
    th = np.arccos(tr)
    v = np.stack([R[..., 2, 1] - R[..., 1, 2], R[..., 0, 2] - R[..., 2, 0], R[..., 1, 0] - R[..., 0, 1]], axis=-1)
    s = np.sin(th)
    small = s < 1e-6
    f = np.where(small, 0.5, th / (2 * np.where(small, 1.0, s)))
    out = v * f[..., None]
    near_pi = small & (th > 3.0)                           # rare: angle ~ 180 deg
    if np.any(near_pi):
        for idx in zip(*np.nonzero(np.atleast_1d(near_pi))):
            Ri = R[idx] if R.ndim > 2 else R
            a = int(np.argmax(np.diag(Ri)))
            col = (Ri[:, a] + np.eye(3)[a]) / math.sqrt(2 * (1 + Ri[a, a]))
            if R.ndim > 2:
                out[idx] = col * math.pi
            else:
                out = col * math.pi
    return out


def quat_to_R(q):
    """(x, y, z, w) -> R. Batched over leading axes."""
    q = np.asarray(q, dtype=float)
    q = q / np.linalg.norm(q, axis=-1, keepdims=True)
    x, y, z, w = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    R = np.empty(q.shape[:-1] + (3, 3))
    R[..., 0, 0] = 1 - 2 * (y * y + z * z); R[..., 0, 1] = 2 * (x * y - z * w); R[..., 0, 2] = 2 * (x * z + y * w)
    R[..., 1, 0] = 2 * (x * y + z * w); R[..., 1, 1] = 1 - 2 * (x * x + z * z); R[..., 1, 2] = 2 * (y * z - x * w)
    R[..., 2, 0] = 2 * (x * z - y * w); R[..., 2, 1] = 2 * (y * z + x * w); R[..., 2, 2] = 1 - 2 * (x * x + y * y)
    return R


def R_to_quat(R):
    """R (3x3) -> (x, y, z, w), w >= 0."""
    R = np.asarray(R, dtype=float)
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = [0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s]
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = [(R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s]
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = [(R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s]
    q = np.array(q)
    return q if q[3] >= 0 else -q


def rpy_from_R(R):
    """ZYX roll, pitch, yaw [rad] (same convention as aruco_detection.geometry). Batched."""
    R = np.asarray(R, dtype=float)
    pitch = -np.arcsin(np.clip(R[..., 2, 0], -1, 1))
    roll = np.arctan2(R[..., 2, 1], R[..., 2, 2])
    yaw = np.arctan2(R[..., 1, 0], R[..., 0, 0])
    return np.stack([roll, pitch, yaw], axis=-1)


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def mean_rotation(Rs):
    """Chordal L2 mean of (N, 3, 3) rotations."""
    U, _, Vt = np.linalg.svd(np.sum(Rs, axis=0))
    D = np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))])
    return U @ D @ Vt


def umeyama(src, dst):
    """R, t minimising |R src + t - dst| (rigid, no scale). src, dst: (N, 3)."""
    ms, md = src.mean(0), dst.mean(0)
    H = (src - ms).T @ (dst - md)
    U, _, Vt = np.linalg.svd(H)
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return R, md - R @ ms


# ---------------------------------------------------------------------------------- time series


def interp_poses(t_src, p_src, q_src, t_query, max_gap):
    """Pose of a (t, p, q) series at t_query: linear position, normalised-linear quaternion (fine at mocap rates).
    Returns p (N,3), R (N,3,3), ok (N,) - ok is False outside the series or across gaps > max_gap."""
    t_src = np.asarray(t_src); t_query = np.asarray(t_query)
    i = np.searchsorted(t_src, t_query)
    ok = (i > 0) & (i < len(t_src))
    i = np.clip(i, 1, len(t_src) - 1)
    t0, t1 = t_src[i - 1], t_src[i]
    ok &= (t1 - t0) <= max_gap
    a = np.clip((t_query - t0) / np.maximum(t1 - t0, 1e-9), 0, 1)[:, None]
    p = p_src[i - 1] * (1 - a) + p_src[i] * a
    q0, q1 = q_src[i - 1], q_src[i].copy()
    q1[np.sum(q0 * q1, axis=1) < 0] *= -1
    q = q0 * (1 - a) + q1 * a
    return p, quat_to_R(q), ok


# ---------------------------------------------------------------------------------- marker PnP


def marker_object_points(size):
    """Corners in the marker frame, ArUco order TL, TR, BR, BL (cv2.SOLVEPNP_IPPE_SQUARE)."""
    h = size / 2.0
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=float)


def pnp_both(uv, K, size):
    """Both IPPE solutions of a square marker -> list of (R_CM, t_CM, reprojection_err_px)."""
    import cv2
    uv = np.asarray(uv, dtype=float).reshape(4, 1, 2)
    if not np.all(np.isfinite(uv)):
        return []
    err = np.zeros((0, 1), dtype=np.float64)          # OpenCV 4.2 (Foxy) needs it allocated
    out = cv2.solvePnPGeneric(marker_object_points(size), uv, np.asarray(K, float), None,
                              flags=cv2.SOLVEPNP_IPPE_SQUARE, reprojectionError=err)
    n, rv, tv = out[0], out[1], out[2]
    errs = np.asarray(out[3], float).ravel() if len(out) > 3 and out[3] is not None and len(out[3]) else np.zeros(n)
    sols = []
    for k in range(n):
        r, t = np.asarray(rv[k], float).ravel(), np.asarray(tv[k], float).ravel()
        if np.all(np.isfinite(r)) and np.all(np.isfinite(t)) and np.isfinite(errs[k]) and t[2] > 0:
            sols.append((cv2.Rodrigues(r)[0], t, float(errs[k])))
    return sols


# ---------------------------------------------------------------------------------- hand-eye solver


def _residuals(x, RZ0, RX0, pC, RCM, pWB, RWB, w, w_rot, tX_prior, prior_w, Wc=None):
    RZ = exp_so3(x[0:3]) @ RZ0
    tZ = x[3:6]
    RX = exp_so3(x[6:9]) @ RX0
    tX = x[9:12]
    rp = (pC @ RZ.T + tZ) - (pWB + np.einsum("nij,j->ni", RWB, tX))
    if Wc is not None:
        rp = (rp @ RZ) * Wc                      # the residual in the CAMERA axes (R_WC^T r), each axis scaled by its weight
    rr = log_so3(RX.T[None] @ np.transpose(RWB, (0, 2, 1)) @ RZ[None] @ RCM) * w_rot     # R_BM^-1 R_WB^-1 R_WC R_CM = I
    r = np.concatenate([rp, rr], axis=1) * w[:, None]
    return np.concatenate([r.ravel(), prior_w * (tX - tX_prior)])


def solve_hand_eye(pC, RCM, pWB, RWB, tX_prior=None, tX_sigma=0.02, sigma_pos=0.005, w_rot=0.1, iters=30, init=None, Wc=None):
    """Least squares (Levenberg-Marquardt, Huber-reweighted) for T_WC and T_BM.

    pC, RCM   (N,3), (N,3,3)  marker pose in the camera (PnP)
    pWB, RWB  (N,3), (N,3,3)  rigid body pose in mocap world (interpolated at the camera stamps)
    tX_prior  marker centre in the body frame you expect (default 0 = pivot set at the marker centre), tX_sigma its 1-sigma [m]
    w_rot     metres per radian: how much a rotation residual counts against a position residual (ArUco rotation is noisy)
    Wc        (N,3) optional per-frame weights of the position residual in the CAMERA axes (x right, y down, z forward = depth):
              a small marker is accurate sideways and noisy in depth, so depth gets a small weight. None: all directions equal.
    Returns dict(R_WC, t_WC, R_BM, t_BM, res_pos (N,3), res_rot_deg (N,), inliers (N,), cov (12x12), sigma).
    """
    N = len(pC)
    tX_prior = np.zeros(3) if tX_prior is None else np.asarray(tX_prior, float)
    if init is None:
        RZ0, tZ0 = umeyama(pC, pWB + np.einsum("nij,j->ni", RWB, tX_prior))
        RX0 = mean_rotation(np.transpose(RWB, (0, 2, 1)) @ RZ0[None] @ RCM)
        x = np.r_[np.zeros(3), tZ0, np.zeros(3), tX_prior]
    else:
        RZ0, tZ0, RX0, tX0 = init
        x = np.r_[np.zeros(3), tZ0, np.zeros(3), tX0]
    prior_w = sigma_pos / max(tX_sigma, 1e-6)
    w = np.ones(N)
    lam = 1e-3
    args = lambda: (RZ0, RX0, pC, RCM, pWB, RWB, w, w_rot, tX_prior, prior_w, Wc)
    for it in range(iters):
        r = _residuals(x, *args())
        J = np.empty((len(r), 12))
        for k in range(12):
            dx = np.zeros(12); dx[k] = 1e-6
            J[:, k] = (_residuals(x + dx, *args()) - r) / 1e-6
        H, g = J.T @ J, J.T @ r
        cost = r @ r
        while True:
            step = -np.linalg.solve(H + lam * np.diag(np.diag(H) + 1e-12), g)
            r2 = _residuals(x + step, *args())
            if r2 @ r2 < cost:
                x = x + step; lam = max(lam / 5, 1e-9); break
            lam *= 10
            if lam > 1e8:
                step = np.zeros(12); break
        # fold the rotation increments into the reference rotations
        RZ0 = exp_so3(x[0:3]) @ RZ0; RX0 = exp_so3(x[6:9]) @ RX0; x[0:3] = 0; x[6:9] = 0
        # Huber weights from the position residual of each frame
        rp = (pC @ RZ0.T + x[3:6]) - (pWB + np.einsum("nij,j->ni", RWB, x[9:12]))
        e = np.linalg.norm((rp @ RZ0) * Wc if Wc is not None else rp, axis=1)     # the residual as the solver weighs it
        s = 1.4826 * np.median(np.abs(e - np.median(e))) + 1e-4
        k = np.median(e) + 3 * s
        w = np.where(e <= k, 1.0, np.sqrt(k / e))
        if np.linalg.norm(step) < 1e-9:
            break
    r = _residuals(x, *args())
    J = np.empty((len(r), 12))
    for k in range(12):
        dx = np.zeros(12); dx[k] = 1e-6
        J[:, k] = (_residuals(x + dx, *args()) - r) / 1e-6
    dof = max(len(r) - 12, 1)
    s2 = (r @ r) / dof
    cov = s2 * np.linalg.pinv(J.T @ J)
    RZ, tZ, RX, tX = RZ0, x[3:6], RX0, x[9:12]
    res_pos = (pC @ RZ.T + tZ) - (pWB + np.einsum("nij,j->ni", RWB, tX))
    res_rot = np.degrees(np.linalg.norm(log_so3(RX.T[None] @ np.transpose(RWB, (0, 2, 1)) @ RZ[None] @ RCM), axis=1))
    e_fin = np.linalg.norm((res_pos @ RZ) * Wc, axis=1) if Wc is not None else np.linalg.norm(res_pos, axis=1)
    return dict(R_WC=RZ, t_WC=tZ, R_BM=RX, t_BM=tX, res_pos=res_pos, res_rot_deg=res_rot,
                inliers=e_fin <= k, cov=cov,
                sigma=dict(rot_WC_deg=np.degrees(np.sqrt(np.diag(cov)[0:3])), t_WC_mm=1e3 * np.sqrt(np.diag(cov)[3:6]),
                           rot_BM_deg=np.degrees(np.sqrt(np.diag(cov)[6:9])), t_BM_mm=1e3 * np.sqrt(np.diag(cov)[9:12])))


def _reproj_residuals(x, RZ0, RX0, uv, K, obj, pWB, RWB, w, tX_prior, prior_w):
    RZ = exp_so3(x[0:3]) @ RZ0
    tZ = x[3:6]
    RX = exp_so3(x[6:9]) @ RX0
    tX = x[9:12]
    R_CM = RZ.T[None] @ RWB @ RX[None]                                   # (N,3,3)
    p_CM = (pWB + np.einsum("nij,j->ni", RWB, tX) - tZ) @ RZ              # (N,3)
    pc = np.einsum("nij,kj->nki", R_CM, obj) + p_CM[:, None, :]           # (N,4,3)
    z = np.maximum(pc[..., 2:], 1e-6)
    proj = pc[..., :2] / z * np.array([K[0, 0], K[1, 1]]) + np.array([K[0, 2], K[1, 2]])
    r = (proj - uv).reshape(len(uv), 8) * w[:, None]
    return np.concatenate([r.ravel(), prior_w * (tX - tX_prior)])


def refine_reprojection(uv, K, size, pWB, RWB, init, tX_prior=None, tX_sigma=0.03, sigma_px=0.5, iters=25):
    """Final refinement of T_WC, T_BM: minimise the corner reprojection error [px] (the noise model the PnP depth lacks:
    a 5 cm marker 2-3 m away has ~2 cm depth noise per frame, skewed along the ray, but sub-pixel corner noise).
    uv (N,4,2) corners in ArUco order on the undistorted pinhole image with matrix K. Huber-reweighted per frame.
    Returns dict like solve_hand_eye plus reproj_px (N,) per-frame RMS."""
    RZ0, tZ0, RX0, tX0 = init
    tX_prior = np.zeros(3) if tX_prior is None else np.asarray(tX_prior, float)
    obj = marker_object_points(size)
    uv = np.asarray(uv, float)
    N = len(uv)
    prior_w = sigma_px / max(tX_sigma, 1e-6)
    x = np.r_[np.zeros(3), tZ0, np.zeros(3), tX0]
    w = np.ones(N)
    lam = 1e-3
    K = np.asarray(K, float)

    def res(x, wt=None):
        return _reproj_residuals(x, RZ0, RX0, uv, K, obj, pWB, RWB, w if wt is None else wt, tX_prior, prior_w)

    def frame_rms(x):                                                    # per-frame RMS [px], unweighted
        return np.sqrt(np.mean(res(x, np.ones(N))[:8 * N].reshape(N, 8) ** 2, axis=1))

    def jac(x, r):
        J = np.empty((len(r), 12))
        for k in range(12):
            dx = np.zeros(12); dx[k] = 1e-7
            J[:, k] = (res(x + dx) - r) / 1e-7
        return J

    k_h = None
    for it in range(iters):
        r = res(x)
        J = jac(x, r)
        H, g = J.T @ J, J.T @ r
        cost = r @ r
        step = np.zeros(12)
        while lam < 1e8:
            s = -np.linalg.solve(H + lam * np.diag(np.diag(H) + 1e-12), g)
            r2 = res(x + s)
            if r2 @ r2 < cost:
                x, step, lam = x + s, s, max(lam / 5, 1e-9)
                break
            lam *= 10
        RZ0 = exp_so3(x[0:3]) @ RZ0; RX0 = exp_so3(x[6:9]) @ RX0; x[0:3] = 0; x[6:9] = 0
        e = frame_rms(x)
        med = np.median(e)
        k_h = med + 3 * 1.4826 * np.median(np.abs(e - med)) + 1e-3
        w = np.where(e <= k_h, 1.0, np.sqrt(k_h / e))
        if np.linalg.norm(step) < 1e-10:
            break
    r = res(x)
    J = jac(x, r)
    s2 = (r @ r) / max(len(r) - 12, 1)
    cov = s2 * np.linalg.pinv(J.T @ J)
    e = frame_rms(x)
    RZ, tZ, RX, tX = RZ0, x[3:6], RX0, x[9:12]
    return dict(R_WC=RZ, t_WC=tZ, R_BM=RX, t_BM=tX, reproj_px=e, inliers=e <= k_h, cov=cov,
                sigma=dict(rot_WC_deg=np.degrees(np.sqrt(np.diag(cov)[0:3])), t_WC_mm=1e3 * np.sqrt(np.diag(cov)[3:6]),
                           rot_BM_deg=np.degrees(np.sqrt(np.diag(cov)[6:9])), t_BM_mm=1e3 * np.sqrt(np.diag(cov)[9:12])))

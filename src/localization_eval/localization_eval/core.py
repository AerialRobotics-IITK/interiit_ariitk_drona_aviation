"""The maths of the evaluation (no ROS): series, interpolation, errors, statistics, lag, mocap -> base_link truth.

All poses are the drone's base_link in one world frame; a series is {t (N,), p (N,3), v (N,3, NaN = unknown), q (N,4 xyzw)}.
"""
import numpy as np

from magis_mocap_udp.common import body_to_drone
from magis_mocap_udp.se3 import interp_poses, quat_to_R, rpy_from_R, wrap

COLUMNS = ["t", "x", "y", "z", "vx", "vy", "vz", "qx", "qy", "qz", "qw"]


class Series(object):
    """Growing or loaded pose series."""

    def __init__(self, t=None, p=None, v=None, q=None):
        self.t = np.zeros(0) if t is None else np.asarray(t, float)
        self.p = np.zeros((0, 3)) if p is None else np.asarray(p, float)
        self.v = np.zeros((0, 3)) if v is None else np.asarray(v, float)
        self.q = np.zeros((0, 4)) if q is None else np.asarray(q, float)

    def __len__(self):
        return len(self.t)

    def rpy(self):
        return rpy_from_R(quat_to_R(self.q)) if len(self) else np.zeros((0, 3))

    def clip(self, t0, t1):
        m = (self.t >= t0) & (self.t <= t1)
        return Series(self.t[m], self.p[m], self.v[m], self.q[m])


def load_csv(path):
    """A run's CSV (t,x,y,z,vx,vy,vz,qx,qy,qz,qw; empty velocity = NaN) -> Series sorted by time, repeated stamps dropped."""
    try:
        a = np.genfromtxt(path, delimiter=",", skip_header=1)
    except (IOError, OSError, ValueError):
        return Series()
    if a.size == 0:
        return Series()
    a = np.atleast_2d(a)
    a = a[np.argsort(a[:, 0], kind="stable")]
    a = a[np.r_[True, np.diff(a[:, 0]) > 0]]
    return Series(a[:, 0], a[:, 1:4], a[:, 4:7], a[:, 7:11])


def at(series, tq, max_gap):
    """Series at the query stamps -> p (N,3), v (N,3), R (N,3,3), ok (N,): linear position / velocity, normalised-linear quaternion."""
    tq = np.asarray(tq, float)
    if len(series) < 2:
        return np.full((len(tq), 3), np.nan), np.full((len(tq), 3), np.nan), np.tile(np.eye(3), (len(tq), 1, 1)), np.zeros(len(tq), bool)
    p, R, ok = interp_poses(series.t, series.p, series.q, tq, max_gap)
    v = np.stack([np.interp(tq, series.t, series.v[:, k], left=np.nan, right=np.nan) for k in range(3)], axis=1)
    return p, v, R, ok


def errors(est, truth, max_gap=0.1, t_shift=0.0):
    """est - truth at the stamps of est (truth read at t + t_shift).
    -> dict t, ep (N,3) [m], ev (N,3) [m/s, NaN where either is unknown], er (N,3) roll/pitch/yaw [rad, wrapped]."""
    if len(est) == 0:
        return dict(t=np.zeros(0), ep=np.zeros((0, 3)), ev=np.zeros((0, 3)), er=np.zeros((0, 3)))
    p, v, R, ok = at(truth, est.t + t_shift, max_gap)
    ok &= np.all(np.isfinite(est.p), axis=1)
    return dict(t=est.t[ok], ep=est.p[ok] - p[ok], ev=est.v[ok] - v[ok],
                er=wrap(est.rpy()[ok] - rpy_from_R(R[ok])))


def _rows(e):
    e = np.asarray(e, float)
    return e[np.all(np.isfinite(e), axis=1)] if e.ndim == 2 else e[np.isfinite(e)]


def stats(e):
    """(N,3) errors -> dict per axis x/y/z and the norm: rmse, mean, p95 of |e|, max |e|; n."""
    e = _rows(e)
    if len(e) == 0:
        return None
    out = {"n": int(len(e))}
    for name, col in (("x", e[:, 0]), ("y", e[:, 1]), ("z", e[:, 2]), ("norm", np.linalg.norm(e, axis=1))):
        out[name] = dict(rmse=float(np.sqrt(np.mean(col ** 2))), mean=float(np.mean(col)),
                         p95=float(np.percentile(np.abs(col), 95)), max=float(np.max(np.abs(col))))
    return out


def estimate_lag(est, truth, span=0.3, step=0.005, max_gap=0.1):
    """The time shift of the truth (s) that minimises the position RMSE of est: est(t) ~ truth(t + shift).
    Positive = the estimate is late with respect to the truth stamps. -> (shift, rmse at shift, rmse at 0)."""
    best, at_zero = None, None
    for s in np.arange(-span, span + 1e-9, step):
        e = _rows(errors(est, truth, max_gap, t_shift=s)["ep"])
        if len(e) < 30:
            continue
        r = float(np.sqrt(np.mean(np.sum(e ** 2, axis=1))))
        if abs(s) < 1e-9:
            at_zero = r
        if best is None or r < best[1]:
            best = (float(s), r)
    if best is None:
        return None
    return best[0], best[1], at_zero


def coverage(t, t_start, t_end, max_gap=0.2):
    """Fraction of [t_start, t_end] covered by samples closer together than max_gap (the output of the EKF stops when it is lost)."""
    if len(t) < 2 or t_end <= t_start:
        return 0.0
    t = np.asarray(t)
    d = np.diff(t)
    return float(np.sum(d[d <= max_gap]) / (t_end - t_start))


# ---------------------------------------------------------------------------------- mocap -> base_link


def drone_body_truth(p_WB, q_WB, v_WB, w_WB, offset_b=(0.0, 0.0, 0.0)):
    """Mocap rigid body of the DRONE itself -> its base_link: (p, q xyzw, v, w_body).
    base_link sits at offset_b (in the axes of the body) from the body origin and has the body's orientation; with offset 0 the body IS
    base_link. The velocity of the base_link point is v_body + w x r (lever arm). v_WB / w_WB may be None."""
    p_WB = np.asarray(p_WB, float)
    R_WB = quat_to_R(np.asarray(q_WB, float))
    r = R_WB @ np.asarray(offset_b, float)
    p = p_WB + r
    v = w_body = None
    if v_WB is not None:
        w_world = np.zeros(3) if w_WB is None else np.asarray(w_WB, float)
        v = np.asarray(v_WB, float) + np.cross(w_world, r)
        w_body = R_WB.T @ w_world
    return p, np.asarray(q_WB, float) / max(np.linalg.norm(q_WB), 1e-12), v, w_body


def base_link_truth(p_WB, q_WB, v_WB, w_WB, R_BM, t_BM, dz=0.032):
    """Mocap rigid body of the ArUco plate -> the drone base_link: (p, q xyzw, v, w_body).
    The plate frame sits on the body with T_BM (from mocap_extrinsics); base_link is dz below the plate along its normal.
    The velocity of the base_link point is v_body + w x r (lever arm). v_WB / w_WB may be None."""
    from magis_mocap_udp.se3 import R_to_quat
    p_WB = np.asarray(p_WB, float)
    R_WB = quat_to_R(np.asarray(q_WB, float))
    R_Wb, p_Wb = body_to_drone(R_WB, p_WB, np.asarray(R_BM, float), np.asarray(t_BM, float), dz)
    q = R_to_quat(R_Wb)
    v = w_body = None
    if v_WB is not None:
        w_world = np.zeros(3) if w_WB is None else np.asarray(w_WB, float)
        v = np.asarray(v_WB, float) + np.cross(w_world, p_Wb - p_WB)
        w_body = R_Wb.T @ w_world
    return p_Wb, q, v, w_body

"""Velocity tracker: the cmd_vel each drone gets from the formation executor. No ROS.

    v_raw = v_ff + kp * (p_ref - p)            feedforward of the smooth trajectory + position P
    v_raw limited to vmax_xy (horizontal norm) and vmax_z
    v_cmd slew limited: |dv/dt| <= a_max (horizontal), a_max_z (vertical)
    yaw rate = clamp(yaw_kp * wrap(yaw_ref - yaw)), slew limited by yaw_acc

The slew limit keeps cmd_vel continuous when a drone switches between hold and move, when the plan
changes or after a freeze, so magis_control never sees a velocity step. On top of it magis_control
runs its own velocity PID, jerk limit and tilt clamp.
"""
import math
from dataclasses import dataclass
from typing import Tuple

XYZ = Tuple[float, float, float]


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


@dataclass
class TrackerParams:
    kp: float = 1.0            # 1/s, position error -> velocity
    vmax_xy: float = 0.5       # m/s
    vmax_z: float = 0.3        # m/s
    a_max: float = 0.6         # m/s^2, horizontal slew of the command
    a_max_z: float = 0.4       # m/s^2
    yaw_kp: float = 1.0        # 1/s
    max_yaw_rate: float = 0.5  # rad/s
    yaw_acc: float = 1.0       # rad/s^2


class VelocityTracker:
    def __init__(self, p: TrackerParams):
        self.p = p
        self.v = [0.0, 0.0, 0.0]
        self.w = 0.0

    def reset(self, v: XYZ = (0.0, 0.0, 0.0), w: float = 0.0) -> None:
        self.v, self.w = list(v), w

    def update(self, pos: XYZ, yaw: float, ref: XYZ, v_ff: XYZ, yaw_ref: float, dt: float) -> Tuple[float, ...]:
        p = self.p
        raw = [v_ff[k] + p.kp * (ref[k] - pos[k]) for k in range(3)]
        n = math.hypot(raw[0], raw[1])
        if n > p.vmax_xy:
            raw[0], raw[1] = raw[0] * p.vmax_xy / n, raw[1] * p.vmax_xy / n
        raw[2] = max(-p.vmax_z, min(p.vmax_z, raw[2]))

        dx, dy = raw[0] - self.v[0], raw[1] - self.v[1]
        step = p.a_max * dt
        dn = math.hypot(dx, dy)
        if dn > step:
            dx, dy = dx * step / dn, dy * step / dn
        dz = max(-p.a_max_z * dt, min(p.a_max_z * dt, raw[2] - self.v[2]))
        self.v = [self.v[0] + dx, self.v[1] + dy, self.v[2] + dz]

        w_raw = max(-p.max_yaw_rate, min(p.max_yaw_rate, p.yaw_kp * wrap_pi(yaw_ref - yaw)))
        self.w += max(-p.yaw_acc * dt, min(p.yaw_acc * dt, w_raw - self.w))
        return self.v[0], self.v[1], self.v[2], self.w

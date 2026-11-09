"""Cascade controller core: plain Python, no ROS, so it can be unit tested and simulated.

    position sp --P--> velocity sp --PID--> accel sp (world) --yaw rotation--> tilt (roll, pitch)
                                                                  --> stick us --> firmware
    yaw sp --P--> turn rate --> stick us                                       (angle + rate + mixer)
    z sp --P--> climb rate --> throttle stick us                               (firmware alt hold)

World frame is ENU, body frame FLU. The firmware owns the angle P, the rate PID and the mixer
(the right half of the usual multicopter architecture), so this stops at the stick values.
Sign conventions (magis_bringup README, section 6): pitch + = nose down = flies forward,
roll + = right side down = flies right, yaw + = clockwise, throttle + = climb.
"""
import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

G = 9.80665
CENTRE = 1500


def clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else hi if x > hi else x


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def roll_pitch_from_quat(x: float, y: float, z: float, w: float) -> Tuple[float, float]:
    """ZYX Euler roll and pitch (rad) of an FLU body in ENU: + roll = right side down,
    + pitch = nose down (the stick sign conventions)."""
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(clamp(2.0 * (w * y - z * x), -1.0, 1.0))
    return roll, pitch


def limit_norm(v: Tuple[float, float], limit: float) -> Tuple[float, float]:
    n = math.hypot(v[0], v[1])
    if n <= limit or n < 1e-9:
        return v
    s = limit / n
    return (v[0] * s, v[1] * s)


@dataclass
class Params:
    pos_kp_xy: float = 1.0
    pos_kp_z: float = 1.0
    max_vel_xy: float = 1.0
    max_vel_z: float = 0.4
    vel_kp_xy: float = 2.0      # a stiffer set (3.0 / 1.5 / 1.0) is better on Gazebo odometry but RINGS on the camera odometry: README
    vel_ki_xy: float = 0.5
    vel_kd_xy: float = 0.0
    vel_d_lpf_hz: float = 5.0
    vel_i_max: float = 3.0
    max_accel_xy: float = 4.0
    max_accel_slew: float = 20.0
    max_tilt_deg: float = 20.0
    stick_per_deg: float = 14.0           # used only when the tilt map below is empty
    # measured tilt map (magis_bringup README, section 6): |tilt| deg -> |stick| us from 1500.
    # Not linear above ~12 deg (more degrees per us); the firmware saturates at ~22 deg.
    tilt_map_deg: List[float] = field(default_factory=lambda: [0.0, 1.3, 4.2, 7.2, 12.4, 17.6, 22.0])
    tilt_map_us: List[float] = field(default_factory=lambda: [0.0, 20.0, 60.0, 100.0, 150.0, 200.0, 300.0])
    drag_ff_xy: float = 0.85              # 1/s, accel feedforward = drag_ff_xy * velocity setpoint
    vel_pos_kp: float = 0.0               # 1/s, velocity mode: pull back onto the path of the
    vel_pos_max: float = 1.0              # commanded velocity (0 = off); correction capped, m/s
    yaw_kp: float = 1.5
    max_yaw_rate: float = 1.0
    stick_per_rad_s: float = 375.0
    stick_per_mps_z: float = 430.0
    throttle_deadband: float = 42.0       # us: the smallest throttle step; the firmware ignores <= 40
    z_hold_deadband: float = 0.005        # m/s: below this the throttle stick is centred (altitude hold)
    z_pulse_period: float = 0.1           # s: climb rates below the smallest step are pulsed (0 = off)
    # z_mode 'direct': the firmware runs in manual throttle (ANGLE, altitude hold off) and this
    # controller flies z itself: vertical velocity PI -> acceleration -> throttle stick (the motor
    # power: rcCommand = 1100 + 0.9 (stick - 1000)), closed on odom like x / y. 'althold': the
    # throttle stick is a climb-rate request to the firmware altitude hold (the settings above).
    z_mode: str = "althold"
    hover_stick: float = 1500.0           # us, manual-throttle stick that hovers level (feedforward)
    stick_zero_thrust: float = 1000.0     # us, stick of ~zero thrust (tilt compensation scales from it)
    stick_per_mps2_z: float = 50.0        # us per m/s^2 of vertical acceleration (~(hover - zero) / g)
    vel_kp_z: float = 3.0                 # 1/s, vertical velocity error -> acceleration
    vel_ki_z: float = 1.5                 # 1/s^2, integrator trims hover throttle, battery, ground effect
    vel_i_max_z: float = 3.0              # m/s^2, integrator clamp
    max_accel_z: float = 3.0              # m/s^2, commanded vertical acceleration cap
    z_stick_min: float = 1300.0           # us, direct mode stick range: never near idle in the air,
    z_stick_max: float = 1800.0           # never a full-power climb
    z_stick_slew: float = 800.0           # us/s, throttle stick rate limit (no steps)


@dataclass
class State:
    pos: Tuple[float, float, float]
    vel: Tuple[float, float, float]   # world frame
    yaw: float
    roll: float = 0.0                 # rad, FLU: + = right side down (telemetry only)
    pitch: float = 0.0                # rad, FLU: + = nose down (telemetry only)


@dataclass
class Setpoint:
    """mode 'position': pos + yaw are used. mode 'velocity': vel (world) + yaw_rate are used."""
    mode: str = "position"
    pos: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    yaw: float = 0.0
    vel: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    yaw_rate: float = 0.0


@dataclass
class Output:
    roll: int = CENTRE
    pitch: int = CENTRE
    throttle: int = CENTRE
    yaw: int = CENTRE
    # debug / telemetry
    vel_sp: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    accel_sp: Tuple[float, float] = (0.0, 0.0)
    roll_deg: float = 0.0
    pitch_deg: float = 0.0


@dataclass
class Cascade:
    p: Params = field(default_factory=Params)

    def __post_init__(self):
        self.reset()

    def reset(self):
        self._z_hold = None          # altitude held in velocity mode while no climb is commanded
        self._i = [0.0, 0.0]
        self._a = [0.0, 0.0]
        self._prev_v = None
        self._d = [0.0, 0.0]
        self._path = None             # velocity mode: integrated commanded position
        self.z_direct = False         # set by the node once the firmware is in manual throttle
        self._z_slot = None           # throttle pulses: time into the current slot (None = new slot now)
        self._z_err = 0.0             # m: climb wanted but not yet flown (sigma-delta accumulator)
        self._z_dir = 0               # -1 / 0 / +1: smallest step down / centred / up in this slot
        self._iz = 0.0                # direct z: velocity integrator (m/s^2)
        self._zstick = None           # direct z: last throttle stick (slew limit), None = not started

    def tilt_to_stick_us(self, deg: float) -> float:
        """Signed tilt (deg) -> signed stick offset (us) through the measured map (or linear)."""
        p = self.p
        xs, ys = p.tilt_map_deg, p.tilt_map_us
        if len(xs) < 2 or len(xs) != len(ys):
            return p.stick_per_deg * deg
        a = abs(deg)
        for k in range(1, len(xs)):
            if a <= xs[k] or k == len(xs) - 1:
                f = (a - xs[k - 1]) / (xs[k] - xs[k - 1])
                return math.copysign(ys[k - 1] + f * (ys[k] - ys[k - 1]), deg)
        return 0.0

    # ---- stages (public so each can be tested alone) -----------------------------------------
    def position_to_velocity(self, st: State, sp: Setpoint) -> Tuple[float, float, float]:
        p = self.p
        vx = p.pos_kp_xy * (sp.pos[0] - st.pos[0])
        vy = p.pos_kp_xy * (sp.pos[1] - st.pos[1])
        vx, vy = limit_norm((vx, vy), p.max_vel_xy)
        vz = clamp(p.pos_kp_z * (sp.pos[2] - st.pos[2]), -p.max_vel_z, p.max_vel_z)
        return (vx, vy, vz)

    def velocity_mode_climb(self, st: State, vz_cmd: float) -> float:
        """Climb rate set point of the velocity mode. A commanded climb (or descent) is passed on. With none commanded
        the altitude where it started is HELD with the odometry z (the same P loop as in position mode): leaving the
        throttle centred lets the firmware's altitude hold alone fight the lift that is lost when the drone tilts to
        accelerate, and it sags (10 cm at 0.25 m/s measured in the simulator)."""
        p = self.p
        if abs(vz_cmd) < p.z_hold_deadband:
            if self._z_hold is None:
                self._z_hold = st.pos[2]
            return clamp(p.pos_kp_z * (self._z_hold - st.pos[2]), -p.max_vel_z, p.max_vel_z)
        self._z_hold = None
        return clamp(vz_cmd, -p.max_vel_z, p.max_vel_z)

    def velocity_to_accel(self, st: State, vel_sp, dt: float) -> Tuple[float, float]:
        p = self.p
        amax = min(p.max_accel_xy, G * math.tan(math.radians(p.max_tilt_deg)))
        ex, ey = vel_sp[0] - st.vel[0], vel_sp[1] - st.vel[1]

        # D on the measurement (no kick on setpoint steps), low-passed
        if self._prev_v is not None and dt > 0.0 and p.vel_kd_xy > 0.0:
            alpha = dt / (dt + 1.0 / (2.0 * math.pi * max(p.vel_d_lpf_hz, 1e-3)))
            for k in range(2):
                raw = -(st.vel[k] - self._prev_v[k]) / dt
                self._d[k] += alpha * (raw - self._d[k])
        self._prev_v = (st.vel[0], st.vel[1])

        # feedforward: the acceleration needed just to hold vel_sp against (linear) drag
        ax = p.vel_kp_xy * ex + self._i[0] + p.vel_kd_xy * self._d[0] + p.drag_ff_xy * vel_sp[0]
        ay = p.vel_kp_xy * ey + self._i[1] + p.vel_kd_xy * self._d[1] + p.drag_ff_xy * vel_sp[1]
        sat = math.hypot(ax, ay) > amax
        # conditional integration: do not wind up while saturated, unless it unwinds
        for k, e, a in ((0, ex, ax), (1, ey, ay)):
            if not sat or e * a < 0.0:
                self._i[k] = clamp(self._i[k] + p.vel_ki_xy * e * dt, -p.vel_i_max, p.vel_i_max)
        ax, ay = limit_norm((ax, ay), amax)

        # jerk limit
        step = p.max_accel_slew * dt
        dx, dy = limit_norm((ax - self._a[0], ay - self._a[1]), step)
        self._a = [self._a[0] + dx, self._a[1] + dy]
        return (self._a[0], self._a[1])

    def accel_to_attitude(self, accel, yaw: float) -> Tuple[float, float]:
        """World horizontal accel + yaw -> (roll_deg, pitch_deg), clamped to max_tilt_deg."""
        c, s = math.cos(yaw), math.sin(yaw)
        a_fwd = c * accel[0] + s * accel[1]
        a_left = -s * accel[0] + c * accel[1]
        m = self.p.max_tilt_deg
        pitch = clamp(math.degrees(math.atan2(a_fwd, G)), -m, m)           # + = nose down = forward
        roll = clamp(-math.degrees(math.atan2(a_left, G)), -m, m)          # + = right down = right
        return roll, pitch

    def climb_to_throttle(self, vz: float, dt: float = 0.0) -> int:
        """Climb rate (m/s) -> throttle stick (us). The firmware altitude hold ignores sticks within
        +-40 us of centre, so the smallest climb it can be asked for is v_min = throttle_deadband /
        stick_per_mps_z (~0.1 m/s). Faster climbs map linearly. Slower ones (the small corrections a
        position loop sends while hovering) are pulse modulated: every z_pulse_period s the stick is
        set to the smallest step up, down or centre, chosen so the average climb equals vz (first
        order sigma-delta). Without it a 0.03 m/s request became a 0.1 m/s jump: bursts and limit
        cycles in z. z_pulse_period = 0 (or dt = 0): the old jump to the smallest step."""
        p = self.p
        step = p.throttle_deadband
        v_min = step / p.stick_per_mps_z
        if abs(vz) < p.z_hold_deadband:
            self._z_slot, self._z_err, self._z_dir = None, 0.0, 0
            return CENTRE
        if abs(vz) >= v_min or p.z_pulse_period <= 0.0 or dt <= 0.0:
            self._z_slot, self._z_err, self._z_dir = None, 0.0, 0
            return stick(CENTRE + math.copysign(max(step, p.stick_per_mps_z * abs(vz)), vz))
        T = p.z_pulse_period
        if self._z_slot is None or self._z_slot >= T - 1e-9:     # start of a slot: decide it
            self._z_slot = 0.0
            self._z_err += vz * T                                 # climb wanted during this slot
            self._z_dir = 1 if self._z_err >= 0.5 * v_min * T else -1 if self._z_err <= -0.5 * v_min * T else 0
            self._z_err -= self._z_dir * v_min * T                # minus what the slot will fly
            self._z_err = clamp(self._z_err, -v_min * T, v_min * T)
        self._z_slot += dt
        return stick(CENTRE + self._z_dir * step) if self._z_dir else CENTRE

    def _tilt_cos(self, st: State) -> float:
        """cos of the measured tilt, floored at max_tilt + 5 deg (bounded tilt compensation)."""
        floor = math.cos(math.radians(min(self.p.max_tilt_deg + 5.0, 45.0)))
        return max(math.cos(st.roll) * math.cos(st.pitch), floor)

    def start_direct(self, st: State, stick_now: float = CENTRE) -> None:
        """Begin direct z from the stick the firmware sees now (bumpless): the integrator is set so
        the first output is stick_now at the current tilt."""
        p = self.p
        k = max(p.stick_per_mps2_z, 1e-6)
        self._iz = clamp(((stick_now - p.stick_zero_thrust) * self._tilt_cos(st)
                          - (p.hover_stick - p.stick_zero_thrust)) / k, -p.vel_i_max_z, p.vel_i_max_z)
        self._zstick = float(stick_now)

    def velocity_to_throttle_direct(self, st: State, vz_sp: float, dt: float) -> int:
        """Direct z: vertical velocity PI (conditional integration) -> acceleration -> thrust stick,
        hover feedforward, divided by cos(tilt) so leaning does not sink the drone, clamped and
        slew limited."""
        p = self.p
        if self._zstick is None:
            self.start_direct(st)
        ez = vz_sp - st.vel[2]
        az = p.vel_kp_z * ez + self._iz
        if abs(az) <= p.max_accel_z or ez * az < 0.0:
            self._iz = clamp(self._iz + p.vel_ki_z * ez * dt, -p.vel_i_max_z, p.vel_i_max_z)
        az = clamp(az, -p.max_accel_z, p.max_accel_z)
        u = p.stick_zero_thrust + (p.hover_stick - p.stick_zero_thrust + p.stick_per_mps2_z * az) / self._tilt_cos(st)
        u = clamp(u, p.z_stick_min, p.z_stick_max)
        step = p.z_stick_slew * dt
        self._zstick += clamp(u - self._zstick, -step, step)
        return stick(self._zstick)

    def yaw_rate_to_stick(self, w: float) -> int:
        return stick(CENTRE - self.p.stick_per_rad_s * clamp(w, -self.p.max_yaw_rate, self.p.max_yaw_rate))

    # ---- full loop ---------------------------------------------------------------------------
    def update(self, st: State, sp: Setpoint, dt: float) -> Output:
        p = self.p
        if sp.mode == "velocity":
            vx, vy = limit_norm((sp.vel[0], sp.vel[1]), p.max_vel_xy)
            vel_sp = (vx, vy, self.velocity_mode_climb(st, sp.vel[2]))
            w = sp.yaw_rate
        else:
            self._z_hold = None
            vel_sp = self.position_to_velocity(st, sp)
            w = p.yaw_kp * wrap_pi(sp.yaw - st.yaw)
        accel = self.velocity_to_accel(st, vel_sp, dt)
        roll, pitch = self.accel_to_attitude(accel, st.yaw)
        return Output(roll=stick(CENTRE + self.tilt_to_stick_us(roll)),
                      pitch=stick(CENTRE + self.tilt_to_stick_us(pitch)),
                      throttle=(self.velocity_to_throttle_direct(st, vel_sp[2], dt) if self.z_direct
                                else self.climb_to_throttle(vel_sp[2], dt)),
                      yaw=self.yaw_rate_to_stick(w),
                      vel_sp=vel_sp, accel_sp=accel, roll_deg=roll, pitch_deg=pitch)


# ---- tracking error -----------------------------------------------------------------------------
Vec3 = Tuple[float, float, float]


class AccelEstimator:
    """Measured acceleration: finite difference of the odom velocity, first-order low-passed.

    Feed it every odom sample with that sample's own timestamp (not the control tick), so a
    repeated sample does not read as zero acceleration followed by a spike.
    """

    def __init__(self, lpf_hz: float = 5.0):
        self.lpf_hz = lpf_hz
        self.reset()

    def reset(self):
        self._t = None
        self._v = None
        self.accel: Vec3 = (0.0, 0.0, 0.0)

    def update(self, t: float, vel: Vec3) -> Vec3:
        if self._t is not None:
            dt = t - self._t
            if dt <= 0.0:                    # duplicate / out of order stamp
                return self.accel
            if dt > 0.5:                     # gap: restart the difference, keep the last estimate
                self._t, self._v = t, vel
                return self.accel
            alpha = dt / (dt + 1.0 / (2.0 * math.pi * max(self.lpf_hz, 1e-3)))
            self.accel = tuple(a + alpha * ((v - v0) / dt - a)
                               for a, v, v0 in zip(self.accel, vel, self._v))
        self._t, self._v = t, vel
        return self.accel


@dataclass
class ErrorStats:
    """Running RMS and max of the error norm since the last reset."""
    n: int = 0
    sq: float = 0.0
    max: float = 0.0

    def add(self, e: Vec3):
        m = math.sqrt(e[0] ** 2 + e[1] ** 2 + e[2] ** 2)
        self.n += 1
        self.sq += m * m
        self.max = max(self.max, m)

    @property
    def rms(self) -> float:
        return math.sqrt(self.sq / self.n) if self.n else 0.0


@dataclass
class Tracking:
    """One sample: reference (what was asked), measured (what the drone did), error = ref - meas.
    All in the world frame (ENU); yaw in rad."""
    pos_ref: Vec3
    vel_ref: Vec3
    acc_ref: Vec3
    pos_meas: Vec3
    vel_meas: Vec3
    acc_meas: Vec3
    yaw_ref: float
    yaw_meas: float
    tilt_cmd: Tuple[float, float] = (0.0, 0.0)    # (roll, pitch) deg commanded to the firmware
    tilt_meas: Tuple[float, float] = (0.0, 0.0)   # (roll, pitch) deg measured (odom attitude)

    @property
    def pos_err(self) -> Vec3:
        return tuple(r - m for r, m in zip(self.pos_ref, self.pos_meas))

    @property
    def vel_err(self) -> Vec3:
        return tuple(r - m for r, m in zip(self.vel_ref, self.vel_meas))

    @property
    def acc_err(self) -> Vec3:
        return tuple(r - m for r, m in zip(self.acc_ref, self.acc_meas))

    @property
    def yaw_err(self) -> float:
        return wrap_pi(self.yaw_ref - self.yaw_meas)


# Layout of controller/tracking (std_msgs/Float64MultiArray, one message per control tick).
TRACKING_FIELDS = (["t", "mode"]          # t: controller clock s, mode: 0 position, 1 velocity
                   + ["%s_%s_%s" % (g, k, a) for g in ("ref", "meas", "err")
                      for k in ("pos", "vel", "acc") for a in "xyz"]
                   + ["yaw_ref", "yaw_meas", "yaw_err"]
                   + ["tilt_cmd_roll", "tilt_cmd_pitch", "tilt_meas_roll", "tilt_meas_pitch"])  # deg


def tracking_row(t: float, mode: str, tr: "Tracking"):
    vals = [t, 1.0 if mode == "velocity" else 0.0]
    for g in (("pos_ref", "vel_ref", "acc_ref"), ("pos_meas", "vel_meas", "acc_meas"),
              ("pos_err", "vel_err", "acc_err")):
        for name in g:
            vals.extend(getattr(tr, name))
    vals += [tr.yaw_ref, tr.yaw_meas, tr.yaw_err]
    vals += list(tr.tilt_cmd) + list(tr.tilt_meas)
    return [float(v) for v in vals]


class Tracker:
    """Reference vs achieved position, velocity, acceleration (and yaw).

    References, per mode:
      position mode: pos = the cmd_pos you gave, yaw = its yaw,
                     vel = the position loop's velocity setpoint (Output.vel_sp)
      velocity mode: vel = the cmd_vel you gave, yaw rate likewise; pos and yaw are that velocity
                     integrated from where the drone was when velocity mode started, i.e. where
                     it would be had it tracked the command perfectly; or, when the sender
                     also publishes cmd_ref (magis_formation does), its position and yaw
      both:          acc xy = the acceleration the controller expects the drone to achieve:
                     its setpoint (Output.accel_sp, i.e. the tilt) minus the drag it models,
                     drag_ff * measured velocity (with drag_ff = 0: the setpoint itself),
                     acc z = derivative of the z velocity reference (the firmware altitude hold
                     owns z, so there is no commanded z acceleration)
    """

    def __init__(self, accel_lpf_hz: float = 5.0, drag_ff: float = 0.0):
        self.accel_lpf_hz = accel_lpf_hz
        self.drag_ff = drag_ff
        self.reset()

    def reset(self):
        self._mode = None
        self._pos_ref = None
        self._yaw_ref = 0.0
        self._prev_vz = None
        self._az = 0.0
        self.stats = {k: ErrorStats() for k in ("pos", "vel", "acc", "yaw")}
        self.last = None

    def update(self, st: State, sp: Setpoint, out: Output, acc_meas: Vec3, dt: float,
               ref: Optional[Tuple[Vec3, float]] = None) -> Tracking:
        """ref: in velocity mode, the (position, yaw) the cmd_vel sender is steering toward
        (cmd_ref topic). When given it replaces the integrated reference, so velocity commands
        the controller deliberately does not act on (z / yaw deadbands) do not read as error."""
        if sp.mode == "velocity" and ref is not None:
            self._pos_ref, self._yaw_ref = tuple(ref[0]), ref[1]
            vel_ref = tuple(sp.vel)
        elif sp.mode == "velocity":
            if self._mode != "velocity":
                self._pos_ref, self._yaw_ref = st.pos, st.yaw
            else:
                self._pos_ref = tuple(p + v * dt for p, v in zip(self._pos_ref, sp.vel))
                self._yaw_ref = wrap_pi(self._yaw_ref + sp.yaw_rate * dt)
            vel_ref = tuple(sp.vel)
        else:
            self._pos_ref, self._yaw_ref = tuple(sp.pos), sp.yaw
            vel_ref = tuple(out.vel_sp)
        self._mode = sp.mode

        if self._prev_vz is not None and dt > 0.0:
            alpha = dt / (dt + 1.0 / (2.0 * math.pi * max(self.accel_lpf_hz, 1e-3)))
            self._az += alpha * ((vel_ref[2] - self._prev_vz) / dt - self._az)
        self._prev_vz = vel_ref[2]

        tr = Tracking(pos_ref=self._pos_ref, vel_ref=vel_ref,
                      acc_ref=(out.accel_sp[0] - self.drag_ff * st.vel[0],
                               out.accel_sp[1] - self.drag_ff * st.vel[1], self._az),
                      pos_meas=tuple(st.pos), vel_meas=tuple(st.vel), acc_meas=tuple(acc_meas),
                      yaw_ref=self._yaw_ref, yaw_meas=st.yaw,
                      tilt_cmd=(out.roll_deg, out.pitch_deg),
                      tilt_meas=(math.degrees(st.roll), math.degrees(st.pitch)))
        self.stats["pos"].add(tr.pos_err)
        self.stats["vel"].add(tr.vel_err)
        self.stats["acc"].add(tr.acc_err)
        self.stats["yaw"].add((tr.yaw_err, 0.0, 0.0))
        self.last = tr
        return tr

    def summary(self) -> str:
        s = self.stats
        return ("tracking error over %d samples (RMS / max): pos %.3f / %.3f m, vel %.3f / %.3f m/s, "
                "acc %.3f / %.3f m/s^2, yaw %.1f / %.1f deg"
                % (s["pos"].n, s["pos"].rms, s["pos"].max, s["vel"].rms, s["vel"].max,
                   s["acc"].rms, s["acc"].max, math.degrees(s["yaw"].rms), math.degrees(s["yaw"].max)))


def stick(us: float) -> int:
    """Stick value in us, clamped to 1000..2000 (never 0, which would release the channel)."""
    return int(round(clamp(us, 1000.0, 2000.0)))

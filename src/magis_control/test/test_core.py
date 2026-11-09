import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from magis_control.core import (CENTRE, G, AccelEstimator, Cascade, Output, Params,  # noqa: E402
                                Setpoint, State, Tracker, wrap_pi, yaw_from_quat)


def test_wrap_and_quat():
    assert abs(wrap_pi(3 * math.pi) - math.pi) < 1e-9 or abs(wrap_pi(3 * math.pi) + math.pi) < 1e-9
    h = math.pi / 4
    assert abs(yaw_from_quat(0, 0, math.sin(h / 2), math.cos(h / 2)) - h) < 1e-9


def test_signs_yaw_zero():
    c = Cascade()
    roll, pitch = c.accel_to_attitude((1.0, 0.0), 0.0)     # accelerate forward (+x)
    assert pitch > 0 and abs(roll) < 1e-9                  # nose down
    roll, pitch = c.accel_to_attitude((0.0, 1.0), 0.0)     # accelerate left (+y)
    assert roll < 0 and abs(pitch) < 1e-9                  # left side down


def test_yaw_rotation():
    c = Cascade()
    # facing +y (yaw 90 deg): world +y is forward
    roll, pitch = c.accel_to_attitude((0.0, 1.0), math.pi / 2)
    assert pitch > 0 and abs(roll) < 1e-6


def test_small_climb_rates_are_pulsed():
    """Below the smallest step (42 us = 0.098 m/s) the stick pulses: the average climb equals the
    command, each pulse lasts a whole slot (0.1 s), and nothing else than centre / +-42 us is sent."""
    c = Cascade()
    v_min = 42.0 / 430.0
    for vz in (0.03, -0.03, 0.06, 0.01, -0.08):
        c.reset()
        sticks = [c.climb_to_throttle(vz, 0.02) for _ in range(2500)]           # 50 s at 50 Hz
        assert set(sticks) <= {CENTRE, CENTRE + 42, CENTRE - 42}
        mean = sum((s - CENTRE) / 42.0 * v_min for s in sticks) / len(sticks)
        assert abs(mean - vz) < 0.002, (vz, mean)
        runs, k = [], 0                                                          # pulse lengths
        while k < len(sticks):
            j = k
            while j < len(sticks) and sticks[j] == sticks[k]:
                j += 1
            if sticks[k] != CENTRE:
                runs.append(j - k)
            k = j
        assert runs and min(runs) >= 5                                           # >= 0.1 s each
    c.reset()
    assert c.climb_to_throttle(0.002, 0.02) == CENTRE                           # below z_hold_deadband
    assert c.climb_to_throttle(0.2, 0.02) == CENTRE + 86                        # fast: linear as before
    off = Cascade(Params(z_pulse_period=0.0))
    assert off.climb_to_throttle(0.03, 0.02) == CENTRE + 42                     # pulses off: old jump


def test_tilt_clamp_and_sticks():
    c = Cascade(Params(max_tilt_deg=10.0))
    roll, pitch = c.accel_to_attitude((50.0, 0.0), 0.0)
    assert abs(pitch - 10.0) < 1e-9
    st = State((0, 0, 1), (0, 0, 0), 0.0)
    out = Cascade().update(st, Setpoint(mode="velocity", vel=(1, 0, 0)), 0.02)
    assert 1000 <= out.pitch <= 2000 and out.pitch > CENTRE and out.roll == CENTRE
    assert out.throttle == CENTRE and out.yaw == CENTRE


def test_throttle_and_yaw_sticks():
    c = Cascade()
    assert c.climb_to_throttle(0.0) == CENTRE
    assert c.climb_to_throttle(0.2) == CENTRE + 86
    assert c.climb_to_throttle(0.05) == CENTRE + 42           # no dt: jumps to the smallest step
    assert c.climb_to_throttle(-0.2) == CENTRE - 86
    assert c.yaw_rate_to_stick(0.5) < CENTRE                  # ccw positive -> stick below centre
    for v in (-9, 9):
        assert 1000 <= c.climb_to_throttle(v) <= 2000


def test_yaw_position_mode_shortest_way():
    c = Cascade()
    st = State((0, 0, 1), (0, 0, 0), math.radians(170))
    out = c.update(st, Setpoint(mode="position", pos=(0, 0, 1), yaw=math.radians(-170)), 0.02)
    assert out.yaw < CENTRE                                   # +20 deg ccw


def simulate(c, sp_fn, seconds=20.0, dt=0.02, wind=(0.0, 0.0), yaw=0.3, tau=0.15, start=(0.0, 0.0),
             drag=0.85):
    """Point mass: tilt angle follows the command with a first-order lag, a = g tan(tilt) - drag v.
    drag 0.85/s is what the Gazebo model shows (and what the default drag_ff_xy compensates)."""
    x, y, vx, vy = start[0], start[1], 0.0, 0.0
    roll_a = pitch_a = 0.0
    log = []
    for k in range(int(seconds / dt)):
        out = c.update(State((x, y, 1.0), (vx, vy, 0.0), yaw), sp_fn(k * dt), dt)
        roll_a += dt / tau * (out.roll_deg - roll_a)
        pitch_a += dt / tau * (out.pitch_deg - pitch_a)
        a_fwd = G * math.tan(math.radians(pitch_a))
        a_left = -G * math.tan(math.radians(roll_a))
        ax = math.cos(yaw) * a_fwd - math.sin(yaw) * a_left + wind[0] - drag * vx
        ay = math.sin(yaw) * a_fwd + math.cos(yaw) * a_left + wind[1] - drag * vy
        vx += ax * dt
        vy += ay * dt
        x += vx * dt
        y += vy * dt
        log.append((x, y, vx, vy))
    return log


def test_position_step_converges():
    log = simulate(Cascade(), lambda t: Setpoint(mode="position", pos=(2.0, -1.0, 1.0)))
    x, y, vx, vy = log[-1]
    assert abs(x - 2.0) < 0.03 and abs(y + 1.0) < 0.03 and math.hypot(vx, vy) < 0.02
    assert max(math.hypot(v[2], v[3]) for v in log) < 1.15   # velocity cap respected (+ overshoot)


def test_wind_rejected_by_integrator():
    log = simulate(Cascade(), lambda t: Setpoint(mode="position", pos=(0.0, 0.0, 1.0)),
                   seconds=40.0, wind=(0.4, -0.3))
    assert math.hypot(log[-1][0], log[-1][1]) < 0.03


def test_velocity_tracking():
    log = simulate(Cascade(), lambda t: Setpoint(mode="velocity", vel=(0.5, 0.0, 0.0)), seconds=15.0)
    # world vx tracks 0.5 even though the drone is yawed 0.3 rad
    assert abs(log[-1][2] - 0.5) < 0.02 and abs(log[-1][3]) < 0.02


def test_no_windup_when_saturated():
    c = Cascade()
    st = State((0, 0, 1), (0, 0, 0), 0.0)
    for _ in range(2000):                                     # stuck: huge error, no motion
        c.update(st, Setpoint(mode="position", pos=(100.0, 0.0, 1.0)), 0.02)
    assert abs(c._i[0]) <= c.p.vel_i_max + 1e-9


def test_accel_slew_limited():
    c = Cascade()
    st = State((0, 0, 1), (0, 0, 0), 0.0)
    out = c.update(st, Setpoint(mode="velocity", vel=(1, 0, 0)), 0.02)
    assert math.hypot(*out.accel_sp) <= c.p.max_accel_slew * 0.02 + 1e-9


def test_velocity_mode_holds_altitude_without_a_climb_command():
    c = Cascade()
    sp = Setpoint(mode="velocity", vel=(0.3, 0.0, 0.0))
    first = c.update(State((0.0, 0.0, 1.00), (0.3, 0.0, 0.0), 0.0), sp, 0.02)       # the altitude to hold is taken here: 1.00 m
    assert first.throttle == CENTRE
    low = c.update(State((0.1, 0.0, 0.90), (0.3, 0.0, 0.0), 0.0), sp, 0.02)         # sagged 10 cm: climb
    high = c.update(State((0.2, 0.0, 1.10), (0.3, 0.0, 0.0), 0.0), sp, 0.02)        # 10 cm too high: descend
    assert low.throttle > CENTRE + 40 and high.throttle < CENTRE - 40
    assert abs(low.vel_sp[2] - 0.1) < 1e-9 and abs(high.vel_sp[2] + 0.1) < 1e-9     # P loop: kp_z * error
    # a commanded climb is passed on, and the hold altitude is re-taken where it ends
    up = c.update(State((0.3, 0.0, 1.0), (0.3, 0.0, 0.0), 0.0), Setpoint(mode="velocity", vel=(0.3, 0.0, 0.2)), 0.02)
    assert abs(up.vel_sp[2] - 0.2) < 1e-9
    again = c.update(State((0.4, 0.0, 1.30), (0.3, 0.0, 0.0), 0.0), sp, 0.02)
    assert again.throttle == CENTRE                                                 # holds 1.30 now, not the old 1.00
    c.update(State((0.4, 0.0, 1.30), (0.0, 0.0, 0.0), 0.0), Setpoint(mode="position", pos=(0.4, 0.0, 1.3)), 0.02)
    assert c._z_hold is None                                                        # position mode owns z again


def test_velocity_mode_climb_is_limited():
    c = Cascade()
    out = c.update(State((0, 0, 1.0), (0, 0, 0), 0.0), Setpoint(mode="velocity", vel=(0.0, 0.0, 5.0)), 0.02)
    assert out.vel_sp[2] == c.p.max_vel_z                                           # the climb rate cap still applies

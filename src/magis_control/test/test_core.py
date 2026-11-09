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


def test_accel_estimator():
    est = AccelEstimator(lpf_hz=5.0)
    for k in range(200):                                      # v = 0.5 t  ->  a = 0.5
        t = k * 0.02
        est.update(t, (0.5 * t, 0.0, -0.2 * t))
        est.update(t, (0.5 * t, 0.0, -0.2 * t))               # duplicate stamp: ignored
    assert abs(est.accel[0] - 0.5) < 1e-6 and abs(est.accel[2] + 0.2) < 1e-6


def test_tracker_position_mode():
    tr = Tracker()
    st = State((1.0, 2.0, 0.5), (0.1, 0.0, 0.0), 0.2)
    out = Output(vel_sp=(0.3, 0.0, 0.1), accel_sp=(0.4, -0.1))
    r = tr.update(st, Setpoint(mode="position", pos=(1.5, 2.0, 1.0), yaw=0.0), out, (0.2, 0.0, 0.0), 0.02)
    assert r.pos_err == (0.5, 0.0, 0.5)
    assert abs(r.vel_err[0] - 0.2) < 1e-12 and r.vel_err[2] == 0.1
    assert abs(r.acc_err[0] - 0.2) < 1e-12 and r.acc_err[1] == -0.1
    assert abs(r.yaw_err + 0.2) < 1e-12
    assert tr.stats["pos"].n == 1 and abs(tr.stats["pos"].rms - math.hypot(0.5, 0.5)) < 1e-12


def test_tracker_velocity_mode_integrates_reference():
    tr = Tracker()
    sp = Setpoint(mode="velocity", vel=(0.5, 0.0, 0.0), yaw_rate=0.1)
    st = State((0.0, 0.0, 1.0), (0.0, 0.0, 0.0), 0.0)
    for _ in range(51):                                       # first sample anchors, 50 x 0.02 = 1 s
        r = tr.update(st, sp, Output(), (0.0, 0.0, 0.0), 0.02)
    assert abs(r.pos_ref[0] - 0.5) < 1e-9 and abs(r.yaw_ref - 0.1) < 1e-9
    assert abs(r.pos_err[0] - 0.5) < 1e-9 and r.vel_err == (0.5, 0.0, 0.0)   # drone did not move


def test_tracker_velocity_mode_external_reference():
    """cmd_ref replaces the integrated reference: a tiny cmd_vel the controller ignores (deadband)
    does not accumulate into a position / yaw error; when cmd_ref stops, integration resumes from it."""
    tr = Tracker()
    sp = Setpoint(mode="velocity", vel=(0.0, 0.0, -0.01), yaw_rate=0.004)
    st = State((0.28, 0.0, 1.0), (0.0, 0.0, 0.0), 0.0)
    ref = ((0.283, 0.0, 1.0), 0.0)
    for _ in range(5000):                                     # 100 s of hold corrections
        r = tr.update(st, sp, Output(), (0.0, 0.0, 0.0), 0.02, ref)
    assert abs(r.pos_err[0] - 0.003) < 1e-9 and r.pos_err[2] == 0.0 and r.yaw_err == 0.0
    r = tr.update(st, Setpoint(mode="velocity", vel=(0.5, 0.0, 0.0)), Output(), (0.0, 0.0, 0.0), 0.02)
    assert abs(r.pos_ref[0] - (0.283 + 0.01)) < 1e-9          # continues from the last cmd_ref


def test_tracking_error_closed_loop():
    """Point mass flying a velocity step: errors are large at first and converge."""
    c, tr, est = Cascade(), Tracker(), AccelEstimator()
    dt, yaw, tau = 0.02, 0.3, 0.15
    x = y = vx = vy = roll_a = pitch_a = 0.0
    sp = Setpoint(mode="velocity", vel=(0.5, 0.0, 0.0))
    for k in range(int(15.0 / dt)):
        st = State((x, y, 1.0), (vx, vy, 0.0), yaw)
        est.update(k * dt, st.vel)
        out = c.update(st, sp, dt)
        r = tr.update(st, sp, out, est.accel, dt)
        roll_a += dt / tau * (out.roll_deg - roll_a)
        pitch_a += dt / tau * (out.pitch_deg - pitch_a)
        a_fwd, a_left = G * math.tan(math.radians(pitch_a)), -G * math.tan(math.radians(roll_a))
        vx += (math.cos(yaw) * a_fwd - math.sin(yaw) * a_left) * dt
        vy += (math.sin(yaw) * a_fwd + math.cos(yaw) * a_left) * dt
        x += vx * dt
        y += vy * dt
    assert math.hypot(*r.vel_err) < 0.02 and math.hypot(*r.acc_err) < 0.05
    assert tr.stats["vel"].max > 0.4                          # the step itself was seen
    assert abs(r.pos_err[1]) < 0.05                           # no lateral drift from the yawed frame


def test_tracking_row_layout():
    from magis_control.core import TRACKING_FIELDS, tracking_row
    tr = Tracker()
    st = State((1.0, 2.0, 3.0), (0.1, 0.2, 0.3), 0.5)
    r = tr.update(st, Setpoint(mode="position", pos=(1.5, 2.0, 3.0), yaw=0.0), Output(), (0, 0, 0), 0.02)
    row = tracking_row(7.0, "position", r)
    assert len(row) == len(TRACKING_FIELDS) == 36
    f = dict(zip(TRACKING_FIELDS, row))
    assert f["t"] == 7.0 and f["mode"] == 0.0 and f["meas_pos_y"] == 2.0 and f["err_pos_x"] == 0.5
    assert f["meas_vel_z"] == 0.3 and abs(f["yaw_err"] + 0.5) < 1e-12


def test_tilt_map():
    c = Cascade()
    assert c.tilt_to_stick_us(0.0) == 0.0
    assert abs(c.tilt_to_stick_us(7.2) - 100.0) < 1e-9 and abs(c.tilt_to_stick_us(-12.4) + 150.0) < 1e-9
    assert abs(c.tilt_to_stick_us(15.0) - 175.0) < 1e-9                      # between 12.4 and 17.6
    lin = Cascade(Params(tilt_map_deg=[], tilt_map_us=[]))
    assert lin.tilt_to_stick_us(10.0) == 140.0                               # falls back to 14 us/deg


def test_roll_pitch_signs():
    from magis_control.core import roll_pitch_from_quat
    h = math.radians(10) / 2
    r, p = roll_pitch_from_quat(math.sin(h), 0, 0, math.cos(h))             # +10 deg about x (forward)
    assert abs(math.degrees(r) - 10) < 1e-9 and abs(p) < 1e-9
    r, p = roll_pitch_from_quat(0, math.sin(h), 0, math.cos(h))             # +10 deg about y (left): nose down
    assert abs(math.degrees(p) - 10) < 1e-9 and abs(r) < 1e-9


def test_velocity_path_correction():
    c = Cascade(Params(vel_pos_kp=1.0, vel_pos_max=0.5, max_vel_xy=5.0))
    sp = Setpoint(mode="velocity", vel=(1.0, 0.0, 0.0))
    c.update(State((0, 0, 1), (0, 0, 0), 0.0), sp, 0.1)                      # anchors the path at x=0
    for _ in range(20):                                                      # path runs to x=2, drone stuck
        out = c.update(State((0, 0, 1), (0, 0, 0), 0.0), sp, 0.1)
    assert abs(out.vel_sp[0] - 1.5) < 1e-9                                   # 1.0 + capped correction 0.5
    out = Cascade().update(State((0, 0, 1), (0, 0, 0), 0.0), sp, 0.1)
    assert out.vel_sp[0] == 1.0                                              # off by default


def test_drag_feedforward_removes_steady_error():
    """Point mass with linear drag 0.8/s: with matching feedforward the PI barely needs the integrator."""
    for ff, imax in ((0.0, 3.0), (0.8, 3.0)):
        c = Cascade(Params(max_vel_xy=3.0, max_tilt_deg=20.0, max_accel_xy=4.0, vel_i_max=imax, drag_ff_xy=ff))
        vx = 0.0
        for _ in range(int(3.0 / 0.02)):
            out = c.update(State((0, 0, 1), (vx, 0, 0), 0.0), Setpoint(mode="velocity", vel=(2.5, 0, 0)), 0.02)
            vx += (G * math.tan(math.radians(out.pitch_deg)) - 0.8 * vx) * 0.02
        if ff:
            assert abs(vx - 2.5) < 0.05, vx
        else:
            v_no_ff = vx
    assert v_no_ff < vx                                                      # feedforward gets there faster


def test_tracker_acc_reference_net_of_drag():
    tr = Tracker(drag_ff=0.8)
    st = State((0, 0, 1), (2.5, 0.0, 0.0), 0.0)
    r = tr.update(st, Setpoint(mode="velocity", vel=(2.5, 0, 0)), Output(accel_sp=(2.0, 0.0)), (0, 0, 0), 0.02)
    assert abs(r.acc_ref[0]) < 1e-12 and abs(r.acc_err[0]) < 1e-12       # steady cruise: no accel error


def _vertical_sim(c, vz_sp, seconds, hover_true=1540.0, tilt=0.0, z0=1.0, vz0=0.0):
    """Point mass in z: thrust ~ (stick - 1000) / (hover_true - 1000) * g, along the tilted body z.
    hover_true differs from the controller's hover_stick (1500), so the integrator must find it."""
    z, vz, out = z0, vz0, []
    for _ in range(int(seconds / 0.02)):
        st = State((0.0, 0.0, z), (0.0, 0.0, vz), 0.0, tilt, 0.0)
        u = c.velocity_to_throttle_direct(st, vz_sp, 0.02)
        az = G * (u - 1000.0) / (hover_true - 1000.0) * math.cos(tilt) - G
        vz += az * 0.02
        z += vz * 0.02
        out.append((z, vz, u))
    return out


def test_direct_z_finds_hover_and_tracks_climb():
    c = Cascade(Params(z_mode="direct"))
    hold = _vertical_sim(c, 0.0, 15.0)
    assert abs(hold[-1][1]) < 0.01                             # holds: vz -> 0
    assert abs(hold[-1][2] - 1540) <= 2                        # integrator found the real hover stick
    climb = _vertical_sim(c, 0.3, 6.0, z0=hold[-1][0])
    assert abs(climb[-1][1] - 0.3) < 0.02                      # tracks 0.3 m/s
    assert all(1300 <= u <= 1800 for _, _, u in hold + climb)  # stick range respected


def test_direct_z_tilt_compensation_and_slew():
    c = Cascade(Params(z_mode="direct"))
    tilted = _vertical_sim(c, 0.0, 15.0, tilt=math.radians(15.0))
    assert abs(tilted[-1][1]) < 0.01                           # leaning 15 deg does not sink it
    c2 = Cascade(Params(z_mode="direct"))
    st = State((0, 0, 1.0), (0, 0, 0.0), 0.0)
    c2.start_direct(st, 1500)
    us = [c2.velocity_to_throttle_direct(st, 0.4, 0.02) for _ in range(5)]
    assert us[0] <= 1500 + 800 * 0.02 + 1                      # slew: at most 16 us per 20 ms tick
    assert all(b - a <= 17 for a, b in zip([1500] + us, us))


def test_direct_z_bumpless_start():
    c = Cascade(Params(z_mode="direct", hover_stick=1450.0))
    st = State((0, 0, 1.0), (0, 0, 0.0), 0.0, math.radians(10.0), 0.0)
    c.start_direct(st, 1500)                                   # firmware currently sees 1500
    assert abs(c.velocity_to_throttle_direct(st, 0.0, 0.02) - 1500) <= 1
    c.reset()
    assert c.z_direct is False and c._zstick is None


def test_update_uses_direct_z_only_when_switched():
    c = Cascade(Params(z_mode="direct"))
    st = State((0, 0, 1.0), (0, 0, 0.0), 0.0)
    sp = Setpoint(mode="velocity", vel=(0.0, 0.0, 0.03))
    assert c.update(st, sp, 0.02).throttle in (CENTRE, CENTRE + 42)   # althold stick until switched
    c.z_direct = True
    c.start_direct(st, CENTRE)
    u = c.update(st, sp, 0.02).throttle
    assert CENTRE <= u <= CENTRE + 17                          # direct: small, slew-limited change

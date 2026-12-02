import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import analyze as an  # noqa: E402

LOW = dict(tilt_map_deg=[0.0, 1.3, 4.2, 7.2, 12.4, 17.6, 22.0], tilt_map_us=[0.0, 20.0, 60.0, 100.0, 150.0, 200.0, 300.0],
           stick_per_deg=14.0, stick_per_rad_s=375.0, stick_per_mps_z=430.0, z_mode="althold")


def tilt_to_stick(deg):
    """Attitude::tiltToStickUs of the controller (C++), as the stick offset in us."""
    xs, ys = LOW["tilt_map_deg"], LOW["tilt_map_us"]
    return math.copysign(float(np.interp(abs(deg), xs, ys)), deg)


def test_stick_back_to_tilt_is_the_inverse_of_the_controller():
    for deg in (-17.6, -4.2, -0.5, 0.0, 3.0, 12.4, 20.0):
        us = 1500 + tilt_to_stick(deg)
        assert abs(an.stick_to_tilt_deg([us], LOW["tilt_map_deg"], LOW["tilt_map_us"])[0] - deg) < 1e-9


def test_yaw_rate_and_climb_signs():
    assert an.yaw_rate_deg_s([1500 - 375], 375.0)[0] == 180.0 / math.pi       # lower stick = counter-clockwise = +
    assert abs(an.climb_m_s([1500 + 215], 430.0)[0] - 0.5) < 1e-12


def test_quaternion_to_roll_pitch_yaw():
    h = math.sqrt(0.5)
    r = an.quat_rpy_deg(np.array([[0, 0, h, h], [h, 0, 0, h], [0, h, 0, h]]))     # yaw 90, roll 90, pitch 90 (about +y: nose down = +)
    assert np.allclose(r[0], [0, 0, 90]) and np.allclose(r[1], [90, 0, 0]) and np.allclose(r[2][1], 90.0)


def test_camera_looking_down_sees_depth_as_z():
    R_wc = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1.0]])        # optical x = world x, y = world -y, z (depth) = world down
    p_c, v_c, _ = an.camera_frame(R_wc, [0, 0, 3.0], np.array([[0.5, 0.2, 1.0]]), np.array([[0.1, 0.0, 0.3]]), an.quat_to_R(np.array([[0, 0, 0, 1.0]])))
    assert np.allclose(p_c, [[0.5, -0.2, 2.0]]) and np.allclose(v_c, [[0.1, 0.0, -0.3]])


def test_angle_difference_wraps():
    assert abs(an.difference([179.0], [-179.0], angle=True)[0] - 2.0) < 1e-9


def _synthetic(case):
    t = np.arange(0, 10, 0.02)
    d = {}

    def put(topic, **fields):
        n = len(next(iter(fields.values())))
        d[topic] = {"t": np.linspace(0, 10, n), "f": {k: np.asarray(v, float) for k, v in fields.items()}}
    ref = np.minimum(t / 5.0, 1.0)
    track = {"data[%d]" % i: np.zeros(len(t)) for i in range(15)}
    track.update({"data[3]": ref, "data[6]": ref - 0.05, "data[9]": np.where(t < 5, 0.2, 0.0), "data[12]": np.where(t < 5, 0.19, 0.0)})
    put("/drone1/controller/tracking", **track)
    put("/drone1/rpty", roll=1500 + 20 * np.sin(t), pitch=np.full(len(t), 1500.0), throttle=np.where(t < 5, 1586.0, 1500.0), yaw=np.full(len(t), 1500.0))
    ang = np.radians(10 * np.sin(t))
    q = {"x": np.sin(ang / 2), "y": np.zeros(len(t)), "z": np.zeros(len(t)), "w": np.cos(ang / 2)}
    if case == "real_mocap" or case == "vision_test":
        put("/real/mocap/drone1/pose", **{"pose.position.x": 0.1 * t, "pose.position.y": 0 * t, "pose.position.z": ref - 0.04,
                                           "pose.orientation.x": q["x"], "pose.orientation.y": q["y"], "pose.orientation.z": q["z"], "pose.orientation.w": q["w"]})
        put("/real/mocap/drone1/velocity", **{"twist.linear.x": np.full(len(t), 0.1), "twist.linear.y": 0 * t, "twist.linear.z": np.where(t < 5, 0.19, 0.0)})
    if case != "real_mocap":
        put("/ekf2/drone1/odom", **{"pose.pose.position.x": 0.1 * t + 0.01, "pose.pose.position.y": 0 * t, "pose.pose.position.z": ref - 0.03,
                                     "pose.pose.orientation.x": q["x"], "pose.pose.orientation.y": q["y"], "pose.pose.orientation.z": q["z"],
                                     "pose.pose.orientation.w": q["w"], "twist.twist.linear.x": np.full(len(t), 0.1), "twist.twist.linear.y": 0 * t,
                                     "twist.twist.linear.z": np.where(t < 5, 0.18, 0.0)})
    return d


def test_flight_figures_and_the_files(tmp_path):
    for case, who in (("real_mocap", "mocap"), ("gazebo_camera", "EKF")):
        figs = an.flight_figures(_synthetic(case), case, 1, LOW, [])
        assert [f[0] for f in figs] == ["drone1_setpoint_vs_actual.png", "drone1_attitude_command_vs_actual.png"]
        assert len(figs[0][2]) == 6 and len(figs[1][2]) == 5          # x y z vx vy vz ; roll pitch yaw yaw-rate climb-rate
        assert figs[0][2][0]["b"][0] == who
        lines = an.draw(str(tmp_path / (case + ".png")), "t", figs[0][2], [(2.0, "TAKEOFF")])
        assert (tmp_path / (case + ".png")).stat().st_size > 5000 and any("rms" in l for l in lines)
        an.draw(str(tmp_path / (case + "_att.png")), "t", figs[1][2], [])


def test_vision_figures_room_and_camera(tmp_path):
    R_wc = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1.0]])
    figs = an.vision_figures(_synthetic("vision_test"), 1, (R_wc, np.array([0, 0, 3.0])), [])
    assert [f[0] for f in figs] == ["drone1_ekf_vs_mocap_room.png", "drone1_ekf_vs_mocap_camera.png"]
    assert len(figs[0][2]) == 9 and len(figs[1][2]) == 9
    lines = an.draw(str(tmp_path / "v.png"), "t", figs[1][2], [])
    assert "rms" in lines[0]
    assert [f[0] for f in an.vision_figures(_synthetic("vision_test"), 1, None, [])] == ["drone1_ekf_vs_mocap_room.png"]


def test_mocap_is_drawn_relative_to_the_camera(tmp_path):
    def rz(a):
        return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1.0]])
    down = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1.0]])
    room_cam = (down, np.array([0.0, 0.0, 3.0]))
    # the mocap frame is the room frame turned by 90 deg and shifted: the same camera seen in it
    R_mr, t_mr = rz(math.pi / 2), np.array([1.0, 2.0, 0.0])
    mocap_cam = (R_mr @ room_cam[0], R_mr @ room_cam[1] + t_mr)
    data = _synthetic("gazebo_camera")
    ek_t = data["/ekf2/drone1/odom"]["t"]
    _, p = an.series(data, "/ekf2/drone1/odom", an.actual_topics("real_camera", 1)["pos"])
    _, q = an.series(data, "/ekf2/drone1/odom", an.actual_topics("real_camera", 1)["quat"])
    pm = p @ R_mr.T + t_mr                                              # the same drone, in mocap coordinates
    qm = an.R_to_quat(np.einsum("ij,njk->nik", R_mr, an.quat_to_R(q)))
    t = an.actual_topics("real_mocap", 1)
    data[t["pose"]] = {"t": ek_t, "f": dict({n: pm[:, i] for i, n in enumerate(t["pos"])}, **{n: qm[:, i] for i, n in enumerate(t["quat"])})}
    data[t["vel_topic"]] = {"t": ek_t, "f": {n: (np.array([0.1, 0, 0]) @ R_mr.T)[i] * np.ones(len(ek_t)) for i, n in enumerate(t["vel"])}}
    room = an.mocap_to_room(data, 1, mocap_cam, room_cam)
    _, back = an.series(room, t["pose"], t["pos"])
    assert np.allclose(back, p, atol=1e-9)                              # the same positions as the EKF, in the room
    _, vb = an.series(room, t["vel_topic"], t["vel"])
    assert np.allclose(vb[0], [0.1, 0, 0], atol=1e-9)
    cam = an.to_camera_axes(room, 1, room_cam)
    _, pc = an.series(cam, t["pose"], t["pos"])
    assert np.allclose(pc, (p - room_cam[1]) @ down, atol=1e-9) and np.allclose(an.series(data, t["pose"], t["pos"])[1], pm)
    figs, tables = an.mocap_camera_figures(data, 1, LOW, mocap_cam, room_cam, [])
    assert [f[0] for f in figs] == ["drone1_setpoint_vs_ekf_vs_mocap_room.png", "drone1_attitude_command_vs_ekf_vs_mocap.png",
                                    "drone1_setpoint_vs_ekf_vs_mocap_camera.png", "drone1_ekf_vs_mocap_room.png", "drone1_ekf_vs_mocap_camera.png"]
    first = figs[0][2][0]
    assert first["b"][0] == "EKF" and first["c"][0] == "mocap" and an.error_pair(first)[1] is first["c"]
    lines = an.draw(str(tmp_path / "three.png"), "t", figs[0][2], [])
    assert "EKF - mocap rms" in lines[0] and (tmp_path / "three.png").stat().st_size > 5000
    phases = [dict(start=0, end=5, state="HOVER", name="HOVER"), dict(start=5, end=10, state="WAVE", name="WAVE")]
    for name, title, panels in tables:
        assert an.draw_phase_table(str(tmp_path / name), title, panels, phases)


def test_missing_calibration_files_are_reported(tmp_path):
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "..", "safety", "preflight"))
    import start_gates as g
    prof = {"needs_files": ["cameras_file"], "cameras_file": "a.yaml"}
    assert "a.yaml" in g.missing_files(str(tmp_path), prof)
    (tmp_path / "a.yaml").write_text("x")
    assert g.missing_files(str(tmp_path), prof) == "" and g.missing_files(str(tmp_path), {}) == ""


def test_expected_sensor_values_from_a_known_motion():
    t = np.arange(0, 4, 0.01)
    q = np.tile([0.0, 0, 0, 1.0], (len(t), 1))
    v = np.stack([0.5 * t, 0 * t, 0 * t], 1)                                  # 0.5 m/s^2 forward, level
    tf, f = an.expected_accel(t, v, t, q)
    mid = (tf > 0.5) & (tf < 3.5)
    assert np.allclose(f[mid], [0.5, 0.0, an.G], atol=1e-6)
    rolled = np.tile([math.sin(math.pi / 4), 0, 0, math.cos(math.pi / 4)], (len(t), 1))    # 90 deg roll: gravity is along body y
    _, f = an.expected_accel(t, 0 * v, t, rolled)
    assert np.allclose(f[mid], [0.0, an.G, 0.0], atol=1e-6)
    yaw = 0.8 * t                                                             # turning at 0.8 rad/s about body z
    qz = np.stack([0 * t, 0 * t, np.sin(yaw / 2), np.cos(yaw / 2)], 1)
    tw, w = an.body_rates(t, qz)
    assert np.allclose(w, [0, 0, 0.8], atol=1e-6) and len(tw) > 300
    assert np.allclose(an.smooth(t, np.ones(len(t))), 1.0)


def _with_sensors(case):
    d = _synthetic(case)
    t = np.linspace(0, 10, 400)
    flat = np.zeros(len(t))
    d["/drone1/magisros/imu/data"] = {"t": t, "f": {"linear_acceleration.x": flat, "linear_acceleration.y": flat, "linear_acceleration.z": flat + an.G,
                                                    "angular_velocity.x": flat, "angular_velocity.y": flat, "angular_velocity.z": flat}}
    d["/drone1/magisros/attitude"] = {"t": t, "f": {"vector.x": flat, "vector.y": flat, "vector.z": flat + math.radians(40.0)}}
    d["/drone1/magisros/altitude"] = {"t": t, "f": {"altitude": np.interp(t, [0, 5, 10], [0, 1, 1]) - 0.04 + 0.7, "vario": flat}}
    d["/drone1/magisros/battery"] = {"t": t, "f": {"voltage": 4.1 - 0.02 * t}}
    return d


def test_sensor_figures_and_the_paths(tmp_path):
    d = _with_sensors("real_mocap")
    figs = an.sensor_figures(d, 1, [("mocap", d, "real_mocap")])
    assert [f[0] for f in figs] == ["drone1_imu.png", "drone1_attitude_altitude.png", "drone1_battery.png"]
    assert [len(f[2]) for f in figs] == [6, 5, 1]
    yaw, alt = figs[1][2][2], figs[1][2][3]
    assert "40 deg" in yaw["a"][0] and an.difference(yaw["a"][2], np.zeros(len(yaw["a"][2])))[0] < 1e-6      # magnetic offset removed
    assert "offset 0.7" in alt["a"][0] and abs(np.median(alt["a"][2] - an.resample(alt["b"][1], alt["b"][2], alt["a"][1]))) < 0.05
    lines = an.draw(str(tmp_path / "bat.png"), "b", figs[2][2], [])
    assert "start 4.1" in lines[0] and "min 3.9" in lines[0]
    for name, title, panels in figs:
        an.draw(str(tmp_path / name), title, panels, [])
        assert (tmp_path / name).stat().st_size > 3000
    two = an.sensor_figures(d, 1, [("EKF", _with_sensors("gazebo_camera"), "real_camera"), ("mocap", d, "real_mocap")])
    assert two[0][2][0]["c"][0] == "expected from mocap" and an.error_pair(two[0][2][0])[1] is two[0][2][0]["c"]
    tracks = an.path_tracks(d, [1], lambda k: [("mocap", d, "real_mocap")])
    assert an.draw_paths(str(tmp_path / "p.png"), "paths", tracks, [("whole flight", 0, 10), ("HOVER", 5, 10)])
    assert (tmp_path / "p.png").stat().st_size > 10000
    assert not an.draw_paths(str(tmp_path / "none.png"), "x", an.path_tracks({}, [1], lambda k: [("mocap", {}, "real_mocap")]), [("w", 0, 1)])
    empty = an.sensor_figures({}, 2, [("mocap", {}, "real_mocap")])
    an.draw(str(tmp_path / "e.png"), "e", empty[0][2], [])
    phases = [dict(start=0, end=10, state="HOVER", name="HOVER")]
    assert an.path_rows({1: phases}, [1])[1] == [("HOVER", 0, 10)]


def test_wave_tracking_measures_a_known_circle_and_bob(tmp_path):
    t = np.arange(0, 30, 0.02)
    w, r = 2 * math.pi / 8.0, 0.3
    cmd = np.stack([r * np.cos(w * t) - r, r * np.sin(w * t), 0 * t + 1.0], 1)
    late = t - 0.2                                                           # flown 0.2 s late, 10 % too big, centre 2 cm off, 3 cm high
    act = np.stack([1.1 * r * np.cos(w * late) - r + 0.02, 1.1 * r * np.sin(w * late), 0 * t + 1.03], 1)
    res = an.wave_tracking(t, cmd, t, act)
    n = res["numbers"]
    assert res["kind"] == "circle" and abs(n["radius commanded [cm]"] - 30) < 0.01 and abs(n["radius flown [cm]"] - 33) < 0.05
    assert abs(n["centre shift x [cm]"] - 2) < 0.05 and abs(n["delay [s]"] - 0.2) < 0.011 and abs(n["height error mean [cm]"] - 3) < 1e-6
    z = 1.0 + 0.15 * np.sin(2 * math.pi * t / 4.0)
    cmd = np.stack([0 * t, 0 * t, z], 1)
    act = np.stack([0 * t + 0.01, 0 * t, 1.02 + 0.8 * 0.15 * np.sin(2 * math.pi * (t - 0.3) / 4.0)], 1)
    res = an.wave_tracking(t, cmd, t, act)
    n = res["numbers"]
    assert res["kind"] == "up-down" and abs(n["up-down reached [% of commanded]"] - 80) < 1.5 and abs(n["height delay [s]"] - 0.3) < 0.011
    assert abs(n["sideways error rms [cm]"] - 1) < 1e-6 and abs(n["height error mean [cm]"] - 2) < 0.5
    phases = [dict(start=0, end=30, state="WAVE", name="WAVE")]
    lines = an.wave_figure(str(tmp_path / "w.png"), 1, phases, t, cmd, [("EKF", t, act)])
    assert "up-down" in lines[0] and (tmp_path / "w.png").stat().st_size > 10000
    still = np.tile([0.0, 0, 1], (len(t), 1))
    assert an.wave_tracking(t, still, t, act)["kind"] is None and an.wave_figure(str(tmp_path / "n.png"), 1, phases, t, still, [("EKF", t, act)]) == []


def _log(t, line):
    return (t, "log", "swarm_control_node: " + line)


def test_why_a_drone_did_not_fly():
    arena = ([-1.3, -1.3, 0.3], [1.3, 1.3, 2.5])
    far = np.tile([3.0, 0.03, 0.06], (50, 1))
    ph = [dict(start=0, end=9, state="NOT_READY", name="not ready")]
    cmd = lambda *w: [(float(i), "command", c) for i, c in enumerate(w)]
    refused = [_log(1, "WARN ARM refused: drone2 not READY_DISARMED (NOT_READY)")]
    why = an.why_not_flown(cmd("ARM") + refused, 2, ph, far, arena)
    assert why.startswith("ARM refused: drone2 not READY_DISARMED") and "x 3.00" in why and "OUTSIDE" in why and "not ready" in why
    assert "OUTSIDE" not in an.why_not_flown(cmd("ARM") + refused, 2, ph, far * 0, arena)
    assert an.why_not_flown(refused, 2, ph, None, arena).startswith("ARM was never sent") and "no position" in an.why_not_flown(refused, 2, [], None, arena)
    armed = [dict(start=0, end=9, state="READY_ARMED", name="ARMED")]
    assert an.why_not_flown(cmd("ARM", "KILL") + refused, 4, armed, far, arena) == "it was armed, but TAKEOFF was never sent (KILL was sent)"
    high = [_log(2, "WARN TAKEOFF refused: h = 3.00 m is outside the arena z range [0.30, 2.50] m")]
    assert an.why_not_flown(cmd("ARM", "TAKEOFF 3") + high, 1, armed, far, arena).startswith("TAKEOFF refused: h = 3.00")
    assert "never took over" in an.why_not_flown(cmd("ARM", "TAKEOFF") + refused, 1, armed, far, arena)
    assert "controller was not running" in an.why_not_flown(cmd("ARM"), 1, [], far, arena)
    assert an.arena_limits("/nowhere")[1][0] > 0


def test_phases_of_one_drone_and_lost_log_lines():
    texts = [_log(1, "[FSM] drone1: NOT_READY -> READY_DISARMED (ok)"),
             _log(10, "[FSM] ARMING -> ARMED (all drones armed)"),          # drone1's READY_ARMED line is lost
             _log(14, "[FSM] drone1: READY_ARMED -> TAKING_OFF (TAKEOFF command)"),
             _log(14.01, "[FSM] drone2: READY_ARMED -> TAKING_OFF (TAKEOFF command)"),
             _log(22, "[FSM] TAKING_OFF -> HOVER (every drone steady)"),     # drone1's HOVER line is lost
             _log(30, "[FSM] drone1: HOVER -> FORMATION_MAKING_LINEAR (FORMATION)"),
             _log(36, "[FSM] drone1: FORMATION_MAKING_LINEAR -> HOVER (done)"),
             _log(40, "[FSM] drone1: HOVER -> WAVE (WAVE command)"),
             _log(48, "[FSM] drone1: WAVE -> HOVER (done)"),
             _log(50, "[FSM] drone1: HOVER -> LANDING (LAND command)"),
             _log(53, "[FSM] LANDING -> LANDED (every drone is down)")]      # drone1's LANDED line is lost
    ph = an.drone_phases(texts, 1, 60.0)
    assert [p["name"] for p in ph] == ["ready", "ARMED", "TAKEOFF", "HOVER 1", "FORMATION line", "HOVER 2", "WAVE", "HOVER 3", "LANDING", "landed"]
    by = dict((p["name"], (p["start"], p["end"])) for p in ph)
    assert by["ARMED"] == (10, 14) and by["TAKEOFF"] == (14, 22) and by["HOVER 1"] == (22, 30) and by["LANDING"] == (50, 53)
    assert an.flight_window(ph) == (7.0, 55.0 + 3.0)
    assert an.drone_phases(texts, 2, 60.0)[0]["name"] == "TAKEOFF" and an.drone_phases([], 1, 60.0) == []


def test_worst_phase_and_the_table(tmp_path):
    t = np.arange(0, 30, 0.02)
    err = np.where(t < 10, 0.01, np.where(t < 20, 0.20, 0.02))
    pn = an.panel("position x", "m", ("set", t, np.zeros(len(t))), ("EKF", t, err))
    phases = [dict(start=0, end=10, state="HOVER", name="HOVER 1"), dict(start=10, end=20, state="WAVE", name="WAVE"),
              dict(start=20, end=30, state="HOVER", name="HOVER 2")]
    flying, rows = an.phase_table([pn], phases)
    assert rows[0][2] == 1 and abs(rows[0][1][1][0] - 0.20) < 1e-6
    lines = an.draw_phase_table(str(tmp_path / "t.png"), "drone1", [pn], phases)
    assert lines[1].rstrip().endswith("WAVE") and (tmp_path / "t.png").stat().st_size > 3000
    an.draw(str(tmp_path / "g.png"), "g", [pn], [(10.0, "WAVE")], phases=phases, window=(0, 30))
    assert (tmp_path / "g.png").stat().st_size > 5000


def test_settings_saved_with_the_test_are_used(tmp_path):
    low, note = an.run_settings(str(tmp_path))
    assert "NOT SAVED" in note and low["z_mode"] == "althold"
    for name, kp in (("101010", 2.0), ("111111", 2.5)):
        d = tmp_path / "params" / name
        d.mkdir(parents=True)
        (d / "low_level_controller.yaml").write_text("swarm_control_node:\n  ros__parameters:\n    low_level:\n      vel_kp_xy: %s\n" % kp)
    low, note = an.run_settings(str(tmp_path))
    assert low == {"vel_kp_xy": 2.5} and "111111" in note and "DIFFERENT" in note

"""The drone-marker board (generate_charuco.py --preset a1drone) end to end on rendered images, and the Makefile reading the
values it writes (make calibration_ext -> cameras_calibrated.yaml -> make camera / make ekf_fusion).

    cd localization/calibration && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q tests/test_drone_board.py

The room is the real one: the pole camera 3.085 m up, tilted 11 deg, fx 1137.6 with some distortion. Floor placements give the
camera pose (board is the world), raised ones (0.35 .. 1.5 m, tilted up to 20 deg) the drone marker calibration; a typed
height of a raised one is checked against the picture and then also helps the camera pose.
"""
import math
import os
import shutil
import subprocess
import sys

import cv2
import numpy as np
import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
CAL = os.path.dirname(HERE)
REPO = os.path.dirname(os.path.dirname(CAL))
sys.path.insert(0, HERE)
sys.path.insert(0, CAL)

import calib_common as cc  # noqa: E402
import calibrate_environment as env  # noqa: E402
import synth  # noqa: E402

from aruco_detection.geometry import look_rotation  # noqa: E402

PY = [sys.executable] + (["-I"] if sys.flags.isolated else [])
STEM = "charuco_7x5_85mm_drone_A1"
BOARD = os.path.join(CAL, "boards", STEM + ".yaml")
SIZE = (1920, 1080)
K_POLE = np.array([[1137.6, 0, 962.0], [0, 1137.8, 538.0], [0, 0, 1.0]])
D_POLE = np.array([-0.035, 0.012, 0.0004, -0.0003, 0.0])
CAM_POS = np.array([-0.050, 0.030, 3.085])
CAM_TILT, CAM_TOWARD_DEG = 11.0, -75.0
THICK = 0.005
VIEW = np.array([0.15, -0.58])          # where the optical axis meets the floor (about)
# name, centre xy, z, heading, tilt [deg] (about the board's x axis), kind
PLACEMENTS = [("p1", (0.0, 0.0), THICK, 0.0, 0.0, "ref"),
              ("p2", tuple(VIEW + (1.35, 0.62)), THICK, 37.0, 0.0, "floor"),
              ("p3", tuple(VIEW + (-1.35, 0.62)), THICK, -62.0, 0.0, "floor"),
              ("p4", tuple(VIEW + (-1.35, -0.62)), THICK, 151.0, 0.0, "floor"),
              ("p5", tuple(VIEW + (1.35, -0.62)), THICK, -118.0, 0.0, "floor"),
              ("r1", tuple(VIEW + (0.80, 0.35)), 0.35, 20.0, 8.0, "raised"),
              ("r2", tuple(VIEW + (-0.75, -0.30)), 0.60, -45.0, 15.0, "raised"),
              ("r3", tuple(VIEW + (0.55, -0.30)), 0.85, 120.0, 5.0, "raised"),
              ("r4", tuple(VIEW + (-0.45, 0.25)), 1.10, 75.0, 20.0, "raised"),
              ("r5", tuple(VIEW + (0.25, 0.10)), 1.35, -10.0, 10.0, "raised"),
              ("r6", tuple(VIEW + (-0.12, 0.30)), 1.50, 160.0, 12.0, "raised")]


def true_camera():
    t = math.radians(CAM_TILT)
    d = np.array([math.cos(math.radians(CAM_TOWARD_DEG)), math.sin(math.radians(CAM_TOWARD_DEG))])
    return look_rotation([math.sin(t) * d[0], math.sin(t) * d[1], -math.cos(t)], (0, 1.0, 0)), CAM_POS.copy()


def board_pose(bw, bh, xy, z, yaw, tilt):
    """flat pose (first principles, like test_calibration.physical_board_pose), then tilted about the board's own x axis
    through its centre"""
    psi = math.radians(yaw)
    right = np.array([math.cos(psi), math.sin(psi), 0.0])
    top = np.array([-math.sin(psi), math.cos(psi), 0.0])
    R = np.column_stack([right, -top, [0.0, 0.0, -1.0]])
    Rt, _ = cv2.Rodrigues(right * math.radians(tilt))
    R = Rt @ R
    centre = np.array([xy[0], xy[1], z])
    return R, centre - R @ np.array([bw / 2.0, bh / 2.0, 0.0])


def sheet_corners_board(meta):
    """the whole printed sheet in the board frame (it must be in the picture: the drone markers sit beside the grid)"""
    ox, oy = meta["origin_on_sheet_mm"]["x"] / 1e3, meta["origin_on_sheet_mm"]["y"] / 1e3
    w, h = meta["paper"]["width_mm"] / 1e3, meta["paper"]["height_mm"] / 1e3
    return np.array([[-ox, -oy, 0], [w - ox, -oy, 0], [w - ox, h - oy, 0], [-ox, h - oy, 0]])


def make_session(out, session="drone", meta_override=None, frames=3):
    sheet, meta = synth.load_sheet(STEM)
    board, _ = cc.load_board(BOARD)
    bw, bh = board.size_m
    cc.write_intrinsics_yaml(str(out / "cam1_c920.yaml"), "cam1", K_POLE, D_POLE, SIZE)
    R_wc, c = true_camera()
    truth = {}
    for name, xy, z, yaw, tilt, kind in PLACEMENTS:
        sd = out / "sessions" / session / name
        (sd / "cam1").mkdir(parents=True)
        R_wb, t_wb = board_pose(bw, bh, xy, z, yaw, tilt)
        R_cb, t_cb = synth.cam_from_world_pose(R_wc, c, R_wb, t_wb)
        uv = cv2.projectPoints((sheet_corners_board(meta) @ R_cb.T + t_cb).reshape(-1, 1, 3), np.zeros(3), np.zeros(3),
                               K_POLE, D_POLE)[0].reshape(-1, 2)
        assert (uv > 10).all() and (uv[:, 0] < SIZE[0] - 10).all() and (uv[:, 1] < SIZE[1] - 10).all(), (name, uv)
        for i in range(frames):
            cv2.imwrite(str(sd / "cam1" / ("frame_%03d.png" % i)),
                        synth.render_plane(sheet, meta, K_POLE, D_POLE, SIZE, R_cb, t_cb, seed=70 + 10 * len(truth) + i,
                                           blur=0.6))
        info = {"board_xy": [0.0, 0.0], "board_z": z if kind != "raised" else 0.0, "board_yaw_deg": 0.0,
                "reference": kind == "ref", "free": kind == "floor", "raised": kind == "raised"}
        with open(sd / "station.yaml", "w") as f:
            yaml.safe_dump(info, f)
        truth[name] = dict(R_wb=R_wb, t_wb=t_wb, centre=R_wb @ np.array([bw / 2, bh / 2, 0]) + t_wb, kind=kind)
    return truth


class Args:
    def __init__(self, out, **kw):
        self.board = BOARD
        self.out, self.session = str(out), "drone"
        self.cameras_file = None
        self.intrinsics_dir = [str(out)]
        self.square_mm = self.marker_mm = self.charuco_marker_mm = None
        self.marker_size = 0.06
        self.__dict__.update(kw)


@pytest.fixture(scope="module")
def session(tmp_path_factory):
    out = tmp_path_factory.mktemp("droneboard")
    truth = make_session(out)
    lines = []
    res = env.solve(Args(out), log=lines.append)
    return out, truth, res, "\n".join(lines)


# ---------------------------------------------------------------------------------------------------
# the board
# ---------------------------------------------------------------------------------------------------
def test_generator_writes_the_drone_board(tmp_path):
    r = subprocess.run(PY + [os.path.join(CAL, "generate_charuco.py"), "--preset", "a1drone", "--out", str(tmp_path)],
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True)
    assert r.returncode == 0, r.stdout
    assert "FAILED" not in r.stdout and "6/6 found at their place" in r.stdout, r.stdout
    for ext in (".pdf", ".png", ".yaml", "_tiles_A4.pdf"):
        assert os.path.isfile(os.path.join(str(tmp_path), STEM + ext))
    new = yaml.safe_load(open(os.path.join(str(tmp_path), STEM + ".yaml")))
    assert new == yaml.safe_load(open(BOARD))                    # the committed board is what the generator draws
    dm = new["drone_markers"]
    assert dm["dictionary"] == "CUSTOM_3X3" and dm["size_mm"] == 60.0
    assert [m["id"] for m in dm["markers"]] == [5, 6, 7, 8, 9, 10]   # ids no drone flies (drones 1..4)
    assert "test_marker" not in new and new["paper"]["dpi"] == 254   # 10 px / mm: exact sizes


def test_drone_markers_are_where_the_sidecar_says():
    page = cv2.imread(os.path.join(CAL, "boards", STEM + ".png"), cv2.IMREAD_GRAYSCALE)
    meta = yaml.safe_load(open(BOARD))
    dm = meta["drone_markers"]
    pxmm = meta["paper"]["dpi"] / 25.4
    found = {}
    for mid, c in env.drone_detector([m["id"] for m in dm["markers"]]).detect(
            cv2.resize(page, None, fx=0.25, fy=0.25, interpolation=cv2.INTER_AREA)):
        found.setdefault(mid, []).append(c / 0.25 / pxmm - [meta["origin_on_sheet_mm"]["x"], meta["origin_on_sheet_mm"]["y"]])
    for m in dm["markers"]:
        ok = [c for c in found.get(m["id"], []) if np.linalg.norm(c.mean(axis=0) - m["centre_mm"]) < 1.0]
        assert len(ok) == 1, (m, found.get(m["id"]))
        side = np.mean([np.linalg.norm(ok[0][i] - ok[0][(i + 1) % 4]) for i in range(4)])
        assert abs(side - dm["size_mm"]) < 1.0, side
        assert ok[0][0][0] < ok[0][1][0] and ok[0][0][1] < ok[0][3][1]       # TL TR BR BL as printed (upright)


# ---------------------------------------------------------------------------------------------------
# rendered room
# ---------------------------------------------------------------------------------------------------
def test_camera_pose_from_the_floor_placements(session):
    out, truth, res, text = session
    r = res["results"][1]
    R_true, c_true = true_camera()
    assert np.linalg.norm(r["c"] - c_true) < 0.005, (r["c"], c_true)
    assert env.angle_between_deg(r["R_wc"], R_true) < 0.15
    assert r["rms"] < 0.5
    assert "(raised, no height typed)" in text


def test_raised_placements_are_found_without_typing(session):
    out, truth, res, text = session
    per = res["results"][1]["per_station"]
    for name, t in truth.items():
        if t["kind"] != "raised":
            continue
        info = per[name]["info"]
        got = np.array([info["board_xy"][0], info["board_xy"][1], info["board_z"]])
        assert np.linalg.norm(got - t["centre"]) < 0.01, (name, got, t["centre"])
        yaw = next(p[3] for p in PLACEMENTS if p[0] == name)
        assert abs((info["board_yaw_deg"] - yaw + 180) % 360 - 180) < 3.0, (name, info["board_yaw_deg"], yaw)
        assert not info["used_for_pose"] and info["height_note"] == "no height typed"
    assert "raised placements: the typed height is checked" in text and "no (no height typed)" in text


def test_drone_marker_calibration(session):
    out, truth, res, text = session
    m = res["marker"]
    assert m["source"] == "drone markers on the board"
    assert m["scale_separated"] and m["samples"] >= 50
    assert m["range_m"][1] - m["range_m"][0] > 1.2 and m["heights_m"][1] > 1.3
    assert -0.3 < m["corner_grow_px"] < 1.5 and abs(m["size_scale"] - 1.0) < 0.03
    assert m["fit_rms_px"] < 0.2                                     # the edge model fits every reading to a fraction of a px
    after, before = np.array(m["error_after_mm"]["mean"]), np.array(m["error_before_mm"]["mean"])
    sd = np.array(m["error_after_mm"]["sd"])
    # the bias is gone (one PnP per reading scatters +-3..4 cm in z at 3 m: the limits are on the mean, not single readings)
    assert np.all(np.abs(after[:2]) < 5.0) and abs(after[2]) < 10.0, m["error_after_mm"]
    assert abs(before[2]) > 30.0 and abs(after[2]) < abs(before[2]) / 3.0, (before, after)   # rendering loses ~0.5 px: z read low
    assert np.all(sd[:2] < 20.0) and sd[2] < 45.0, m["error_after_mm"]
    assert abs(m["range_offset_mm"]) < 8.0
    high = [b for b in m["by_height"] if b["band"] == "above 1.0 m"][0]  # big in the picture: a few mm
    assert np.all(np.abs(high["mean_mm"]) < 4.0) and np.all(np.array(high["sd_mm"]) < 8.0), high
    assert "drone markers on the board" in text and "corner_grow_px =" in text
    cal = yaml.safe_load(open(os.path.join(str(out), "cameras_calibrated.yaml")))
    assert cal["marker"]["corner_grow_px"] == m["corner_grow_px"] and cal["marker"]["size_scale"] == m["size_scale"]
    from aruco_detection.geometry import load_cameras
    assert len(load_cameras(os.path.join(str(out), "cameras_calibrated.yaml"))["cameras"]) == 1


def test_the_fit_removes_a_bias_it_was_given(session, tmp_path):
    """The board's sidecar claims 61.2 mm drone markers, 2 % more than drawn: the fit must give back the same physical size
    (scale x claimed size) as with the true sidecar, i.e. it measures the size and does not just trust the file."""
    out, truth, res, text = session
    meta = yaml.safe_load(open(BOARD))
    meta["drone_markers"]["size_mm"] = 61.2
    fake = tmp_path / "board.yaml"
    yaml.safe_dump(meta, open(fake, "w"))
    shutil.copytree(os.path.join(str(out), "sessions"), str(tmp_path / "sessions"))
    shutil.copy(os.path.join(str(out), "cam1_c920.yaml"), str(tmp_path / "cam1_c920.yaml"))
    r2 = env.solve(Args(tmp_path, board=str(fake)), log=lambda *a: None)["marker"]
    m = res["marker"]
    size_true = 60.0 * m["size_scale"]
    size_fake = 61.2 * r2["size_scale"]
    assert abs(size_fake - size_true) / size_true < 0.004, (size_fake, size_true)
    assert abs(r2["range_offset_mm"] - m["range_offset_mm"]) < 2.0


def test_floor_only_session_keeps_the_scale_and_warns(session, tmp_path):
    out, truth, res, text = session
    for name, *_r, kind in PLACEMENTS:
        if kind != "raised":
            shutil.copytree(os.path.join(str(out), "sessions", "drone", name), str(tmp_path / "sessions" / "drone" / name))
    shutil.copy(os.path.join(str(out), "cam1_c920.yaml"), str(tmp_path / "cam1_c920.yaml"))
    lines = []
    m = env.solve(Args(tmp_path), log=lines.append)["marker"]
    t = "\n".join(lines)
    assert "no raised placement" in t
    assert m["size_scale"] == 1.0 or not m["scale_separated"]


# ---------------------------------------------------------------------------------------------------
# the Makefile reads the values (made-up ones) from the cameras file
# ---------------------------------------------------------------------------------------------------
def _make_n(target, **kv):
    target = {"camera": "_real_camera", "ekf_fusion": "_real_ekf_fusion"}.get(target, target)   # the steps are internal since upstream made experiments script-only
    args = ["make", "-n", "-C", REPO, target, "PROFILE=real-camera", "MODE=udp"] + ["%s=%s" % kv_ for kv_ in kv.items()]
    r = subprocess.run(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True)
    assert r.returncode == 0, r.stdout
    return r.stdout


def _fake_cameras(path, marker):
    cal = yaml.safe_load(open(os.path.join(REPO, "config", "localization", "aruco_detection", "cameras_real.yaml")))
    if marker is not None:
        cal["marker"] = marker
    yaml.safe_dump(cal, open(path, "w"))


@pytest.mark.skipif(shutil.which("make") is None, reason="make not installed")
def test_make_camera_and_ekf_read_the_calibration(tmp_path):
    f = tmp_path / "cameras_calibrated.yaml"
    markers_cm = float(yaml.safe_load(open(os.path.join(REPO, "config", "markers.yaml")))["drone_marker_cm"])
    _fake_cameras(f, {"corner_grow_px": 0.427, "size_scale": 0.9731})
    want_m = "%g" % (markers_cm / 100 * 0.9731)
    cam = _make_n("camera", CAMFILE=str(f))
    assert "corner_grow_px:=0.427" in cam and ("marker_size:=%s" % want_m) in cam, cam
    assert "cameras_file:=%s" % f in cam
    ekf = _make_n("ekf_fusion", CAMFILE=str(f))
    assert ("marker_size:=%s" % want_m) in ekf, ekf
    # the command line wins: CORNER_GROW, MARKER_CM (then not scaled), MARKER_SCALE
    cam = _make_n("camera", CAMFILE=str(f), CORNER_GROW="0.9", MARKER_CM="5.5")
    assert "corner_grow_px:=0.9" in cam and "marker_size:=0.055 " in cam, cam
    cam = _make_n("camera", CAMFILE=str(f), MARKER_SCALE="1.01")
    assert ("marker_size:=%g" % (markers_cm / 100 * 1.01)) in cam
    # an old file without the new values: grow from the file if there, scale 1
    _fake_cameras(f, {"corner_grow_px": 0.748})
    cam = _make_n("camera", CAMFILE=str(f))
    assert "corner_grow_px:=0.748" in cam and ("marker_size:=%g " % (markers_cm / 100)) in cam
    _fake_cameras(f, None)
    cam = _make_n("camera", CAMFILE=str(f))
    assert "corner_grow_px:=" not in cam and "WARNING: marker.corner_grow_px not found" in cam


# ---------------------------------------------------------------------------------------------------
# typed heights of raised placements
# ---------------------------------------------------------------------------------------------------
def _solve_with_heights(session, tmp_path, heights, drop=(), **kw):
    """the rendered session again, with typed_z = heights[name] in the station files; -> (result dict, report text)"""
    out = session[0]
    shutil.copytree(os.path.join(str(out), "sessions"), str(tmp_path / "sessions"))
    shutil.copy(os.path.join(str(out), "cam1_c920.yaml"), str(tmp_path / "cam1_c920.yaml"))
    for name in drop:
        shutil.rmtree(str(tmp_path / "sessions" / "drone" / name))
    for name, z in heights.items():
        f = tmp_path / "sessions" / "drone" / name / "station.yaml"
        info = yaml.safe_load(open(f))
        info["typed_z"] = z
        yaml.safe_dump(info, open(f, "w"))
    lines = []
    res = env.solve(Args(tmp_path, **kw), log=lines.append)
    return res, "\n".join(lines)


def _true_heights(truth):
    return {n: float(t["centre"][2]) for n, t in truth.items() if t["kind"] == "raised"}


def _infos(res):
    return {n: ps["info"] for n, ps in res["results"][1]["per_station"].items()}


def test_correct_heights_help_the_camera_pose_also_when_tilted(session, tmp_path):
    truth = session[1]
    res, text = _solve_with_heights(session, tmp_path, _true_heights(truth))
    r = res["results"][1]
    R_true, c_true = true_camera()
    assert np.linalg.norm(r["c"] - c_true) < 0.005, (r["c"], c_true)
    assert env.angle_between_deg(r["R_wc"], R_true) < 0.15 and r["rms"] < 0.5
    for name, z in _true_heights(truth).items():                      # all used, the 20 deg tilted ones too
        i = _infos(res)[name]
        assert i["used_for_pose"] and abs(i["board_z"] - z) < 0.006, (name, i["board_z"], z)
        assert np.linalg.norm(np.r_[i["board_xy"], i["board_z"]] - truth[name]["centre"]) < 0.01
    assert _infos(res)["r4"]["own_tilt_deg"] > 15.0
    assert "floor only -> with the typed heights the camera moved" in text and "[WARN] the typed heights move" not in text
    cal = {p["name"]: p for p in yaml.safe_load(open(str(tmp_path / "cameras_calibrated.yaml")))["placements"]}
    assert cal["r4"]["used_for_pose"] and cal["r4"]["raised"] and abs(cal["r4"]["typed_z"] - truth["r4"]["centre"][2]) < 1e-9
    assert abs(res["marker"]["range_offset_mm"]) < 8.0


def test_a_wrong_height_is_left_out(session, tmp_path):
    truth = session[1]
    good = _true_heights(truth)
    wrong = dict(good, r3=good["r3"] + 0.10)
    (tmp_path / "a").mkdir()
    (tmp_path / "b").mkdir()
    res, text = _solve_with_heights(session, tmp_path / "a", wrong)
    without = {k: v for k, v in good.items() if k != "r3"}
    ref, _ = _solve_with_heights(session, tmp_path / "b", without)
    i = _infos(res)
    assert not i["r3"]["used_for_pose"] and "disagrees by more than 40 mm" in i["r3"]["height_note"]
    assert all(i[n]["used_for_pose"] for n in without)
    assert np.linalg.norm(res["results"][1]["c"] - ref["results"][1]["c"]) < 1e-6
    assert "no (height disagrees" in text
    # just inside the limit it is used
    (tmp_path / "c").mkdir()
    near, _ = _solve_with_heights(session, tmp_path / "c", {"r3": good["r3"] + 0.025})
    assert _infos(near)["r3"]["used_for_pose"]


def test_ignore_heights_and_no_heights_give_the_floor_only_pose(session, tmp_path):
    truth = session[1]
    res, text = _solve_with_heights(session, tmp_path, _true_heights(truth), ignore_heights=True)
    assert np.linalg.norm(res["results"][1]["c"] - session[2]["results"][1]["c"]) < 1e-9
    assert not any(i.get("used_for_pose") for i in _infos(res).values()) and "--ignore-heights" in text


def test_heights_need_three_floor_placements(session, tmp_path):
    truth = session[1]
    res, text = _solve_with_heights(session, tmp_path, _true_heights(truth), drop=("p4", "p5"))
    assert not any(i.get("used_for_pose") for i in _infos(res).values())
    assert "only 2 floor placement(s)" in text


def test_a_wrong_square_size_is_pointed_out(session, tmp_path):
    truth = session[1]
    res, text = _solve_with_heights(session, tmp_path, _true_heights(truth), square_mm=85.0 * 1.05,
                                    charuco_marker_mm=59.5 * 1.05)
    assert "check the board's square size" in text


# ---------------------------------------------------------------------------------------------------
# the prompts of make calibration_ext (locate_roof_camera.py --board-is-world), no camera: the capture is faked
# ---------------------------------------------------------------------------------------------------
def test_prompt_answers_are_understood():
    import locate_roof_camera as lrc
    for text, want in (("f", ("floor", None)), ("Floor", ("floor", None)), ("raised", ("raised", None)),
                       ("r 0.75", ("raised", "0.75")), ("raised 0,25", ("raised", "0,25")), ("0.25", ("raised", "0.25")),
                       ("table 1.0", ("raised", "1.0")), ("done", ("done", None)), ("d", ("done", None)), ("", None),
                       ("up", None), ("floor 2", None), ("done 1", None), ("raised 1 2", None)):
        assert lrc.parse_kind(text) == want, text
    assert lrc.parse_height("0,25", 0.01) == (0.25, None)
    for bad in ("25", "abc", "0.02", "0", "-1", "nan"):
        assert lrc.parse_height(bad, 0.01)[0] is None, bad


def _run_prompts(tmp_path, monkeypatch, answers, rc=lambda station, n: 0, board=BOARD):
    import argparse
    import builtins
    import locate_roof_camera as lrc
    calls = []

    def fake_capture(a, log=print):
        d = os.path.join(a.out, "sessions", a.session, a.station)
        os.makedirs(d, exist_ok=True)
        yaml.safe_dump({"board_xy": list(a.board_xy), "board_z": a.board_z, "board_yaw_deg": a.board_yaw,
                        "board_file": a.board}, open(os.path.join(d, "station.yaml"), "w"))
        calls.append(a.station)
        return rc(a.station, calls.count(a.station))
    monkeypatch.setattr(lrc.env, "capture", fake_capture)
    it = iter(answers)
    monkeypatch.setattr(builtins, "input", lambda *a: next(it))
    a = argparse.Namespace(board=board, out=str(tmp_path), session="s", device="udp:5600", frames=3, focus=0,
                           exposure=50, gain=100)
    lrc.capture_board_is_world(a)
    assert next(it, None) is None                                   # every answer was asked for
    return {s["name"]: s for s in env.load_stations(os.path.join(str(tmp_path), "sessions", "s"))}


def test_prompts_store_floor_and_raised_placements(tmp_path, monkeypatch):
    # thickness, Enter for p1, floor x4 (defaults), raised without height, with one on the line, a bare number, the old word
    # `table` with a typo and centimetres first, a refused answer, done
    st = _run_prompts(tmp_path, monkeypatch, ["0.004", "", "", "", "", "", "raised", "", "r 0.75", "0.35", "table", "25",
                                              "abc", "0,9", "up", "done"])
    assert sorted(st, key=lambda n: int(n[1:])) == ["p%d" % i for i in range(1, 10)]
    assert st["p1"]["reference"] and not st["p1"]["free"] and abs(st["p1"]["board_z"] - 0.004) < 1e-12
    for n in ("p2", "p3", "p4", "p5"):
        assert st[n]["free"] and not st[n]["raised"] and abs(st[n]["board_z"] - 0.004) < 1e-12 and "typed_z" not in st[n]
    for n, z in (("p6", None), ("p7", 0.75), ("p8", 0.35), ("p9", 0.9)):
        assert st[n]["raised"] and not st[n]["free"] and not st[n]["reference"] and st[n]["typed_z"] == z, (n, st[n])


def test_a_failed_capture_is_not_kept(tmp_path, monkeypatch):
    st = _run_prompts(tmp_path, monkeypatch, ["0.004", "", "", "done"], rc=lambda station, n: int(station == "p2"))
    assert sorted(st) == ["p1"]


def test_the_old_board_needs_the_height(tmp_path, monkeypatch):
    old = os.path.join(CAL, "boards", "charuco_8x6_85mm_A1.yaml")
    st = _run_prompts(tmp_path, monkeypatch, ["0.004", "", "raised", "", "0.8", "done"], board=old)
    assert st["p2"]["raised"] and st["p2"]["typed_z"] == 0.8

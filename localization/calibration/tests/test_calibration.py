"""Tests of the calibration tools with rendered images (no cameras needed).

    cd localization/calibration && python3 -I -m pytest -q tests          # host (system OpenCV)
    make test-calibration                                     # in the Foxy image (OpenCV 4.2), see localization/calibration/README.md
"""
import math
import os
import subprocess
import sys

import cv2
import numpy as np
import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
CAL = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, CAL)

import calib_common as cc  # noqa: E402
import calibrate_environment as env  # noqa: E402
import calibrate_intrinsics as intr  # noqa: E402
import synth  # noqa: E402

from aruco_detection.geometry import look_rotation  # noqa: E402

PY = [sys.executable] + (["-I"] if sys.flags.isolated else [])


# ---------------------------------------------------------------------------------------------------
# boards
# ---------------------------------------------------------------------------------------------------
def test_generated_boards_detect_themselves(tmp_path):
    for script, extra in (("generate_chessboard.py", []), ("generate_charuco.py", []),
                          ("generate_charuco.py", ["--preset", "a1"])):
        r = subprocess.run(PY + [os.path.join(CAL, script), "--out", str(tmp_path)] + extra, stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT, universal_newlines=True)
        assert r.returncode == 0, r.stdout
        assert "FAILED" not in r.stdout, r.stdout
    pdfs = sorted(p for p in os.listdir(tmp_path) if p.endswith(".pdf"))
    assert len(pdfs) == 4 and "charuco_8x6_85mm_A1_tiles_A4.pdf" in pdfs       # A1 also comes as A4 tiles
    tiles = open(os.path.join(tmp_path, "charuco_8x6_85mm_A1_tiles_A4.pdf"), "rb").read()
    assert tiles.count(b"/Type /Page ") == 17 and b"/MediaBox [0 0 841.890 595.276]" in tiles    # overview + 4 x 4 tiles
    # the PDF page is the paper size, exactly (in points): A4 landscape 841.89 x 595.28
    data = open(os.path.join(tmp_path, "chessboard_10x7_25mm_A4.pdf"), "rb").read()
    assert data.startswith(b"%PDF-1.4") and data.rstrip().endswith(b"%%EOF")
    assert b"/MediaBox [0 0 841.890 595.276]" in data


def test_committed_boards_match_the_generator(tmp_path):
    """boards/ holds the printable files: the sidecar says what was drawn."""
    for stem in ("chessboard_10x7_25mm_A4", "charuco_4x3_50mm_A4", "charuco_8x6_85mm_A1"):
        board, meta = cc.load_board(os.path.join(CAL, "boards", stem + ".yaml"))
        img = cv2.imread(os.path.join(CAL, "boards", stem + ".png"), cv2.IMREAD_GRAYSCALE)
        pw, ph = meta["paper"]["width_mm"], meta["paper"]["height_mm"]
        assert abs(img.shape[1] / meta["paper"]["dpi"] * 25.4 - pw) < 0.3
        assert abs(img.shape[0] / meta["paper"]["dpi"] * 25.4 - ph) < 0.3
        x0, y0 = meta["origin_on_sheet_mm"]["x"], meta["origin_on_sheet_mm"]["y"]
        bw, bh = board.size_m
        px = lambda mm: int(round(mm / 25.4 * meta["paper"]["dpi"]))
        m = px(5.0)                                   # a few mm of white sheet around the grid, as when it is printed
        crop = img[px(y0) - m:px(y0 + 1e3 * bh) + m, px(x0) - m:px(x0 + 1e3 * bw) + m]
        det = board.detect(crop)
        assert det is not None and len(det[1]) == len(board.corner_xyz())


def test_charuco_ids_do_not_collide_with_the_drone_markers():
    board, meta = cc.load_board(os.path.join(CAL, "boards", "charuco_8x6_85mm_A1.yaml"))
    assert board.dict_name != "DICT_4X4_50"
    img = cv2.imread(os.path.join(CAL, "boards", "charuco_8x6_85mm_A1.png"), cv2.IMREAD_GRAYSCALE)
    small = cv2.resize(img, None, fx=0.25, fy=0.25, interpolation=cv2.INTER_AREA)
    from aruco_detection.detection import Detector
    found = [i for i, _ in Detector(ids=list(range(0, 11)) + [40, 41, 42, 43]).detect(small)]
    assert found == [meta["test_marker"]["id"]]          # only the test marker is a DICT_4X4_50 marker


# ---------------------------------------------------------------------------------------------------
# intrinsics
# ---------------------------------------------------------------------------------------------------
K_TRUE = np.array([[1352.0, 0, 951.3], [0, 1352.0, 541.9], [0, 0, 1.0]])
D_TRUE = np.array([-0.045, 0.021, 0.0006, -0.0004, 0.0])
SIZE = (1920, 1080)


def random_board_poses(rng, n, bw, bh, zr=(0.55, 1.1), max_tilt=42.0):
    poses = []
    while len(poses) < n:
        z = rng.uniform(*zr)
        cx, cy = rng.uniform(-1, 1) * (z * 0.70 - 0.13), rng.uniform(-1, 1) * (z * 0.39 - 0.09)
        tilt = math.radians(rng.uniform(0, max_tilt))
        az = rng.uniform(0, 2 * math.pi)
        Rt, _ = cv2.Rodrigues(np.array([math.cos(az), math.sin(az), 0.0]) * tilt)
        Rr, _ = cv2.Rodrigues(np.array([0, 0, math.radians(rng.uniform(-30, 30))]))
        R = Rt @ Rr
        t = np.array([cx, cy, z]) - R @ np.array([bw / 2, bh / 2, 0.0])
        corners = np.array([[0, 0, 0], [bw, 0, 0], [bw, bh, 0], [0, bh, 0]]) @ R.T + t
        if (corners[:, 2] < 0.3).any():
            continue
        uv = cv2.projectPoints(corners, np.zeros(3), np.zeros(3), K_TRUE, D_TRUE)[0].reshape(-1, 2)
        if (uv < 5).any() or (uv[:, 0] > SIZE[0] - 5).any() or (uv[:, 1] > SIZE[1] - 5).any():
            continue
        poses.append((R, t))
    return poses


@pytest.fixture(scope="module")
def intrinsics_images(tmp_path_factory):
    d = tmp_path_factory.mktemp("intr")
    sheet, meta = synth.load_sheet("chessboard_10x7_25mm_A4")
    for i, (R, t) in enumerate(random_board_poses(np.random.RandomState(3), 26, 0.25, 0.175)):
        cv2.imwrite(str(d / ("v%03d.png" % i)), synth.render_plane(sheet, meta, K_TRUE, D_TRUE, SIZE, R, t, seed=i))
    return d


def test_intrinsics_recover_the_truth(intrinsics_images, tmp_path):
    class A:
        camera, device, images = 1, None, str(intrinsics_images / "*.png")
        board = os.path.join(CAL, "boards", "chessboard_10x7_25mm_A4.yaml")
        square_mm = marker_mm = None
        min_corners, min_views, model, free_aspect = 12, 12, "standard", False
        focus, install, out = 0, False, str(tmp_path)
    res, kept, verdict = intr.run(A, log=lambda *a: None)
    K, d = res["K"], res["dist"]
    assert res["rms"] < 0.15
    assert abs(K[0, 0] - K_TRUE[0, 0]) < 0.004 * K_TRUE[0, 0]           # 0.4 %
    assert abs(K[0, 2] - K_TRUE[0, 2]) < 3.0 and abs(K[1, 2] - K_TRUE[1, 2]) < 3.0
    assert abs(d[0] - D_TRUE[0]) < 0.01 and abs(d[1] - D_TRUE[1]) < 0.03
    assert all(level != "bad" for level, _ in verdict)
    # the YAML is what aruco_detection reads
    from aruco_detection.geometry import read_calibration_yaml
    y = read_calibration_yaml(str(tmp_path / "cam1_c920.yaml"))
    assert abs(y["fx"] - K[0, 0]) < 1e-6 and y["width"] == 1920 and len(y["distortion"]) == 5


def test_intrinsics_warn_on_poor_data(intrinsics_images, tmp_path):
    """Only fronto-parallel views: the tool must say the tilt is missing."""
    board, _ = cc.load_board(os.path.join(CAL, "boards", "chessboard_10x7_25mm_A4.yaml"))
    sheet, meta = synth.load_sheet("chessboard_10x7_25mm_A4")
    views = []
    rng = np.random.RandomState(5)
    for i, (R, t) in enumerate(random_board_poses(rng, 14, 0.25, 0.175, max_tilt=3.0)):
        img = synth.render_plane(sheet, meta, K_TRUE, D_TRUE, SIZE, R, t, seed=i)
        views.append(intr.view_from_detection(board, board.detect(img)))
    res = intr.calibrate_views(views, SIZE)
    verdict = intr.assess(res, views, SIZE, None, intr.nominal_K(SIZE))
    assert any(level == "warn" and "tilted" in text for level, text in verdict)


def test_charuco_intrinsics_with_partial_views(tmp_path):
    board, meta0 = cc.load_board(os.path.join(CAL, "boards", "charuco_4x3_50mm_A4.yaml"))
    sheet, meta = synth.load_sheet("charuco_4x3_50mm_A4")
    views = []
    rng = np.random.RandomState(11)
    bw, bh = board.size_m
    for i, (R, t) in enumerate(random_board_poses(rng, 24, bw, bh, zr=(0.4, 0.8))):
        img = synth.render_plane(sheet, meta, K_TRUE, D_TRUE, SIZE, R, t, seed=i)
        det = board.detect(img)
        assert det is not None
        views.append(intr.view_from_detection(board, det))
    res, kept = intr.calibrate_robust(views, SIZE, log=lambda *a: None)
    assert res["rms"] < 0.2
    assert abs(res["K"][0, 0] - K_TRUE[0, 0]) < 0.005 * K_TRUE[0, 0]


# ---------------------------------------------------------------------------------------------------
# environment
# ---------------------------------------------------------------------------------------------------
def physical_board_pose(bw, bh, centre_xy, z, yaw_deg):
    """Board frame -> world from first principles, independent of calib_common.board_to_world: a sheet lying face up seen
    from above shows its right side toward +x and its top edge toward +y when yaw = 0 (turned counter-clockwise by yaw)."""
    psi = math.radians(yaw_deg)
    rot = lambda v: np.array([math.cos(psi) * v[0] - math.sin(psi) * v[1], math.sin(psi) * v[0] + math.cos(psi) * v[1], 0.0])

    def world(u, v):                       # u metres to the right of the grid corner, v metres DOWN the print
        loc = np.array([u - bw / 2, -(v - bh / 2)])
        return np.array([centre_xy[0], centre_xy[1], z]) + rot(loc)
    o = world(0, 0)
    ex, ey = world(1, 0) - o, world(0, 1) - o
    return np.column_stack([ex, ey, np.cross(ex, ey)]), o


def test_board_convention_matches_first_principles():
    for xy, z, yaw in (((0, 0), 0.0, 0.0), ((0.4, -0.2), 0.5, 37.0), ((-1, 0.3), 1.0, -90.0)):
        R1, t1 = cc.board_to_world(0.68, 0.51, xy, z, yaw)
        R2, t2 = physical_board_pose(0.68, 0.51, xy, z, yaw)
        assert np.allclose(R1, R2, atol=1e-12) and np.allclose(t1, t2, atol=1e-12)
        assert np.allclose(R1[:, 2], [0, 0, -1])                       # z into the sheet = down


TRUE_CAMS = {   # intentionally NOT the nominal poses: 2-3 cm and about 1 deg off
    1: dict(position=[0.021, -0.514, 3.972], tilt=5.9, toward=(0.0, -1.0)),
    2: dict(position=[-0.017, 0.489, 4.026], tilt=4.1, toward=(0.05, 1.0)),
}
INTR_TRUE = {1: (K_TRUE, D_TRUE), 2: (np.array([[1366.0, 0, 944.0], [0, 1366.0, 536.5], [0, 0, 1.0]]),
                                      np.array([-0.052, 0.034, -0.0003, 0.0005, 0.0]))}
STATIONS = [("floor", (0.0, 0.0), 0.0, 0.0), ("box05", (0.35, 0.15), 0.5, 25.0), ("box10", (-0.3, -0.1), 1.0, -40.0)]


def true_camera(k):
    s = TRUE_CAMS[k]
    t = math.radians(s["tilt"])
    d = np.array(s["toward"]) / np.linalg.norm(s["toward"])
    R = look_rotation([math.sin(t) * d[0], math.sin(t) * d[1], -math.cos(t)], (0, 1.0, 0))
    return R, np.array(s["position"])


@pytest.fixture(scope="module")
def room_session(tmp_path_factory):
    out = tmp_path_factory.mktemp("env")
    sheet, meta = synth.load_sheet("charuco_8x6_85mm_A1")
    board, _ = cc.load_board(os.path.join(CAL, "boards", "charuco_8x6_85mm_A1.yaml"))
    bw, bh = board.size_m
    for k, (K, D) in INTR_TRUE.items():
        cc.write_intrinsics_yaml(str(out / ("cam%d_c920.yaml" % k)), "cam%d" % k, K, D, SIZE)
    for name, xy, z, yaw in STATIONS:
        sd = out / "sessions" / "room" / name
        for k in (1, 2):
            (sd / ("cam%d" % k)).mkdir(parents=True)
            R_wc, c = true_camera(k)
            R_wb, t_wb = physical_board_pose(bw, bh, xy, z, yaw)
            R_cb, t_cb = synth.cam_from_world_pose(R_wc, c, R_wb, t_wb)
            K, D = INTR_TRUE[k]
            for i in range(4):
                img = synth.render_plane(sheet, meta, K, D, SIZE, R_cb, t_cb, seed=100 * k + i, blur=0.6)
                cv2.imwrite(str(sd / ("cam%d" % k) / ("frame_%03d.png" % i)), img)
        with open(sd / "station.yaml", "w") as f:
            yaml.safe_dump({"board_xy": list(xy), "board_z": z, "board_yaw_deg": yaw}, f)
    return out


class SolveArgs:
    def __init__(self, out, **kw):
        self.board = os.path.join(CAL, "boards", "charuco_8x6_85mm_A1.yaml")
        self.out, self.session = str(out), "room"
        self.cameras_file = os.path.join(HERE, "cameras_two.yaml")
        self.intrinsics_dir = [str(out)]
        self.square_mm = self.marker_mm = None
        self.marker_size = 0.05
        self.__dict__.update(kw)


def test_environment_recovers_camera_poses(room_session):
    r = env.solve(SolveArgs(room_session), log=lambda *a: None)["results"]
    for k in (1, 2):
        R_true, c_true = true_camera(k)
        assert np.linalg.norm(r[k]["c"] - c_true) < 0.010, (k, r[k]["c"], c_true)          # 1 cm
        assert env.angle_between_deg(r[k]["R_wc"], R_true) < 0.25
        assert r[k]["rms"] < 0.5
        assert np.all(r[k]["sigma_c"] < 0.02)
    cal = yaml.safe_load(open(os.path.join(room_session, "cameras_calibrated.yaml")))
    assert [c["index"] for c in cal["cameras"]] == [1, 2]
    # the YAML loads in the EKF and gives the same pose
    from aruco_detection.geometry import load_cameras
    cams = load_cameras(os.path.join(room_session, "cameras_calibrated.yaml"))["cameras"]
    for c in cams:
        assert np.linalg.norm(c["c"] - r[c["index"]]["c"]) < 1e-9
        assert np.allclose(c["R_wc"], r[c["index"]]["R_wc"], atol=1e-9)
        assert c["dist"] is not None and abs(c["K"][0, 0] - INTR_TRUE[c["index"]][0][0, 0]) < 1e-6


def test_environment_single_station_is_weaker_and_says_so(room_session, tmp_path):
    """One flat station at 4 m (board 0.7 m wide) is a weak geometry: the pose is a few cm off even though the noise-based
    1-sigma is small, so the tool must warn; the three-station solution (different heights) is within 1 cm."""
    import shutil
    d = tmp_path / "sessions" / "room"
    shutil.copytree(room_session / "sessions" / "room" / "floor", d / "floor")
    lines = []
    one = env.solve(SolveArgs(tmp_path, intrinsics_dir=[str(room_session)]), log=lines.append)["results"]
    assert any("same height" in l for l in lines)
    three = env.solve(SolveArgs(room_session), log=lambda *a: None)["results"]
    for k in (1, 2):
        err1 = np.linalg.norm(one[k]["c"] - true_camera(k)[1])
        err3 = np.linalg.norm(three[k]["c"] - true_camera(k)[1])
        assert err1 < 0.12
        assert err3 < 0.01 and err3 < err1


def test_wrong_board_heading_is_detected(room_session, tmp_path):
    """A board turned 90 deg from what was entered gives an implausible pose, and the tool says so."""
    import shutil
    d = tmp_path / "sessions" / "room" / "floor"
    shutil.copytree(room_session / "sessions" / "room" / "floor", d)
    info = yaml.safe_load(open(d / "station.yaml"))
    info["board_yaw_deg"] = 90.0
    yaml.safe_dump(info, open(d / "station.yaml", "w"))
    lines = []
    r = env.solve(SolveArgs(tmp_path, intrinsics_dir=[str(room_session)]), log=lines.append)["results"]
    assert any("WARN" in l or "BAD" in l for l in lines)


def test_marker_corner_bias_is_measured(room_session):
    out = env.solve(SolveArgs(room_session), log=lambda *a: None)
    rows = out["marker_rows"]
    assert len(rows) >= 4                                      # test marker seen in several (camera, station) pairs
    grow = [r["grow_px"] for r in rows]
    assert all(-0.6 < g < 1.2 for g in grow), grow              # a few tenths of a pixel at most
    assert abs(out["marker"]["corner_grow_px"] - np.mean(grow)) < 0.3 or out["marker"]["scale_separated"]
    for r in rows:
        assert np.linalg.norm(r["centre_off"]) < 0.8          # centre of the marker where the board says it is


def test_fit_marker_separates_scale_from_bias():
    rows = [dict(side_exp=s, side_det=s * 1.02 - 0.3) for s in (14.0, 20.0, 28.0, 40.0)]
    f = env.fit_marker(rows, 0.0495)
    assert f["separated"] and abs(f["grow_px"] - 0.3) < 1e-6 and abs(f["scale_eps"] - 0.02) < 1e-9
    one = env.fit_marker(rows[:1], 0.0495)
    assert not one["separated"] and abs(one["grow_px"] - (14.0 - (14.0 * 1.02 - 0.3))) < 1e-9


def test_a4_board_with_raised_stations(tmp_path):
    """The default A4 sheet (50 mm squares) works when it is raised to z = 1.7-2.0 m (2-2.5 m from the cameras)."""
    sheet, meta = synth.load_sheet("charuco_4x3_50mm_A4")
    board, _ = cc.load_board(os.path.join(CAL, "boards", "charuco_4x3_50mm_A4.yaml"))
    bw, bh = board.size_m
    for k, (K, D) in INTR_TRUE.items():
        cc.write_intrinsics_yaml(str(tmp_path / ("cam%d_c920.yaml" % k)), "cam%d" % k, K, D, SIZE)
    for name, xy, z, yaw in (("z170", (0.0, 0.0), 1.7, 0.0), ("z185", (0.2, 0.05), 1.85, 30.0), ("z20", (-0.2, -0.05), 2.0, -35.0)):
        sd = tmp_path / "sessions" / "room" / name
        for k in (1, 2):
            (sd / ("cam%d" % k)).mkdir(parents=True)
            R_wc, c = true_camera(k)
            R_wb, t_wb = physical_board_pose(bw, bh, xy, z, yaw)
            R_cb, t_cb = synth.cam_from_world_pose(R_wc, c, R_wb, t_wb)
            for i in range(4):
                img = synth.render_plane(sheet, meta, *INTR_TRUE[k], SIZE, R_cb, t_cb, seed=10 * k + i, blur=0.6)
                cv2.imwrite(str(sd / ("cam%d" % k) / ("frame_%03d.png" % i)), img)
        with open(sd / "station.yaml", "w") as f:
            yaml.safe_dump({"board_xy": list(xy), "board_z": z, "board_yaw_deg": yaw}, f)
    r = env.solve(SolveArgs(tmp_path, board=os.path.join(CAL, "boards", "charuco_4x3_50mm_A4.yaml")),
                  log=lambda *a: None)["results"]
    for k in (1, 2):
        assert np.linalg.norm(r[k]["c"] - true_camera(k)[1]) < 0.02, (k, r[k]["c"])
        assert env.angle_between_deg(r[k]["R_wc"], true_camera(k)[0]) < 0.4


def test_plan_runs(capsys):
    class A:
        board = os.path.join(CAL, "boards", "charuco_8x6_85mm_A1.yaml")
        cameras_file = os.path.join(HERE, "cameras_two.yaml")
        board_xy, board_yaw = [0.0, 0.0], 0.0
    lines = []
    env.plan(A, log=lines.append)
    text = "\n".join(lines)
    assert "cam1 sees 35/35 corners" in text and "cam2 sees 35/35 corners" in text


# ---------------------------------------------------------------------------------------------------
# the final setup: ONE camera flat on the roof of the 3 x 3 x 3 m room, A2 ChArUco board lying on the floor
# ---------------------------------------------------------------------------------------------------
ROOF_POS = np.array([0.012, -0.020, 2.985])
ROOF_TILT, ROOF_TOWARD = 0.8, (0.6, 0.8)
ROOF_STATIONS = [("p1", (0.0, 0.0), 0.0, 0.0), ("p2", (0.6, 0.4), 0.0, 30.0), ("p3", (-0.6, -0.4), 0.0, -35.0),
                 ("p4", (0.0, 0.0), 1.0, 15.0)]


@pytest.fixture(scope="module")
def roof_session(tmp_path_factory):
    out = tmp_path_factory.mktemp("roof")
    stem = "charuco_7x5_70mm_A2"
    sheet, meta = synth.load_sheet(stem)
    board, _ = cc.load_board(os.path.join(CAL, "boards", stem + ".yaml"))
    bw, bh = board.size_m
    K, D = INTR_TRUE[1]
    cc.write_intrinsics_yaml(str(out / "cam1_c920.yaml"), "cam1", K, D, SIZE)
    t = math.radians(ROOF_TILT)
    d = np.array(ROOF_TOWARD) / np.linalg.norm(ROOF_TOWARD)
    R_wc = look_rotation([math.sin(t) * d[0], math.sin(t) * d[1], -math.cos(t)], (0, 1.0, 0))
    for name, xy, z, yaw in ROOF_STATIONS:
        sd = out / "sessions" / "roof" / name
        (sd / "cam1").mkdir(parents=True)
        R_wb, t_wb = physical_board_pose(bw, bh, xy, z, yaw)
        R_cb, t_cb = synth.cam_from_world_pose(R_wc, ROOF_POS, R_wb, t_wb)
        for i in range(4):
            cv2.imwrite(str(sd / "cam1" / ("frame_%03d.png" % i)),
                        synth.render_plane(sheet, meta, K, D, SIZE, R_cb, t_cb, seed=10 + i, blur=0.6))
        with open(sd / "station.yaml", "w") as f:
            yaml.safe_dump({"board_xy": list(xy), "board_z": z, "board_yaw_deg": yaw}, f)
    return out, R_wc


def test_roof_camera_pose_from_floor_board(roof_session):
    """Camera 3 m up, looking (almost) straight down: position within 5 mm and orientation within 0.2 deg of the truth from
    the floor placements plus the raised one, written to a yaml that aruco_detection loads."""
    out, R_true = roof_session
    a = SolveArgs(out, session="roof", board=os.path.join(CAL, "boards", "charuco_7x5_70mm_A2.yaml"))
    r = env.solve(a, log=lambda *x: None)["results"][1]
    assert np.linalg.norm(r["c"] - ROOF_POS) < 0.005, (r["c"], ROOF_POS)
    assert env.angle_between_deg(r["R_wc"], R_true) < 0.2
    assert r["rms"] < 0.5
    from aruco_detection.geometry import load_cameras
    cam = load_cameras(os.path.join(str(out), "cameras_calibrated.yaml"))["cameras"]
    assert len(cam) == 1 and np.linalg.norm(cam[0]["c"] - r["c"]) < 1e-9


# ---------------------------------------------------------------------------------------------------
# board is the world (locate_roof_camera.py --board-is-world): nothing measured but the thickness and a table height
# ---------------------------------------------------------------------------------------------------
BIW_THICK = 0.006
# truth (hidden from the solver except the reference p1 at the origin, heading 0): floor placements near the picture
# corners at any heading, and one on a table
BIW_STATIONS = [("p1", (0.0, 0.0), BIW_THICK, 0.0, True), ("p2", (1.05, 0.55), BIW_THICK, 37.0, False),
                ("p3", (-1.10, 0.50), BIW_THICK, -62.0, False), ("p4", (-1.00, -0.55), BIW_THICK, 151.0, False),
                ("p5", (1.10, -0.50), BIW_THICK, -118.0, False), ("p6", (0.25, -0.15), 0.912, 20.0, False)]


def _biw_session(out, stations):
    stem = "charuco_8x6_85mm_A1"
    sheet, meta = synth.load_sheet(stem)
    board, _ = cc.load_board(os.path.join(CAL, "boards", stem + ".yaml"))
    bw, bh = board.size_m
    K, D = INTR_TRUE[1]
    cc.write_intrinsics_yaml(str(out / "cam1_c920.yaml"), "cam1", K, D, SIZE)
    t = math.radians(ROOF_TILT)
    d = np.array(ROOF_TOWARD) / np.linalg.norm(ROOF_TOWARD)
    R_wc = look_rotation([math.sin(t) * d[0], math.sin(t) * d[1], -math.cos(t)], (0, 1.0, 0))
    for name, xy, z, yaw, ref in stations:
        sd = out / "sessions" / "biw" / name
        (sd / "cam1").mkdir(parents=True)
        R_wb, t_wb = physical_board_pose(bw, bh, xy, z, yaw)
        R_cb, t_cb = synth.cam_from_world_pose(R_wc, ROOF_POS, R_wb, t_wb)
        for i in range(4):
            cv2.imwrite(str(sd / "cam1" / ("frame_%03d.png" % i)),
                        synth.render_plane(sheet, meta, K, D, SIZE, R_cb, t_cb, seed=40 + i, blur=0.6))
        info = {"board_xy": [0.0, 0.0], "board_z": z, "board_yaw_deg": 0.0, "reference": ref, "free": not ref}
        with open(sd / "station.yaml", "w") as f:
            yaml.safe_dump(info, f)
    return R_wc


def test_board_is_world_recovers_the_camera(tmp_path):
    """Only p1's frame, the thickness and the table height are known: camera within 5 mm / 0.15 deg, free placements found."""
    R_true = _biw_session(tmp_path, BIW_STATIONS)
    a = SolveArgs(tmp_path, session="biw", board=os.path.join(CAL, "boards", "charuco_8x6_85mm_A1.yaml"))
    lines = []
    out = env.solve(a, log=lines.append)
    r = out["results"][1]
    assert np.linalg.norm(r["c"] - ROOF_POS) < 0.005, (r["c"], ROOF_POS)
    assert env.angle_between_deg(r["R_wc"], R_true) < 0.15
    assert r["rms"] < 0.5
    st = {s["name"]: s for s in env.load_stations(os.path.join(str(tmp_path), "sessions", "biw"))}
    solved = {ps["info"]["name"]: ps["info"] for ps in r["per_station"].values()}
    for name, xy, z, yaw, ref in BIW_STATIONS[1:]:
        s = solved[name]
        assert np.hypot(s["board_xy"][0] - xy[0], s["board_xy"][1] - xy[1]) < 0.01, (name, s["board_xy"], xy)
        assert abs((s["board_yaw_deg"] - yaw + 180) % 360 - 180) < 0.3, (name, s["board_yaw_deg"], yaw)
    text = "\n".join(lines)
    assert "BOARD IS THE WORLD" in text and "solved at" in text and "[WARN] one placement only" not in text
    assert st["p2"]["free"] and st["p1"]["reference"]
    from aruco_detection.geometry import load_cameras
    cam = load_cameras(os.path.join(str(tmp_path), "cameras_calibrated.yaml"))["cameras"]
    assert len(cam) == 1 and np.linalg.norm(cam[0]["c"] - r["c"]) < 1e-9
    # the solved placements are written out (mocap_board_align.py pairs them with the board's mocap body)
    with open(os.path.join(str(tmp_path), "cameras_calibrated.yaml")) as f:
        pls = {p["name"]: p for p in yaml.safe_load(f)["placements"]}
    assert set(pls) == {s[0] for s in BIW_STATIONS} and pls["p1"]["reference"]
    for name, xy, z, yaw, ref in BIW_STATIONS[1:]:
        assert np.hypot(pls[name]["board_xy"][0] - xy[0], pls[name]["board_xy"][1] - xy[1]) < 0.01
        assert pls[name]["free"] and abs(pls[name]["board_z"] - z) < 1e-9


def test_board_is_world_single_placement_warns(tmp_path):
    _biw_session(tmp_path, BIW_STATIONS[:1])
    a = SolveArgs(tmp_path, session="biw", board=os.path.join(CAL, "boards", "charuco_8x6_85mm_A1.yaml"))
    lines = []
    env.solve(a, log=lines.append)
    text = "\n".join(lines)
    assert "[WARN] one placement only" in text


def test_recentre_world_puts_the_view_centre_at_the_origin():
    import math
    import numpy as np
    import calibrate_environment as env
    a = math.radians(30.0)   # a level camera at 3 m, picture right side at heading 30 deg, anywhere in the board frame
    R = np.array([[math.cos(a), math.sin(a), 0], [math.sin(a), -math.cos(a), 0], [0, 0, -1.0]])
    cam = dict(name="cam1", position=[0.4, -0.7, 3.0], R_wc=list(R.ravel()),
               intrinsics=dict(fx=1000.0, fy=1000.0, cx=960.0, cy=600.0, width=1920, height=1080))
    out = dict(cameras=[cam], placements=[dict(board_xy=[0.0, 0.0], board_yaw_deg=0.0)])
    before = env.view_centre(cam, 1.0, 90.0)
    p = np.array(cam["position"][:2])
    origin, psi = env.recentre_world(out, 1.0)
    np.testing.assert_allclose(origin, before)
    np.testing.assert_allclose(env.view_centre(cam, 1.0, 90.0), [0.0, 0.0], atol=1e-9)
    assert abs(psi - 30.0) < 1e-9 and abs(cam["R_wc"][3]) < 1e-9        # +x is the picture's right side
    assert cam["position"][2] == 3.0
    pl = out["placements"][0]                                            # board and camera keep their relative pose
    assert abs(np.linalg.norm(np.array(pl["board_xy"]) - cam["position"][:2]) - np.linalg.norm(p)) < 1e-9
    assert abs(pl["board_yaw_deg"] + 30.0) < 1e-9

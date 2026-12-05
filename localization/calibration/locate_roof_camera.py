#!/usr/bin/env python3
"""Pose of THE roof camera (one camera, 3 x 3 x 3 m room) from a ChArUco board lying on the floor: capture + solve in one run.

    python3 -I locate_roof_camera.py                      # asks for each board placement, captures /dev/cam1, solves at the end
    python3 -I locate_roof_camera.py --session roof1 --solve-only      # re-solve stored frames (e.g. after --square-mm)

World = ENU, origin at the CENTRE of the floor, x east (room breadth), y north (the image's up side), z up. The board's top edge
points to +y when its heading is 0. The result, config/localization/calibration/cameras_calibrated.yaml, holds the camera's exact position (x, y, height)
and full rotation (tilt + heading) in that frame; ekf_fusion (cameras_file:=<that file>) then reports /ekf2/droneK/odom in
metric ENU. Needs the intrinsics first (calibrate_intrinsics.py --camera 1 --install, chessboard, locked focus).

Placements (default board: A2 7 x 5 x 70 mm, 49 mm markers: 32 px squares from 3 m, still 22 px from the 3 m camera at the floor edge):
  1. floor, centre of the room, heading 0                  <- defines the origin and +y; mark its centre and top edge with tape
  2. floor, shifted (+0.6, +0.4), turned 30 deg
  3. floor, shifted (-0.6, -0.4), turned -35 deg
  4. (recommended) board on a table / box at the FLIGHT height (~1 m, measure the surface height): pins the camera height and tilt
     in the volume the drones fly in.
Measure each board centre with a tape (+-2 mm) and keep the sheet FLAT and still while it captures (15 frames).

BOARD IS THE WORLD (--board-is-world): nothing to measure but the board thickness (and a table height if you use one).
    python3 -I locate_roof_camera.py --board-is-world --board boards/charuco_8x6_85mm_A1.yaml --device /dev/video2
  1. the board flat on the floor, roughly at the room centre, any position and heading that is easy: the floor under it is
     z = 0 (its surface is at z = the board thickness). After the solve the written file's origin is moved to the middle of the
     camera's usable view at --center-height and +x to the picture's right side (--keep-board-origin: the board's centre and top
     edge define origin and +y instead).
  2.. more floor placements ANYWHERE, any heading, nothing typed: put them near the 4 corners of the picture (fully visible).
     They are solved together with the camera and pin its tilt.
  +   (recommended) RAISED ones (a box, a table, a stand; any tilt): answer `raised`, then the height of the printed surface at
      the board centre, or Enter if unknown (`raised 0.75` or just `0.75` does both). The height is estimated from the picture
      too; only if both agree within --height-tol-mm (40) it also helps the camera pose (tilt solved, never assumed level).
MOCAP ALIGNMENT (the board carries the mocap body `charuco`): record the mocap during the whole session (make mocap + make bag), give
every placement a DIFFERENT heading (0, 90, 180, 270 deg, ...) and spread them over the room; then
    python3 -I mocap_board_align.py --bag <bag> --body-height <m>   ->  config/localization/calibration/cameras_mocap.yaml (see that script).
Re-solve stored frames the same way: --session <name> --solve-only (the placements remember they are free).
"""
import argparse
import os
import shutil
import sys

import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_common as cc  # noqa: E402
import calibrate_environment as env  # noqa: E402

BOARD = os.path.join(cc.REPO, "calibration", "boards", "charuco_7x5_70mm_A2.yaml")
MARKERS_FILE = os.path.join(cc.REPO, "config", "markers.yaml")   # THE place for marker sizes


def marker_defaults():
    """Defaults from config/markers.yaml: board file, ChArUco square, test marker, drone marker (a missing file or
    key = the old defaults; a command-line option always wins)."""
    try:
        with open(MARKERS_FILE) as f:
            m = yaml.safe_load(f) or {}
    except OSError:
        m = {}
    cal = m.get("calibration") or {}
    board = cal.get("board")
    if board and not os.path.isabs(board):
        board = os.path.join(cc.REPO, "calibration", board)
    drone_cm = m.get("drone_marker_cm")
    return {"board": board or BOARD, "square_mm": cal.get("charuco_square", cal.get("charuco_square_mm")),
            "marker_mm": cal.get("test_marker_mm"), "charuco_marker_mm": cal.get("charuco_marker"),
            "marker_size": float(drone_cm) / 100.0 if drone_cm else 0.06}
PLACEMENTS = [("0 0", 0.0, 0.0), ("0.6 0.4", 0.0, 30.0), ("-0.6 -0.4", 0.0, -35.0), ("0 0", 1.0, 15.0)]


def ask(prompt, default):
    v = input("%s [%s]: " % (prompt, default)).strip()
    return v if v else str(default)


def main():
    md = marker_defaults()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--session", default="roof_" + cc.stamp())
    ap.add_argument("--board", default=md["board"], help="board file (default: calibration.board of markers.yaml)")
    ap.add_argument("--device", help="e.g. /dev/video0 (default /dev/cam1 or the first Logitech); 'udp:5600' = the Jetson pole camera")
    ap.add_argument("--jetson", action="store_true",
                    help="the Jetson pole camera: --device udp:5600 and the lens file ~/.magis/cameras/cam1_pole.yaml "
                         "(use it with --solve-only too; stop make camera / cam_check first, one receiver per port)")
    ap.add_argument("--frames", type=int, default=15)
    ap.add_argument("--focus", type=int, default=0, help="the locked focus used for the intrinsics")
    ap.add_argument("--exposure", type=int, default=50,
                    help="manual exposure, 100 us units (default 50 = 5 ms, as camera_driver.yaml); -1 = leave the camera as it is")
    ap.add_argument("--gain", type=int, default=100, help="gain (default 100, as camera_driver.yaml); -1 = leave it")
    ap.add_argument("--cameras-file", default=env.DEFAULT_CAMERAS, help="nominal pose (start value, comparison)")
    ap.add_argument("--square-mm", type=float, default=md["square_mm"],
                    help="MEASURED square size of the printed board (default: calibration.charuco_square of markers.yaml)")
    ap.add_argument("--charuco-marker-mm", type=float, default=md["charuco_marker_mm"],
                    help="MEASURED size of the ArUco markers inside the board squares (default: calibration.charuco_marker of "
                         "markers.yaml; none = the board file)")
    ap.add_argument("--marker-mm", type=float, default=md["marker_mm"],
                    help="measured size of the test marker (default: calibration.test_marker_mm of markers.yaml)")
    ap.add_argument("--marker-size", type=float, default=md["marker_size"],
                    help="drone marker size [m] (default: drone_marker_cm of markers.yaml)")
    ap.add_argument("--solve-only", action="store_true")
    env.add_height_arguments(ap)
    ap.add_argument("--board-is-world", action="store_true",
                    help="no positions to measure: placement 1 defines the frame, the others are solved (see above)")
    ap.add_argument("--center-height", type=float, default=1.0,
                    help="--board-is-world: (0, 0) of the written file is moved to the middle of the usable view at this height [m], "
                         "+x to the picture's right side, so the first board need not be aligned (default %(default)s)")
    ap.add_argument("--view-margin-px", type=float, default=90.0, help="the usable view (safety.yaml camera_view.margin_px)")
    ap.add_argument("--keep-board-origin", action="store_true", help="the first board defines origin and axes (the old behaviour)")
    ap.add_argument("--out", default=cc.OUT_DIR)
    a = ap.parse_args()
    given = lambda flag: any(x == flag or x.startswith(flag + "=") for x in sys.argv[1:])
    if given("--square-mm") and not given("--charuco-marker-mm") and md["square_mm"] and md["charuco_marker_mm"]:
        # a print at another scale (e.g. the A1 board on A2): the markers inside the squares shrink with it
        a.charuco_marker_mm = md["charuco_marker_mm"] * a.square_mm / float(md["square_mm"])
        print("square %.2f mm measured: ChArUco marker scaled to %.2f mm (give --charuco-marker-mm if you measured it)"
              % (a.square_mm, a.charuco_marker_mm))
    sdir = os.path.join(a.out, "sessions", a.session)
    if not a.solve_only and os.path.isdir(sdir) and any(n.startswith("p") for n in os.listdir(sdir)):
        sys.exit("session %s already holds placements (%s): a new capture would overwrite them. Choose another name "
                 "(SESSION=... / --session), or re-solve them (SOLVE=1 / --solve-only)" % (a.session, sdir))
    if a.solve_only and not any(x == "--board" or x.startswith("--board=") for x in sys.argv[1:]):
        # re-solving stored frames: the board they were taken with (station.yaml), not today's default board
        import glob
        for st in sorted(glob.glob(os.path.join(a.out, "sessions", a.session, "*", "station.yaml"))):
            with open(st) as f:
                bf = (yaml.safe_load(f) or {}).get("board_file")
            if bf and os.path.isfile(bf):
                if os.path.abspath(bf) != os.path.abspath(a.board):
                    print("session %s was taken with %s: solving with that board" % (a.session, bf))
                a.board = bf
                break
    if a.jetson:
        a.device = a.device or "udp:5600"
        env.INTRINSICS_FILE = "cam%d_pole.yaml"
    if not a.solve_only and a.board_is_world:
        capture_board_is_world(a)
    elif not a.solve_only:
        n = 0
        while True:
            dxy, dz, dyaw = PLACEMENTS[min(n, len(PLACEMENTS) - 1)]
            print("\n--- placement %d: board FLAT and LEVEL, camera must see all of it ---" % (n + 1))
            xy = [float(v) for v in ask("board centre x y [m] (x east, y north, from the floor centre)", dxy).split()]
            z = float(ask("height of the board surface above the floor [m]", dz))
            yaw = float(ask("heading of the board's top edge [deg, 0 = +y, 90 = -x]", dyaw))
            cap = argparse.Namespace(board=a.board, out=a.out, session=a.session, station="p%d" % (n + 1), board_xy=xy,
                                     board_z=z, board_yaw=yaw, cameras=[1], device1=a.device, device2=None,
                                     frames=a.frames, focus=a.focus,
                                     exposure=None if a.exposure < 0 else a.exposure, gain=None if a.gain < 0 else a.gain)
            env.capture(cap)
            n += 1
            if n >= 3 and ask("another placement? (y/n)", "y" if n < 4 else "n").lower() != "y":
                break
    sol = argparse.Namespace(board=a.board, out=a.out, session=a.session, cameras_file=a.cameras_file,
                             center_height=None if a.keep_board_origin or not a.board_is_world else a.center_height,
                             view_margin_px=a.view_margin_px,
                             intrinsics_dir=["~/.magis/cameras", cc.LENS_DIR, cc.OUT_DIR], square_mm=a.square_mm, marker_mm=a.marker_mm,
                             charuco_marker_mm=a.charuco_marker_mm,
                             marker_size=a.marker_size, height_tol_mm=a.height_tol_mm,
                             height_sigma_mm=a.height_sigma_mm, ignore_heights=a.ignore_heights)
    env.solve(sol)


MAX_HEIGHT = 2.5          # m, a typed height above this is a typo or centimetres (the camera hangs at ~3 m)


def parse_kind(text):
    """An answer at the placement prompt -> (kind, height text or None); kind floor | raised | done, None = not understood.
    "f", "floor", "r", "raised 0.75", "0.75" (= raised at that height), "table 0.75" (the old word for it), "d", "done"."""
    words = text.strip().lower().split()
    if not words or len(words) > 2:
        return None
    if words[0][0].isdigit() or words[0][0] in "+-.,":
        return ("raised", words[0]) if len(words) == 1 else None
    for full, kind in (("floor", "floor"), ("raised", "raised"), ("table", "raised"), ("done", "done")):
        if full.startswith(words[0]):
            if len(words) == 2 and kind != "raised":
                return None
            return kind, words[1] if len(words) == 2 else None
    return None


def parse_height(text, thick):
    """metres above the floor (decimal point or comma) -> (value, None) or (None, why not)"""
    try:
        v = float(text.strip().replace(",", "."))
    except ValueError:
        return None, "'%s' is not a number" % text
    if not thick + 0.05 <= v <= MAX_HEIGHT:
        return None, ("%.3f is not a raised height: it must be between %.2f and %.1f METRES above the floor (on the floor: "
                      "answer floor)" % (v, thick + 0.05, MAX_HEIGHT))
    return v, None


def ask_height(thick, first, required):
    """the height of a raised placement: `first` = typed with the answer already (or None). -> metres, or None (unknown)"""
    text = first
    while True:
        if text is None:
            text = input("height of the printed surface at the board centre [m] (%s): " % (
                "needed with this board" if required else "Enter = unknown")).strip()
        if not text:
            if not required:
                return None
            text = None
            continue
        v, why = parse_height(text, thick)
        if v is not None:
            return v
        print("  " + why)
        text = None


def capture_board_is_world(a):
    """placement 1 = the frame, then free floor / raised placements; the station files say which is which"""
    def grab(name, z, reference, raised=False, typed_z=None):
        cap = argparse.Namespace(board=a.board, out=a.out, session=a.session, station=name, board_xy=[0.0, 0.0], board_z=z,
                                 board_yaw=0.0, cameras=[1], device1=a.device, device2=None, frames=a.frames, focus=a.focus,
                                 exposure=None if a.exposure < 0 else a.exposure, gain=None if a.gain < 0 else a.gain)
        rc = env.capture(cap)
        folder = os.path.join(a.out, "sessions", a.session, name)
        if rc:
            shutil.rmtree(folder, ignore_errors=True)      # not kept: a later `done` must not solve with it
            print("  -> the camera hardly saw the board (nothing saved): move it fully into the picture and capture this "
                  "placement again")
            return rc
        path = os.path.join(folder, "station.yaml")
        with open(path) as f:
            info = yaml.safe_load(f)
        info.update(reference=bool(reference), free=not reference and not raised, raised=bool(raised))
        if raised:
            info["typed_z"] = typed_z
            info["note"] = "raised placement: height and tilt solved from its own corners; typed_z (if any) is checked against it"
        elif not reference:
            info["note"] = "free placement: board_xy / board_yaw_deg are solved, not measured"
        with open(path, "w") as f:
            yaml.safe_dump(info, f, sort_keys=False)
        return rc

    print("BOARD IS THE WORLD. Keep the board FLAT and STILL while each placement captures (%d frames)." % a.frames)
    thick = float(ask("board thickness: its printed surface above the floor [m] (0 = the board surface is z = 0)", 0.0))
    print("\n--- placement 1 (defines the frame): flat on the floor, roughly at the room centre, top edge of the print toward "
          "+y ---")
    input("press Enter when it lies still ")
    while grab("p1", thick, True):
        input("press Enter to capture placement 1 again ")
    n, n_floor, n_raised = 1, 1, 0
    drone_board = bool(cc.load_board(a.board)[1].get("drone_markers"))
    if drone_board:
        print("\nThis board carries drone markers. Plan: 4-5 FLOOR placements near the corners of the picture (camera pose), then "
              "5-8 RAISED ones at 0.3 .. 1.5 m (boxes, chairs, a stand; any tilt) spread over the picture: they calibrate the "
              "drone marker (corner_grow_px, size scale, x/y/z error). Type their height if you measured it (it is checked and "
              "then helps the camera pose), else Enter.")
    while True:
        if drone_board:
            hint = "floor" if n_floor < 5 else ("raised" if n_raised < 6 else "done")
        else:
            hint = "floor" if n < 5 else "done"
        print("\n--- placement %d: %s ---" % (n + 1, "on the FLOOR anywhere, any heading, fully in the picture (best: near a "
                                                  "corner of the picture)" if hint == "floor" else
                                                  "RAISED: on a box / chair / stand at a new height (0.3 .. 1.5 m), any tilt, the "
                                                  "whole board in the picture" if hint == "raised" else "anything else?"))
        text = ask("floor / raised [height] / done", hint)
        answer = parse_kind(text)
        if answer is None:
            print("  '%s' is none of them: floor = flat ON the floor, raised = anything higher (box, table, stand, held; "
                  "`raised 0.75` or `0.75` with its height), done = solve" % text)
            continue
        kind, htext = answer
        if kind == "done":
            if n_floor < 4:
                print("  note: %d floor placement(s). 3 or more extra ones near the picture corners make the tilt reliable." % n_floor)
            if drone_board and n_raised < 3:
                print("  note: %d raised placement(s). 3 or more at different heights (0.5 / 1.0 / 1.5 m) separate the marker "
                      "size from the corner bias." % n_raised)
            break
        raised = kind == "raised"
        typed_z = ask_height(thick, htext, required=not drone_board) if raised else None
        name = "p%d" % (n + 1)
        print("  -> %s saved as %s" % (name, "FLOOR (flat at z %.3f m)" % thick if not raised else
                                       "RAISED, no height (solved from the picture)" if typed_z is None else
                                       "RAISED, height %.3f m (will be checked against the picture)" % typed_z))
        if grab(name, thick, False, raised=raised, typed_z=typed_z) == 0:
            n += 1
            n_raised += raised
            n_floor += not raised


if __name__ == "__main__":
    main()

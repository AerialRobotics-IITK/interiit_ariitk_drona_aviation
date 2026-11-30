#!/usr/bin/env python3
"""Pose of THE roof camera (one camera, 3 x 3 x 3 m room) from a ChArUco board lying on the floor: capture + solve in one run.

    python3 -I locate_roof_camera.py                      # asks for each board placement, captures /dev/cam1, solves at the end
    python3 -I locate_roof_camera.py --session roof1 --solve-only      # re-solve stored frames (e.g. after --square-mm)

World = ENU, origin at the CENTRE of the floor, x east (room breadth), y north (the image's up side), z up. The board's top edge
points to +y when its heading is 0. The result, output/cameras_calibrated.yaml, holds the camera's exact position (x, y, height)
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
  1. the board flat on the floor, roughly at the room centre, its top edge (of the print) toward where you want +y. Its grid
     centre BECOMES the origin, its top edge +y, the floor under it z = 0 (its surface is at z = the board thickness).
  2.. more floor placements ANYWHERE, any heading, nothing typed: put them near the 4 corners of the picture (fully visible).
     They are solved together with the camera and pin its tilt.
  +   (recommended) one on a table: type only the table's surface height. It checks the height / scale where the drones fly.
MOCAP ALIGNMENT (the board carries the mocap body `charuco`): record the mocap during the whole session (make mocap + make bag), give
every placement a DIFFERENT heading (0, 90, 180, 270 deg, ...) and spread them over the room; then
    python3 -I mocap_board_align.py --bag <bag> --body-height <m>   ->  output/cameras_mocap.yaml (see that script).
Re-solve stored frames the same way: --session <name> --solve-only (the placements remember they are free).
"""
import argparse
import os
import sys

import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_common as cc  # noqa: E402
import calibrate_environment as env  # noqa: E402

BOARD = os.path.join(cc.REPO, "calibration", "boards", "charuco_7x5_70mm_A2.yaml")
MARKERS_FILE = os.path.join(cc.REPO, "src", "magis_bringup", "config", "markers.yaml")   # THE place for marker sizes


def marker_defaults():
    """Defaults from src/magis_bringup/config/markers.yaml: board file, ChArUco square, test marker, drone marker (a missing file or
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
    return {"board": board or BOARD, "square_mm": cal.get("charuco_square_mm"), "marker_mm": cal.get("test_marker_mm"),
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
                    help="MEASURED square size of the printed board (default: calibration.charuco_square_mm of markers.yaml)")
    ap.add_argument("--marker-mm", type=float, default=md["marker_mm"],
                    help="measured size of the test marker (default: calibration.test_marker_mm of markers.yaml)")
    ap.add_argument("--marker-size", type=float, default=md["marker_size"],
                    help="drone marker size [m] (default: drone_marker_cm of markers.yaml)")
    ap.add_argument("--solve-only", action="store_true")
    ap.add_argument("--board-is-world", action="store_true",
                    help="no positions to measure: placement 1 defines the frame, the others are solved (see above)")
    ap.add_argument("--out", default=cc.OUT_DIR)
    a = ap.parse_args()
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
                             intrinsics_dir=["~/.magis/cameras", cc.OUT_DIR], square_mm=a.square_mm, marker_mm=a.marker_mm,
                             marker_size=a.marker_size)
    env.solve(sol)


def capture_board_is_world(a):
    """placement 1 = the frame, then free floor / table placements; the station files say which is which"""
    def grab(name, z, reference):
        cap = argparse.Namespace(board=a.board, out=a.out, session=a.session, station=name, board_xy=[0.0, 0.0], board_z=z,
                                 board_yaw=0.0, cameras=[1], device1=a.device, device2=None, frames=a.frames, focus=a.focus,
                                 exposure=None if a.exposure < 0 else a.exposure, gain=None if a.gain < 0 else a.gain)
        rc = env.capture(cap)
        path = os.path.join(a.out, "sessions", a.session, name, "station.yaml")
        with open(path) as f:
            info = yaml.safe_load(f)
        info.update(reference=bool(reference), free=not reference)
        if not reference:
            info["note"] = "free placement: board_xy / board_yaw_deg are solved, not measured"
        with open(path, "w") as f:
            yaml.safe_dump(info, f, sort_keys=False)
        if rc:
            print("  -> the camera hardly saw the board: move it fully into the picture and capture this placement again")
        return rc

    print("BOARD IS THE WORLD. Keep the board FLAT and STILL while each placement captures (%d frames)." % a.frames)
    thick = float(ask("board thickness: its printed surface above the floor [m] (0 = the board surface is z = 0)", 0.0))
    print("\n--- placement 1 (defines the frame): flat on the floor, roughly at the room centre, top edge of the print toward "
          "+y ---")
    input("press Enter when it lies still ")
    while grab("p1", thick, True):
        input("press Enter to capture placement 1 again ")
    n = 1
    while True:
        print("\n--- placement %d: anywhere, any heading, fully in the picture (best: near a corner of the picture). Nothing "
              "to measure on the floor. For the mocap alignment: a heading DIFFERENT from the others (+90 deg each time). ---" % (n + 1))
        hint = "floor" if n < 5 else "done"
        kind = ask("floor / table / done", hint).strip().lower()
        if kind.startswith("d"):
            if n < 4:
                print("  note: %d placement(s). 3 or more extra ones near the picture corners make the tilt reliable." % n)
            break
        z = thick
        if kind.startswith("t"):
            z = float(ask("height of the board's printed surface above the floor [m] (table + board thickness)", 1.0))
        name = "p%d" % (n + 1)
        if grab(name, z, False) == 0:
            n += 1


if __name__ == "__main__":
    main()

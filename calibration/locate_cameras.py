#!/usr/bin/env python3
"""Find where BOTH cameras are in the room from a ChArUco board, in one guided run (capture + solve).

    python3 -I locate_cameras.py                 # asks for each board position, captures both cameras, solves at the end
    python3 -I locate_cameras.py --session room1 --board boards/charuco_4x3_50mm_A4.yaml

For every station it asks where the board centre is (x y in metres from the floor centre), the height of the sheet's surface
and its heading, grabs frames from /dev/cam1 and /dev/cam2, and asks whether to add another station (use 3 at different
heights). Then it solves and writes output/cameras_calibrated.yaml (camera positions + orientations + corner bias).
Needs the intrinsics first (calibrate_both.py). Same engine as calibrate_environment.py capture / solve.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_common as cc  # noqa: E402
import calibrate_environment as env  # noqa: E402


def ask(prompt, default):
    v = input("%s [%s]: " % (prompt, default)).strip()
    return v if v else str(default)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--session", default="room_" + cc.stamp())
    ap.add_argument("--board", default=env.DEFAULT_BOARD)
    ap.add_argument("--device1")
    ap.add_argument("--device2")
    ap.add_argument("--frames", type=int, default=15)
    ap.add_argument("--focus", type=int, default=0)
    ap.add_argument("--cameras-file", default=env.DEFAULT_CAMERAS)
    ap.add_argument("--out", default=cc.OUT_DIR)
    a = ap.parse_args()
    defaults = [("0 0", 1.7, 0), ("0.2 0.05", 1.85, 30), ("-0.2 -0.05", 2.0, -35)]
    n = 0
    while True:
        dxy, dz, dyaw = defaults[min(n, len(defaults) - 1)]
        print("\n--- station %d: put the sheet FLAT and LEVEL, both cameras must see it ---" % (n + 1))
        xy = [float(v) for v in ask("board centre x y [m]", dxy).split()]
        z = float(ask("height of the sheet surface above the floor [m]", dz))
        yaw = float(ask("heading of the sheet's top edge [deg, 0 = +y]", dyaw))
        cap = argparse.Namespace(board=a.board, out=a.out, session=a.session, station="st%d" % (n + 1), board_xy=xy,
                                 board_z=z, board_yaw=yaw, cameras=[1, 2], device1=a.device1, device2=a.device2,
                                 frames=a.frames, focus=a.focus, exposure=None, gain=None)
        env.capture(cap)
        n += 1
        if n >= 3 and ask("another station? (y/n)", "n").lower() != "y":
            break
        if n < 3:
            print("(%d more station(s) recommended, at a different height)" % (3 - n))
    sol = argparse.Namespace(board=a.board, out=a.out, session=a.session, cameras_file=a.cameras_file,
                             intrinsics_dir=["~/.magis/cameras", cc.OUT_DIR], square_mm=None, marker_mm=None, marker_size=0.05)
    env.solve(sol)


if __name__ == "__main__":
    main()

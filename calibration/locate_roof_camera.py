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
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_common as cc  # noqa: E402
import calibrate_environment as env  # noqa: E402

BOARD = os.path.join(cc.REPO, "calibration", "boards", "charuco_7x5_70mm_A2.yaml")
PLACEMENTS = [("0 0", 0.0, 0.0), ("0.6 0.4", 0.0, 30.0), ("-0.6 -0.4", 0.0, -35.0), ("0 0", 1.0, 15.0)]


def ask(prompt, default):
    v = input("%s [%s]: " % (prompt, default)).strip()
    return v if v else str(default)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--session", default="roof_" + cc.stamp())
    ap.add_argument("--board", default=BOARD)
    ap.add_argument("--device", help="e.g. /dev/video0 (default /dev/cam1 or the first Logitech)")
    ap.add_argument("--frames", type=int, default=15)
    ap.add_argument("--focus", type=int, default=0, help="the locked focus used for the intrinsics")
    ap.add_argument("--exposure", type=int, default=50,
                    help="manual exposure, 100 us units (default 50 = 5 ms, as camera_driver.yaml); -1 = leave the camera as it is")
    ap.add_argument("--gain", type=int, default=100, help="gain (default 100, as camera_driver.yaml); -1 = leave it")
    ap.add_argument("--cameras-file", default=env.DEFAULT_CAMERAS, help="nominal pose (start value, comparison)")
    ap.add_argument("--square-mm", type=float, help="MEASURED square size of the printed board")
    ap.add_argument("--marker-mm", type=float, help="measured size of the test marker")
    ap.add_argument("--marker-size", type=float, default=0.06, help="drone marker size [m]")
    ap.add_argument("--solve-only", action="store_true")
    ap.add_argument("--out", default=cc.OUT_DIR)
    a = ap.parse_args()
    if not a.solve_only:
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


if __name__ == "__main__":
    main()

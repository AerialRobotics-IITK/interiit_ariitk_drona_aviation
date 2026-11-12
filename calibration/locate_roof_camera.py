#!/usr/bin/env python3
"""Pose of THE roof camera (one camera, 3 x 3 x 3 m room) from a ChArUco board lying on the floor: capture + solve in one run.

    python3 -I locate_roof_camera.py                      # asks for each board placement, captures /dev/cam1, solves at the end
    python3 -I locate_roof_camera.py --session roof1 --solve-only      # re-solve stored frames (e.g. after --square-mm)

World = ENU, origin at the CENTRE of the floor, x east (room breadth), y north (the image's up side), z up. The board's top edge
points to +y when its heading is 0. The result, output/cameras_calibrated.yaml, holds the camera's exact position (x, y, height)
and full rotation (tilt + heading) in that frame; `make aruco ARGS="cameras_file:=<that file>"` then reports /droneK/odom_in in
metric ENU. Needs the intrinsics first (calibrate_intrinsics.py --camera 1 --install, chessboard, locked focus).

Default board: the A1 ChArUco 8 x 6 x 85 mm (680 x 510 mm; ~25 px squares from 3 m). ONE placement is enough for the room height:
  1. A1 board glued flat on the floor, centre of the room, top edge toward +y (heading 0)   <- origin and +y; tape its centre
  2. (optional, tightens tilt / x, y) the same board on a table / box at ~1 m (measure the surface height), or shifted on the floor.
Measure each board centre with a tape (+-2 mm) and keep the sheet FLAT and still while it captures (15 frames).
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_common as cc  # noqa: E402
import calibrate_environment as env  # noqa: E402

BOARD = os.path.join(cc.REPO, "calibration", "boards", "charuco_8x6_85mm_A1.yaml")
PLACEMENTS = [("0 0", 0.0, 0.0), ("0 0", 1.0, 15.0), ("0.6 0.4", 0.0, 30.0)]


def ask(prompt, default):
    v = input("%s [%s]: " % (prompt, default)).strip()
    return v if v else str(default)


def which_camera(a):
    """Pick and announce the camera: --device, else /dev/cam1, else the first Logitech. """
    cams = {d[0]: d for d in cc.c920_devices()}
    print("cameras found:")
    for node, serial, usb, name in cams.values():
        print("  %s  usb %s  %s%s" % (node, usb, name, "" if usb.startswith("046d:") else "   <- NOT a Logitech (laptop webcam?)"))
    if not a.device and not os.path.exists("/dev/cam1") and not any(d[2].startswith("046d:") for d in cams.values()):
        raise SystemExit("no external Logitech camera found: plug it in or pass --device /dev/videoN")
    dev = cc.resolve_device(1, a.device)
    real = os.path.realpath(dev)
    info = cams.get(real) or cams.get(dev)
    usb = info[2] if info else ""
    external = usb.startswith("046d:")
    print("USING %s -> %s  usb %s  %s" % (dev, real, usb or "?", info[3] if info else ""))
    if info and not external:
        print("  WARNING: this is not a Logitech camera. The roof camera is the external USB one (check_cameras.py)")
    return dev


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--session", default="roof_" + cc.stamp())
    ap.add_argument("--board", default=BOARD)
    ap.add_argument("--device", help="e.g. /dev/video0 (default /dev/cam1 or the first Logitech; laptop webcams are never picked)")
    ap.add_argument("--width", type=int, default=1920, help="capture mode (default 1920x1080)")
    ap.add_argument("--height", type=int, default=1080)
    ap.add_argument("--no-preview", action="store_true", help="no live window")
    ap.add_argument("--frames", type=int, default=15)
    ap.add_argument("--focus", type=int, default=0, help="the locked focus used for the intrinsics")
    ap.add_argument("--cameras-file", default=env.DEFAULT_CAMERAS, help="nominal pose (start value, comparison)")
    ap.add_argument("--square-mm", type=float, help="MEASURED square size of the printed board")
    ap.add_argument("--marker-mm", type=float, help="measured size of the test marker")
    ap.add_argument("--marker-size", type=float, default=0.05, help="drone marker size [m]")
    ap.add_argument("--solve-only", action="store_true")
    ap.add_argument("--out", default=cc.OUT_DIR)
    a = ap.parse_args()
    if not a.solve_only:
        dev = which_camera(a)
        n = 0
        while True:
            dxy, dz, dyaw = PLACEMENTS[min(n, len(PLACEMENTS) - 1)]
            print("\n--- placement %d: board FLAT and LEVEL, camera must see all of it ---" % (n + 1))
            xy = [float(v) for v in ask("board centre x y [m] (x east, y north, from the floor centre)", dxy).split()]
            z = float(ask("height of the board surface above the floor [m]", dz))
            yaw = float(ask("heading of the board's top edge [deg, 0 = +y, 90 = -x]", dyaw))
            cap = argparse.Namespace(board=a.board, out=a.out, session=a.session, station="p%d" % (n + 1), board_xy=xy,
                                     board_z=z, board_yaw=yaw, cameras=[1], device1=dev, preview=not a.no_preview, device2=None,
                                     frames=a.frames, width=a.width, height=a.height, focus=a.focus, exposure=None, gain=None)
            if env.capture(cap):
                print("  The board was not found. Check the saved frames (%s/%s/p%d/cam1) show the WHOLE board, flat, in focus and lit, "
                      "then retry." % (os.path.join(a.out, "sessions"), a.session, n + 1))
                if ask("retry this placement? (y/n)", "y").lower() == "y":
                    continue
                if n == 0:
                    raise SystemExit("no placement captured")
            n += 1
            if ask("another placement for a more robust tilt/position (board on a table)? (y/n)", "n" if n == 1 else "y" if n < 3 else "n").lower() != "y":
                break
    sol = argparse.Namespace(board=a.board, out=a.out, session=a.session, cameras_file=a.cameras_file,
                             intrinsics_dir=["~/.magis/cameras", cc.OUT_DIR], square_mm=a.square_mm, marker_mm=a.marker_mm,
                             marker_size=a.marker_size)
    env.solve(sol)


if __name__ == "__main__":
    main()

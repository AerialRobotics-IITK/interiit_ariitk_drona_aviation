#!/usr/bin/env python3
"""Intrinsic calibration of BOTH cameras with the chessboard, one after the other (same as running
calibrate_intrinsics.py --camera 1, then --camera 2).

    python3 -I calibrate_both.py                      # cam1 (/dev/cam1), then cam2 (/dev/cam2), installed to ~/.magis/cameras
    python3 -I calibrate_both.py --device1 /dev/video0 --device2 /dev/video2 --no-install

Between the two cameras it waits for Enter, so you can move the board. Options not listed here (--views, --focus, --model ...)
are those of calibrate_intrinsics.py.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_common as cc  # noqa: E402
import calibrate_intrinsics as ci  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--device1")
    ap.add_argument("--device2")
    ap.add_argument("--board", default=ci.DEFAULT_BOARD)
    ap.add_argument("--views", type=int, default=30)
    ap.add_argument("--focus", type=int, default=0)
    ap.add_argument("--model", choices=sorted(ci.MODELS), default="standard")
    ap.add_argument("--no-gui", action="store_true")
    ap.add_argument("--no-install", action="store_true")
    ap.add_argument("--out", default=cc.OUT_DIR)
    a = ap.parse_args()
    verdicts = {}
    for k, dev in ((1, a.device1), (2, a.device2)):
        if k == 2:
            input("\nCamera 1 done. Press Enter to calibrate camera 2 ... ")
        args = argparse.Namespace(camera=k, device=dev, images=None, board=a.board, square_mm=None, marker_mm=None,
                                  views=a.views, min_views=12, min_corners=12, seconds=600.0, width=1920, height=1080,
                                  focus=a.focus, exposure=None, gain=None, model=a.model, free_aspect=False,
                                  no_gui=a.no_gui, out=a.out, install=not a.no_install)
        res, kept, verdict = ci.run(args)
        verdicts[k] = (res["rms"], any(level == "bad" for level, _ in verdict))
    print("\n=== summary ===")
    for k, (rms, bad) in verdicts.items():
        print("cam%d: reprojection RMS %.3f px  %s" % (k, rms, "BAD: redo" if bad or rms > 0.6 else "ok"))


if __name__ == "__main__":
    main()

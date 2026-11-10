#!/usr/bin/env python3
"""Generate the chessboard used for the INTRINSIC calibration of each camera (calibrate_intrinsics.py).

    python3 generate_chessboard.py                       # 10 x 7 squares of 25 mm on A4 (9 x 6 inner corners)
    python3 generate_chessboard.py --paper A3 --square-mm 40 --cols 10 --rows 7

Writes boards/chessboard_<cols>x<rows>_<square>mm_<paper>.png / .pdf and a .yaml with the exact parameters that
calibrate_intrinsics.py reads. Print the PDF at 100 % ("actual size", no "fit to page"), glue it on something FLAT and
stiff (glass, aluminium composite, a MDF board), then measure the squares with calipers: if they are not exactly what you
asked for, give the measured value to the calibration (--square-mm). For the intrinsics the square size only scales the
translation, but a warped sheet ruins the result.

An odd x even inner-corner grid (the default 9 x 6) has a unique orientation, so the detector can never mix up the
board's top-left corner.
"""
import argparse
import os
import sys

import cv2
import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_common as cc  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cols", type=int, default=10, help="squares along the long side (inner corners = cols-1)")
    ap.add_argument("--rows", type=int, default=7, help="squares along the short side (inner corners = rows-1)")
    ap.add_argument("--square-mm", type=float, default=25.0)
    ap.add_argument("--paper", default="A4", help="A0..A4, LETTER or WIDTHxHEIGHT in mm (landscape)")
    ap.add_argument("--dpi", type=int, default=300)
    ap.add_argument("--out", default=cc.BOARD_DIR)
    a = ap.parse_args()

    if (a.cols - 1) == (a.rows - 1) or ((a.cols - 1) % 2) == ((a.rows - 1) % 2):
        print("note: %dx%d inner corners has no unique orientation (use one odd and one even number of inner corners)"
              % (a.cols - 1, a.rows - 1))
    pw, ph = cc.paper_mm(a.paper)
    bw, bh = a.cols * a.square_mm, a.rows * a.square_mm
    caption_h = 20.0
    if bw + 2 * 10 > pw or 8.0 + bh + caption_h > ph:
        raise SystemExit("the board (%.0f x %.0f mm) plus margins and caption does not fit on %s (%.0f x %.0f mm): "
                         "fewer squares, a smaller square or bigger paper" % (bw, bh, a.paper, pw, ph))
    spec = cc.ChessSpec(a.cols, a.rows, a.square_mm / 1e3)

    sq_px = a.square_mm / 25.4 * a.dpi                    # may be fractional: render each square on the exact grid
    page = np.full((cc.mm_to_px(ph, a.dpi), cc.mm_to_px(pw, a.dpi)), 255, np.uint8)
    x0 = (pw - bw) / 2.0
    y0 = 8.0
    for j in range(a.rows):
        for i in range(a.cols):
            if (i + j) % 2 == 0:
                xa, xb = cc.mm_to_px(x0 + i * a.square_mm, a.dpi), cc.mm_to_px(x0 + (i + 1) * a.square_mm, a.dpi)
                ya, yb = cc.mm_to_px(y0 + j * a.square_mm, a.dpi), cc.mm_to_px(y0 + (j + 1) * a.square_mm, a.dpi)
                page[ya:yb, xa:xb] = 0
    cc.label_page(page, a.dpi, [
        "Chessboard %dx%d squares, %.1f mm  (%dx%d inner corners), %s, print at 100%%" % (
            a.cols, a.rows, a.square_mm, a.cols - 1, a.rows - 1, a.paper.upper()),
        "Orientation: this edge up. Glue it flat on a rigid board.",
    ], x0, y0 + bh + 6.0)

    os.makedirs(a.out, exist_ok=True)
    stem = "chessboard_%dx%d_%gmm_%s" % (a.cols, a.rows, a.square_mm, a.paper.upper())
    cv2.imwrite(os.path.join(a.out, stem + ".png"), page)
    cc.write_pdf(os.path.join(a.out, stem + ".pdf"), page, pw, ph)
    with open(os.path.join(a.out, stem + ".yaml"), "w") as f:
        yaml.safe_dump({"board": {"kind": "chessboard", "cols": a.cols, "rows": a.rows, "square_mm": a.square_mm},
                        "paper": {"name": a.paper.upper(), "width_mm": pw, "height_mm": ph, "dpi": a.dpi},
                        "origin_on_sheet_mm": {"x": x0, "y": y0},
                        "note": "print at 100 %; measure the squares and pass --square-mm if they differ"},
                       f, sort_keys=False)
    print("wrote %s.{png,pdf,yaml} in %s" % (stem, a.out))
    print("  %s, grid %.0f x %.0f mm on %.0f x %.0f mm paper, %.1f px per square at %d dpi"
          % (spec.describe(), bw, bh, pw, ph, sq_px, a.dpi))


if __name__ == "__main__":
    main()

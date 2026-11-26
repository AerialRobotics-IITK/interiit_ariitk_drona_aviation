#!/usr/bin/env python3
"""Printable drone markers (custom 3x3 dictionary CUSTOM_3X3, ids 1..10) on A4, one PDF per marker size, id written under each.

    python3 -I generate_drone_markers.py                    # 4, 5 and 6 cm -> boards/drone_markers_3x3_<N>cm_A4.pdf (+ .png per page)
    python3 -I generate_drone_markers.py --sizes 6 --ids 1 2 3 4

The size is the side of the BLACK BORDER (what `MARKER_CM` / `marker_size` means: 5 x 5 cells, 3 x 3 data cells). Every marker sits in a
one-cell white quiet zone; cut along the thin grey line (the white margin must stay, the detector needs it). Print at 100 % ("actual
size", no "fit to page"), check the 100 mm bar with a ruler, glue FLAT on the drone (no wrinkles), matt paper. Drone N carries id N.
"""
import argparse
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "src", "aruco_detection"))
import calib_common as cc  # noqa: E402
from aruco_detection.detection import draw_marker  # noqa: E402

A4 = (210.0, 297.0)


def marker_px(marker_id, side_px):
    """CUSTOM_3X3 marker, black border included, drawn on an exact cell grid then scaled with nearest neighbour."""
    big = draw_marker("CUSTOM_3X3", marker_id, 5 * 40)
    return cv2.resize(big, (side_px, side_px), interpolation=cv2.INTER_NEAREST)


def pages(size_mm, ids, dpi):
    pw, ph = A4
    quiet = size_mm / 5.0                           # one cell
    tile = size_mm + 2 * quiet
    gap, margin, label_h, foot_h = 5.0, 8.0, 9.0, 30.0
    cols = int((pw - 2 * margin + gap) // (tile + gap))
    rows = int((ph - 2 * margin - foot_h + gap) // (tile + label_h + gap))
    per_page = cols * rows
    x0 = (pw - (cols * tile + (cols - 1) * gap)) / 2.0
    out = []
    for p0 in range(0, len(ids), per_page):
        page = np.full((cc.mm_to_px(ph, dpi), cc.mm_to_px(pw, dpi)), 255, np.uint8)
        for k, mid in enumerate(ids[p0:p0 + per_page]):
            r, c = divmod(k, cols)
            tx = x0 + c * (tile + gap)
            ty = margin + r * (tile + label_h + gap)
            side = cc.mm_to_px(size_mm, dpi)
            px, py = cc.mm_to_px(tx + quiet, dpi), cc.mm_to_px(ty + quiet, dpi)
            page[py:py + side, px:px + side] = marker_px(mid, side)
            cv2.rectangle(page, (cc.mm_to_px(tx, dpi), cc.mm_to_px(ty, dpi)),
                          (cc.mm_to_px(tx + tile, dpi), cc.mm_to_px(ty + tile, dpi)), 170, 1)       # cut line
            cv2.putText(page, "ID %d" % mid, (cc.mm_to_px(tx, dpi), cc.mm_to_px(ty + tile + 6.5, dpi)),
                        cv2.FONT_HERSHEY_SIMPLEX, cc.mm_to_px(6.0, dpi) / 22.0, 0, max(2, dpi // 100), cv2.LINE_AA)
            cv2.putText(page, "%g cm" % (size_mm / 10.0),
                        (cc.mm_to_px(tx + tile - 17.0, dpi), cc.mm_to_px(ty + tile + 6.0, dpi)),
                        cv2.FONT_HERSHEY_SIMPLEX, cc.mm_to_px(3.2, dpi) / 22.0, 0, max(1, dpi // 200), cv2.LINE_AA)
        cc.label_page(page, dpi, ["Drone markers 3x3, black border %g mm (MARKER_CM=%g), page %d/%d" % (
            size_mm, size_mm / 10.0, len(out) + 1, -(-len(ids) // per_page)),
            "Print at 100 %%. Cut on the grey line, keep the white margin."],
            margin, ph - foot_h + 6.0, text_mm=2.8)
        out.append(page)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sizes", type=float, nargs="+", default=[4, 5, 6], help="black-border side in cm")
    ap.add_argument("--ids", type=int, nargs="+", default=list(range(1, 11)))
    ap.add_argument("--dpi", type=int, default=300)
    ap.add_argument("--out", default=os.path.join(HERE, "boards"))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    for s in a.sizes:
        stem = os.path.join(a.out, "drone_markers_3x3_%gcm_A4" % s)
        pgs = pages(s * 10.0, a.ids, a.dpi)
        cc.write_pdf_pages(stem + ".pdf", pgs, *A4)
        for i, p in enumerate(pgs):
            cv2.imwrite("%s_p%d.png" % (stem, i + 1), p)
        print("%s.pdf: %d page(s), ids %s" % (stem, len(pgs), a.ids))


if __name__ == "__main__":
    main()

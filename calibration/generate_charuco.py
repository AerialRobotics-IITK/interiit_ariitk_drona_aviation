#!/usr/bin/env python3
"""Generate the ChArUco board used to calibrate the ENVIRONMENT (calibrate_environment.py): where each camera is in
the room, how high, how it is tilted, how far apart, and how large a drone marker looks from it.

    python3 generate_charuco.py                 # A4 landscape, 4 x 3 squares of 50 mm (default: any office printer)
    python3 generate_charuco.py --preset a1     # A1, 8 x 6 squares of 85 mm  (plotter: usable on the floor, 4 m below the cameras)
    python3 generate_charuco.py --preset a2     # A2, 7 x 5 squares of 70 mm
    python3 generate_charuco.py --preset a3     # A3, 7 x 5 squares of 45 mm  (rooms up to ~2.5 m)
    python3 generate_charuco.py --cols 8 --rows 6 --square-mm 85 --marker-mm 59.5 --paper A1

A4 is the default so it can be printed anywhere. The bigger sizes (a1, a2, a3) also write `<name>_tiles_A4.pdf`: the sheet cut into
A4 pages that overlap, with registration crosses, dashed CUT lines and an assembly page, so a normal printer is enough. Its 50 mm squares are only 17 px wide from 4 m (and the 5 mm marker cells 1.7 px: the markers are not decoded beyond ~2.5 m): with A4 hold / stand the sheet on a box or table so it is 2 to 2.5 m from the cameras (z = 1.7 to 2.0 m; closer and it leaves the short side of the
image), at several heights; use A1 if you want the sheet on the floor.

Why the A1 size: the cameras are ~4 m above the floor with fx = 1360 px, so a 85 mm square is 29 px wide and its ArUco marker
(59.5 mm, 7 cells) 2.9 px per cell: every inner corner is located to a small fraction of a pixel (the board is found in
renderings down to 22 px per square). A4/A3 prints are too small
for a camera on the ceiling (they only work if the board is raised close to the camera).

The sheet also carries a TEST MARKER: a 50 mm DICT_4X4_50 marker (the format of the drone's marker, id 1 by default) at a
known place on the same plane. calibrate_environment.py compares how the detector measures it with where the ChArUco
corners say it is, which gives the corner bias (`corner_grow_px`) and the marker scale that make the depth (z) of the
camera odometry right.

ChArUco ids come from DICT_5X5_250, so they never collide with the drone markers (DICT_4X4_50 ids 1..10, 40..43).

Print at 100 % ("actual size") on a plotter / print shop, matte paper, glue FLAT on a rigid board (aluminium composite or
MDF), and MEASURE with calipers: the distance over the whole grid (cols x square) is what the solver uses. If it differs
from the design value, pass the measured square with `--square-mm` when solving, and the measured marker with `--marker-mm`.
"""
import argparse
import os
import sys

import cv2
import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_common as cc  # noqa: E402

PRESETS = {  # paper, cols, rows, square_mm
    "a4": ("A4", 4, 3, 50.0),
    "a1": ("A1", 8, 6, 85.0),
    "a2": ("A2", 7, 5, 70.0),
    "a3": ("A3", 7, 5, 45.0),
}
MARGIN = 8.0
QUIET = 6.0         # white quiet zone around the test marker [mm]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--preset", choices=sorted(PRESETS), default="a4")
    ap.add_argument("--cols", type=int)
    ap.add_argument("--rows", type=int)
    ap.add_argument("--square-mm", type=float)
    ap.add_argument("--marker-mm", type=float, help="ArUco marker side inside a square (default 0.7 x square; above ~0.75 the white margin is too thin to detect)")
    ap.add_argument("--dict", default="DICT_5X5_250", help="ChArUco marker dictionary")
    ap.add_argument("--paper")
    ap.add_argument("--dpi", type=int, default=200, help="200 dpi is plenty for a plotter; 300 for a laser printer")
    ap.add_argument("--test-marker-id", type=int, default=1, help="id of the DICT_4X4_50 test marker (-1 = none)")
    ap.add_argument("--test-marker-mm", type=float, default=50.0)
    ap.add_argument("--no-tile", action="store_true", help="for paper bigger than A4: do not also write the A4 tile PDF")
    ap.add_argument("--out", default=cc.BOARD_DIR)
    a = ap.parse_args()

    paper, cols, rows, sq = PRESETS[a.preset]
    paper = a.paper or paper
    cols, rows, sq = a.cols or cols, a.rows or rows, a.square_mm or sq
    mk = a.marker_mm or round(0.7 * sq, 1)
    if mk >= sq:
        raise SystemExit("marker must be smaller than the square")
    pw, ph = cc.paper_mm(paper)
    bw, bh = cols * sq, rows * sq
    x0, y0 = MARGIN, MARGIN
    tm = a.test_marker_mm if a.test_marker_id >= 0 else 0.0
    # test marker slot: below the grid if it fits, else to the right of it
    slot = None
    if tm:
        if ph - (y0 + bh) >= tm + 2 * QUIET + 3:
            slot = ("below", x0 + QUIET, y0 + bh + QUIET + 3)
        elif pw - (x0 + bw) >= tm + 2 * QUIET + 3:
            slot = ("right", x0 + bw + QUIET + 3, y0 + QUIET)
        else:
            raise SystemExit("no room for the test marker on %s: use --test-marker-id -1 or bigger paper" % paper)
    if x0 + bw + MARGIN > pw or y0 + bh + MARGIN > ph:
        raise SystemExit("the %.0f x %.0f mm grid does not fit on %s (%.0f x %.0f mm)" % (bw, bh, paper, pw, ph))

    spec = cc.CharucoSpec(cols, rows, sq / 1e3, mk / 1e3, a.dict)
    page = np.full((cc.mm_to_px(ph, a.dpi), cc.mm_to_px(pw, a.dpi)), 255, np.uint8)
    bx, by = cc.mm_to_px(x0, a.dpi), cc.mm_to_px(y0, a.dpi)
    bwp, bhp = cc.mm_to_px(bw, a.dpi), cc.mm_to_px(bh, a.dpi)
    img = spec.board.generateImage((bwp, bhp), marginSize=0, borderBits=1) if hasattr(spec.board, "generateImage") \
        else spec.board.draw((bwp, bhp), marginSize=0, borderBits=1)
    page[by:by + bhp, bx:bx + bwp] = img

    test = None
    eff_mm = 0.0
    block_x, block_y = x0, y0 + bh + 8.0
    lines = ["ChArUco %dx%d squares, square %.1f mm, marker %.1f mm, %s, %s" % (cols, rows, sq, mk, a.dict, paper.upper()),
             "PRINT AT 100% (actual size). Glue FLAT on a rigid board. This edge DOWN.",
             "After printing measure the whole grid (%d squares = %.0f mm) with a tape and note it." % (cols, bw)]
    if slot:
        where, mx, my = slot
        side = cc.mm_to_px(tm, a.dpi)
        side -= side % 6                       # whole pixels per bit cell: crisp edges
        eff_mm = side / a.dpi * 25.4
        m = cc.draw_aruco_marker("DICT_4X4_50", a.test_marker_id, side)
        px, py = cc.mm_to_px(mx, a.dpi), cc.mm_to_px(my, a.dpi)
        page[py:py + side, px:px + side] = m
        cx_b, cy_b = mx + eff_mm / 2.0 - x0, my + eff_mm / 2.0 - y0     # centre in the board frame (origin = grid corner)
        test = {"id": a.test_marker_id, "dictionary": "DICT_4X4_50", "size_mm": round(eff_mm, 2),
                "centre_mm": [round(cx_b, 2), round(cy_b, 2)],
                "note": "same plane as the grid, printed upright (top edge toward the top of the sheet)"}
        lines.append("Test marker: DICT_4X4_50 id %d, %.1f mm black border, %s of the grid (measure it, too)." % (
            a.test_marker_id, eff_mm, "below" if where == "below" else "right"))
        if where == "below":
            block_x = mx + eff_mm + QUIET + 6.0
    cc.label_page(page, a.dpi, lines, block_x, block_y, 100.0, text_mm=max(2.6, min(5.0, sq / 17.0)))

    os.makedirs(a.out, exist_ok=True)
    stem = "charuco_%dx%d_%gmm_%s" % (cols, rows, sq, paper.upper())
    cv2.imwrite(os.path.join(a.out, stem + ".png"), page)
    cc.write_pdf(os.path.join(a.out, stem + ".pdf"), page, pw, ph)
    if paper.upper() != "A4" and not a.no_tile:
        tiles, tr, tc, (tw, th) = cc.tile_pages(page, a.dpi, pw, ph, "A4", name="ChArUco %s" % paper.upper())
        cc.write_pdf_pages(os.path.join(a.out, stem + "_tiles_A4.pdf"), tiles, tw, th)
        print("  A4 tiles: %s_tiles_A4.pdf = %d pages (1 assembly page + %d x %d tiles), glue them to the full %.0f x %.0f mm sheet"
              % (stem, len(tiles), tc, tr, pw, ph))
    doc = {"board": {"kind": "charuco", "cols": cols, "rows": rows, "square_mm": sq, "marker_mm": mk,
                     "dictionary": a.dict},
           "paper": {"name": paper.upper(), "width_mm": pw, "height_mm": ph, "dpi": a.dpi},
           "origin_on_sheet_mm": {"x": x0, "y": y0},
           "frame": "board frame: origin = top-left corner of the square grid, x right, y down the print, z into the sheet",
           "note": "print at 100 %; measure the grid and pass --square-mm / --marker-mm if they differ"}
    if test:
        doc["test_marker"] = test
    with open(os.path.join(a.out, stem + ".yaml"), "w") as f:
        yaml.safe_dump(doc, f, sort_keys=False)

    # self-test: the board must be found in its own image
    det = spec.detect(page[by:by + bhp, bx:bx + bwp])
    n_expected = (cols - 1) * (rows - 1)
    print("wrote %s.{png,pdf,yaml} in %s" % (stem, a.out))
    print("  %s on %.0f x %.0f mm paper, grid %.0f x %.0f mm, %d inner corners" % (spec.describe(), pw, ph, bw, bh,
                                                                                   n_expected))
    print("  self-test: %s" % ("%d/%d corners found in its own image" % (len(det[1]), n_expected) if det else "FAILED"))
    if test:
        print("  test marker id %d, %.1f mm, centre (%.1f, %.1f) mm from the grid corner" % (
            test["id"], test["size_mm"], test["centre_mm"][0], test["centre_mm"][1]))
    px_sq = 1360.0 * sq / 1e3 / 4.0
    print("  seen from 4 m with fx = 1360: square %.0f px, marker cell %.1f px" % (px_sq, 1360.0 * mk / 1e3 / 7 / 4.0))


if __name__ == "__main__":
    main()

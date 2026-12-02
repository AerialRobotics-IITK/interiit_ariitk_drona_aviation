#!/usr/bin/env python3
"""Generate the ChArUco board used to calibrate the ENVIRONMENT (calibrate_environment.py): where each camera is in
the room, how high, how it is tilted, how far apart, and how large a drone marker looks from it.

    python3 generate_charuco.py                 # A4 landscape, 4 x 3 squares of 50 mm (default: any office printer)
    python3 generate_charuco.py --preset a1     # A1, 8 x 6 squares of 85 mm  (plotter: usable on the floor, 4 m below the cameras)
    python3 generate_charuco.py --preset a2     # A2, 7 x 5 squares of 70 mm
    python3 generate_charuco.py --preset a3     # A3, 7 x 5 squares of 45 mm  (rooms up to ~2.5 m)
    python3 generate_charuco.py --cols 8 --rows 6 --square-mm 85 --marker-mm 59.5 --paper A1
    python3 generate_charuco.py --preset a1drone   # A1, 7 x 5 squares of 85 mm + six 60 mm DRONE markers (ids 5..10) beside it

THE DRONE-MARKER BOARD (a1drone, the default board of make calibration_ext): the grid gives the camera pose as before, and the
six real drone markers (custom 3x3 dictionary, 60 mm, the ids no drone flies: 5..10) give the drone marker calibration. Lifted
to any height and tilt (nothing typed), the 35 grid corners pin where each drone marker really is, and calibrate_environment.py
compares that with what the drone detector reads: corner_grow_px, the marker size scale and the x/y/z error a drone would have.
Drawn at 254 dpi = exactly 10 px per mm, so every square, marker cell and position is exact on the print.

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
    "a1drone": ("A1", 7, 5, 85.0),
    "a2": ("A2", 7, 5, 70.0),
    "a3": ("A3", 7, 5, 45.0),
}
# presets that carry drone markers instead of the 4x4 test marker: ids, size [mm], dpi (254 = 10 px / mm: exact sizes)
DRONE_PRESETS = {"a1drone": ([5, 6, 7, 8, 9, 10], 60.0, 254)}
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
    ap.add_argument("--drone-ids", type=int, nargs="*", help="drone markers (CUSTOM_3X3) beside the grid, e.g. 5 6 7 8 9 10 "
                    "(ids no drone flies); default: none, a1drone: 5..10. Replaces the 4x4 test marker")
    ap.add_argument("--drone-marker-mm", type=float, help="drone marker black-border side (default 60)")
    ap.add_argument("--no-tile", action="store_true", help="for paper bigger than A4: do not also write the A4 tile PDF")
    ap.add_argument("--out", default=cc.BOARD_DIR)
    a = ap.parse_args()

    paper, cols, rows, sq = PRESETS[a.preset]
    dp = DRONE_PRESETS.get(a.preset)
    drone_ids = a.drone_ids if a.drone_ids is not None else (dp[0] if dp else [])
    drone_mm = a.drone_marker_mm or (dp[1] if dp else 60.0)
    if dp and "--dpi" not in sys.argv:
        a.dpi = dp[2]
    if drone_ids:
        a.test_marker_id = -1                  # the drone markers replace the small 4x4 test marker
    paper = a.paper or paper
    cols, rows, sq = a.cols or cols, a.rows or rows, a.square_mm or sq
    mk = a.marker_mm or round(0.7 * sq, 1)
    if mk >= sq:
        raise SystemExit("marker must be smaller than the square")
    pw, ph = cc.paper_mm(paper)
    bw, bh = cols * sq, rows * sq
    x0, y0 = MARGIN, MARGIN
    drone_slots = []
    if drone_ids:
        # grid in the middle, the drone markers in two columns left and right of it, each with a one-cell quiet zone
        x0, y0 = round((pw - bw) / 2.0, 1), round((ph - bh) / 2.0, 1)
        tile = drone_mm * 7.0 / 5.0                                  # marker + one cell of white on every side
        side_room = x0 - 4.0                                         # between the paper edge (4 mm) and the grid
        if side_room < tile:
            raise SystemExit("no room for %.0f mm drone markers beside a %.0f mm grid on %s" % (drone_mm, bw, paper))
        per_col = -(-len(drone_ids) // 2)
        gap = (bh - per_col * tile) / max(1, per_col - 1) if per_col > 1 else 0.0
        if gap < 0:
            raise SystemExit("%d drone markers of %.0f mm do not fit beside a %.0f mm high grid" % (len(drone_ids), drone_mm, bh))
        for i, mid in enumerate(drone_ids):
            col, k = divmod(i, per_col)
            cx = (x0 - side_room / 2.0) if col == 0 else (x0 + bw + side_room / 2.0)     # centre of the left / right column
            cy = y0 + tile / 2.0 + k * (tile + gap) if per_col > 1 else y0 + bh / 2.0
            drone_slots.append((mid, cx, cy))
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

    drones = []
    if drone_slots:
        sys.path.insert(0, os.path.join(cc.REPO, "localization", "aruco_detection"))
        from aruco_detection.detection import draw_marker
        side = cc.mm_to_px(drone_mm, a.dpi)
        side -= side % 5                                             # whole pixels per cell (5 x 5 cells with the border)
        eff = side / a.dpi * 25.4
        big = draw_marker("CUSTOM_3X3", drone_slots[0][0], 5 * 40)
        for mid, cx, cy in drone_slots:
            big = draw_marker("CUSTOM_3X3", mid, 5 * 40)
            m = cv2.resize(big, (side, side), interpolation=cv2.INTER_NEAREST)
            px, py = cc.mm_to_px(cx - eff / 2.0, a.dpi), cc.mm_to_px(cy - eff / 2.0, a.dpi)
            page[py:py + side, px:px + side] = m
            # the centre as drawn (whole pixels), in the board frame (origin = grid corner, x right, y down)
            ccx, ccy = (px + side / 2.0) / a.dpi * 25.4 - x0, (py + side / 2.0) / a.dpi * 25.4 - y0
            drones.append({"id": int(mid), "centre_mm": [round(ccx, 3), round(ccy, 3)]})
            cv2.putText(page, "ID %d" % mid, (px, py + side + cc.mm_to_px(9.0, a.dpi)), cv2.FONT_HERSHEY_SIMPLEX,
                        cc.mm_to_px(5.0, a.dpi) / 22.0, 110, max(2, a.dpi // 100), cv2.LINE_AA)
        drone_meta = {"dictionary": "CUSTOM_3X3", "size_mm": round(eff, 3), "markers": drones,
                      "note": "real drone markers on the board plane, printed upright: corner_grow_px / size scale / drone x y z "
                              "error from raised placements (calibrate_environment.py)"}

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
    if drones:
        lines.append("Drone markers (3x3, ids %s): %.1f mm black border, left and right of the grid. Keep their white margin." % (
            ",".join(str(d["id"]) for d in drones), drone_meta["size_mm"]))
    cc.label_page(page, a.dpi, lines, block_x, block_y, 100.0, text_mm=max(2.6, min(5.0, sq / 17.0)))

    os.makedirs(a.out, exist_ok=True)
    stem = "charuco_%dx%d_%gmm_%s%s" % (cols, rows, sq, "drone_" if drones else "", paper.upper())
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
    if drones:
        doc["drone_markers"] = drone_meta
    with open(os.path.join(a.out, stem + ".yaml"), "w") as f:
        yaml.safe_dump(doc, f, sort_keys=False)

    # self-test: the board must be found in its own image
    det = spec.detect(page[by:by + bhp, bx:bx + bwp])
    n_expected = (cols - 1) * (rows - 1)
    print("wrote %s.{png,pdf,yaml} in %s" % (stem, a.out))
    print("  %s on %.0f x %.0f mm paper, grid %.0f x %.0f mm, %d inner corners" % (spec.describe(), pw, ph, bw, bh,
                                                                                   n_expected))
    print("  self-test: %s" % ("%d/%d corners found in its own image" % (len(det[1]), n_expected) if det else "FAILED"))
    if drones:
        # a few ChArUco markers (5x5) also decode as 3x3 ids: the solver only takes a detection where the board pose says that
        # drone marker is, so the self-test does the same (each drone marker found at its own place)
        from aruco_detection.detection import Detector
        f = 0.25
        dets = Detector({"dictionary": "CUSTOM_3X3"}, ids=list(range(1, 11))).detect(
            cv2.resize(page, None, fx=f, fy=f, interpolation=cv2.INTER_AREA))
        ok = []
        for d in drones:
            want = (np.array(d["centre_mm"]) + [x0, y0]) / 25.4 * a.dpi * f
            ok.append(any(i == d["id"] and np.linalg.norm(c.mean(axis=0) - want) < 3 for i, c in dets))
        print("  drone markers %s, %.2f mm; self-test: %d/%d found at their place%s" % (
            [d["id"] for d in drones], drone_meta["size_mm"], sum(ok), len(drones), "" if all(ok) else "  FAILED"))
    if test:
        print("  test marker id %d, %.1f mm, centre (%.1f, %.1f) mm from the grid corner" % (
            test["id"], test["size_mm"], test["centre_mm"][0], test["centre_mm"][1]))
    px_sq = 1360.0 * sq / 1e3 / 4.0
    print("  seen from 4 m with fx = 1360: square %.0f px, marker cell %.1f px" % (px_sq, 1360.0 * mk / 1e3 / 7 / 4.0))


if __name__ == "__main__":
    main()

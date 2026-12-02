"""Shared helpers of the calibration tools (no ROS).

  * boards:      chessboard and ChArUco specs, their 3-D corner coordinates, detection (OpenCV 4.2 ... 5.x)
  * paper/print: board image rendering at an exact physical size, PNG + vector-free PDF writer
  * cameras:     opening a UVC camera with locked focus / manual exposure
  * files:       intrinsics YAML in the format aruco_detection already reads, cameras YAML (position + R_wc)

Frames (same as localization/aruco_detection/aruco_detection/geometry.py):
  world   ENU, origin at the centre of the room floor, z up
  board   OpenCV board frame: x right and y down in the printed picture, z INTO the sheet (the corner at
          the top-left of the square grid is the origin)
  camera  OpenCV optical frame: x right, y down, z forward
"""
import glob
import json
import math
import os
import shutil
import subprocess
import sys
import time
import zlib

import cv2
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))   # repo root (this folder is localization/calibration)
BOARD_DIR = os.path.join(HERE, "boards")
OUT_DIR = os.path.join(HERE, "output")
RESULT_DIR = os.path.join(REPO, "config", "localization", "calibration")   # cameras_calibrated.yaml / cameras_mocap.yaml: read by the profiles (git-tracked); sessions, reports and pictures stay in OUT_DIR (git-ignored)
LENS_DIR = os.path.join(RESULT_DIR, "lens")   # the lens files of the repo (camK_c920.yaml, cam1_pole.yaml); a PC's own copy in ~/.magis/cameras wins

HAVE_NEW_ARUCO = hasattr(cv2.aruco, "CharucoDetector")      # OpenCV >= 4.8 (class API)

# nominal C920x (report section 2): 70.4 deg HFOV at 1920 px
NOMINAL_FX_1080P = 1360.0

PAPER_MM = {"A0": (841.0, 1189.0), "A1": (594.0, 841.0), "A2": (420.0, 594.0), "A3": (297.0, 420.0),
            "A4": (210.0, 297.0), "LETTER": (215.9, 279.4)}


# =====================================================================================================
# Paper and printing
# =====================================================================================================
def paper_mm(spec, landscape=True):
    """'A3' or '420x297' -> (width_mm, height_mm), landscape by default."""
    s = str(spec).upper()
    if s in PAPER_MM:
        w, h = PAPER_MM[s]
    else:
        try:
            w, h = (float(v) for v in s.lower().split("x"))
        except ValueError:
            raise SystemExit("paper must be A0..A4, LETTER or WIDTHxHEIGHT in mm, got '%s'" % spec)
    short, long_ = min(w, h), max(w, h)
    return (long_, short) if landscape else (short, long_)


def mm_to_px(mm, dpi):
    return int(round(mm / 25.4 * dpi))


def write_pdf(path, gray, page_w_mm, page_h_mm):
    """Single-page PDF with one greyscale image filling the page (no dependency but zlib).
    Printing at 'actual size / 100 %' gives the board its design dimensions."""
    write_pdf_pages(path, [gray], page_w_mm, page_h_mm)


def write_pdf_pages(path, images, page_w_mm, page_h_mm):
    """PDF with one full-page greyscale image per page."""
    pw, ph = page_w_mm * 72.0 / 25.4, page_h_mm * 72.0 / 25.4
    n = len(images)
    objs = [b"<< /Type /Catalog /Pages 2 0 R >>",
            ("<< /Type /Pages /Kids [%s] /Count %d >>" % (" ".join("%d 0 R" % (3 + 3 * i) for i in range(n)), n)).encode()]
    for i, gray in enumerate(images):
        h, w = gray.shape
        data = zlib.compress(np.ascontiguousarray(gray).tobytes(), 9)
        content = ("q %.3f 0 0 %.3f 0 0 cm /Im0 Do Q" % (pw, ph)).encode()
        base = 3 + 3 * i
        objs.append(("<< /Type /Page /Parent 2 0 R /MediaBox [0 0 %.3f %.3f] /Resources << /XObject << /Im0 %d 0 R >> >> "
                     "/Contents %d 0 R >>" % (pw, ph, base + 1, base + 2)).encode())
        objs.append((b"<< /Type /XObject /Subtype /Image /Width %d /Height %d /ColorSpace /DeviceGray /BitsPerComponent 8 "
                     b"/Filter /FlateDecode /Length %d >>\nstream\n" % (w, h, len(data))) + data + b"\nendstream")
        objs.append(b"<< /Length %d >>\nstream\n" % len(content) + content + b"\nendstream")
    out = bytearray(b"%PDF-1.4\n")
    offsets = []
    for i, o in enumerate(objs, 1):
        offsets.append(len(out))
        out += b"%d 0 obj\n" % i + o + b"\nendobj\n"
    xref = len(out)
    out += b"xref\n0 %d\n0000000000 65535 f \n" % (len(objs) + 1)
    for off in offsets:
        out += b"%010d 00000 n \n" % off
    out += b"trailer\n<< /Size %d /Root 1 0 R >>\nstartxref\n%d\n%%%%EOF\n" % (len(objs) + 1, xref)
    with open(path, "wb") as f:
        f.write(bytes(out))


def tile_pages(sheet, dpi, sheet_w_mm, sheet_h_mm, paper="A4", overlap_mm=12.0, margin_mm=7.0, name="board"):
    """Cut a big sheet into printer-sized pages (landscape `paper`, default A4) that overlap by `overlap_mm`.
    Every page is a 100 % crop of the sheet with the printer's unprintable margin left blank; it carries registration crosses
    (they coincide on neighbouring pages), a dashed CUT line where its unique area starts (cut the left / top margin off along
    it and glue the page over its left / upper neighbour, crosses on crosses) and a label. Page 1 is an assembly overview.
    Returns (list of page images, rows, cols, (paper_w_mm, paper_h_mm))."""
    pw, ph = paper_mm(paper)
    uw, uh = pw - 2 * margin_mm, ph - 2 * margin_mm                 # printable area
    step_x, step_y = uw - overlap_mm, uh - overlap_mm
    cols = max(1, int(math.ceil((sheet_w_mm - overlap_mm) / step_x)))
    rows = max(1, int(math.ceil((sheet_h_mm - overlap_mm) / step_y)))
    H, W = mm_to_px(ph, dpi), mm_to_px(pw, dpi)
    pages = []
    for r in range(rows):
        for c in range(cols):
            sx, sy = c * step_x, r * step_y                          # sheet position of the printable area's corner
            pg = np.full((H, W), 255, np.uint8)
            x0, y0 = mm_to_px(sx, dpi), mm_to_px(sy, dpi)
            tw, th = mm_to_px(uw, dpi), mm_to_px(uh, dpi)
            crop = sheet[y0:y0 + th, x0:x0 + tw]
            ox, oy = mm_to_px(margin_mm, dpi), mm_to_px(margin_mm, dpi)
            pg[oy:oy + crop.shape[0], ox:ox + crop.shape[1]] = crop
            t = max(1, mm_to_px(0.25, dpi))
            # registration crosses at the cut-line crossings (the same sheet point appears on neighbouring pages)
            xs = [step_x * k for k in range(cols + 1)]                # sheet x of every cut line
            ys = [step_y * k for k in range(rows + 1)]
            for gx in xs:
                for gy in ys:
                    lx, ly = gx - sx, gy - sy                          # page-local (inside the printable area) in mm
                    if -1e-6 <= lx <= uw + 1e-6 and -1e-6 <= ly <= uh + 1e-6 and gx <= sheet_w_mm and gy <= sheet_h_mm:
                        px_, py_ = ox + mm_to_px(lx, dpi), oy + mm_to_px(ly, dpi)
                        L = mm_to_px(4, dpi)
                        cv2.line(pg, (px_ - L, py_), (px_ + L, py_), 90, t * 2)
                        cv2.line(pg, (px_, py_ - L), (px_, py_ + L), 90, t * 2)
            # dashed CUT lines at the left / top edge of the unique area (the start of the overlap strip is at 0, the
            # neighbour's content continues at `overlap_mm`)
            def dashed(p1, p2):
                n = int(max(abs(p2[0] - p1[0]), abs(p2[1] - p1[1])) / mm_to_px(2.5, dpi))
                for i in range(0, n, 2):
                    a_ = (int(p1[0] + (p2[0] - p1[0]) * i / n), int(p1[1] + (p2[1] - p1[1]) * i / n))
                    b_ = (int(p1[0] + (p2[0] - p1[0]) * (i + 1) / n), int(p1[1] + (p2[1] - p1[1]) * (i + 1) / n))
                    cv2.line(pg, a_, b_, 120, t)
            if c > 0:
                xx = ox
                dashed((xx, oy), (xx, oy + crop.shape[0]))
            if r > 0:
                dashed((ox, oy), (ox + crop.shape[1], oy))
            fs = mm_to_px(2.6, dpi) / 22.0
            lab = "%s  tile row %d/%d col %d/%d" % (name, r + 1, rows, c + 1, cols)
            cv2.putText(pg, lab, (mm_to_px(margin_mm, dpi), mm_to_px(margin_mm - 2.0, dpi)), cv2.FONT_HERSHEY_SIMPLEX, fs, 0, 1,
                        cv2.LINE_AA)
            pages.append(pg)
    # page 0: assembly overview
    ov = np.full((H, W), 255, np.uint8)
    fs = mm_to_px(3.4, dpi) / 22.0
    lines = ["%s: %d x %d A4 tiles = %.0f x %.0f mm when assembled" % (name, cols, rows, sheet_w_mm, sheet_h_mm),
             "1. Print ALL pages at 100 %% / actual size (no 'fit to page'). Page order: row by row, left to right.",
             "2. Per tile: cut off the white printer margin, and the strip left of / above the dashed CUT line",
             "   on every tile that has a left / upper neighbour.",
             "3. Glue each tile over its left / upper neighbour: the grey + crosses must lie exactly on each other.",
             "4. Glue the assembled sheet FLAT on a rigid board (aluminium composite, MDF). Do not stretch it.",
             "5. Measure the whole grid with a tape and pass --square-mm to the calibration if it is not exact."]
    for i, tx in enumerate(lines):
        cv2.putText(ov, tx.replace("%%", "%"), (mm_to_px(12, dpi), mm_to_px(18 + 8 * i, dpi)), cv2.FONT_HERSHEY_SIMPLEX, fs, 0,
                    max(1, int(fs * 1.5)), cv2.LINE_AA)
    gx0, gy0 = mm_to_px(12, dpi), mm_to_px(85, dpi)
    scale = min((W - 2 * gx0) / sheet_w_mm, (H - gy0 - mm_to_px(10, dpi)) / sheet_h_mm)
    cv2.rectangle(ov, (gx0, gy0), (gx0 + int(sheet_w_mm * scale), gy0 + int(sheet_h_mm * scale)), 0, 2)
    for r in range(rows):
        for c in range(cols):
            x1, y1 = gx0 + int(c * step_x * scale), gy0 + int(r * step_y * scale)
            cv2.rectangle(ov, (x1, y1), (min(gx0 + int(sheet_w_mm * scale), x1 + int(uw * scale)),
                                         min(gy0 + int(sheet_h_mm * scale), y1 + int(uh * scale))), 150, 1)
            cv2.putText(ov, "%d" % (r * cols + c + 2), (x1 + 8, y1 + mm_to_px(8, dpi)), cv2.FONT_HERSHEY_SIMPLEX, fs * 1.6, 0, 2,
                        cv2.LINE_AA)
    small = cv2.resize(sheet, None, fx=scale * 25.4 / dpi, fy=scale * 25.4 / dpi, interpolation=cv2.INTER_AREA)
    roi = ov[gy0:gy0 + small.shape[0], gx0:gx0 + small.shape[1]]
    roi[:] = np.minimum(roi, np.maximum(small, 200))[:roi.shape[0], :roi.shape[1]]
    return [ov] + pages, rows, cols, (pw, ph)


def label_page(page, dpi, lines, x_mm, y_mm, scale_bar_mm=100.0, text_mm=3.2):
    """Caption lines (text about `text_mm` high) plus a scale bar, so the print can be checked with a ruler."""
    x, y = mm_to_px(x_mm, dpi), mm_to_px(y_mm, dpi)
    fs = mm_to_px(text_mm, dpi) / 22.0                    # Hershey simplex: scale 1 is ~22 px tall
    th = max(1, int(round(fs * 1.6)))
    step = mm_to_px(text_mm * 1.9, dpi)
    for i, text in enumerate(lines):
        cv2.putText(page, text, (x, y + i * step), cv2.FONT_HERSHEY_SIMPLEX, fs, 0, th, cv2.LINE_AA)
    by = y + len(lines) * step
    L = mm_to_px(scale_bar_mm, dpi)
    t = max(2, mm_to_px(0.6, dpi))
    cv2.rectangle(page, (x, by), (x + L, by + t), 0, -1)
    for k in range(0, int(scale_bar_mm) + 1, 10):
        xx = x + mm_to_px(k, dpi)
        cv2.line(page, (xx, by), (xx, by + t + mm_to_px(2.5 if k % 50 else 4, dpi)), 0, max(1, t // 2))
    cv2.putText(page, "%d mm: measure this bar after printing" % scale_bar_mm,
                (x + L + mm_to_px(4, dpi), by + t + mm_to_px(text_mm * 0.9, dpi)), cv2.FONT_HERSHEY_SIMPLEX, fs, 0, th,
                cv2.LINE_AA)


# =====================================================================================================
# ArUco / ChArUco across OpenCV versions
# =====================================================================================================
def aruco_dictionary(name):
    d = getattr(cv2.aruco, name)
    return cv2.aruco.getPredefinedDictionary(d) if hasattr(cv2.aruco, "getPredefinedDictionary") else \
        cv2.aruco.Dictionary_get(d)


def detector_parameters(refine=True):
    p = cv2.aruco.DetectorParameters() if HAVE_NEW_ARUCO else cv2.aruco.DetectorParameters_create()
    if refine:
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        p.cornerRefinementWinSize = 3
    return p


def draw_aruco_marker(dict_name, marker_id, side_px):
    d = aruco_dictionary(dict_name)
    return cv2.aruco.generateImageMarker(d, marker_id, side_px) if hasattr(cv2.aruco, "generateImageMarker") else \
        cv2.aruco.drawMarker(d, marker_id, side_px)


class CharucoSpec:
    """A ChArUco board: `cols` x `rows` squares of `square_m`, markers of `marker_m` in the white squares."""

    kind = "charuco"

    def __init__(self, cols, rows, square_m, marker_m, dict_name="DICT_5X5_250"):
        self.cols, self.rows = int(cols), int(rows)
        self.square_m, self.marker_m = float(square_m), float(marker_m)
        self.dict_name = dict_name
        self.dictionary = aruco_dictionary(dict_name)
        if HAVE_NEW_ARUCO:
            self.board = cv2.aruco.CharucoBoard((self.cols, self.rows), self.square_m, self.marker_m, self.dictionary)
            if hasattr(self.board, "setLegacyPattern"):
                # OpenCV >= 4.8 draws the opposite square parity by default; the printed boards (made with the classic
                # API, which every OpenCV from 4.2 on can read) use the classic layout: marker in the top-left square
                self.board.setLegacyPattern(True)
            self._detector = cv2.aruco.CharucoDetector(self.board)
        else:
            self.board = cv2.aruco.CharucoBoard_create(self.cols, self.rows, self.square_m, self.marker_m,
                                                      self.dictionary)
            self._params = detector_parameters()

    @property
    def size_m(self):
        return self.cols * self.square_m, self.rows * self.square_m

    def corner_xyz(self):
        """(N,3) inner chessboard corners in the board frame (origin = top-left corner of the grid, x right, y DOWN the
        print, metres), index = ChArUco corner id.

        OpenCV numbers the corners from the BOTTOM row and its own board frame has y up (and this differs between
        versions), so the table is measured, not assumed: the board is rendered, detected, and every id is placed where its
        corner really is in the picture."""
        if getattr(self, "_xyz", None) is not None:
            return self._xyz
        ppm = 48
        img = cv2.copyMakeBorder(self.render(ppm), ppm // 2, ppm // 2, ppm // 2, ppm // 2, cv2.BORDER_CONSTANT, value=255)
        det = self.detect(img, min_corners=4)
        n = (self.cols - 1) * (self.rows - 1)
        if det is None or len(det[1]) < n:
            raise RuntimeError("cannot detect the %s board in its own rendering (%s corners of %d)" % (
                self.dict_name, 0 if det is None else len(det[1]), n))
        xyz = np.zeros((n, 3))
        for (u, v), i in zip(*det):
            gx = round((u - ppm // 2) / ppm)
            gy = round((v - ppm // 2) / ppm)
            xyz[i] = (gx * self.square_m, gy * self.square_m, 0.0)
        self._xyz = xyz
        return xyz

    def render(self, px_per_square):
        """Board bitmap (uint8) with `px_per_square` pixels per square, no margin."""
        size = (self.cols * px_per_square, self.rows * px_per_square)
        if hasattr(self.board, "generateImage"):
            return self.board.generateImage(size, marginSize=0, borderBits=1)
        return self.board.draw(size, marginSize=0, borderBits=1)

    def detect(self, gray, min_corners=4):
        """-> (corners (N,2) float64 px, ids (N,)) or None."""
        if HAVE_NEW_ARUCO:
            c, ids, _, _ = self._detector.detectBoard(gray)
        else:
            mc, mid, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self._params)
            if mid is None or len(mid) == 0:
                return None
            n, c, ids = cv2.aruco.interpolateCornersCharuco(mc, mid, gray, self.board)
            if n == 0:
                return None
        if c is None or ids is None or len(ids) < min_corners:
            return None
        return np.asarray(c, dtype=np.float64).reshape(-1, 2), np.asarray(ids).ravel().astype(int)

    def describe(self):
        return "ChArUco %dx%d squares, square %.1f mm, marker %.1f mm, %s" % (
            self.cols, self.rows, 1e3 * self.square_m, 1e3 * self.marker_m, self.dict_name)


class ChessSpec:
    """A plain chessboard of `cols` x `rows` squares (inner corners (cols-1) x (rows-1))."""

    kind = "chessboard"

    def __init__(self, cols, rows, square_m):
        self.cols, self.rows, self.square_m = int(cols), int(rows), float(square_m)
        self.inner = (self.cols - 1, self.rows - 1)

    @property
    def size_m(self):
        return self.cols * self.square_m, self.rows * self.square_m

    def corner_xyz(self):
        ni, nj = self.inner
        pts = [(i * self.square_m, j * self.square_m, 0.0) for j in range(1, nj + 1) for i in range(1, ni + 1)]
        return np.array(pts, dtype=np.float64)

    def render(self, px_per_square):
        img = np.full((self.rows * px_per_square, self.cols * px_per_square), 255, np.uint8)
        for j in range(self.rows):
            for i in range(self.cols):
                if (i + j) % 2 == 0:
                    img[j * px_per_square:(j + 1) * px_per_square, i * px_per_square:(i + 1) * px_per_square] = 0
        return img

    def detect(self, gray, min_corners=None):
        """-> (corners (N,2), ids (N,)) with ids = row-major corner index, or None."""
        found, c = False, None
        if hasattr(cv2, "findChessboardCornersSB"):
            try:
                found, c = cv2.findChessboardCornersSB(gray, self.inner, cv2.CALIB_CB_NORMALIZE_IMAGE |
                                                       cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
            except cv2.error:
                found = False
        if not found:
            found, c = cv2.findChessboardCorners(gray, self.inner, cv2.CALIB_CB_ADAPTIVE_THRESH |
                                                 cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK)
            if found:
                c = cv2.cornerSubPix(gray, c, (7, 7), (-1, -1),
                                     (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-4))
        if not found:
            return None
        c = np.asarray(c, dtype=np.float64).reshape(-1, 2)
        return c, np.arange(len(c))

    def describe(self):
        return "chessboard %dx%d squares (%dx%d inner corners), square %.1f mm" % (
            self.cols, self.rows, self.inner[0], self.inner[1], 1e3 * self.square_m)


def load_board(path):
    """Board from the sidecar YAML written by generate_chessboard.py / generate_charuco.py."""
    with open(path) as f:
        d = yaml.safe_load(f)
    b = d["board"]
    if b["kind"] == "charuco":
        return CharucoSpec(b["cols"], b["rows"], b["square_mm"] / 1e3, b["marker_mm"] / 1e3, b["dictionary"]), d
    return ChessSpec(b["cols"], b["rows"], b["square_mm"] / 1e3), d


# =====================================================================================================
# Board pose in the room
# =====================================================================================================
def board_to_world(board_w_m, board_h_m, centre_xy, z, yaw_deg):
    """Rotation and translation of the board frame in the world frame, for a sheet lying FLAT, face up, with
    its centre at (centre_xy, z) and its top edge toward heading yaw_deg (0 = +y, 90 = -x ... the same
    convention as the reference markers of aruco_detection: top edge toward (-sin yaw, cos yaw)).
    Returns R_wb (3x3), t_wb (3,) so that p_world = R_wb @ p_board + t_wb."""
    psi = math.radians(yaw_deg)
    right = np.array([math.cos(psi), math.sin(psi), 0.0])           # printed x (to the right), seen from above
    top = np.array([-math.sin(psi), math.cos(psi), 0.0])            # printed "up"
    R = np.column_stack([right, -top, np.array([0.0, 0.0, -1.0])])   # board y points DOWN the print, z into the sheet
    centre_b = np.array([board_w_m / 2.0, board_h_m / 2.0, 0.0])
    t = np.array([centre_xy[0], centre_xy[1], z], dtype=float) - R @ centre_b
    return R, t


# =====================================================================================================
# Cameras
# =====================================================================================================
def c920_devices():
    """[(video node, usb serial, vendor:product, name)] of the capture nodes of attached UVC cameras (sysfs)."""
    out = []
    for d in sorted(glob.glob("/sys/class/video4linux/video*")):
        node = "/dev/" + os.path.basename(d)
        try:
            with open(os.path.join(d, "index")) as f:
                if f.read().strip() != "0":
                    continue                            # metadata node of the same camera
        except OSError:
            pass
        name = _read(os.path.join(d, "name"))
        usb = os.path.realpath(os.path.join(d, "device"))
        for _ in range(4):                              # walk up to the USB device (has idVendor)
            if os.path.exists(os.path.join(usb, "idVendor")):
                break
            usb = os.path.dirname(usb)
        out.append((node, _read(os.path.join(usb, "serial")),
                    "%s:%s" % (_read(os.path.join(usb, "idVendor")), _read(os.path.join(usb, "idProduct"))), name))
    return out


def _read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return ""


def resolve_device(camera=None, device=None):
    """--device wins; --camera 1/2 -> /dev/cam1, /dev/cam2 (udev) or, failing that, the Nth Logitech found."""
    if device:
        return device
    if camera is None:
        raise SystemExit("give --camera 1|2 or --device /dev/videoN")
    link = "/dev/cam%d" % camera
    if os.path.exists(link):
        return link
    logi = [d for d in c920_devices() if d[2].startswith("046d:")]
    if len(logi) >= camera:
        return logi[camera - 1][0]
    raise SystemExit("%s does not exist and %d Logitech camera(s) found: run  python3 check_cameras.py" % (link, len(logi)))


UVC_NAMES = {
    "focus_automatic_continuous": ["focus_automatic_continuous", "focus_auto"],
    "focus_absolute": ["focus_absolute"],
    "auto_exposure": ["auto_exposure", "exposure_auto"],
    "exposure_time_absolute": ["exposure_time_absolute", "exposure_absolute"],
    "exposure_dynamic_framerate": ["exposure_dynamic_framerate", "exposure_auto_priority"],
    "gain": ["gain"],
    "white_balance_automatic": ["white_balance_automatic", "white_balance_temperature_auto"],
    "power_line_frequency": ["power_line_frequency"],
}


def apply_uvc_controls(device, controls, log=print):
    """Set the UVC controls with v4l2-ctl when present (same names as aruco_detection's camera node); returns
    the logical names that did not read back. Without v4l2-ctl focus and exposure are tried through OpenCV later."""
    if not shutil.which("v4l2-ctl"):
        log("  v4l2-ctl not installed (sudo apt install v4l-utils): using OpenCV properties for focus / exposure")
        return list(controls)
    bad = []
    for key in sorted(controls, key=lambda k: {"focus_automatic_continuous": 0, "auto_exposure": 0}.get(k, 1)):
        want = int(controls[key])
        done = False
        for name in UVC_NAMES.get(key, [key]):
            r = subprocess.run(["v4l2-ctl", "-d", device, "-c", "%s=%d" % (name, want)],
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
            if r.returncode != 0:
                continue
            got = subprocess.run(["v4l2-ctl", "-d", device, "-C", name], stdout=subprocess.PIPE,
                                 stderr=subprocess.PIPE, universal_newlines=True).stdout.strip().split(":")[-1].strip()
            got = got.split(" ")[0]          # a menu control reads back as "1 (Manual Mode)"
            if got == str(want):
                done = True
                break
        log("  %-28s = %-5d %s" % (key, want, "ok" if done else "NOT ACCEPTED"))
        if not done:
            bad.append(key)
    return bad


def is_udp_device(device):
    """'udp', 'udp:5600', 'jetson' ... = the Jetson pole camera (PCAM frames over Ethernet), not a V4L2 device."""
    return str(device).lower().split(":")[0] in ("udp", "jetson")


class UdpCapture:
    """The Jetson pole camera as a minimal cv2.VideoCapture (isOpened/grab/read/get/set/release).

    Receives the PCAM UDP packets of localization/camera_driver (the same receiver code as `make camera`); only ONE program can hold the
    port, so stop `make camera` / `make cam_check` first. Frames are greyscale JPEG: read() returns a 2-D uint8 image."""

    def __init__(self, device="udp:5600", host="192.168.10.2", log=print, wait_s=6.0):
        sys.path.insert(0, os.path.join(REPO, "localization", "camera_driver"))
        from camera_driver.udp_frames import UdpFrameReceiver      # noqa: E402  (no ROS imports in this module)
        import threading
        parts = str(device).split(":")
        port = int(parts[1]) if len(parts) > 1 and parts[1] else 5600
        if len(parts) > 2 and parts[2]:
            host = parts[2]                                          # udp:5600:192.168.10.2
        self._cv, self._latest, self._seq, self._read_seq, self._cur, self._fresh = threading.Condition(), None, 0, 0, None, False
        self._rx = UdpFrameReceiver("0.0.0.0", port, self._on_frame, host=host, rcvbuf_mb=16, on_state=log)
        try:
            self._rx.open()
        except OSError as e:
            raise SystemExit(str(e))
        self._rx.start()
        self.width = self.height = 0
        self._ok = self._wait_new(wait_s)
        if not self._ok:
            self._rx.stop()
            raise SystemExit("no frames from the Jetson on UDP %d within %.0f s: `ping %s`, cable, Jetson booted (about 40 s), "
                             "no other program receiving (make stop)" % (port, wait_s, host))
        self._cur = self._decode(self._latest)
        self._read_seq, self._fresh = self._seq, True

    def _on_frame(self, f):
        with self._cv:
            self._latest, self._seq = f, self._seq + 1
            self.width, self.height = f.width, f.height
            self._cv.notify_all()

    def _wait_new(self, timeout=3.0):
        with self._cv:
            return self._cv.wait_for(lambda: self._seq > self._read_seq, timeout)

    @staticmethod
    def _decode(f):
        return cv2.imdecode(np.frombuffer(f.jpeg, np.uint8), cv2.IMREAD_UNCHANGED)

    def isOpened(self):
        return self._ok

    def grab(self):
        if not self._wait_new():
            return False
        with self._cv:
            f, self._read_seq = self._latest, self._seq
        self._cur, self._fresh = self._decode(f), True
        return self._cur is not None

    def read(self):
        if not self._fresh and not self.grab():
            return False, None
        self._fresh = False
        return self._cur is not None, self._cur

    def get(self, prop):
        return {cv2.CAP_PROP_FRAME_WIDTH: self.width, cv2.CAP_PROP_FRAME_HEIGHT: self.height,
                cv2.CAP_PROP_FPS: 30.0}.get(prop, 0.0)

    def set(self, prop, value):
        return False

    def release(self):
        self._rx.stop()


def open_camera(device, width=1920, height=1080, fps=30, fourcc="MJPG", focus=0, exposure=None, gain=None,
                log=print):
    """Open a UVC camera in MJPEG 1080p30 with the focus LOCKED at `focus` (the intrinsics are only valid for the
    focus used while calibrating: use the same value for operation: camera_node default 0) and, optionally, a manual
    exposure (100 us units) and gain. Returns an opened cv2.VideoCapture; raises SystemExit if it cannot.
    device 'udp[:port[:host]]' = the Jetson pole camera (focus / exposure / gain are the Jetson's, not touched here)."""
    if is_udp_device(device):
        cap = UdpCapture(device, log=log)
        log("%s: Jetson pole camera, %dx%d greyscale JPEG over UDP (exposure / brightness are set on the Jetson)" % (
            device, cap.width, cap.height))
        return cap
    src = int(device) if str(device).isdigit() else device
    controls = {"focus_automatic_continuous": 0, "focus_absolute": focus, "white_balance_automatic": 0,
                "power_line_frequency": 1}
    if exposure is not None:
        controls.update({"auto_exposure": 1, "exposure_time_absolute": exposure, "exposure_dynamic_framerate": 0})
    if gain is not None:
        controls["gain"] = gain
    if isinstance(src, str):
        log("%s: UVC controls" % device)
        apply_uvc_controls(device, controls, log)
    cap = cv2.VideoCapture(src, cv2.CAP_V4L2) if sys.platform.startswith("linux") else cv2.VideoCapture(src)
    if not cap.isOpened():
        raise SystemExit("cannot open %s (is another program using it? are you in the 'video' group?)" % device)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, fps)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    if not shutil.which("v4l2-ctl"):
        cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
        cap.set(cv2.CAP_PROP_FOCUS, focus)
        if exposure is not None:
            cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)
            cap.set(cv2.CAP_PROP_EXPOSURE, exposure)
    aw, ah = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    code = int(cap.get(cv2.CAP_PROP_FOURCC))
    got = "".join(chr((code >> 8 * i) & 0xFF) for i in range(4))
    log("%s: %dx%d %s @ %.0f fps" % (device, aw, ah, got, cap.get(cv2.CAP_PROP_FPS)))
    if (aw, ah) != (width, height):
        log("  WARNING: asked for %dx%d, the camera gave %dx%d. The calibration is only valid for the mode it was "
            "taken in; the detector runs at 1920x1080." % (width, height, aw, ah))
    for _ in range(8):                      # let auto-white-balance / exposure settle, flush stale buffers
        cap.read()
    if isinstance(src, str) and shutil.which("v4l2-ctl"):
        # a C920 sets its own exposure_time_absolute (e.g. 312 = one frame time) when the stream starts, overwriting the
        # value set above: apply the controls again now that it is streaming, then flush the frames taken before
        apply_uvc_controls(device, controls, lambda m: None)
        for _ in range(8):
            cap.read()
    return cap


def grab_gray(cap, n_flush=1):
    for _ in range(n_flush):
        cap.grab()
    ok, frame = cap.read()
    if not ok or frame is None:
        return None, None
    return frame, (cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame)


def have_display():
    return bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))


# =====================================================================================================
# Files
# =====================================================================================================
def write_intrinsics_yaml(path, name, K, dist, size, extra=None):
    """ROS camera_calibration style YAML, as read by aruco_detection.geometry.read_calibration_yaml."""
    w, h = size
    K = np.asarray(K, dtype=float)
    d = np.asarray(dist, dtype=float).ravel()
    doc = {
        "image_width": int(w), "image_height": int(h), "camera_name": name,
        "camera_matrix": {"rows": 3, "cols": 3, "data": [float(v) for v in K.ravel()]},
        "distortion_model": "plumb_bob",
        "distortion_coefficients": {"rows": 1, "cols": int(d.size), "data": [float(v) for v in d]},
        "rectification_matrix": {"rows": 3, "cols": 3, "data": [1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0]},
        "projection_matrix": {"rows": 3, "cols": 4, "data": [float(K[0, 0]), 0.0, float(K[0, 2]), 0.0,
                                                             0.0, float(K[1, 1]), float(K[1, 2]), 0.0,
                                                             0.0, 0.0, 1.0, 0.0]},
    }
    if extra:
        doc["calibration"] = extra
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w") as f:
        yaml.safe_dump(doc, f, sort_keys=False)


def read_intrinsics_yaml(path):
    """-> K (3x3), dist (n,), (w, h), extra dict."""
    with open(os.path.expanduser(path)) as f:
        d = yaml.safe_load(f)
    K = np.array(d["camera_matrix"]["data"], dtype=float).reshape(3, 3)
    dist = np.array(d.get("distortion_coefficients", {}).get("data", [0, 0, 0, 0, 0]), dtype=float)
    return K, dist, (int(d["image_width"]), int(d["image_height"])), d.get("calibration", {})


def stamp():
    return time.strftime("%Y%m%d_%H%M%S")


def rotation_to_rpy_deg(R):
    pitch = -math.asin(max(-1.0, min(1.0, R[2, 0])))
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw = math.atan2(R[1, 0], R[0, 0])
    return np.degrees([roll, pitch, yaw])


def json_default(o):
    if isinstance(o, (np.floating, np.integer)):
        return o.item()
    if isinstance(o, np.ndarray):
        return o.tolist()
    raise TypeError(type(o))


def dump_json(path, obj):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w") as f:
        json.dump(obj, f, indent=1, default=json_default)

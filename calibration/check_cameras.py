#!/usr/bin/env python3
"""Is the camera hardware there?  Lists the attached cameras, tells the two Logitech C920 / C920x from anything else, grabs
one frame from each and prints the udev lines that give them the stable names /dev/cam1 and /dev/cam2.

    python3 check_cameras.py                 # list + grab a frame from every camera
    python3 check_cameras.py --no-grab       # list only (does not open the cameras)
    python3 check_cameras.py --udev          # print the 99-c920.rules lines with the serial numbers filled in

Run it again after plugging a camera in (a C920x must be on a USB 3 / USB 2 port with an active extension cable; a laptop's
built-in webcam is NOT one of the two measuring cameras).
"""
import argparse
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_common as cc  # noqa: E402

LOGITECH_IDS = {"046d:082d": "HD Pro Webcam C920", "046d:085b": "C922 / C920x class", "046d:0892": "C920 (older)",
                "046d:08e5": "C920 (Pro)", "046d:085c": "C922", "046d:0825": "C270"}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--no-grab", action="store_true")
    ap.add_argument("--udev", action="store_true")
    ap.add_argument("--out", default=cc.OUT_DIR, help="where the test frames go")
    a = ap.parse_args()

    devs = cc.c920_devices()
    if not devs:
        print("no /dev/video* capture node found. Plug the cameras in (and check `lsusb`).")
        return 1
    logi = [d for d in devs if d[2].startswith("046d:")]
    print("%d camera(s), %d of them Logitech:" % (len(devs), len(logi)))
    for node, serial, vidpid, name in devs:
        kind = LOGITECH_IDS.get(vidpid, "Logitech" if vidpid.startswith("046d:") else "not a Logitech camera")
        print("  %-12s usb %s  serial %-10s %s  [%s]" % (node, vidpid, serial or "-", name, kind))
    for k in (1, 2):
        link = "/dev/cam%d" % k
        print("  %s: %s" % (link, "-> " + os.path.realpath(link) if os.path.exists(link) else "missing (udev rule not installed)"))
    if a.udev:
        print("\n# /etc/udev/rules.d/99-c920.rules  (then: sudo udevadm control --reload && sudo udevadm trigger)")
        for k, (node, serial, vidpid, name) in enumerate(logi[:2], 1):
            print('SUBSYSTEM=="video4linux", ATTRS{idVendor}=="046d", ATTRS{serial}=="%s", ATTR{index}=="0", '
                  'SYMLINK+="cam%d", GROUP="video", MODE="0660"' % (serial or "REPLACE_WITH_SERIAL", k))
        if len(logi) < 2:
            print("# only %d Logitech camera(s) found: the second line is missing" % len(logi))

    rc = 0
    if not a.no_grab:
        os.makedirs(a.out, exist_ok=True)
        print()
        for node, serial, vidpid, name in devs:
            try:
                cap = cc.open_camera(node, focus=0, log=lambda m: None)
            except SystemExit as e:
                print("  %s: %s" % (node, e))
                print("  (permission? sudo usermod -aG video $USER, then log in again; busy? close other programs)")
                rc = 1
                continue
            frame, gray = cc.grab_gray(cap, 2)
            w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            cap.release()
            if frame is None:
                print("  %s: opened but no frame" % node)
                rc = 1
                continue
            sharp = float(cv2.Laplacian(gray, cv2.CV_64F).var())
            path = os.path.join(a.out, "check_%s.jpg" % os.path.basename(node))
            cv2.imwrite(path, frame)
            note = "" if (w, h) in ((1920, 1080), (1280, 720)) else "  <- not 1920x1080: this is not what the measuring cameras must run at"
            print("  %s: %dx%d, mean grey %.0f, sharpness %.0f, frame saved to %s%s" % (
                node, w, h, float(np.mean(gray)), sharp, path, note))
    if len(logi) < 2:
        print("\nThe measuring setup needs TWO Logitech C920/C920x; found %d. Plug them in and run this again." % len(logi))
        rc = rc or 2
    else:
        print("\nTwo Logitech cameras are present.")
    return rc


if __name__ == "__main__":
    sys.exit(main())

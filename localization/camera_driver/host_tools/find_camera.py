#!/usr/bin/env python3
"""Which /dev/videoN is the camera? Prints that path (so make camera never needs a typed device number).

  find_camera.py [MATCH]        MATCH = a part of the camera's name, case-insensitive (default C920)

The number changes whenever the camera is re-plugged or another camera (a laptop webcam) is present, so it is looked up by NAME
every time make camera starts: the first V4L2 *capture* node (sysfs `index` 0; index 1 is the metadata node) whose name contains MATCH.
/dev/cam1 (the stable udev name, localization/camera_driver/udev/99-c920.rules) wins when it exists. Plain stdlib, runs on the host.
Prints nothing, lists what it found on stderr and exits 1 when there is no match.
"""
import glob
import os
import re
import sys


def devices():
    """[(N, name, index)] of every video4linux node, from sysfs."""
    found = []
    for path in glob.glob("/sys/class/video4linux/video*"):
        m = re.search(r"video(\d+)$", path)
        if not m:
            continue

        def read(name, default=""):
            try:
                with open(os.path.join(path, name)) as f:
                    return f.read().strip()
            except (IOError, OSError):
                return default
        found.append((int(m.group(1)), read("name"), read("index", "0")))
    return sorted(found)


def find(match="C920"):
    if os.path.exists("/dev/cam1"):
        return "/dev/cam1"
    for n, name, index in devices():
        if match.lower() in name.lower() and index == "0" and os.path.exists("/dev/video%d" % n):
            return "/dev/video%d" % n
    return ""


def main(argv):
    match = argv[1] if len(argv) > 1 else "C920"
    path = find(match)
    if path:
        print(path)
        return 0
    sys.stderr.write("no camera whose name contains '%s'. Video devices found:\n" % match)
    for n, name, index in devices():
        sys.stderr.write("  /dev/video%d  index %s  %s\n" % (n, index, name))
    return 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))

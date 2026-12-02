#!/usr/bin/env python3
"""Which camera is there? The decision of `MODE=auto` (make camera, make cam_check, ...). Plain stdlib, runs on the host.

  detect_camera.py [--config camera_driver.yaml] [--host 192.168.10.2] [--port 5600] [--bind 0.0.0.0] [--wait 3.0]
                   [--match C920] [--device /dev/videoN] [--order udp,usb]

Walks the priority list (default: udp first, then usb; `auto.order` in camera_driver.yaml) and takes the FIRST source that is really there:

  udp   frames are ARRIVING: a datagram that starts with the Jetson's PCAM magic from the Jetson's address within --wait seconds on --bind:--port.
        If the UDP port is already held by another program (a running make camera / pole_viewer.py) the frames cannot be seen: udp is skipped
        and the reason says "port busy".
  usb   a USB camera exists: --device if given and present, else find_camera.py (/dev/cam1, or the capture node whose name contains --match).

Prints ONE line on stdout:  <jetson|usb|none> <why, one sentence>     (jetson = the udp camera = camera_driver mode jetson; none = exit 1)
The Makefile takes the first word as the mode and echoes the rest.
"""
import argparse
import errno
import os
import socket
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
DEFAULT_CONFIG = os.path.join(REPO, "config", "localization", "camera_driver", "camera_driver.yaml")
MAGIC = b"PCAM"                      # camera_driver/udp_frames.py: header "!4sIdHHHHI", 28 bytes
HEADER_SIZE = 28
sys.path.insert(0, HERE)


def load_config(path):
    try:
        import yaml
        with open(path) as f:
            return (yaml.safe_load(f) or {}).get("camera_driver", {}) or {}
    except Exception:  # noqa: BLE001 - a missing / unreadable config just means the defaults
        return {}


def probe_udp(bind, port, host, wait):
    """-> (ok, why). ok only when a PCAM datagram from `host` arrives within `wait` seconds."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.bind((bind, port))
    except OSError as e:
        s.close()
        if e.errno == errno.EADDRINUSE:
            return False, "UDP port %d is busy: another program holds it (a running make camera or pole_viewer.py?), so the frames cannot be seen" % port
        return False, "cannot listen on UDP %s:%d (%s)" % (bind, port, e)
    other = 0
    try:
        end = time.time() + wait
        while True:
            left = end - time.time()
            if left <= 0:
                break
            s.settimeout(left)
            try:
                data, addr = s.recvfrom(65535)
            except socket.timeout:
                break
            if host and addr[0] != host:
                other += 1
                continue
            if len(data) > HEADER_SIZE and data[:4] == MAGIC:
                return True, "PCAM frames from %s are arriving on UDP %d" % (addr[0], port)
    finally:
        s.close()
    why = "no PCAM frames from %s on UDP %d within %.0f s" % (host or "any address", port, wait)
    if other:
        why += " (%d packets from another address were ignored)" % other
    return False, why


def probe_usb(device, match):
    """-> (path or "", why)."""
    if device:
        if os.path.exists(device):
            return device, "USB camera %s" % device
        return "", "the USB device %s does not exist" % device
    import find_camera
    path = find_camera.find(match)
    if path:
        return path, "USB camera %s" % path
    found = ["/dev/video%d (%s)" % (n, name) for n, name, index in find_camera.devices() if index == "0"]
    return "", "no USB camera whose name contains '%s'%s" % (match, (" (video devices: " + ", ".join(found) + ")") if found else " (no video devices)")


def decide(order, udp, usb):
    """order: ["udp", "usb"]; udp / usb: callables returning (ok_or_path, why). -> (mode, why)."""
    skipped = []
    for source in order:
        if source == "udp":
            ok, why = udp()
            if ok:
                return "jetson", "camera source: udp (%s)%s" % (why, ("; skipped before: " + "; ".join(skipped)) if skipped else "")
            skipped.append("udp: " + why)
        elif source == "usb":
            path, why = usb()
            if path:
                return "usb", "camera source: usb (%s)%s" % (why, ("; skipped before: " + "; ".join(skipped)) if skipped else "")
            skipped.append("usb: " + why)
    return "none", "no camera found: " + "; ".join(skipped) + ". Check the Jetson (ping 192.168.10.2, 192.168.10.1 on the Ethernet port, ufw allow 5600/udp) or plug in the USB camera, or name one: MODE=udp / MODE=usb"


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=DEFAULT_CONFIG)
    ap.add_argument("--host")
    ap.add_argument("--port", type=int)
    ap.add_argument("--bind")
    ap.add_argument("--wait", type=float)
    ap.add_argument("--match")
    ap.add_argument("--device", default="")
    ap.add_argument("--order")
    a = ap.parse_args(argv)
    cfg = load_config(a.config)
    jet, auto, usb = cfg.get("jetson", {}) or {}, cfg.get("auto", {}) or {}, cfg.get("usb", {}) or {}
    host = a.host if a.host is not None else jet.get("host", "192.168.10.2")
    port = a.port or int(jet.get("port", 5600))
    bind = a.bind or jet.get("bind", "0.0.0.0")
    wait = a.wait if a.wait is not None else float(auto.get("udp_wait_s", 3.0))
    match = a.match or usb.get("match", "C920")
    order = [w.strip().lower() for w in (a.order.split(",") if a.order else auto.get("order", ["udp", "usb"]))]
    order = ["udp" if w in ("udp", "jetson") else w for w in order]
    bad = [w for w in order if w not in ("udp", "usb")]
    if bad:
        print("none auto.order has unknown source(s) %s (use udp and usb)" % bad)
        return 1
    mode, why = decide(order, lambda: probe_udp(bind, port, host, wait), lambda: probe_usb(a.device, match))
    print("%s %s" % (mode, why))
    return 0 if mode != "none" else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))

#!/usr/bin/env python3
"""The real drones' addresses (config/drones.yaml).

  drones.py fcu   [FILE] [IDS]   comma separated fcu urls (for make drones): of the drones IDS (e.g. 1,3: those entries, enabled or not,
                           in that order), else of the enabled drones
  drones.py validate FILE IDS    exit 1 with a message when a listed drone is not in FILE, or more than 4 are listed
  drones.py ids   [FILE]   comma separated drone numbers = ArUco ids of the enabled drones, in the same order as fcu
  drones.py check [FILE]   per drone: MSP port reachable? and, by MAC, its current IP if it moved
"""
import os
import re
import socket
import subprocess
import sys

DEFAULT_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "config", "drones.yaml")
AP_URL = "tcp://192.168.4.1:23"


def load(path):
    """List of drone dicts (id = aruco_id, name = drone<id>, ip, port, mac, enabled), in file order."""
    with open(path) as f:
        text = f.read()
    try:
        import yaml
        data = yaml.safe_load(text) or {}
        drones = data.get("drones") or []
    except ImportError:                       # host without PyYAML: the simple layout of drones.yaml
        drones, cur = [], None
        for line in text.splitlines():
            line = line.split("#", 1)[0].rstrip()
            m = re.match(r"\s*(-\s+)?(\w+):\s*(.*)$", line)
            if not m:
                continue
            if m.group(1):
                cur = {}
                drones.append(cur)
            if cur is not None:
                v = m.group(3).strip().strip("\"'")
                cur[m.group(2)] = {"true": True, "false": False}.get(v.lower(), v)
    out = []
    for i, d in enumerate(drones, start=1):
        d = dict(d)
        d["id"] = int(d.get("aruco_id", d.get("id", i)))
        d["name"] = "drone%d" % d["id"]
        d["port"] = int(d.get("port", 23))
        d["enabled"] = d.get("enabled", True) not in (False, "false", 0)
        if "url" not in d:
            if not d.get("ip"):
                raise ValueError("%s: %s has no ip (or url)" % (path, d["name"]))
            d["url"] = "tcp://%s:%d" % (d["ip"], d["port"])
        out.append(d)
    ids = [d["id"] for d in out]
    if len(set(ids)) != len(ids):
        raise ValueError("%s: aruco_id must be unique (got %s)" % (path, ids))
    if any(not 1 <= i <= 99 for i in ids):
        raise ValueError("%s: aruco_id must be 1..99 (got %s)" % (path, ids))
    return out


MAX_DRONES = 4


def parse_ids(text):
    return [int(v.replace("drone", "")) for v in str(text).replace(" ", ",").split(",") if v.strip()]


def pick(path, want):
    """The entries of the listed drones, in the listed order (enabled or not: a list given by hand wins over `enabled`)."""
    want = parse_ids(want)
    if not 1 <= len(want) <= MAX_DRONES:
        raise ValueError("list 1 to %d drones (got %s)" % (MAX_DRONES, want))
    if len(set(want)) != len(want):
        raise ValueError("a drone is listed twice (%s)" % want)
    by_id = {d["id"]: d for d in load(path)}
    missing = [k for k in want if k not in by_id]
    if missing:
        raise ValueError("drone %s is not in %s (it has: %s)" % (", ".join(map(str, missing)), path, ", ".join(map(str, sorted(by_id)))))
    return [by_id[k] for k in want]


def fcu(path, want=None):
    if want:
        return ",".join(d["url"] for d in pick(path, want))
    urls = [d["url"] for d in load(path) if d["enabled"]]
    return ",".join(urls) if urls else AP_URL


def ids(path):
    """Drone numbers (= aruco ids) of the enabled drones, same order as fcu(); 1 for the single Pluto on its own WiFi."""
    found = [str(d["id"]) for d in load(path) if d["enabled"]]
    return ",".join(found) if found else "1"


def port_open(ip, port, timeout=1.5):
    try:
        with socket.create_connection((ip, port), timeout=timeout):
            return True
    except OSError:
        return False


def neighbours():
    """{mac: ip} from the kernel's ARP table."""
    try:
        out = subprocess.run(["ip", "neigh"], stdout=subprocess.PIPE, universal_newlines=True).stdout
    except OSError:
        return {}
    res = {}
    for line in out.splitlines():
        m = re.match(r"(\d+\.\d+\.\d+\.\d+) .*lladdr ([0-9a-f:]{17})", line)
        if m:
            res[m.group(2).lower()] = m.group(1)
    return res


def check(path):
    drones = load(path)
    bad = 0
    for d in [d for d in drones if d["enabled"]]:
        k = d["id"]
        ip = d.get("ip", "")
        ok = bool(ip) and port_open(ip, d["port"])
        line = "/drone%d  (aruco id %d)  %-15s port %d  %s" % (k, k, ip, d["port"], "OK" if ok else "UNREACHABLE")
        mac = str(d.get("mac", "")).lower()
        if mac:
            now = neighbours().get(mac)
            if now and now != ip:
                line += "   (MAC %s is at %s now: update %s)" % (mac, now, path)
        print(line)
        bad += not ok
    for d in drones:
        if not d["enabled"]:
            print("         %-8s %-15s disabled" % (d["name"], d.get("ip", "")))
    if bad:
        print("unreachable: laptop on the drones' router? drone on and joined (+++AT STA ...)? "
              "find them with: nmap -p 23 --open <subnet>")
    return 1 if bad else 0


def main(argv):
    if len(argv) < 2 or argv[1] not in ("fcu", "ids", "check", "validate"):
        print(__doc__.strip())
        return 2
    path = argv[2] if len(argv) > 2 else DEFAULT_FILE
    if argv[1] == "validate":
        try:
            pick(path, argv[3] if len(argv) > 3 else "")
        except ValueError as exc:
            print("drones: %s" % exc, file=sys.stderr)
            return 1
        return 0
    if argv[1] in ("fcu", "ids"):
        if not os.path.isfile(path):
            print(AP_URL if argv[1] == "fcu" else "1")
            return 0
        try:
            print(fcu(path, argv[3] if len(argv) > 3 else None) if argv[1] == "fcu" else ids(path))
        except ValueError as exc:
            print("drones: %s" % exc, file=sys.stderr)
            return 1
        return 0
    return check(path)


if __name__ == "__main__":
    sys.exit(main(sys.argv))

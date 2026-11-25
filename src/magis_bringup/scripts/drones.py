#!/usr/bin/env python3
"""The real drones' addresses (config/drones.yaml).

  drones.py fcu   [FILE]   comma separated fcu urls of the enabled drones (for make drones)
  drones.py check [FILE]   per drone: MSP port reachable? and, by MAC, its current IP if it moved
"""
import os
import re
import socket
import subprocess
import sys

DEFAULT_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config", "drones.yaml")
AP_URL = "tcp://192.168.4.1:23"


def load(path):
    """List of drone dicts (name, ip, port, mac, enabled), in file order."""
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
        d.setdefault("name", "drone%d" % i)
        d["port"] = int(d.get("port", 23))
        d["enabled"] = d.get("enabled", True) not in (False, "false", 0)
        if "url" not in d:
            if not d.get("ip"):
                raise ValueError("%s: %s has no ip (or url)" % (path, d["name"]))
            d["url"] = "tcp://%s:%d" % (d["ip"], d["port"])
        out.append(d)
    return out


def fcu(path):
    urls = [d["url"] for d in load(path) if d["enabled"]]
    return ",".join(urls) if urls else AP_URL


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
    for k, d in enumerate([d for d in drones if d["enabled"]], start=1):
        ip = d.get("ip", "")
        ok = bool(ip) and port_open(ip, d["port"])
        line = "/drone%d  %-8s %-15s port %d  %s" % (k, d["name"], ip, d["port"], "OK" if ok else "UNREACHABLE")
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
    if len(argv) < 2 or argv[1] not in ("fcu", "check"):
        print(__doc__.strip())
        return 2
    path = argv[2] if len(argv) > 2 else DEFAULT_FILE
    if argv[1] == "fcu":
        if not os.path.isfile(path):
            print(AP_URL)
            return 0
        print(fcu(path))
        return 0
    return check(path)


if __name__ == "__main__":
    sys.exit(main(sys.argv))

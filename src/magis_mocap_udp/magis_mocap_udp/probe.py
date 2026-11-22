"""Raw UDP probe: is ANYTHING arriving from the lab PC? No ROS needed.

  make mocap_probe                       (in Docker, host network)
  python3 src/magis_mocap_udp/magis_mocap_udp/probe.py [port ...]      (plain host Python, default ports 5555 5556)

Prints, once a second per port: packets/s, sender IP, packet size, the decoded format and body 1 / body 2 positions.
Run it INSTEAD of the receiver (they share the port).
"""
import os
import select
import socket
import sys
import time

try:
    from .protocol import decode
except ImportError:                       # run as a plain script
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from protocol import decode


def fmt_body(b):
    if b is None:
        return "--"
    return "(%.3f, %.3f, %.3f) t=%.3f" % (b["p"] + (b["stamp"],))


def main(argv=None):
    ports = [int(p) for p in (argv if argv is not None else sys.argv[1:])] or [5555, 5556]
    socks = {}
    for p in ports:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            s.bind(("0.0.0.0", p))
        except OSError as ex:
            print("port %d: cannot bind (%s) - stop the receiver first (make stop)" % (p, ex))
            continue
        socks[s] = p
    if not socks:
        return 1
    ips = os.popen("hostname -I 2>/dev/null").read().split()
    print("listening on UDP %s. This PC's IPs: %s  <- the lab sender's target_ip must be one of these. Ctrl-C to stop."
          % (", ".join(map(str, socks.values())), " ".join(ips) or "?"))
    stats = {p: dict(n=0, src=set(), size=set(), last=None) for p in socks.values()}
    t_print = time.time() + 1
    t0 = time.time()
    try:
        while True:
            r, _, _ = select.select(list(socks), [], [], 0.2)
            for s in r:
                data, addr = s.recvfrom(65535)
                st = stats[socks[s]]
                st["n"] += 1
                st["src"].add(addr[0])
                st["size"].add(len(data))
                st["last"] = data
            if time.time() >= t_print:
                t_print += 1
                for p, st in stats.items():
                    if st["n"] == 0:
                        print("  port %d: nothing%s" % (p, " (since %.0f s)" % (time.time() - t0)))
                        continue
                    name, seq, bodies = decode(st["last"])
                    desc = ("%s seq %s: body1 %s  body2 %s" % (name, seq, fmt_body(bodies[0]),
                                                               fmt_body(bodies[1]) if len(bodies) > 1 else "n/a")
                            if name else "unknown format")
                    print("  port %d: %3d pkt/s from %s, %s B | %s" % (p, st["n"], ",".join(sorted(st["src"])),
                                                                       ",".join(map(str, sorted(st["size"]))), desc))
                    st.update(n=0, src=set(), size=set())
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python
"""Send KNOWN test packets (lab 2-body format) to our PC - no ROS, no mocap needed. Tests only network + format.

  python udp_test_send.py <OUR_PC_IP> [port 5555] [seconds 10]

body 1 ("camera") is fixed at (1, 2, 3); body 2 ("plate") moves on a 0.5 m circle at z = 1.
On our PC (port free, i.e. make stop first):  make mocap_probe        (or MOCAP_PORT=5556 for another port)
it must show:  body1 (1.000, 2.000, 3.000) ... body2 (<changing>, 1.000)
If it does: network and packet format are fine, and any remaining problem is in the ROS side of the lab sender.
"""
import math
import socket
import struct
import sys
import time

FMT = struct.Struct("!I30d")


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    ip = sys.argv[1]
    port = int(sys.argv[2]) if len(sys.argv) > 2 else 5555
    secs = float(sys.argv[3]) if len(sys.argv) > 3 else 10.0
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    print("sending test packets to %s:%d for %.0f s at 100 Hz (body1 fixed at 1,2,3; body2 circling)" % (ip, port, secs))
    t0, n, err = time.time(), 0, None
    while time.time() - t0 < secs:
        t = time.time()
        a = t - t0
        cam = [t, 1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 1.0, t, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        yaw = a
        plate = [t, 0.5 * math.cos(a), 0.5 * math.sin(a), 1.0, 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2),
                 t, -0.5 * math.sin(a), 0.5 * math.cos(a), 0.0, 0.0, 0.0, 1.0]
        try:
            sock.sendto(FMT.pack(n, *(cam + plate)), (ip, port))
            n += 1
        except socket.error as ex:
            err = ex
        time.sleep(0.01)
    print("sent %d packets%s" % (n, ", last error: %s" % err if err else ", no send errors"))


if __name__ == "__main__":
    main()

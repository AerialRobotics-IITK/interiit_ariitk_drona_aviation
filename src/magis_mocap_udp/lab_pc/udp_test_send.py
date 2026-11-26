#!/usr/bin/env python
"""Send KNOWN test packets (6-body "!I90d" format) to our PC - no ROS, no mocap needed. Tests only network + format.

  python udp_test_send.py <OUR_PC_IP> [port 5555] [seconds 10]

The six bodies are the ones of the real setup, in the order of body_names (src/magis_bringup/config/real.yaml):
  slot 1 camera          fixed at (0, 0, 3)
  slot 2 drone1          circles at z = 1, 0.3 m radius, phase 0
  slot 3 drone2          the same circle, phase 90 deg
  slot 4 drone3          phase 180 deg
  slot 5 drone4          phase 270 deg
  slot 6 aruco_marker1   fixed at (1, 2, 0.5)   (the plate on its stand)
On our PC (port free, i.e. make stop first):  make mocap_probe        (or MOCAP_PORT=5556 for another port)
it must show the six bodies, the four drones moving. Or  make mocap  and look at  make topics.
If it does: network and packet format are fine, and any remaining problem is in the ROS side of the lab sender.
"""
import math
import socket
import struct
import sys
import time

FMT = struct.Struct("!I90d")


def block(t, p, yaw, v):
    """15 doubles: pose stamp, position, quaternion (about z), velocity stamp, linear velocity, angular velocity."""
    return [t, p[0], p[1], p[2], 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2), t, v[0], v[1], v[2], 0.0, 0.0, 0.0]


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    ip = sys.argv[1]
    port = int(sys.argv[2]) if len(sys.argv) > 2 else 5555
    secs = float(sys.argv[3]) if len(sys.argv) > 3 else 10.0
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    print("sending 6-body test packets to %s:%d for %.0f s at 100 Hz (camera + plate fixed, 4 drones circling)" % (ip, port, secs))
    t0, n, err = time.time(), 0, None
    while time.time() - t0 < secs:
        t = time.time()
        a = t - t0
        values = block(t, (0.0, 0.0, 3.0), 0.0, (0.0, 0.0, 0.0))                               # camera
        for k in range(4):                                                                       # drone1 .. drone4
            ph = a + k * math.pi / 2
            values += block(t, (0.3 * math.cos(ph), 0.3 * math.sin(ph), 1.0), ph, (-0.3 * math.sin(ph), 0.3 * math.cos(ph), 0.0))
        values += block(t, (1.0, 2.0, 0.5), 0.0, (0.0, 0.0, 0.0))                              # aruco_marker1
        try:
            sock.sendto(FMT.pack(n, *values), (ip, port))
            n += 1
        except socket.error as ex:
            err = ex
        time.sleep(0.01)
    print("sent %d packets%s" % (n, ", last error: %s" % err if err else ", no send errors"))


if __name__ == "__main__":
    main()

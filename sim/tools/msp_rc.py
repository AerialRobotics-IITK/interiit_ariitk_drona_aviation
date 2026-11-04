#!/usr/bin/env python3
"""
Minimal MSP (v1) RC driver for MagisV2 SITL.

Connects to a SITL UART exposed over TCP (UART1 = 5761 by default), streams
MSP_SET_RAW_RC at 50 Hz and periodically reads MSP_RC back to confirm the
firmware is receiving channels.

Channel order (default rcmap AETR1234): roll, pitch, throttle, yaw, AUX1..AUX4.

AUX mapping for Rx_ESP (the default receiver mode, see API-Src/RxConfig.cpp):
  AUX1  900-1300 MAG, 1300-1700 HEADFREE      -> held at 1800 (neither)
  AUX2  1450-1550 Developer Mode              -> 1500 with --dev, else 1000
  AUX3  1300-2100 BARO (altitude hold)        -> 1500 with --althold, else 1000
  AUX4  1300-2100 ARM, 900-2100 ANGLE         -> 1500 armed, 1000 disarmed
(The AUX1=ARM table in README.md applies to PPM/ELRS, not Rx_ESP.)

Examples:
  sim/tools/msp_rc.py --arm --duration 5
  sim/tools/msp_rc.py --arm --throttle 1500 --duration 10
"""
import argparse
import socket
import struct
import sys
import time

MSP_RC = 105
MSP_SET_RAW_RC = 200


def msp_frame(cmd: int, payload: bytes = b"") -> bytes:
    size = len(payload)
    checksum = size ^ cmd
    for b in payload:
        checksum ^= b
    return b"$M<" + bytes([size, cmd]) + payload + bytes([checksum])


class MspReader:
    """Incremental parser for MSP v1 replies ($M>)."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data: bytes):
        self.buf += data
        out = []
        while True:
            start = self.buf.find(b"$M")
            if start < 0 or len(self.buf) - start < 5:
                break
            size, cmd = self.buf[start + 3], self.buf[start + 4]
            end = start + 5 + size + 1
            if len(self.buf) < end:
                break
            direction = self.buf[start + 2:start + 3]
            payload = bytes(self.buf[start + 5:start + 5 + size])
            checksum = size ^ cmd
            for b in payload:
                checksum ^= b
            if direction == b">" and checksum == self.buf[end - 1]:
                out.append((cmd, payload))
            del self.buf[:end]
        return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=5761)
    ap.add_argument("--duration", type=float, default=5.0, help="seconds to stream RC")
    ap.add_argument("--throttle", type=int, default=1000)
    ap.add_argument("--arm", action="store_true", help="hold the ARM channel (AUX4) active")
    ap.add_argument("--althold", action="store_true", help="enable altitude hold (AUX3)")
    ap.add_argument("--dev", action="store_true", help="enable Developer Mode (AUX2)")
    ap.add_argument("--rate", type=float, default=50.0, help="RC frame rate, Hz")
    args = ap.parse_args()

    sock = socket.create_connection((args.host, args.port), timeout=5)
    sock.setblocking(False)
    reader = MspReader()

    period = 1.0 / args.rate
    t_end = time.monotonic() + args.duration
    next_query = 0.0
    last_rc = None

    while time.monotonic() < t_end:
        aux1 = 1800
        aux2 = 1500 if args.dev else 1000
        aux3 = 1500 if args.althold else 1000
        aux4 = 1500 if args.arm else 1000
        channels = [1500, 1500, args.throttle, 1500, aux1, aux2, aux3, aux4]
        sock.sendall(msp_frame(MSP_SET_RAW_RC, struct.pack("<8H", *channels)))

        now = time.monotonic()
        if now >= next_query:
            sock.sendall(msp_frame(MSP_RC))
            next_query = now + 0.5

        try:
            data = sock.recv(4096)
            if not data:
                print("connection closed by SITL", file=sys.stderr)
                return 1
            for cmd, payload in reader.feed(data):
                if cmd == MSP_RC:
                    n = len(payload) // 2
                    last_rc = struct.unpack("<%dH" % n, payload)
                    print("MSP_RC:", " ".join(str(v) for v in last_rc[:8]))
        except BlockingIOError:
            pass

        time.sleep(period)

    if last_rc is None:
        print("no MSP_RC reply received", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())

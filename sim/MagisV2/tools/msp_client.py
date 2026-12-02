#!/usr/bin/env python3
"""Small blocking MSP v1 client used by the SITL test tools."""
import socket
import struct
import time

MSP_STATUS = 101
MSP_RAW_IMU = 102
MSP_RC = 105
MSP_ATTITUDE = 108
MSP_ALTITUDE = 109
MSP_ANALOG = 110
MSP_SET_RAW_RC = 200
MSP_SET_COMMAND = 217

CMD_TAKE_OFF = 1
CMD_LAND = 2


def frame(cmd, payload=b""):
    size = len(payload)
    checksum = size ^ cmd
    for b in payload:
        checksum ^= b
    return b"$M<" + bytes([size, cmd]) + payload + bytes([checksum])


class MspClient:
    def __init__(self, host="127.0.0.1", port=5761, timeout=10.0):
        deadline = time.monotonic() + timeout
        while True:
            try:
                self.sock = socket.create_connection((host, port), timeout=2)
                break
            except OSError:
                if time.monotonic() > deadline:
                    raise
                time.sleep(0.2)
        self.sock.settimeout(2.0)
        self.buf = bytearray()

    def close(self):
        self.sock.close()

    def send(self, cmd, payload=b""):
        self.sock.sendall(frame(cmd, payload))

    def _read_reply(self, want):
        while True:
            start = self.buf.find(b"$M")
            if start >= 0 and len(self.buf) - start >= 6:
                size, cmd = self.buf[start + 3], self.buf[start + 4]
                end = start + 6 + size
                if len(self.buf) >= end:
                    payload = bytes(self.buf[start + 5:start + 5 + size])
                    ok = self.buf[start + 2:start + 3] == b">"
                    del self.buf[:end]
                    if ok and cmd == want:
                        return payload
                    continue
            self.buf += self.sock.recv(4096)

    def request(self, cmd):
        self.send(cmd)
        return self._read_reply(cmd)

    def set_rc(self, roll=1500, pitch=1500, throttle=1000, yaw=1500, aux=(1800, 1000, 1000, 1000)):
        self.send(MSP_SET_RAW_RC, struct.pack("<8H", roll, pitch, throttle, yaw, *aux))

    def attitude(self):
        """roll deg (+ right down), pitch deg (+ nose down), heading deg."""
        r, p, h = struct.unpack("<hhh", self.request(MSP_ATTITUDE))
        return r / 10.0, p / 10.0, h

    def altitude(self):
        """estimated altitude m, vario m/s."""
        alt, vario = struct.unpack("<ih", self.request(MSP_ALTITUDE)[:6])
        return alt / 100.0, vario / 100.0

    def raw_imu(self):
        return struct.unpack("<9h", self.request(MSP_RAW_IMU))

    def command(self, cmd):
        self.send(MSP_SET_COMMAND, struct.pack("<H", cmd))

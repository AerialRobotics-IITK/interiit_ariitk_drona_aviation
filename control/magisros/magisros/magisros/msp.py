"""MSP v1 protocol: command ids used by MagisV2 / Pluto, framing and parsing."""
import struct

MSP_FC_VERSION = 3
MSP_STATUS = 101
MSP_RAW_IMU = 102
MSP_RC = 105
MSP_ATTITUDE = 108
MSP_ALTITUDE = 109
MSP_ANALOG = 110
MSP_BOXIDS = 119
MSP_SET_RAW_RC = 200
MSP_ACC_CALIBRATION = 205
MSP_MAG_CALIBRATION = 206
MSP_SET_COMMAND = 217
MSP_SET_ACC_TRIM = 239
MSP_ACC_TRIM = 240
MSP_EEPROM_WRITE = 250

# MSP_SET_COMMAND values (command/command.h)
CMD_NONE = 0
CMD_TAKE_OFF = 1    # NEVER SENT by magisros: it can arm the FCU outside the arm latch (node.compute_rc interlock).
                    # Take-off is the guided climb in node.request_takeoff.
CMD_LAND = 2

# Box permanent ids (io/serial_msp.cpp boxes[])
BOX_NAMES = {
    0: "ARM", 1: "ANGLE", 2: "HORIZON", 3: "BARO", 4: "VARIO", 5: "MAG", 6: "HEADFREE",
    7: "HEADADJ", 8: "CAMSTAB", 9: "CAMTRIG", 10: "GPSHOME", 11: "GPSHOLD", 12: "PASSTHRU",
    13: "BEEPERON", 14: "LEDMAX", 15: "LEDLOW", 16: "LLIGHTS", 17: "CALIB", 18: "GOVERNOR",
    19: "OSD", 20: "TELEMETRY", 21: "GTUNE", 22: "SONAR", 26: "BLACKBOX", 27: "FAILSAFE",
}

# flightIndicatorFlag bits in MSP_STATUS (config/runtime_config.h FlightStatus_e)
FSI_ACCEL_GYRO_CALIBRATION = 0
FSI_MAG_CALIBRATION = 1
FSI_CRASH = 2
FSI_LOW_BATTERY = 3
FSI_LOW_BATTERY_IN_FLIGHT = 4
FSI_SIGNAL_LOSS = 5
FSI_NOT_OK_TO_ARM = 6
FSI_OK_TO_ARM = 7
FSI_ARMED = 8


def encode(cmd, payload=b""):
    size = len(payload)
    checksum = size ^ cmd
    for b in payload:
        checksum ^= b
    return b"$M<" + bytes([size, cmd]) + bytes(payload) + bytes([checksum & 0xFF])


def encode_rc(channels):
    """MSP_SET_RAW_RC, transmitter order: roll, pitch, throttle, yaw, aux1..aux4."""
    return encode(MSP_SET_RAW_RC, struct.pack("<8H", *[int(c) for c in channels]))


class Parser:
    """Incremental MSP v1 reply parser. feed() returns [(cmd, payload, error)]."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        self.buf += data
        frames = []
        while True:
            start = self.buf.find(b"$M")
            if start < 0:
                del self.buf[:-1]
                break
            if start:
                del self.buf[:start]
            if len(self.buf) < 6:
                break
            direction = self.buf[2]
            if direction not in (ord(">"), ord("!")):
                del self.buf[:2]
                continue
            size, cmd = self.buf[3], self.buf[4]
            end = 6 + size
            if len(self.buf) < end:
                break
            payload = bytes(self.buf[5:5 + size])
            checksum = size ^ cmd
            for b in payload:
                checksum ^= b
            if checksum == self.buf[end - 1]:
                frames.append((cmd, payload, direction == ord("!")))
            del self.buf[:end]
        return frames

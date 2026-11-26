"""Packet formats: the 2-body packet, the older sizes, pose-only."""
import math
import os
import struct
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from magis_mocap_udp.protocol import decode, encode_two_body  # noqa: E402

BODY1 = [100.5, 1, 2, 3, 0, 0, 0, 1, 100.5, 0.1, 0.2, 0.3, 0, 0, 0.5]
BODY2 = [100.6, 4, 5, 6, 0, 0, 1, 0, 100.6, 0, 0, 0, 0, 0, 0]


def test_lab_two_body():
    name, seq, b = decode(struct.pack("!I30d", 9, *(BODY1 + BODY2)))      # what the lab sender sends (244 B)
    assert name == "lab 2-body" and seq == 9
    assert b[0]["p"] == (1, 2, 3) and b[0]["stamp"] == 100.5 and b[0]["w"] == (0, 0, 0.5)
    assert b[1]["p"] == (4, 5, 6)


def test_lab_three_body():
    nan = float("nan")
    name, seq, b = decode(struct.pack("!I45d", 4, *([nan] * 15 + BODY2 + BODY1)))   # 364 B, as seen from the lab PC
    assert name == "lab 3-body" and seq == 4 and len(b) == 3
    assert b[0] is None and b[1]["p"] == (4, 5, 6) and b[2]["p"] == (1, 2, 3)


def test_legacy_and_one_body():
    assert decode(struct.pack("30d", *(BODY1 + BODY2)))[0] == "lab 2-body legacy"
    name, seq, b = decode(struct.pack("!I15d", 3, *BODY1))
    assert name == "lab 1-body" and len(b) == 1 and b[0]["p"] == (1, 2, 3)
    assert decode(struct.pack("15d", *BODY1))[2][0]["p"] == (1, 2, 3)


def test_pose_only_old_sender():
    name, seq, b = decode(struct.pack("!I8d", 5, 7.0, 1, 2, 3, 0, 0, 0, 1))
    assert name == "pose-only" and b[0]["p"] == (1, 2, 3) and b[0]["stamp"] == 7.0


def test_our_sender_missing_body2_is_none():
    nan = float("nan")
    pkt = struct.pack("!I30d", 1, *(BODY1 + [nan] * 15))
    _, _, b = decode(pkt)
    assert b[0] is not None and b[1] is None
    b1 = dict(stamp=1.0, p=(1, 2, 3), q=(0, 0, 0, 1))
    _, _, b = decode(encode_two_body(2, [b1]))
    assert b[0]["p"] == (1, 2, 3) and b[1] is None


def test_unknown_and_zero_quaternion():
    assert decode(b"x" * 50) == (None, None, [])
    zero_q = BODY1[:4] + [0, 0, 0, 0] + BODY1[8:]                         # lab receiver default (never received)
    assert decode(struct.pack("!I15d", 1, *zero_q))[2] == [None]


def test_six_body_packet_swarm():
    nan = float("nan")
    blocks = []
    for k in range(6):
        blocks += [1.0 + k, 0.1 * k, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 1.0 + k, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0] if k != 2 else [nan] * 15
    data = struct.pack("!I90d", 9, *blocks)
    assert len(data) == 724
    name, seq, b = decode(data)
    assert name == "lab 6-body" and seq == 9 and len(b) == 6 and b[2] is None and abs(b[5]["p"][0] - 0.5) < 1e-9

"""The pole camera's UDP frames (no ROS needed): packet format, reassembly, loss accounting, and a real UDP loopback."""
import errno
import random
import socket
import struct
import time

import pytest

from camera_driver.udp_frames import HEADER, MAGIC, PAYLOAD, FrameAssembler, UdpFrameReceiver


def jpeg(n, seed=0):
    rnd = random.Random(seed)
    return b"\xff\xd8\xff" + bytes(rnd.randrange(256) for _ in range(n)) + b"\xff\xd9"


def packets(frame_no, data, stamp=1000.0, w=1920, h=1080):
    chunks = [data[i:i + PAYLOAD] for i in range(0, len(data), PAYLOAD)]
    return [HEADER.pack(MAGIC, frame_no, stamp, i, len(chunks), w, h, len(data)) + c for i, c in enumerate(chunks)]


def feed_all(asm, pkts):
    return [f for f in (asm.feed(p) for p in pkts) if f is not None]


def test_header_is_the_28_byte_big_endian_format_of_the_jetson():
    assert HEADER.size == 28 and HEADER.format == "!4sIdHHHHI"
    raw = bytes.fromhex("50 43 41 4d 00 00 82 1c 41 da c3 07 2e c2 81 4a 00 01 00 e3 07 80 04 38 00 04 d6 94".replace(" ", ""))
    magic, frame, stamp, idx, count, w, h, size = HEADER.unpack(raw)            # the first packets captured from the real Jetson
    assert (magic, frame, idx, count, w, h, size) == (b"PCAM", 33308, 1, 227, 1920, 1080, 317076)
    assert 1.79e9 < stamp < 1.80e9                                              # unix seconds


def test_frames_in_order_are_returned_untouched():
    asm = FrameAssembler()
    frames = [jpeg(5000 + 700 * i, i) for i in range(3)]
    got = []
    for i, f in enumerate(frames):
        got += feed_all(asm, packets(10 + i, f, stamp=1000.0 + i))
    assert [g.jpeg for g in got] == frames
    assert [g.frame for g in got] == [10, 11, 12] and got[1].stamp == 1001.0 and (got[0].width, got[0].height) == (1920, 1080)
    assert (asm.frames_ok, asm.frames_lost, asm.packets_bad) == (3, 0, 0)


def test_reordered_and_duplicated_packets_still_make_the_frame():
    asm = FrameAssembler()
    f = jpeg(9000)
    p = packets(1, f)
    random.Random(3).shuffle(p)
    p.insert(2, p[0])                                                            # a duplicate
    got = feed_all(asm, p)
    assert len(got) == 1 and got[0].jpeg == f and asm.frames_lost == 0


def test_a_lost_packet_loses_that_frame_only_and_it_is_counted():
    asm = FrameAssembler()
    f0, f1, f2 = jpeg(6000, 1), jpeg(6000, 2), jpeg(6000, 3)
    p1 = packets(1, f1)
    del p1[2]                                                                    # one packet of frame 1 never arrives
    got = feed_all(asm, packets(0, f0) + p1 + packets(2, f2))
    assert [g.jpeg for g in got] == [f0, f2]
    assert asm.frames_ok == 2 and asm.frames_lost == 1


def test_a_whole_lost_frame_is_counted_by_its_number():
    asm = FrameAssembler()
    got = feed_all(asm, packets(5, jpeg(3000)) + packets(8, jpeg(3000)))        # frames 6 and 7 never arrived
    assert len(got) == 2 and asm.frames_lost == 2


def test_late_packets_of_a_given_up_frame_are_ignored_and_a_sender_restart_is_accepted():
    asm = FrameAssembler()
    old = packets(3, jpeg(4000))
    feed_all(asm, packets(4, jpeg(4000)))
    assert feed_all(asm, old) == []                                              # frame 3 is older than the last one given out
    got = feed_all(asm, packets(1, jpeg(4000)) + [])                              # still "late" (within 1000): ignored
    assert got == []
    asm2 = FrameAssembler()
    feed_all(asm2, packets(500000, jpeg(2000)))
    assert len(feed_all(asm2, packets(2, jpeg(2000)))) == 1                      # the Jetson rebooted: numbers start again


def test_garbage_and_wrong_sizes_are_counted_not_raised():
    asm = FrameAssembler()
    assert asm.feed(b"hello") is None
    assert asm.feed(b"XXXX" + bytes(40)) is None
    bad = packets(1, jpeg(3000))
    bad[0] = bad[0][:HEADER.size - 4] + struct.pack("!I", 12345) + bad[0][HEADER.size:]      # header says another total size
    assert feed_all(asm, bad) == []
    assert asm.packets_bad == 3 and asm.frames_ok == 0


def free_udp_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def send(port, pkts, pause=0.0):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    for p in pkts:
        s.sendto(p, ("127.0.0.1", port))
        if pause:
            time.sleep(pause)
    s.close()


def wait(cond, t=3.0):
    end = time.time() + t
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False


def test_receiver_gets_frames_over_a_real_udp_socket():
    port, got, states = free_udp_port(), [], []
    rx = UdpFrameReceiver("127.0.0.1", port, got.append, host="127.0.0.1", rcvbuf_mb=4, on_state=states.append).open().start()
    try:
        frames = [jpeg(20000, i) for i in range(3)]
        for i, f in enumerate(frames):
            send(port, packets(i, f), pause=0.0005)
        assert wait(lambda: len(got) == 3)
        assert [g.jpeg for g in got] == frames and rx.packets > 40
    finally:
        rx.stop()


def test_packets_from_another_source_address_are_ignored():
    port, got = free_udp_port(), []
    rx = UdpFrameReceiver("127.0.0.1", port, got.append, host="10.9.9.9", rcvbuf_mb=1).open().start()
    try:
        send(port, packets(0, jpeg(5000)))
        assert wait(lambda: rx.foreign > 0)
        time.sleep(0.1)
        assert got == [] and rx.packets == 0
    finally:
        rx.stop()


def test_a_second_receiver_on_the_same_port_gets_a_readable_error():
    port = free_udp_port()
    first = UdpFrameReceiver("127.0.0.1", port, lambda f: None, rcvbuf_mb=1).open()
    try:
        with pytest.raises(OSError, match="already in use"):
            UdpFrameReceiver("127.0.0.1", port, lambda f: None, rcvbuf_mb=1).open()
    finally:
        first._sock.close()

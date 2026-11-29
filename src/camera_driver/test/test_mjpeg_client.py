"""The Jetson MJPEG receiver (no ROS needed): frames are cut out byte-identical, and it reconnects by itself."""
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import pytest

from camera_driver.mjpeg_client import JpegSplitter, MjpegClient, jpeg_size


def jpeg(w=64, h=48, seed=0, exif=False):
    img = np.random.default_rng(seed).integers(0, 255, (h, w, 3), dtype=np.uint8)
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 90])
    data = buf.tobytes()
    if exif:                                           # an APP1 segment that contains a whole tiny JPEG (a thumbnail)
        thumb = cv2.imencode(".jpg", img[:8, :8])[1].tobytes()
        seg = b"Exif\0\0" + thumb
        data = data[:2] + b"\xff\xe1" + (len(seg) + 2).to_bytes(2, "big") + seg + data[2:]
    return data


def multipart(frames, with_length=True):
    out = b""
    for f in frames:
        out += b"--frame\r\nContent-Type: image/jpeg\r\n" + (b"Content-Length: %d\r\n" % len(f) if with_length else b"") + b"\r\n" + f + b"\r\n"
    return out


def test_splitter_returns_the_frames_untouched_for_any_chunking():
    frames = [jpeg(seed=i) for i in range(4)]
    stream = multipart(frames)
    for chunk in (1, 7, 1000, len(stream)):
        sp, got = JpegSplitter(), []
        for i in range(0, len(stream), chunk):
            got += sp.feed(stream[i:i + chunk])
        assert got == frames, "chunk %d" % chunk


def test_splitter_does_not_cut_a_frame_at_an_exif_thumbnail():
    frames = [jpeg(seed=1, exif=True), jpeg(seed=2)]
    sp = JpegSplitter()
    assert sp.feed(multipart(frames, with_length=False)) == frames


def test_jpeg_size_is_read_from_the_header():
    assert jpeg_size(jpeg(64, 48)) == (64, 48)
    assert jpeg_size(jpeg(200, 100, exif=True)) == (200, 100)
    assert jpeg_size(b"not a jpeg at all") is None


class Fake:
    """A fake Jetson: / is a page, /stream is MJPEG, /bad is not a stream."""

    def __init__(self, port, frames):
        self.frames, self.port, self.server = frames, port, None
        self.down = threading.Event()

    def start(self):
        frames, down = self.frames, self.down

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                if self.path != "/stream":
                    body = b"<html></html>"
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                try:
                    i = 0
                    while not down.is_set():                      # stop(): the open connections are closed too
                        self.wfile.write(multipart([frames[i % len(frames)]]))
                        i += 1
                        time.sleep(0.01)
                except (BrokenPipeError, ConnectionResetError):
                    return

        self.server = ThreadingHTTPServer(("127.0.0.1", self.port), H)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        return self

    def stop(self):
        self.down.set()
        self.server.shutdown()
        self.server.server_close()


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def wait(cond, t=5.0):
    end = time.time() + t
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.02)
    return False


def test_client_receives_frames_and_reconnects_after_the_server_restarts():
    frames = [jpeg(seed=i) for i in range(3)]
    port = free_port()
    fake = Fake(port, frames).start()
    got, states = [], []
    c = MjpegClient("127.0.0.1", port, "/stream", got.append, timeout_s=1.0, retry_s=0.1, on_state=states.append).start()
    try:
        assert wait(lambda: len(got) >= 5)
        assert all(f in frames for f in got)
        n = len(got)
        fake.stop()                                          # the Jetson goes away
        assert wait(lambda: not c.connected)
        time.sleep(0.3)
        fake = Fake(port, frames).start()                    # ... and comes back
        assert wait(lambda: len(got) > n + 3), "no frames after the restart"
        assert c.reconnects >= 1
        assert any("lost" in s for s in states) and sum("connected" in s and "lost" not in s for s in states) >= 2
    finally:
        c.stop()
        fake.stop()


def test_client_waits_when_nothing_is_there_and_says_so_once():
    port = free_port()                                       # nobody listens
    states = []
    c = MjpegClient("127.0.0.1", port, "/stream", lambda j: None, timeout_s=0.5, retry_s=0.05, on_state=states.append).start()
    try:
        time.sleep(0.5)
        assert not c.connected and c.frames == 0
        assert len([s for s in states if "lost" in s]) == 1
    finally:
        c.stop()


def test_a_page_that_is_not_a_stream_is_refused():
    port = free_port()
    fake = Fake(port, [jpeg()]).start()
    states = []
    c = MjpegClient("127.0.0.1", port, "/bad", lambda j: None, timeout_s=0.5, retry_s=0.05, on_state=states.append).start()
    try:
        assert wait(lambda: any("not a video stream" in s for s in states))
        assert c.frames == 0
    finally:
        c.stop()
        fake.stop()

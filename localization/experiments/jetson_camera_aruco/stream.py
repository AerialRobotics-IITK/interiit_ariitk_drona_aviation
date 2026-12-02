"""Frame source for the Jetson camera that is served over HTTP on the USB data cable (default http://192.168.55.1:8080/).

  udp:5600   (or udp://host:port)   the Jetson pole camera: greyscale 1080p JPEG frames in UDP packets over Ethernet (the real camera;
                                     the Jetson 192.168.10.2 sends to this PC 192.168.10.1:5600). Receiver = localization/camera_driver/camera_driver/udp_frames.py.
                                     Only ONE program can receive it: stop `make camera` / pole_viewer.py first.
  http://...                         the earlier HTTP test server, the format of which is found out and printed:

  1. the url itself through cv2.VideoCapture (MJPEG / RTSP / anything ffmpeg reads);
  2. otherwise the url is fetched by hand:
       multipart/x-mixed-replace  -> an MJPEG stream, the JPEG frames are cut out of the byte stream;
       image/jpeg                 -> a snapshot url, polled;
       text/html                  -> a page: the <img>/<video>/<source> src in it is tried (and a few usual paths);
  3. a clear error that says what is wrong (nothing listening, wrong path, ...).

A reader thread always keeps only the NEWEST frame, so a slow detector never builds up a delay.

    src = open_stream("http://192.168.55.1:8080/")
    frame = src.read()          # BGR ndarray, or None until the first frame arrived
    src.close()
"""
import os
import re
import socket
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request

import cv2
import numpy as np

# the ROS-free packet receiver of the repo's camera driver (one implementation of the Jetson's UDP format)
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "camera_driver"))

USUAL_PATHS = ["video", "stream", "stream.mjpg", "video_feed", "mjpeg", "?action=stream", "video.mjpg", "cam.mjpg", "live"]
HEADERS = {"User-Agent": "jetson-camera-aruco/1.0"}


class StreamError(RuntimeError):
    pass


class FrameSource:
    """Base: a thread calls self._run(); subclasses fill self._frame through self._put()."""

    kind = "?"

    def __init__(self, url):
        self.url = url
        self._frame = None
        self._seq = 0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self.error = None
        self.t_first = None
        self.n = 0

    def _put(self, frame):
        with self._lock:
            self._frame = frame
            self._seq += 1
            self.n += 1
            if self.t_first is None:
                self.t_first = time.time()

    def start(self):
        self._thread = threading.Thread(target=self._guard, daemon=True)
        self._thread.start()
        return self

    def _guard(self):
        try:
            self._run()
        except Exception as e:  # noqa: BLE001 - reported to the caller through .error
            self.error = e

    def read(self, last_seq=None, timeout=0.0):
        """Newest frame as (frame, seq); with last_seq: wait up to `timeout` s for a frame newer than that."""
        t_end = time.time() + timeout
        while True:
            with self._lock:
                if self._frame is not None and (last_seq is None or self._seq != last_seq):
                    return self._frame, self._seq
            if time.time() >= t_end or self._stop.is_set():
                return None, last_seq
            time.sleep(0.003)

    def fps(self):
        if not self.t_first or self.n < 2:
            return 0.0
        return (self.n - 1) / max(1e-6, time.time() - self.t_first)

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def _run(self):
        raise NotImplementedError


class CvSource(FrameSource):
    kind = "cv2.VideoCapture"

    def __init__(self, url, cap):
        super().__init__(url)
        self.cap = cap

    def _run(self):
        while not self._stop.is_set():
            ok, frame = self.cap.read()
            if not ok:
                time.sleep(0.01)
                continue
            self._put(frame)
        self.cap.release()


class MjpegSource(FrameSource):
    """multipart/x-mixed-replace (or any raw MJPEG byte stream): JPEGs are cut out between FFD8 and FFD9."""

    kind = "MJPEG over HTTP"

    def __init__(self, url, resp):
        super().__init__(url)
        self.resp = resp

    def _run(self):
        buf = b""
        while not self._stop.is_set():
            chunk = self.resp.read(4096)
            if not chunk:
                raise StreamError("the server closed the stream")
            buf += chunk
            while True:
                a = buf.find(b"\xff\xd8")
                if a < 0:
                    buf = buf[-2:]
                    break
                b = buf.find(b"\xff\xd9", a + 2)
                if b < 0:
                    buf = buf[a:]
                    break
                jpg, buf = buf[a:b + 2], buf[b + 2:]
                frame = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
                if frame is not None:
                    self._put(frame)
        self.resp.close()


class SnapshotSource(FrameSource):
    kind = "JPEG snapshots (polled)"

    def _run(self):
        while not self._stop.is_set():
            with urllib.request.urlopen(urllib.request.Request(self.url, headers=HEADERS), timeout=3) as r:
                data = r.read()
            frame = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
            if frame is not None:
                self._put(frame)


class UdpSource(FrameSource):
    """The Jetson pole camera: UDP frames (camera_driver.udp_frames). The JPEG of each frame is decoded to BGR here."""

    kind = "UDP frames from the Jetson pole camera"

    def __init__(self, url, port, bind="0.0.0.0", host=""):
        super().__init__(url)
        from camera_driver.udp_frames import UdpFrameReceiver
        self.rx = UdpFrameReceiver(bind, port, self._on_frame, host=host, rcvbuf_mb=16, on_state=lambda text: print("  " + text))
        self.rx.open()                                  # OSError when the port is taken

    def _on_frame(self, fr):
        img = cv2.imdecode(np.frombuffer(fr.jpeg, np.uint8), cv2.IMREAD_COLOR)
        if img is not None:
            self._put(img)

    def _run(self):
        self.rx.start()
        self._stop.wait()
        self.rx.stop()


def _parse_udp(url):
    """udp:5600 | udp://5600 | udp://192.168.10.2:5600 | udp://0.0.0.0:5600 -> (host filter, port)"""
    rest = url[4:].lstrip("/")
    host, _, port = rest.rpartition(":")
    return ("" if host in ("", "0.0.0.0") else host), int(port or rest)


# ------------------------------------------------------------------------------------------------------
def _describe_refusal(url, err):
    p = urllib.parse.urlparse(url)
    host, port = p.hostname, p.port or 80
    lines = ["cannot reach %s (%s)" % (url, err)]
    try:
        socket.create_connection((host, 22), timeout=1.0).close()
        lines.append("  the host %s answers (port 22 is open) but nothing listens on port %d: is the stream server running on the Jetson?" % (host, port))
    except OSError:
        lines.append("  the host %s does not answer: is the data cable connected and the laptop interface up (ip -br addr, 192.168.55.x)?" % host)
    return "\n".join(lines)


def _try_cv(url, wait=4.0):
    cap = cv2.VideoCapture(url)
    if not cap.isOpened():
        cap.release()
        return None
    t_end = time.time() + wait
    while time.time() < t_end:
        ok, frame = cap.read()
        if ok and frame is not None:
            return cap
        time.sleep(0.05)
    cap.release()
    return None


def _open_http(url, log):
    """-> a started FrameSource or None; raises StreamError when the server is unreachable."""
    try:
        resp = urllib.request.urlopen(urllib.request.Request(url, headers=HEADERS), timeout=4)
    except urllib.error.HTTPError as e:
        log("  %s -> HTTP %d" % (url, e.code))
        return None
    except (urllib.error.URLError, OSError) as e:
        raise StreamError(_describe_refusal(url, getattr(e, "reason", e)))
    ctype = (resp.headers.get("Content-Type") or "").lower()
    log("  %s -> HTTP %d, Content-Type: %s" % (url, resp.status, ctype or "?"))
    if "multipart" in ctype or "mjpeg" in ctype or "mjpg" in ctype:
        return MjpegSource(url, resp).start()
    if ctype.startswith("image/"):
        resp.close()
        return SnapshotSource(url).start()
    if "html" in ctype or not ctype:
        html = resp.read(200000).decode("utf-8", "replace")
        resp.close()
        found = re.findall(r"""<(?:img|video|source|iframe)[^>]+src\s*=\s*["']([^"']+)["']""", html, re.I)
        found += re.findall(r"""["']((?:https?:)?/[^"' ]*(?:stream|video|mjpe?g|action=)[^"' ]*)["']""", html, re.I)
        cands = []
        for f in found:
            u = urllib.parse.urljoin(url, f)
            if u not in cands and u.rstrip("/") != url.rstrip("/"):
                cands.append(u)
        for path in USUAL_PATHS:
            u = urllib.parse.urljoin(url if url.endswith("/") else url + "/", path)
            if u not in cands:
                cands.append(u)
        log("  the url is a web page; candidate frame urls: %s" % (", ".join(cands[:6]) + (" ..." if len(cands) > 6 else "")))
        for u in cands:
            src = _open_candidate(u, log)
            if src is not None:
                return src
        log("  no frame url found in the page; first 300 characters of it:\n    %s" % re.sub(r"\s+", " ", html[:300]))
        return None
    resp.close()
    return None


def _open_candidate(u, log):
    try:
        resp = urllib.request.urlopen(urllib.request.Request(u, headers=HEADERS), timeout=3)
    except (urllib.error.URLError, OSError):
        return None
    ctype = (resp.headers.get("Content-Type") or "").lower()
    if "multipart" in ctype or "mjpeg" in ctype or "mjpg" in ctype:
        log("  frame url: %s (%s)" % (u, ctype))
        return MjpegSource(u, resp).start()
    if ctype.startswith("image/"):
        resp.close()
        log("  frame url: %s (%s, snapshots)" % (u, ctype))
        return SnapshotSource(u).start()
    resp.close()
    return None


def open_stream(url, log=print, first_frame_timeout=8.0):
    """Open the stream and wait for the first frame. Raises StreamError with a readable message."""
    log("opening %s" % url)
    src = None
    if url.lower().startswith("udp:"):
        try:
            host, port = _parse_udp(url)
            src = UdpSource(url, port, host=host).start()
        except (OSError, ValueError) as e:
            raise StreamError(str(e))
        frame, _ = src.read(timeout=first_frame_timeout)
        if frame is None:
            src.close()
            raise StreamError("no frames on UDP %d within %.0f s: is the Jetson powered (about 40 s to boot) and the cable connected? ping 192.168.10.2; "
                              "this PC needs 192.168.10.1/24 on the Ethernet port; sudo ufw allow %d/udp; and no other program (make camera, pole_viewer.py) "
                              "may hold the port" % (port, first_frame_timeout, port))
        h, w = frame.shape[:2]
        log("stream ok: %s, %dx%d" % (src.kind, w, h))
        return src
    if url.lower().startswith(("http://", "https://")):
        src = _open_http(url, log)               # first by hand: it says what the server sends, and a page is not a video for cv2
    if src is None:
        cap = _try_cv(url)
        if cap is not None:
            src = CvSource(url, cap).start()
    if src is None:
        raise StreamError("%s answers, but no video stream was found there. Open it in a browser, find the frame url "
                          "(right click on the picture -> copy image address) and pass it as url=..." % url)
    frame, _ = src.read(timeout=first_frame_timeout)
    if frame is None:
        err = src.error
        src.close()
        raise StreamError("connected (%s) but no frame arrived within %.0f s%s" % (src.kind, first_frame_timeout, (": %s" % err) if err else ""))
    h, w = frame.shape[:2]
    log("stream ok: %s, %s, %dx%d" % (src.url, src.kind, w, h))
    return src

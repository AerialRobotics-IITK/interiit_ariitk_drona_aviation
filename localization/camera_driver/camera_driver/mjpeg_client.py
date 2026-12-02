"""MJPEG-over-HTTP client for the Jetson camera (no ROS imports, so it is unit tested without ROS).

  JpegSplitter     bytes of a multipart/x-mixed-replace (or raw MJPEG) stream in -> complete JPEG frames out, bytes untouched
  jpeg_size(jpg)   (width, height) from the JPEG header, no decoding
  MjpegClient      a thread that GETs http://host:port/path, feeds the splitter, calls on_frame(jpeg_bytes) for every frame, and
                   RECONNECTS by itself when the stream stops (Jetson rebooted, cable replugged, server restarted)

The frames are found from the JPEG structure itself (SOI, the length-prefixed segments up to SOS, then the entropy data up to EOI),
not from the multipart headers, so it does not depend on the server's boundary / Content-Length headers and an EXIF thumbnail
inside a frame cannot cut it short.
"""
import http.client
import threading
import time


class JpegSplitter:
    """feed(bytes) -> list of complete JPEG frames. Bytes before a frame (multipart headers) are skipped."""

    def __init__(self):
        self.buf = bytearray()
        self._scan_from = None          # None: not inside a frame's entropy data; else where the EOI search resumes

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            if self._scan_from is None:
                start = self.buf.find(b"\xff\xd8\xff")
                if start < 0:
                    del self.buf[:max(0, len(self.buf) - 2)]       # keep a possible partial marker
                    return out
                if start:
                    del self.buf[:start]
                pos = self._skip_segments()
                if pos is None:
                    return out                                      # the header is not complete yet
                self._scan_from = pos
            end = self.buf.find(b"\xff\xd9", self._scan_from)
            if end < 0:
                self._scan_from = max(self._scan_from, len(self.buf) - 1)
                return out
            out.append(bytes(self.buf[:end + 2]))
            del self.buf[:end + 2]
            self._scan_from = None

    def _skip_segments(self):
        """Offset of the entropy data (just after the SOS header) of the frame at the start of buf, None if incomplete."""
        b, i = self.buf, 2
        while True:
            if i + 4 > len(b):
                return None
            if b[i] != 0xFF:                                       # not a marker: damaged frame, search from here
                return i
            m = b[i + 1]
            if m == 0xFF:                                          # fill byte
                i += 1
                continue
            if m in (0x01,) or 0xD0 <= m <= 0xD8:                  # markers without a length
                i += 2
                continue
            seg = (b[i + 2] << 8) | b[i + 3]
            i += 2 + seg
            if m == 0xDA:                                          # SOS: entropy data follows
                return i


def jpeg_size(jpg):
    """(width, height) of a JPEG from its SOF segment, or None."""
    i, n = 2, len(jpg)
    while i + 9 < n:
        if jpg[i] != 0xFF:
            return None
        m = jpg[i + 1]
        if m == 0xFF:
            i += 1
            continue
        if m in (0x01,) or 0xD0 <= m <= 0xD8:
            i += 2
            continue
        if 0xC0 <= m <= 0xCF and m not in (0xC4, 0xC8, 0xCC):    # SOF0..SOF15 (not DHT, JPG, DAC)
            return (jpg[i + 7] << 8) | jpg[i + 8], (jpg[i + 5] << 8) | jpg[i + 6]
        i += 2 + ((jpg[i + 2] << 8) | jpg[i + 3])
    return None


class MjpegClient:
    """on_frame(jpeg_bytes) is called from the client's thread for every frame. on_state(text) reports connect / loss."""

    def __init__(self, host, port, path, on_frame, timeout_s=3.0, retry_s=1.0, on_state=None):
        self.host, self.port = host, int(port)
        self.path = path if path.startswith("/") else "/" + path
        self.on_frame = on_frame
        self.timeout_s, self.retry_s = float(timeout_s), float(retry_s)
        self.on_state = on_state or (lambda text: None)
        self.connected = False
        self.reconnects = 0
        self.frames = 0
        self.last_error = ""
        self._ever_connected = False
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    @property
    def url(self):
        return "http://%s:%d%s" % (self.host, self.port, self.path)

    def start(self):
        self._thread.start()
        return self

    def stop(self):
        self._stop.set()
        self._thread.join(timeout=self.timeout_s + 1.0)

    def _run(self):
        while not self._stop.is_set():
            try:
                self._session()
            except Exception as e:  # noqa: BLE001 - every failure means: wait, reconnect
                self.connected = False
                msg = "%s: %s" % (type(e).__name__, e)
                if msg != self.last_error:                          # say it once per kind of failure, not every retry
                    self.on_state("stream lost / not reachable (%s), retrying every %.1f s" % (msg, self.retry_s))
                self.last_error = msg
                self._stop.wait(self.retry_s)

    def _session(self):
        conn = http.client.HTTPConnection(self.host, self.port, timeout=self.timeout_s)
        try:
            conn.request("GET", self.path, headers={"User-Agent": "magis-camera-driver", "Connection": "close"})
            resp = conn.getresponse()
            if resp.status != 200:
                raise RuntimeError("HTTP %d %s" % (resp.status, resp.reason))
            ctype = (resp.getheader("Content-Type") or "").lower()
            if "multipart" not in ctype and "mjpeg" not in ctype and "mjpg" not in ctype and "jpeg" not in ctype:
                raise RuntimeError("%s is not a video stream (Content-Type %s)" % (self.path, ctype or "?"))
            if self._ever_connected:
                self.reconnects += 1
            self._ever_connected = self.connected = True
            self.last_error = ""
            self.on_state("stream connected: %s (%s)" % (self.url, ctype.split(";")[0]))
            splitter = JpegSplitter()
            while not self._stop.is_set():
                chunk = resp.read1(65536)                          # raises socket.timeout after timeout_s without a byte
                if not chunk:
                    raise ConnectionError("the server closed the stream")
                for jpg in splitter.feed(chunk):
                    self.frames += 1
                    self.on_frame(jpg)
        finally:
            self.connected = False
            conn.close()

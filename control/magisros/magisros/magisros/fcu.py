"""FCU link: one MSP connection to a MagisV2 flight controller (real or SITL).

fcu_url forms (like MAVROS):
  tcp://127.0.0.1:5761          MagisV2 SITL instance 0
  tcp://192.168.4.1:23          Pluto over its ESP WiFi access point
  serial:///dev/ttyUSB0:115200  USB-serial (needs pyserial)
"""
import collections
import socket
import threading
import time
from urllib.parse import urlparse

from . import msp

# TCP link timing. The read timeout is only how often the reader wakes up to check for data / stop (a quiet link is not an error);
# the retry wait is the pause before the next connect attempt after a failed connect or a lost link (retries never stop).
READ_TIMEOUT = 0.25   # s, socket.settimeout of a tcp link (was 0.5)
RETRY_WAIT = 0.25     # s, wait before reconnecting (was 1.0)


class FcuLink:
    def __init__(self, url, logger, on_connect=None, on_disconnect=None):
        self.url = url
        self.log = logger
        self.on_connect = on_connect
        self.on_disconnect = on_disconnect
        self._handlers = collections.defaultdict(list)
        self._lock = threading.Lock()
        self._conn = None
        self._serial = None
        self._stop = threading.Event()
        self.connected = False
        self.rx_frames = 0
        u = urlparse(url)
        self.scheme = u.scheme
        if u.scheme == "tcp":
            self.host, self.port = u.hostname, u.port
        elif u.scheme == "serial":
            path, _, baud = u.path.rpartition(":")
            self.device, self.baud = (path, int(baud)) if path else (u.path, 115200)
        else:
            raise ValueError("unsupported fcu_url '%s' (use tcp://host:port or serial:///dev/X:baud)" % url)
        self._thread = threading.Thread(target=self._run, name="fcu_link", daemon=True)

    def start(self):
        self._thread.start()

    def stop(self):
        self._stop.set()
        self._close()

    def on(self, cmd, callback):
        """Register callback(payload) for replies to cmd."""
        self._handlers[cmd].append(callback)

    def send(self, cmd, payload=b""):
        return self.send_raw(msp.encode(cmd, payload))

    def send_raw(self, data):
        with self._lock:
            try:
                if self._conn is not None:
                    self._conn.sendall(data)
                    return True
                if self._serial is not None:
                    self._serial.write(data)
                    return True
            except OSError as e:
                self.log.warn("FCU write failed: %s" % e)
                self._close_locked()
        return False

    # ---- internals ---------------------------------------------------------
    def _open(self):
        if self.scheme == "tcp":
            s = socket.create_connection((self.host, self.port), timeout=3.0)
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            s.settimeout(READ_TIMEOUT)
            self._conn = s
        else:
            import serial  # pyserial, only needed for serial links
            self._serial = serial.Serial(self.device, self.baud, timeout=0.5)

    def _read(self):
        if self._conn is not None:
            try:
                data = self._conn.recv(4096)
            except socket.timeout:
                return b""
            if not data:
                raise ConnectionError("connection closed by FCU")
            return data
        return self._serial.read(self._serial.in_waiting or 1)

    def _close_locked(self):
        for h in (self._conn, self._serial):
            if h is not None:
                try:
                    h.close()
                except OSError:
                    pass
        self._conn = None
        self._serial = None

    def _close(self):
        with self._lock:
            self._close_locked()

    def _run(self):
        parser = msp.Parser()
        retry_notice = 0.0
        while not self._stop.is_set():
            try:
                with self._lock:
                    self._open()
            except Exception as e:  # noqa: BLE001 - keep retrying on any connect error
                if time.monotonic() >= retry_notice:
                    self.log.info("waiting for FCU at %s (%s)" % (self.url, e))
                    retry_notice = time.monotonic() + 5.0
                self._stop.wait(RETRY_WAIT)
                continue

            self.connected = True
            self.log.info("FCU connected: %s" % self.url)
            if self.on_connect:
                self.on_connect()
            try:
                while not self._stop.is_set():
                    data = self._read()
                    if not data:
                        continue
                    for cmd, payload, error in parser.feed(data):
                        self.rx_frames += 1
                        if error:
                            continue
                        for cb in self._handlers.get(cmd, ()):
                            try:
                                cb(payload)
                            except Exception as e:  # noqa: BLE001 - a plugin bug must not kill the link
                                self.log.error("handler for MSP %d failed: %s" % (cmd, e))
            except (OSError, ConnectionError) as e:
                self.log.warn("FCU link lost: %s" % e)
            finally:
                self.connected = False
                self._close()
                if self.on_disconnect:
                    self.on_disconnect()
            self._stop.wait(RETRY_WAIT)

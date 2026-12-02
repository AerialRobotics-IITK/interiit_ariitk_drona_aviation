"""Receiver of the Jetson pole camera's UDP frames (no ROS imports, so it is unit tested without ROS).

The Jetson (pole_camera_sender.py) sends every camera frame as a greyscale JPEG, cut into UDP packets of at most PAYLOAD bytes:

    28-byte header, big endian, struct "!4sIdHHHHI":
        magic   b"PCAM"
        frame   u32   frame number (+1 per frame)
        stamp   f64   sender (Jetson) time of the frame, unix seconds
        index   u16   number of this packet in the frame (0 ..)
        count   u16   packets in this frame
        width   u16   image width  [px]
        height  u16   image height [px]
        size    u32   bytes of the whole JPEG
    then up to 1400 bytes of the JPEG.

  FrameAssembler    datagrams in -> complete JPEG frames out (reordering tolerated, incomplete frames dropped and counted)
  UdpFrameReceiver  binds the port, runs a thread that feeds the assembler and calls on_frame(Frame) for every complete frame
"""
import collections
import errno
import socket
import struct
import threading
import time

MAGIC = b"PCAM"
HEADER = struct.Struct("!4sIdHHHHI")
PAYLOAD = 1400
MAX_IN_FLIGHT = 8                  # partial frames kept while their packets arrive; the oldest one is given up beyond this
RESTART_JUMP = 1000                # a frame number this far BEHIND the last one = the sender restarted

Frame = collections.namedtuple("Frame", "jpeg frame stamp width height")


class FrameAssembler:
    """feed(datagram) -> a Frame when this datagram completed one, else None."""

    def __init__(self):
        self.parts = collections.OrderedDict()          # frame number -> dict(count, size, stamp, w, h, packets{index: bytes})
        self.last = None                                # number of the last frame handed out
        self.frames_ok = 0
        self.frames_lost = 0                            # frame numbers that never completed (skipped or incomplete)
        self.packets_bad = 0                            # wrong magic / header / length

    def feed(self, data):
        if len(data) <= HEADER.size:
            self.packets_bad += 1
            return None
        magic, frame, stamp, index, count, w, h, size = HEADER.unpack_from(data)
        if magic != MAGIC or count == 0 or index >= count or len(data) - HEADER.size > PAYLOAD:
            self.packets_bad += 1
            return None
        if self.last is not None and frame <= self.last:
            if self.last - frame <= RESTART_JUMP:
                return None                             # a late packet of a frame already given out / given up
            self.last, self.parts = None, collections.OrderedDict()      # the sender restarted: numbers start again
        part = self.parts.get(frame)
        if part is None:
            part = self.parts[frame] = {"count": count, "size": size, "stamp": stamp, "w": w, "h": h, "packets": {}}
            while len(self.parts) > MAX_IN_FLIGHT:
                self.parts.popitem(last=False)          # the oldest partial frame will never be completed
                self.frames_lost += 1
        elif part["count"] != count:
            self.packets_bad += 1
            return None
        part["packets"][index] = data[HEADER.size:]     # a duplicate packet just replaces the first one
        if len(part["packets"]) < count:
            return None
        jpeg = b"".join(part["packets"][i] for i in range(count))
        del self.parts[frame]
        if len(jpeg) != part["size"]:
            self.packets_bad += 1
            self.frames_lost += 1
            return None
        stale = [f for f in self.parts if f < frame]    # older partial frames can no longer complete usefully
        for f in stale:
            del self.parts[f]
        self.frames_lost += len(stale)
        if self.last is not None:                       # numbers never seen at all (every packet lost)
            self.frames_lost += max(0, frame - self.last - 1 - len(stale))
        self.last = frame
        self.frames_ok += 1
        return Frame(jpeg, frame, part["stamp"], part["w"], part["h"])


class UdpFrameReceiver:
    """open() binds (raises OSError with a readable message), start() runs the thread.

    on_frame(Frame) is called from the thread for every complete frame; on_state(text) reports setup problems.
    host: only datagrams from this source address are used ("" = any)."""

    def __init__(self, bind, port, on_frame, host="", rcvbuf_mb=16, on_state=None):
        self.bind_addr, self.port, self.host = bind, int(port), host
        self.on_frame = on_frame
        self.on_state = on_state or (lambda text: None)
        self.rcvbuf_mb = float(rcvbuf_mb)
        self.assembler = FrameAssembler()
        self.packets = 0
        self.foreign = 0                                # datagrams from another source address (ignored)
        self.t_last_packet = None
        self.rcvbuf = 0
        self._sock = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def open(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            want = int(self.rcvbuf_mb * 1024 * 1024)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, want)
            self.rcvbuf = s.getsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF) // 2        # Linux reports twice the granted size
            s.bind((self.bind_addr, self.port))
        except OSError as e:
            s.close()
            if e.errno == errno.EADDRINUSE:
                raise OSError("UDP port %d is already in use: another receiver holds it (pole_viewer.py? a second make camera / cam_check? "
                              "localization/experiments/jetson_camera_aruco?). Only one program can receive the Jetson camera." % self.port)
            raise OSError("cannot listen on %s:%d (%s)" % (self.bind_addr, self.port, e))
        s.settimeout(0.5)
        self._sock = s
        if self.rcvbuf < 0.9 * want:
            self.on_state("UDP receive buffer is %.1f MB (wanted %.0f): frames can be dropped. Raise the limit once with:  "
                          "echo 'net.core.rmem_max=26214400' | sudo tee /etc/sysctl.d/90-pole-camera.conf && sudo sysctl --system"
                          % (self.rcvbuf / 1048576.0, self.rcvbuf_mb))
        return self

    def start(self):
        self._thread.start()
        return self

    def stop(self):
        self._stop.set()
        self._thread.join(timeout=2.0)
        if self._sock is not None:
            self._sock.close()

    def _run(self):
        s = self._sock
        while not self._stop.is_set():
            try:
                data, addr = s.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                if self._stop.is_set():
                    return
                raise
            if self.host and addr[0] != self.host:
                self.foreign += 1
                continue
            self.packets += 1
            self.t_last_packet = time.monotonic()
            frame = self.assembler.feed(data)
            if frame is not None:
                self.on_frame(frame)

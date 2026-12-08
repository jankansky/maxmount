# SPDX-License-Identifier: GPL-3.0-or-later
"""A GigE Vision stream (GVSP) reader for cameras whose stream Aravis rejects.

The Allied Vision Prosilica GS1380 with firmware 1.42 sends complete image data, but the leader
packet that should describe each frame (payload type, size, pixel format) is left unfilled:
payload type 0 and leftover pixel bytes. Aravis drops every frame ("payload not supported").
Here the frame is rebuilt from the data packets alone, by packet ID, with its size and pixel
format taken from the camera's settings; Aravis still does discovery, control and the
heartbeat.

Packets (GVSP, standard IDs): status (2 bytes), block ID (2), packet format (1: leader,
2: trailer, 3: data) and packet ID (3), then the payload; data packet n carries bytes
(n - 1) * payload_size onwards. A leader starts a frame (this firmware also repeats block ID 1,
so frames are told apart by their leaders); the frame is complete when every byte has
arrived. There are no resends: a frame with a lost packet is dropped and counted.

Two more quirks of this firmware, found on the camera:
- Its stream throttle is broken: with StreamBytesPerSecond limited (20 MB/s), every frame turns
  to garbage from about row 234 on. So the rate is set to the full 115 MB/s (also undoing a
  lower setting left from before); the Pi takes the burst (about 1900 packets of 1500 bytes)
  with the socket buffer enlarged, without loss.
- The end of the last row carries junk beyond the sensor's bit depth; repair() replaces values
  that cannot come from the sensor with the pixel above.
"""
from __future__ import annotations

import collections
import logging
import socket
import threading
import time

import numpy as np

log = logging.getLogger(__name__)

NS = 1_000_000_000
HEADER = 8
LEADER, TRAILER, DATA = 1, 2, 3
# Stream channel 0 bootstrap registers (GigE Vision 1.x).
REG_SCP0 = 0x0D00    # bits 0-15: host port
REG_SCPS0 = 0x0D04   # bits 0-15: packet size (bytes, IP header included)
REG_SCDA0 = 0x0D18   # destination address
IP_UDP = 28          # IPv4 + UDP headers inside the packet size


def ipv4(addr: str) -> str:
    """A dotted IPv4 address from what Aravis reports (plain, or IPv4-mapped IPv6)."""
    import ipaddress

    a = ipaddress.ip_address(str(addr).strip())
    if a.version == 6 and a.ipv4_mapped is not None:
        a = a.ipv4_mapped
    if a.version != 4:
        raise ValueError(f"not an IPv4 camera address: {addr}")
    return str(a)


def repair(a: np.ndarray, bits: int) -> np.ndarray:
    """Values above the sensor's range (2**bits - 1) replaced by the pixel above (below, in the
    first row): the junk at the end of the GS1380's last row."""
    bad = a > (1 << bits) - 1
    if bad.any():
        above = np.vstack([a[1:2], a[:-1]])
        a = np.where(bad, above, a)
    return a


class Assembler:
    """Frames from GVSP packets: feed(packet, t_ns) returns (frame bytes, t_ns) when a frame
    is complete, else None. frame_bytes: width x height x bytes per pixel; payload: bytes of
    image data per full data packet."""

    def __init__(self, frame_bytes: int, payload: int):
        self.frame_bytes, self.payload = frame_bytes, payload
        self.n_packets = -(-frame_bytes // payload)
        self.frames = 0
        self.dropped = 0
        self._buf: bytearray | None = None
        self._got = 0
        self._seen: np.ndarray | None = None

    def _start(self) -> None:
        if self._buf is not None and self._got:
            self.dropped += 1  # the previous frame never completed
        self._buf = bytearray(self.frame_bytes)
        self._got = 0
        self._seen = np.zeros(self.n_packets + 1, bool)

    def feed(self, pkt, t_ns: int):
        if len(pkt) < HEADER:
            return None
        fmt = pkt[4]
        if fmt == LEADER:
            self._start()
            return None
        if self._buf is None:
            return None
        pid = int.from_bytes(pkt[5:8], "big")
        if fmt == DATA:
            if not 1 <= pid <= self.n_packets or self._seen[pid]:
                return None
            off = (pid - 1) * self.payload
            data = pkt[HEADER:HEADER + min(len(pkt) - HEADER, self.frame_bytes - off)]
            self._buf[off:off + len(data)] = data
            self._seen[pid] = True
            self._got += len(data)
            if self._got >= self.frame_bytes:
                out, self._buf = bytes(self._buf), None
                self.frames += 1
                return out, t_ns
        elif fmt == TRAILER and self._got:
            self.dropped += 1  # the trailer came and packets are missing
            self._buf = None
        return None


class LegacyStream:
    """The camera's stream channel 0 pointed at a socket here, read in a thread. dev: the
    Aravis device (read_register / write_register); width, height, bytes per pixel of the
    current settings; rate: the camera's stream rate, bytes per second (full: see the notes)."""

    def __init__(self, dev, camera_ip: str, width: int, height: int, bpp: int, rate: float = 115e6):
        self.dev = dev
        self.camera_ip = camera_ip
        self.width, self.height, self.bpp = width, height, bpp
        self.rate = rate
        self._q: collections.deque = collections.deque(maxlen=3)
        self._cv = threading.Condition()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.sock: socket.socket | None = None
        self.asm: Assembler | None = None

    def _rd(self, addr: int) -> int:
        r = self.dev.read_register(addr)
        return int(r[1] if isinstance(r, tuple) else r)

    def start(self) -> None:
        # The host address the camera can reach: the interface a datagram to it leaves from.
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        probe.connect((self.camera_ip, 3956))
        host_ip = probe.getsockname()[0]
        probe.close()
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 * 1024 * 1024)  # as much as the kernel allows
        s.bind((host_ip, 0))
        s.settimeout(0.2)
        self.sock = s
        port = s.getsockname()[1]
        packet = self._rd(REG_SCPS0) & 0xFFFF
        self.asm = Assembler(self.width * self.height * self.bpp, packet - IP_UDP - HEADER)
        try:
            self.dev.set_integer_feature_value("StreamBytesPerSecond", int(self.rate))
        except Exception:  # noqa: BLE001 - not an Allied Vision camera: no limit to set
            log.info("gvsp: no StreamBytesPerSecond; the stream runs at the camera's rate")
        self.dev.write_register(REG_SCDA0, int.from_bytes(socket.inet_aton(host_ip), "big"))
        self.dev.write_register(REG_SCP0, (self._rd(REG_SCP0) & 0xFFFF0000) | port)
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True, name="gvsp")
        self._thread.start()
        log.info("gvsp: %s streams to %s:%d, %d-byte packets", self.camera_ip, host_ip, port, packet)

    def _run(self) -> None:
        buf = bytearray(16384)
        view = memoryview(buf)
        while not self._stop.is_set():
            try:
                n = self.sock.recv_into(buf)
            except socket.timeout:
                continue
            except OSError:
                break
            got = self.asm.feed(view[:n], time.time_ns())
            if got is not None:
                with self._cv:
                    self._q.append(got)
                    self._cv.notify_all()

    def pop(self, timeout_s: float) -> tuple[np.ndarray, int]:
        """The next frame (height x width; uint8 or little-endian 16-bit) and its arrival time."""
        end = time.monotonic() + timeout_s
        with self._cv:
            while not self._q:
                left = end - time.monotonic()
                if left <= 0:
                    raise TimeoutError("no frame from the camera (timeout)")
                self._cv.wait(left)
            data, t_ns = self._q.popleft()
        a = np.frombuffer(data, dtype="<u2" if self.bpp == 2 else np.uint8).reshape(self.height, self.width)
        return a.astype(np.uint16) if self.bpp == 2 else a.copy(), t_ns

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2)
        if self.sock:
            self.sock.close()
        self.sock = None

    @property
    def dropped(self) -> int:
        return self.asm.dropped if self.asm else 0

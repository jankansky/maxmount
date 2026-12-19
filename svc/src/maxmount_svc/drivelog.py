# SPDX-License-Identifier: GPL-3.0-or-later
"""The Technosoft iPOS drive's own data logger (the TML logger behind EasyMotion's Logger view):
up to a few thousand samples of chosen drive variables, taken by the drive at its
position-loop rate (1 kHz) or current-loop rate (10 kHz), read back afterwards. The timing is exact,
which TPDOs over CAN or polling over RS-232 cannot give.

Decoded from EasyMotion Studio II, the TML help and the F510-F515 variable tables
(hardware/commissioning.md, "The drive's data logger"); confirmed on el's iPOS4808 (F514K)
2026-12-19, over RS-232 and through mount-rt on CAN. It samples only while the axis is enabled.

    buffer   in drive RAM at B (B % 4 == 0); words, in order:
               [B+0] points still to take: N at the start, counted down by the drive (which
                     leaves LOG_PTR set at the end: stop it)
               [B+1] 1               (unknown meaning; EasyMotion always writes 1)
               [B+2] skip            (one sample every skip loop periods)
               [B+3] B + 5 + nw      (where the samples start)
               [B+4 ...] the logged words' addresses (a 32-bit variable: addr, addr+1), then 0
             then the samples, point after point: point i at B + 5 + nw + i*nw.
    start    LOG_PTR (0x0365) = B + source: 1 = position/speed loop (1 kHz), 2 = current loop
             (10 kHz). Measured with ATIME (1 ms counts) on el 2026-12-19; EasyMotion's names for
             the two were guessed the other way round before that.
    stop     LOG_PTR = 0

Two transports give the same memory interface, read(addr, b32=False) and
write(addr, value, b32=False): drivemem.DriveMemory (mount-rt's service SDO: 0x2064/0x2065/
0x2066, EtherCAT or CAN) and tools/tml_logger.py (RS-232). Over mount-rt the header can be
written only with the axis disabled; starting and stopping (LOG_PTR) is allowed while it is
enabled (the drive descriptors' service_sdo while_enabled rule), so a record can start in the
middle of a move.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field

LOG_PTR = 0x0365
PVTBUFBEGIN, PVTBUFLEN, PVT_WORDS = 0x0864, 0x0865, 9
CAMSTART = 0x03AE
RAM_LO, RAM_HI = 0xC000, 0xFFFF  # the iPOS4808's extended RAM (EasyMotion: RAMStart 0xC000, RAMSize 0x4000)
DEFAULT_BUFFER = 0xC100          # after a PVT buffer of up to 28 points at 0xC000
SOURCES = {"position": 1, "current": 2}
PERIOD_S = {1: 1e-3, 2: 1e-4}    # each source's sample period (el, F514K, 2026-12-19)
# F510-F515 variables (variables.cfg, the same on all): name -> (address, type)
VARS = {
    "ATIME": (0x02C0, "i32"),   # time since power-up, in position-loop periods (1 ms)
    "APOS": (0x0228, "i32"),    # load position, counts
    "TPOS": (0x02B2, "i32"),    # target position, counts
    "POSERR": (0x022A, "i16"),  # position error, counts (saturated)
    "ASPD": (0x022C, "i32"),    # load speed (fixed 16.16, counts per loop period)
    "TSPD": (0x02B4, "i32"),    # target speed (fixed 16.16)
    "SPDREF": (0x022B, "i16"),
    "IQREF": (0x022F, "i16"),   # current reference, 1638 per A (Ipeak 20 A)
    "IQ": (0x0230, "i16"),      # measured current
    "UQREF": (0x0232, "i16"),
    "AD5": (0x0241, "u16"),
}


def var(spec: str) -> tuple[str, int, str]:
    """NAME (from VARS), or NAME=ADDR:TYPE with TYPE i16, u16, i32 or u32."""
    if "=" in spec:
        name, rest = spec.split("=", 1)
        addr, typ = rest.split(":")
        if typ not in ("i16", "u16", "i32", "u32"):
            raise ValueError(f"type {typ}: i16, u16, i32 or u32")
        return name, int(addr, 0), typ
    if spec not in VARS:
        raise ValueError(f"{spec}: not in the table ({', '.join(VARS)}); give NAME=ADDR:TYPE")
    return (spec, *VARS[spec])


def words_of(vs) -> list[int]:
    out: list[int] = []
    for _, a, typ in vs:
        out += [a, a + 1] if typ.endswith("32") else [a]
    return out


def header(buf: int, n: int, skip: int, addrs: list[int]) -> list[int]:
    return [n, 1, skip, buf + 5 + len(addrs), *addrs, 0]


def decode(raw: list[int], vs, n: int) -> dict[str, list[int]]:
    """Point-major words to one list per variable; 32-bit values low word first."""
    nw = len(words_of(vs))
    out: dict[str, list[int]] = {name: [] for name, _, _ in vs}
    for i in range(n):
        p = raw[i * nw : (i + 1) * nw]
        k = 0
        for name, _, typ in vs:
            if typ.endswith("32"):
                v = p[k] | p[k + 1] << 16
                k += 2
                if typ == "i32" and v & 0x80000000:
                    v -= 1 << 32
            else:
                v = p[k]
                k += 1
                if typ == "i16" and v & 0x8000:
                    v -= 1 << 16
            out[name].append(v)
    return out


@dataclass
class Plan:
    buffer: int
    points: int
    skip: int
    source: int
    vars: list
    header: list[int] = field(default_factory=list)

    @property
    def nwords(self) -> int:
        return len(words_of(self.vars))

    @property
    def end(self) -> int:  # one past the last word
        return self.header[3] + self.points * self.nwords

    def seconds(self) -> float:
        return self.points * self.skip * PERIOD_S[self.source]

    @property
    def rate_hz(self) -> float:
        return 1.0 / PERIOD_S[self.source]


def plan(vs, points: int, skip: int = 1, source: str = "position", buffer: int = DEFAULT_BUFFER) -> Plan:
    p = Plan(buffer, points, skip, SOURCES[source], list(vs))
    p.header = header(buffer, points, skip, words_of(vs))
    return p


def max_points(vs, buffer: int = DEFAULT_BUFFER, end: int = RAM_HI + 1) -> int:
    nw = len(words_of(vs))
    return (end - (buffer + 5 + nw)) // nw


def problems(p: Plan, pvt_begin: int, pvt_len: int, log_ptr: int) -> list[str]:
    """Why this plan must not be written to a drive whose PVT buffer and LOG_PTR are these."""
    out = []
    if p.buffer % 4:
        out.append("the buffer must start on a multiple of 4 (LOG_PTR's low bits are the source)")
    if p.buffer < RAM_LO or p.end - 1 > RAM_HI:
        out.append(f"0x{p.buffer:04X}-0x{p.end - 1:04X} is outside RAM 0x{RAM_LO:04X}-0x{RAM_HI:04X}")
    pvt_end = pvt_begin + PVT_WORDS * pvt_len
    if p.buffer < pvt_end and pvt_begin < p.end:
        out.append(f"overlaps the PVT buffer 0x{pvt_begin:04X}-0x{pvt_end - 1:04X}")
    if not 1 <= p.skip <= 0x7FFF or not 1 <= p.points <= 0xFFFF:
        out.append("skip and points must be positive")
    if not p.vars or len(words_of(p.vars)) > 32:
        out.append("log 1 to 32 words")
    if log_ptr & 3:
        out.append(f"a logger is running (LOG_PTR 0x{log_ptr:04X}): stop it first")
    return out


class DriveLogger:
    """One record on one drive, through `mem` (read(addr, b32), write(addr, value, b32))."""

    def __init__(self, mem, p: Plan):
        self.mem, self.p = mem, p
        self.started_at: float | None = None
        self.log: list = []  # (host time, points left) while it runs

    def check(self) -> list[str]:
        r = self.mem.read
        return problems(self.p, r(PVTBUFBEGIN), r(PVTBUFLEN), r(LOG_PTR))

    def setup(self) -> None:
        """Writes the header and reads it back (over mount-rt: with the axis disabled)."""
        why = self.check()
        if why:
            raise RuntimeError("logger: " + "; ".join(why))
        for i, x in enumerate(self.p.header):
            self.mem.write(self.p.buffer + i, x)
        back = [self.mem.read(self.p.buffer + i) for i in range(len(self.p.header))]
        if back != self.p.header:
            raise RuntimeError(f"logger: header read back {back}, wrote {self.p.header}")

    def start(self) -> None:
        self.mem.write(LOG_PTR, self.p.buffer + self.p.source)
        self.started_at = time.time()

    def stop(self) -> None:
        self.mem.write(LOG_PTR, 0)

    def left(self) -> int:
        n = self.mem.read(self.p.buffer)
        self.log.append((time.time(), n))
        return n

    def wait(self, timeout_s: float | None = None, poll_s: float = 0.1) -> int:
        """Until every point is taken (or timeout): the points still to take."""
        if timeout_s is None:
            timeout_s = 2 * self.p.seconds() + 3
        end = time.monotonic() + timeout_s
        n = self.left()
        while n and time.monotonic() < end:
            time.sleep(poll_s)
            n = self.left()
        return n

    def read(self) -> dict:
        """The points taken so far, decoded: {name: [values]}, and 'points'."""
        done = self.p.points - self.mem.read(self.p.buffer)
        nw, start = self.p.nwords, self.p.header[3]
        raw: list[int] = []
        a, end = start, start + done * nw
        while a < end:
            if a + 1 < end:
                v = self.mem.read(a, True)
                raw += [v & 0xFFFF, v >> 16]
                a += 2
            else:
                raw.append(self.mem.read(a))
                a += 1
        out = decode(raw, self.p.vars, done)
        out["points"] = done
        return out

    def run(self, timeout_s: float | None = None) -> dict:
        """start, wait, stop (always, as EasyMotion does), read."""
        self.start()
        try:
            self.wait(timeout_s)
        finally:
            self.stop()
        return self.read()

# SPDX-License-Identifier: GPL-3.0-or-later
"""The drive's BiQuad filters and loop gains, read and changed in its data memory through
mount-rt's service SDO command (Technosoft iPOS: objects 0x2064 / 0x2065 / 0x2066, iPOS CoE
Programming manual P091.064, 16.2), at the addresses of the drive descriptor's memory map.

What it is for: a drive notch removes the torque at its own frequency, so a resonance under it
cannot be measured, and after a payload change the notches cannot be re-centred from a normal
measurement. NotchesOff bypasses the notches (their coefficients set to b0 = 1, the rest 0;
low-passes are kept) and scales the loop gains down (0.5 by default) so the loop stays stable
without them, for the length of one identification, then writes back exactly what was there
and reads it back to check.

The BiQuads BQ1..BQ10 are shared by two chains: SPDREF_BQ_INI of them filter the speed
reference (first) and IQREF_BQ_INI the current reference. Only current-reference notches are
bypassed. With filters on both chains the current-reference ones are read from the slots after
the speed-reference ones, but that layout is not documented, so it is reported as a problem and
NotchesOff refuses.

Safety:
  - mount-rt allows only data memory (never EEPROM or program memory) and writes only while
    the axis is disabled (the descriptor's service_sdo list); the axis is disabled for each
    change and enabled again after it.
  - Before writing, the memory is read and must decode to valid filters and positive gains;
    on a drive whose memory map is not marked verified nothing is written.
  - What was there is saved to <state>/drive/<axis>-restore.json first and deleted only after
    the restore has been read back; restore_pending() writes it back after a crash.
  - All changes are in RAM: a drive reset or power cycle reloads the setup from EEPROM.
"""
from __future__ import annotations

import json
import math
import os
import struct
import threading
import time
from pathlib import Path

CFG_32, CFG_DATA, CFG_NOINC = 0x01, 0x04, 0x80
ONE = 0x3F800000  # 1.0f
COEFFS = ("a1", "a2", "b0", "b1", "b2")  # the iPOS layout: A1 A2 B0 B1 B2 at +0 +2 +4 +6 +8
_locks: dict[str, threading.Lock] = {}


def state_dir() -> Path:
    return Path(os.environ.get("XDG_STATE_HOME") or Path.home() / ".local" / "state") / "maxmount" / "drive"


def _f(u: int) -> float:
    return struct.unpack("<f", struct.pack("<I", u & 0xFFFFFFFF))[0]


def _u(x: float) -> int:
    return struct.unpack("<I", struct.pack("<f", x))[0]


def _addr(v) -> int:
    return int(v, 0) if isinstance(v, str) else int(v)


class MemoryMap:
    def __init__(self, mem: dict):
        self.verified = bool(mem.get("verified"))
        self.firmware = str(mem.get("firmware") or "")
        self.bq_count = _addr(mem["biquad_count"])  # IQREF_BQ_INI
        sp = mem.get("biquad_count_speed")  # SPDREF_BQ_INI (absent: none on the speed reference)
        self.bq_count_speed = None if sp is None else _addr(sp)
        self.bq_base = _addr(mem["biquad_base"])
        self.bq_stride = _addr(mem.get("biquad_stride", 0x0C))
        self.bq_max = int(mem.get("biquad_max", 10))
        self.fs_hz = float(mem.get("biquad_fs_hz", 1000))
        self.gains = {str(k): _addr(v) for k, v in (mem.get("gains") or {}).items()}


class RawMemory:
    """Word-addressed data memory of one axis's drive, through mount-rt: read and write only
    (what drivelog needs; no memory map)."""

    def __init__(self, client, axis: str):
        self.client, self.axis = client, axis
        self.lock = _locks.setdefault(axis, threading.Lock())  # 0x2064 is one register per drive

    def _cfg(self, addr: int, b32: bool) -> int:
        return (addr & 0xFFFF) << 16 | CFG_NOINC | CFG_DATA | (CFG_32 if b32 else 0)

    def read(self, addr: int, b32: bool = False) -> int:
        with self.lock:
            self.client.sdo_write(self.axis, 0x2064, self._cfg(addr, b32))
            v = self.client.sdo_read(self.axis, 0x2066)
        return v if b32 else v & 0xFFFF

    def write(self, addr: int, value: int, b32: bool = False) -> None:
        with self.lock:
            self.client.sdo_write(self.axis, 0x2064, self._cfg(addr, b32))
            self.client.sdo_write(self.axis, 0x2065, value & (0xFFFFFFFF if b32 else 0xFFFF))



class DriveMemory(RawMemory):
    """RawMemory with the descriptor's memory map (filters and gains)."""

    def __init__(self, client, axis: str, mem: dict):
        super().__init__(client, axis)
        self.map = MemoryMap(mem)

    def write_checked(self, addr: int, value: int, b32: bool = False) -> None:
        self.write(addr, value, b32)
        got = self.read(addr, b32)
        if got != (value & (0xFFFFFFFF if b32 else 0xFFFF)):
            raise RuntimeError(f"{self.axis}: wrote 0x{value:X} at 0x{addr:04X} but read back 0x{got:X}")

    def filter_addr(self, k: int, coeff: str) -> int:
        return self.map.bq_base + self.map.bq_stride * k + 2 * COEFFS.index(coeff)

    # -- snapshot --------------------------------------------------------------------------
    def _count(self, addr: int | None) -> int:
        if addr is None:
            return 0
        v = self.read(addr)
        return v - 0x10000 if v & 0x8000 else v

    def _filters(self, first: int, n: int) -> list[dict]:
        last = max(first, min(first + n, self.map.bq_max))
        return [{c: self.read(self.filter_addr(k, c), True) for c in COEFFS} for k in range(first, last)]

    def snapshot(self) -> dict:
        """Raw words: {"count", "first" (0-based slot of the first current-reference filter),
        "filters": [{a1..b2: u32}] (the active current-reference ones), "speed_count",
        "speed_filters", "gains": {name: u16}}."""
        s = self._count(self.map.bq_count_speed)
        n = self._count(self.map.bq_count)
        first = max(0, min(s, self.map.bq_max))
        return {"count": n, "first": first, "filters": self._filters(first, n), "speed_count": s,
                "speed_filters": self._filters(0, s), "gains": {g: self.read(a) for g, a in self.map.gains.items()}}


def decode(raw: dict, fs_hz: float) -> dict:
    """One BiQuad's raw coefficients -> its kind (notch, lowpass, passthrough, other), the
    centre or corner frequency and Q (RBJ cookbook forms), and whether it is stable."""
    c = {k: _f(v) for k, v in raw.items()}
    a1, a2, b0, b1, b2 = (c[k] for k in COEFFS)
    out = {"coeffs": {k: round(v, 8) for k, v in c.items()},
           "stable": all(math.isfinite(v) for v in c.values()) and abs(a2) < 1 and abs(a1) < 1 + a2}
    tol = 1e-5 * max(1.0, abs(b0))
    if abs(b0 - 1) < 1e-7 and max(abs(a1), abs(a2), abs(b1), abs(b2)) < 1e-7:
        return {**out, "type": "passthrough"}
    kind = "other"
    if abs(b0 - b2) < tol and abs(b1 - a1) < 1e-4 and b0 > 0:
        kind = "notch"
    elif abs(b0 - b2) < tol and abs(b1 - 2 * b0) < 1e-4 and b0 > 0:
        kind = "lowpass"
    if kind != "other" and out["stable"] and abs(1 + a2) > 1e-9:
        cw = max(-1.0, min(1.0, -a1 / (1 + a2)))
        alpha = (1 - a2) / (1 + a2)
        w = math.acos(cw)
        if alpha > 0:
            out["freq_hz"] = round(w * fs_hz / (2 * math.pi), 2)
            out["q"] = round(math.sin(w) / (2 * alpha), 3)
    return {**out, "type": kind}


def describe(snap: dict, mm: MemoryMap) -> dict:
    first = snap.get("first", 0)
    filters = [{"k": first + k + 1, "chain": "current", **decode(f, mm.fs_hz)} for k, f in enumerate(snap["filters"])]
    speed = [{"k": k + 1, "chain": "speed", **decode(f, mm.fs_hz)} for k, f in enumerate(snap.get("speed_filters", []))]
    gains = {g: (v - 0x10000 if v & 0x8000 else v) for g, v in snap["gains"].items()}
    return {"count": snap["count"], "filters": filters, "speed_count": snap.get("speed_count", 0),
            "speed_filters": speed, "gains": gains}


def problems(snap: dict, mm: MemoryMap) -> list[str]:
    """Why the memory read does not look like this drive's filters and gains (a wrong address
    map reads other variables): an implausible filter count, unstable or non-finite filters,
    gains that are not positive."""
    out = []
    if not 0 <= snap["count"] <= mm.bq_max:
        out.append(f"filter count {snap['count']} at 0x{mm.bq_count:04X} is not 0..{mm.bq_max}")
    s = snap.get("speed_count", 0)
    if not 0 <= s <= mm.bq_max:
        out.append(f"speed-reference filter count {s} at 0x{mm.bq_count_speed:04X} is not 0..{mm.bq_max}")
    elif s + snap["count"] > mm.bq_max:
        out.append(f"{s} speed-reference + {snap['count']} current-reference filters is more than {mm.bq_max}")
    if s > 0 and snap["count"] > 0:
        out.append(f"filters on both the speed reference ({s}) and the current reference ({snap['count']}): "
                   f"which BiQuads the current-reference ones use is not documented (read here as "
                   f"BQ{s + 1}..BQ{s + snap['count']}); not changed from here")
    d = describe(snap, mm)
    for f in d["speed_filters"] + d["filters"]:
        if not f["stable"]:
            out.append(f"filter {f['k']} is not a stable BiQuad ({f['coeffs']})")
    for g, v in d["gains"].items():
        if g in ("KPP", "KPS") and v <= 0:
            out.append(f"{g} = {v} is not positive")
    return out


def _restore_path(axis: str) -> Path:
    return state_dir() / f"{axis}-restore.json"


def pending(axis: str) -> dict | None:
    """The saved state of an axis whose filters were changed and not (verifiably) restored."""
    p = _restore_path(axis)
    try:
        return json.loads(p.read_text()) if p.exists() else None
    except (OSError, ValueError):
        return None


def write_back(m: DriveMemory, snap: dict) -> None:
    """Writes a snapshot back (axis disabled): per filter the poles first (a2 then a1: every
    intermediate filter is stable), then the zeros; then the gains; and checks each word."""
    first = snap.get("first", 0)  # speed-reference filters are never changed, so not written
    for k, f in enumerate(snap["filters"], first):
        for c in ("a2", "a1", "b0", "b1", "b2"):
            m.write_checked(m.filter_addr(k, c), f[c], True)
    for g, v in snap["gains"].items():
        m.write_checked(m.map.gains[g], v)
    if m.read(m.map.bq_count) & 0xFFFF != snap["count"] & 0xFFFF:
        m.write_checked(m.map.bq_count, snap["count"] & 0xFFFF)


# -- axis state ------------------------------------------------------------------------------
def _state(client, axis: str):
    from .proto import mpb

    t = client.telemetry(timeout=2.0, fresh=True)
    a = next((x for x in t.axes if x.axis == axis), None)
    if a is None:
        raise RuntimeError(f"no axis '{axis}' in mount-rt telemetry")
    return a.state, mpb


def _wait(client, axis: str, want_enabled: bool, timeout: float = 15.0) -> None:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        st, mpb = _state(client, axis)
        if st == mpb.DRIVE_STATE_FAULT:
            raise RuntimeError(f"{axis}: drive fault")
        if (st == mpb.DRIVE_STATE_OPERATION_ENABLED) == want_enabled and st != mpb.DRIVE_STATE_QUICK_STOP_ACTIVE:
            return
        time.sleep(0.1)
    raise RuntimeError(f"{axis}: not {'enabled' if want_enabled else 'disabled'} after {timeout:.0f} s")


def _disable(client, axis: str) -> None:
    ok, msg = client.disable(axis)
    if not ok:
        raise RuntimeError(f"{axis}: disable refused: {msg}")
    _wait(client, axis, False)


def _enable(client, axis: str) -> None:
    ok, msg = client.enable(axis)
    if not ok:
        raise RuntimeError(f"{axis}: enable refused: {msg}")
    _wait(client, axis, True)


def restore_pending(client, axis: str, mem: dict, say=lambda msg: None) -> str:
    """Writes back the saved state left by an interrupted NotchesOff (disables the axis for
    it and enables it again if it was enabled)."""
    saved = pending(axis)
    if saved is None:
        return f"{axis}: nothing to restore"
    m = DriveMemory(client, axis, mem)
    st, mpb = _state(client, axis)
    was = st == mpb.DRIVE_STATE_OPERATION_ENABLED
    if was:
        say(f"disabling {axis}")
        _disable(client, axis)
    say(f"restoring {axis}'s filters and gains")
    write_back(m, saved["snapshot"])
    _restore_path(axis).unlink(missing_ok=True)
    if was:
        _enable(client, axis)
    return f"{axis}: filters and gains restored ({saved.get('time_utc', '')} state)"


class NotchesOff:
    """with NotchesOff(client, axis, mem, gain_scale=0.5) as info: ... (the axis is enabled
    inside, with its notches bypassed and its gains scaled; restored on exit)."""

    def __init__(self, client, axis: str, mem: dict, gain_scale: float = 0.5, allow_unverified: bool = False,
                 say=lambda msg: None):
        if not 0.05 <= gain_scale <= 1.0:
            raise ValueError("gain_scale must be 0.05..1")
        self.client, self.axis, self.scale, self.say = client, axis, float(gain_scale), say
        self.m = DriveMemory(client, axis, mem)
        if not self.m.map.verified and not allow_unverified:
            raise ValueError(f"{axis}: the drive descriptor's memory map is not verified for this firmware "
                             "(memory.verified: false); see hardware/commissioning.md, 'Drive memory map'")
        self.snap: dict | None = None
        self.was_enabled = False

    def __enter__(self) -> dict:
        if pending(self.axis):
            raise RuntimeError(f"{self.axis}: a previous change of its filters was not restored; restore it first")
        snap = self.m.snapshot()
        bad = problems(snap, self.m.map)
        if bad:
            raise RuntimeError(f"{self.axis}: the drive memory does not read as filters and gains ({'; '.join(bad)}); "
                               "nothing was written")
        before = describe(snap, self.m.map)
        notches = [f for f in before["filters"] if f["type"] == "notch"]
        if not notches:
            raise ValueError(f"{self.axis}: no notch filters on the drive's current reference; "
                             "measure without switching them off")
        st, mpb = _state(self.client, self.axis)
        self.was_enabled = st == mpb.DRIVE_STATE_OPERATION_ENABLED
        d = state_dir()
        d.mkdir(parents=True, exist_ok=True)
        _restore_path(self.axis).write_text(json.dumps({"axis": self.axis, "snapshot": snap, "described": before,
                                                         "time_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())}))
        self.snap = snap
        self.say(f"disabling {self.axis} to change its filters")
        _disable(self.client, self.axis)
        try:
            for f in notches:  # zeros first, then a1, then a2: every intermediate filter is stable
                k = f["k"] - 1
                for c, v in (("b0", ONE), ("b1", 0), ("b2", 0), ("a1", 0), ("a2", 0)):
                    self.m.write_checked(self.m.filter_addr(k, c), v, True)
            gains = {}
            for g, raw in snap["gains"].items():
                v = raw - 0x10000 if raw & 0x8000 else raw
                nv = max(1, int(round(v * self.scale))) if v > 0 else v
                self.m.write_checked(self.m.map.gains[g], nv & 0xFFFF)
                gains[g] = nv
            self.say(f"{len(notches)} notch(es) bypassed, gains x{self.scale:g}; enabling {self.axis}")
            _enable(self.client, self.axis)
        except Exception:
            self._restore()
            raise
        return {"bypassed": [{k: f.get(k) for k in ("k", "type", "freq_hz", "q")} for f in notches],
                "gain_scale": self.scale, "gains_before": before["gains"], "gains_during": gains,
                "filters_before": before["filters"], "firmware": self.m.map.firmware}

    def _restore(self) -> None:
        st, mpb = _state(self.client, self.axis)
        if st == mpb.DRIVE_STATE_OPERATION_ENABLED:
            self.say(f"disabling {self.axis} to restore its filters")
            _disable(self.client, self.axis)
        write_back(self.m, self.snap)
        _restore_path(self.axis).unlink(missing_ok=True)
        self.say(f"{self.axis}: filters and gains restored")

    def __exit__(self, *exc) -> None:
        self._restore()
        if self.was_enabled:
            _enable(self.client, self.axis)

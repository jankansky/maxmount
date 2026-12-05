# SPDX-License-Identifier: GPL-3.0-or-later
"""The filter wheel in front of the C8's camera (`mount-svc optics`; optics.filter_wheel).

    filterwheel/<id>/cmd     query  FilterWheelCommand -> FilterWheelReply (slot or slot_name)
    filterwheel/<id>/status  pub    FilterWheelStatus (1 Hz and on change)

The slots come from the system file: name, kind (filter, grating, polarizer, dark, empty),
the focuser offset in steps relative to slot 0, and for a grating its geometry (slitless.py).
The camera service switches to spectrum mode while a grating is in the beam, and the focuser
applies each slot's offset when the wheel moves.

Backends:
  EfwBackend     ZWO EFW through ZWO's EFW SDK (libEFWFilter.so, ctypes). Not yet run on the
                 real wheel.
  SimBackend     moves sim_s_per_slot per slot.
  ManualBackend  no motor: for a filter or the SA200 screwed in by hand, the operator tells
                 the service what is in the beam (the GUI's slot buttons), so the focuser and
                 the camera still know.
"""
from __future__ import annotations

import ctypes
import logging
import threading
import time

from .proto import mpb

log = logging.getLogger(__name__)
NS = 1_000_000_000


class WheelError(RuntimeError):
    pass


class SimBackend:
    simulated = True

    def __init__(self, n_slots: int, s_per_slot: float = 0.4):
        self.n = max(n_slots, 1)
        self.s_per_slot = s_per_slot
        self._pos, self._target, self._t_end = 0, 0, 0.0

    def open(self) -> str:
        return f"simulated {self.n}-position wheel"

    def close(self) -> None:
        pass

    def slots(self) -> int:
        return self.n

    def move(self, i: int) -> None:
        d = min((i - self._pos) % self.n, (self._pos - i) % self.n)
        self._target, self._t_end = i, time.monotonic() + d * self.s_per_slot

    def position(self) -> int:
        if self._target != self._pos:
            if time.monotonic() < self._t_end:
                return -1
            self._pos = self._target
        return self._pos


class ManualBackend(SimBackend):
    simulated = False

    def __init__(self, n_slots: int):
        super().__init__(n_slots, 0.0)

    def open(self) -> str:
        return "manual (no motor)"


class _EfwInfo(ctypes.Structure):
    _fields_ = [("ID", ctypes.c_int), ("Name", ctypes.c_char * 64), ("slotNum", ctypes.c_int)]


class EfwBackend:
    """ZWO EFW (EFW_filter.h): EFWGetNum, EFWGetID, EFWOpen, EFWGetProperty, EFWGetPosition (-1
    while moving), EFWSetPosition, EFWClose; 0 is success."""
    simulated = False

    def __init__(self, lib_path: str):
        try:
            # ZWO's Linux EFW/EAF libraries call libudev without linking it: load it first.
            try:
                ctypes.CDLL("libudev.so.1", mode=ctypes.RTLD_GLOBAL)
            except OSError:
                pass
            self.lib = ctypes.CDLL(lib_path)
        except OSError as e:
            raise WheelError(f"EFW SDK library {lib_path}: {e} (install ZWO's EFW SDK, or set optics.filter_wheel.sdk_lib)") from None
        self.id = None
        self.n = 0

    def _ok(self, rc: int, what: str) -> None:
        if rc != 0:
            raise WheelError(f"EFW {what}: error {rc}")

    def open(self) -> str:
        if self.lib.EFWGetNum() < 1:
            raise WheelError("no ZWO filter wheel found")
        i = ctypes.c_int()
        self._ok(self.lib.EFWGetID(0, ctypes.byref(i)), "GetID")
        self._ok(self.lib.EFWOpen(i.value), "Open")
        info = _EfwInfo()
        self._ok(self.lib.EFWGetProperty(i.value, ctypes.byref(info)), "GetProperty")
        self.id, self.n = i.value, int(info.slotNum)
        return info.Name.decode(errors="replace")

    def close(self) -> None:
        if self.id is not None:
            self.lib.EFWClose(self.id)
            self.id = None

    def slots(self) -> int:
        return self.n

    def move(self, i: int) -> None:
        self._ok(self.lib.EFWSetPosition(self.id, int(i)), "SetPosition")

    def position(self) -> int:
        p = ctypes.c_int()
        self._ok(self.lib.EFWGetPosition(self.id, ctypes.byref(p)), "GetPosition")
        return int(p.value)


def make_backend(cfg, sim: bool = False):
    n = len(cfg.slots) or 8
    if sim or cfg.backend == "sim":
        return SimBackend(n, cfg.sim_s_per_slot)
    if cfg.backend == "manual":
        return ManualBackend(n)
    return EfwBackend(cfg.sdk_lib)


def slot_messages(slots: list[dict], n: int) -> list:
    out = []
    for i in range(n):
        d = slots[i] if i < len(slots) else {"name": f"slot {i + 1}", "kind": "empty"}
        s = mpb.FilterSlot(index=i, name=str(d.get("name")), kind=str(d.get("kind", "filter")),
                           focus_offset=int(d.get("focus_offset", 0) or 0), polarizer_deg=float(d.get("polarizer_deg", 0) or 0))
        g = d.get("grating")
        if g:
            s.grating.lines_per_mm, s.grating.distance_mm = float(g.get("lines_per_mm", 200)), float(g.get("distance_mm", 40))
            s.grating.angle_deg = float(g.get("angle_deg", 0))
            s.grating.wl_min_nm, s.grating.wl_max_nm = float(g.get("wl_min_nm", 380)), float(g.get("wl_max_nm", 950))
            s.grating.focus_nm = float(g.get("focus_nm", 650))
            if g.get("home_px"):
                s.grating.has_home = True
                s.grating.home_x_px, s.grating.home_y_px = (float(v) for v in g["home_px"])
        out.append(s)
    return out


def grating_dict(g) -> dict:
    """A FilterSlot.grating message -> the dict slitless.Grating.from_slot takes."""
    d = {"lines_per_mm": g.lines_per_mm, "distance_mm": g.distance_mm, "angle_deg": g.angle_deg, "wl_min_nm": g.wl_min_nm,
         "wl_max_nm": g.wl_max_nm, "focus_nm": g.focus_nm}
    if g.has_home:
        d["home_px"] = [g.home_x_px, g.home_y_px]
    return d


class FilterWheelService:
    def __init__(self, client, backend, cfg, wheel_id: str = "c8"):
        self.client, self.backend, self.cfg, self.id = client, backend, cfg, wheel_id
        self._lock = threading.Lock()
        self._connected, self._model, self._message = False, "", "starting"
        self._pos, self._want = -1, None
        self._closing = threading.Event()
        self._decls, self._threads = [], []

    def key(self, s: str) -> str:
        return self.client.key(f"filterwheel/{self.id}/{s}")

    def start(self) -> None:
        s = self.client.session
        self._pub = s.declare_publisher(self.key("status"))
        self._decls = [s.declare_queryable(self.key("cmd"), self._on_cmd), self._pub]
        t = threading.Thread(target=self._loop, daemon=True, name="filterwheel")
        t.start()
        self._threads.append(t)

    def close(self) -> None:
        self._closing.set()
        for t in self._threads:
            t.join(timeout=5)
        for d in self._decls:
            try:
                d.undeclare()
            except Exception:  # noqa: BLE001
                pass
        try:
            self.backend.close()
        except Exception:  # noqa: BLE001
            pass

    def slots(self) -> list:
        n = self.backend.slots() if self._connected else len(self.cfg.slots)
        return slot_messages(self.cfg.slots, max(n, len(self.cfg.slots)))

    def _on_cmd(self, query) -> None:
        cmd = mpb.FilterWheelCommand()
        try:
            cmd.ParseFromString(query.payload.to_bytes() if query.payload is not None else b"")
            ok, msg = self.handle(cmd)
        except Exception as e:  # noqa: BLE001
            ok, msg = False, f"{type(e).__name__}: {e}"
        query.reply(self.key("cmd"), mpb.FilterWheelReply(ok=ok, message=msg).SerializeToString())

    def handle(self, cmd) -> tuple[bool, str]:
        which = cmd.WhichOneof("command")
        slots = self.slots()
        if which == "slot":
            i = cmd.slot
        elif which == "slot_name":
            i = next((s.index for s in slots if s.name.lower() == cmd.slot_name.lower()), -1)
            if i < 0:
                return False, f"no slot named '{cmd.slot_name}' ({', '.join(s.name for s in slots)})"
        else:
            return False, "empty command"
        if not 0 <= i < len(slots):
            return False, f"slot {i} outside 0..{len(slots) - 1}"
        with self._lock:
            if not self._connected:
                return False, f"filter wheel not connected ({self._message})"
            self._want = i
        self.backend.move(i)
        self._set(message=f"moving to {slots[i].name}")
        self._publish()
        return True, f"moving to {slots[i].name}"

    def _set(self, **kw) -> None:
        with self._lock:
            for k, v in kw.items():
                setattr(self, "_" + k, v)

    def _loop(self) -> None:
        last_try, last_pub = 0.0, 0.0
        while not self._closing.is_set():
            if not self._connected:
                if time.monotonic() - last_try >= 5:
                    last_try = time.monotonic()
                    try:
                        model = self.backend.open()
                        self._set(connected=True, model=model, message=f"{model} connected")
                    except Exception as e:  # noqa: BLE001
                        self._set(message=str(e))
                    self._publish()
                self._closing.wait(0.2)
                continue
            try:
                p = self.backend.position()
            except Exception as e:  # noqa: BLE001
                self._set(connected=False, message=f"wheel lost: {e}")
                continue
            changed = p != self._pos
            if changed:
                self._set(pos=p)
                if p >= 0:
                    slots = self.slots()
                    self._set(message=f"{slots[p].name} in the beam" if p < len(slots) else f"slot {p}")
            now = time.monotonic()
            if changed or now - last_pub >= 1.0:
                self._publish()
                last_pub = now
            self._closing.wait(0.1)

    def status(self) -> mpb.FilterWheelStatus:
        with self._lock:
            st = mpb.FilterWheelStatus(t_ns=time.time_ns(), wheel_id=self.id, connected=self._connected, model=self._model,
                                       backend=self.cfg.backend if not getattr(self.backend, "simulated", False) else "sim",
                                       position=self._pos, moving=self._pos < 0 and self._connected, message=self._message,
                                       simulated=bool(getattr(self.backend, "simulated", False)))
        st.slots.extend(self.slots())
        return st

    def _publish(self) -> None:
        try:
            self._pub.put(self.status().SerializeToString())
        except Exception:  # noqa: BLE001
            pass

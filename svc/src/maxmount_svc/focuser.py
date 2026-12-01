# SPDX-License-Identifier: GPL-3.0-or-later
"""The C8's focuser (`mount-svc optics`; optics.focuser): a ZWO EAF on the C8's own focus
knob, which moves the primary mirror.

    focuser/<id>/cmd     query  FocuserCommand -> FocuserReply
    focuser/<id>/status  pub    FocuserStatus (1 Hz and on change)

Moving the mirror with the knob has three quirks, and the service handles each:

  backlash   the knob turns some way after a reversal before the mirror follows. Every
             move finishes in one direction (approach: out = increasing steps): a move the
             other way overshoots by backlash + a margin and comes back.
  image shift  the mirror tilts slightly as it moves: the image jumps by tens of arcseconds.
             The camera loop (or ROI tracking) re-centres; nothing to do here but not to
             focus in the middle of a satellite pass or a recording.
  mirror flop and temperature  focus drifts with elevation and the tube's temperature, so
             it is refocused on triggers (below).

Autofocus (run): positions around the current one, af_step apart, always stepped in the
approach direction; at each, the camera measures (camera/<cam>/cmd FocusMeasure): the stars'
half-flux radius, or with a grating in the beam the spectrum's width across the dispersion at
focus_nm (focusing the zero order would leave the spectrum blurred: slitless.py). The V-curve
fit (focusmetric.fit_vcurve) gives the best position; if the minimum is not inside the
measured range the run shifts once towards it. Results go to the state directory
(<system>-focus.jsonl); from runs at different temperatures the service learns the focus's
temperature slope (steps/degC), used to compensate between runs.

Filter offsets: each wheel slot's focus_offset (steps, relative to slot 0) is applied when
the wheel moves, so a filter change needs no new run.

Automatic refocus (auto_refocus, off by default) when the temperature has changed by
refocus_temp_c, after refocus_minutes, after an elevation change of refocus_el_deg, or after
the mount changed side (flipped); only while the mount tracks a slow target (not a satellite
or an aircraft), the camera is not recording and no run is in progress.

Backends:
  EafBackend   ZWO EAF through ZWO's EAF SDK (libEAFFocuser.so, ctypes). Set the EAF's own
               backlash compensation to 0: this service does it. Not yet run on the real EAF.
  SimBackend   a knob and a mirror with slack (sim_backlash), a cooling tube. SimOptics turns
               its true mirror position into the simulated camera's defocus and image shift.
"""
from __future__ import annotations

import ctypes
import json
import logging
import math
import threading
import time
from pathlib import Path

import numpy as np

from . import focusmetric, pointfit
from .filterwheel import grating_dict
from .proto import mpb

log = logging.getLogger(__name__)
NS = 1_000_000_000


class FocuserError(RuntimeError):
    pass


# -- backends --------------------------------------------------------------------------------------
class SimBackend:
    """The knob turns at speed; the mirror follows it with a slack of backlash steps (it moves
    only when the knob pushes it from one side or the other)."""
    simulated = True

    def __init__(self, cfg, temp_c: float | None = None):
        self.cfg = cfg
        self.max = int(cfg.sim_max_step)
        self._motor = float(cfg.sim_best - 2000)
        self._mirror = self._motor - cfg.sim_backlash / 2
        self._target = self._motor
        self._t = time.monotonic()
        self._t0 = self._t
        self._temp0 = cfg.sim_temp0_c + 1.0 if temp_c is None else temp_c
        self._lock = threading.Lock()

    def open(self) -> str:
        return "simulated EAF on the C8 focus knob"

    def close(self) -> None:
        pass

    def _advance(self) -> None:
        now = time.monotonic()
        dt, self._t = now - self._t, now
        step = self.cfg.sim_speed * dt
        d = self._target - self._motor
        self._motor = self._target if abs(d) <= step else self._motor + math.copysign(step, d)
        half = self.cfg.sim_backlash / 2
        if self._motor > self._mirror + half:
            self._mirror = self._motor - half
        elif self._motor < self._mirror - half:
            self._mirror = self._motor + half

    def position(self) -> int:
        with self._lock:
            self._advance()
            return int(round(self._motor))

    def mirror(self) -> int:
        with self._lock:
            self._advance()
            return int(round(self._mirror))

    def move_to(self, steps: int) -> None:
        with self._lock:
            self._advance()
            self._target = float(min(max(steps, 0), self.max))

    def is_moving(self) -> bool:
        with self._lock:
            self._advance()
            return self._motor != self._target

    def stop(self) -> None:
        with self._lock:
            self._advance()
            self._target = self._motor

    def temperature(self) -> float:
        h = (time.monotonic() - self._t0) / 3600
        return self._temp0 + self.cfg.sim_temp_rate_c_h * h

    def max_step(self) -> int:
        return self.max


class _EafInfo(ctypes.Structure):
    _fields_ = [("ID", ctypes.c_int), ("Name", ctypes.c_char * 64), ("MaxStep", ctypes.c_int)]


class EafBackend:
    """ZWO EAF (EAF_focuser.h): EAFGetNum, EAFGetID, EAFOpen, EAFGetProperty, EAFMove
    (absolute), EAFStop, EAFIsMoving, EAFGetPosition, EAFGetTemp, EAFGetMaxStep, EAFClose; 0 is
    success."""
    simulated = False

    def __init__(self, lib_path: str):
        try:
            self.lib = ctypes.CDLL(lib_path)
        except OSError as e:
            raise FocuserError(f"EAF SDK library {lib_path}: {e} (install ZWO's EAF SDK, or set optics.focuser.sdk_lib)") from None
        self.id = None
        self._max = 0

    def _ok(self, rc: int, what: str) -> None:
        if rc != 0:
            raise FocuserError(f"EAF {what}: error {rc}")

    def open(self) -> str:
        if self.lib.EAFGetNum() < 1:
            raise FocuserError("no ZWO EAF found")
        i = ctypes.c_int()
        self._ok(self.lib.EAFGetID(0, ctypes.byref(i)), "GetID")
        self._ok(self.lib.EAFOpen(i.value), "Open")
        info = _EafInfo()
        self._ok(self.lib.EAFGetProperty(i.value, ctypes.byref(info)), "GetProperty")
        self.id = i.value
        m = ctypes.c_int()
        self._max = int(info.MaxStep) if self.lib.EAFGetMaxStep(self.id, ctypes.byref(m)) != 0 else int(m.value)
        return info.Name.decode(errors="replace")

    def close(self) -> None:
        if self.id is not None:
            self.lib.EAFClose(self.id)
            self.id = None

    def position(self) -> int:
        p = ctypes.c_int()
        self._ok(self.lib.EAFGetPosition(self.id, ctypes.byref(p)), "GetPosition")
        return int(p.value)

    def move_to(self, steps: int) -> None:
        self._ok(self.lib.EAFMove(self.id, int(min(max(steps, 0), self._max or steps))), "Move")

    def is_moving(self) -> bool:
        v, hand = ctypes.c_bool(), ctypes.c_bool()
        self._ok(self.lib.EAFIsMoving(self.id, ctypes.byref(v), ctypes.byref(hand)), "IsMoving")
        return bool(v.value)

    def stop(self) -> None:
        self.lib.EAFStop(self.id)

    def temperature(self) -> float:
        t = ctypes.c_float()
        if self.lib.EAFGetTemp(self.id, ctypes.byref(t)) != 0:
            return float("nan")
        v = float(t.value)
        return v if -60 < v < 80 else float("nan")  # -273 means no probe

    def max_step(self) -> int:
        return self._max


def make_backend(cfg, sim: bool = False):
    if sim or cfg.backend == "sim":
        return SimBackend(cfg)
    return EafBackend(cfg.sdk_lib)


# -- the simulated optics, for the camera simulator --------------------------------------------------
class SimOptics:
    """What the simulated camera sees of the simulated focuser and wheel: the defocus (um at the
    focal plane, positive: focus behind the sensor) and the image shift (px) from the mirror's
    true position, the tube's temperature and the slot in the beam. A grating slot's own focus
    offset is where its spectrum focuses; its zero order focuses like an empty slot (the
    camera simulator adds each wavelength's shift, slitless.Grating.focus_shift_um)."""

    def __init__(self, settings, client):
        self.cfg = settings.optics.focuser
        self.slots = settings.optics.filter_wheel.slots
        oid = settings.optics.id
        self._lock = threading.Lock()
        self._mirror, self._temp, self._slot = None, self.cfg.sim_temp0_c, None
        s = client.session
        self._subs = [s.declare_subscriber(client.key(f"focuser/{oid}/status"), self._on_focuser),
                      s.declare_subscriber(client.key(f"filterwheel/{oid}/status"), self._on_wheel)]

    def close(self) -> None:
        for d in self._subs:
            try:
                d.undeclare()
            except Exception:  # noqa: BLE001
                pass

    def _on_focuser(self, sample) -> None:
        st = mpb.FocuserStatus()
        try:
            st.ParseFromString(sample.payload.to_bytes())
        except Exception:  # noqa: BLE001
            return
        if st.simulated:
            with self._lock:
                self._mirror = st.sim_mirror
                if math.isfinite(st.temperature_c):
                    self._temp = st.temperature_c

    def _on_wheel(self, sample) -> None:
        st = mpb.FilterWheelStatus()
        try:
            st.ParseFromString(sample.payload.to_bytes())
        except Exception:  # noqa: BLE001
            return
        with self._lock:
            self._slot = st.position if st.position >= 0 else self._slot

    def true_best(self, temp_c: float, slot: int | None) -> float:
        off = 0
        if slot is not None and 0 <= slot < len(self.slots):
            d = self.slots[slot]
            off = 0 if d.get("kind") == "grating" else int(d.get("focus_offset", 0) or 0)
        return self.cfg.sim_best + self.cfg.sim_temp_slope * (temp_c - self.cfg.sim_temp0_c) + off

    def state(self) -> dict | None:
        with self._lock:
            m, t, slot = self._mirror, self._temp, self._slot
        if m is None:
            return None
        d_steps = m - self.true_best(t, slot)
        # The mirror tilts as it moves: ~10" per 1000 steps (0.57"/px -> ~17 px), mostly in y.
        return {"defocus_um": d_steps * self.cfg.sim_um_per_step, "shift_px": (0.004 * d_steps, 0.017 * d_steps)}


# -- the service ---------------------------------------------------------------------------------------
class FocuserService:
    def __init__(self, client, backend, settings, focuser_id: str | None = None):
        self.client, self.backend, self.settings = client, backend, settings
        self.cfg = settings.optics.focuser
        self.id = focuser_id or settings.optics.id
        self.cam = self.cfg.camera
        self._lock = threading.Lock()
        self._connected, self._model, self._state, self._message = False, "", "disconnected", "starting"
        self._backlash = int(self.cfg.backlash)
        self._approach = 1 if self.cfg.approach != "in" else -1
        self._target = 0
        self._auto = bool(self.cfg.auto)
        self._last: dict | None = None          # the last autofocus run
        self._wheel: mpb.FilterWheelStatus | None = None
        self._svc: mpb.ServiceStatus | None = None
        self._cam_status: mpb.CameraStatus | None = None
        self._applied_offset: int | None = None  # the slot offset the position includes
        self._filter = ""
        self._af_thread: threading.Thread | None = None
        self._abort = threading.Event()
        self._closing = threading.Event()
        self._comp_temp: float | None = None    # temperature the last compensation was for
        self._slope, self._slope_runs = self._learn_slope()
        self._decls, self._threads = [], []
        self._wake = threading.Event()

    # -- plumbing ---------------------------------------------------------------------------
    def key(self, s: str) -> str:
        return self.client.key(f"focuser/{self.id}/{s}")

    def start(self) -> None:
        s = self.client.session
        self._pub = s.declare_publisher(self.key("status"))
        oid = self.settings.optics.id
        self._decls = [s.declare_queryable(self.key("cmd"), self._on_cmd), self._pub,
                       s.declare_subscriber(self.client.key(f"filterwheel/{oid}/status"), self._on_wheel),
                       s.declare_subscriber(self.client.key("svc/status"), self._on_svc),
                       s.declare_subscriber(self.client.key(f"camera/{self.cam}/status"), self._on_cam)]
        for fn in (self._loop, self._trigger_loop):
            t = threading.Thread(target=fn, daemon=True, name=f"focuser-{fn.__name__}")
            t.start()
            self._threads.append(t)

    def close(self) -> None:
        self._closing.set()
        self._abort.set()
        for t in self._threads + ([self._af_thread] if self._af_thread else []):
            t.join(timeout=10)
        for d in self._decls:
            try:
                d.undeclare()
            except Exception:  # noqa: BLE001
                pass
        try:
            self.backend.close()
        except Exception:  # noqa: BLE001
            pass

    def _parse(self, cls, sample):
        m = cls()
        try:
            m.ParseFromString(sample.payload.to_bytes())
        except Exception:  # noqa: BLE001
            return None
        return m

    def _on_svc(self, sample) -> None:
        m = self._parse(mpb.ServiceStatus, sample)
        if m is not None:
            with self._lock:
                self._svc = m

    def _on_cam(self, sample) -> None:
        m = self._parse(mpb.CameraStatus, sample)
        if m is not None:
            with self._lock:
                self._cam_status = m

    def _on_wheel(self, sample) -> None:
        m = self._parse(mpb.FilterWheelStatus, sample)
        if m is not None:
            with self._lock:
                self._wheel = m
            self._wake.set()

    def _set(self, **kw) -> None:
        with self._lock:
            for k, v in kw.items():
                setattr(self, "_" + k, v)

    def _on_cmd(self, query) -> None:
        cmd = mpb.FocuserCommand()
        try:
            cmd.ParseFromString(query.payload.to_bytes() if query.payload is not None else b"")
            ok, msg = self.handle(cmd)
        except Exception as e:  # noqa: BLE001
            ok, msg = False, f"{type(e).__name__}: {e}"
        query.reply(self.key("cmd"), mpb.FocuserReply(ok=ok, message=msg).SerializeToString())
        self._publish()

    @property
    def focusing(self) -> bool:
        return self._af_thread is not None and self._af_thread.is_alive()

    def handle(self, cmd) -> tuple[bool, str]:
        which = cmd.WhichOneof("command")
        if which == "auto_refocus":
            self._set(auto=bool(cmd.auto_refocus))
            return True, f"automatic refocus {'on' if cmd.auto_refocus else 'off'}"
        if which == "backlash":
            if not 0 <= cmd.backlash <= 5000:
                return False, "backlash: 0..5000 steps"
            self._set(backlash=int(cmd.backlash))
            return True, f"backlash {cmd.backlash} steps"
        if which == "abort":
            self._abort.set()
            return True, "aborting the autofocus run" if self.focusing else "no run in progress"
        if not self._connected:
            return False, f"focuser not connected ({self._message})"
        if which == "stop":
            self._abort.set()
            self.backend.stop()
            return True, "stopped"
        if self.focusing:
            return False, "an autofocus run is in progress (abort it first)"
        if which == "move_to" or which == "move_by":
            pos = self.backend.position()
            target = cmd.move_to if which == "move_to" else pos + cmd.move_by
            threading.Thread(target=self._move_job, args=(target,), daemon=True, name="focuser-move").start()
            return True, f"moving to {target}"
        if which == "autofocus":
            self._abort.clear()
            self._af_thread = threading.Thread(target=self._autofocus_job, args=(cmd.autofocus, "requested"), daemon=True,
                                               name="autofocus")
            self._af_thread.start()
            return True, "autofocus started"
        return False, "empty command"

    # -- moves ------------------------------------------------------------------------------
    def _wait_stopped(self, timeout_s: float = 120.0) -> None:
        end = time.monotonic() + timeout_s
        while self.backend.is_moving():
            if time.monotonic() > end:
                raise FocuserError("the focuser did not stop")
            if self._abort.is_set() and self.focusing:
                self.backend.stop()
                raise _Aborted()
            time.sleep(0.05)

    def move(self, target: int) -> int:
        """Move to target, finishing in the approach direction (overshooting first when coming
        from the other side). Returns where it stopped."""
        target = int(min(max(target, 0), self.backend.max_step() or target))
        self._set(target=target, state="moving" if not self.focusing else self._state)
        pos = self.backend.position()
        if (target - pos) * self._approach < 0:
            over = target - self._approach * (self._backlash + max(50, self._backlash // 2))
            self.backend.move_to(int(min(max(over, 0), self.backend.max_step() or over)))
            self._wait_stopped()
        self.backend.move_to(target)
        self._wait_stopped()
        self._publish()  # at once: the camera simulator follows the mirror through this status
        return self.backend.position()

    def _move_job(self, target: int) -> None:
        try:
            p = self.move(target)
            self._set(state="idle", message=f"at {p}")
        except Exception as e:  # noqa: BLE001
            self._set(state="error", message=f"move failed: {e}")
        self._publish()

    # -- autofocus --------------------------------------------------------------------------
    def _measure(self, mode: str, wl: float) -> dict:
        cmd = mpb.CameraCommand(focus_measure=mpb.FocusMeasure(mode=mode, wavelength_nm=wl, frames=self.cfg.af_frames))
        out = self.client.query(f"camera/{self.cam}/cmd", cmd.SerializeToString(), timeout=30, discovery_s=3)
        if out is None:
            raise FocuserError(f"no reply from the {self.cam} camera service")
        r = mpb.CameraReply()
        r.ParseFromString(out)
        if not r.ok:
            raise FocuserError(r.message)
        return {"metric": r.focus.metric if r.focus.ok else float("nan"), "stars": r.focus.stars, "snr": r.focus.snr}

    def _slot(self):
        with self._lock:
            w = self._wheel
        if w is None or not w.connected or w.position < 0 or w.position >= len(w.slots):
            return None
        return w.slots[w.position]

    def _autofocus_job(self, req, why: str) -> None:
        try:
            res = self._autofocus(req, why)
        except _Aborted:
            res = {"ok": False, "message": "aborted"}
        except Exception as e:  # noqa: BLE001
            log.exception("autofocus")
            res = {"ok": False, "message": f"{type(e).__name__}: {e}"}
        res.setdefault("t_ns", time.time_ns())
        with self._lock:
            if res.get("positions") or self._last is None:
                self._last = res
            elif self._last is None or not res["ok"]:
                self._last = {**(self._last or {}), "ok": False, "message": res["message"], "t_ns": res["t_ns"]}
            self._state = "idle"
            self._message = res["message"]
        self._publish()

    def _autofocus(self, req, why: str) -> dict:
        slot = self._slot()
        mode = req.mode or ("spectrum" if slot is not None and slot.kind == "grating" else "stars")
        if mode not in ("stars", "spectrum"):
            raise FocuserError(f"mode must be stars or spectrum, not '{mode}'")
        if mode == "spectrum" and (slot is None or slot.kind != "grating"):
            raise FocuserError("spectrum mode needs a grating in the beam")
        wl = req.wavelength_nm or (slot.grating.focus_nm if slot is not None and slot.kind == "grating" else 0.0)
        n = req.points or self.cfg.af_points
        step = req.step or self.cfg.af_step
        if n < 5 or step < 1:
            raise FocuserError("autofocus needs 5 or more points and a step of 1 or more")
        start = self.backend.position()
        temp = self.backend.temperature()
        self._set(state="focusing", message=f"autofocus ({mode}{f' at {wl:.0f} nm' if mode == 'spectrum' else ''}): {why}")
        self._publish()
        xs_all, ms_all = [], []
        centre = start
        fit = None
        for attempt in range(3):
            xs = [int(round(centre + (i - (n - 1) / 2) * step)) for i in range(n)]
            xs = xs if self._approach > 0 else xs[::-1]
            for i, x in enumerate(xs):
                if self._abort.is_set():
                    raise _Aborted()
                self.move(x)
                time.sleep(self.cfg.af_settle_s)
                m = self._measure(mode, wl)
                xs_all.append(x)
                ms_all.append(m["metric"])
                self._set(message=f"autofocus: {i + 1}/{n} at {x}: {m['metric']:.2f} px" + (f" ({m['stars']} stars)" if mode == "stars" else ""))
                self._publish()
            fit = focusmetric.fit_vcurve(xs_all, ms_all)
            if fit["ok"] and fit["inside"]:
                break
            good = [(mm, x) for x, mm in zip(xs_all, ms_all) if math.isfinite(mm)]
            if not good:
                raise FocuserError(f"no {'stars' if mode == 'stars' else 'spectrum'} measured: is something in the field?")
            # Shift towards the lowest point (or the fit's minimum) and measure again.
            low = min(good)[1]
            centre = int(round(fit["best"])) if fit["ok"] else low
            centre = int(round(min(max(centre, low - (n - 1) * step), low + (n - 1) * step)))
        if not fit or not fit["ok"] or not fit["inside"]:
            why = (fit.get("why") if fit and not fit["ok"] else "the minimum stays outside the measured range") if fit else "no fit"
            self.move(start)
            return {"ok": False, "mode": mode, "wavelength_nm": wl, "positions": xs_all, "metrics": ms_all, "best": start,
                    "best_metric": float("nan"), "fit_a": 0.0, "fit_c": 0.0, "temperature_c": temp, "filter": slot.name if slot else "",
                    "el_deg": float("nan"), "start": start, "message": f"no focus found: {why}; back at {start}"}
        best = int(round(fit["best"]))
        p = self.move(best)
        time.sleep(self.cfg.af_settle_s)
        check = self._measure(mode, wl)
        slot_name = slot.name if slot is not None else ""
        with self._lock:
            svc = self._svc
            off = self._applied_offset or 0
        el = float(svc.target_el_deg) if svc is not None and svc.target_name else float("nan")
        res = {"t_ns": time.time_ns(), "ok": True, "mode": mode, "wavelength_nm": wl, "positions": xs_all, "metrics": ms_all,
               "best": p, "best_metric": fit["metric"], "fit_a": fit["a"], "fit_c": fit["c"], "temperature_c": temp,
               "filter": slot_name, "el_deg": el, "start": start, "check": check["metric"], "offset": off,
               "flipped": bool(svc is not None and svc.plan.mode == "flipped"),
               "message": (f"focused at {p} ({fit['metric']:.2f} px, {check['metric']:.2f} measured; moved {p - start:+d} "
                           f"steps){'' if mode == 'stars' else f' on the spectrum at {wl:.0f} nm'}")}
        self._record(res)
        self._comp_temp = temp
        return res

    # -- history and the temperature slope -------------------------------------------------------
    def _history_path(self) -> Path:
        return pointfit.state_dir() / f"{self.settings.name}-focus.jsonl"

    def _record(self, res: dict) -> None:
        try:
            p = self._history_path()
            p.parent.mkdir(parents=True, exist_ok=True)
            row = {k: res[k] for k in ("t_ns", "best", "temperature_c", "filter", "offset", "mode", "el_deg", "flipped")}
            with open(p, "a") as f:
                f.write(json.dumps(row) + "\n")
        except OSError as e:
            log.warning("focus history: %s", e)
        self._slope, self._slope_runs = self._learn_slope()

    def _learn_slope(self) -> tuple[float, int]:
        """Steps per degC from the runs of the last 30 days (positions minus their slot offset):
        needs 3 runs spanning 2 degC."""
        try:
            rows = [json.loads(line) for line in self._history_path().read_text().splitlines() if line.strip()]
        except (OSError, ValueError):
            return 0.0, 0
        cut = time.time_ns() - 30 * 86400 * NS
        pts = [(r["temperature_c"], r["best"] - (r.get("offset") or 0)) for r in rows
               if r.get("t_ns", 0) > cut and r.get("temperature_c") is not None and math.isfinite(r["temperature_c"])]
        if len(pts) < 3:
            return 0.0, len(pts)
        t, b = np.array(pts).T
        if np.ptp(t) < 2.0:
            return 0.0, len(pts)
        return float(np.polyfit(t, b, 1)[0]), len(pts)

    # -- the service's loops -------------------------------------------------------------------------
    def _loop(self) -> None:
        last_try, last_pub = 0.0, 0.0
        while not self._closing.is_set():
            if not self._connected:
                if time.monotonic() - last_try >= 5:
                    last_try = time.monotonic()
                    try:
                        model = self.backend.open()
                        self._set(connected=True, model=model, state="idle", message=f"{model} connected",
                                  target=self.backend.position())
                    except Exception as e:  # noqa: BLE001
                        self._set(message=str(e), state="disconnected")
                    self._publish()
                self._closing.wait(0.2)
                continue
            try:
                self._apply_filter_offset()
                now = time.monotonic()
                if now - last_pub >= (0.25 if self.backend.is_moving() else 1.0):
                    self._publish()
                    last_pub = now
            except Exception as e:  # noqa: BLE001
                log.warning("focuser: %s", e)
                self._set(connected=False, state="disconnected", message=f"focuser lost: {e}")
            self._wake.wait(0.1)
            self._wake.clear()

    def _apply_filter_offset(self) -> None:
        slot = self._slot()
        if slot is None:
            return
        off = int(slot.focus_offset)
        with self._lock:
            applied = self._applied_offset
            self._filter = slot.name
        if applied is None:
            self._set(applied_offset=off)  # the first slot seen: the position is taken as focused for it
            return
        if off == applied or self.focusing or self.backend.is_moving():
            return
        self._set(applied_offset=off)
        target = self.backend.position() + off - applied
        self._set(message=f"{slot.name}: focus offset {off - applied:+d} steps")
        threading.Thread(target=self._move_job, args=(target,), daemon=True, name="focuser-offset").start()

    def _trigger_loop(self) -> None:
        while not self._closing.wait(5.0):
            try:
                self._maybe_refocus()
            except Exception:  # noqa: BLE001
                log.exception("refocus triggers")

    def _allowed(self) -> str:
        """Why an automatic run must wait, or ''."""
        with self._lock:
            svc, cam = self._svc, self._cam_status
        if svc is None or svc.state != mpb.SERVICE_STATE_TRACKING:
            return "the mount is not tracking"
        if svc.target_kind in ("tle", "aircraft"):
            return "tracking a fast target"
        if cam is None or not cam.connected:
            return f"the {self.cam} camera is not connected"
        if cam.recording:
            return "the camera is recording"
        return ""

    def triggers(self, now_ns: int | None = None) -> str:
        """The trigger for a run now, or ''."""
        with self._lock:
            last, svc = self._last, self._svc
        now_ns = now_ns or time.time_ns()
        if last is None or not last.get("ok") or not last.get("positions"):
            return "no focus run yet"
        t = self.backend.temperature()
        if math.isfinite(t) and math.isfinite(last.get("temperature_c", math.nan)):
            if abs(t - last["temperature_c"]) >= self.cfg.refocus_temp_c:
                return f"temperature changed {t - last['temperature_c']:+.1f} degC"
        if (now_ns - last["t_ns"]) / NS / 60 >= self.cfg.refocus_minutes:
            return f"{self.cfg.refocus_minutes:g} min since the last run"
        if svc is not None and svc.target_name:
            el = float(svc.target_el_deg)
            if math.isfinite(last.get("el_deg", math.nan)) and abs(el - last["el_deg"]) >= self.cfg.refocus_el_deg:
                return f"elevation changed {el - last['el_deg']:+.0f} deg"
            if (svc.plan.mode == "flipped") != bool(last.get("flipped")):
                return "the mount changed side"
        return ""

    def _maybe_refocus(self) -> None:
        if not self._auto or not self._connected or self.focusing or self.backend.is_moving():
            return
        why = self.triggers()
        wait = self._allowed()
        if why and not wait:
            self._abort.clear()
            self._af_thread = threading.Thread(target=self._autofocus_job, args=(mpb.Autofocus(), why), daemon=True,
                                               name="autofocus")
            self._af_thread.start()
            return
        # Between runs: follow the temperature with the learned slope.
        if self.cfg.temp_compensation and self._slope and self._comp_temp is not None and not wait:
            t = self.backend.temperature()
            d = int(round(self._slope * (t - self._comp_temp))) if math.isfinite(t) else 0
            if abs(d) >= max(10, self.cfg.af_step // 4):
                self._comp_temp = t
                self._set(message=f"temperature compensation {d:+d} steps")
                self._move_job(self.backend.position() + d)

    def status(self) -> mpb.FocuserStatus:
        b = self.backend
        with self._lock:
            st = mpb.FocuserStatus(t_ns=time.time_ns(), focuser_id=self.id, connected=self._connected, model=self._model,
                                   simulated=bool(getattr(b, "simulated", False)), target=self._target, state=self._state,
                                   message=self._message, backlash=self._backlash, approach="out" if self._approach > 0 else "in",
                                   auto_refocus=self._auto, temp_slope_steps_per_c=self._slope, temp_slope_runs=self._slope_runs,
                                   filter_offset=self._applied_offset or 0, filter=self._filter)
            last = self._last
        if self._connected:
            try:
                st.position, st.moving = b.position(), b.is_moving()
                st.temperature_c, st.max_step = b.temperature(), b.max_step()
                if st.moving and st.state == "idle":
                    st.state = "moving"
                if hasattr(b, "mirror"):
                    st.sim_mirror = b.mirror()
            except Exception:  # noqa: BLE001
                pass
        else:
            st.temperature_c = float("nan")
        if last:
            r = st.last
            r.t_ns, r.ok, r.message = int(last.get("t_ns", 0)), bool(last.get("ok")), str(last.get("message", ""))
            if last.get("positions"):
                r.mode, r.wavelength_nm = last["mode"], float(last["wavelength_nm"] or 0)
                r.positions.extend(int(x) for x in last["positions"])
                r.metrics.extend(float(m) if math.isfinite(m) else -1.0 for m in last["metrics"])
                bm = float(last["best_metric"])
                r.best, r.best_metric, r.fit_a, r.fit_c = int(last["best"]), bm if math.isfinite(bm) else -1.0, float(last["fit_a"]), float(last["fit_c"])
                r.temperature_c, r.filter, r.el_deg, r.start = float(last["temperature_c"]), last["filter"], float(last["el_deg"]), int(last["start"])
        if self._auto:
            why, wait = (self.triggers(), self._allowed()) if self._connected else ("", "")
            st.next_refocus = (f"{why} (waiting: {wait})" if why and wait else why) or (
                f"at {self.cfg.refocus_temp_c:g} degC, {self.cfg.refocus_minutes:g} min, {self.cfg.refocus_el_deg:g} deg elevation or a side change")
        return st

    def _publish(self) -> None:
        try:
            self._pub.put(self.status().SerializeToString())
        except Exception:  # noqa: BLE001
            pass


class _Aborted(Exception):
    pass


__all__ = ["FocuserService", "SimBackend", "EafBackend", "SimOptics", "make_backend", "grating_dict"]

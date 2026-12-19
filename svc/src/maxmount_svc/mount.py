# SPDX-License-Identifier: GPL-3.0-or-later
"""Zenoh client for mount-rt (keys in schemas/zenoh-keys.md)."""
from __future__ import annotations

import json
import logging
import threading
import time

import zenoh

from .config import ZenohSettings
from .proto import mpb


class MountError(RuntimeError):
    pass


class MountClient:
    def __init__(self, settings: ZenohSettings):
        cfg = zenoh.Config()
        cfg.insert_json5("mode", json.dumps(settings.mode if settings.mode != "router" else "peer"))
        if settings.connect:
            cfg.insert_json5("connect/endpoints", json.dumps(settings.connect))
        cfg.insert_json5("scouting/multicast/enabled", json.dumps(settings.multicast_scouting))
        # No shared memory with peers on the same machine: mount-rt's raw telemetry batches
        # (~6 KB, above zenoh's shared-memory threshold) never arrived over it on the Pi, while
        # the small telemetry did (2026-12-16); with it off the link carries them in-band.
        cfg.insert_json5("transport/shared_memory/enabled", "false")
        self.prefix = f"maxmount/{settings.site}/"
        self._session = zenoh.open(cfg)
        self._lock = threading.Lock()
        self._cv = threading.Condition(self._lock)
        self._telemetry: mpb.MountTelemetry | None = None
        self._received = 0
        self._sub = self._session.declare_subscriber(self.key("mount/telemetry"), self._on_telemetry)

    def key(self, suffix: str) -> str:
        return self.prefix + suffix

    @property
    def session(self) -> zenoh.Session:
        return self._session

    def close(self) -> None:
        # Shutting down must not fail: by now the drives are disabled or the trajectory will
        # run out. Zenoh can time out closing a session whose peers have already gone.
        for fn in (self._sub.undeclare, self._session.close):
            try:
                fn()
            except Exception as e:  # noqa: BLE001
                logging.getLogger(__name__).debug("zenoh close: %s", e)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    # -- telemetry ---------------------------------------------------------------------------
    def _on_telemetry(self, sample) -> None:
        m = mpb.MountTelemetry()
        try:
            m.ParseFromString(sample.payload.to_bytes())
        except Exception:  # noqa: BLE001 - a malformed message must not kill the callback
            return
        with self._cv:
            self._telemetry = m
            self._received += 1
            self._cv.notify_all()

    def telemetry(self, timeout: float = 2.0, fresh: bool = False) -> mpb.MountTelemetry:
        """Latest telemetry; with fresh=True waits for a sample newer than the call."""
        deadline = time.monotonic() + timeout
        with self._cv:
            start = self._received
            while self._telemetry is None or (fresh and self._received == start):
                left = deadline - time.monotonic()
                if left <= 0:
                    raise MountError(f"no telemetry on {self.key('mount/telemetry')}: is mount-rt running with zenoh?")
                self._cv.wait(left)
            return self._telemetry

    def axis(self, name: str, timeout: float = 2.0):
        for a in self.telemetry(timeout).axes:
            if a.axis == name:
                return a
        raise MountError(f"mount-rt has no axis '{name}'")

    # -- commands ----------------------------------------------------------------------------
    def query(self, suffix: str, payload: bytes, timeout: float = 3.0, discovery_s: float = 5.0) -> bytes | None:
        """First reply payload of a Zenoh query, or None. A query that finds no queryable at all
        returns at once; right after start-up that can just mean routes are still being
        discovered, so it is retried for up to discovery_s. A reply, even a rejection, is
        never retried."""
        deadline = time.monotonic() + discovery_s
        while True:
            for reply in self._session.get(self.key(suffix), payload=payload, timeout=timeout):
                if reply.ok is not None:
                    return reply.ok.payload.to_bytes()
            if time.monotonic() >= deadline:
                return None
            time.sleep(0.2)

    def command(self, cmd: mpb.MountCommand, timeout: float = 3.0) -> tuple[bool, str]:
        out = self.query("mount/cmd", cmd.SerializeToString(), timeout)
        if out is None:
            raise MountError("no reply on mount/cmd: is mount-rt running?")
        r = mpb.CommandReply()
        r.ParseFromString(out)
        return r.accepted, r.message

    def sdo_read(self, axis: str, index: int, subindex: int = 0, size: int = 4, timeout: float = 3.0) -> int:
        """Service SDO read through mount-rt (only objects the axis's drive descriptor lists
        under service_sdo). Raises MountError if refused or failed."""
        m = mpb.MountCommand()
        m.sdo.axis, m.sdo.index, m.sdo.subindex, m.sdo.size = axis, int(index), int(subindex), int(size)
        r = self._reply(m, timeout)
        if not r.accepted or not r.has_value:
            raise MountError(r.message or "SDO read failed")
        return int(r.value)

    def sdo_write(self, axis: str, index: int, value: int, subindex: int = 0, size: int = 4, timeout: float = 3.0) -> None:
        """Service SDO write through mount-rt (see sdo_read). Raises MountError if refused."""
        m = mpb.MountCommand()
        m.sdo.axis, m.sdo.index, m.sdo.subindex, m.sdo.size = axis, int(index), int(subindex), int(size)
        m.sdo.write, m.sdo.value = True, int(value) & 0xFFFFFFFF
        r = self._reply(m, timeout)
        if not r.accepted:
            raise MountError(r.message or "SDO write failed")

    def _reply(self, cmd: mpb.MountCommand, timeout: float) -> "mpb.CommandReply":
        out = self.query("mount/cmd", cmd.SerializeToString(), timeout)
        if out is None:
            raise MountError("no reply on mount/cmd: is mount-rt running?")
        r = mpb.CommandReply()
        r.ParseFromString(out)
        return r

    def _simple(self, field: str, axis: str = "") -> tuple[bool, str]:
        m = mpb.MountCommand()
        sub = getattr(m, field)
        if hasattr(sub, "axis"):
            sub.axis = axis
        else:
            sub.SetInParent()
        return self.command(m)

    def enable(self, axis: str = "") -> tuple[bool, str]:
        return self._simple("enable", axis)

    def disable(self, axis: str = "") -> tuple[bool, str]:
        return self._simple("disable", axis)

    def home(self, axis: str, hint_rad: float | None = None) -> tuple[bool, str]:
        """Enables the axis and homes it (system.yaml axes[].homing). hint_rad: the axis's
        approximate position, for homing on a reference mark when mount-rt has none saved."""
        m = mpb.MountCommand()
        m.home.axis = axis
        if hint_rad is not None:
            m.home.has_hint = True
            m.home.hint_rad = float(hint_rad)
        return self.command(m)

    def set_position(self, axis: str, position_rad: float) -> tuple[bool, str]:
        """Makes a disabled axis's current position read position_rad (a manual reference, e.g.
        el levelled with a bubble level, latched as 0). Lasts until mount-rt or the drive restarts."""
        m = mpb.MountCommand()
        m.set_position.axis = axis
        m.set_position.position_rad = float(position_rad)
        return self.command(m)

    def brake(self, axis: str, release: bool) -> tuple[bool, str]:
        """Releases (axis disabled, no torque: it turns freely) or engages an axis's brake."""
        m = mpb.MountCommand()
        m.brake.axis = axis
        m.brake.release = bool(release)
        return self.command(m)

    def quick_stop(self) -> tuple[bool, str]:
        return self._simple("quick_stop")

    def fault_reset(self) -> tuple[bool, str]:
        return self._simple("fault_reset")

    def clear_trajectory(self, axis: str = "") -> tuple[bool, str]:
        return self._simple("clear_trajectory", axis)

    def excite(self, axis: str, amplitude_rad: float, f_lo_hz: float, f_hi_hz: float, period_cycles: int,
               periods: int, corner_hz: float = 0.0) -> tuple[bool, str]:
        """System identification: add a periodic multisine to one axis's command (see
        schemas/maxmount/v1/mount.proto Excite)."""
        m = mpb.MountCommand()
        m.excite.axis = axis
        m.excite.amplitude_rad = amplitude_rad
        m.excite.f_lo_hz = f_lo_hz
        m.excite.f_hi_hz = f_hi_hz
        m.excite.period_cycles = int(period_cycles)
        m.excite.periods = int(periods)
        m.excite.corner_hz = float(corner_hz)
        return self.command(m)

    def stop_excitation(self, axis: str = "") -> tuple[bool, str]:
        return self._simple("stop_excitation", axis)

    def sim_servo(self, axis: str, kp_pos: float, kv: float, ki_speed: float, accel_ff_abs: float,
                  filters: list[dict], speed_on_load: bool = False) -> tuple[bool, str]:
        """Simulator only: new servo settings for a simulated axis (accel_ff_abs in N m per
        rad/s^2; filters as {b0, b1, b2, a1, a2})."""
        m = mpb.MountCommand()
        s = m.sim_servo
        s.axis, s.kp_pos, s.kv, s.ki_speed, s.accel_ff = axis, kp_pos, kv, ki_speed, accel_ff_abs
        s.speed_on_load = bool(speed_on_load)
        for c in filters:
            s.filters.add(b0=c["b0"], b1=c["b1"], b2=c["b2"], a1=c["a1"], a2=c["a2"])
        return self.command(m)

    def raw_subscriber(self, callback):
        """Every-cycle telemetry (mount-rt zenoh.publish_raw): callback(MountTelemetryBatch).
        Returns the subscriber; undeclare() it when done."""
        def on(sample):
            b = mpb.MountTelemetryBatch()
            try:
                b.ParseFromString(sample.payload.to_bytes())
            except Exception:  # noqa: BLE001
                return
            callback(b)

        return self._session.declare_subscriber(self.key("mount/telemetry/raw"), on)

    # -- trajectories ------------------------------------------------------------------------
    def send_points(self, points: dict[str, list[tuple[int, float, float]]]) -> None:
        """points: axis -> [(t_ns, position_rad, velocity_rad_s), ...] with increasing t."""
        u = mpb.TrajectoryUpdate()
        for name, pts in points.items():
            if not pts:
                continue
            at = u.axes.add()
            at.axis = name
            for t, p, v in pts:
                q = at.points.add()
                q.t_ns = int(t)
                q.position_rad = float(p)
                q.velocity_rad_s = float(v)
        self._session.put(self.key("mount/trajectory"), u.SerializeToString())

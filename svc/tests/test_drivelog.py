# SPDX-License-Identifier: GPL-3.0-or-later
"""The drive's data logger (drivelog.py): the layout and checks against a fake memory, and a
record taken during a move through mount-rt's service SDO against its simulated drive, which
emulates the logger as decoded (sim_memory.hpp)."""
import time

import pytest

from maxmount_svc import drivelog as dl
from maxmount_svc import drivemem
from maxmount_svc.mount import MountError
from maxmount_svc.proto import mpb

from .test_drivemem import SIM_MEM
from .test_e2e_mount_rt import served  # noqa: F401 - fixture
from .test_ident import _enable


class FakeMemory:
    """Word memory with the logger: tick() is one position-loop period."""

    def __init__(self, words=None):
        self.w = dict(words or {})
        self.atime = 0
        self.armed, self.wp = None, 0

    def read(self, addr, b32=False):
        lo = self.w.get(addr, 0)
        return lo | self.w.get(addr + 1, 0) << 16 if b32 else lo

    def write(self, addr, value, b32=False):
        self.w[addr] = value & 0xFFFF
        if b32:
            self.w[addr + 1] = (value >> 16) & 0xFFFF

    def tick(self):
        self.atime += 1
        self.write(0x02C0, self.atime, True)
        ptr = self.w.get(dl.LOG_PTR, 0)
        if ptr != self.armed:
            self.armed, self.wp, self.sub = ptr, self.w.get((ptr & ~3) + 3, 0), 0
        if not ptr & 3:
            return
        b = ptr & ~3
        if self.w[b] == 0:
            return
        self.sub += 1
        if self.sub < self.w[b + 2]:
            return
        self.sub = 0
        k = b + 4
        while self.w.get(k, 0):
            self.w[self.wp] = self.w.get(self.w[k], 0)
            self.wp, k = self.wp + 1, k + 1
        self.w[b] -= 1


def test_layout_checks_and_a_record():
    vs = [dl.var("ATIME"), dl.var("IQREF")]
    p = dl.plan(vs, 50, skip=2)
    assert p.header == [50, 1, 2, 0xC100 + 5 + 3, 0x02C0, 0x02C1, 0x022F, 0]
    assert p.end == 0xC108 + 150 and p.seconds() == pytest.approx(0.1)
    assert dl.max_points(vs) == (0x10000 - 0xC108) // 3
    # Checks: alignment, RAM, the PVT buffer, a running logger.
    assert dl.problems(p, 0xC000, 15, 0) == []
    assert "multiple of 4" in dl.problems(dl.plan(vs, 50, buffer=0xC102), 0xC000, 15, 0)[0]
    assert "PVT" in " ".join(dl.problems(dl.plan(vs, 50, buffer=0xC000), 0xC000, 15, 0))
    assert "outside RAM" in " ".join(dl.problems(dl.plan(vs, 20000), 0xC000, 15, 0))
    assert "running" in " ".join(dl.problems(p, 0xC000, 15, 0xC102))
    with pytest.raises(ValueError):
        dl.var("NOPE")
    assert dl.var("X=0x1234:u16") == ("X", 0x1234, "u16")

    m = FakeMemory({dl.PVTBUFBEGIN: 0xC000, dl.PVTBUFLEN: 15, 0x022F: 0xFFF6})  # IQREF -10
    lg = dl.DriveLogger(m, p)
    lg.setup()
    lg.start()
    for _ in range(200):
        m.tick()
    assert lg.left() == 0
    lg.stop()
    d = lg.read()
    assert d["points"] == 50 and d["IQREF"] == [-10] * 50
    assert {b - a for a, b in zip(d["ATIME"], d["ATIME"][1:])} == {2}
    assert m.read(dl.LOG_PTR) == 0


def test_record_during_a_move_through_mount_rt(served):  # noqa: F811
    client, settings = served
    m = drivemem.DriveMemory(client, "el", SIM_MEM)
    p = dl.plan([dl.var("ATIME"), dl.var("APOS")], 400, skip=2)
    lg = dl.DriveLogger(m, p)
    lg.setup()  # disabled: the header may be written
    _enable(client, "el")
    # Enabled: other data writes are refused, starting and stopping the logger is not.
    with pytest.raises(MountError, match="disabled"):
        lg.setup()
    el0 = client.axis("el").act_position_rad
    t0 = time.time_ns() + 300_000_000
    client.clear_trajectory("el")
    client.send_points({"el": [(t0 + k * 50_000_000, el0 + 0.002 * k * 0.05, 0.002) for k in range(40)]})
    time.sleep(0.5)
    d = lg.run()
    assert client.axis("el").state == mpb.DRIVE_STATE_OPERATION_ENABLED
    assert d["points"] == 400
    assert {b - a for a, b in zip(d["ATIME"], d["ATIME"][1:])} == {2}  # one sample every 2 ms, exactly
    assert d["APOS"][-1] > d["APOS"][0]  # el moved up while it logged
    assert m.read(dl.LOG_PTR) == 0

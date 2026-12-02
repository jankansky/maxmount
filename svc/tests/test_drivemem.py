# SPDX-License-Identifier: GPL-3.0-or-later
"""The drive's filters and gains in its memory (drivemem.py): decoding the archived iPOS
coefficients, mount-rt's service SDO rules, and an identification with the notches bypassed
against mount-rt's simulated drive, which emulates the iPOS drive-memory objects."""
import time
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

from maxmount_svc import drivemem, ident, tuning
from maxmount_svc.mount import MountError
from maxmount_svc.proto import mpb

from .test_e2e_mount_rt import REPO, served, serve_system  # noqa: F401 - fixture
from .test_ident import _enable, _scale

SIM_MEM = yaml.safe_load((REPO / "config/drives/sim_cia402.yaml").read_text())["memory"]

# hardware/easymotion/can-f514i/maxmount_az_notched/parameters.cfg: BQ1 and BQ4.
BQ1 = {"a1": 0xBEA473FB, "a2": 0x3EA5E127, "b0": 0x3F29784A, "b1": 0xBEA473FB, "b2": 0x3F29784A}
BQ4 = {"a1": 0x3FFF26B4, "a2": 0x3F7E4FFC, "b0": 0x3F7F27FE, "b1": 0x3FFF26B4, "b2": 0x3F7F27FE}


@pytest.fixture(autouse=True)
def _state(tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))


def test_decodes_the_archived_notches():
    d = drivemem.decode(BQ1, 1000)
    assert d["type"] == "notch" and d["stable"] and d["freq_hz"] == pytest.approx(211, abs=0.5) and d["q"] == pytest.approx(0.95, abs=0.01)
    d = drivemem.decode(BQ4, 1000)
    assert d["type"] == "notch" and d["stable"] and d["freq_hz"] > 495
    lp = {k: drivemem._u(v) for k, v in ident.biquad_notch(100, 1, 1000).items()}  # sanity of _u
    assert drivemem.decode(lp, 1000)["freq_hz"] == pytest.approx(100, abs=0.1)
    lp = {k: drivemem._u(v) for k, v in tuning.biquad({"type": "lowpass", "freq_hz": 400, "q": 0.707}, 1000).items()}
    d = drivemem.decode(lp, 1000)
    assert d["type"] == "lowpass" and d["freq_hz"] == pytest.approx(400, abs=0.5)
    assert drivemem.decode({"a1": 0, "a2": 0, "b0": drivemem.ONE, "b1": 0, "b2": 0}, 1000)["type"] == "passthrough"
    bad = {**BQ1, "a2": drivemem._u(1.5)}
    assert not drivemem.decode(bad, 1000)["stable"]


def test_unverified_memory_map_writes_nothing():
    mem = dict(SIM_MEM, verified=False)
    with pytest.raises(ValueError, match="not verified"):
        drivemem.NotchesOff(object(), "az", mem)


BX_MEM = yaml.safe_load((REPO / "config/drives/technosoft_ipos4808_bx_cat.yaml").read_text())["memory"]
F515K = {i.get("name"): i for i in ET.parse(REPO / "hardware/easymotion/bx-cat-f515k/Parameters.xml").iter("item")}


def test_bx_cat_map_matches_the_f515k_variable_table():
    for f in ("technosoft_ipos4808_bx_cat.yaml", "technosoft_ipos4808_bx_cat_dual.yaml"):
        mem = yaml.safe_load((REPO / "config/drives" / f).read_text())["memory"]
        mm = drivemem.MemoryMap(mem)
        addr = lambda name: int(F515K[name].get("Address"), 16)  # noqa: E731
        assert mm.bq_count == addr("IQREF_BQ_INI") and mm.bq_count_speed == addr("SPDREF_BQ_INI")
        for g, a in mm.gains.items():
            assert a == addr(g), g
        for k in range(mm.bq_max):
            for c in drivemem.COEFFS:
                assert mm.bq_base + mm.bq_stride * k + 2 * drivemem.COEFFS.index(c) == addr(f"BQ{k + 1}{c.upper()}_F")


class FakeDrive:
    """The iPOS memory objects over a word dict (no mount-rt): factory F515K values."""

    def __init__(self, words: dict[int, int]):
        self.words, self.cfg = dict(words), 0x84

    def sdo_write(self, axis, index, value, subindex=0, size=4):
        assert index == 0x2064, "the fake only reads"
        self.cfg = value

    def sdo_read(self, axis, index, subindex=0, size=4):
        assert index == 0x2066 and (self.cfg >> 2) & 3 == 1
        a = self.cfg >> 16
        v = self.words.get(a, 0)
        return v | (self.words.get(a + 1, 0) << 16) if self.cfg & 1 else v


def _factory() -> dict[int, int]:
    w = {}
    for name, it in F515K.items():
        if it.get("Address") is None or it.get("HexValue") is None:
            continue
        a, v = int(it.get("Address"), 16), int(it.get("HexValue"), 16)
        w[a] = v & 0xFFFF
        if it.get("Type") in ("LONG", "ULONG", "FIXED"):
            w[a + 1] = v >> 16
    return w


def test_factory_drive_reads_its_speed_reference_low_pass():
    m = drivemem.DriveMemory(FakeDrive(_factory()), "az", BX_MEM)
    snap = m.snapshot()
    d = drivemem.describe(snap, m.map)
    assert d["filters"] == [] and d["speed_count"] == 1
    (lp,) = d["speed_filters"]
    assert lp["k"] == 1 and lp["chain"] == "speed" and lp["type"] == "lowpass"
    assert lp["freq_hz"] == pytest.approx(400, abs=0.5) and lp["q"] == pytest.approx(0.707, abs=0.01)
    assert d["gains"] == {"KPP": 0x5DEE, "KIP": 0x4B25, "KPS": 0x685D, "KIS": 0x7D3D}
    assert drivemem.problems(snap, m.map) == []
    with pytest.raises(ValueError, match="no notch"):  # the low-pass is not touched
        with drivemem.NotchesOff(m.client, "az", dict(BX_MEM, verified=True)):
            pass


def test_filters_on_both_chains_are_not_changed():
    w = _factory()
    w[0x080D] = 2  # two current-reference notches, after the speed-reference low-pass
    for k, bq in ((1, BQ1), (2, BQ4)):
        for c, v in bq.items():
            a = 0xBF00 + 0x0C * k + 2 * drivemem.COEFFS.index(c)
            w[a], w[a + 1] = v & 0xFFFF, v >> 16
    m = drivemem.DriveMemory(FakeDrive(w), "az", BX_MEM)
    snap = m.snapshot()
    d = drivemem.describe(snap, m.map)
    assert [(f["k"], f["type"]) for f in d["filters"]] == [(2, "notch"), (3, "notch")]
    assert [f["type"] for f in d["speed_filters"]] == ["lowpass"]
    bad = drivemem.problems(snap, m.map)
    assert len(bad) == 1 and "both the speed reference" in bad[0]
    with pytest.raises(RuntimeError, match="not documented"):
        drivemem.NotchesOff(m.client, "az", dict(BX_MEM, verified=True)).__enter__()
    assert drivemem.pending("az") is None


def test_model_check_uses_the_controller_that_ran():
    cur = {"kp_pos": 12, "kv": 34, "ki_speed": 12,
           "filters": [{"type": "notch", "freq_hz": 211, "q": 0.95}, {"type": "lowpass", "freq_hz": 400, "q": 0.7}]}
    ran = tuning.measured_with(cur, {"drive_changes": {"bypassed": [{"freq_hz": 211.2}], "gain_scale": 0.5}})
    assert ran["kv"] == 17 and ran["kp_pos"] == 6 and ran["ki_speed"] == 12
    assert [f["type"] for f in ran["filters"]] == ["lowpass"]
    assert tuning.measured_with(cur, {}) is cur


def test_reads_the_simulated_drive_and_guards_writes(served):  # noqa: F811
    client, settings = served
    m = drivemem.DriveMemory(client, "az", SIM_MEM)
    snap = m.snapshot()
    d = drivemem.describe(snap, m.map)
    assert [f["type"] for f in d["filters"]] == ["notch"] * 3
    assert [round(f["freq_hz"]) for f in d["filters"]] == [211, 369, 422]
    assert drivemem.problems(snap, m.map) == []
    _enable(client, "az")
    # mount-rt: data writes only with the axis disabled; the address register never EEPROM.
    with pytest.raises(MountError, match="disabled"):
        m.write(0x0267, 1)
    with pytest.raises(MountError, match="0x2064"):
        client.sdo_write("az", 0x2064, (0x0267 << 16) | 0x88)
    with pytest.raises(MountError, match="service_sdo"):
        client.sdo_write("az", 0x6040, 0, size=2)
    assert m.snapshot() == snap


def test_identification_with_the_notches_bypassed(served):  # noqa: F811
    client, settings = served
    _enable(client, "az")
    m = drivemem.DriveMemory(client, "az", SIM_MEM)
    before = m.snapshot()
    # Smaller than a normal high-band run (the notches no longer hold the drive's torque down
    # at the modes) and up to 480 Hz, so the 422 Hz mode has a shoulder above it.
    hb = ident.IdentSpec("az", amplitude_arcsec=0.75, f_lo_hz=100, f_hi_hz=480, corner_hz=0, periods=12)
    msgs = []
    with drivemem.NotchesOff(client, "az", SIM_MEM, 0.5, say=msgs.append) as ch:
        assert drivemem.pending("az") is not None
        assert client.axis("az").state == mpb.DRIVE_STATE_OPERATION_ENABLED
        during = drivemem.describe(m.snapshot(), m.map)
        assert [f["type"] for f in during["filters"]] == ["passthrough"] * 3
        assert during["gains"]["KPS"] == 0x2000
        res = ident.run(client, hb, _scale("az"), dt=0.001)
    assert [round(b["freq_hz"]) for b in ch["bypassed"]] == [211, 369, 422]
    # Restored exactly, the axis enabled again, nothing left to restore.
    assert m.snapshot() == before and drivemem.pending("az") is None
    assert client.axis("az").state == mpb.DRIVE_STATE_OPERATION_ENABLED
    # With the notches out of the way the torque reaches every mode: no dropouts, the 211 and
    # 369 Hz modes, and the weak 422 Hz one (a notch masks it in a normal measurement) stands
    # well measured above the dip below it (it is too weak for the 8 dB peak finder).
    assert not res["torque_dropouts_hz"] and not res["warnings"], (res["torque_dropouts_hz"], res["warnings"])
    peaks = [d["freq_hz"] for d in res["resonances"]]
    for f0 in (211, 369):
        assert any(abs(f - f0) < 0.03 * f0 for f in peaks), (f0, res["resonances"])
    f = np.array(res["freq_hz"])
    acc = np.array(res["modes"]["load"]["accelerance_db"])
    rel = np.array(res["plant_load"]["rel_err"])
    top = (f > 410) & (f < 440)
    k = int(np.argmax(np.where(top, acc, -np.inf)))
    assert abs(f[k] - 424) < 8 and rel[k] < 0.05, (f[k], rel[k])
    assert acc[k] - acc[(f > 395) & (f < 415)].min() > 6


def test_no_notches_no_change(served):  # noqa: F811
    client, settings = served
    m = drivemem.DriveMemory(client, "el", SIM_MEM)
    before = m.snapshot()
    with pytest.raises(ValueError, match="no notch"):
        with drivemem.NotchesOff(client, "el", SIM_MEM):
            pass
    assert m.snapshot() == before and drivemem.pending("el") is None


def test_restore_after_an_interruption(served):  # noqa: F811
    client, settings = served
    m = drivemem.DriveMemory(client, "az", SIM_MEM)
    before = m.snapshot()
    off = drivemem.NotchesOff(client, "az", SIM_MEM)
    off.__enter__()  # as if the service died inside
    assert m.snapshot() != before and drivemem.pending("az")
    msg = drivemem.restore_pending(client, "az", SIM_MEM)
    assert "restored" in msg and m.snapshot() == before and drivemem.pending("az") is None
    time.sleep(0.1)

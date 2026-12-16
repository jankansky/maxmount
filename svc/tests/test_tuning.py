# SPDX-License-Identifier: GPL-3.0-or-later
"""Controller design end to end in the simulator: measure an axis, fit the plant, check the model
against the controller in use, design, load the design into mount-rt's simulated drive, measure
again, and compare with the prediction."""
import math

import pytest

import yaml

from maxmount_svc import ident, tuning

from .test_e2e_mount_rt import REPO, served  # noqa: F401 - fixture
from .test_ident import _enable, _scale, served_soft_belt, soft_belt  # noqa: F401 - fixture

FS = 1000.0


def _axis(name, patch=None):
    doc = yaml.safe_load((REPO / "config/systems/sim-altaz/system.yaml").read_text())
    if patch:
        patch(doc)
    a = next(x for x in doc["axes"] if x["name"] == name)
    sim = a["sim"]
    current = {**sim["servo"], "filters": sim.get("filters", [])}
    quant = {"load": 2 * math.pi / a["counts_per_rev"],
             "motor": 2 * math.pi / sim["motor_counts_per_rev"] if sim.get("motor_counts_per_rev") else None}
    return current, quant, 0.02 * sim["servo"]["torque_limit"]


def _design_and_verify(client, axis, specs, true_inertia, patch=None):
    current, quant, noise_max = _axis(axis, patch)
    _enable(client, axis)
    results = [ident.run(client, s, _scale(axis), dt=1 / FS) for s in specs]
    out = tuning.run(results, FS, current, quant=quant, noise_max=noise_max)
    assert abs(out["plant"]["inertia"] / true_inertia - 1) < 0.1, out["plant"]
    assert out["model_check"]["rms_db"] < 2.0, out["model_check"]["rms_db"]  # the model predicts what is in use
    prop = out["proposed"]
    assert prop["ok"], prop["message"]
    m = prop["margins"]
    assert m["phase_margin_deg"] >= 45 and m["ms_db"] <= 6 and m["crossover_hz"] <= FS / 8, m
    ok, msg = tuning.apply_to_sim(client, axis, prop["controller"], out["plant"]["inertia"], FS)
    assert ok, msg
    # Measured again with the new controller (at half the amplitude: a stiffer loop draws more
    # torque for the same excitation).
    again = ident.IdentSpec(**{**specs[0].__dict__, "amplitude_arcsec": specs[0].amplitude_arcsec / 2})
    after = ident.run(client, again, _scale(axis), dt=1 / FS)
    assert not after["warnings"], (after["warnings"], after["torque_peak"], prop["controller"], prop["margins"])
    pl = tuning.Plant(**out["plant"])
    check = tuning.verify(pl, prop["controller"], after, FS)
    assert check["rms_db"] < 2.0, check["rms_db"]  # measured with the new controller = predicted
    return out


def test_design_real_el(served):  # noqa: F811
    """The real el (a small motor behind 5:1): the design closes the speed loop on the load
    encoder, as the archived setup did, and the simulated drive confirms the prediction."""
    client, _ = served
    out = _design_and_verify(client, "el", [ident.IdentSpec("el", amplitude_arcsec=30, periods=8)], 0.25012)
    c = out["proposed"]["controller"]
    assert c["speed_feedback"] == "load", out["proposed"]["message"]
    assert out["proposed"]["speed_bandwidth_hz"] > 10, out["proposed"]["message"]


def test_design_el_belt_drive(served_soft_belt):  # noqa: F811
    client, _ = served_soft_belt
    out = _design_and_verify(client, "el", [ident.IdentSpec("el", amplitude_arcsec=60, periods=8)], 0.275, soft_belt)
    # The belt resonance is notched, and the design is stiffer against disturbances than the
    # configured controller, with a better phase margin.
    flt = out["proposed"]["controller"]["filters"]
    assert any(f["type"] == "notch" and abs(f["freq_hz"] - 132.7) < 4 for f in flt), flt
    cur, new = out["current"]["margins"], out["proposed"]["margins"]
    assert new["phase_margin_deg"] > cur["phase_margin_deg"], (cur, new)
    assert new["stiffness_db_1hz"] < cur["stiffness_db_1hz"], (cur, new)


def test_design_az_structural_modes(served):  # noqa: F811
    client, _ = served
    specs = [ident.IdentSpec("az", amplitude_arcsec=20, periods=8),
             ident.IdentSpec("az", amplitude_arcsec=1.5, f_lo_hz=100, f_hi_hz=450, corner_hz=0, periods=8)]
    out = _design_and_verify(client, "az", specs, 0.544)
    cur, new = out["current"]["margins"], out["proposed"]["margins"]
    assert out["proposed"]["speed_bandwidth_hz"] > 20, out["proposed"]["message"]  # the archive ran 10 Hz
    # The 422 Hz mode sits under the existing 422 Hz notch, so it cannot be measured: that notch
    # is kept rather than dropped.
    flt = out["proposed"]["controller"]["filters"]
    assert any(f.get("kept") and abs(f["freq_hz"] - 422) < 3 for f in flt), flt
    assert new["stiffness_db_1hz"] < cur["stiffness_db_1hz"] - 10, (cur, new)


def test_drive_gains_in_si_and_back():
    """The iPOS registers <-> SI (hardware/commissioning.md, "The drive's gains in physical
    units"): az's CAN set, 11,840 sin/cos lines x 1024, 1,638 current units/A, Kt 0.75."""
    ds = tuning.DriveScale(kif=65520 / 40, kt=0.75, counts_per_rad=12124160 / (2 * math.pi))
    regs = {"KPP": 1966, "SFTKPP": 0, "KIP": 29, "SFTKIP": 0, "KPS": 28515, "SFTKPS": 5, "KIS": 21594, "SFTKIS": 0,
            "KFFA": 31764, "SFTAFFW": 6, "SFTKFF": 0}  # az_setup_ZR3466: 0x026E, 0x0291, 0x0270
    c = tuning.controller_from_drive(regs, ds, 0.544)
    assert c.kv == pytest.approx(24.6, rel=0.01) and c.kp_pos == pytest.approx(60.0, rel=0.001)
    assert c.ki_speed == pytest.approx(23.66, rel=0.01) and c.ki_pos == pytest.approx(885, rel=0.01)
    assert ds.full_ff(0.544) == pytest.approx(616, rel=0.01)  # EasyMotion's KFFA for Jt 0.544
    assert c.accel_ff == pytest.approx(62.04 / 616, rel=0.02)
    back = tuning.controller_to_drive(c, ds, 0.544)
    for n in ("KPP", "KIP", "KPS", "KIS", "KFFA"):
        assert abs(back[n] - regs[n]) <= 1, (n, back[n], regs[n])
    for n in ("SFTKPP", "SFTKIP", "SFTKPS", "SFTKIS"):
        assert back[n] == regs[n], n
    assert back["SFTAFFW"] == 6 and back["SFTKFF"] == 0
    assert tuning.pack(1.0) == (32767, 0) and tuning.pack(27.85) == (round(32767 * 27.85 / 32), 5)
    with pytest.raises(ValueError):
        tuning.pack(1e6)

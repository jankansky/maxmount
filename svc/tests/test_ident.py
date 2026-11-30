# SPDX-License-Identifier: GPL-3.0-or-later
"""System identification: notch coefficients as the drive stores them, and end to end against
mount-rt's simulated axes (config/systems/sim-altaz: az 0.544 kg m^2 with modes at 211, 369
and 422 Hz; el a 5:1 belt drive with the real Hudson rotor, its belt resonance far above the
band). A "soft belt" variant of el (motor side 0.025 kg m^2: load antiresonance 40 Hz,
resonance 133 Hz, a motor-encoder speed loop) exercises in-band belt features."""
import math
import time

import pytest
import yaml

from maxmount_svc import ident
from maxmount_svc.proto import mpb

from .test_e2e_mount_rt import REPO, served, serve_system  # noqa: F401 - fixture

SOFT_BELT = {"two_mass": {"motor_inertia": 0.025, "load_inertia": 0.25, "stiffness": 15791, "zeta": 0.03},
             "servo": {"kp_pos": 10, "kv": 6, "ki_speed": 10, "torque_limit": 10, "rated_torque": 1,
                       "speed_feedback": "motor"},
             "filters": [{"type": "lowpass", "freq_hz": 40, "q": 0.707}]}


def soft_belt(doc):
    el = next(a for a in doc["axes"] if a["name"] == "el")
    el["sim"].update(SOFT_BELT)


@pytest.fixture
def served_soft_belt(tmp_path):
    with serve_system(tmp_path, soft_belt) as s:
        yield s


def test_notch_matches_the_archived_drive_setup():
    # hardware/easymotion/can-f514i/maxmount_az_notched/parameters.cfg: BQ1 at 211 Hz, Q 0.95.
    h = {k.upper(): ident.float_hex(v) for k, v in ident.biquad_notch(211, 0.95, 1000).items()}
    assert h == {"A1": "0xBEA473FB", "A2": "0x3EA5E127", "B0": "0x3F29784A", "B1": "0xBEA473FB", "B2": "0x3F29784A"}


def _scale(axis):
    doc = yaml.safe_load((REPO / "config/systems/sim-altaz/system.yaml").read_text())  # scaling only
    a = next(x for x in doc["axes"] if x["name"] == axis)
    return ident.axis_scale({"name": axis, "counts_per_rev": a["counts_per_rev"]}, a)


def _enable(client, axis):
    ok, msg = client.enable(axis)
    assert ok, msg
    for _ in range(50):
        if client.axis(axis).state == mpb.DRIVE_STATE_OPERATION_ENABLED:
            return
        time.sleep(0.1)
    raise AssertionError(f"{axis} did not enable")


def test_identifies_the_real_el(served):  # noqa: F811
    """The real el: the C8 side's inertia, and nothing in band (the belt resonance is far above;
    the motor encoder, 16\" per count, resolves little of the motor's motion)."""
    client, settings = served
    _enable(client, "el")
    # 30": the Hudson's 4.8 N m peak at the load (60" makes the drive limit)
    res = ident.run(client, ident.IdentSpec("el", amplitude_arcsec=30, periods=8), _scale("el"), dt=0.001)
    assert not res["warnings"], res["warnings"]
    assert res["inertia"] == pytest.approx(0.25012, rel=0.1), res["inertia"]
    assert res["resonances"] == [], res["resonances"]


def test_identifies_the_el_belt_drive(served_soft_belt):  # noqa: F811
    client, settings = served_soft_belt
    _enable(client, "el")
    spec = ident.IdentSpec("el", amplitude_arcsec=60, periods=12)
    res = ident.run(client, spec, _scale("el"), dt=0.001)
    assert not res["warnings"], res["warnings"]
    assert res["inertia"] == pytest.approx(0.275, rel=0.1), res["inertia"]
    # The 133 Hz belt resonance, seen by the load encoder (0.08" counts). The motor encoder
    # (16" per count behind the 5:1 belt, like the Hudson's 4000 lines) cannot resolve the
    # motor's motion at this amplitude: its points are marked unusable rather than reported.
    peaks = [d["freq_hz"] for d in res["modes"]["load"]["resonances"]]
    assert any(abs(f - 132.7) < 3 for f in peaks), res["modes"]["load"]["resonances"]
    assert len(res["resonances"]) == 1 and abs(res["resonances"][0]["freq_hz"] - 132.7) < 3, res["resonances"]
    assert res["modes"]["motor"]["good_fraction"] < res["modes"]["load"]["good_fraction"]
    # Anything reported as an antiresonance is the real one (40 Hz on the motor side).
    assert all(abs(d["freq_hz"] - 40.0) < 2.5 for d in res["antiresonances"]), res["antiresonances"]
    assert res["modes"]["load"]["good_fraction"] > 0.3, res["modes"]["load"]["good_fraction"]
    assert res["tracking"]["bandwidth_hz"] is None or res["tracking"]["bandwidth_hz"] > 5, res["tracking"]
    assert any(abs(n["freq_hz"] - 133) < 10 for n in res["notches"])


def test_identifies_the_az_modes(served):  # noqa: F811
    client, settings = served
    _enable(client, "az")
    # Full band, shaped: the inertia and the strong 211 Hz mode.
    res = ident.run(client, ident.IdentSpec("az", amplitude_arcsec=20, periods=6), _scale("az"), dt=0.001)
    assert not res["warnings"], res["warnings"]
    assert res["inertia"] == pytest.approx(0.544, rel=0.1), res["inertia"]
    assert any(abs(d["freq_hz"] - 211) < 6 for d in res["resonances"]), res["resonances"]
    assert all(math.isfinite(x) for x in res["plant_load"]["mag_db"])
    # High band, flat and small: the weaker 369 and 422 Hz modes.
    hb = ident.IdentSpec("az", amplitude_arcsec=1.5, f_lo_hz=100, f_hi_hz=450, corner_hz=0, periods=12)
    res = ident.run(client, hb, _scale("az"), dt=0.001)
    assert not res["warnings"], res["warnings"]
    peaks = [d["freq_hz"] for d in res["resonances"]]
    for f0 in (211, 369):
        assert any(abs(f - f0) < 0.03 * f0 for f in peaks), (f0, res["resonances"])
    # The drive's own notches (211, 369, 422 Hz) show as torque dropouts: they remove the
    # torque at their frequency, which also hides the weak 422 Hz mode right under its notch.
    for f0 in (211, 369, 422):
        assert any(abs(f - f0) < 2 for f in res["torque_dropouts_hz"]), (f0, res["torque_dropouts_hz"])


def test_warns_when_the_drive_saturates(served):  # noqa: F811
    client, settings = served
    _enable(client, "az")
    res = ident.run(client, ident.IdentSpec("az", amplitude_arcsec=120, periods=2), _scale("az"), dt=0.001)
    assert res["saturated_fraction"] > 0.05 and "limiting" in res["warnings"][0]

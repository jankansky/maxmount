# SPDX-License-Identifier: GPL-3.0-or-later
"""Flat fields (flats.py) and the widefield camera's twilight flats."""
import math
from dataclasses import replace

import numpy as np
import pytest

from maxmount_svc import flats, widefield
from maxmount_svc.config import WidefieldSettings

DEG = math.pi / 180


def _mosaic_truth(w=240, h=160):
    resp = widefield.response(w, h, 0.3).copy()
    colour = np.empty((h, w), np.float32)
    for s, c in zip(flats.channels("RGGB"), (0.6, 1.0, 1.0, 0.4)):  # twilight is blue; the flat ignores it
        colour[s] = c
    return resp, colour


def test_combine_recovers_the_response_per_channel_and_drops_stars():
    rng = np.random.default_rng(3)
    resp, colour = _mosaic_truth()
    h, w = resp.shape
    frames = []
    for k in range(15):
        level = 6000.0 * (1 + 0.1 * (k % 4))  # the run keeps each frame's level in range
        sig = level * resp * colour
        for _ in range(8):  # stars, somewhere else every frame
            y, x = rng.integers(2, h - 2), rng.integers(2, w - 2)
            sig[y - 1:y + 2, x - 1:x + 2] += 20 * level
        sig = sig + rng.standard_normal(sig.shape).astype(np.float32) * np.sqrt(sig)
        frames.append(flats.normalise(sig, "RGGB"))
    flat, stats = flats.combine(frames, "RGGB")
    truth = resp.copy()
    for s in flats.channels("RGGB"):
        truth[s] /= np.median(truth[s])
        assert np.median(flat[s]) == pytest.approx(1.0, abs=1e-6)
    err = flat / truth - 1
    assert np.std(err) < 0.01 and np.abs(err).max() < 0.08  # no star survives the clipping
    names = [c["name"] for c in stats["channels"]]
    assert names == ["R", "G1", "G2", "B"]
    assert all(0.6 < c["corner"] < 0.85 for c in stats["channels"])
    assert "15 frames" in flats.summary(stats)


def test_next_exposure_follows_a_fading_sky():
    rate0, tau = 3000.0, 300.0           # counts per ms at t = 0, fading e-fold in 5 minutes
    full = 60000.0
    sky = lambda t: rate0 * math.exp(-t / tau)  # noqa: E731
    hist, t, e, got = [], 0.0, 1.0, []
    for _ in range(25):
        lv = sky(t + e / 2000) * e
        hist.append((t, e, lv))
        got.append(lv / full)
        t += e / 1000 + 3.0
        e = flats.next_exposure(hist, t, full, 0.1, 15000.0)
    assert all(flats.LO <= g <= flats.HI for g in got[2:])
    assert got[-1] == pytest.approx(flats.TARGET, rel=0.05)


def test_flat_spot_and_dither():
    az, el = flats.flat_spot(30 * DEG, -5 * DEG)
    assert math.degrees(az) == pytest.approx(210) and math.degrees(el) == pytest.approx(77)
    pts = [flats.dither(k, az, el) for k in range(8)]
    for a, e in pts:  # all on the ring, 0.7 deg from the spot
        d = math.acos(math.sin(e) * math.sin(el) + math.cos(e) * math.cos(el) * math.cos(a - az))
        assert math.degrees(d) == pytest.approx(flats.DITHER_DEG, rel=0.02)
    assert len({round(a, 4) for a, _ in pts}) == 8


def test_for_frame_bins_and_crops():
    flat = np.arange(16 * 12, dtype=np.float32).reshape(12, 16)
    assert np.array_equal(flats.for_frame(flat, (16, 12), 1, 16, 12), flat)
    b2 = flats.for_frame(flat, (16, 12), 2, 8, 6)
    assert b2.shape == (6, 8) and b2[0, 0] == pytest.approx(flat[:2, :2].mean())
    roi = flats.for_frame(flat, (16, 12), 1, 8, 4)
    assert roi.shape == (4, 8) and roi[0, 0] == flat[4, 4]  # centred, even origin
    assert flats.for_frame(flat, (16, 12), 1, 20, 4) is None


def test_apply_divides_the_light_and_keeps_the_pedestal():
    frame = np.array([[1200, 1200], [3200, 200]], np.uint16)
    flat = np.array([[0.5, 1.0], [2.0, 1.0]], np.float32)
    out = flats.apply(frame, flat, 200.0, 65535)
    assert out.dtype == np.uint16 and out.tolist() == [[2200, 1200], [1700, 200]]


def _sim(tmp_path, **kw):
    cfg = replace(WidefieldSettings(), width=320, height=240, exposure_ms=100.0, gain=0.0, sim_vignetting=0.3, **kw)
    cam = widefield.WidefieldSimBackend(cfg, None, time_scale=0.002)
    cam.flat_lib = flats.FlatLibrary(tmp_path / "flats")
    dark = np.full((240, 320), 200.0 * 16, np.float32)  # the simulator's bias, MONO16; no dark current
    cam.dark_model = lambda: object()
    cam._modelled = lambda shape, origin=None: (dark, 3200.0, 18.0)
    cam._bad = lambda shape, origin=None: None
    return cam


def _truth():
    t = widefield.response(320, 240, 0.3).copy()
    return t / np.median(t)


def _wait(cam, timeout=60):
    cam._flat_run.join(timeout)
    assert not cam._flat_run.is_alive()


def test_flats_here_from_a_panel(tmp_path):
    cam = _sim(tmp_path)
    cam.panel_e_s = 5000.0
    assert "none yet" in cam.flat_note()
    with pytest.raises(widefield.CameraError):
        cam.twilight_flats("start")  # no mount: point it yourself and use "here"
    cam.twilight_flats("here")
    with pytest.raises(widefield.CameraError):
        cam.set("exposure_ms", "200")  # the run owns the exposure
    _wait(cam)
    assert cam.v["exposure_ms"] == 100.0  # put back
    assert cam._flat_msg.startswith("flat saved: flat_"), cam._flat_msg
    flat, hdr, p = cam.flat()
    assert hdr["NCOMBINE"] == flats.N_FRAMES and hdr["IMAGETYP"] == "Master Flat"
    err = flat / _truth() - 1
    assert np.std(err) < 0.006, np.std(err)  # 20 frames of ~1.4 % noise each
    assert "dividing by " + p.name in cam.flat_note()
    # Calibrated frames come out flat.
    raw, _t, _e = cam.frame_after(0, calibrated=False)
    sig = cam.calibrate(raw).astype(np.float32) - 3200
    raw_sig = raw.astype(np.float32) - 3200
    blocks = lambda a: a.reshape(30, 8, 40, 8).mean(axis=(1, 3))  # noqa: E731 - the light's shape, not its noise
    assert np.std(blocks(sig)) / np.mean(sig) < 0.15 * np.std(blocks(raw_sig)) / np.mean(raw_sig)
    cam.set("flat", "off")
    off = cam.calibrate(raw).astype(np.float32) - 3200
    assert np.std(blocks(off)) > 5 * np.std(blocks(sig)) and "flat off" in cam.flat_note()


def test_twilight_flats_go_round_the_flat_patch(tmp_path):
    cam = _sim(tmp_path)
    cam.panel_e_s = 20000.0
    gone = []
    cam.flat_site = object()
    cam._sun_el = lambda: (100 * DEG, -5 * DEG)
    cam._sun_rising = lambda: False
    cam.mount_goto = lambda az, el, name: gone.append((az, el, name)) or ""
    cam.mount_settled = lambda timeout: True
    cam.twilight_flats("start")
    _wait(cam)
    assert cam._flat_msg.startswith("flat saved"), cam._flat_msg
    assert len(gone) >= flats.N_FRAMES
    az0, el0 = flats.flat_spot(100 * DEG, -5 * DEG)
    for az, el, _ in gone:
        assert abs(math.degrees(el - el0)) <= flats.DITHER_DEG + 1e-6
        assert abs((az - az0 + math.pi) % (2 * math.pi) - math.pi) < 4 * DEG
    _f, hdr, _p = cam.flat()
    assert hdr["FLATSRC"] == "twilight sky" and hdr["SUNELMIN"] == pytest.approx(-5)


def test_twilight_flats_stop_when_the_mount_will_not_go(tmp_path):
    cam = _sim(tmp_path)
    cam.panel_e_s = 20000.0
    cam.flat_site = object()
    cam._sun_el = lambda: (100 * DEG, -5 * DEG)
    cam.mount_goto = lambda az, el, name: "below the horizon mask"
    cam.mount_settled = lambda timeout: True
    cam.twilight_flats("start")
    _wait(cam)
    assert "flats not saved: the mount would not go: below the horizon mask" in cam._flat_msg
    assert cam.flat() is None


def test_flats_need_the_dark_model(tmp_path):
    cfg = replace(WidefieldSettings(), width=320, height=240)
    cam = widefield.WidefieldSimBackend(cfg, None, time_scale=0.002)
    cam.flat_lib = flats.FlatLibrary(tmp_path)
    with pytest.raises(widefield.CameraError, match="dark model"):
        cam.twilight_flats("here")


def test_sim_twilight_sky_fades_with_the_sun():
    assert widefield.twilight_sky(-1 * DEG) > 1e5
    assert widefield.twilight_sky(-6 * DEG) == pytest.approx(25 + 5e5 * 10 ** -2)
    assert widefield.twilight_sky(-20 * DEG) == 25.0

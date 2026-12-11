# SPDX-License-Identifier: GPL-3.0-or-later
"""Dark frames (darks.py) and the widefield camera's use of them."""
import time
from dataclasses import replace

import numpy as np
import pytest

from maxmount_svc import darks, widefield
from maxmount_svc.config import WidefieldSettings


def test_stack_drops_each_pixels_extremes():
    s = darks.Stack()
    base = np.full((4, 5), 100, np.uint16)
    for k in range(5):
        f = base.copy()
        if k == 2:
            f[1, 1] = 4000  # a cosmic ray in one frame
        s.add(f + k)  # 100..104
    m = s.master()
    assert m.dtype == np.float32 and m[0, 0] == pytest.approx(102.0)  # mean of 101..103
    assert m[1, 1] == pytest.approx((101 + 103 + 104) / 3)  # the ray (and the lowest) left out
    with pytest.raises(ValueError):
        s.add(np.zeros((2, 2), np.uint16))


def test_subtract_keeps_the_level_and_dtype():
    dark = np.full((3, 3), 200.0, np.float32)
    dark[1, 1] = 3000.0  # a hot pixel
    frame = np.full((3, 3), 1200, np.uint16)
    frame[1, 1] = 4000
    out = darks.subtract(frame, dark, float(np.median(dark)), 65535)
    assert out.dtype == np.uint16 and out[0, 0] == 1200 and out[1, 1] == 1200
    low = darks.subtract(np.zeros((3, 3), np.uint16), dark, 200.0, 65535)
    assert low.min() == 0  # clipped, not wrapped


def test_library_round_trip(tmp_path):
    lib = darks.DarkLibrary(tmp_path)
    key = darks.dark_key("RAW16", 1, "full", 4000, 3)
    assert key == "RAW16_bin1_full_4000ms_3.0dB" and lib.get(key) is None
    m = np.arange(12, dtype=np.float32).reshape(3, 4)
    lib.save(key, m, [("NCOMBINE", 20), ("CCD-TEMP", 21.5)])
    d, med, hdr = lib.get(key)
    assert np.allclose(d, m) and med == pytest.approx(5.5) and int(hdr["NCOMBINE"]) == 20
    assert "+3.5 °C" in darks.temp_text(25.0, hdr["CCD-TEMP"]) and "new darks" in darks.temp_text(25.0, hdr["CCD-TEMP"])
    assert darks.temp_text(float("nan"), 20.0) == ""


def test_widefield_sim_darks_remove_hot_pixels(tmp_path):
    """The simulated camera (lens capped while taking darks): a master from 5 frames at the
    current settings, then frames with the hot pixels gone; other settings have no master."""
    cfg = replace(WidefieldSettings(), width=320, height=240, exposure_ms=2000.0, gain=6.0, sim_hot_pixels=True)
    cam = widefield.WidefieldSimBackend(cfg, None, time_scale=0.002)
    cam.dark_lib = darks.DarkLibrary(tmp_path)
    hot = widefield.hot_pixels(cfg.width, cfg.height) > 10
    assert hot.any()
    raw, _t, _e = cam.frame_after(time.time_ns(), calibrated=False)
    assert np.median(raw[hot]) > np.median(raw) + 100  # hot pixels stand out
    active, note = cam.dark_status()
    assert not active and note.startswith("no master dark for 2000 ms, 6 dB")
    cam.set("take_darks", "5")
    assert cam.dark_status()[0] and cam.capped
    with pytest.raises(widefield.CameraError):
        cam.set("gain", "3")  # no settings changes while taking darks
    cam._dark_job.finished.wait(30)
    time.sleep(0.05)
    active, note = cam.dark_status()
    assert not active and not cam.capped and "master dark saved" in note and "subtracting master dark of 5 frames" in note
    assert (tmp_path / "dark_MONO16_bin1_full_2000ms_6.0dB.fits").exists()
    cal, _t, _e = cam.frame_after(time.time_ns())
    sky = np.median(cal)
    assert abs(np.median(cal[hot]) - sky) < 0.2 * (np.median(raw[hot]) - np.median(raw))  # hot pixels gone
    assert abs(sky - np.median(raw)) < 0.05 * np.median(raw)  # the level kept
    cam.set("dark", "off")
    off, _t, _e = cam.frame_after(time.time_ns())
    assert np.median(off[hot]) > np.median(off) + 100 and "not subtracting" in cam.dark_status()[1]
    cam.set("dark", "on")
    cam.set("gain", "3")  # no master at these settings: frames pass through
    assert "no master dark" in cam.dark_status()[1]
    shot = cam.capture(0, None, False)
    assert "DARKFILE" not in shot.files[0][1][:2880].decode()
    cam.set("gain", "6")
    shot = cam.capture(0, None, False)
    assert "dark_MONO16_bin1_full_2000ms_6.0dB.fits" in shot.files[0][1][:2880].decode()
    with pytest.raises(widefield.CameraError):
        cam.set("take_darks", "2")


def test_widefield_sim_dark_sweep_and_model(tmp_path):
    """A (reduced) dark sweep into <darks>/sweeps, the model fitted after it, and the model's
    dark subtracted at settings with no master; the settings come back afterwards."""
    cfg = replace(WidefieldSettings(), width=320, height=240, exposure_ms=1500.0, gain=4.0, sim_hot_pixels=True)
    cam = widefield.WidefieldSimBackend(cfg, None, time_scale=0.002)
    cam.dark_lib = darks.DarkLibrary(tmp_path)
    cam.SWEEP_GAINS_DB, cam.SWEEP_EXPOSURES, cam.SWEEP_CHECKS = (0, 6, 12), ((0, 3), (500, 3), (2000, 3)), ()
    cam.SWEEP_SUBSECOND = ()
    assert "no dark model" in cam.dark_status()[1]
    cam.set("dark_sweep", "start")
    assert cam.dark_status()[0] and "dark sweep" in cam.dark_status()[1]
    with pytest.raises(widefield.CameraError):
        cam.set("gain", "3")
    cam._sweep.join(60)
    for _ in range(200):
        if not cam._fitting:
            break
        time.sleep(0.05)
    active, note = cam.dark_status()
    assert not active and "dark model from 9 masters" in note, note
    assert len(list((tmp_path / "sweeps").rglob("dark_*.fits"))) == 9 and (tmp_path / "darkmodel.npz").exists()
    assert cam.v["exposure_ms"] == 1500.0 and cam.v["gain"] == 4.0  # restored
    hot = widefield.hot_pixels(cfg.width, cfg.height) > 10
    cam.set("dark", "off")
    raw, _t, _e = cam.frame_after(time.time_ns())
    cam.set("dark", "on")
    cal, _t, _e = cam.frame_after(time.time_ns())
    assert "the dark model's dark" in cam.dark_status()[1]
    assert abs(np.median(cal[hot]) - np.median(cal)) < 0.1 * (np.median(raw[hot]) - np.median(raw))
    assert "darkmodel.npz" in cam.capture(0, None, False).files[0][1][:2880].decode()


def test_widefield_sim_find_offset():
    """Find offset: from a bias that clips (offset 1, as the real ASI224MC's default) to the
    lowest offset whose bias sits 5 sigma of read noise clear of zero at 30 dB (the simulated
    read noise is 3.5 e- x 0.25 x 10^(30/20) = 27.7 counts: offset ~139); the other settings
    come back, the offset stays."""
    cfg = replace(WidefieldSettings(), width=320, height=240, exposure_ms=1500.0, gain=4.0)
    cam = widefield.WidefieldSimBackend(cfg, None, time_scale=0.002, offset=1)
    assert any(s["name"] == "offset" for s in cam.settings()) and cam.dark_key().endswith("_o1")
    cam.set("find_offset", "start")
    assert cam.dark_status()[0]
    with pytest.raises(widefield.CameraError):
        cam.set("gain", "3")
    cam._sweep.join(60)
    active, note = cam.dark_status()
    assert not active and "Set cameras.widefield.offset" in note, note
    assert 134 <= cam.v["offset"] <= 146 and f"offset: {cam.offset}" in note
    assert cam.v["exposure_ms"] == 1500.0 and cam.v["gain"] == 4.0 and not cam.capped
    with pytest.raises(widefield.CameraError):
        widefield.WidefieldSimBackend(cfg, None).set("find_offset", "start")  # no offset setting


def test_fill_bad_keeps_the_mosaic_colour():
    f = np.zeros((8, 8), np.uint16)
    f[0::2, 0::2], f[0::2, 1::2], f[1::2, 0::2], f[1::2, 1::2] = 100, 200, 300, 400  # RGGB-like
    f[4, 4] = 9000
    bad = np.zeros_like(f, bool)
    bad[4, 4] = True
    out = darks.fill_bad(f, bad, step=2)
    assert out[4, 4] == 100 and out.dtype == f.dtype and f[4, 4] == 9000
    assert darks.fill_bad(f, np.zeros_like(bad)) is f

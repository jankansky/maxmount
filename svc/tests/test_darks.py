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

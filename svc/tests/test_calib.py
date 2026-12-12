# SPDX-License-Identifier: GPL-3.0-or-later
"""The shared calibration (calib.py) on the C8's camera: darks for a moving ROI, flats per filter."""
import numpy as np
import pytest

from maxmount_svc import darks, flats
from maxmount_svc.zwo import ZwoSimBackend

W = H = 3008


def _cam(tmp_path):
    cam = ZwoSimBackend(model="ASI533MM")
    cam.set("image_type", "RAW16")
    cam.dark_lib = darks.DarkLibrary(tmp_path / "darks")
    cam.flat_lib = flats.FlatLibrary(tmp_path / "flats")
    return cam


def _master(cam, roi="full", shape=(H, W), base=1000.0):
    y, x = np.mgrid[0:shape[0], 0:shape[1]].astype(np.float32)
    dark = base + 0.01 * x + 0.02 * y  # a gradient: cropping in the wrong place shows
    key = darks.dark_key("RAW16", 1, roi, cam.v["exposure_ms"], cam.cal_gain_db()) + f"_o{cam.offset}"
    cam.dark_lib.save(key, dark, [("NCOMBINE", 20), ("DATE-OBS", "2026-12-11T20:00:00"), ("CCD-TEMP", -10.0)])
    return dark


def test_gain_and_keys_follow_the_sdk_units(tmp_path):
    cam = _cam(tmp_path)
    cam.set("gain", "100")
    assert cam.cal_gain_db() == pytest.approx(10.0)
    assert cam.dark_key() == "RAW16_bin1_640x480_10ms_10.0dB_o8"
    assert cam.full_dark_key() == "RAW16_bin1_full_10ms_10.0dB_o8"
    assert cam.bayer == "" and ZwoSimBackend().bayer == "RGGB"


def test_a_full_frame_master_follows_a_moved_roi(tmp_path):
    cam = _cam(tmp_path)
    dark = _master(cam)
    origin = (104, 2002)  # the tracker moved the ROI
    crop = dark[2002:2002 + 480, 104:104 + 640]
    frame = np.rint(crop + 500).astype(np.uint16)
    out = cam.calibrate(frame, origin)
    ped = float(np.median(crop))
    assert np.abs(out.astype(np.float32) - (500 + ped)).max() <= 1  # flat: the gradient is gone
    # Centred ROI: an exact master for these settings wins over the full-frame one.
    exact = _master(cam, roi="640x480", shape=(480, 640), base=3000.0)
    out = cam.calibrate(np.rint(exact + 500).astype(np.uint16))
    assert np.abs(out.astype(np.float32) - (500 + np.median(exact))).max() <= 1
    cam.set("dark", "off")
    assert cam.calibrate(frame, origin) is frame


def test_flats_are_per_filter(tmp_path):
    cam = _cam(tmp_path)
    _master(cam, base=0.0)
    y, x = np.mgrid[0:H, 0:W].astype(np.float32)
    flat = 1.0 + 0.2 * (x / W - 0.5)
    cam.flat_lib.save(flat, [("NCOMBINE", 40), ("DATE-OBS", "2026-12-11T20:00:00")], key="r'")
    cam.flat_lib.save(np.ones((H, W), np.float32), [("NCOMBINE", 10)], key="")  # the camera's unkeyed one
    assert [p.name.split("_")[1] for p in cam.flat_lib.files("r'")] == ["r"]
    assert len(cam.flat_lib.files("")) == 1
    cam.set_filter("L", "filter")
    assert cam.flat() is None and "none for L yet" in cam.cal_note()
    cam.set_filter("r'", "filter")
    assert cam.flat() is not None
    origin = (1200, 1000)
    light = 2000 * flat[1000:1480, 1200:1840]
    dark = 0.01 * x[1000:1480, 1200:1840] + 0.02 * y[1000:1480, 1200:1840]
    frame = np.rint(light + dark).astype(np.uint16)
    out = cam.calibrate(frame, origin).astype(np.float32) - float(np.median(dark))
    assert np.abs(out - 2000).max() <= 2
    note = cam.cal_note()
    assert "subtracting a master dark of 20 frames" in note and "\nFlat: dividing by flat_r_" in note
    hdr = cam.calib_headers()
    assert hdr["DARKFILE"] == "dark_RAW16_bin1_full_10ms_20.0dB_o8.fits"  # the full-frame master the ROI is cut from
    assert hdr["FLATFILE"].startswith("flat_r_")


def test_status_carries_the_notes(tmp_path):
    cam = _cam(tmp_path)
    busy, note = cam.dark_status()
    assert not busy and note.startswith("no master dark for these settings") and "\nFlat: none yet" in note
    names = [s["name"] for s in cam.settings()]
    assert "dark" in names and "flat" in names


def _sweep_cam(tmp_path, leak=False):
    cam = ZwoSimBackend(model="ASI533MM")
    cam.sensor = (320, 240)  # small frames: a quick sweep and fit
    cam.set("roi", "full")
    cam.time_scale = 0.0005
    cam.dark_lib = darks.DarkLibrary(tmp_path / "darks")
    cam.SWEEP_EXPOSURES = ((0, 6), (1000, 5), (3000, 5), (10000, 4))
    cam.SWEEP_SUBSECOND = ((10, 4), (100, 4), (999, 4))
    cam.set("cooler", "on")
    cam.set("target_temp_c", "-10")
    cam.ambient_c, cam._temperature = 15.0, -10.0
    cam.COOLER_HOLD_S = 0
    cam.set_filter("L", "filter")
    turned = []

    def wheel_to(t):
        before = cam.filter_name
        turned.append(t)
        if t == "dark" and not leak:
            cam.set_filter("Blank", "dark")
        else:
            cam.set_filter("Blank" if t == "dark" else t, "filter")  # a "blank" that lets the sky in
        return True, "", before

    cam.wheel_to = wheel_to
    return cam, turned


def _wait_sweep(cam, timeout=300):
    import time
    end = time.monotonic() + timeout
    while (cam._sweep.is_alive() or cam._fitting) and time.monotonic() < end:
        time.sleep(0.1)
    assert not cam._sweep.is_alive() and not cam._fitting


def test_dark_sweep_through_the_blank_then_the_model(tmp_path):
    cam, turned = _sweep_cam(tmp_path)
    cam.set("gain", "150")
    cam.dark_sweep("start")
    with pytest.raises(Exception, match="taking darks or flats"):
        cam.set("gain", "50")  # the sweep owns the settings
    busy, note = cam.dark_status()
    assert busy and note.startswith("dark sweep")
    _wait_sweep(cam)
    assert turned == ["dark", "L"] and cam.filter_name == "L"  # the wheel came back
    assert cam.v["gain"] == 150 and cam.v["roi"] == "full" and cam.v["image_type"] == "RAW8"  # put back
    sweeps = list((tmp_path / "darks" / "sweeps").iterdir())
    assert len(sweeps) == 1 and len(list(sweeps[0].glob("dark_*.fits"))) == 2 * 7
    assert "light gets in" not in cam._sweep_msg
    assert "dark sweep done: 14 masters" in cam._sweep_msg and "dark model from 14 masters" in cam._sweep_msg, cam._sweep_msg
    m = cam.dark_model()
    assert m is not None and m.adc_bits == 12  # (the simulator has no sub-second glow to find)
    # The model's dark now calibrates frames at any exposure through the blank.
    cam.set_filter("Blank", "dark")
    cam.set("exposure_ms", "5000")
    frame = cam._frame()
    out = cam.calibrate(frame).astype(np.float32)
    assert np.std(out) < 0.5 * np.std(frame.astype(np.float32))  # the hot pixels are gone


def test_a_leaking_blank_is_reported(tmp_path):
    cam, _ = _sweep_cam(tmp_path, leak=True)
    cam.sweep_gains = (100,)
    cam.SWEEP_EXPOSURES, cam.SWEEP_SUBSECOND = ((0, 4), (10000, 3)), ()
    cam.dark_sweep("start")
    _wait_sweep(cam)
    assert "dark sweep done: 2 masters" in cam._sweep_msg and "light gets in? 10 s at gain 100" in cam._sweep_msg, cam._sweep_msg


def test_dark_sweep_refusals(tmp_path):
    cam, _ = _sweep_cam(tmp_path)
    cam.wheel_to = None
    with pytest.raises(Exception, match="capped"):
        cam.dark_sweep("start")
    cam.set("cooler", "off")
    with pytest.raises(Exception, match="cooler"):
        cam.dark_sweep("capped")
    with pytest.raises(Exception, match="start, capped, quick"):
        cam.dark_sweep("now")


def test_model_keeps_its_adc_depth(tmp_path):
    from maxmount_svc import darkmodel
    z = np.zeros((4, 4), np.float32)
    m = darkmodel.DarkModel(z, z, z, np.array([0.0]), np.array([1.0]), -10.0, 6.0, False, 8, adc_bits=14)
    assert m.lsb == 4.0
    p = m.save(tmp_path / "m.npz")
    assert darkmodel.DarkModel.read(p).adc_bits == 14


def test_sweep_waits_for_the_cooler_to_hold(tmp_path):
    """The cooler overshoots and swings back: frames start only after the sensor has stayed
    within the tolerance for COOLER_HOLD_S, counted again after each excursion."""
    import time
    cam, _ = _sweep_cam(tmp_path)
    cam.COOLER_HOLD_S, cam.COOLER_POLL_S = 0.3, 0.02
    temps = iter([3.0, -10.7, -10.4, -9.3, -10.1] + [-10.0] * 1000)
    seen = []

    def update():
        cam._temperature = next(temps)
        seen.append(cam._temperature)

    cam._update_cooler = update
    t0 = time.monotonic()
    assert cam._wait_cooler() == ""
    assert time.monotonic() - t0 >= 0.3
    assert -9.3 in seen and len(seen) >= 5 + 10  # held after the excursion, not from the first -10.7
    # One that never settles gives up with a reason.
    cam.COOLER_SETTLE_S = 0.1
    cam._update_cooler = lambda: setattr(cam, "_temperature", 5.0)
    assert "did not settle" in cam._wait_cooler()


def _flats_cam(tmp_path):
    """The sweep camera with a dark model fitted (through the blank), a flat library and a wheel."""
    cam, turned = _sweep_cam(tmp_path)
    cam.set("gain", "150")
    cam.flat_lib = flats.FlatLibrary(tmp_path / "flats")
    cam.dark_sweep("start")
    _wait_sweep(cam)
    assert cam.dark_model() is not None, cam._sweep_msg
    cam.wheel_slots = lambda: [("L", "filter"), ("r'", "filter"), ("SA200", "grating"), ("Blank", "dark")]
    turned.clear()
    cam.PANEL_FLAT_FRAMES = 16
    return cam, turned


def _blocks(a, k=16):
    h, w = (a.shape[0] // k) * k, (a.shape[1] // k) * k
    return a[:h, :w].reshape(h // k, k, w // k, k).mean(axis=(1, 3))


def test_panel_flats_per_filter_recover_the_response(tmp_path):
    cam, turned = _flats_cam(tmp_path)
    full = 4095 * 3.6 * 10 ** (-150 / 200)  # e- at full scale, gain 150 (the simulator's 12 bits)
    cam.panel_e_ms = 0.40 * full / 2500     # 40 % in 2.5 s
    cam.focus_position = 1234
    cam.set("roi", "320x240")
    cam.panel_flats("start")
    _wait_sweep(cam)
    msg = cam._sweep_msg
    assert msg.startswith("panel flats done: L (16 × ") and "r' (16 × " in msg and "failed" not in msg, msg
    assert turned == ["L", "r'", "L"] and cam.filter_name == "L"  # every filter, then back
    assert cam.v["roi"] == "320x240" and cam.v["exposure_ms"] == 10 and cam.v["flat"] == "on"  # put back
    resp = cam.panel_response()
    for f in ("L", "r'"):
        flat, hdr, p = cam.flat_lib.latest(f)
        assert hdr["FLATSRC"] == "panel" and hdr["FILTER"] == f and hdr["FOCUSPOS"] == 1234 and hdr["NCOMBINE"] == 16
        assert 1000 <= hdr["EXPTIME"] * 1000 <= 6000 and 0.25 <= hdr["FLATLEV"] <= 0.6
        ratio = _blocks(flat) / _blocks(resp / np.median(resp[60:180, 80:240]))
        assert np.abs(ratio - 1).max() < 0.01, np.abs(ratio - 1).max()  # vignetting and the donut, to 1 %
    # The flat calibrates the panel's light flat; moving the focus is flagged.
    cam.set_filter("r'", "filter")
    assert "dividing by flat_r_" in cam.cal_note() and "focuser" not in cam.cal_note()
    cam.focus_position = 2000
    assert "taken at focuser 1234, now 2000" in cam.cal_note()


def test_panel_flats_refusals_and_a_too_bright_panel(tmp_path):
    cam, _ = _flats_cam(tmp_path)
    with pytest.raises(Exception, match="no slot V"):
        cam.panel_flats("V")
    cam.set_filter("Blank", "dark")
    with pytest.raises(Exception, match="not a filter"):
        cam.panel_flats("here")
    cam.set_filter("L", "filter")
    cam.panel_e_ms = 10.0  # saturated even at 1 s
    cam.panel_flats("here")
    _wait_sweep(cam)
    assert "failed: L:" in cam._sweep_msg and "dim the panel" in cam._sweep_msg, cam._sweep_msg
    cam.panel_e_ms = 0.0   # the panel is off
    cam.panel_flats("L")
    _wait_sweep(cam)
    assert "is the panel on?" in cam._sweep_msg, cam._sweep_msg
    assert cam.flat_lib.latest("L") is None

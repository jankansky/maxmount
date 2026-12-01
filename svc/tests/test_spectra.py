# SPDX-License-Identifier: GPL-3.0-or-later
"""Spectrum integrations and their reduction (specrec.py, specreduce.py) with the simulated
ASI533MM and SA200: darks (the opaque slot: hot pixels only), an object and a standard star
recorded as cut-outs, then reduced: dark subtracted, frames aligned on the zero order and
clipped, the wavelength scale refined on the Balmer lines and the oxygen A band, the
instrument response from the standard, and an ARAS / AVSpec FITS file with its keywords."""
import json
import math
import time

import numpy as np
import pytest

from maxmount_svc import fitsio, slitless, specreduce, zwo
from maxmount_svc.config import Site, SpectraSettings

SITE = {"lat_deg": 40.0, "lon_deg": -105.0, "height_m": 1600.0}  # a made-up test site


class _Settings:
    spectra = SpectraSettings(observer="Test Observer", obscode="TOB", site_name="Test site", avspec_equipment="C8 SA200")


def _wait(rec, timeout=60):
    assert rec.wait(timeout), "the integration did not finish"


@pytest.fixture(scope="module")
def sessions(tmp_path_factory):
    """Darks, an object and a standard, recorded from the simulated camera."""
    d = tmp_path_factory.mktemp("spec")
    b = zwo.ZwoSimBackend(model="ASI533MM")
    g = slitless.Grating(200, 40, 0.0, 3.76)
    h = g.home()
    b.sky, b.sky_kind = (lambda: (h[0], h[1], h[0], h[1])), (lambda: "radec")
    b.optics = lambda: {"defocus_um": 340.0, "shift_px": (0.0, 0.0)}  # the spectrum in focus at 650 nm
    b.open()
    for name, value in (("roi", "3008x512"), ("exposure_ms", "40"), ("gain", "100"), ("image_type", "RAW16")):
        b.set(name, value)
    meta = {"site": SITE, "mount": {"target": "x", "az_deg": 180.0, "el_deg": 50.0, "t_ns": time.time_ns()}}
    out = {"dir": d}
    try:
        b.set_liveview(True)
        # Darks: the opaque slot.
        b.set_filter("Dark", "dark")
        rec = b.start_spec(d, "dark", dict(meta), max_frames=8)
        _wait(rec)
        b.spec_cleanup()
        assert b.v["roi"] == "3008x512"
        out["dark"] = rec.dir
        # The SA200; ROI tracking on the zero order.
        b.set_filter("SA200", "grating")
        b.set_spectro(g, "SA200")
        b.set_roi_track(True)
        t0 = time.monotonic()
        while b.extra_status().get("track_state") != "locked" and time.monotonic() - t0 < 20:
            time.sleep(0.1)
        time.sleep(1.0)
        for kind, name in (("object", "Test star"), ("standard", "Vega")):
            m = {**meta, "target": name, "mount": {**meta["mount"], "target": name}}
            rec = b.start_spec(d, kind, m, max_frames=30)
            _wait(rec)
            out[kind] = rec.dir
    finally:
        b.close()
    return out


def test_recorded_sessions(sessions):
    dark = json.loads((sessions["dark"] / "session.json").read_text())
    assert dark["kind"] == "dark" and dark["complete"] and dark["frames"] == 8
    m, hdr = fitsio.read(sessions["dark"] / "master.fits")
    assert m.shape == (3008, 3008) and hdr["NCOMBINE"] == 8
    assert float(np.percentile(m, 99.99)) > float(np.median(m)) + 50  # the hot pixels are in it
    obj = json.loads((sessions["object"] / "session.json").read_text())
    assert obj["kind"] == "object" and obj["frames"] == 30 and obj["grating"]["lines_per_mm"] == 200
    rows = [json.loads(x) for x in (sessions["object"] / "frames.jsonl").read_text().splitlines()]
    assert len(rows) == 30 and all(r["zero"] is not None for r in rows)
    cube, _ = fitsio.read(sessions["object"] / rows[0]["file"])
    assert cube.ndim == 3 and cube.shape[1] < 200 and cube.shape[2] > 2000  # cut-outs, not whole frames


def _fake_vsx(monkeypatch, tmp_path):
    from maxmount_svc import vsx

    monkeypatch.setenv("XDG_CACHE_HOME", str(tmp_path))
    monkeypatch.setattr(vsx, "_query", lambda p, t: [{"name": "V1234 Tst", "oid": 1, "ra_deg": 0.0, "dec_deg": 0.0, "type": "CST",
                                                      "sep_arcsec": None}] if p.get("Name") == "Test star" else [])


def test_reduction_to_an_aras_fits(sessions, monkeypatch, tmp_path):
    _fake_vsx(monkeypatch, tmp_path)  # the session was recorded without a VSX check: the reduction looks it up
    opts = specreduce.Options(standard=str(sessions["standard"]))
    out = specreduce.reduce_session(sessions["object"], opts, _Settings())
    assert out["frames_used"] == 30 and out["dark"] and out["stack"]["dark_frames"] == 30
    wc = out["wavecal"]
    names = {L["line"] for L in wc["lines"]}
    assert {"H-alpha", "H-beta"} <= names and len(wc["lines"]) >= 3, wc
    assert wc["rms_nm"] < 1.0, wc
    assert 80 < out["resolution"] < 600, out["resolution"]
    assert out["unit"] == "Relative flux" and "Vega" in out["response"]
    fit = next(f for f in out["files"] if f.endswith(".fit"))
    assert "/_v1234tst_" in fit and fit.endswith("_testobserver.fit") and out["vsx"]["status"] == "found"
    data, hdr = fitsio.read(fit)
    for k in ("CRVAL1", "CDELT1", "OBJNAME", "DATE-OBS", "MID-HJD", "EXPTIME", "BSS_INST", "BSS_SITE", "BSS_RA", "BSS_DEC",
              "BSS_LAT", "BSS_ITRP", "OBSERVER", "OBSCODE", "JD", "SWCREATE"):
        assert k in hdr, k
    assert hdr["OBSERVER"] == "Test Observer" and hdr["EXPTIME2"] == "30x0.04s"
    # AVSpec (technical guide v1.4): the mandatory keywords, OBSERVER = the obscode, ISOT dates.
    av = next(f for f in out["files"] if f.endswith("_avspec.fits"))
    _, ah = fitsio.read(av)
    for k in ("SIMPLE", "BITPIX", "NAXIS", "NAXIS1", "CRVAL1", "CDELT1", "OBJNAME", "DATE-OBS", "DATE-END", "EXPTIME", "CUNIT1",
              "CTYPE1", "CRPIX1", "OBSERVER", "JD", "AAV_INST", "AAV_SITE", "AAV_ITRP"):
        assert k in ah, k
    assert ah["OBSERVER"] == "TOB" and ah["CUNIT1"] == "Angstrom" and ah["AAV_INST"] == "C8 SA200"
    import re
    assert re.fullmatch(r"\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d\.\d{3}", ah["DATE-OBS"]) and ah["JD"] == pytest.approx(hdr["JD-MID"])
    assert out["warnings"] == []
    assert hdr["CUNIT1"] == "Angstrom" and hdr["BUNIT"] == "Relative flux" and hdr["OBJNAME"] == "V1234 Tst"
    assert hdr["EXPTIME"] == pytest.approx(30 * 0.04)
    wl = hdr["CRVAL1"] + hdr["CDELT1"] * np.arange(len(data))
    # Normalised at 550 nm; H-alpha is where it belongs.
    assert float(np.median(data[(wl > 5450) & (wl < 5550)])) == pytest.approx(1.0, abs=0.05)
    m = (wl > 6480) & (wl < 6640)
    assert wl[m][np.argmin(data[m])] == pytest.approx(6563, abs=12)
    # Response-corrected: the object (the same kind of star as the standard) follows its
    # blackbody: blue to red ratio as a 9700 K star's, within 15 %.
    blue = float(np.median(data[(wl > 4550) & (wl < 4700)]))
    red = float(np.median(data[(wl > 6000) & (wl < 6200)]))
    ref = specreduce.planck_flambda(462.5, 9700) / specreduce.planck_flambda(610, 9700)
    assert blue / red == pytest.approx(float(ref), rel=0.15)
    log = json.loads((sessions["object"] / "reduced" / "reduction.json").read_text())
    assert log["frames_used"] == 30 and log["standard"]["target"] == "Vega"


def test_time_bins_and_no_standard(sessions, monkeypatch, tmp_path):
    from maxmount_svc import vsx

    monkeypatch.setenv("XDG_CACHE_HOME", str(tmp_path))
    monkeypatch.setattr(vsx, "_query", lambda p, t: [])  # not in VSX
    out = specreduce.reduce_session(sessions["object"], specreduce.Options(time_bin_s=0.5), _Settings())
    assert out["unit"] == "ADU/s" and "not removed" in out["response"]
    assert any("standard" in w for w in out["warnings"]) and any("not a VSX name" in w for w in out["warnings"])
    assert len(out["time_bins"]) >= 2 and all(len(b["files"]) == 3 for b in out["time_bins"])  # ARAS, AVSpec, CSV


def test_standard_suggestions():
    site = Site(SITE["lat_deg"], SITE["lon_deg"], SITE["height_m"])
    t = int(time.time_ns())
    s = specreduce.suggest_standards(site, t, 180.0, 50.0)
    assert s and all(-0.05 < x["bv"] < 0.08 and 3.5 < x["v"] < 6.5 and x["el_deg"] > 25 for x in s)
    assert all(abs(x["teff_k"] - 9500) < 1000 for x in s)
    assert math.isfinite(s[0]["airmass"])

# SPDX-License-Identifier: GPL-3.0-or-later
"""Measure & report: astrometry of a moving object in synthetic frames (Gaia-like stars, the
object on a known path, noise), the identification checks, ADES output, and the gateway's
Measurer end to end with canned services (no network)."""
import dataclasses
import math
import time
from pathlib import Path

import numpy as np
import pytest

from maxmount_svc import astrometry as am, identify, neo
from maxmount_svc.config import ReportingSettings, Site, load_system
from maxmount_svc.neomeasure import Measurer
from maxmount_svc.zwo import fits_bytes

from . import neo_sample


@pytest.fixture(scope="module")
def settings():
    # A fixed site, not the sim file's (which is set for demos): the synthetic object's path and
    # the measured magnitude depend on where it is seen from.
    s = load_system(Path(__file__).resolve().parents[2] / "config/systems/sim-altaz/system.yaml")
    return dataclasses.replace(s, site=Site(latitude_deg=34.2247, longitude_deg=-118.0570, height_m=1742,
                                            pressure_hpa=830, temperature_c=10))


def test_fits_round_trip():
    a = (np.arange(12 * 7, dtype=np.uint16) * 700).reshape(7, 12)
    img, hdr = am.read_fits(fits_bytes(a, {"DATE-OBS": "2026-11-29T06:00:01.250", "EXPTIME": 2.5, "BAYERPAT": "RGGB"}))
    assert np.array_equal(img, a.astype(np.float32)) and hdr["EXPTIME"] == 2.5 and hdr["BAYERPAT"] == "RGGB"
    assert am._parse_date_obs(hdr["DATE-OBS"]) % 10**9 == 250_000_000
    assert am.superpixel(img).shape == (3, 6)


def test_observer_and_parallax(settings):
    site = settings.site
    t = np.array([time.time_ns()])
    o = am.observer_gcrs_km(site, t)
    assert 6350 < np.linalg.norm(o) < 6390
    # An object 1 Earth radius above the site's zenith direction (geocentric) is seen straight up.
    ra, dec, r = am.topo_radec(site, t, o * 2)
    u = o[0] / np.linalg.norm(o[0])
    assert math.degrees(abs(dec[0] - math.asin(u[2]))) < 1e-6 and r[0] == pytest.approx(np.linalg.norm(o), rel=1e-9)


T_FIXED = 1_795_900_000_000_000_000  # a fixed time: the same sky field (and result) every run


def _series(settings, track, seed, obj_g=17.5, n=12):
    site = settings.site
    now = T_FIXED
    syn = neo_sample.Synthetic(site, now)
    mid = now + int(n * 15 / 2 * 1e9)
    ra0, dec0, _ = am.topo_radec(site, [mid], syn.at(np.array([mid])))
    stars = am.parse_vizier_tsv(neo_sample.vizier_tsv(math.degrees(ra0[0]), math.degrees(dec0[0]), 0.4, seed=seed))
    files = am.synth_series(site, syn.at, stars, now, n=n, exp_s=10, cadence_s=15, obj_g=obj_g, point_err_arcsec=40,
                            track=track, seed=seed)
    frames = []
    for name, data in files:
        img, hdr = am.read_fits(data)
        t0 = am._parse_date_obs(hdr["DATE-OBS"])
        f = am.Frame(t0 + int(hdr["EXPTIME"] / 2 * 1e9), hdr["EXPTIME"], img / hdr["EXPTIME"], hdr["XPIXSZ"], name)
        f.scale_rad_px = f.pixel_um * 1e-3 / 1280.0
        frames.append(f)
    predict = lambda t: am.topo_radec(site, np.atleast_1d(t), syn.at(np.atleast_1d(t)))[:2]  # noqa: E731
    return frames, predict, stars


@pytest.mark.parametrize("track,seed", [("object", 5), ("sidereal", 11)])
def test_measures_a_moving_object(settings, track, seed):
    """Tracking the object (stars trail) or the stars (the object trails): positions to a few
    tenths of an arcsecond, honest uncertainties, the predicted motion, the G magnitude."""
    frames, predict, stars = _series(settings, track, seed)
    res = am.measure(frames, predict, lambda ra, dec, rad: stars, unc_arcsec=20)
    assert res.ok, res.message
    assert len(res.points) >= 4
    for p in res.points:
        tr, td = predict(np.array([p.t_ns]))
        e, n = am.sky_offset_arcsec(tr[0], td[0], p.ra, p.dec)
        err = math.hypot(e, n)
        assert err < max(0.7, 3.5 * p.sig_ra_arcsec), (err, p)
        assert 0.1 <= p.sig_ra_arcsec < 1.0
        assert p.mag == pytest.approx(17.5, abs=0.5)
    assert res.detection["rate_ratio"] == pytest.approx(1.0, abs=0.05)  # the search grid; the tracklet fits the rate
    assert all(f["ok"] and f["rms_arcsec"] < 0.6 for f in res.frames if f["ok"]) and sum(f["ok"] for f in res.frames) >= 6
    fit = am.motion_fit(res.points)
    assert fit["rms_arcsec"] < 0.7
    assert res.stamp_jpeg[:2] == b"\xff\xd8"


def test_nothing_there(settings):
    frames, predict, stars = _series(settings, "object", 5, obj_g=30.0)
    res = am.measure(frames, predict, lambda ra, dec, rad: stars, unc_arcsec=20)
    assert not res.ok and "no moving object" in res.message


def test_checks_catch_misidentification(settings):
    frames, predict, stars = _series(settings, "object", 5)
    res = am.measure(frames, predict, lambda ra, dec, rad: stars, unc_arcsec=20)
    ev = {"des": "TST0001", "kind": "unconfirmed NEO"}
    good, verdict = identify.evaluate(res, ev, unc_arcsec=20, gaia_hits=[], known=[], known_err="", sats=[], sat_err="",
                                      orbit={"best_rms_arcsec": 0.2, "best_orbit": 1, "orbits": 3, "fitting": 1, "limit_arcsec": 1.5},
                                      orbit_err="")
    assert verdict.startswith("consistent"), good
    _c, verdict = identify.evaluate(res, ev, unc_arcsec=20, gaia_hits=[], known=[{"name": "433 Eros", "sep_arcsec": 3.0, "v": "12"}],
                                    known_err="", sats=[{"name": "SAT-1", "t_ns": 0, "sep_arcsec": 20}], sat_err="",
                                    orbit=None, orbit_err="offline")
    assert verdict.startswith("do not report") and "known asteroids" in verdict and "not a satellite" in verdict


def test_ades(settings):
    rep = ReportingSettings(mpc_code="Z99", submitter="A. Observer", observers="A. Observer; B. Helper", measurers="A. Observer")
    pts = [am.Point(1_795_900_000_123_456_789 + k * 30 * 10**9, math.radians(45.0 + k * 1e-3), math.radians(20.0), 0.25, 0.25,
                    10.0, 17.6, 3) for k in range(3)]
    text = am.ades_psv(pts, {"des": "TST0001", "kind": "unconfirmed NEO"}, rep)
    lines = text.strip().splitlines()
    assert lines[0] == "# version=2017" and "! mpcCode Z99" in lines and "! name B. Helper" in lines
    head = lines.index(next(ln for ln in lines if ln.startswith("permID|")))
    cols = lines[head].split("|")
    rows = [dict(zip(cols, ln.split("|"))) for ln in lines[head + 1:]]
    assert len(rows) == 3 and rows[0]["trkSub"] == "TST0001" and rows[0]["stn"] == "Z99" and rows[0]["astCat"] == "Gaia3"
    assert rows[0]["obsTime"].endswith("Z") and float(rows[1]["ra"]) == pytest.approx(45.001)
    text2 = am.ades_psv(pts, {"des": "2019 XF2", "kind": "close approach"}, ReportingSettings())
    assert "|2019 XF2||" in text2 and "! mpcCode XXX" in text2


def test_measurer_end_to_end(settings, tmp_path):
    """Synthetic frames of a NEOCP object written where the ZWO saves them, measured, checked
    against Gaia, known objects, satellites and Scout's sampled orbits, and reported."""
    feeds = neo_sample.fake_feeds(settings)
    m = Measurer(settings, feeds, tles=lambda: {}, fetch=feeds.fetch, data_root=tmp_path)
    ev = next(e for e in feeds.events() if e["des"] == "TST0001")
    # The canned list says 12' and V 19.4 (too faint for 10 x 10 s: S/N ~5); centred and brighter here.
    ev = dict(ev, unc_arcmin=0.3, vmag=17.5)
    r = m.synth(ev, "zwo", n=10, exp_s=10, cadence_s=15)
    assert r["files"] == 10 and m.frames_summary("zwo", 5)["count"] == 10
    out = m.measure(ev, "zwo", 5)
    assert out["ok"], out["message"]
    st = {c["check"]: c["status"] for c in out["checks"]}
    assert st["Fits the orbit"] == "pass" and st["Not a satellite"] == "pass" and st["Known asteroids"] == "pass", out["checks"]
    assert out["verdict"].startswith("consistent"), out["checks"]
    assert Path(out["report_file"]).exists() and "|TST0001|" in Path(out["report_file"]).read_text()
    assert out["orbit"]["best_orbit"] == 1  # Scout's middle sampled orbit is the true one

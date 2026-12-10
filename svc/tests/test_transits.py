# SPDX-License-Identifier: GPL-3.0-or-later
"""Exoplanet transits (transits.py): the lists, the time conversion, tonight's plan."""
import json
import math

import numpy as np
import pytest

from maxmount_svc import astro, transits as tr
from maxmount_svc.config import AcquireSettings, Site, TransitSettings

NS = 1_000_000_000
SITE = Site(34.2247, -118.0570, 1742, 830, 10)  # a test site (Mt Wilson), not the user's
NOW = 1_796_947_200 * NS  # 2026-12-10 04:00 UTC: night at the site

TOI_CSV = """TIC ID,TOI,SG1A,SG1B,TESS Disposition,TFOPWG Disposition,TESS Mag,RA,Dec,Epoch (BJD),Epoch (BJD) err,Period (days),Period (days) err,Duration (hours),Depth (ppm),Comments
123,1001.01,4,2,PC,PC,10.5,04:30:00.0,+20:00:00.0,2459000.5,0.001,3.5,0.00001,2.5,8000,deep
124,1002.01,4,5,PC,FP,11.0,05:00:00.0,+10:00:00.0,2459000.5,0.001,2.0,0.00001,2.0,5000,
125,1003.01,5,5,PC,,12.0,06:00:00.0,-10:30:00.0,2459000.5,0.001,0,0,2.0,5000,single
"""
EXOCLOCK = {"HAT-P-32b": {"name": "HAT-P-32b", "priority": "medium", "ra_j2000": "02:04:10.28", "dec_j2000": "+46:41:16.2",
                          "r_mag": 11.2, "v_mag": 11.4, "depth_r_mmag": 25.0, "duration_hours": 3.1, "t0_bjd_tdb": 2455867.402743,
                          "t0_unc": 0.00005, "period_days": 2.15000815, "period_unc": 1.2e-7, "min_telescope_inches": 6.0}}
NASA_CSV = """pl_name,hostname,ra,dec,sy_vmag,sy_tmag,pl_orbper,pl_orbpererr1,pl_tranmid,pl_tranmiderr1,pl_trandur,pl_trandep,pl_ratror
HAT-P-32 b,HAT-P-32,31.04,46.69,11.4,10.9,2.15,1e-7,2455867.40,0.0001,3.1,2.4,0.15
WASP-12 b,WASP-12,97.64,29.67,11.6,11.0,1.0914,1e-7,2457010.51,0.0001,3.0,1.4,0.117
"""


def test_parsers_and_merge():
    toi = tr.parse_toi(TOI_CSV)
    assert [t["name"] for t in toi] == ["TOI-1001.01"]  # the false positive and the single transit left out
    t = toi[0]
    assert t["ra_deg"] == pytest.approx(67.5) and t["dec_deg"] == pytest.approx(20.0)
    assert t["depth_ppt"] == pytest.approx(8.0) and t["priority"] == "SG1 2" and t["rank"] == 2 and t["band"] == "T"
    assert "id=123" in t["links"][0][1]
    ec = tr.parse_exoclock(json.dumps(EXOCLOCK))
    assert ec[0]["mag"] == 11.2 and ec[0]["band"] == "R" and ec[0]["depth_ppt"] == pytest.approx(23.0, abs=0.1)
    assert ec[0]["info"]["min_aperture_in"] == 6.0 and ec[0]["dec_deg"] == pytest.approx(46.6878, abs=1e-3)
    nasa = tr.parse_nasa(NASA_CSV)
    assert nasa[1]["depth_ppt"] == pytest.approx(14.0)
    names = [x["name"] for x in tr.merge(toi, ec, nasa)]
    assert names == ["TOI-1001.01", "HAT-P-32b", "WASP-12 b"]  # HAT-P-32 b from ExoClock only


def test_bjd_conversion():
    t = np.array([NOW, NOW + 90 * 86400 * NS], dtype=np.int64)
    for ra, dec in ((0.0, 0.0), (120.0, 40.0), (275.0, -30.0)):
        back = tr.bjd_to_utc_ns(tr.utc_ns_to_bjd(t, ra, dec), ra, dec)
        assert np.all(np.abs(back - t) < 0.05 * NS)
    # At the ecliptic pole there is (almost) no light-time: BJD - JD(UTC) = TT - UTC = 69.184 s.
    u1, u2 = astro.utc_jd(t)
    d = (tr.utc_ns_to_bjd(t, 270.0, 66.5607) - (u1 + u2)) * 86400
    assert np.all(np.abs(d - 69.184) < 6)  # the Sun's offset from the barycentre: a few s
    # Towards the Sun the light arrives ~499 s before the barycentre would see it, and away from it after.
    from maxmount_svc import skyframe
    s = skyframe.geocentric("sun", np.int64(NOW))
    ra = math.degrees(math.atan2(s[1], s[0])) % 360
    dec = math.degrees(math.asin(s[2] / np.linalg.norm(s)))
    d_sun = (tr.utc_ns_to_bjd(NOW, ra, dec)[0] - sum(x[0] for x in astro.utc_jd([NOW]))) * 86400 - 69.184
    d_anti = (tr.utc_ns_to_bjd(NOW, (ra + 180) % 360, -dec)[0] - sum(x[0] for x in astro.utc_jd([NOW]))) * 86400 - 69.184
    assert d_sun == pytest.approx(-491, abs=15) and d_anti == pytest.approx(491, abs=15)  # 1 au light time in December


def _target_at(tonight, t_ns, az_deg, el_deg, **kw):
    """A target that is at az/el at time t_ns, transiting then."""
    from maxmount_svc import skyframe
    R = skyframe.frame_matrix(int(t_ns), SITE)
    u = R.T @ astro.azel_to_enu(math.radians(az_deg), math.radians(el_deg))
    ra, dec = math.degrees(math.atan2(u[1], u[0])) % 360, math.degrees(math.asin(u[2]))
    x = tr._target(key="test:x", name="Test-1 b", source="NASA", ra_deg=ra, dec_deg=dec, mag=10.0, band="V",
                   t0_bjd=float(tr.utc_ns_to_bjd(t_ns, ra, dec)[0]) - 30 * 2.5, period_d=2.5, duration_h=2.5, depth_ppt=15.0,
                   t0_err_d=0.0005, period_err_d=1e-6)
    x.update(kw)
    return x


def test_tonight_finds_a_transit_at_the_right_time():
    cfg = TransitSettings()
    tn = tr.Tonight(SITE, NOW, cfg)
    assert tn.dark
    mid = tn.dark_start + 4 * 3600 * NS
    deep = _target_at(tn, mid, 180.0, 60.0)
    shallow = _target_at(tn, mid, 180.0, 60.0, key="test:y", name="Test-2 b", depth_ppt=0.5)
    low = _target_at(tn, mid, 0.0, 15.0, key="test:z", name="Test-3 b")
    rows = {r["name"]: r for r in tr.plan_transits([deep, shallow, low], tn, AcquireSettings(), 0.574)}
    r = rows["Test-1 b"]
    assert abs(r["mid_ns"] - mid) < 2 * NS and r["epoch"] == 30
    assert r["sigma_min"] == pytest.approx(math.hypot(0.0005, 30e-6) * 1440, abs=0.1)
    assert r["coverage"] == "full" and r["verdict"] == "good" and r["snr"] > 10
    assert r["egress_ns"] - r["ingress_ns"] == pytest.approx(2.5 * 3600 * NS, abs=NS)
    assert 0.5 < r["noise_10min_ppt"] < 2.0  # V 10 on 20 cm: ~0.7-1 ppt per 10 min (less scintillation at 1.7 km)
    assert rows["Test-2 b"]["verdict"] == "too shallow"
    assert "Test-3 b" not in rows  # below 30 degrees all the time
    d = tr.detail(r, tn, AcquireSettings(), 0.574)
    assert len(d["t_ns"]) == len(d["el_deg"]) == len(d["noise_ppt"])


def test_stale_ephemeris_and_aperture_and_zenith():
    cfg = TransitSettings()
    tn = tr.Tonight(SITE, NOW, cfg)
    mid = tn.dark_start + 4 * 3600 * NS
    stale = _target_at(tn, mid, 180.0, 60.0, t0_err_d=0.05)  # +-72 min
    big = _target_at(tn, mid, 180.0, 60.0, key="test:b", name="Big", source="ExoClock", info={"min_aperture_in": 14.0})
    top = _target_at(tn, mid, 90.0, 88.0, key="test:t", name="Top")
    rows = {r["name"]: r for r in tr.plan_transits([stale, big, top], tn, AcquireSettings(), 0.574)}
    assert rows["Test-1 b"]["verdict"] == "marginal" and any("ephemeris" in f for f in rows["Test-1 b"]["flags"])
    assert rows["Big"]["verdict"] == "aperture"
    assert any("zenith" in f for f in rows["Top"]["flags"])


def test_feeds_cache_and_refresh(tmp_path):
    texts = {tr.TOI_URL: TOI_CSV, tr.EXOCLOCK_URL: json.dumps(EXOCLOCK), tr.NASA_URL: NASA_CSV}
    calls = []

    def fetch(url, params, timeout):
        calls.append(url)
        return texts[url]
    f = tr.TransitFeeds(TransitSettings(), fetch, cache_dir=tmp_path)
    assert f.targets() == [] and f.age_s() == math.inf
    f.refresh()
    assert len(calls) == 3 and len(f.targets()) == 3 and f.age_s() < 5
    g = tr.TransitFeeds(TransitSettings(), fetch, cache_dir=tmp_path)  # from the disk cache, nothing fetched
    assert len(g.targets()) == 3 and len(calls) == 3 and g.feed_status()["toi"]["note"] == "cached"

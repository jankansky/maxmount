# SPDX-License-Identifier: GPL-3.0-or-later
"""NEO alerts (neo.py): feed parsing, priorities and alerts, and ephemerides turned into what
the site sees, with canned feeds (tests/neo_sample.py, no network)."""
import math
import time

import numpy as np
import pytest

from maxmount_svc import neo
from maxmount_svc.config import NeoSettings, load_system

from . import neo_sample


@pytest.fixture
def settings():
    from pathlib import Path
    return load_system(Path(__file__).resolve().parents[2] / "config/systems/sim-altaz/system.yaml")


def _wait(job, timeout=30):
    t = time.time()
    while job.state == "pending" and time.time() - t < timeout:
        time.sleep(0.05)
    return job


def test_priorities_and_alerts(settings):
    calls = []
    f = neo_sample.fake_feeds(settings, calls)
    ev = {e["des"]: e for e in f.events()}
    assert ev["TST0001"]["priority"] == "critical" and "Scout impact rating 2" in ev["TST0001"]["reasons"][0]
    assert ev["TST0001"]["source"] == "MPC NEOCP + JPL Scout" and ev["TST0001"]["ephem"] == "scout"
    assert ev["TST0002"]["priority"] == "low"
    assert ev["2099 ZZ"]["priority"] == "high" and ev["2099 ZZ"]["ca_ld"] == pytest.approx(0.002 * neo.AU_LD)
    assert ev["2099 ZY"]["priority"] == "low"  # 15.6 LD
    assert ev["2099 ZX"]["priority"] == "low" and ev["2099 ZX"]["kind"] == "impact risk"
    rows = f.events()
    assert [e["priority"] for e in rows][:2] == ["critical", "high"]  # highest first
    al = f.alerts()
    assert {a["des"] for a in al} == {"TST0001", "2099 ZZ"}
    assert {a["key"] for a in al} == {"neocp:TST0001@critical", f"{ev['2099 ZZ']['key']}@high"}
    # Only global lists went out: no coordinates in any request (Scout's sampled orbits for the
    # impact check are geocentric: observatory code 500).
    assert all(not any(k in (p or {}) for k in ("lat", "lon", "SITE_COORD")) and (p or {}).get("obs-code", "500") == "500"
               for _u, p in calls)
    # TST0001's sampled orbits were checked: one of the three is flagged as hitting the Earth.
    im = ev["TST0001"]["impact"]
    assert im["n_orbits"] == 3 and im["earth"] == pytest.approx(1 / 3) and im["moon"] == 0
    assert any("possible Earth impact" in r for r in ev["TST0001"]["reasons"])
    # Alert level critical: just the possible impactor.
    f.cfg = NeoSettings(alert_level="critical")
    assert [a["des"] for a in f.alerts()] == ["TST0001"]


def test_cache_survives_restart(settings, tmp_path):
    f = neo.NeoFeeds(settings.neo, cache_dir=tmp_path, fetch=neo_sample.make_fetch(settings.site))
    f.refresh()

    def offline(*_a):
        raise OSError("offline")

    g = neo.NeoFeeds(settings.neo, cache_dir=tmp_path, fetch=offline)
    assert {e["des"] for e in g.events()} == {e["des"] for e in f.events()}
    g.refresh()
    assert not g.feed_status()["cad"]["ok"] and g.events()  # still listed from the cache


@pytest.mark.parametrize("des", ["2099 ZZ", "TST0001"])
def test_ephemeris_seen_from_the_site(settings, des):
    """Horizons (known object) and Scout (NEOCP, sampled orbits) ephemerides give the object
    where it is from the site, parallax included (0.01 au: ~10" here, up to a degree closer in)."""
    f = neo_sample.fake_feeds(settings)
    ev = next(e for e in f.events() if e["des"] == des)
    job = _wait(f.ephemeris(ev))
    assert job.state == "ok", job.message
    sky = neo.sky_summary(settings.site, job.ephem, f.sample_now, settings.tracking.horizon_min_el_deg)
    assert sky["az_deg"] == pytest.approx(neo_sample.AZ, abs=0.02)
    assert sky["el_deg"] == pytest.approx(neo_sample.EL, abs=0.03)  # refraction ~1' at 50 deg
    assert sky["range_km"] == pytest.approx(neo_sample.DIST_AU * neo.AU_KM, rel=1e-3)
    assert 38 < sky["rate_stars_arcsec_min"] < 50  # 5 km/s across 1.5e6 km: 41"/min, plus the site's own motion
    assert 5 < sky["rate_arcsec_s"] < 25  # the mount: mostly the sky's rotation
    assert sky["up"] and sky["path"]
    near = min(sky["path"], key=lambda q: abs(q["t_ns"] - f.sample_now))  # each point has its range from the site
    assert near["range_km"] == pytest.approx(sky["range_km"], rel=0.02) and "vmag" not in near
    # Given H, each point has the estimated V: the same as Acquire's single-time estimate.
    from maxmount_svc import acquire
    from maxmount_svc.targets import EphemTarget

    sky_v = neo.sky_summary(settings.site, job.ephem, f.sample_now, settings.tracking.horizon_min_el_deg, h=22.0)
    near = min(sky_v["path"], key=lambda q: abs(q["t_ns"] - f.sample_now))
    g = EphemTarget(settings.site, job.ephem.t_ns, job.ephem.xyz_km, "neo").geocentric_km(np.array([near["t_ns"]], dtype=np.int64))[0]
    assert near["vmag"] == pytest.approx(acquire.vmag_hg(22.0, g, near["t_ns"], settings.site), abs=0.05)
    if des == "TST0001":
        assert job.ephem.impact_fraction == pytest.approx(1 / 3)
        assert "sampled orbit 1 of 3" in job.ephem.source
    assert f.ephemeris(ev) is job  # cached



def test_event_h_from_h_or_diameter():
    """H for the brightness estimate: the feeds' H, else from the diameter at albedo 0.14
    (a 140 m NEO: H ~ 22.0), else none."""
    assert neo.event_h({"h": 21.3}) == (21.3, "H")
    h, how = neo.event_h({"h": None, "diameter_km": 0.14})
    assert h == pytest.approx(5 * math.log10(1329 / (0.14 * math.sqrt(0.14))), abs=1e-9) and 21.9 < h < 22.1 and "diameter" in how
    assert neo.event_h({}) == (None, "")



def test_scout_follows_one_sampled_orbit(settings):
    """Scout lists its sampled orbits in a different order at different times; the path follows
    one of them by its idx (the one nearest the median at the start), so the range stays smooth
    (following the n-th row jumped between orbits 20 % nearer and 25 % farther)."""
    f = neo_sample.fake_feeds(settings)
    t0 = f.sample_now
    ts, xyz, note, _unc, imp = neo.scout_vectors("TST0001", t0, t0 + 3 * 3600 * 10**9, 5, fetch=f.fetch)
    rng = np.linalg.norm(xyz, axis=1)
    assert "orbit 1 of 3" in note
    assert np.max(np.abs(np.diff(rng)) / rng[1:]) < 0.01, rng[:6]
    # The median orbit: at the true distance (geocentric here, from the site there: an Earth radius).
    assert rng[0] == pytest.approx(neo_sample.DIST_AU * neo.AU_KM, abs=6500)

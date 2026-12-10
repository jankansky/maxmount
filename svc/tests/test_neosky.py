# SPDX-License-Identifier: GPL-3.0-or-later
"""Tonight's NEO observability (neosky.py): moonlight, the limiting magnitude and the verdicts."""
import math

import numpy as np
import pytest

from maxmount_svc import neosky
from maxmount_svc.config import AcquireSettings

D = math.radians


def test_moonlight():
    """No Moon: the dark sky. A full Moon 30 deg away, both high: several magnitudes brighter
    (Krisciunas & Schaefer: ~17.5-18 mag/arcsec^2 on a 21 mag/arcsec^2 sky). Farther from the
    Moon, or a crescent, less; the Moon below the horizon adds nothing."""
    dark = 21.0
    assert neosky.moon_sky_mag(dark, D(60), D(-10), D(30), 0.0) == pytest.approx(dark, abs=1e-9)
    full_near = float(neosky.moon_sky_mag(dark, D(60), D(50), D(30), 0.0))
    full_far = float(neosky.moon_sky_mag(dark, D(60), D(50), D(110), 0.0))
    crescent = float(neosky.moon_sky_mag(dark, D(60), D(50), D(30), D(120)))
    assert 17.0 < full_near < 18.5, full_near
    assert full_near < full_far < dark and full_near < crescent < dark
    assert crescent > full_near + 1.5  # a crescent is several times fainter than the full Moon


def test_limit_table_and_verdicts():
    """The limit falls as the sky brightens or the object moves faster; the verdict compares
    V with the limit at the object's best moment above the mask."""
    cfg = AcquireSettings(zp_mag=21.3, sky_mag_arcsec2=21.0)
    grid, slow = neosky.limit_table(5.0, 0.57, False, cfg)
    _g, fast = neosky.limit_table(1000.0, 0.57, False, cfg)
    assert np.all(np.diff(slow) > 0) and np.all(slow > fast)
    assert np.interp(21.0, grid, slow) == pytest.approx(19.9, abs=0.3)  # the Acquire model's figure

    class N:  # a dark night of three samples, the Moon down
        dark = True
        t = np.array([0, 600, 1200], dtype=np.int64) * 10**9
        moon_el = np.radians([-20.0, -20.0, -20.0])
        moon_az = np.zeros(3)
        moon_phase = np.zeros(3)
        moon_illum = np.ones(3)

        def moon_sep(self, az, el):
            return np.radians([90.0, 90.0, 90.0])

    el = np.radians([5.0, 40.0, 70.0])  # below the 10 deg mask, then rising
    az = np.zeros(3)
    good = neosky.assess(N(), az, el, 17.5, 5.0, 0.57, False, cfg, 10.0)
    assert good["verdict"] == "good" and good["best_ns"] == 1200 * 10**9 and good["el_deg"] == 70
    assert good["window"] == [600 * 10**9, 1200 * 10**9]
    assert neosky.assess(N(), az, el, 19.5, 5.0, 0.57, False, cfg, 10.0)["verdict"] == "marginal"
    assert neosky.assess(N(), az, el, 21.0, 5.0, 0.57, False, cfg, 10.0)["verdict"] == "too faint"
    assert neosky.assess(N(), az, np.radians([2.0, 5.0, 8.0]), 15.0, 5.0, 0.57, False, cfg, 10.0)["verdict"] == "not up"
    assert neosky.assess(N(), az, el, None, 5.0, 0.57, False, cfg, 10.0)["verdict"] == "no brightness"


def test_night_positions_match_erfa():
    """A fixed RA/Dec's az/el over the night by the frame matrices agrees with ERFA's full
    chain to well under a degree (what the verdict needs), and the night is dark."""
    import time

    from maxmount_svc import astro
    from maxmount_svc.config import load_system
    from pathlib import Path

    site = load_system(str(Path(__file__).resolve().parents[2] / "config/systems/sim-altaz/system.yaml")).site
    n = neosky.Night(site, time.time_ns())
    if not n.dark:
        pytest.skip("no dark hours ahead at the simulated site")
    az, el = n.azel_icrs(D(150.0), D(20.0))
    az2, el2 = astro.observed_from_icrs(n.t, site, D(150.0), D(20.0))
    up = el2 > D(5)  # near and below the horizon refraction is handled differently: irrelevant here
    if not up.any():
        pytest.skip("RA 10h, Dec 20 not up tonight at the simulated site")
    assert np.max(np.abs(np.degrees(el - el2)[up])) < 0.05
    assert np.all(n.sun_el < D(neosky.TWILIGHT_SUN_DEG))  # the night now includes the twilights


def test_twilight_sky():
    """Dark sky with the Sun below -18; at the zenith ~19.4 at Sun -12 and ~13.3 at -6
    (Patat et al. 2006); brighter low down and towards the Sun's azimuth; monotonic in the
    Sun's elevation."""
    dark = 21.0
    assert neosky.twilight_sky_mag(dark, 0, D(90), 0, D(-20)) == pytest.approx(dark, abs=1e-9)
    zen = [float(neosky.twilight_sky_mag(dark, 0, D(90), 0, D(h))) for h in (-18, -15, -12, -9, -6)]
    assert zen[0] == pytest.approx(dark, abs=0.01) and np.all(np.diff(zen) < 0)
    assert zen[2] == pytest.approx(19.4, abs=0.3) and zen[4] == pytest.approx(13.3, abs=0.3)
    toward = float(neosky.twilight_sky_mag(dark, D(90), D(15), D(90), D(-10)))
    away = float(neosky.twilight_sky_mag(dark, D(270), D(15), D(90), D(-10)))
    high = float(neosky.twilight_sky_mag(dark, D(90), D(60), D(90), D(-10)))
    assert toward < away and toward < high
    assert float(neosky.solar_elongation(D(90), D(15), D(90), D(-10))) == pytest.approx(D(25))


def test_dawn_object_gets_a_twilight_verdict():
    """An object low in the east at dawn, close to the Sun: measurable only in twilight. The
    verdict says so and flags the low solar elongation; a fainter one is too faint for the
    bright sky."""
    cfg = AcquireSettings(zp_mag=21.3, sky_mag_arcsec2=21.0)

    class Dawn:  # the last hour before civil twilight; the Moon down
        dark = True
        t = np.arange(7, dtype=np.int64) * 600 * 10**9
        sun_el = np.radians([-18.0, -16.0, -14.0, -12.0, -10.0, -8.0, -6.5])
        sun_az = np.radians([100.0] * 7)
        moon_el = np.radians([-30.0] * 7)
        moon_az = np.zeros(7)
        moon_phase = np.zeros(7)
        moon_illum = np.zeros(7)

        def moon_sep(self, az, el):
            return np.radians([120.0] * 7)

    az = np.radians([95.0] * 7)
    el = np.radians([2.0, 4.0, 6.0, 8.0, 11.0, 14.0, 17.0])  # out of the 10 deg mask only from Sun -10 deg
    r = neosky.assess(Dawn(), az, el, 14.0, 5.0, 0.57, False, cfg, 10.0)
    assert r["verdict"] in ("good", "marginal") and r["twilight"] and r["low_elong"]
    assert r["sky_mag"] < 19.5 and r["elong_deg"] < 40
    assert neosky.assess(Dawn(), az, el, 19.5, 5.0, 0.57, False, cfg, 10.0)["verdict"] == "too faint"


def test_too_uncertain():
    """Bright enough but with a 1-sigma position beyond half the field's short side: too
    uncertain to point at (C46YDL1: V 13, 1-sigma ~7 deg). Faint or unknown stay as they were."""
    assert neosky.apply_uncertainty({"verdict": "good"}, 408.0, 9.8) == {"verdict": "too uncertain", "unc_arcmin": 408.0, "field_arcmin": 9.8}
    assert neosky.apply_uncertainty({"verdict": "marginal"}, 6.0, 9.8)["verdict"] == "too uncertain"
    assert neosky.apply_uncertainty({"verdict": "good"}, 4.0, 9.8)["verdict"] == "good"
    assert neosky.apply_uncertainty({"verdict": "too faint"}, 408.0, 9.8)["verdict"] == "too faint"
    assert neosky.apply_uncertainty({"verdict": "good"}, None, 9.8) == {"verdict": "good"}
    assert neosky.apply_uncertainty({"verdict": "good"}, 408.0, None) == {"verdict": "good"}

# SPDX-License-Identifier: GPL-3.0-or-later
"""Observing a transit: the field (transitfield.py), the quick-look photometry
(transitphot.py) and a simulated run (transitrun.py) that must recover the injected depth."""
import math
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from maxmount_svc import astro, astrometry as am, skyframe, transitfield as tf, transitphot as tp, transitrun
from maxmount_svc.config import AcquireSettings, Site, TransitSettings

NS = 1_000_000_000
SITE = Site(34.2247, -118.0570, 1742, 830, 10)  # a test site (Mt Wilson), not the user's
MID = 1_796_961_600 * NS                         # 2026-12-10 08:00 UTC: night at the site
PIX = 0.574
SENSOR = (1536, 1536)                            # a small sensor keeps the test quick


def _radec_at(t_ns, az_deg, el_deg):
    R = skyframe.frame_matrix(int(t_ns), SITE)
    u = R.T @ astro.azel_to_enu(math.radians(az_deg), math.radians(el_deg))
    return math.degrees(math.atan2(u[1], u[0])) % 360, math.degrees(math.asin(u[2]))


def _tsv(rows):
    head = ["RA_ICRS\tDE_ICRS\tGmag\tBP-RP\tpmRA\tpmDE", "deg\tdeg\tmag\tmag\tmas/yr\tmas/yr", "-\t-\t-\t-\t-\t-"]
    return "\n".join(head + [f"{r[0]:.7f}\t{r[1]:.7f}\t{r[2]:.3f}\t{r[3]}\t{r[4]:.2f}\t{r[5]:.2f}" for r in rows])


def _fake_sky(ra, dec, seed=1):
    """A field (stars to 16 within 12') and the neighbours' cone: three planted neighbours."""
    rng = np.random.default_rng(seed)
    n = 260
    r = 12 / 60 * np.sqrt(rng.uniform(0, 1, n))
    a = rng.uniform(0, 2 * np.pi, n)
    field = [(ra, dec, 10.45, "0.80", 3.0, -4.0)]
    for k in range(n):
        rr, aa = r[k], a[k]
        if rr * 3600 < 160:  # keep the neighbourhood to the planted stars
            rr += 200 / 3600
        field.append((ra + rr * math.cos(aa) / math.cos(math.radians(dec)), dec + rr * math.sin(aa), rng.uniform(9.5, 16.0),
                      f"{rng.uniform(0.4, 1.6):.2f}", rng.normal(0, 5), rng.normal(0, 5)))
    c = math.cos(math.radians(dec))
    neb = [(ra + 60 / 3600 / c, dec, 12.0, "1.00", 0.0, 0.0),        # 60" east, 1.55 fainter: to check
           (ra, dec + 90 / 3600, 18.5, "1.20", 0.0, 0.0),            # too faint to make 12 ppt
           (ra - 5 / 3600 / c, dec + 4 / 3600, 13.0, "", 0.0, 0.0)]  # 6.4" away: inside our defocused image
    return _tsv(field), _tsv(neb)


def _row(ra, dec, depth=12.0):
    dur = 40 * 60 * NS
    return {"key": "test:x@1", "target": "test:x", "name": "Test-1 b", "source": "NASA", "mag": 10.6, "band": "V",
            "ra_deg": ra, "dec_deg": dec, "depth_ppt": depth, "duration_h": dur / NS / 3600, "mid_ns": MID,
            "ingress_ns": MID - dur // 2, "egress_ns": MID + dur // 2, "start_ns": MID - dur, "end_ns": MID + dur,
            "exp_s": 60, "verdict": "good", "flags": []}


def _fetch_for(ra, dec):
    field, neb = _fake_sky(ra, dec)
    calls = []

    def fetch(url, params, timeout):
        calls.append(params)
        return neb if float(params["-c.rm"]) < 5 else field
    return fetch, calls


def test_field_target_comparisons_and_neighbours(tmp_path):
    ra, dec = _radec_at(MID, 180, 60)
    row = _row(ra, dec)
    fetch, calls = _fetch_for(ra, dec)
    cfg = TransitSettings()
    cache = tf.FieldCache(cfg, fetch, cache_dir=tmp_path)
    f = cache.get(row, PIX, (3008, 3008), now_ns=MID)
    assert len(calls) == 2
    ch = f.chart()
    assert ch["target"]["found"] and ch["target"]["g"] == pytest.approx(10.45)
    comps = ch["comparisons"]
    assert 3 <= len(comps) <= cfg.comparisons
    keep = ch["keep_radius_arcmin"] * 60
    assert all(math.hypot(c["dx"], c["dy"]) <= keep and cfg.comp_dg_min <= c["dg"] <= cfg.comp_dg_max for c in comps)
    by = {round(n["sep_arcsec"]): n for n in ch["neighbours"]}
    assert by[60]["status"] == "to check" and by[60]["needed_pct"] == pytest.approx(1.2 * (1 + 10 ** (0.4 * 1.55)), abs=0.1)
    assert by[90]["status"] == "too faint"
    assert by[6]["status"] == "blended"
    # the disk cache: nothing fetched again
    tf.FieldCache(cfg, fetch, cache_dir=tmp_path).get(row, PIX, (3008, 3008), now_ns=MID)
    assert len(calls) == 2
    # the deepest neighbour a 12 ppt transit allows
    assert tf.neb_dg_max(12.0) == pytest.approx(2.5 * math.log10(1 / 0.012 - 1))


def test_fits_cards_round_trip():
    from maxmount_svc.zwo import fits_bytes

    img = (np.arange(12, dtype=np.uint16).reshape(3, 4) * 1000)
    data = fits_bytes(img, {"DATE-OBS": "2026-12-10T08:00:00.000", "EXPTIME": 60.0, "FILTER": "old"})
    cards = [("OBJECT", "Test-1 b", "target"), ("FILTER", "r'", ""), ("AIRMASS", 1.2345, "")]
    cards += [(f"X{i:06d}", i, "") for i in range(40)]  # past one header block
    out = tp.fits_add_cards(data, cards)
    a, hdr = am.read_fits(out)
    assert np.array_equal(a, img.astype(np.float32))
    assert hdr["OBJECT"] == "Test-1 b" and hdr["FILTER"] == "r'" and hdr["AIRMASS"] == pytest.approx(1.2345)
    assert hdr["EXPTIME"] == 60.0 and hdr["X000039"] == 39
    assert tp.sexagesimal(47.75, True) == "03 11 00.00" and tp.sexagesimal(-4.5, False) == "-04 30 00.0"


def test_plan():
    ra, dec = _radec_at(MID, 180, 60)
    row = _row(ra, dec)
    cfg = TransitSettings()
    early = transitrun.plan(row, cfg, MID - 3 * 3600 * NS, PIX, SENSOR)
    assert early["ok"] and not early["warnings"] and early["slew_ns"] == row["start_ns"] - int(cfg.lead_min * 60 * NS)
    assert early["frames"] == int((row["end_ns"] - row["start_ns"]) / NS // (60 + cfg.overhead_s))
    late = transitrun.plan(row, cfg, row["ingress_ns"] + 60 * NS, PIX, SENSOR)
    assert late["ok"] and any("after ingress" in w for w in late["warnings"])
    over = transitrun.plan(row, cfg, row["end_ns"] - 60 * NS, PIX, SENSOR)
    assert not over["ok"]
    cam = {"settings": [{"name": "gain", "max": 510}, {"name": "exposure_ms", "min": 0.032, "max": 30000}]}
    cut = transitrun.plan(row, cfg, MID - 3 * 3600 * NS, PIX, SENSOR, cam_max_s=transitrun.camera_max_exposure_s(cam))
    assert cut["exp_s"] == 30 and any("cut to the camera" in w for w in cut["warnings"])


def test_simulated_run_recovers_the_transit(tmp_path):
    ra, dec = _radec_at(MID, 180, 60)
    row = _row(ra, dec, depth=12.0)
    fetch, _calls = _fetch_for(ra, dec)
    s = SimpleNamespace(site=SITE, acquire=AcquireSettings(), transits=TransitSettings(sim_speed=1e6, defocus_fwhm_arcsec=5.0))
    fields = tf.FieldCache(s.transits, fetch, cache_dir=tmp_path / "fields")
    calls = []
    hooks = {"camera": lambda a: (True, "ok", None), "camera_status": lambda cid: None, "service_status": lambda: None,
             "track": lambda row, until: (calls.append("track") or (False, "no mount here", None)),
             "offsets": lambda a, e: (True, "ok", None), "focuser": lambda a: (True, "ok", None),
             "focuser_status": lambda: None, "wheel": lambda a: (True, "ok", None), "wheel_status": lambda: None}
    runner = transitrun.TransitRunner(s, fields, hooks, tmp_path / "zwo", sim=True)
    pl = transitrun.plan(row, s.transits, MID - 3 * 3600 * NS, PIX, SENSOR)
    jid = runner.start(row, pl, PIX, SENSOR)
    t0 = time.time()
    while runner.status(jid)["state"] in ("waiting", "running") and time.time() - t0 < 300:
        time.sleep(0.2)
    st = runner.status(jid)
    assert st["state"] == "done", st["progress"] + " | " + " / ".join(st["log"][-5:])
    assert calls == ["track"]
    lc = st["lc"]
    assert lc["n"] >= pl["frames"] - 3 and lc["comps_used"] >= 3
    d = lc["depth"]
    assert abs(d["ppt"] - 12.0) < max(3 * d["sigma_ppt"], 1.5), d
    assert d["sigma_ppt"] < 3
    assert 1.0 < lc["rms_ppt"] < 8.0
    nb = {n["name"]: n for n in lc["neighbours"]}
    assert len(nb) == 1 and next(iter(nb.values()))["verdict"] == "cleared"
    series = Path(st["dir"])
    frames = sorted(series.glob("*.fits"))
    assert len(frames) == st["frames"]
    _img, hdr = am.read_fits(frames[0].read_bytes())
    assert hdr["OBJECT"] == "Test-1 b" and hdr["TRANSIT"] == "test:x@1" and 1.0 < hdr["AIRMASS"] < 1.3
    assert (series / "lightcurve.csv").read_text().count("\n") == lc["n"] + 1
    assert (series / "summary.json").exists() and (series / "plan.json").exists()

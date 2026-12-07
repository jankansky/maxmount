# SPDX-License-Identifier: GPL-3.0-or-later
"""Transient alerts (transients.py), lunar/Earth impact checks from Scout's sampled orbits
(neo.scout_impacts) and ntfy notifications (notify.py), on canned data."""
import base64
import calendar
import json
import math
import time
from pathlib import Path

import numpy as np
import pytest

from maxmount_svc import neo, neosky, notify, skyframe, transients
from maxmount_svc.config import NeoSettings, NotifySettings, TransientSettings, load_system

NS = 1_000_000_000
SITE = load_system(str(Path(__file__).resolve().parents[2] / "config/systems/sim-altaz/system.yaml")).site


def test_healpix_nested_pixel_centres():
    """Against HEALPix's published centres: nside 1 (the 12 base pixels) and nside 2."""
    th, ph = transients.nest2ang(1, np.arange(12))
    assert np.degrees(th) == pytest.approx([48.19] * 4 + [90.0] * 4 + [131.81] * 4, abs=0.01)
    assert np.degrees(ph) == pytest.approx([45, 135, 225, 315, 0, 90, 180, 270, 45, 135, 225, 315])
    th, ph = transients.nest2ang(2, np.array([0, 1, 2, 3, 47]))
    assert np.degrees(th) == pytest.approx([70.529, 48.190, 48.190, 23.556, 109.471], abs=1e-3)
    assert np.degrees(ph) == pytest.approx([45, 67.5, 22.5, 45, 315])
    nside, ipix = transients.uniq_to_nested(np.array([4, 15, 16, 4 * 16 * 16 + 5]))
    assert list(nside) == [1, 1, 2, 16] and list(ipix) == [0, 11, 0, 5]


def _card(k, v):
    v = f"'{v}'" if isinstance(v, str) else ("T" if v is True else "F" if v is False else str(v))
    return f"{k:<8}= {v:>20}".ljust(80)


def _hdr(cards):
    s = "".join(_card(k, v) for k, v in cards) + "END".ljust(80)
    return (s + " " * (-len(s) % 2880)).encode("ascii")


def multiorder_fits(uniq, probdensity, dist_mean=40.0, dist_sd=8.0) -> bytes:
    """A minimal multi-order sky map, laid out as LIGO's (BINTABLE UNIQ K, PROBDENSITY D ...)."""
    n = len(uniq)
    data = np.zeros(n, dtype=[("UNIQ", ">i8"), ("PROBDENSITY", ">f8"), ("DISTMU", ">f8"), ("DISTSIGMA", ">f8"), ("DISTNORM", ">f8")])
    data["UNIQ"], data["PROBDENSITY"] = uniq, probdensity
    data["DISTMU"], data["DISTSIGMA"], data["DISTNORM"] = dist_mean, dist_sd, 1e-4
    prim = _hdr([("SIMPLE", True), ("BITPIX", 8), ("NAXIS", 0), ("EXTEND", True)])
    cards = [("XTENSION", "BINTABLE"), ("BITPIX", 8), ("NAXIS", 2), ("NAXIS1", 40), ("NAXIS2", n), ("PCOUNT", 0),
             ("GCOUNT", 1), ("TFIELDS", 5)]
    for i, name in enumerate(["UNIQ", "PROBDENSITY", "DISTMU", "DISTSIGMA", "DISTNORM"], 1):
        cards += [(f"TTYPE{i}", name), (f"TFORM{i}", "K" if i == 1 else "D")]
    cards += [("DISTMEAN", dist_mean), ("DISTSTD", dist_sd)]
    raw = data.tobytes()
    return prim + _hdr(cards) + raw + b"\0" * (-len(raw) % 2880)


def _night_or_skip():
    night = neosky.Night(SITE, time.time_ns())
    if not night.dark:
        pytest.skip("no dark hours ahead at the simulated site")
    return night


def _patch_map(ra_deg, dec_deg, radius_deg=3.0, nside=16, **kw):
    ipix = np.arange(12 * nside * nside)
    th, ph = transients.nest2ang(nside, ipix)
    u = np.stack([np.sin(th) * np.cos(ph), np.sin(th) * np.sin(ph), np.cos(th)], axis=-1)
    c = np.array([math.cos(math.radians(dec_deg)) * math.cos(math.radians(ra_deg)),
                  math.cos(math.radians(dec_deg)) * math.sin(math.radians(ra_deg)), math.sin(math.radians(dec_deg))])
    dens = np.where(u @ c >= math.cos(math.radians(radius_deg)), 1.0, 1e-12)
    return multiorder_fits(4 * nside * nside + ipix, dens, **kw)


def _zenith_radec(night, k):
    u = night._R[k].T @ np.array([0.0, 0.0, 1.0])  # ENU up -> ICRS
    return math.degrees(math.atan2(u[1], u[0])) % 360, math.degrees(math.asin(u[2]))


def test_skymap_visibility_and_gw_alert():
    """A sky map concentrated where tonight's zenith is: all of it visible, small 90 % area,
    the distance from the header; a BNS at 40 Mpc alerts; a retraction, a BBH, a far merger or
    a map that never rises do not."""
    night = _night_or_skip()
    k = len(night.t) // 2
    ra, dec = _zenith_radec(night, k)
    sky = transients.skymap_summary(_patch_map(ra, dec), night, 10.0)
    assert sky["dist_mpc"] == 40.0 and sky["visible_prob"] > 0.99
    assert 15 < sky["area90_deg2"] < 60  # a 3 deg cap is 28 deg2, in 13 deg2 pixels
    assert abs(sky["dec_deg"] - dec) < 2.0
    cfg = TransientSettings()
    notice = {"id": "S261207ab", "type": "preliminary", "t_ns": time.time_ns() - 3600 * NS, "significant": True,
              "group": "CBC", "p_bns": 0.95, "p_nsbh": 0.01, "p_bbh": 0.0, "p_terr": 0.04, "has_ns": 1.0,
              "has_remnant": 0.99, "url": "https://gracedb.ligo.org/superevents/S261207ab/view/"}
    a = transients.gw_alert(notice, sky, cfg, time.time_ns())
    assert a["priority"] == "high" and a["kind"] == "neutron star merger" and a["des"] == "S261207ab"
    assert "BNS merger" in a["reasons"][0] and "40 ± 8 Mpc" in a["reasons"][1]
    assert transients.kilonova_mag(40.0) == pytest.approx(17.0, abs=0.05)  # AT 2017gfo at 40 Mpc
    assert transients.gw_alert({**notice, "type": "retraction"}, sky, cfg, time.time_ns()) is None
    assert transients.gw_alert({**notice, "p_bns": 0.0, "p_nsbh": 0.0, "p_bbh": 0.99}, sky, cfg, time.time_ns()) is None
    assert transients.gw_alert({**notice, "significant": False}, sky, cfg, time.time_ns()) is None
    far = transients.skymap_summary(_patch_map(ra, dec, dist_mean=900.0), night, 10.0)
    assert transients.gw_alert(notice, far, cfg, time.time_ns()) is None
    # The nadir of tonight's zenith never rises: nothing visible.
    down = transients.skymap_summary(_patch_map((ra + 180) % 360, -dec, radius_deg=2.0), night, 10.0)
    assert down["visible_prob"] < 0.05 and transients.gw_alert(notice, down, cfg, time.time_ns()) is None


def test_latest_notice_and_graceDB_polling():
    files = {"S1-preliminary.json": "", "S1-preliminary.json,0": "", "S1-initial.json,0": "", "S1-initial.json": "",
             "S1-update.json,0": "", "bayestar.multiorder.fits": ""}
    assert transients.latest_notice(files) == "S1-update.json,0"
    assert transients.latest_notice({**files, "S1-retraction.json": ""}) == "S1-retraction.json"
    assert transients.latest_notice({"bayestar.png": ""}) is None

    night = _night_or_skip()
    ra, dec = _zenith_radec(night, len(night.t) // 2)
    now = time.time_ns()
    gps = (now / NS) - 315964800 + 18 - 1800  # half an hour ago, GPS seconds
    sky = base64.b64encode(_patch_map(ra, dec)).decode()
    calls = []

    def fetch(url, params, timeout):
        calls.append(url)
        if url.endswith("/superevents/"):
            return json.dumps({"superevents": [
                {"superevent_id": "S261207ab", "t_0": gps, "far": 1e-9, "labels": ["SKYMAP_READY"],
                 "preferred_event_data": {"group": "CBC"}},
                {"superevent_id": "S261207zz", "t_0": gps, "far": 1e-3, "labels": [], "preferred_event_data": {"group": "CBC"}},
                {"superevent_id": "S261201aa", "t_0": gps - 30 * 86400, "far": 1e-9, "labels": [], "preferred_event_data": {"group": "CBC"}}]})
        if url.endswith("/S261207ab/files/"):
            return json.dumps({"S261207ab-preliminary.json": "", "S261207ab-preliminary.json,0": ""})
        if url.endswith("/S261207ab/files/S261207ab-preliminary.json"):
            return json.dumps({"superevent_id": "S261207ab", "alert_type": "PRELIMINARY", "urls": {"gracedb": "https://x"},
                               "event": {"significant": True, "time": "2026-12-07T10:00:00.5Z", "far": 1e-9, "group": "CBC",
                                         "classification": {"BNS": 0.9, "NSBH": 0.05, "BBH": 0, "Terrestrial": 0.05},
                                         "properties": {"HasNS": 1.0, "HasRemnant": 1.0}, "skymap": sky}})
        raise AssertionError(url)

    f = transients.TransientFeeds(TransientSettings(), fetch)
    f.refresh_gw(now)
    assert list(f.notices) == ["S261207ab"]  # the insignificant one and the old one are not fetched
    al = f.gw_alerts(night, 10.0, now)
    assert [a["des"] for a in al] == ["S261207ab"]
    n_calls = len(calls)
    f.refresh_gw(now)  # the same notice: not downloaded again
    assert len(calls) == n_calls + 2


SN_ROWS = """<tr><th>SN</th></tr>
<tr><td><a href="../supernova.html#2026abc">2026abc</a></td><td>NGC 1</td><td>{ra}</td><td>{dec}</td><td>1E 1N</td><td>11.9</td><td>{d}</td><td>Ia</td><td>0.003</td><td>11.9</td><td>{d}</td><td>{d}</td><td>ATLAS</td><td></td></tr>
<tr><td><a href="../supernova.html#2026abd">2026abd</a></td><td>NGC 2</td><td>{ra}</td><td>{dec}</td><td>0</td><td>15.2</td><td>{d}</td><td>II</td><td>0.01</td><td>15.2</td><td>{d}</td><td>{d}</td><td>ZTF</td><td></td></tr>
<tr><td><a href="../novae.html#x">AT2026xyz</a></td><td>M31</td><td>{ra}</td><td>{dec}</td><td>0</td><td>10.5</td><td>{d}</td><td>Nova</td><td>n/a</td><td>10.5</td><td>{d}</td><td>{d}</td><td>X</td><td></td></tr>
<tr><td><a href="../supernova.html#2025old">2025old</a></td><td>NGC 3</td><td>{ra}</td><td>{dec}</td><td>0</td><td>12.0*</td><td>2025/01/01</td><td>Ia</td><td>0.003</td><td>11.0</td><td>2025/01/01</td><td>2025/01/01</td><td>X</td><td></td></tr>
"""


def test_bright_supernovae():
    night = _night_or_skip()
    ra, dec = _zenith_radec(night, len(night.t) // 2)
    h, m = divmod(ra / 15 * 60, 60)
    text = SN_ROWS.format(ra=f"{int(h):02d}:{int(m):02d}:{(m % 1) * 60:06.3f}",
                          dec=f"{'+' if dec >= 0 else '-'}{int(abs(dec)):02d}:{int(abs(dec) % 1 * 60):02d}:00.0",
                          d=time.strftime("%Y/%m/%d", time.gmtime()))
    rows = transients.parse_supernovae(text)
    assert [r["name"] for r in rows] == ["2026abc", "2026abd", "AT2026xyz", "2025old"]
    assert rows[0]["ra_deg"] == pytest.approx(ra, abs=0.01) and rows[3]["stale"]
    assert transients.is_supernova("Ia-CSM") and transients.is_supernova("IIn") and transients.is_supernova("SLSN-I")
    assert not transients.is_supernova("Nova") and not transients.is_supernova("CV") and not transients.is_supernova("LBV")
    al = transients.supernova_alerts(rows, TransientSettings(sn_max_mag=12.5), night, 10.0, time.time_ns())
    assert [a["des"] for a in al] == ["SN 2026abc"]  # too faint, not a supernova, and stale are left out
    assert al[0]["priority"] == "high" and "mag 11.9" in al[0]["reasons"][0]


def test_scout_orbits_hitting_the_moon():
    """Sampled orbits aimed at the Moon: two of three pass inside its radius, one misses by
    5000 km: Moon impact for 2/3 of them, around the closest approach time."""
    now = time.time_ns()
    t_hit = now + 6 * 3600 * NS
    v = np.array([10.0, 3.0, -2.0])  # km/s relative to the Moon

    def fetch(url, params, timeout):
        p = params
        t0 = calendar.timegm(time.strptime(p["eph-start"], "%Y-%m-%dT%H:%M:%S")) * NS
        t1 = calendar.timegm(time.strptime(p["eph-stop"], "%Y-%m-%dT%H:%M:%S")) * NS
        step = int(p["eph-step"].rstrip("m")) * 60 * NS
        eph = []
        for t in range(t0, t1 + 1, step):
            moon = skyframe.geocentric("moon", np.int64(t)) * neo.AU_KM
            rows = []
            for k, miss in enumerate((0.0, 900.0, 5000.0)):
                off = np.cross(v, [0, 0, 1.0])
                g = moon + v * (t - t_hit) / NS + off / np.linalg.norm(off) * miss
                r = np.linalg.norm(g)
                ra, dec = math.degrees(math.atan2(g[1], g[0])) % 360, math.degrees(math.asin(g[2] / r))
                rows.append([f"{ra:.8f}", f"{dec:.8f}", 0, f"{r / neo.AU_KM:.10f}", k])
            eph.append({"time": time.strftime("%Y-%m-%d %H:%M:%S", time.gmtime(t / NS)), "median": {"ra": rows[1][0], "dec": rows[1][1]},
                        "data": rows})
        return json.dumps({"eph": eph, "data-fields": ["ra", "dec", "imp", "re", "idx"]})

    im = neo.scout_impacts("TSTMOON", now, now + 86400 * NS, fetch=fetch)
    assert im["n_orbits"] == 3 and im["moon"] == pytest.approx(2 / 3) and im["earth"] == 0
    assert abs(im["moon_t_ns"] - t_hit) < 300 * NS  # within a few minutes (the Moon's radius at 10 km/s)
    cfg = NeoSettings()
    scout = [{"des": "TSTMOON", "rating": 0, "ca_ld": 1.0, "neo_score": 100, "updated": "x"}]
    ev = neo.events(cfg, [], scout, [], [], now, impacts={"TSTMOON": im})[0]
    assert ev["priority"] == "impact" and ev["reasons"][0].startswith("Moon IMPACT")
    # A lunar close approach (JPL CAD, body Moon) nominally inside the Moon, and one whose
    # 3-sigma minimum only grazes it.
    cad = [{"des": "2099 MA", "time_ns": now + 86400 * NS, "dist_ld": 1000 / neo.LD_KM, "dist_min_ld": 500 / neo.LD_KM,
            "dist_max_ld": 1500 / neo.LD_KM, "v_rel_km_s": 10.0, "h": 28.0, "t_sigma": "00:01"},
           {"des": "2099 MB", "time_ns": now + 86400 * NS, "dist_ld": 3000 / neo.LD_KM, "dist_min_ld": 1500 / neo.LD_KM,
            "dist_max_ld": 4500 / neo.LD_KM, "v_rel_km_s": 10.0, "h": 28.0, "t_sigma": "00:01"}]
    rows = {e["des"]: e for e in neo.events(cfg, [], [], [], [], now, cad_moon=cad)}
    assert rows["2099 MA"]["priority"] == "impact" and rows["2099 MB"]["priority"] == "critical"
    assert {a["priority"] for a in neo.alerts(NeoSettings(alert_level="impact"), list(rows.values()))} == {"impact"}
    # Sentry: certain impact (IP >= 0.99) is "impact".
    sen = [{"des": "2099 SX", "ip": 0.999, "ps_max": 2.0, "ts_max": 8, "range": "2031", "n_imp": 1, "h": 20.0,
            "diameter_km": 0.3, "v_inf_km_s": 15.0, "last_obs": "2026-12-01"}]
    assert neo.events(cfg, [], [], [], sen, now)[0]["priority"] == "impact"


def test_ntfy_sends_each_alert_once(tmp_path, monkeypatch):
    posts = []
    monkeypatch.setenv("MM_NTFY_TOPIC", "secret-topic")
    n = notify.Notifier(NotifySettings(server="https://ntfy.example/"), tmp_path, post=lambda u, b, h: posts.append((u, json.loads(b), h)))
    a = {"key": "sn:2026abc@high", "des": "SN 2026abc", "priority": "high", "kind": "bright supernova",
         "time_ns": time.time_ns(), "url": "https://example/sn", "reasons": ["type Ia, mag 11.9"]}
    imp = {"key": "neocp:X@impact", "des": "X", "priority": "impact", "kind": "unconfirmed NEO", "time_ns": None,
           "reasons": ["Earth IMPACT: 95% of 100 Scout orbits hit"], "visibility": "visible 03:10-03:40 UTC"}

    def wait(k):
        for _ in range(200):
            if len(posts) >= k:
                return
            time.sleep(0.01)

    n.send([a, imp])
    wait(2)
    time.sleep(0.05)
    assert [p[0] for p in posts] == ["https://ntfy.example", "https://ntfy.example"]
    doc = {p[1]["title"]: p[1] for p in posts}
    assert doc["IMPACT: X (unconfirmed NEO)"]["priority"] == 5 and "visible 03:10" in doc["IMPACT: X (unconfirmed NEO)"]["message"]
    assert doc["HIGH: SN 2026abc (bright supernova)"]["click"] == "https://example/sn"
    assert all(p[1]["topic"] == "secret-topic" for p in posts)
    n.send([a, imp])  # already sent
    n2 = notify.Notifier(NotifySettings(server="https://ntfy.example/"), tmp_path, post=lambda u, b, h: posts.append(u))
    n2.send([a])  # remembered across restarts
    time.sleep(0.1)
    assert len(posts) == 2
    monkeypatch.delenv("MM_NTFY_TOPIC")
    off = notify.Notifier(NotifySettings(topic_file=str(tmp_path / "none")), tmp_path)
    assert not off.active and "no ntfy topic" in off.note


def test_gateway_notifies_visible_lunar_impacts_only(tmp_path, monkeypatch):
    """The gateway's NEO update: a lunar impact when the Moon is up in the dark at the site is
    pushed; one when the Moon is down is shown in the banner but not pushed."""
    from maxmount_svc.gateway import Gateway

    settings = load_system(str(Path(__file__).resolve().parents[2] / "config/systems/sim-altaz/system.yaml"))
    mask = settings.tracking.horizon_min_el_deg
    now = time.time_ns()
    t = now + np.arange(6, 30 * 24 * 6) * 600 * NS
    _a, mel, _ = skyframe.body_topocentric("moon", t, SITE)
    _b, sel, _ = skyframe.body_topocentric("sun", t, SITE)
    up = (np.degrees(mel) > mask + 5) & (np.degrees(sel) < -12)
    down = np.degrees(mel) < -10
    if not up.any():
        pytest.skip("the Moon is not up in the dark in the next 30 days at the simulated site")
    t_up, t_down = int(t[np.argmax(up)]), int(t[np.argmax(down)])
    cad = [{"des": des, "time_ns": tt, "dist_ld": 100 / neo.LD_KM, "dist_min_ld": 50 / neo.LD_KM, "dist_max_ld": 150 / neo.LD_KM,
            "v_rel_km_s": 10.0, "h": 30.0, "t_sigma": "00:01"} for des, tt in (("2099 UP", t_up), ("2099 DN", t_down))]
    settings.neo.alert_days = 31.0
    monkeypatch.setenv("MM_NTFY_TOPIC", "t")
    gw = Gateway(settings, host="127.0.0.1", port=0)
    gw.neo = neo.NeoFeeds(settings.neo, cache_dir=tmp_path / "neo", fetch=lambda *a: (_ for _ in ()).throw(OSError("offline")))
    gw.neo.data["cad_moon"] = cad
    posts = []
    gw.notifier = notify.Notifier(settings.notify, tmp_path, post=lambda u, b, h: posts.append(json.loads(b)))
    gw._neo_updated()
    al = {a["des"]: a for a in gw._neo_alert_msg()["alerts"]}
    assert al["2099 UP"]["priority"] == "impact" and al["2099 UP"]["visible"] is True
    assert al["2099 DN"]["visible"] is False and "not observable" in al["2099 DN"]["visibility"]
    for _ in range(200):
        if posts:
            break
        time.sleep(0.01)
    time.sleep(0.05)
    assert [p["title"] for p in posts] == ["IMPACT: 2099 UP (lunar impact)"]
    assert "impact flash may be visible" in posts[0]["message"]

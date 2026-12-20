# SPDX-License-Identifier: GPL-3.0-or-later
"""GUI gateway end to end: mount-rt --serve (simulated) + MountService + Gateway, driven over the
gateway's WebSocket like the browser does."""
import asyncio
import tempfile
import json
from pathlib import Path

import numpy as np

import aiohttp
import pytest

from maxmount_svc.gateway import STATIC_DIR, Gateway
from maxmount_svc.satcat import OVERRIDES, SatCatalog
from maxmount_svc.service import MountService

from .test_e2e_mount_rt import served  # noqa: F401 - fixture
from .test_satcat import SAMPLE
from maxmount_svc.neomeasure import Measurer

from . import neo_sample


@pytest.fixture
def stack(served):  # noqa: F811
    client, settings = served
    svc = MountService(settings, client)
    svc.start()
    try:
        yield settings
    finally:
        svc.close()


async def _session(settings, port):
    gw = Gateway(settings, host="127.0.0.1", port=port)
    gw.satcat = SatCatalog.from_text(SAMPLE, overrides=OVERRIDES)  # no download in tests
    gw.neo = neo_sample.fake_feeds(settings)  # canned NEO feeds, no network
    gw.measurer = Measurer(settings, gw.neo, tles=lambda: {}, fetch=gw.neo.fetch, data_root=tempfile.mkdtemp(prefix='mm-data-'))
    gw.acquirer = gw._make_acquirer()  # with the canned feeds and this measurer
    await gw.start()
    return gw


async def _recv_until(ws, pred, timeout=30.0):
    async def loop():
        while True:
            msg = await ws.receive()
            assert msg.type == aiohttp.WSMsgType.TEXT, msg
            m = json.loads(msg.data)
            if pred(m):
                return m
    return await asyncio.wait_for(loop(), timeout)


def test_gateway_serves_the_gui_and_bridges_requests(stack):
    settings = stack
    port = 18000 + __import__("random").randint(0, 2000)

    async def run():
        gw = await _session(settings, port)
        try:
            async with aiohttp.ClientSession() as http:
                async with http.get(f"http://127.0.0.1:{port}/") as r:
                    assert r.status == 200 and "maxmount" in await r.text()
                async with http.get(f"http://127.0.0.1:{port}/app.js") as r:
                    assert r.status == 200 and r.headers["Cache-Control"] == "no-cache"  # no stale modules
                async with http.get(f"http://127.0.0.1:{port}/vendor/ne_110m_land.json") as r:
                    assert r.status == 200
                # The local coastline (tools/coast_local.py): 204 until built, then the file.
                import os
                import tempfile
                old = os.environ.get("XDG_CACHE_HOME")
                with tempfile.TemporaryDirectory() as d:
                    os.environ["XDG_CACHE_HOME"] = d
                    try:
                        async with http.get(f"http://127.0.0.1:{port}/coast-local.json") as r:
                            assert r.status == 204
                        (Path(d) / "maxmount").mkdir()
                        (Path(d) / "maxmount" / "coast-local.json").write_text('{"box":[0,0,1,1],"rings":[],"holes":[]}')
                        async with http.get(f"http://127.0.0.1:{port}/coast-local.json") as r:
                            assert r.status == 200 and (await r.json())["box"] == [0, 0, 1, 1]
                    finally:
                        if old is None:
                            os.environ.pop("XDG_CACHE_HOME", None)
                        else:
                            os.environ["XDG_CACHE_HOME"] = old
                async with http.ws_connect(f"http://127.0.0.1:{port}/ws") as ws:
                    hello = await _recv_until(ws, lambda m: m["type"] == "hello")
                    assert hello["limits"]["el"]["max_deg"] == 180
                    im = hello["imaging"]  # sim-altaz: the ZWO on the C8 by default, or the D500
                    prof = {p["key"]: p for p in im["profiles"]}  # (the test fixture rewrites the file with sorted keys)
                    assert im["active"] == "c8_zwo" and {k: p["camera_service"] for k, p in prof.items()} == {"c8_zwo": "zwo", "c8_d500": "dslr"}
                    assert prof["c8_zwo"]["arcsec_per_px"] == pytest.approx(206.265 * 3.76 / 1350, abs=1e-3)
                    tel = await _recv_until(ws, lambda m: m["type"] == "telemetry")
                    assert {a["axis"] for a in tel["axes"]} == {"az", "el"}
                    assert "ra_h" in tel["sky"] and "lst_h" in tel["sky"]  # computed by the gateway
                    await _recv_until(ws, lambda m: m["type"] == "status")

                    az0 = tel["sky"]["az_deg"]
                    cmd = {"goto_altaz": {"az_deg": (az0 + 3) % 360, "el_deg": 40, "name": "gui test"}}
                    await ws.send_str(json.dumps({"type": "request", "id": 1, "op": "target", "args": cmd}))
                    rep = await _recv_until(ws, lambda m: m["type"] == "reply" and m["id"] == 1)
                    assert rep["ok"], rep
                    assert rep["data"]["plan"]["mode"] == "normal"
                    st = await _recv_until(ws, lambda m: m["type"] == "status" and m["state"] == "SERVICE_STATE_TRACKING")
                    assert st["target_name"] == "gui test" and len(st["path"]) >= 2

                    await ws.send_str(json.dumps({"type": "request", "id": 2, "op": "target",
                                                  "args": {"set_offsets": {"az_arcsec": 30}}}))
                    assert (await _recv_until(ws, lambda m: m["type"] == "reply" and m["id"] == 2))["ok"]
                    await _recv_until(ws, lambda m: m["type"] == "status" and m["offsets"]["az_arcsec"] == 30)

                    await ws.send_str(json.dumps({"type": "request", "id": 3, "op": "stop"}))
                    rep = await _recv_until(ws, lambda m: m["type"] == "reply" and m["id"] == 3)
                    assert rep["ok"], rep
                    await _recv_until(ws, lambda m: m["type"] == "telemetry" and not m["enabled"])

                    await ws.send_str(json.dumps({"type": "request", "id": 4, "op": "bogus"}))
                    rep = await _recv_until(ws, lambda m: m["type"] == "reply" and m["id"] == 4)
                    assert not rep["ok"] and "unknown op" in rep["message"]
        finally:
            await gw.stop()

    asyncio.run(run())


def test_static_dir_exists():
    assert (STATIC_DIR / "index.html").exists() and (STATIC_DIR / "vendor" / "preact-htm-standalone.module.js").exists()


def test_drives_ops_enable_disable_and_jog(stack):
    """The Drives screen's operations: axis configuration in hello, enable/disable straight to
    mount-rt, and jogs through mount-svc (relative, absolute, soft-limit refusal, busy refusal)."""
    settings = stack
    port = 18000 + __import__("random").randint(2001, 4000)

    async def run():
        gw = await _session(settings, port)
        rid = 0

        async def req(ws, op, args=None):
            nonlocal rid
            rid += 1
            await ws.send_str(json.dumps({"type": "request", "id": rid, "op": op, "args": args or {}}))
            return await _recv_until(ws, lambda m, i=rid: m["type"] == "reply" and m["id"] == i)

        def axis(m, name):
            return next(a for a in m["axes"] if a["axis"] == name)

        try:
            async with aiohttp.ClientSession() as http, http.ws_connect(f"http://127.0.0.1:{port}/ws") as ws:
                hello = await _recv_until(ws, lambda m: m["type"] == "hello")
                names = [a["name"] for a in hello["axes"]]
                assert names == ["az", "el"]
                az_cfg = hello["axes"][0]
                assert az_cfg["commissioned"] and az_cfg["limits"]["max_deg"] == 270
                assert hello["fieldbus"]["backend"] == "sim"
                tel = await _recv_until(ws, lambda m: m["type"] == "telemetry")
                assert {"sw", "error_code", "vendor_error", "buffered", "cmd_vel_deg_s"} <= set(axis(tel, "az"))

                rep = await req(ws, "enable", {"axis": "el"})
                assert rep["ok"], rep
                await _recv_until(ws, lambda m: m["type"] == "telemetry" and axis(m, "el")["state"] == "OPERATION_ENABLED")
                rep = await req(ws, "disable", {"axis": "el"})
                assert rep["ok"], rep
                await _recv_until(ws, lambda m: m["type"] == "telemetry" and axis(m, "el")["state"] != "OPERATION_ENABLED")

                # Relative jog: enables the axis, moves, then holds.
                start = axis(await _recv_until(ws, lambda m: m["type"] == "telemetry"), "az")["act_deg"]
                rep = await req(ws, "jog", {"axis": "az", "by_deg": 2.0, "vel_deg_s": 2, "acc_deg_s2": 4})
                assert rep["ok"], rep
                assert (await req(ws, "jog", {"axis": "az", "by_deg": 1.0}))["ok"] is False  # still moving
                st = await _recv_until(ws, lambda m: m["type"] == "status" and m["target_kind"] == "jog")
                assert st["target_name"].startswith("jog az")
                await _recv_until(ws, lambda m: m["type"] == "status" and m["message"].startswith("jog done"), timeout=20)
                m = await _recv_until(ws, lambda m: m["type"] == "telemetry")
                assert abs(axis(m, "az")["act_deg"] - (start + 2.0)) < 0.01
                assert axis(m, "az")["state"] == "OPERATION_ENABLED"  # holding

                # Absolute jog and the soft limits.
                rep = await req(ws, "jog", {"axis": "az", "absolute": True, "to_deg": start + 1.0, "vel_deg_s": 2})
                assert rep["ok"], rep
                await _recv_until(ws, lambda m: m["type"] == "status" and m["message"].startswith("jog done"), timeout=20)
                rep = await req(ws, "jog", {"axis": "az", "absolute": True, "to_deg": 300})
                assert not rep["ok"] and "soft limits" in rep["message"]
                rep = await req(ws, "jog", {"axis": "tilt", "by_deg": 1})
                assert not rep["ok"] and "unknown axis" in rep["message"]

                # Refused while mount-svc tracks a target.
                az0 = (await _recv_until(ws, lambda m: m["type"] == "telemetry"))["sky"]["az_deg"]
                rep = await req(ws, "target", {"goto_altaz": {"az_deg": (az0 + 2) % 360, "el_deg": 40}})
                assert rep["ok"], rep
                rep = await req(ws, "jog", {"axis": "el", "by_deg": 1})
                assert not rep["ok"] and "target is active" in rep["message"]

                assert (await req(ws, "stop"))["ok"]
                await _recv_until(ws, lambda m: m["type"] == "telemetry" and not m["enabled"])
                assert (await req(ws, "fault_reset"))["ok"]
        finally:
            await gw.stop()

    asyncio.run(run())


def test_pass_preview(stack):
    """Clicking a pass in the GUI asks for its ground track and sky path."""
    import numpy as np

    from maxmount_svc.planner import find_passes
    from maxmount_svc.targets import SatelliteTarget

    from .conftest import ISS

    settings = stack
    sat = SatelliteTarget(settings.site, *ISS, name="ISS")
    passes = find_passes(sat, sat.epoch_ns, sat.epoch_ns + 24 * 3600 * 10**9, np.radians(settings.tracking.horizon_min_el_deg))
    p = next(q for q in passes if q.rise_ns > sat.epoch_ns)  # a whole pass
    port = 18000 + __import__("random").randint(2001, 4000)

    async def run():
        gw = await _session(settings, port)
        try:
            async with aiohttp.ClientSession() as http, http.ws_connect(f"http://127.0.0.1:{port}/ws") as ws:
                args = {"name": "ISS", "line1": ISS[0], "line2": ISS[1], "rise_ns": str(p.rise_ns),
                        "culmination_ns": str(p.culmination_ns), "set_ns": str(p.set_ns)}
                await ws.send_str(json.dumps({"type": "request", "id": 1, "op": "pass_preview", "args": args}))
                rep = await _recv_until(ws, lambda m: m["type"] == "reply" and m["id"] == 1)
                assert rep["ok"], rep
                d = rep["data"]
                g = d["ground"]
                # 15 min either side of the pass at 20 s steps, plus the pass itself.
                assert len(g["points"]) > 90
                assert {f for *_ll, f in g["points"]} == {0, 1}
                assert g["points"][0][2] == 0 and g["points"][-1][2] == 0
                assert 9 < g["visibility_deg"] < 13  # ISS at ~350 km above a 10 deg mask: ~11 deg of arc
                for lon, lat in (g["aos"], g["los"], g["now"]):
                    assert -180 <= lon <= 180 and -52 <= lat <= 52  # ISS inclination 51.6 deg
                sky = d["sky"]
                mask = settings.tracking.horizon_min_el_deg
                assert abs(sky[0][1] - mask) < 0.5 and abs(sky[-1][1] - mask) < 0.5
                assert abs(max(q[1] for q in sky) - np.degrees(p.max_el)) < 0.2
                # [az, el, sunlit, tone, t_ns, sun_el, range_km]: the tone follows sunlit and the
                # Sun; the range is shortest near culmination (LEO: hundreds to a few thousand km).
                for _a, _e, lit, tone, t_ns, sun_el, rng in sky:
                    want = "day" if not lit or sun_el >= -6 else "dark" if sun_el < -18 else "twilight"
                    assert tone == want and p.rise_ns <= t_ns <= p.set_ns and 150 < rng < 5000
                top = max(sky, key=lambda q: q[1])
                assert top[6] == pytest.approx(min(q[6] for q in sky), rel=0.02)
                assert d["sunlit"] in ("sunlit", "in shadow", "partly sunlit") and d["sunlit"] in rep["message"]

                await ws.send_str(json.dumps({"type": "request", "id": 2, "op": "pass_preview", "args": {"name": "x"}}))
                rep = await _recv_until(ws, lambda m: m["type"] == "reply" and m["id"] == 2)
                assert not rep["ok"]
        finally:
            await gw.stop()

    asyncio.run(run())


def test_track_anyway_passes_the_clock_override(stack):
    """The GUI's 'Track anyway' sends allow_clock_error with track_tle; mount-svc must then skip
    the clock gate (the 2008 test TLE may still be refused for other reasons)."""
    from .conftest import ISS

    settings = stack
    port = 18000 + __import__("random").randint(4001, 6000)

    async def run():
        gw = await _session(settings, port)
        try:
            async with aiohttp.ClientSession() as http, http.ws_connect(f"http://127.0.0.1:{port}/ws") as ws:
                replies = []
                for i, allow in enumerate((False, True)):
                    args = {"track_tle": {"name": "ISS", "line1": ISS[0], "line2": ISS[1]}, "allow_clock_error": allow}
                    await ws.send_str(json.dumps({"type": "request", "id": i, "op": "target", "args": args}))
                    replies.append(await _recv_until(ws, lambda m, i=i: m["type"] == "reply" and m["id"] == i))
                if "clock" in replies[0]["message"]:
                    assert "clock" not in replies[1]["message"], replies[1]
                await ws.send_str(json.dumps({"type": "request", "id": 9, "op": "stop"}))
                await _recv_until(ws, lambda m: m["type"] == "reply" and m["id"] == 9)
        finally:
            await gw.stop()

    asyncio.run(run())


def test_passes_all_in_group_and_plan_on_demand(stack):
    """'All in group' finds passes for every object without planning them; pass_plan plans one;
    min_max_el_deg filters; oversized groups are refused."""
    from maxmount_svc import gateway as gw_mod
    from maxmount_svc.targets import SatelliteTarget

    from .conftest import ISS

    settings = stack
    epoch = SatelliteTarget(settings.site, *ISS).epoch_ns
    port = 18000 + __import__("random").randint(6001, 8000)

    async def run():
        gw = await _session(settings, port)
        groups = {"stations": {"ISS": ISS, "ISS TWIN": ISS}, "starlink": {f"S{i}": ISS for i in range(gw_mod.ALL_MAX + 1)}}
        gw.tles.group = lambda g: (groups[g], "test")
        try:
            async with aiohttp.ClientSession() as http, http.ws_connect(f"http://127.0.0.1:{port}/ws") as ws:
                async def req(i, op, args):
                    await ws.send_str(json.dumps({"type": "request", "id": i, "op": op, "args": args}))
                    return await _recv_until(ws, lambda m: m["type"] == "reply" and m["id"] == i, timeout=90)

                base = {"group": "stations", "all": True, "hours": 24, "start_ns": str(epoch)}
                r = await req(1, "passes", base)
                assert r["ok"], r
                rows = r["data"]["passes"]
                # Identical orbits (like docked modules) are merged into one row.
                assert rows and {x["name"] for x in rows} == {"ISS"} and all(x["also"] == ["ISS TWIN"] for x in rows)
                assert all(x["planned"] is False and not x["chosen"] for x in rows)
                assert [int(x["rise_ns"]) for x in rows] == sorted(int(x["rise_ns"]) for x in rows)
                assert r["data"]["names"] == ["ISS", "ISS TWIN"]

                high = await req(2, "passes", {**base, "min_max_el_deg": 40})
                assert high["ok"] and 0 < len(high["data"]["passes"]) < len(rows)
                assert all(x["max_el_deg"] >= 40 for x in high["data"]["passes"])

                p = rows[0]
                r = await req(3, "pass_plan", {k: p[k] for k in ("name", "line1", "line2", "rise_ns", "set_ns")})
                assert r["ok"], r
                planned = r["data"]["pass"]
                assert planned["planned"] is True and planned["plans"]
                # Planning keeps the lighting (mount-svc's reply has none of its own).
                assert abs(planned["sunlit_frac"] - p["sunlit_frac"]) < 0.05 and abs(planned["sun_el_deg"] - p["sun_el_deg"]) < 0.5
                assert abs(int(planned["rise_ns"]) - int(p["rise_ns"])) < 2 * 10**9

                watch = await req(4, "passes", {"group": "stations", "names": ["iss twin", "NOPE"], "hours": 24, "start_ns": str(epoch)})
                assert watch["ok"] and watch["data"]["passes"] and all(x["planned"] for x in watch["data"]["passes"])
                assert {x["name"] for x in watch["data"]["passes"]} == {"ISS TWIN"} and "NOPE" in watch["message"]

                # Brightness and size from the catalogue (ISS: std mag -2.5, 109 m).
                for x in rows:
                    assert x["std_mag"] == -2.5 and x["size_m"] == [109, 73] and 300 < x["min_range_km"] < 2600
                    assert x["ang_size_arcsec"] == pytest.approx(109 / 1000 / x["min_range_km"] * 206265, rel=0.01)
                    if x["sunlit_frac"]:
                        assert -5 < x["peak_mag"] < 4 and int(x["rise_ns"]) <= int(x["peak_mag_ns"]) <= int(x["set_ns"])
                    else:
                        assert x["peak_mag"] is None
                # Angular size filter (ISS: 109 m, so 20-80" at these ranges).
                big = await req(10, "passes", {**base, "min_size_arcsec": 30})
                assert big["ok"] and all(x["ang_size_arcsec"] >= 30 for x in big["data"]["passes"])
                assert len(big["data"]["passes"]) == sum(x["ang_size_arcsec"] >= 30 for x in rows) and 'at least 30"' in big["message"]
                none = await req(11, "passes", {**base, "min_size_arcsec": 1000})
                assert none["ok"] and none["data"]["passes"] == []
                bright = await req(9, "passes", {**base, "max_mag": 0})
                assert bright["ok"] and all(x["peak_mag"] <= 0 for x in bright["data"]["passes"])
                # Lighting: every row says how much of the pass is sunlit and where the Sun is.
                assert all(0 <= x["sunlit_frac"] <= 1 and -90 <= x["sun_el_deg"] <= 90 for x in rows)
                lit = (await req(6, "passes", {**base, "lighting": "sunlit"}))["data"]["passes"]
                dark = (await req(7, "passes", {**base, "lighting": "dark_sky"}))["data"]["passes"]
                assert all(x["sunlit_frac"] > 0 for x in lit) and len(lit) == sum(x["sunlit_frac"] > 0 for x in rows)
                assert all(x["sunlit_frac"] > 0 and x["sun_el_deg"] < -6 for x in dark) and len(dark) <= len(lit)
                assert not (await req(8, "passes", {**base, "lighting": "bogus"}))["ok"]

                big = await req(5, "passes", {**base, "group": "starlink"})
                assert not big["ok"] and "too many" in big["message"]
        finally:
            await gw.stop()

    asyncio.run(run())


def test_watch_terms_match_names_and_catalog_numbers():
    from maxmount_svc.gateway import WATCH_MAX, _match_names

    l1 = "1 {:05d}U 98067A   08264.51782528 -.00002182  00000-0 -11606-4 0  2927"
    sats = {"ISS (ZARYA)": (l1.format(25544), ""), "ISS (NAUKA)": (l1.format(49044), ""),
            "CSS (TIANHE)": (l1.format(48274), ""), "HST": (l1.format(20580), "")}
    assert _match_names(sats, ["ISS"])[0] == ["ISS (ZARYA)", "ISS (NAUKA)"]
    assert _match_names(sats, ["iss (zarya)"])[0] == ["ISS (ZARYA)"]
    assert _match_names(sats, ["HST"])[0] == ["HST"]                     # exact name wins
    assert _match_names(sats, ["20580", "025544"])[0] == ["HST", "ISS (ZARYA)"]
    names, notes = _match_names(sats, ["ISS", "ISS (ZARYA)", "nope", " "])
    assert names == ["ISS (ZARYA)", "ISS (NAUKA)"] and notes["missing"] == ["nope"]
    many = {f"STARLINK-{i}": (l1.format(i), "") for i in range(WATCH_MAX + 1)}
    names, notes = _match_names(many, ["starlink"])
    assert names == [] and notes["capped"] == "starlink" and notes["count"] == WATCH_MAX + 1


def test_conjunctions_and_detail(stack):
    """SOCRATES conjunctions visible from the site, then one in detail: both paths, the closest
    approach as seen from the site, and the pass to track (no network: data injected)."""
    from maxmount_svc import socrates

    from .conftest import ISS
    from .test_socrates import PAIR_OMM, iss_conjunctions

    settings = stack
    text, p = iss_conjunctions(settings.site, settings.tracking.horizon_min_el_deg)
    port = 18000 + __import__("random").randint(8001, 9900)

    async def run():
        gw = await _session(settings, port)
        gw.socrates = socrates.Socrates.from_text(text)
        gw.socrates.pair = lambda a, b: socrates.omm_to_tles(PAIR_OMM)
        gw.tles.group = lambda g: ({"ISS (ZARYA)": ISS}, "test")
        try:
            async with aiohttp.ClientSession() as http, http.ws_connect(f"http://127.0.0.1:{port}/ws") as ws:
                async def req(i, op, args):
                    await ws.send_str(json.dumps({"type": "request", "id": i, "op": op, "args": args}))
                    return await _recv_until(ws, lambda m: m["type"] == "reply" and m["id"] == i, timeout=90)

                base = {"hours": 3, "max_range_km": 5, "start_ns": str(p.rise_ns - 3600 * 10**9), "coorbiting": True}
                r = await req(1, "conjunctions", base)
                assert r["ok"], r
                rows = r["data"]["conjunctions"]
                assert len(rows) == 2 and rows[0]["name1"] == "ISS (ZARYA) [+]"
                c = rows[0]
                assert c["mag1"] is None or -5 < c["mag1"] < 5  # ISS std mag -2.5 when sunlit
                assert c["sep_max_arcsec"] == pytest.approx(c["range_km"] / c["obs_range_km"] * 206264.8, abs=0.2)
                # The first pair moves at 0.05 km/s: hidden as co-orbiting by default.
                r = await req(2, "conjunctions", {**base, "coorbiting": False})
                assert len(r["data"]["conjunctions"]) == 1 and "co-orbiting" in r["message"]
                r = await req(3, "conjunctions", {**base, "max_range_km": 1})
                assert len(r["data"]["conjunctions"]) == 1

                r = await req(4, "conjunction_detail", {k: c[k] for k in ("cat1", "cat2", "primary", "tca_ns")})
                assert r["ok"], r
                d = r["data"]
                assert d["pass"]["name"] == "ISS (ZARYA)" and int(d["pass"]["rise_ns"]) <= int(c["tca_ns"]) <= int(d["pass"]["set_ns"])
                assert d["secondary"] == {"cat": "99001", "name": "TEST DEBRIS", "has_elements": True}
                assert len(d["sky"]) > 10 and len(d["sky2"]) == len(d["sky"])
                assert d["tca_azel"][1] == pytest.approx(c["el_deg"], abs=0.3)
                assert len(d["ground"]["mark"]) == 2
                # 600 m apart along the orbit, a few hundred km away: well under a degree apart.
                assert 0 < d["min_sep_arcsec"] < 1000
                assert d["pass"]["planned"] is True or "plans" in d["pass"]
        finally:
            await gw.stop()

    asyncio.run(run())


def test_aircraft_list_and_selection(stack, tmp_path):
    """The Aircraft tab's data: simulated readsb output, extrapolated to now, with closest
    approach; the selected aircraft gets its trail and predicted path; no receiver is reported."""
    import time

    from maxmount_svc import adsb

    settings = stack
    path = tmp_path / "aircraft.json"
    port = 18000 + __import__("random").randint(9901, 11800)

    async def run():
        gw = await _session(settings, port)
        gw.adsb = adsb.AdsbSource(str(path), min_interval_s=0)
        try:
            async with aiohttp.ClientSession() as http, http.ws_connect(f"http://127.0.0.1:{port}/ws") as ws:
                async def req(i, op, args):
                    await ws.send_str(json.dumps({"type": "request", "id": i, "op": op, "args": args}))
                    return await _recv_until(ws, lambda m: m["type"] == "reply" and m["id"] == i)

                r = await req(1, "aircraft", {})
                assert not r["ok"] and "no ADS-B data" in r["message"] and r["data"]["aircraft"] == []
                t = time.time()
                for k in (0, 1):  # two updates so there is a trail
                    path.write_text(json.dumps(adsb.simulate(settings.site, t + k, n=12)))
                    r = await req(2 + k, "aircraft", {"show": "all", "max_range_km": 200})
                assert r["ok"], r
                rows = r["data"]["aircraft"]
                assert rows and [x["range_km"] for x in rows] == sorted(x["range_km"] for x in rows)
                a = rows[0]
                for k in ("icao", "label", "alt_m", "az_deg", "el_deg", "rate_deg_s", "cpa_in_s", "cpa_km", "max_el_deg", "age_s"):
                    assert k in a
                assert a["label"].startswith("SIM") and a["type"] == "A320" and a["horiz_km"] <= 200
                assert a["cpa_km"] <= a["range_km"] + 1e-6 and r["data"]["selected"] is None
                near = await req(4, "aircraft", {"show": "all", "max_range_km": 25})
                assert all(x["horiz_km"] <= 25 for x in near["data"]["aircraft"])
                up = await req(5, "aircraft", {"show": "up", "max_range_km": 200})
                assert all(x["el_deg"] >= settings.tracking.horizon_min_el_deg for x in up["data"]["aircraft"])
                r = await req(6, "aircraft", {"show": "all", "max_range_km": 200, "selected": a["icao"]})
                sel = r["data"]["selected"]
                assert sel["icao"] == a["icao"] and len(sel["trail"]) == 2 and len(sel["path"]) == 121 and len(sel["sky"]) == 121
        finally:
            await gw.stop()

    asyncio.run(run())



def test_imaging_profiles_switch_and_persist(stack, tmp_path, monkeypatch):
    """The GUI switches the active imaging profile; every client hears it and it survives a
    gateway restart (state file under XDG_STATE_HOME)."""
    import dataclasses

    from maxmount_svc.config import ImagingProfile, ImagingSettings

    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path))
    settings = dataclasses.replace(stack, imaging=ImagingSettings({
        "deep_sky": ImagingProfile("deep_sky", "Deep sky", 3.76, 1350, sensor_px=(3008, 3008)),
        "high_res": ImagingProfile("high_res", "High-res", 2.9, 2032, sensor_px=(3840, 2160)),
    }, "deep_sky"))
    port = 18000 + __import__("random").randint(11801, 13000)

    async def run():
        for restart in (False, True):
            gw = await _session(settings, port)
            try:
                async with aiohttp.ClientSession() as http, http.ws_connect(f"http://127.0.0.1:{port}/ws") as a, \
                        http.ws_connect(f"http://127.0.0.1:{port}/ws") as b:
                    hello = await _recv_until(a, lambda m: m["type"] == "hello")
                    if restart:
                        assert hello["imaging"]["active"] == "high_res"  # remembered
                        return
                    assert hello["imaging"]["active"] == "deep_sky"
                    hr = next(p for p in hello["imaging"]["profiles"] if p["key"] == "high_res")
                    assert hr["arcsec_per_px"] == pytest.approx(0.2944, abs=1e-3) and hr["sampling_550"] == pytest.approx(1.05, abs=0.01)
                    assert hr["fov_arcmin"] == [18.8, 10.6] and hr["f_ratio"] == pytest.approx(10.0, abs=0.01)
                    await a.send_str(json.dumps({"type": "request", "id": 1, "op": "set_imaging", "args": {"profile": "nope"}}))
                    assert not (await _recv_until(a, lambda m: m["type"] == "reply" and m["id"] == 1))["ok"]
                    await a.send_str(json.dumps({"type": "request", "id": 2, "op": "set_imaging", "args": {"profile": "high_res"}}))
                    rep = await _recv_until(a, lambda m: m["type"] == "reply" and m["id"] == 2)
                    assert rep["ok"] and "0.29" in rep["message"]
                    other = await _recv_until(b, lambda m: m["type"] == "imaging")
                    assert other["active"] == "high_res"
            finally:
                await gw.stop()

    asyncio.run(run())


def test_camera_relay(stack, tmp_path):
    """The gateway passes camera status and frames to the browser and camera commands back."""
    from maxmount_svc import camera
    from maxmount_svc.mount import MountClient

    settings = stack
    port = 18000 + __import__("random").randint(13001, 14500)
    cam_client = MountClient(settings.zenoh)
    svc = camera.CameraService(cam_client, camera.SimBackend(time_scale=0.01), "dslr", tmp_path, liveview_fps=10)
    svc.start()

    async def run():
        gw = await _session(settings, port)
        try:
            async with aiohttp.ClientSession() as http, http.ws_connect(f"http://127.0.0.1:{port}/ws") as ws:
                st = await _recv_until(ws, lambda m: m["type"] == "camera" and m["connected"])
                assert st["camera_id"] == "dslr" and st["simulated"] and st["settings"]

                async def req(i, args):
                    await ws.send_str(json.dumps({"type": "request", "id": i, "op": "camera", "args": args}))
                    return await _recv_until(ws, lambda m: m["type"] == "reply" and m["id"] == i)

                assert (await req(1, {"liveview": True}))["ok"]
                f = await _recv_until(ws, lambda m: m["type"] == "camframe" and m["kind"] == "liveview")
                assert f["width"] == 640 and len(f["histogram"]) == 64
                import base64
                assert base64.b64decode(f["jpeg"])[:2] == b"\xff\xd8"
                assert (await req(2, {"liveview": False}))["ok"]
                assert (await req(3, {"capture": {"bulb_s": 0}}))["ok"]
                f = await _recv_until(ws, lambda m: m["type"] == "camframe" and m["kind"] == "capture")
                assert f["files"] and f["exposure_s"] == 2
                r = await req(4, {"set": {"name": "iso", "value": "nope"}})
                assert not r["ok"]
                assert not (await req(5, {}))["ok"]
            # A new client gets the last capture straight away.
            async with aiohttp.ClientSession() as http, http.ws_connect(f"http://127.0.0.1:{port}/ws") as ws:
                await _recv_until(ws, lambda m: m["type"] == "camframe" and m["kind"] == "capture")
        finally:
            await gw.stop()

    try:
        asyncio.run(run())
    finally:
        svc.close()
        cam_client.close()


def test_neo_alerts_and_tracking(stack):
    """NEO tab: alerts pushed on connect, the prioritised list, an ephemeris fetched in the
    background (pending, then the sky as seen from the site), and tracking it from the table."""
    settings = stack
    port = 18000 + __import__("random").randint(2001, 3000)

    async def run():
        gw = await _session(settings, port)
        try:
            async with aiohttp.ClientSession() as http, http.ws_connect(f"http://127.0.0.1:{port}/ws") as ws:
                al = await _recv_until(ws, lambda m: m["type"] == "neo_alerts")
                assert {a["des"] for a in al["alerts"]} == {"TST0001", "2099 ZZ"} and al["level"] == "high"

                async def ask(i, op, args):
                    await ws.send_str(json.dumps({"type": "request", "id": i, "op": op, "args": args}))
                    return await _recv_until(ws, lambda m: m["type"] == "reply" and m["id"] == i)

                rep = await ask(1, "neo_list", {"min_priority": "medium"})
                assert rep["ok"] and [e["des"] for e in rep["data"]["events"]] == ["TST0001", "2099 ZZ"], rep
                assert "el_now_deg" in rep["data"]["events"][0]  # NEOCP/Scout: rough position known
                # Tonight's assessment (the verdict depends on the night at the test's time).
                t0 = rep["data"]["events"][0].get("tonight")
                assert t0 and t0["verdict"] in ("good", "marginal", "too faint", "not up", "no dark sky", "no brightness"), t0
                assert "observable tonight" in rep["message"]
                key = rep["data"]["events"][1]["key"]
                for i in range(100):
                    rep = await ask(10 + i, "neo_detail", {"key": key})
                    assert rep["ok"], rep
                    if rep["data"]["state"] == "ok":
                        break
                    await asyncio.sleep(0.1)
                sky = rep["data"]["sky"]
                p0 = sky["path"][0]  # each point: the sky with the Moon and the limiting V there
                assert 0 < p0["sky_mag"] <= 22.5 and 5 < p0["limit"] < 23 and 0 <= p0["moon_illum"] <= 1  # daylight: a very bright sky
                assert 0 <= p0["elong_deg"] <= 180
                # Placed at EL when the feeds were made; the sky has turned a little since.
                drift = (__import__("time").time_ns() - gw.neo.sample_now) / 1e9 * 15 / 3600
                assert sky["el_deg"] == pytest.approx(neo_sample.EL, abs=0.05 + drift) and sky["up"]
                rep = await ask(200, "neo_track", {"key": key, "duration_s": 120})
                assert rep["ok"], rep
                assert rep["data"]["plan"]["mode"] in ("normal", "flipped", "over_the_top")
                st = await _recv_until(ws, lambda m: m["type"] == "status" and m["target_name"] == "2099 ZZ")
                assert st["target_kind"] == "ephem"
                rep = await ask(201, "stop", {})
        finally:
            await gw.stop()

    asyncio.run(run())


def test_fits_endpoint_serves_captures_only(tmp_path):
    """GET /fits: a capture under a camera's data directory, whole or binned (mean, header and
    WCS kept); nothing outside the data directories, nothing but FITS."""
    from aiohttp.test_utils import TestClient, TestServer

    from maxmount_svc import fitsio
    from maxmount_svc.config import load_system

    settings = load_system(str(Path(__file__).resolve().parents[2] / "config/systems/sim-altaz/system.yaml"))
    settings.zwo.data_dir = str(tmp_path / "data")
    day = tmp_path / "data" / "zwo" / "20261205"
    day.mkdir(parents=True)
    a = (np.arange(64 * 48, dtype=np.uint16).reshape(48, 64) * 7)
    fitsio.write(day / "f.fits", a, [("EXPTIME", 1.5), ("CRPIX1", 32.5), ("CD1_1", 1e-4)])
    (day / "f.json").write_text("{}")
    (tmp_path / "secret.fits").write_bytes(b"x")
    gw = Gateway(settings, host="127.0.0.1", port=0)

    async def run():
        async with TestClient(TestServer(gw.make_app())) as c:
            r = await c.get("/fits", params={"path": str(day / "f.fits")})
            assert r.status == 200 and r.headers["Content-Type"] == "application/fits"
            data, hdr = _read(await r.read())
            assert data.shape == (48, 64) and hdr["EXPTIME"] == 1.5
            r = await c.get("/fits", params={"path": str(day / "f.fits"), "bin": "2"})
            assert r.status == 200
            b, hb = _read(await r.read())
            assert b.shape == (24, 32) and b[0, 0] == pytest.approx(a[:2, :2].mean(), abs=0.5)
            assert hb["CRPIX1"] == pytest.approx((32.5 - 0.5) / 2 + 0.5) and hb["CD1_1"] == pytest.approx(2e-4)
            # A colour camera's mosaic as luminance: the pattern cancels.
            m = np.zeros((48, 64), np.uint16)
            m[0::2, 0::2], m[0::2, 1::2], m[1::2, 0::2], m[1::2, 1::2] = 200, 300, 120, 200
            fitsio.write(day / "c.fits", m, [("BAYERPAT", "GRBG")])
            r = await c.get("/fits", params={"path": str(day / "c.fits"), "view": "lum"})
            lum, hl = _read(await r.read())
            assert r.status == 200 and "BAYERPAT" not in hl and lum[5:40, 5:55].std() < 1 and abs(lum.mean() - 205) < 2
            for bad in (tmp_path / "secret.fits", day / "f.json", day / "../../../secret.fits"):
                r = await c.get("/fits", params={"path": str(bad)})
                assert r.status == 403, bad
            r = await c.get("/fits", params={"path": str(day / "nope.fits")})
            assert r.status == 404

    asyncio.run(run())


def _read(body: bytes):
    from maxmount_svc.astrometry import read_fits

    return read_fits(body)


def test_telemetry_has_no_sky_position_from_an_uncommissioned_axis():
    """An axis without counts_per_rev reads raw counts (1 count = 1 rad in mount-rt), so a
    count's flicker would swing the mount marker by 57 deg: no sky position then, the
    sidereal time still, and the axis flagged."""
    from maxmount_svc.config import load_system
    from maxmount_svc.proto import mpb

    settings = load_system(str(Path(__file__).resolve().parents[2] / "config/systems/sim-altaz/system.yaml"))
    m = mpb.MountTelemetry(t_ns=1_800_000_000_000_000_000)
    m.axes.add(axis="az", act_position_rad=381.0, cmd_position_rad=381.0)
    m.axes.add(axis="el", act_position_rad=0.5, cmd_position_rad=0.5)
    gw = Gateway(settings, host="127.0.0.1", port=0)
    sky = gw._telemetry_msg(m)["sky"]
    assert sky["az_deg"] is not None and "unknown" not in sky  # both commissioned in sim-altaz
    for a in settings.axes_info:
        if a["name"] == "az":
            a["commissioned"] = False
    gw = Gateway(settings, host="127.0.0.1", port=0)
    msg = gw._telemetry_msg(m)
    assert msg["sky"]["az_deg"] is None and msg["sky"]["ra_h"] is None and "az not commissioned" in msg["sky"]["unknown"]
    assert msg["sky"]["lst_h"] is not None
    assert [a["commissioned"] for a in msg["axes"]] == [False, True]



def test_conjunction_alerts_from_socrates(site):
    """The gateway screens SOCRATES for alerts (the background check calls this): a 12 m miss at
    the ISS's highest point alerts when sunlit under a dark enough sky; the alert joins the
    banner's list after the NEO alerts."""
    from maxmount_svc import socrates
    from maxmount_svc.config import load_system

    from .conftest import ISS
    from .test_socrates import iss_conjunctions

    settings = load_system(str(Path(__file__).resolve().parents[2] / "config/systems/sim-altaz/system.yaml"))
    settings.site = site
    text, p = iss_conjunctions(site, settings.tracking.horizon_min_el_deg)
    text = text.replace(",0.600,0.050,", ",0.012,7.5,")  # the culmination one: 12 m at 7.5 km/s
    gw = Gateway(settings, host="127.0.0.1", port=0)
    gw.socrates = socrates.Socrates.from_text(text)
    gw._active_tles = lambda: {"25544": ("ISS (ZARYA)",) + ISS}
    gw.satcat = SatCatalog.from_text(SAMPLE, overrides=OVERRIDES)
    t0 = p.rise_ns - 3600 * 10**9
    rows = socrates.screen(socrates.parse_csv(text), gw._active_tles(), site, t0, t0 + 24 * 3600 * 10**9, 0.02,
                           settings.tracking.horizon_min_el_deg)
    expect = rows[0]["sunlit"] and rows[0]["sun_el_deg"] <= settings.socrates.alert_sun_max_deg
    al = gw.conj_alerts_now(t0)
    assert len(al) == int(expect), (rows[0]["sunlit"], rows[0]["sun_el_deg"])
    settings.socrates.alert_sun_max_deg = 90.0  # any sky: the 12 m miss alerts if it is sunlit
    al = gw.conj_alerts_now(t0)
    assert len(al) == int(rows[0]["sunlit"]) and all("12 m apart" in a["reasons"][0] for a in al)
    if al:
        gw._conj_alerts = al
        msg = gw._neo_alert_msg()
        assert msg["alerts"][-1]["kind"] == "conjunction"

# SPDX-License-Identifier: GPL-3.0-or-later
"""Browser smoke test of the GUI: the full simulated stack (mount-rt --serve, mount-svc serve,
gateway) driven by headless Chromium. Fails on any JavaScript error. Skipped unless Playwright
and its Chromium are installed (pip install playwright && playwright install chromium)."""
import asyncio
import tempfile
import os
import re
import random
import threading

import pytest

from maxmount_svc.gateway import Gateway
from maxmount_svc.satcat import OVERRIDES, SatCatalog
from maxmount_svc.service import MountService

from .test_e2e_mount_rt import served  # noqa: F401 - fixture
from .test_satcat import SAMPLE
from maxmount_svc.neomeasure import Measurer

from . import neo_sample

playwright = pytest.importorskip("playwright.sync_api")


@pytest.fixture
def gui_url(served, tmp_path, monkeypatch):  # noqa: F811
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))  # profile choices stay in the test
    client, settings = served
    svc = MountService(settings, client)
    svc.start()
    port = random.randint(21000, 23000)
    loop = asyncio.new_event_loop()
    ready = threading.Event()
    gw = Gateway(settings, host="127.0.0.1", port=port)
    gw.satcat = SatCatalog.from_text(SAMPLE, overrides=OVERRIDES)  # no download in tests
    gw.neo = neo_sample.fake_feeds(settings)  # canned NEO feeds, no network
    gw.measurer = Measurer(settings, gw.neo, tles=lambda: {}, fetch=gw.neo.fetch, data_root=tempfile.mkdtemp(prefix='mm-data-'))
    gw.acquirer = gw._make_acquirer()  # with the canned feeds and this measurer

    def run():
        asyncio.set_event_loop(loop)
        loop.run_until_complete(gw.start())
        ready.set()
        loop.run_forever()

    t = threading.Thread(target=run, daemon=True)
    t.start()
    assert ready.wait(15)
    try:
        yield f"http://127.0.0.1:{port}/"
    finally:
        asyncio.run_coroutine_threadsafe(gw.stop(), loop).result(15)
        loop.call_soon_threadsafe(loop.stop)
        t.join(5)
        svc.close()


def test_main_screen(gui_url):
    errors = []
    with playwright.sync_playwright() as p:
        try:
            browser = p.chromium.launch()
        except Exception as e:  # noqa: BLE001
            pytest.skip(f"no Chromium for Playwright: {e}")
        page = browser.new_page(viewport={"width": 1440, "height": 1000})
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
        page.goto(gui_url)
        page.wait_for_function("() => document.querySelector('.lcd .v') && document.querySelector('.lcd .v').textContent !== '—'", timeout=15000)

        # The clock: local and UTC, from the Pi's clock, ticking, pinned to the top.
        clock = page.get_by_label("Clock")
        txt = clock.text_content()
        assert re.search(r"UTC \d\d:\d\d:\d\d", txt) and re.search(r"\d{4}-\d\d-\d\d", txt), txt
        page.wait_for_function(f"() => document.querySelector('[aria-label=Clock]').textContent !== {txt!r}", timeout=3000)
        # It only ever moves forward (each telemetry message's own offset made the second
        # flicker back and forth at its boundary): sampled every 50 ms for 4 s.
        seq = page.evaluate("""async () => { const out = []; for (let i = 0; i < 80; i++) {
            out.push(document.querySelector('[aria-label=Clock]').textContent.match(/UTC (\\d\\d:\\d\\d:\\d\\d)/)[1]);
            await new Promise((r) => setTimeout(r, 50)); } return out; }""")
        secs = [int(h) * 3600 + int(m) * 60 + int(x) for h, m, x in (t.split(":") for t in seq)]
        assert all(b >= a or (a > 86000 and b < 400) for a, b in zip(secs, secs[1:])), seq
        page.mouse.wheel(0, 2000)
        page.wait_for_timeout(200)
        assert -1 <= clock.bounding_box()["y"] < 60

        page.get_by_role("button", name="Choose target…").click()
        page.get_by_role("tab", name="Az / El").click()
        page.get_by_label("Azimuth (deg, north = 0, east = 90)").fill("15")
        page.get_by_label("Elevation (deg)").fill("40")
        page.get_by_role("button", name="Go").click()
        page.wait_for_function("() => document.querySelector('[aria-label=Target] .lcd').textContent.includes('az 15.00')", timeout=15000)

        # Corrections: nudges add to the offsets; Close loop turns the camera loop on (it waits
        # for a camera centroid; none in this test) and Open loop off again.
        page.get_by_role("button", name="Elevation up").click()
        page.get_by_role("button", name="Elevation up").click()
        page.wait_for_function("() => document.querySelector('.corr').textContent.includes('el 20″')", timeout=10000)
        page.get_by_role("button", name="Zero nudge").click()
        page.wait_for_function("() => document.querySelector('.corr').textContent.includes('el 0″')", timeout=10000)
        page.get_by_role("button", name="Close loop").click()
        status = page.get_by_label("Camera loop status")
        page.wait_for_function("() => document.querySelector('[aria-label=\"Camera loop status\"]').textContent.includes('waiting for ')", timeout=10000)
        assert page.get_by_role("button", name="Close loop").get_attribute("aria-pressed") == "true"
        assert page.get_by_label("Loop state").text_content() == "CLOSING"
        # The centroid stripchart is there, with the geometry from mount-svc but no centroids.
        page.wait_for_function("() => document.querySelector('[aria-label=\"Centroid now\"]').textContent.includes('no locked centroid')", timeout=10000)
        assert page.locator("[aria-label=Centroid] canvas").is_visible()
        assert "0.575″/px" in page.locator(".corr").text_content() and "(config)" in page.locator(".corr").text_content()
        page.get_by_role("button", name="Calibrate").click()
        page.wait_for_function("() => document.querySelector('.statusline').textContent.includes('calibrating needs')", timeout=10000)
        page.get_by_role("button", name="Open loop").click()
        page.wait_for_function("() => document.querySelector('[aria-label=\"Camera loop status\"]').textContent.includes('Open loop')", timeout=10000)
        assert page.get_by_label("Loop state").text_content() == "OPEN"
        assert status.is_visible()

        # The imaging profile picker (sim-altaz: the one default profile) and its pixel scale.
        assert page.get_by_label("Imaging profile").is_visible()
        assert "0.57″/px" in page.locator("label.imaging").text_content()
        page.get_by_role("button", name="Red").click()
        assert page.evaluate("() => document.documentElement.dataset.theme") == "red"

        page.get_by_role("button", name="STOP").click()
        page.wait_for_function("() => document.querySelector('.statusline').textContent.includes('stop')", timeout=15000)
        # No stray text from malformed templates (htm needs self-closed void elements).
        stray = page.evaluate("""() => { const w = document.createTreeWalker(document.querySelector('main'), NodeFilter.SHOW_TEXT);
          const bad = []; while (w.nextNode()) { const t = w.currentNode.textContent.trim();
          if (['section','div','label','span'].includes(t)) bad.push(t); } return bad; }""")
        assert not stray, stray
        browser.close()
    assert not errors, errors


def test_drives_screen(gui_url):
    errors = []
    with playwright.sync_playwright() as p:
        try:
            browser = p.chromium.launch()
        except Exception as e:  # noqa: BLE001
            pytest.skip(f"no Chromium for Playwright: {e}")
        page = browser.new_page(viewport={"width": 1440, "height": 1100})
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
        page.goto(gui_url)
        page.get_by_role("button", name="Drives").click()
        assert page.evaluate("() => location.hash") == "#drives"
        page.wait_for_selector("[aria-label='Axis az'] .badge")
        page.wait_for_function("() => document.querySelector(\"[aria-label='Axis az'] .badge\").textContent !== 'no data'", timeout=15000)

        # Simulation: no arming needed. Jog az by +1 deg and wait for the event.
        az = page.locator("[aria-label='Axis az']")
        az.get_by_role("button", name="Jog az plus 1 degrees").click()
        page.wait_for_function("() => document.querySelector(\"[aria-label='Axis az'] .reply\")?.textContent.startsWith('jog az')", timeout=15000)
        page.wait_for_function("() => document.querySelector(\"[aria-label='Axis az'] .badge\").textContent === 'operation enabled'", timeout=15000)
        page.wait_for_function("() => document.querySelector('.statusline').textContent.includes('jog done')", timeout=20000)
        assert "OPERATION_ENABLED" in page.locator("[aria-label='Drive events']").text_content()

        # Frequency response of az (enabled by the jog): a short shaped sweep through mount-rt's
        # simulated plant (0.544 kg m^2), measured, analysed and plotted.
        fr = page.locator("[aria-label='Frequency response']")
        page.on("dialog", lambda d: d.accept())
        fr.get_by_label("Periods").fill("3")
        fr.get_by_label("Periods").dispatch_event("change")
        fr.get_by_label("Amplitude ″").fill("20")
        fr.get_by_label("Amplitude ″").dispatch_event("change")
        fr.get_by_role("button", name="Measure").click()
        fr.locator("progress").wait_for(timeout=10000)
        page.wait_for_function("() => document.querySelector(\"[aria-label='Frequency response'] .identresult\")", timeout=60000)
        text = fr.text_content()
        assert "kg m^2" in text and "resonance" in text, text
        j = float(text.split("Inertia")[1].split("kg")[0])
        assert 0.45 < j < 0.65, text
        assert fr.locator("canvas").count() == 2
        assert fr.get_by_label("Earlier measurements").count() == 1
        # The drive's filters as its (simulated) memory holds them, then a measurement with
        # them bypassed: the result says so, and the filters are back afterwards.
        fr.get_by_role("button", name="Read drive filters").click()
        page.wait_for_function("() => document.querySelector('.drivefilters table')?.textContent.includes('notch')", timeout=15000)
        assert "211" in fr.locator(".drivefilters").text_content()
        fr.get_by_label("Notches off").check()
        fr.get_by_role("button", name="Measure").click()
        page.wait_for_function("() => document.querySelector(\"[aria-label='Frequency response'] .identresult\")?.textContent.includes('bypassed')", timeout=90000)
        fr.get_by_label("Notches off").uncheck()
        fr.get_by_role("button", name="Read drive filters").click()
        page.wait_for_function("() => (document.querySelector('.drivefilters table')?.textContent.match(/notch/g) || []).length === 3", timeout=15000)
        assert "Restore filters" not in fr.text_content()
        # Controller design from that measurement, then tried in the simulated drive.
        des = fr.locator("[aria-label='Controller design']")
        des.get_by_role("button", name="Design").click()
        page.wait_for_function("() => document.querySelector(\"[aria-label='Controller design'] table.margins\")", timeout=60000)
        dt = des.text_content()
        assert "Phase margin" in dt and "proposed" in dt and "Model check" in dt, dt
        assert des.locator("canvas").count() == 3
        des.get_by_role("button", name="Try in simulator").click()
        page.wait_for_function("() => document.querySelector(\"[aria-label='Controller design']\").textContent.includes('simulated servo updated')", timeout=10000)
        if os.environ.get("MAXMOUNT_SHOT_IDENT"):
            fr.screenshot(path=os.environ["MAXMOUNT_SHOT_IDENT"])

        page.locator("[aria-label='Bus and controller']").get_by_role("button", name="Disable all").click()
        page.wait_for_function("() => document.querySelector(\"[aria-label='Axis az'] .badge\").textContent !== 'operation enabled'", timeout=15000)
        stray = page.evaluate("""() => { const w = document.createTreeWalker(document.querySelector('.drives'), NodeFilter.SHOW_TEXT);
          const bad = []; while (w.nextNode()) { const t = w.currentNode.textContent.trim();
          if (['section','div','label','span','input'].includes(t)) bad.push(t); } return bad; }""")
        assert not stray, stray
        page.get_by_role("button", name="Track").click()
        assert page.locator("[aria-label='Target']").is_visible()
        browser.close()
    assert not errors, errors


def test_pass_preview(gui_url, monkeypatch):
    """Clicking a pass previews it on the Sky and Ground track views. The test TLE is from 2008,
    so the passes op is replaced by one that searches from the TLE epoch (no network needed)."""
    from maxmount_svc.proto import mpb
    from maxmount_svc.targets import SatelliteTarget

    from .conftest import ISS

    seen = []

    def passes(self, args):
        seen.append(args)
        epoch = SatelliteTarget(self.settings.site, *ISS).epoch_ns
        req = mpb.PassesRequest(tle=mpb.Tle(name="ISS", line1=ISS[0], line2=ISS[1]), hours=24, start_ns=epoch)
        rep = mpb.PassesReply()
        rep.ParseFromString(self.client.query("svc/passes", req.SerializeToString(), timeout=60))
        rows = []
        for i, p in enumerate(rep.passes):
            d = gateway_mod._msg_to_dict(p)
            d.update(name="ISS", pass_index=i, line1=ISS[0], line2=ISS[1], planned=True)
            self._add_lighting(d)
            if args.get("all"):  # like the real all-in-group search: planned on selection
                d.update(planned=False, chosen={}, plans=[])
            rows.append(d)
        return True, f"{len(rows)} passes (test)", {"passes": rows, "names": ["ISS"]}

    import maxmount_svc.gateway as gateway_mod
    monkeypatch.setattr(Gateway, "_passes", passes)
    errors = []
    with playwright.sync_playwright() as p:
        try:
            browser = p.chromium.launch()
        except Exception as e:  # noqa: BLE001
            pytest.skip(f"no Chromium for Playwright: {e}")
        page = browser.new_page(viewport={"width": 1440, "height": 1000})
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
        page.goto(gui_url + "#passes")
        assert page.locator("[aria-label='Ground track'] canvas").is_visible()
        rows = page.locator("[aria-label=Passes] tbody tr")
        try:
            rows.first.wait_for(timeout=60000)
        except Exception:
            raise AssertionError(page.locator("[aria-label=Passes] .small").first.text_content() + " | " + page.locator(".statusline").text_content())
        rows.nth(1).click()
        page.wait_for_selector("[aria-label='Pass details'] table.kv", timeout=15000)
        detail = page.locator("[aria-label='Pass details']").text_content()
        assert "ISS" in detail and "AOS" in detail and "Lighting" in detail
        assert "109 × 73 m" in detail and "standard -2.5" in detail or "not sunlit" in detail
        assert rows.nth(1).get_attribute("aria-selected") == "true"
        page.get_by_text("AOS to LOS").wait_for(timeout=5000)
        # Hovering over the previewed pass gives the time, sunlit or not, and the sky at the site.
        sky = page.locator("[aria-label='Sky'] canvas")
        box = sky.bounding_box()
        tip = page.locator("[aria-label='Sky']").get_by_role("tooltip")
        found = False
        for gy in range(2, 62, 2):
            for gx in range(2, 62, 2):
                page.mouse.move(box["x"] + box["width"] * gx / 64, box["y"] + box["height"] * gy / 64)
                if tip.count():
                    found = True
                    break
            if found:
                break
        assert found, "no pass point found under the mouse"
        t = tip.text_content()
        assert "UTC" in t and ("sunlit" in t or "shadow" in t) and "Sun" in t and "NaN" not in t and " km" in t, t
        tb, cb = tip.bounding_box(), box
        assert cb["x"] - 5 < tb["x"] < cb["x"] + cb["width"] + 20, (tb, cb)  # placed at the canvas, not off to the side
        page.mouse.move(0, 0)
        # A refused Track (the test machine's clock is unknown or too poor, and the 2008 pass is
        # long over) must leave the preview in place.
        rows.nth(1).get_by_role("button", name="Track").click()
        page.wait_for_function("() => document.querySelector('.statusline').textContent.includes('target: refused')", timeout=15000)
        assert page.locator("[aria-label='Pass details'] table.kv").is_visible()
        if page.locator("[aria-label=Passes] .clockwarn").count():
            page.locator("[aria-label=Passes] .clockwarn").get_by_label("Track anyway").check()
        rows.nth(1).click()  # again: clears
        page.wait_for_selector("[aria-label='Pass details'] table.kv", state="detached", timeout=5000)
        # Changing a selector searches again by itself; 'all in group' hides the watch list.
        sizes = page.locator("[aria-label=Passes]").get_by_label("Size").locator("option").all_text_contents()
        assert sizes[0] == "any" and "px" in sizes[1]
        calls = len(seen)
        page.locator("[aria-label=Passes]").get_by_label("Size").select_option("20")
        page.wait_for_timeout(1500)
        assert seen[-1]["min_size_arcsec"] == 20
        page.locator("[aria-label=Passes]").get_by_label("Size").select_option("any")
        page.wait_for_timeout(1000)
        page.get_by_label("Max el ≥").select_option("30")
        page.wait_for_timeout(1500)
        assert len(seen) > calls and seen[-1]["min_max_el_deg"] == 30
        page.get_by_label("Objects").select_option("all")
        page.wait_for_timeout(1500)
        assert seen[-1]["all"] is True and page.get_by_label("Add an object to the watch list").count() == 0
        page.get_by_label("Objects").select_option("watch")
        page.get_by_label("Max el ≥").select_option("0")
        page.wait_for_timeout(1500)
        page.get_by_label("Objects").select_option("all")
        page.wait_for_timeout(1500)
        lit_before = rows.nth(0).locator("td").nth(4).text_content()
        rows.nth(0).click()
        page.wait_for_function("() => !document.querySelector('[aria-label=Passes] tbody tr td:nth-child(8)').textContent.includes('—')", timeout=15000)
        assert rows.nth(0).locator("td").nth(4).text_content() == lit_before != "?"
        rows.nth(0).click()
        page.get_by_label("Objects").select_option("watch")
        page.wait_for_timeout(1500)
        rows.nth(0).press("Enter")
        page.wait_for_selector("[aria-label='Pass details'] table.kv", timeout=15000)
        page.locator("[aria-label='Pass details']").get_by_role("button", name="Clear").click()
        page.wait_for_selector("[aria-label='Pass details'] table.kv", state="detached", timeout=5000)
        # The Track screen no longer has the passes table; its sky panel shows the live target.
        page.locator("nav").get_by_role("button", name="Track").click()
        assert page.evaluate("() => location.hash") == ""
        assert not page.locator("[aria-label=Passes]").is_visible()
        browser.close()
    assert not errors, errors


def test_conjunctions_tab(gui_url, monkeypatch, served):  # noqa: F811
    """The Conjunctions tab lists SOCRATES events visible from the site and previews one with
    both objects' paths. Data are injected (2008 ISS elements), so no network is needed."""
    from maxmount_svc import socrates

    from .conftest import ISS
    from .test_socrates import PAIR_OMM, iss_conjunctions

    _client, settings = served
    text, p = iss_conjunctions(settings.site, settings.tracking.horizon_min_el_deg)
    orig_conj = Gateway._conjunctions

    def conjunctions(self, args):
        self.socrates = getattr(self, "_test_soc", None) or socrates.Socrates.from_text(text)
        self._test_soc = self.socrates
        self.socrates.pair = lambda a, b: socrates.omm_to_tles(PAIR_OMM)
        if not getattr(self, "_test_tles", False):
            real = self.tles.group
            self.tles.group = lambda g: ({"ISS (ZARYA)": ISS}, "test") if g == "active" else real(g)
            self._test_tles = True
        return orig_conj(self, {**args, "start_ns": str(p.rise_ns - 3600 * 10**9), "hours": 3})

    monkeypatch.setattr(Gateway, "_conjunctions", conjunctions)
    errors = []
    with playwright.sync_playwright() as pw:
        try:
            browser = pw.chromium.launch()
        except Exception as e:  # noqa: BLE001
            pytest.skip(f"no Chromium for Playwright: {e}")
        page = browser.new_page(viewport={"width": 1440, "height": 1000})
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
        page.goto(gui_url + "#passes")
        page.get_by_role("tab", name="Conjunctions (SOCRATES)").first.click()
        conj = page.locator("[aria-label=Conjunctions]")
        rows = conj.locator("tbody tr:not(.empty)")
        conj.get_by_label("Lighting").select_option("any")
        conj.get_by_label("co-orbiting pairs").check()
        rows.first.wait_for(timeout=30000)
        assert "ISS (ZARYA)" in rows.first.text_content() and "TEST DEBRIS" in rows.first.text_content()
        rows.first.click()
        detail = page.locator("[aria-label='Conjunction details']")
        detail.wait_for(timeout=30000)
        assert "(99001)" in detail.text_content() and "apart at" in detail.text_content()
        page.get_by_text("✕: closest approach").wait_for(timeout=5000)
        # Track is refused here (old pass, poor test clock) but must not break anything.
        rows.first.get_by_role("button", name="Track").click()
        page.wait_for_function("() => document.querySelector('.statusline').textContent.includes('target')", timeout=30000)
        detail.get_by_role("button", name="Clear").click()
        page.wait_for_selector("[aria-label='Conjunction details']", state="detached", timeout=5000)
        page.get_by_role("tab", name="Upcoming passes").first.click()
        assert page.locator("[aria-label=Passes]").is_visible() and not conj.is_visible()
        browser.close()
    assert not errors, errors


def test_aircraft_tab(gui_url, monkeypatch, served, tmp_path):  # noqa: F811
    """The Aircraft tab with simulated ADS-B traffic: the list refreshes, a click selects an
    aircraft and shows its details, and the map and sky draw without errors."""
    import threading

    from maxmount_svc import adsb

    _client, settings = served
    path = tmp_path / "aircraft.json"
    stop = threading.Event()
    sim = threading.Thread(target=adsb.run_simulator, args=(settings.site, str(path)),
                           kwargs={"n": 12, "period_s": 0.5, "stop": stop.is_set}, daemon=True)
    sim.start()
    orig = Gateway._aircraft

    def aircraft(self, args):
        if self.adsb.source != str(path):
            self.adsb = adsb.AdsbSource(str(path))
        return orig(self, args)

    monkeypatch.setattr(Gateway, "_aircraft", aircraft)
    errors = []
    try:
        with playwright.sync_playwright() as pw:
            try:
                browser = pw.chromium.launch()
            except Exception as e:  # noqa: BLE001
                pytest.skip(f"no Chromium for Playwright: {e}")
            page = browser.new_page(viewport={"width": 1440, "height": 1000})
            page.on("pageerror", lambda e: errors.append(str(e)))
            page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
            page.goto(gui_url + "#passes")
            page.get_by_role("tab", name="Aircraft (ADS-B)").first.click()
            panel = page.locator("[aria-label=Aircraft]")
            panel.get_by_label("Which aircraft").select_option("all")
            panel.get_by_label("Aircraft range").select_option("200")
            rows = panel.locator("tbody tr:not(.empty)")
            rows.first.wait_for(timeout=15000)
            assert "SIM" in rows.first.text_content()
            rows.first.click()
            page.wait_for_selector("[aria-label='Aircraft details'] table.kv", timeout=10000)
            assert "ICAO" in page.locator("[aria-label='Aircraft details']").text_content()
            page.get_by_text("Arrows: aircraft along their track").wait_for(timeout=5000)
            # Zoom: the map's radius steps independently of the list's range, and back to auto.
            views = page.locator(".pv-views")
            views.get_by_role("button", name="Zoom in").click()
            views.get_by_text("100 km around the site · list within 200 km").wait_for(timeout=5000)
            views.locator("canvas").first.hover()
            page.mouse.wheel(0, -200)
            views.get_by_text("50 km around the site").wait_for(timeout=5000)
            views.get_by_role("button", name="auto").click()
            views.get_by_text("200 km around the site").wait_for(timeout=5000)
            page.wait_for_timeout(2500)  # a couple of refreshes keep the selection
            assert rows.locator("[aria-selected=true]").count() == 0 and panel.locator("tr.selected").count() == 1
            page.get_by_role("tab", name="Upcoming passes").first.click()
            assert page.locator("[aria-label=Passes]").is_visible()
            browser.close()
    finally:
        stop.set()
    assert not errors, errors


@pytest.mark.parametrize("engine", ["chromium", "firefox"])
def test_dslr_panel(gui_url, served, tmp_path, engine):  # noqa: F811
    """The Track screen's stills-camera panel with the simulated camera: live view, a setting,
    capture, and the last capture with its histogram; the image stays inside its box (Firefox
    once let it overflow)."""
    from maxmount_svc import camera
    from maxmount_svc.mount import MountClient

    _client, settings = served
    cam_client = MountClient(settings.zenoh)
    svc = camera.CameraService(cam_client, camera.SimBackend(time_scale=0.01), "dslr", tmp_path, liveview_fps=10)
    svc.start()
    errors = []
    try:
        with playwright.sync_playwright() as pw:
            try:
                browser = getattr(pw, engine).launch()
            except Exception as e:  # noqa: BLE001
                pytest.skip(f"no {engine} for Playwright: {e}")
            page = browser.new_page(viewport={"width": 1440, "height": 1000})
            page.on("pageerror", lambda e: errors.append(str(e)))
            page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
            page.goto(gui_url)
            panel = page.locator("[aria-label='C8 camera']")
            # The ZWO is on the C8 by default; the panel points at the D500 profile.
            page.get_by_text("choose its profile in the header").wait_for(timeout=15000)
            page.get_by_label("Imaging profile").select_option("c8_d500")

            def image_fits():
                box, img = panel.locator(".camview").bounding_box(), panel.locator(".camview .frameimg").bounding_box()
                assert img["width"] <= box["width"] + 1 and img["height"] <= box["height"] + 1, (box, img)
            panel.get_by_role("button", name="Live view").wait_for(timeout=15000)
            page.wait_for_function("() => !document.querySelector(\"[aria-label='C8 camera'] button\").disabled", timeout=15000)
            panel.get_by_role("button", name="Live view").click()
            panel.locator(".frameimg[aria-label='live view']").wait_for(timeout=10000)
            assert "LIVE" in panel.locator(".tag").text_content()
            image_fits()
            # Zoom on the clicked point (upper left), drag pans, a plain click zooms out.
            view, img_sel = panel.locator(".camview"), "[aria-label='C8 camera'] .camview .frameimg"
            b = view.bounding_box()
            view.click(position={"x": b["width"] * 0.25, "y": b["height"] * 0.25})
            assert "3×" in panel.locator(".tag").text_content()
            shift = lambda: page.evaluate(f"() => {{ const m = new DOMMatrix(getComputedStyle(document.querySelector(\"{img_sel}\")).transform); return [m.e, m.f]; }}")
            tx, ty = shift()  # the clicked point (-w/4, -h/4 from the centre) moves to the centre
            assert tx == pytest.approx(3 * b["width"] / 4, abs=4) and ty == pytest.approx(3 * b["height"] / 4, abs=4), (tx, ty, b)
            cx, cy = b["x"] + b["width"] / 2, b["y"] + b["height"] / 2
            page.mouse.move(cx, cy)
            page.mouse.down()
            page.mouse.move(cx - 30, cy - 20, steps=5)
            page.mouse.up()
            tx2, ty2 = shift()
            assert tx2 == pytest.approx(tx - 30, abs=4) and ty2 == pytest.approx(ty - 20, abs=4), (tx, ty, tx2, ty2)
            assert "3×" in panel.locator(".tag").text_content()  # a drag does not zoom out
            view.click()
            assert "3×" not in panel.locator(".tag").text_content()
            panel.get_by_role("button", name="Live view on").click()
            panel.get_by_label("ISO").select_option("400")
            page.wait_for_function("() => document.querySelector(\"[aria-label='C8 camera'] select[aria-label=ISO]\").value === '400'", timeout=10000)
            panel.get_by_role("button", name="Capture").click()
            panel.locator(".frameimg[aria-label='last capture']").wait_for(timeout=15000)
            assert "ISO 400" in panel.locator(".tag").text_content()
            image_fits()
            page.wait_for_function("() => document.querySelector(\"[aria-label='C8 camera'] .dslr-info\").textContent.includes('capture 1')", timeout=10000)
            assert "median" in panel.locator(".dslr-info").text_content()
            browser.close()
    finally:
        svc.close()
        cam_client.close()
    assert not errors, errors


@pytest.mark.parametrize("engine", ["chromium", "firefox"])
def test_zwo_panel(gui_url, served, tmp_path, engine):  # noqa: F811
    """The C8 panel with the ZWO profile (the sim system's default) and the simulated ASI224MC:
    video, a numeric setting typed in, capture to FITS; the image stays inside its box."""
    from maxmount_svc import zwo
    from maxmount_svc.camera import CameraService
    from maxmount_svc.mount import MountClient

    _client, settings = served
    cam_client = MountClient(settings.zenoh)
    svc = CameraService(cam_client, zwo.ZwoSimBackend(), "zwo", tmp_path, liveview_fps=10)
    svc.start()
    errors = []
    try:
        with playwright.sync_playwright() as pw:
            try:
                browser = getattr(pw, engine).launch()
            except Exception as e:  # noqa: BLE001
                pytest.skip(f"no {engine} for Playwright: {e}")
            page = browser.new_page(viewport={"width": 1440, "height": 1000})
            page.on("pageerror", lambda e: errors.append(str(e)))
            page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
            page.goto(gui_url)
            panel = page.locator("[aria-label='C8 camera']")
            panel.get_by_role("button", name="Video").wait_for(timeout=15000)
            page.wait_for_function("() => !document.querySelector(\"[aria-label='C8 camera'] button\").disabled", timeout=15000)
            panel.get_by_role("button", name="Video").click()
            panel.locator(".frameimg[aria-label='live view']").wait_for(timeout=10000)
            assert "LIVE · 640×480" in panel.locator(".tag").text_content()
            page.wait_for_function("() => /\\d+\\.\\d fps/.test(document.querySelector(\"[aria-label='C8 camera'] .head\").textContent)", timeout=10000)
            box, img = panel.locator(".camview").bounding_box(), panel.locator(".camview .frameimg").bounding_box()
            assert img["width"] <= box["width"] + 1 and img["height"] <= box["height"] + 1
            gain = panel.get_by_label("Gain")
            gain.fill("300")
            gain.press("Enter")
            page.wait_for_function("() => document.querySelector(\"[aria-label='C8 camera'] input[aria-label=Gain]\").value === '300'", timeout=10000)
            page.wait_for_timeout(1500)  # redraws must not overwrite the field
            assert gain.input_value() == "300"
            panel.get_by_label("ROI").select_option("320x240")
            page.wait_for_function("() => document.querySelector(\"[aria-label='C8 camera'] .tag\")?.textContent.includes('320×240')", timeout=10000)
            panel.get_by_role("button", name="Capture frame").click()
            page.wait_for_function("() => document.querySelector(\"[aria-label='C8 camera'] .dslr-info\").textContent.includes('.fits')", timeout=15000)
            # Inspect opens the capture's FITS in the JS9 viewer.
            href = panel.get_by_role("link", name="Inspect").get_attribute("href")
            assert href.startswith("js9.html?path=") and ".fits" in href, href
            # Preview display: zscale by default with its levels; the ASI224MC is a colour camera,
            # so no colour map (its preview is RGB); a right-drag (contrast/bias) is drawn in the
            # browser.
            assert "zscale" in panel.locator(".tag").text_content()
            assert panel.get_by_label("Colour map").count() == 0
            b = panel.locator(".camview").bounding_box()
            page.mouse.move(b["x"] + b["width"] / 2, b["y"] + b["height"] / 2)
            page.mouse.down(button="right")
            page.mouse.move(b["x"] + b["width"] / 2 - 60, b["y"] + b["height"] / 2 - 40, steps=4)
            page.mouse.up(button="right")
            assert " c " in panel.locator(".tag").text_content() and panel.locator(".camview.zoom").count() == 0
            panel.get_by_role("button", name="Reset contrast").click()
            panel.get_by_label("Preview scale").select_option("minmax")
            page.wait_for_function("() => document.querySelector(\"[aria-label='C8 camera'] .tag\").textContent.includes('minmax')", timeout=10000)
            panel.get_by_label("Preview scale").select_option("zscale")
            # SER recording: a 1 s recording with progress, ROI locked meanwhile; then one stopped by hand.
            panel.get_by_label("Record seconds").fill("1")
            panel.get_by_label("Record frames").fill("0")
            panel.get_by_role("button", name="● Record SER").click()
            panel.get_by_role("button", name="Stop recording").wait_for(timeout=10000)
            assert "REC" in panel.locator(".head").text_content() and panel.get_by_label("ROI").is_disabled()
            page.wait_for_function("() => /recorded \\d+ frames .*\\.ser on the Pi: 1 s recorded/.test(document.querySelector(\"[aria-label='C8 camera'] .dslr-info\").textContent)", timeout=15000)
            assert not panel.get_by_label("ROI").is_disabled()
            panel.get_by_label("Record seconds").fill("0")
            panel.get_by_role("button", name="● Record SER").click()
            panel.get_by_role("button", name="Stop recording").click()
            page.wait_for_function("() => /: stopped/.test(document.querySelector(\"[aria-label='C8 camera'] .dslr-info\").textContent)", timeout=15000)
            sers = list(tmp_path.glob("zwo/*/*.ser"))
            assert len(sers) == 2 and all(p.with_suffix(".json").exists() for p in sers)
            # ROI tracking: lock, overlay on the target, the ROI moves; a click picks; Center ROI.
            panel.get_by_role("button", name="Track ROI").click()
            page.wait_for_function("() => document.querySelector(\"[aria-label='C8 camera'] .toolbar.track\")?.textContent.includes('locked')", timeout=15000)
            panel.locator("svg.track-overlay circle").wait_for(timeout=10000)
            page.wait_for_function("() => document.querySelector(\"[aria-label='C8 camera'] .toolbar.track\").textContent.includes('px/s')", timeout=10000)
            box = panel.locator(".camview").bounding_box()
            panel.locator(".camview").click(position={"x": box["width"] / 2, "y": box["height"] / 2})
            page.wait_for_function("() => document.querySelector(\"[aria-label='C8 camera'] .dslr-info\").textContent.includes('object picked')", timeout=10000)
            assert panel.locator(".camview.zoom").count() == 0  # a click while tracking picks, it does not zoom
            panel.get_by_role("button", name="Center ROI").click()
            page.wait_for_function("() => document.querySelector(\"[aria-label='C8 camera'] .toolbar.track\").textContent.includes('ROI at the sensor centre')", timeout=10000)
            panel.get_by_role("button", name="Video on").click()
            # Video off: the last video frame stays (newer than the last capture), not the capture.
            panel.locator(".frameimg[aria-label='last live frame']").wait_for(timeout=10000)
            assert "last live frame" in panel.locator(".tag").text_content()
            assert page.evaluate("() => getComputedStyle(document.querySelector(\"[aria-label='C8 camera'] .frameimg\")).imageRendering") in ("pixelated", "crisp-edges")
            browser.close()
    finally:
        svc.close()
        cam_client.close()
    assert not errors, errors


@pytest.mark.parametrize("engine", ["chromium"])
def test_zwo_cooler(gui_url, served, tmp_path, engine):  # noqa: F811
    """The cooled ASI533MM (simulated): the cooler bar turns the cooler on, sets the target,
    shows the sensor cooling with the power, and the anti-dew heater."""
    from maxmount_svc import zwo
    from maxmount_svc.camera import CameraService
    from maxmount_svc.mount import MountClient

    _client, settings = served
    cam_client = MountClient(settings.zenoh)
    svc = CameraService(cam_client, zwo.ZwoSimBackend(model="ASI533MM"), "zwo", tmp_path, liveview_fps=10)
    svc.start()
    errors = []
    try:
        with playwright.sync_playwright() as pw:
            try:
                browser = getattr(pw, engine).launch()
            except Exception as e:  # noqa: BLE001
                pytest.skip(f"no {engine} for Playwright: {e}")
            page = browser.new_page(viewport={"width": 1440, "height": 1000})
            page.on("pageerror", lambda e: errors.append(str(e)))
            page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
            page.goto(gui_url)
            bar = page.locator("[aria-label='C8 camera'] [aria-label=Cooler]")
            bar.get_by_role("button", name="Cooler").wait_for(timeout=15000)
            # A mono camera's preview takes a colour map, drawn in the browser.
            panel = page.locator("[aria-label='C8 camera']")
            panel.get_by_role("button", name="Video").click()
            panel.locator(".frameimg[aria-label='live view']").wait_for(timeout=10000)
            panel.get_by_label("Colour map").select_option("heat")
            page.wait_for_timeout(800)
            rgb = page.evaluate("() => { const c = document.querySelector(\"[aria-label='C8 camera'] .frameimg\"); const d = c.getContext('2d').getImageData(0, 0, c.width, c.height).data; let r = 0, b = 0; for (let i = 0; i < d.length; i += 4) { r += d[i]; b += d[i + 2]; } return [r, b]; }")
            assert rgb[0] > 1.5 * rgb[1], rgb  # heat: red over blue
            panel.get_by_label("Colour map").select_option("grey")
            panel.get_by_role("button", name="Video on").click()
            assert "off" in bar.text_content()
            target = bar.get_by_label("Target")
            target.fill("-10")
            target.press("Enter")
            page.wait_for_function("() => document.querySelector(\"[aria-label='C8 camera'] [aria-label=Cooler] input\").value === '-10'", timeout=10000)
            bar.get_by_role("button", name="Cooler").click()
            bar.get_by_role("button", name="Cooler on").wait_for(timeout=10000)
            page.wait_for_function("() => /cooling · power \\d+ %/.test(document.querySelector(\"[aria-label='C8 camera'] [aria-label=Cooler]\").textContent)", timeout=10000)
            bar.get_by_label("Anti-dew").select_option("on")
            page.wait_for_function("() => document.querySelector(\"[aria-label='C8 camera'] [aria-label=Cooler] select\").value === 'on'", timeout=10000)
            bar.get_by_role("button", name="Cooler on").click()
            bar.get_by_role("button", name="Cooler", exact=True).wait_for(timeout=10000)
            browser.close()
    finally:
        svc.close()
        cam_client.close()
    assert not errors, errors


def test_closed_loop_and_centroid_chart(gui_url, served, tmp_path):  # noqa: F811
    """With the simulated ZWO (simsky: the target off the boresight by the simulated pointing
    error): Close loop takes the separation out, and the centroid stripchart plots it."""
    import math

    from maxmount_svc import zwo
    from maxmount_svc.camera import CameraService
    from maxmount_svc.mount import MountClient
    from maxmount_svc.proto import mpb
    from maxmount_svc.simsky import SimSky

    from .test_camera import cmd
    from .test_service_e2e import StatusWatch

    client, settings = served
    errors = []
    with MountClient(settings.zenoh) as cam_client, playwright.sync_playwright() as p:
        backend = zwo.ZwoSimBackend()
        settings.zwo.sim_model = None  # the raw encoder direction plus sim_az/el_error (no pointing model here)
        sky = SimSky(settings, cam_client)
        backend.sky = sky.offset_px
        cam = CameraService(cam_client, backend, "zwo", tmp_path, liveview_fps=5)
        cam.start()
        try:
            try:
                browser = p.chromium.launch()
            except Exception as e:  # noqa: BLE001
                pytest.skip(f"no Chromium for Playwright: {e}")
            page = browser.new_page(viewport={"width": 1600, "height": 1000})
            page.on("pageerror", lambda e: errors.append(str(e)))
            page.goto(gui_url)
            page.get_by_role("button", name="Choose target…").click()
            page.get_by_role("tab", name="Az / El").click()
            az0 = math.degrees(client.axis("az").cmd_position_rad) % 360
            page.get_by_label("Azimuth (deg, north = 0, east = 90)").fill(f"{az0 + 3:.2f}")
            page.get_by_label("Elevation (deg)").fill("45")
            page.get_by_role("button", name="Go").click()
            watch = StatusWatch(cam_client)
            try:
                watch.wait(lambda s: s.state == mpb.SERVICE_STATE_TRACKING, timeout=60)
            finally:
                watch.sub.undeclare()
            page.wait_for_timeout(2500)  # the axes catch up with the trajectory
            with MountClient(settings.zenoh) as ctl:
                assert cmd(ctl, "zwo", set=mpb.SetCameraSetting(name="roi", value="640x480")).ok
                assert cmd(ctl, "zwo", roi_track=mpb.RoiTrack(on=True)).ok
            # Open loop: the chart shows the pointing error (about 47" from the boresight).
            page.wait_for_function("() => document.querySelector('[aria-label=\"Centroid now\"]').textContent.includes('x-el')", timeout=20000)
            r0 = float(page.get_by_label("Centroid now").text_content().split("r ")[1].split("″")[0])
            assert r0 > 20
            page.get_by_role("button", name="Close loop").click()
            page.wait_for_function("() => document.querySelector('[aria-label=\"Loop state\"]').textContent === 'CLOSED'", timeout=20000)
            page.wait_for_function("() => { const t = document.querySelector('[aria-label=\"Centroid now\"]').textContent;"
                                   " return t.includes('r ') && parseFloat(t.split('r ')[1]) < 3; }", timeout=60000)
            page.wait_for_timeout(3000)
            # It found the simulated pointing error (not a star): offsets on the sky as simulated.
            watch = StatusWatch(cam_client)
            try:
                z = settings.zwo
                st = watch.wait(lambda s: abs(s.offsets.el_arcsec - z.sim_el_error_arcsec) < 3, timeout=30)
                assert st.offsets.az_arcsec * math.cos(math.radians(45)) == pytest.approx(z.sim_az_error_arcsec, abs=3)
            finally:
                watch.sub.undeclare()
            page.locator("[aria-label=Centroid]").screenshot(path=str(tmp_path / "centroid.png"))
            page.locator("[aria-label=Corrections]").screenshot(path=str(tmp_path / "corrections.png"))
            page.locator("main.col-main").screenshot(path=str(tmp_path / "main.png"))
            page.set_viewport_size({"width": 1280, "height": 900})
            page.wait_for_timeout(500)
            page.locator("main.col-main").screenshot(path=str(tmp_path / "main-1280.png"))
            for wv in (1920, 2560):
                page.set_viewport_size({"width": wv, "height": 1200})
                page.wait_for_timeout(500)
                page.locator("main.col-main").screenshot(path=str(tmp_path / f"main-{wv}.png"))
            page.get_by_role("button", name="Open loop").click()
            page.wait_for_function("() => document.querySelector('[aria-label=\"Loop state\"]').textContent === 'OPEN'", timeout=10000)
            browser.close()
        finally:
            cam.close()
            backend.close()
            sky.close()
    assert not errors, errors


@pytest.fixture
def adsb_file(served, tmp_path):  # noqa: F811
    """Simulated aircraft.json that mount-svc and the gateway both read (request before gui_url)."""
    from maxmount_svc import adsb

    _client, settings = served
    path = tmp_path / "aircraft.json"
    settings.adsb.source = str(path)
    stop = threading.Event()
    sim = threading.Thread(target=adsb.run_simulator, args=(settings.site, str(path)),
                           kwargs={"n": 12, "period_s": 0.5, "stop": stop.is_set}, daemon=True)
    sim.start()
    try:
        yield path
    finally:
        stop.set()


def test_track_screen_sky_and_ground(adsb_file, gui_url, tmp_path):
    """The track screen always shows the Sky (top left) and the Ground track (top right); with
    an aircraft as the target the ground view shows its trail and predicted path."""
    errors = []
    with playwright.sync_playwright() as pw:
        try:
            browser = pw.chromium.launch()
        except Exception as e:  # noqa: BLE001
            pytest.skip(f"no Chromium for Playwright: {e}")
        page = browser.new_page(viewport={"width": 1600, "height": 1000})
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
        page.goto(gui_url)
        sky, ground = page.locator("[aria-label='Sky now']"), page.locator("[aria-label='Ground now']")
        assert sky.is_visible() and ground.is_visible()
        sb, gb = sky.bounding_box(), ground.bounding_box()
        assert sb["x"] < gb["x"] and abs(sb["y"] - gb["y"]) < 5  # side by side along the top
        ground.get_by_text("Shows the ground track when").wait_for(timeout=5000)

        page.goto(gui_url + "#passes")
        page.get_by_role("tab", name="Aircraft (ADS-B)").first.click()
        panel = page.locator("[aria-label=Aircraft]")
        panel.get_by_label("Aircraft range").select_option("200")
        buttons = panel.locator("tbody button:not([disabled])", has_text="Track")
        buttons.first.wait_for(timeout=15000)
        for i in range(min(8, buttons.count())):  # some pass too near the Sun for the real clock
            buttons.nth(i).click()
            page.wait_for_timeout(1500)
            if "active" in panel.locator("tbody").text_content():
                break
        else:
            pytest.skip("every simulated aircraft passes too near the Sun right now")
        page.goto(gui_url)
        ground.get_by_text("tracked aircraft: trail").wait_for(timeout=10000)
        assert "km" in ground.locator(".head").text_content()
        page.wait_for_timeout(2500)
        page.screenshot(path=os.environ.get("MAXMOUNT_SHOT", str(tmp_path / "track-aircraft.png")))
        browser.close()
    assert not errors, errors


def test_sky_chart(gui_url, tmp_path):
    """Sky chart: the catalogue and the gateway's sky requests load, search selects an object
    and shows its details, a click on the chart selects, Go to & track sends a star to mount-svc,
    and both orientations and both themes draw without errors."""
    shots = os.environ.get("MAXMOUNT_SHOT_DIR", str(tmp_path))
    errors = []
    with playwright.sync_playwright() as pw:
        try:
            browser = pw.chromium.launch()
        except Exception as e:  # noqa: BLE001
            pytest.skip(f"no Chromium for Playwright: {e}")
        page = browser.new_page(viewport={"width": 1600, "height": 1000})
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
        page.goto(gui_url + "#sky")
        chart = page.locator("[aria-label='Sky chart'] canvas")
        assert chart.is_visible()
        tonight = page.locator("[aria-label=Tonight]")
        tonight.get_by_text("objects above").wait_for(timeout=20000)
        page.wait_for_timeout(1500)  # catalogue loaded, first frame drawn
        page.screenshot(path=f"{shots}/sky-horizon-dark.png")

        find = page.get_by_label("Find an object")
        results = page.get_by_role("listbox", name="Search results").get_by_role("option")
        find.fill("M 31")
        results.first.wait_for(timeout=5000)
        results.first.click()
        sel = page.locator("[aria-label='Selected object']")
        sel.get_by_text("Andromeda Galaxy").wait_for(timeout=5000)
        sel.get_by_text("Highest").wait_for(timeout=10000)
        assert "galaxy in Andromeda" in sel.text_content()

        # Equatorial, centred on M 31: a click in the middle of the chart selects it again.
        page.get_by_role("button", name="Equatorial").click()
        sel.get_by_role("button", name="Centre").click()
        page.wait_for_timeout(1500)
        sel.get_by_role("button", name="clear").click()
        sel.get_by_text("Click an object").wait_for(timeout=5000)
        box = chart.bounding_box()
        chart.click(position={"x": box["width"] / 2, "y": box["height"] / 2})
        sel.get_by_text("Andromeda Galaxy").wait_for(timeout=5000)
        for _ in range(4):
            chart.hover(position={"x": box["width"] / 2, "y": box["height"] / 2})
            page.mouse.wheel(0, -400)
            page.wait_for_timeout(100)
        page.wait_for_timeout(1200)
        page.screenshot(path=f"{shots}/sky-m31-equatorial.png")

        # Polaris is circumpolar at the simulated site and far from the Sun at any hour.
        find.fill("Polaris")
        results.first.click()
        sel.get_by_text("circumpolar").wait_for(timeout=10000)
        sel.get_by_role("button", name="Go to & track").click()
        sel.get_by_role("status").get_by_text("plan for Polaris").wait_for(timeout=30000)

        # The Moon (drawn with its phase), wherever it is.
        find.fill("moon")
        results.first.click()
        sel.get_by_text("% lit").wait_for(timeout=5000)
        sel.get_by_role("button", name="Centre").click()
        assert "Size" in sel.text_content() and "—" not in sel.locator(".kv").text_content().split("Size")[1][:3]
        page.get_by_role("checkbox", name="Ground").uncheck()
        for _ in range(3):
            chart.hover(position={"x": box["width"] / 2, "y": box["height"] / 2})
            page.mouse.wheel(0, -500)
            page.wait_for_timeout(100)
        page.wait_for_timeout(1200)
        page.screenshot(path=f"{shots}/sky-moon.png")
        page.get_by_role("checkbox", name="Ground").check()

        page.get_by_role("button", name="Horizon").click()
        page.get_by_role("button", name="Red").click()
        page.wait_for_timeout(1500)
        page.screenshot(path=f"{shots}/sky-horizon-red.png")
        page.get_by_role("button", name="Dark").click()
        browser.close()


SHOTS = os.environ.get("MAXMOUNT_SHOTS")  # a directory for screenshots to look at (default: the test's tmp dir)


def test_widefield_solve_and_pointing_run(gui_url, served, tmp_path):  # noqa: F811
    """The simulated widefield camera: Solve on the Track screen shows the pointing error; a
    site-refit pointing run from the Pointing model screen fits, shows the errors before and
    after, and Apply makes it the active model (with history)."""
    from pathlib import Path

    from maxmount_svc.mount import MountClient
    from maxmount_svc.widefield import WidefieldService, WidefieldSimBackend

    _client, settings = served
    settings.pointing_run.settle_s = 0.3
    settings.widefield.exposure_ms = 200
    settings.widefield.data_dir = str(tmp_path / "data")
    shots = Path(SHOTS) if SHOTS else tmp_path
    errors = []
    with MountClient(settings.zenoh) as cam_client, playwright.sync_playwright() as p:
        backend = WidefieldSimBackend(settings.widefield, settings.site)
        wf = WidefieldService(cam_client, backend, settings)
        backend.pointing = wf.pointing
        wf.start()
        try:
            try:
                browser = p.chromium.launch()
            except Exception as e:  # noqa: BLE001
                pytest.skip(f"no Chromium for Playwright: {e}")
            page = browser.new_page(viewport={"width": 1600, "height": 1000})
            page.on("pageerror", lambda e: errors.append(str(e)))
            page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
            page.goto(gui_url)
            panel = page.locator("[aria-label='Widefield camera']")
            panel.get_by_text("simulated").wait_for(timeout=20000)
            panel.get_by_role("button", name="Solve").click()
            sol = panel.locator("[aria-label='Plate solution']")
            sol.get_by_text("pointing error").wait_for(timeout=20000)
            assert "of 80 stars" in sol.text_content()
            panel.get_by_role("button", name="Live view").click()
            panel.locator(".frameimg").wait_for(timeout=15000)
            assert panel.locator("svg.star-overlay").count() == 0  # that solve's frame is not on screen
            # Solve the frame on screen: it stays on screen with the catalogue overlay.
            page.wait_for_timeout(1000)
            panel.get_by_role("button", name="Solve").click()
            panel.locator(".tag", has_text="SOLVED FRAME").wait_for(timeout=30000)
            panel.locator("svg.star-overlay circle").first.wait_for(timeout=10000)
            assert panel.locator("svg.star-overlay circle").count() >= 10
            panel.get_by_label("Star overlay").uncheck()
            assert panel.locator("svg.star-overlay").count() == 0
            panel.get_by_label("Star overlay").check()
            assert panel.locator("svg.star-overlay circle").count() >= 10
            panel.get_by_role("button", name="Back to live").click()
            panel.locator(".tag", has_text="LIVE").wait_for(timeout=5000)
            assert panel.locator("svg.star-overlay").count() == 0
            # Solve from a given az/el (here where the last solve found the centre, 3 deg off in az).
            import re as _re
            m = _re.search(r"az ([0-9.]+)° el ([0-9.-]+)°", sol.text_content())
            panel.get_by_label("Solve from az").fill(f"{float(m.group(1)) + 3:.1f}")
            panel.get_by_label("Solve from el").fill(m.group(2))
            panel.get_by_label("Solve search radius").fill("8")
            panel.get_by_role("button", name="Solve").click()
            sol.get_by_text("from the given az/el").wait_for(timeout=60000)
            panel.get_by_label("Solve from az").fill("")
            panel.get_by_label("Solve from el").fill("")
            panel.get_by_label("Solve search radius").fill("")
            page.wait_for_timeout(1500)
            page.screenshot(path=str(shots / "widefield-track-dark.png"))

            page.get_by_role("button", name="Pointing model").click()
            screen = page.locator(".pointing")
            screen.get_by_label("Number of points").fill("6")
            screen.get_by_role("button", name="Start run").click()
            page.wait_for_timeout(8000)
            page.screenshot(path=str(shots / "pointing-running-dark.png"))
            screen.get_by_role("button", name="Apply").wait_for(timeout=300000)
            assert "rms" in screen.locator("[aria-label='Pointing fit'] .head").text_content()
            page.wait_for_timeout(1200)
            page.screenshot(path=str(shots / "pointing-done-dark.png"), full_page=True)
            screen.get_by_role("button", name="After fit").click()
            page.wait_for_timeout(500)
            page.get_by_role("button", name="Red").click()
            page.wait_for_timeout(800)
            page.screenshot(path=str(shots / "pointing-after-red.png"), full_page=True)
            page.get_by_role("button", name="Dark").click()
            screen.get_by_role("button", name="Apply").click()
            screen.get_by_text("applied model").first.wait_for(timeout=10000)
            screen.locator("[aria-label='Model history'] tr.current").wait_for(timeout=5000)
            page.wait_for_timeout(1200)
            page.screenshot(path=str(shots / "pointing-applied-dark.png"), full_page=True)
            # Boresights: the aim switches; a measurement needs the C8 camera service (not running here).
            bp = screen.locator("[aria-label='Boresights']")
            assert "aim: Model" in bp.locator(".head").text_content()
            bp.get_by_role("button", name="Widefield").click()
            page.wait_for_function("() => document.querySelector(\"[aria-label='Boresights'] .head\").textContent.includes('aim: Widefield')", timeout=5000)
            assert bp.get_by_role("button", name="Widefield").get_attribute("aria-pressed") == "true"
            bp.get_by_role("button", name="Measure").click()
            # Refused (nothing tracked) or failed (no C8 camera service): either way it says so.
            bp.get_by_text(re.compile("track a star|camera service")).first.wait_for(timeout=30000)
            assert bp.locator("[aria-label='Boresight offsets'] tbody tr").count() == 3
            bp.get_by_role("button", name="Model").click()
            page.wait_for_function("() => document.querySelector(\"[aria-label='Boresights'] .head\").textContent.includes('aim: Model')", timeout=5000)
            browser.close()
        finally:
            wf.close()
            backend.close()
    assert not errors, errors


@pytest.mark.parametrize("engine", ["chromium"])
def test_neo_screen_and_alerts(gui_url, tmp_path, engine):
    """NEO alerts: the banner on every screen, Show opens the NEOs tab on the event, its
    ephemeris (Scout, canned) gives it from the site, Go to & track plans it; acknowledged
    alerts stay acknowledged after a reload."""
    errors = []
    with playwright.sync_playwright() as p:
        try:
            browser = getattr(p, engine).launch()
        except Exception as e:  # noqa: BLE001
            pytest.skip(f"no {engine} for Playwright: {e}")
        page = browser.new_page(viewport={"width": 1440, "height": 1000})
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
        page.goto(gui_url)
        banner = page.locator(".neo-alert")
        banner.wait_for(timeout=15000)
        assert "TST0001" in banner.text_content() and "CRITICAL" in banner.text_content()
        assert "(2)" in banner.text_content()
        banner.get_by_role("button", name="Show").click()
        assert page.locator("nav button.active").text_content() == "NEOs"
        detail = page.locator("[aria-label='NEO details']")
        assert detail.locator("h2").text_content() == "TST0001"
        page.wait_for_function("() => document.querySelector(\"[aria-label='NEO details']\").textContent.includes('against the stars')", timeout=20000)
        assert "33.3% of Scout's sampled orbits" in detail.text_content()
        table = page.locator("[aria-label='NEO events'] tbody tr")
        assert table.count() == 2 and "CRITICAL" in table.nth(0).text_content()  # medium and up: TST0001, 2099 ZZ
        # Each interval above the mask says how dark it is; hovering over the path gives its time.
        above = detail.locator("tr").filter(has_text="Above mask").text_content()
        assert any(w in above for w in ("dark", "twilight", "daylight")), above
        canvas = detail.locator("canvas.neo-sky")
        canvas.scroll_into_view_if_needed()  # the details panel can push it below the viewport
        box = canvas.bounding_box()
        tip = detail.get_by_role("tooltip")
        found = False
        for gy in range(4, 60, 2):
            for gx in range(4, 60, 2):
                page.mouse.move(box["x"] + box["width"] * gx / 64, box["y"] + box["height"] * gy / 64)
                if tip.count():
                    found = True
                    break
            if found:
                break
        assert found, "no path point found under the mouse"
        assert "UTC" in tip.text_content() and "Sun" in tip.text_content() and "range" in tip.text_content(), tip.text_content()
        assert "V ≈" in tip.text_content() and "from H" in tip.text_content(), tip.text_content()  # the brightness estimate
        page.screenshot(path=os.environ.get("MAXMOUNT_SHOT", str(tmp_path / "neo.png")))
        page.mouse.move(box["x"] - 50, box["y"] - 50)
        assert tip.count() == 0
        detail.get_by_role("button", name="Go to & track").click()
        page.wait_for_function("() => /plan for TST0001/.test(document.querySelector(\"[aria-label='NEO details']\").textContent)", timeout=30000)
        # Acknowledge: the next alert shows; acknowledge all: gone, also after a reload.
        banner.get_by_role("button", name="Acknowledge", exact=True).click()
        assert "2099 ZZ" in banner.text_content()
        banner.get_by_role("button", name="Acknowledge", exact=True).click()
        assert banner.count() == 0
        page.reload()
        page.locator("nav").wait_for()
        page.wait_for_timeout(1500)
        assert page.locator(".neo-alert").count() == 0
        page.get_by_role("button", name="Stop").first.click() if page.get_by_role("button", name="Stop").count() else None
        browser.close()
    assert not errors, errors


@pytest.mark.parametrize("engine", ["chromium"])
def test_neo_measure_and_report(gui_url, tmp_path, engine):
    """Measure & report in the simulator: a synthetic series of a close approacher, measured
    against (canned) Gaia, checked, and the ADES report shown."""
    errors = []
    with playwright.sync_playwright() as p:
        try:
            browser = getattr(p, engine).launch()
        except Exception as e:  # noqa: BLE001
            pytest.skip(f"no {engine} for Playwright: {e}")
        page = browser.new_page(viewport={"width": 1440, "height": 1300})
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
        page.goto(gui_url + "#neo")
        page.locator("[aria-label='NEO events'] tbody tr").filter(has_text="2099 ZZ").click()
        detail = page.locator("[aria-label='NEO details']")
        page.wait_for_function("() => document.querySelector(\"[aria-label='NEO details']\").textContent.includes('against the stars')", timeout=20000)
        detail.get_by_role("button", name="Synthesize a series").click()
        page.wait_for_function("() => /wrote 12 synthetic frames/.test(document.querySelector('.measure.report').textContent)", timeout=60000)
        page.wait_for_function("() => /12 frames from the zwo camera/.test(document.querySelector('.measure.report').textContent)", timeout=10000)
        detail.get_by_role("button", name="Measure").click()
        page.locator(".measure.report progress").wait_for(timeout=10000)  # a progress bar while it runs
        page.wait_for_function("() => document.querySelector('.measure.report .verdict')", timeout=120000)
        text = page.locator(".measure.report").text_content()
        assert "consistent" in page.locator(".measure.report .verdict").text_content(), text
        assert page.locator(".measure.report ul.checks li").count() == 8
        assert "Gaia3" in page.locator("textarea.ades").input_value() and "|2099 ZZ|" in page.locator("textarea.ades").input_value()
        assert page.locator(".measure.report tbody tr").count() >= 3
        page.screenshot(path=os.environ.get("MAXMOUNT_SHOT", str(tmp_path / "measure.png")), full_page=True)
        browser.close()
    assert not errors, errors


def test_neo_acquire(gui_url, served, tmp_path, monkeypatch):  # noqa: F811
    """Acquire in the simulator: plan, confirm, track, set up the simulated ZWO, record the
    series as SER, and measure (a synthetic series with the recording's times)."""
    from maxmount_svc import acquire, zwo
    from maxmount_svc.camera import CameraService
    from maxmount_svc.mount import MountClient

    _client, settings = served
    a = settings.acquire  # a short series for the test
    # zp 23: the synthetic frames' zero point (the default 21.3 is the real C8 + ASI533MM).
    for k, v in {"max_exp_s": 4.0, "max_frames": 12, "min_frames": 8, "settle_s": 1.0, "target_snr": 15.0, "zp_mag": 23.0}.items():
        monkeypatch.setattr(a, k, v)
    # V from H and the geometry depends on the time of day (the canned object's phase angle).
    monkeypatch.setattr(acquire, "vmag_hg", lambda *_a, **_k: 17.0)
    cam_client = MountClient(settings.zenoh)
    svc = CameraService(cam_client, zwo.ZwoSimBackend(), "zwo", tmp_path / "zwo-data", liveview_fps=5)
    svc.start()
    errors = []
    try:
        with playwright.sync_playwright() as p:
            try:
                browser = p.chromium.launch()
            except Exception as e:  # noqa: BLE001
                pytest.skip(f"no Chromium for Playwright: {e}")
            page = browser.new_page(viewport={"width": 1440, "height": 1300})
            page.on("pageerror", lambda e: errors.append(str(e)))
            page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
            page.on("dialog", lambda d: d.accept())
            page.goto(gui_url + "#neo")
            page.locator("[aria-label='NEO events'] tbody tr").filter(has_text="2099 ZZ").click()
            acq = page.locator(".measure.acquire")
            page.wait_for_function("() => /\\d+ × 4 s/.test(document.querySelector('.measure.acquire').textContent)", timeout=30000)
            assert "S/N" in acq.text_content() and "V " in acq.text_content()
            assert acq.get_by_role("button", name="Start acquisition").is_enabled(), acq.text_content()
            acq.get_by_role("button", name="Start acquisition").click()
            acq.locator("progress").wait_for(timeout=10000)
            page.wait_for_function("() => /recording: \\d+ of \\d+ frames/.test(document.querySelector('.measure.acquire').textContent)", timeout=90000)
            page.wait_for_function("() => /^(done|error|aborted):/.test(document.querySelector('.measure.acquire .mprogress span').textContent)", timeout=240000)
            text = acq.text_content()
            assert "done:" in text, text
            assert "Simulator: measured a synthetic series" in text and ".ser" in text
            assert acq.locator(".verdict").count() == 1 or "no moving object" in text or "found a candidate" in text, text
            page.screenshot(path=os.environ.get("MAXMOUNT_SHOT", str(tmp_path / "acquire.png")), full_page=True)
            browser.close()
    finally:
        svc.close()
        cam_client.close()
    assert not errors, errors


def test_focus_filters_and_spectrum(gui_url, served, tmp_path, monkeypatch):  # noqa: F811
    """Track screen with the simulated focuser, filter wheel and ASI533MM: the wheel's slots,
    focuser steps, a stars autofocus with its V-curve; the SA200 switches on spectrum mode,
    ROI tracking locks on the zero order and the spectrum is drawn and saved."""
    from pathlib import Path

    from maxmount_svc import filterwheel, focuser, slitless, zwo
    from maxmount_svc.camera import CameraService
    from maxmount_svc.mount import MountClient

    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    _client, settings = served
    o = settings.optics
    o.focuser.af_settle_s, o.focuser.sim_speed, o.filter_wheel.sim_s_per_slot = 0.05, 20000.0, 0.05
    shots = Path(SHOTS) if SHOTS else tmp_path
    cl = [MountClient(settings.zenoh) for _ in range(2)]
    wheel = filterwheel.FilterWheelService(cl[0], filterwheel.SimBackend(len(o.filter_wheel.slots), 0.05), o.filter_wheel, o.id)
    fb = focuser.SimBackend(o.focuser)
    foc = focuser.FocuserService(cl[0], fb, settings)
    cam_b = zwo.ZwoSimBackend(model="ASI533MM")
    sim_optics = focuser.SimOptics(settings, cl[1])
    cam_b.optics = sim_optics.state
    h = slitless.Grating(200, 40, 0.0, 3.76).home()
    cam_b.sky, cam_b.sky_kind = (lambda: (h[0], h[1], h[0], h[1])), (lambda: "radec")
    cam = CameraService(cl[1], cam_b, "zwo", tmp_path, liveview_fps=4, wheel_id=o.id)
    for s in (wheel, foc, cam):
        s.start()
    errors = []
    try:
        with playwright.sync_playwright() as pw:
            try:
                browser = pw.chromium.launch()
            except Exception as e:  # noqa: BLE001
                pytest.skip(f"no Chromium for Playwright: {e}")
            page = browser.new_page(viewport={"width": 1600, "height": 1100})
            page.on("pageerror", lambda e: errors.append(str(e)))
            page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
            page.goto(gui_url)
            panel = page.locator("[aria-label='Focus and filters']")
            wheel_seg = panel.locator("[aria-label='Filter wheel']")
            wheel_seg.get_by_role("button", name="SA200").wait_for(timeout=20000)
            page.wait_for_function("() => !document.querySelector(\"[aria-label='Filter wheel'] button\").disabled", timeout=20000)
            assert wheel_seg.get_by_role("button", name="L", exact=True).get_attribute("aria-pressed") == "true"
            # Focus near the stars' best, then autofocus (ROI and 16-bit frames for speed and depth).
            c8 = page.locator("[aria-label='C8 camera']")
            for label, value in (("ROI", "1024x768"), ("Format", "RAW16")):
                c8.get_by_label(label).select_option(value)
                page.wait_for_timeout(300)
            best = int(sim_optics.true_best(fb.temperature(), 0))
            foc.move(best - 250)
            panel.get_by_role("button", name="Autofocus").click()
            panel.locator("canvas.vcurve").wait_for(timeout=120000)
            page.wait_for_function("() => document.querySelector(\"[aria-label='Focus and filters']\").textContent.includes('last run')", timeout=120000)
            assert "best" in panel.text_content()
            page.wait_for_timeout(800)
            panel.screenshot(path=str(shots / "focus-vcurve.png"))
            # The SA200: spectrum mode; video and ROI tracking on the zero order.
            c8.get_by_label("ROI").select_option("3008x512")
            page.wait_for_timeout(300)
            wheel_seg.get_by_role("button", name="SA200").click()
            spec = page.locator("[aria-label='Spectrum']")
            spec.wait_for(timeout=20000)
            assert "Autofocus on spectrum" in panel.text_content()
            c8.get_by_role("button", name="Track ROI").click()
            spec.locator("canvas").wait_for(timeout=40000)
            page.wait_for_function("() => /S\\/N \\d+/.test(document.querySelector(\"[aria-label='Spectrum'] .head\").textContent)", timeout=40000)
            page.wait_for_timeout(2500)
            spec.screenshot(path=str(shots / "spectrum-sa200.png"))
            page.screenshot(path=str(shots / "track-optics.png"), full_page=True)
            spec.get_by_role("button", name="Save 10 s").click()
            page.wait_for_function("() => document.querySelector(\"[aria-label='Spectrum']\").textContent.includes('saved')", timeout=30000)
            assert ".csv" in spec.text_content()
            browser.close()
    finally:
        for s in (cam, foc, wheel):
            s.close()
        cam_b.close()
        sim_optics.close()
        for c in cl:
            c.close()
    assert not errors, errors


def test_spectra_calibration_and_reduction(gui_url, served, tmp_path, monkeypatch):  # noqa: F811
    """Spectra & calibration: Darks (wheel to the opaque slot and back), a standard and an
    object integrated from the Spectrum panel, Suggest standard, and Reduce with the standard:
    the reduced spectrum is drawn and the ARAS FITS written."""
    from pathlib import Path

    from maxmount_svc import filterwheel, focuser, slitless, zwo
    from maxmount_svc.camera import CameraService
    from maxmount_svc.mount import MountClient
    from maxmount_svc.proto import mpb

    _client, settings = served
    settings.zwo.data_dir = str(tmp_path)  # the gateway finds the sessions where the camera writes them
    settings.spectra.observer = "Test Observer"
    settings.spectra.vsx_lookup = False  # no internet in tests
    o = settings.optics
    o.filter_wheel.sim_s_per_slot = 0.05
    shots = Path(SHOTS) if SHOTS else tmp_path
    cl = [MountClient(settings.zenoh) for _ in range(2)]
    wheel = filterwheel.FilterWheelService(cl[0], filterwheel.SimBackend(len(o.filter_wheel.slots), 0.05), o.filter_wheel, o.id)
    cam_b = zwo.ZwoSimBackend(model="ASI533MM")
    h = slitless.Grating(200, 40, 0.0, 3.76).home()
    cam_b.sky, cam_b.sky_kind = (lambda: (h[0], h[1], h[0], h[1])), (lambda: "radec")
    cam_b.optics = lambda: {"defocus_um": 340.0, "shift_px": (0.0, 0.0)}
    cam = CameraService(cl[1], cam_b, "zwo", tmp_path, liveview_fps=4, wheel_id=o.id)
    for s in (wheel, cam):
        s.start()
    errors = []
    try:
        with playwright.sync_playwright() as pw:
            try:
                browser = pw.chromium.launch()
            except Exception as e:  # noqa: BLE001
                pytest.skip(f"no Chromium for Playwright: {e}")
            page = browser.new_page(viewport={"width": 1600, "height": 1200})
            page.on("pageerror", lambda e: errors.append(str(e)))
            page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
            page.goto(gui_url)
            c8 = page.locator("[aria-label='C8 camera']")
            c8.get_by_role("button", name="Video").wait_for(timeout=15000)
            page.wait_for_function("() => !document.querySelector(\"[aria-label='C8 camera'] button\").disabled", timeout=15000)
            for label, value in (("ROI", "3008x512"), ("Format", "RAW16")):
                c8.get_by_label(label).select_option(value)
                page.wait_for_timeout(300)
            for name, value in (("exposure_ms", "40"), ("gain", "100")):  # enough light for the lines in 3 s
                assert cam.handle(mpb.CameraCommand(set=mpb.SetCameraSetting(name=name, value=value)))[0]
            panel = page.locator("[aria-label='Spectra and calibration']")
            panel.wait_for(timeout=20000)
            # Darks: the wheel goes to the opaque slot and back.
            panel.get_by_label("Dark frames").fill("6")
            panel.get_by_role("button", name="Darks").click()
            panel.locator("[aria-label='Spectrum sessions'] td", has_text="dark").first.wait_for(timeout=60000)
            # Done (the row no longer ends in "…") and the wheel back on L.
            page.wait_for_function("""() => [...document.querySelectorAll("[aria-label='Spectrum sessions'] td")]
                .some((td) => td.textContent === 'dark')""", timeout=60000)
            page.wait_for_function("""() => document.querySelector("[aria-label='Filter wheel'] button[aria-pressed='true']")?.textContent === 'L'
                && !document.querySelector("[aria-label='Filter wheel'] button").disabled""", timeout=30000)
            # The SA200, ROI tracking, then a standard and an object, 3 s each.
            page.locator("[aria-label='Filter wheel']").get_by_role("button", name="SA200").click()
            spec = page.locator("[aria-label='Spectrum']")
            spec.wait_for(timeout=20000)
            page.wait_for_function("() => !document.querySelector(\"[aria-label='Filter wheel'] button\").disabled", timeout=20000)
            c8.get_by_role("button", name="Track ROI").click()
            page.wait_for_function("() => /S\\/N \\d+/.test(document.querySelector(\"[aria-label='Spectrum'] .head\")?.textContent)", timeout=40000)
            for kind in ("standard", "object"):
                name = "Vega" if kind == "standard" else "Test star"
                cam.handle(mpb.CameraCommand(spec_integrate=mpb.SpecIntegrate(on=True, kind=kind, max_s=3, name=name)))
                page.wait_for_function("() => /integrating \\d+ frames/.test(document.querySelector(\"[aria-label='Spectrum'] .head\").textContent)", timeout=20000)
                page.wait_for_function("() => !/integrating/.test(document.querySelector(\"[aria-label='Spectrum'] .head\").textContent)", timeout=30000)
            panel.get_by_role("button", name="Refresh").click()
            panel.locator("[aria-label='Spectrum sessions'] td", has_text="Test star").wait_for(timeout=20000)
            panel.get_by_label("Standard session").select_option(index=1)
            row = panel.locator("[aria-label='Spectrum sessions'] tr", has_text="Test star")
            row.get_by_role("button", name="Reduce").click()
            panel.locator("canvas[aria-label='Reduced spectrum']").wait_for(timeout=60000)
            text = panel.text_content()
            assert "_teststar_" in text and ".fit" in text and "H-alpha" in text and "response: Vega" in text, text
            page.wait_for_function("""() => [...document.querySelectorAll("[aria-label='Spectrum sessions'] tr")]
                .some((tr) => tr.textContent.includes('Test star') && tr.textContent.includes('1 file'))""", timeout=20000)
            panel.get_by_role("button", name="Suggest standard").click()
            panel.locator("[aria-label='Standard stars'] tbody tr").first.wait_for(timeout=20000)
            page.wait_for_timeout(800)
            panel.screenshot(path=str(shots / "spectra-reduced.png"))
            browser.close()
    finally:
        for s in (cam, wheel):
            s.close()
        cam_b.close()
        for c in cl:
            c.close()
    assert not errors, errors

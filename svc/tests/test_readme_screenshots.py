# SPDX-License-Identifier: GPL-3.0-or-later
"""Screenshots for the project README, from the full simulated stack (as the GUI smoke tests
run it: mount-rt --serve with sim-altaz, mount-svc, the gateway, simulated cameras, canned
satellite and NEO data). Skipped unless MAXMOUNT_README_SHOTS names an output directory:

    MAXMOUNT_README_SHOTS=docs/images TMPDIR=/tmp/maxmount-shots \
        svc/.venv/bin/python -m pytest svc/tests/test_readme_screenshots.py --basetemp=/tmp/maxmount-shots/pt

(A neutral temporary directory keeps local paths, such as a home or user name, out of the
published images.)
"""
import math
import os
from pathlib import Path

import pytest

from maxmount_svc.gateway import Gateway

from .test_e2e_mount_rt import served  # noqa: F401 - fixture
from .test_gui_smoke import adsb_file, gui_url  # noqa: F401 - fixtures

OUT = os.environ.get("MAXMOUNT_README_SHOTS")
pytestmark = pytest.mark.skipif(not OUT, reason="set MAXMOUNT_README_SHOTS to an output directory")
playwright = pytest.importorskip("playwright.sync_api")
VIEW = {"width": 1440, "height": 900}


def _out(name: str) -> str:
    d = Path(OUT)
    if not d.is_absolute():
        d = Path(__file__).resolve().parents[2] / d
    d.mkdir(parents=True, exist_ok=True)
    return str(d / name)


def _shrink(path: str) -> None:
    """Optimised PNG, at most 1440 px wide."""
    from PIL import Image

    im = Image.open(path)
    if im.width > 1440:
        im = im.resize((1440, round(im.height * 1440 / im.width)), Image.LANCZOS)
    im.save(path, optimize=True)


def _browser(p):
    try:
        return p.chromium.launch()
    except Exception as e:  # noqa: BLE001
        pytest.skip(f"no Chromium for Playwright: {e}")


def _prep(page) -> None:
    """Images for the README: no canned NEO alert banner (except on the NEOs screen), and a
    header that scrolls with the page, so tall element shots are not overlaid by it."""
    page.add_style_tag(content="header { position: static !important; }")
    btn = page.locator(".neo-alert").get_by_role("button", name="Acknowledge all")
    try:
        btn.wait_for(timeout=5000)
        btn.click()
    except Exception:  # noqa: BLE001 - no banner
        pass


def _shot(target, name: str, top: bool = False, **kw) -> None:
    if top:
        target.evaluate("() => window.scrollTo(0, 0)")
        target.wait_for_timeout(300)
    path = _out(name)
    target.screenshot(path=path, **kw)
    _shrink(path)


def test_track_screen(adsb_file, gui_url, served, tmp_path):  # noqa: F811
    """Track: a fixed az/el target, the simulated ZWO (target off the boresight by the simulated
    pointing error) with ROI tracking and the camera loop closed, the widefield camera."""
    from maxmount_svc import zwo
    from maxmount_svc.camera import CameraService
    from maxmount_svc.mount import MountClient
    from maxmount_svc.proto import mpb
    from maxmount_svc.simsky import SimSky
    from maxmount_svc.widefield import WidefieldService, WidefieldSimBackend

    from .test_camera import cmd
    from .test_service_e2e import StatusWatch

    client, settings = served
    settings.widefield.exposure_ms = 200
    settings.widefield.data_dir = str(tmp_path / "wf")
    with MountClient(settings.zenoh) as cam_client, playwright.sync_playwright() as p:
        backend = zwo.ZwoSimBackend()
        settings.zwo.sim_model = None  # the raw encoder direction plus sim_az/el_error (no pointing model here)
        sky = SimSky(settings, cam_client)
        backend.sky = sky.offset_px
        cam = CameraService(cam_client, backend, "zwo", tmp_path, liveview_fps=5)
        cam.start()
        wb = WidefieldSimBackend(settings.widefield, settings.site)
        wf = WidefieldService(cam_client, wb, settings)
        wb.pointing = wf.pointing
        wf.start()
        try:
            page = _browser(p).new_page(viewport=VIEW)
            page.goto(gui_url)
            _prep(page)
            page.get_by_role("button", name="Choose target…").click()
            page.get_by_role("tab", name="Az / El").click()
            az0 = math.degrees(client.axis("az").cmd_position_rad) % 360
            page.get_by_label("Azimuth (deg, north = 0, east = 90)").fill(f"{az0 + 20:.2f}")
            page.get_by_label("Elevation (deg)").fill("50")
            page.get_by_role("button", name="Go").click()
            watch = StatusWatch(cam_client)
            try:
                watch.wait(lambda s: s.state == mpb.SERVICE_STATE_TRACKING, timeout=60)
            finally:
                watch.sub.undeclare()
            page.wait_for_timeout(3000)
            with MountClient(settings.zenoh) as ctl:
                assert cmd(ctl, "zwo", set=mpb.SetCameraSetting(name="roi", value="640x480")).ok
                assert cmd(ctl, "zwo", roi_track=mpb.RoiTrack(on=True)).ok
            page.wait_for_function("() => document.querySelector('[aria-label=\"Centroid now\"]').textContent.includes('x-el')", timeout=20000)
            page.get_by_role("button", name="Close loop").click()
            page.wait_for_function("() => document.querySelector('[aria-label=\"Loop state\"]').textContent === 'CLOSED'", timeout=20000)
            wfp = page.locator("[aria-label='Widefield camera']")
            wfp.get_by_text("simulated").wait_for(timeout=20000)
            wfp.get_by_role("button", name="Live view").click()
            wfp.locator("img").wait_for(timeout=15000)
            page.wait_for_timeout(8000)  # strip charts fill, the loop settles
            _shot(page, "track.png", top=True, full_page=True)
        finally:
            wf.close()
            wb.close()
            cam.close()
            backend.close()
            sky.close()


def test_sky_chart(gui_url):  # noqa: F811
    with playwright.sync_playwright() as p:
        page = _browser(p).new_page(viewport=VIEW)
        page.goto(gui_url + "#sky")
        _prep(page)
        tonight = page.locator("[aria-label=Tonight]")
        tonight.get_by_text("objects above").wait_for(timeout=20000)
        find = page.get_by_label("Find an object")
        find.fill("Polaris")  # circumpolar at the simulated site: up at any hour
        page.get_by_role("listbox", name="Search results").get_by_role("option").first.click()
        sel = page.locator("[aria-label='Selected object']")
        sel.get_by_text("circumpolar").wait_for(timeout=10000)
        sel.get_by_role("button", name="Centre").click()
        page.wait_for_timeout(2000)
        _shot(page, "skychart.png", top=True)


def test_passes(gui_url, monkeypatch):  # noqa: F811
    """Passes, with the 2008 test TLE searched from its epoch (no network)."""
    import maxmount_svc.gateway as gateway_mod
    from maxmount_svc.proto import mpb
    from maxmount_svc.targets import SatelliteTarget

    from .conftest import ISS

    def passes(self, args):
        epoch = SatelliteTarget(self.settings.site, *ISS).epoch_ns
        req = mpb.PassesRequest(tle=mpb.Tle(name="ISS", line1=ISS[0], line2=ISS[1]), hours=24, start_ns=epoch)
        rep = mpb.PassesReply()
        rep.ParseFromString(self.client.query("svc/passes", req.SerializeToString(), timeout=60))
        rows = []
        for i, ps in enumerate(rep.passes):
            d = gateway_mod._msg_to_dict(ps)
            d.update(name="ISS", pass_index=i, line1=ISS[0], line2=ISS[1], planned=True)
            self._add_lighting(d)
            rows.append(d)
        return True, f"{len(rows)} passes", {"passes": rows, "names": ["ISS"]}

    monkeypatch.setattr(Gateway, "_passes", passes)
    with playwright.sync_playwright() as p:
        page = _browser(p).new_page(viewport=VIEW)
        page.goto(gui_url + "#passes")
        _prep(page)
        rows = page.locator("[aria-label=Passes] tbody tr")
        rows.first.wait_for(timeout=60000)
        rows.first.click()
        page.wait_for_selector("[aria-label='Pass details'] table.kv", timeout=15000)
        page.get_by_text("AOS to LOS").wait_for(timeout=5000)
        page.wait_for_timeout(2000)
        _shot(page, "passes.png", top=True, full_page=True)


def test_neos(gui_url):  # noqa: F811
    """NEOs with the canned feeds: the alert banner, the list and an event's sky path, then a
    synthetic series of 2099 ZZ measured and checked (Measure & report)."""
    with playwright.sync_playwright() as p:
        page = _browser(p).new_page(viewport={"width": 1440, "height": 1000})
        page.goto(gui_url)
        page.add_style_tag(content="header { position: static !important; }")
        page.locator(".neo-alert").wait_for(timeout=15000)
        page.locator(".neo-alert").get_by_role("button", name="Show").click()
        page.wait_for_function("() => document.querySelector(\"[aria-label='NEO details']\").textContent.includes('against the stars')", timeout=20000)
        page.wait_for_timeout(1500)
        _shot(page, "neos.png", top=True)
        page.locator("[aria-label='NEO events'] tbody tr").filter(has_text="2099 ZZ").click()
        detail = page.locator("[aria-label='NEO details']")
        page.wait_for_function("() => document.querySelector(\"[aria-label='NEO details']\").textContent.includes('against the stars')", timeout=20000)
        detail.get_by_role("button", name="Synthesize a series").click()
        page.wait_for_function("() => /wrote \\d+ synthetic frames/.test(document.querySelector('.measure.report').textContent)", timeout=90000)
        detail.get_by_role("button", name="Measure").click()
        page.wait_for_function("() => document.querySelector('.measure.report .verdict')", timeout=180000)
        page.wait_for_timeout(1000)
        _shot(page.locator(".measure.report"), "neo-measure.png")


def test_pointing_model(gui_url, served, tmp_path):  # noqa: F811
    """A pointing run with the simulated widefield camera, fitted."""
    from maxmount_svc.mount import MountClient
    from maxmount_svc.widefield import WidefieldService, WidefieldSimBackend

    _client, settings = served
    settings.pointing_run.settle_s = 0.3
    settings.widefield.exposure_ms = 200
    settings.widefield.data_dir = str(tmp_path / "data")
    with MountClient(settings.zenoh) as cam_client, playwright.sync_playwright() as p:
        backend = WidefieldSimBackend(settings.widefield, settings.site)
        wf = WidefieldService(cam_client, backend, settings)
        backend.pointing = wf.pointing
        wf.start()
        try:
            page = _browser(p).new_page(viewport=VIEW)
            page.goto(gui_url + "#pointing")
            _prep(page)
            screen = page.locator(".pointing")
            screen.get_by_label("Number of points").fill("12")
            screen.get_by_role("button", name="Start run").click()
            screen.get_by_role("button", name="Apply").wait_for(timeout=600000)
            page.wait_for_timeout(1500)
            _shot(page, "pointing.png", top=True, full_page=True)
        finally:
            wf.close()
            backend.close()


def test_drives_identification_and_design(gui_url):  # noqa: F811
    """Drives: az enabled by a jog, a frequency response measured on the simulated plant,
    and a controller designed from it and tried in the simulated drive."""
    with playwright.sync_playwright() as p:
        page = _browser(p).new_page(viewport={"width": 1440, "height": 1000})
        page.on("dialog", lambda d: d.accept())
        page.goto(gui_url + "#drives")
        _prep(page)
        az = page.locator("[aria-label='Axis az']")
        page.wait_for_function("() => document.querySelector(\"[aria-label='Axis az'] .badge\")?.textContent !== 'no data'", timeout=15000)
        az.get_by_role("button", name="Jog az plus 1 degrees").click()
        page.wait_for_function("() => document.querySelector('.statusline').textContent.includes('jog done')", timeout=30000)
        page.wait_for_timeout(1500)
        _shot(page, "drives.png", top=True)
        fr = page.locator("[aria-label='Frequency response']")
        fr.get_by_label("Amplitude ″").fill("20")
        fr.get_by_label("Amplitude ″").dispatch_event("change")
        fr.get_by_role("button", name="Measure").click()
        page.wait_for_function("() => document.querySelector(\"[aria-label='Frequency response'] .identresult\")", timeout=90000)
        page.wait_for_timeout(1000)
        _shot(fr.locator(".identresult"), "frequency-response.png")
        des = fr.locator("[aria-label='Controller design']")
        des.get_by_role("button", name="Design").click()
        page.wait_for_function("() => document.querySelector(\"[aria-label='Controller design'] table.margins\")", timeout=60000)
        page.wait_for_timeout(1000)
        _shot(des, "controller-design.png")

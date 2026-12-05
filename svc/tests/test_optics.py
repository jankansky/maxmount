# SPDX-License-Identifier: GPL-3.0-or-later
"""The focuser, the filter wheel and slitless spectroscopy.

Unit: the grating geometry, the V-curve fit, the half-flux radius, the dispersion direction,
the simulated focuser's backlash. End to end over Zenoh with the simulators: `mount-svc
optics` (focuser with mirror backlash, cooling tube; 8-slot wheel with an SA200) and the
simulated ASI533MM blurred by the simulated defocus. Autofocus on stars must land on the
simulator's true focus whatever the backlash; with the SA200 in the beam the camera tracks
the zero order, reads out spectra with the Balmer lines where they belong, and autofocus on
the spectrum lands where 650 nm is in focus (about 340 um, 680 steps, behind the zero
order's focus)."""
import math
import time

import numpy as np
import pytest

from maxmount_svc import filterwheel, focuser, focusmetric, slitless, zwo
from maxmount_svc.camera import CameraService
from maxmount_svc.config import FocuserSettings
from maxmount_svc.mount import MountClient
from maxmount_svc.proto import mpb

from .test_camera import Watch, cmd
from .test_e2e_mount_rt import served  # noqa: F401 - fixture


# -- unit ----------------------------------------------------------------------------------------
def test_grating_geometry():
    g = slitless.Grating(200, 40, 0.0, 3.76)
    wl = np.array([400.0, 656.28, 900.0])
    assert g.wl_of(g.s_of(wl)) == pytest.approx(wl, abs=1e-6)
    # 650 nm: sin theta = 0.13, 7.47 deg; 40 mm x tan = 5.25 mm = 1395 px; focus 339 um in front.
    assert float(g.s_of(650)) == pytest.approx(40e3 * math.tan(math.asin(0.13)) / 3.76, rel=1e-9)
    assert float(g.focus_shift_um(650)) == pytest.approx(339.4, abs=0.5)
    assert g.nm_per_px(650) == pytest.approx(0.465, abs=0.01)
    # Default home: the zero order and the spectrum's red end equally far from the centre.
    hx, hy = g.home()
    assert hy == 0 and hx == pytest.approx(-float(g.s_of(950)) / 2)


def test_vcurve_fit_and_hfr():
    x = np.arange(9) * 100 + 29600.0
    m = np.sqrt(2.0 ** 2 + (0.012 * (x - 29975)) ** 2) * (1 + np.random.default_rng(1).normal(0, 0.02, 9))
    f = focusmetric.fit_vcurve(x, m)
    assert f["ok"] and f["inside"] and f["best"] == pytest.approx(29975, abs=25) and f["metric"] == pytest.approx(2.0, abs=0.2)
    mono = focusmetric.fit_vcurve(x, np.linspace(5, 1, 9) ** 0.5)  # still falling: no minimum inside
    assert not (mono["ok"] and mono["inside"])
    # A Gaussian star: HFR = sigma sqrt(pi/2) = 1.2533 sigma.
    yy, xx = np.mgrid[0:200, 0:200]
    img = 100 + 2000 * np.exp(-((xx - 100.3) ** 2 + (yy - 90.7) ** 2) / (2 * 2.5 ** 2))
    img += np.random.default_rng(2).normal(0, 3, img.shape)
    r = focusmetric.star_hfr(img)
    assert r["ok"] and r["stars"] == 1 and r["hfr"] == pytest.approx(1.2533 * 2.5, rel=0.05)


def _donut_frame(R0, sign, rng, collim=(0.06, -0.03), coma=0.04, tilt=(0.15, -0.05), eps=0.37, see=1.6, W=1500):
    """Synthetic donuts: radius R0 (1 + sign tilt . field), the hole shifted by collim + coma field."""
    img = np.full((W, W), 200.0)
    yy, xx = np.mgrid[0:W, 0:W]
    for x, y in [(300, 300), (750, 750), (1200, 320), (320, 1180), (1180, 1190), (750, 300), (300, 760)]:
        u, v = (x - W / 2) / (W / 2), (y - W / 2) / (W / 2)
        R = R0 * (1 + sign * (tilt[0] * u + tilt[1] * v))
        hx, hy = (collim[0] + coma * u) * R, (collim[1] + coma * v) * R
        sl = slice(int(y - 2 * R), int(y + 2 * R)), slice(int(x - 2 * R), int(x + 2 * R))
        o = 1 / (1 + np.exp(-1.7 * (R - np.hypot(xx[sl] - x, yy[sl] - y)) / see))
        i = 1 / (1 + np.exp(-1.7 * (np.hypot(xx[sl] - x - hx, yy[sl] - y - hy) - eps * R) / see))
        img[sl] += 3e5 * o * i / (o * i).sum()
    return img + rng.normal(0, 10, img.shape)


def test_donuts_collimation_and_tilt():
    """The shadow's offset is found on both sides of focus with the field coma fitted out, and a
    tilt shows as best focus changing across the sensor (here at larger steps towards -x)."""
    rng = np.random.default_rng(3)
    below = focusmetric.donuts(_donut_frame(20, -1, rng), 20)
    above = focusmetric.donuts(_donut_frame(24, +1, rng), 20)
    assert len(below) == len(above) == 7
    d = next(q for q in above if abs(q["x"] - 750) < 2 and abs(q["y"] - 750) < 2)  # on axis: no field coma
    assert d["dx"] / d["radius"] == pytest.approx(0.06, abs=0.006) and d["dy"] / d["radius"] == pytest.approx(-0.03, abs=0.006)
    assert d["hole_radius"] / d["radius"] == pytest.approx(0.37, abs=0.03) and d["ellipticity"] < 0.02
    c = focusmetric.collimation({"below": (28000, below), "above": (32000, above)}, 1500, 1500, 6.3, 3.76)
    assert c["ok"] and c["n"] == 14
    for side in c["sides"].values():
        assert side["offset"] == pytest.approx((0.06, -0.03), abs=0.004)
    assert c["offset"] == pytest.approx(math.hypot(0.06, 0.03), abs=0.004)
    assert c["offset_angle_deg"] == pytest.approx(math.degrees(math.atan2(-0.03, 0.06)), abs=4)
    assert c["field_coma"] == pytest.approx(0.04, abs=0.004)
    # Radius per step 44 px / 4000 steps; best focus 29818 on axis; across the width the radius
    # changes by 30 %: 0.3 x 22 px / 0.011 = 600 steps, best focus larger towards (-0.15, 0.05).
    assert c["tilt_steps"] == pytest.approx(600, rel=0.1)
    assert c["tilt_angle_deg"] == pytest.approx(math.degrees(math.atan2(0.05, -0.15)), abs=5)
    assert c["um_per_step"] == pytest.approx(2 * 44 / 4000 * 3.76 * 6.3, rel=0.05)


def test_simulated_spectrum_angle_lines_and_focus():
    """A frame from the simulated ASI533MM with the grating configured at 30 deg (it really sits
    at 31): the direction is found, the lines are where they belong, and the width across
    the spectrum is smallest where 650 nm is in focus, not where the zero order is."""
    b = zwo.ZwoSimBackend(model="ASI533MM")
    g = slitless.Grating(200, 40, 30.0, 3.76)
    h = g.home()
    b.sky, b.sky_kind = (lambda: (h[0], h[1], h[0], h[1])), (lambda: "radec")
    b.set_spectro(g, "SA200")
    b.open()
    b.set("roi", "full")
    b.set("exposure_ms", "50")
    b.set("gain", "100")
    b.set("image_type", "RAW16")
    sig = {}
    for defocus in (0.0, 340.0, 600.0):
        b.optics = lambda d=defocus: {"defocus_um": d, "shift_px": (0, 0)}
        fr = np.mean([b._frame().astype(np.float32) for _ in range(6)], axis=0)
        from maxmount_svc.roitrack import measure
        d = measure(fr, block=4)
        assert d is not None and abs(d.x - (1503.5 + h[0])) < 3 and abs(d.y - (1503.5 + h[1])) < 3
        ang = slitless.find_angle(fr, d.x, d.y, g)
        assert ang == pytest.approx(31.0, abs=0.2)
        g2 = slitless.Grating(200, 40, ang, 3.76)
        sp = slitless.extract(fr, d.x, d.y, g2)
        if defocus == 340.0:
            wl, f = sp["wl_nm"], sp["flux"]
            for line in (656.28, 486.13):
                m = (wl > line - 8) & (wl < line + 8)
                assert wl[m][np.argmin(f[m])] == pytest.approx(line, abs=1.5)
            assert sp["valid"].mean() > 0.95
        sig[defocus] = slitless.cross_sigma(fr, d.x, d.y, g2, 650)[0]
    assert sig[340.0] < sig[0.0] and sig[340.0] < sig[600.0]


def test_sim_focuser_backlash():
    cfg = FocuserSettings(sim_backlash=100, sim_speed=1e6)
    b = focuser.SimBackend(cfg)
    b.move_to(30000)
    time.sleep(0.01)
    assert b.position() == 30000 and b.mirror() == 29950
    b.move_to(29960)  # reverse by less than the slack: the mirror stays
    time.sleep(0.01)
    assert b.mirror() == 29950
    b.move_to(29800)
    time.sleep(0.01)
    assert b.mirror() == 29850


def test_wheel_slots_from_config():
    s = load_system_slots()
    msgs = filterwheel.slot_messages(s, 8)
    sa = next(m for m in msgs if m.kind == "grating")
    assert sa.name == "SA200" and sa.grating.lines_per_mm == 200 and sa.focus_offset == 679
    g = slitless.Grating.from_slot(filterwheel.grating_dict(sa.grating), 3.76)
    assert g.distance_mm == 40 and g.home_px is None


def load_system_slots():
    from pathlib import Path

    import yaml

    doc = yaml.safe_load((Path(__file__).resolve().parents[2] / "config/systems/sim-altaz/system.yaml").read_text())
    return doc["optics"]["filter_wheel"]["slots"]


# -- end to end ---------------------------------------------------------------------------------
@pytest.fixture
def optics(served, tmp_path, monkeypatch):  # noqa: F811
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    _client, settings = served
    o = settings.optics
    assert o.filter_wheel.slots, "the sim system has a filter wheel"
    o.focuser.af_settle_s = 0.05
    o.focuser.sim_speed = 20000.0
    o.filter_wheel.sim_s_per_slot = 0.05
    o.focuser.sim_collim_x, o.focuser.sim_collim_y = 0.08, -0.04
    o.focuser.sim_tilt_x_um = 100.0
    clients = [MountClient(settings.zenoh) for _ in range(3)]
    wheel = filterwheel.FilterWheelService(clients[0], filterwheel.SimBackend(len(o.filter_wheel.slots), 0.05), o.filter_wheel, o.id)
    fb = focuser.SimBackend(o.focuser)
    foc = focuser.FocuserService(clients[0], fb, settings)
    cam_b = zwo.ZwoSimBackend(model="ASI533MM")
    sim_optics = focuser.SimOptics(settings, clients[1])
    cam_b.optics = sim_optics.state
    cam = CameraService(clients[1], cam_b, "zwo", tmp_path, liveview_fps=4, wheel_id=o.id)
    for s in (wheel, foc, cam):
        s.start()
    try:
        yield {"settings": settings, "wheel": wheel, "foc": foc, "fb": fb, "cam": cam, "cam_b": cam_b, "gui": clients[2],
               "optics": sim_optics, "tmp": tmp_path,
               "sim_collim": (o.focuser.sim_collim_x, o.focuser.sim_collim_y)}
    finally:
        for s in (cam, foc, wheel):
            s.close()
        cam_b.close()
        sim_optics.close()
        for c in clients:
            c.close()


def _foc(gui, **kw):
    out = gui.query("focuser/c8/cmd", mpb.FocuserCommand(**kw).SerializeToString(), timeout=10)
    r = mpb.FocuserReply()
    r.ParseFromString(out)
    return r


def _wheel(gui, **kw):
    out = gui.query("filterwheel/c8/cmd", mpb.FilterWheelCommand(**kw).SerializeToString(), timeout=10)
    r = mpb.FilterWheelReply()
    r.ParseFromString(out)
    return r


def _true_best(env, slot=None):
    return env["optics"].true_best(env["fb"].temperature(), slot)


def test_autofocus_on_stars_lands_on_the_true_focus(optics):
    env, gui = optics, optics["gui"]
    fst = Watch(gui, "focuser/c8/status", mpb.FocuserStatus)
    fst.wait(lambda s: s.connected and s.simulated, timeout=20)
    Watch(gui, "filterwheel/c8/status", mpb.FilterWheelStatus).wait(lambda s: s.connected and s.position == 0)
    for name, value in (("roi", "1024x768"), ("exposure_ms", "50"), ("gain", "100"), ("image_type", "RAW16")):
        assert cmd(gui, "zwo", set=mpb.SetCameraSetting(name=name, value=value)).ok
    # Start 350 steps inside focus, coming from above (the mirror lags on the reversal).
    best0 = _true_best(env, 0)
    assert _foc(gui, move_to=int(best0 + 1200)).ok
    fst.wait(lambda s: s.state == "idle" and not s.moving and abs(s.position - (best0 + 1200)) < 2, timeout=20)
    assert _foc(gui, move_to=int(best0 - 350)).ok
    fst.wait(lambda s: s.state == "idle" and not s.moving and abs(s.position - (best0 - 350)) < 2, timeout=20)
    # The final approach is outward: the mirror sits half the slack below the motor.
    assert env["fb"].mirror() == pytest.approx(env["fb"].position() - env["settings"].optics.focuser.sim_backlash / 2, abs=1)
    r = _foc(gui, autofocus=mpb.Autofocus())
    assert r.ok, r.message
    st = fst.wait(lambda s: s.state == "idle" and s.last.t_ns > 0 and len(s.last.positions) >= 9, timeout=180)
    assert st.last.ok, (st.last.message, list(st.last.positions), [round(m, 2) for m in st.last.metrics])
    assert st.last.mode == "stars" and st.last.best_metric < 3.0
    # Where the mirror really is versus where the simulator focuses (CFZ at f/6.3 ~ 220 steps).
    assert env["fb"].mirror() == pytest.approx(_true_best(env, 0), abs=50), (env["fb"].mirror(), _true_best(env, 0))
    assert (env["tmp"] / "state" / "maxmount" / f"{env['settings'].name}-focus.jsonl").exists()

    # The collimation check after the V-curve: donuts on both sides, the simulator's offset found.
    c = st.last.collimation
    assert c.ok, c.message
    assert c.below < st.last.best < c.above and len(c.stars) >= 4
    assert c.offset == pytest.approx(math.hypot(*env["sim_collim"]), abs=0.01), c.message
    assert c.offset_angle_deg == pytest.approx(math.degrees(math.atan2(env["sim_collim"][1], env["sim_collim"][0])), abs=6)
    # The field coma needs stars spread across the field: this ROI is the sensor's middle third,
    # so it is loosely determined here (NaN when the stars are too close to the middle).
    assert math.isnan(c.field_coma) or c.field_coma == pytest.approx(env["settings"].optics.focuser.sim_field_coma, abs=0.03)
    # The donuts' size against the steps: the simulator's 0.5 um per step.
    assert c.um_per_step == pytest.approx(env["settings"].optics.focuser.sim_um_per_step, rel=0.15)
    # The sensor tilt: 100 um behind focus at the right edge, 100 in front at the left; there
    # the stars focus with the mirror 200 steps further out, so towards -x (180 deg).
    assert c.tilt_um == pytest.approx(200, abs=40) and abs(abs(c.tilt_angle_deg) - 180) < 10, c.message

    # A filter change applies its offset (IR685: +40 steps), with no new run.
    p0 = env["fb"].position()
    assert _wheel(gui, slot_name="IR685").ok
    fst.wait(lambda s: s.filter == "IR685" and s.filter_offset == 40 and not s.moving and s.position == p0 + 40, timeout=20)


def test_sa200_spectrum_mode_tracks_the_zero_order_and_focuses_on_the_spectrum(optics):
    env, gui = optics, optics["gui"]
    cam_b = env["cam_b"]
    settings = env["settings"]
    fst = Watch(gui, "focuser/c8/status", mpb.FocuserStatus)
    cst = Watch(gui, "camera/zwo/status", mpb.CameraStatus)
    spec = Watch(gui, "camera/zwo/spectrum", mpb.CameraSpectrum)
    fst.wait(lambda s: s.connected, timeout=20)
    Watch(gui, "filterwheel/c8/status", mpb.FilterWheelStatus).wait(lambda s: s.connected and s.position == 0)
    # Start in focus for slot 0 (approach outward), then put the SA200 in.
    best0 = _true_best(env, 0)
    assert _foc(gui, move_to=int(best0 - 500)).ok
    fst.wait(lambda s: s.state == "idle" and not s.moving, timeout=20)
    assert _foc(gui, move_to=int(best0 + settings.optics.focuser.sim_backlash / 2)).ok
    fst.wait(lambda s: s.state == "idle" and not s.moving, timeout=20)
    # A star tracked by the mount, at the spectrum's home position.
    g = slitless.Grating(200, 40, 0.0, 3.76)
    h = g.home()
    cam_b.sky, cam_b.sky_kind = (lambda: (h[0], h[1], h[0], h[1])), (lambda: "radec")
    for name, value in (("roi", "3008x512"), ("exposure_ms", "40"), ("gain", "100"), ("image_type", "RAW16")):
        assert cmd(gui, "zwo", set=mpb.SetCameraSetting(name=name, value=value)).ok
    assert _wheel(gui, slot_name="SA200").ok
    st = cst.wait(lambda s: s.spectrum_mode and s.grating == "SA200" and s.filter == "SA200", timeout=20)
    assert st.spectrum_home_x == pytest.approx(h[0], abs=0.5)
    # The focuser applied the SA200's offset (where 650 nm focuses).
    fst.wait(lambda s: s.filter == "SA200" and s.filter_offset == 679 and not s.moving, timeout=20)
    assert cmd(gui, "zwo", roi_track=mpb.RoiTrack(on=True)).ok
    st = cst.wait(lambda s: s.track_state == "locked", timeout=20)
    # The zero order is tracked (at its home: centroid ~0) and spectra come in, the direction measured.
    sp = spec.wait(lambda s: s.frames > 0 and abs(s.angle_deg - 1.0) < 0.3 and s.snr > 3, timeout=60)
    # Where the zero order is: home, plus the image shift from moving the mirror for the
    # SA200's focus offset (the simulator tilts the mirror as it moves, like a real C8).
    shx, shy = env["optics"].state()["shift_px"]
    assert abs(sp.zero_x - (1503.5 + h[0] + shx)) < 4 and abs(sp.zero_y - (1503.5 + shy)) < 4
    wl, f = np.array(sp.wavelength_nm), np.nan_to_num(np.array(sp.flux))
    m = (wl > 648) & (wl < 664)
    assert wl[m][np.argmin(f[m])] == pytest.approx(656.3, abs=2.0), list(zip(np.round(wl[m], 1), np.round(f[m])))
    # Autofocus on the spectrum (the mode follows the grating), from 250 steps off.
    target = _true_best(env, 0) + 679
    assert _foc(gui, move_to=int(target - 250)).ok
    fst.wait(lambda s: s.state == "idle" and not s.moving, timeout=20)
    r = _foc(gui, autofocus=mpb.Autofocus())
    assert r.ok, r.message
    fst2 = fst.wait(lambda s: s.state == "idle" and s.last.mode == "spectrum" and len(s.last.positions) >= 9, timeout=240)
    assert fst2.last.ok, fst2.last.message
    assert fst2.last.wavelength_nm == 650
    # 650 nm focuses 339 um (679 steps) behind the zero order's focus.
    mirror_best = _true_best(env, 0) + float(slitless.Grating(200, 40).focus_shift_um(650)) / settings.optics.focuser.sim_um_per_step
    assert env["fb"].mirror() == pytest.approx(mirror_best, abs=80), (env["fb"].mirror(), mirror_best)
    # Save a stacked spectrum.
    r = cmd(gui, "zwo", save_spectrum=mpb.SaveSpectrum(seconds=1.5))
    assert r.ok, r.message
    saved = spec.wait(lambda s: s.saved != "", timeout=20)
    text = open(saved.saved).read()
    assert text.startswith("# maxmount slitless spectrum (SA200)") and "wavelength_nm,flux,sky" in text
    rows = [ln for ln in text.splitlines() if ln and not ln.startswith("#")]
    assert len(rows) > 1000
    # Out of the beam: back to normal mode.
    assert _wheel(gui, slot_name="L").ok
    cst.wait(lambda s: not s.spectrum_mode and s.filter == "L", timeout=20)

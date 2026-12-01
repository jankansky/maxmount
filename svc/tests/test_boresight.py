# SPDX-License-Identifier: GPL-3.0-or-later
"""Camera boresights (boresight.py).

Unit: the offset arithmetic and storage. End to end in simulation: mount-rt (sim), mount-svc,
the widefield simulator (its true pointing: cameras.widefield.sim_model) and the C8 simulator
(cameras.zwo.sim_model: the widefield's plus CA +100", IE -60"). The active pointing model is
the widefield's truth with CA and IE off by 30" and 40", so one measurement must find
model -> widefield = (+30", +40") and widefield -> C8 = (-100", +60"); once applied, targets
elsewhere in the sky land on the C8's centre."""
import math
import time

import numpy as np
import pytest
import yaml

from maxmount_svc import boresight, pointfit, zwo
from maxmount_svc.camera import CameraService
from maxmount_svc.mount import MountClient
from maxmount_svc.pointing import PointingModel
from maxmount_svc.proto import mpb
from maxmount_svc.service import MountService
from maxmount_svc.simsky import SimSky
from maxmount_svc.widefield import WidefieldService, WidefieldSimBackend

from .test_e2e_mount_rt import served  # noqa: F401 - fixture
from .test_pointing_run import _camera_ready, _solve

ARCSEC = math.pi / 180 / 3600


class _S:
    name = "unit"
    pointing_file = ""


def test_offsets_storage_and_aim(tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path))
    s = _S()
    b = boresight.Boresights.load(s)
    assert b.aim == "model" and b.offset("none") == (0.0, 0.0)
    b = boresight.Boresights("c8", (10.0, -5.0), "none", "d", (-100.0, 60.0), "d")
    b.save(s)
    b = boresight.Boresights.load(s)
    assert b.offset("none") == (-90.0, 55.0)
    assert b.offset("none", "widefield") == (10.0, -5.0)
    # A new pointing model makes model -> widefield stale; the C8's offset stays.
    assert b.offset("v2") == (-100.0, 60.0) and b.widefield_valid("v2") is None


def test_shifted_model_points_the_camera_centre_on_both_sides():
    """A camera offset by o: the shifted model moves the axes so that the camera's centre, not
    the model's direction, is on the target; past the zenith the sky signs reverse."""
    base = PointingModel({"IA": 100.0, "CA": 20.0})
    o = (30.0, -40.0)
    m = boresight.shifted(base, o)
    for e_deg, s in ((40.0, 1.0), (130.0, -1.0)):
        a, e = 1.0, math.radians(e_deg)
        da0, de0 = base.corrections(a, e)
        da1, de1 = m.corrections(a, e)
        # The extra correction is exactly the one whose absence shows as a pointing error of o
        # on the normal side (and -o, upside down, past the zenith).
        ex, ee = pointfit.sky_error(e, da1 - da0, de1 - de0)
        assert (ex, ee) == pytest.approx((s * o[0], s * o[1]), abs=1e-6)
    # widefield_offset undoes sky_error's sign on the flipped side.
    assert boresight.widefield_offset(30.0, -40.0, False, None) == (30.0, -40.0)
    assert boresight.widefield_offset(-30.0, 40.0, True, (1.0, 2.0)) == (31.0, -38.0)


def test_c8_offset_from_a_centroid():
    m = np.diag([0.5, -0.5]) * ARCSEC  # 0.5"/px, sensor y down = -elevation
    # Star 40 px right (+20" x-el) and 20 px down (-10" el) of the centre, no offsets, no aim:
    # the C8's centre points -20" x-el and +10" el from the model.
    assert boresight.c8_offset(m, (40.0, 20.0), 0.7, (0.0, 0.0), (0.0, 0.0)) == pytest.approx((-20.0, 10.0))
    # The same star with an az offset of +40" (mechanical) at E = 60 deg, aiming at (5, 5):
    o = boresight.c8_offset(m, (40.0, 20.0), math.radians(60), (40 * ARCSEC, 0.0), (5.0, 5.0))
    assert o == pytest.approx((5 - 20 - 20, 5 + 10))


# -- end to end ----------------------------------------------------------------------------------
def _centroid_arcsec(svc, since_ns, n=5, timeout=20):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        with svc._loop_lock:
            ms = [m for m in svc._recent if m.t_ns >= since_ns]
            geom = svc._geom
        if len(ms) >= n:
            p = np.mean([m.p for m in ms], axis=0)
            return geom.m @ p / ARCSEC
        time.sleep(0.2)
    raise AssertionError("no locked centroid")


def _relock(ctl):
    """ROI tracking off and on: it locks on the brightest object again (the tracker keeps
    whatever it held through a slew, a field star perhaps)."""
    from .test_camera import cmd
    assert cmd(ctl, "zwo", roi_track=mpb.RoiTrack(on=False)).ok
    assert cmd(ctl, "zwo", roi_track=mpb.RoiTrack(on=True)).ok
    time.sleep(1.0)


def _wait_tracking(svc, timeout=90):
    end = time.monotonic() + timeout
    while svc.status().state != mpb.SERVICE_STATE_TRACKING and time.monotonic() < end:
        time.sleep(0.2)
    assert svc.status().state == mpb.SERVICE_STATE_TRACKING, svc.status().message
    time.sleep(1.5)  # the axes catch up with the trajectory


def _bs(svc, timeout=60):
    end = time.monotonic() + timeout
    while svc.pointing.boresight.running and time.monotonic() < end:
        time.sleep(0.2)
    return svc.pointing.status().boresight


@pytest.fixture
def stack(served, tmp_path, monkeypatch):  # noqa: F811
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    client, settings = served
    truth = dict(settings.widefield.sim_model)
    assert settings.zwo.sim_model, "the sim system gives the C8 a true pointing model"
    # The model in use: the widefield's truth with CA and IE off (since the run, say).
    model = {**truth, "CA": truth["CA"] + 30, "IE": truth["IE"] + 40}
    p = pointfit.model_path(settings)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(yaml.safe_dump({"version": "test", "terms": model}))
    settings.widefield.exposure_ms = 200
    settings.widefield.data_dir = str(tmp_path / "data")
    z = settings.zwo
    settings.closed_loop.rotation_deg, settings.closed_loop.arcsec_per_px = z.sim_rotation_deg, z.sim_arcsec_per_px
    svc = MountService(settings, client)
    svc.start()
    wf_client, cam_client = MountClient(settings.zenoh), MountClient(settings.zenoh)
    wf_backend = WidefieldSimBackend(settings.widefield, settings.site)
    wf = WidefieldService(wf_client, wf_backend, settings)
    wf_backend.pointing = wf.pointing
    wf.start()
    backend = zwo.ZwoSimBackend()
    sky = SimSky(settings, cam_client)
    backend.sky = sky.offset_px
    cam = CameraService(cam_client, backend, "zwo", tmp_path, liveview_fps=5)
    cam.start()
    try:
        _camera_ready(wf)
        yield svc, wf, settings, wf_client
    finally:
        cam.close()
        backend.close()
        sky.close()
        wf.close()
        wf_backend.close()
        svc.close()
        wf_client.close()
        cam_client.close()


def test_one_measurement_finds_both_offsets_and_new_targets_land_on_the_c8(stack):
    svc, wf, settings, ctl = stack
    # Nothing tracked: refused.
    r = svc.pointing.handle(mpb.PointingRequest(boresight_measure=mpb.BoresightMeasure()))
    assert not r.ok and "track" in r.message
    az0 = math.degrees(svc.client.axis("az").cmd_position_rad) % 360
    rep = svc.handle(mpb.TargetCommand(goto_altaz=mpb.AltAz(az_deg=az0 + 3, el_deg=45, hold_s=600, name="star")))
    assert rep.accepted, rep.message
    _wait_tracking(svc)

    # The star is ~320 px from the centre: outside the default 640 x 480 ROI, where tracking
    # would lock on a field star instead (in the GUI: click the star). ROI tracking is off: the
    # measurement turns it on.
    from .test_camera import cmd
    assert cmd(ctl, "zwo", set=mpb.SetCameraSetting(name="roi", value="full")).ok
    r = svc.pointing.handle(mpb.PointingRequest(boresight_measure=mpb.BoresightMeasure(avg_s=2)))
    assert r.ok, r.message
    b = _bs(svc)
    assert b.state == "done", b.message
    assert b.m_model_to_widefield.ok, b.m_model_to_widefield.note
    assert (b.m_model_to_widefield.xel_arcsec, b.m_model_to_widefield.el_arcsec) == pytest.approx((30, 40), abs=4)
    assert (b.m_widefield_to_c8.xel_arcsec, b.m_widefield_to_c8.el_arcsec) == pytest.approx((-100, 60), abs=4)
    assert (b.m_model_to_c8.xel_arcsec, b.m_model_to_c8.el_arcsec) == pytest.approx((-70, 100), abs=4)
    assert b.m_centroids >= 3 and b.m_geometry == "config" and not b.m_flipped
    assert b.aim == "model" and not b.applied  # nothing changes until applied

    # Apply: aim at the C8; the current target is re-planned and the star comes to its centre.
    t_apply = time.time_ns()
    r = svc.pointing.handle(mpb.PointingRequest(boresight_apply=True))
    assert r.ok, r.message
    b = r.status.boresight
    assert b.aim == "c8" and b.applied and not b.widefield_stale
    assert (b.aim_offset.xel_arcsec, b.aim_offset.el_arcsec) == pytest.approx((-70, 100), abs=4)
    assert boresight.path(settings).exists()
    time.sleep(1.0)
    _wait_tracking(svc)
    c = _centroid_arcsec(svc, time.time_ns())
    assert math.hypot(*c) < 4, c
    assert time.time_ns() > t_apply

    # Elsewhere in the sky: still on the C8's centre (the offsets are fixed to the tube).
    rep = svc.handle(mpb.TargetCommand(goto_altaz=mpb.AltAz(az_deg=az0 + 70, el_deg=70, hold_s=600, name="other")))
    assert rep.accepted, rep.message
    _wait_tracking(svc)
    _relock(ctl)
    c = _centroid_arcsec(svc, time.time_ns())
    assert math.hypot(*c) < 6, c
    # The widefield's own pointing error now includes its zero point: almost none.
    sol = _solve(ctl, "after-boresight", wf)
    assert sol.ok and math.hypot(sol.err_xel_arcsec, sol.err_el_arcsec) < 8, sol.message

    # Aim at the widefield: the C8's centre is off by the widefield -> C8 offset again.
    r = svc.pointing.handle(mpb.PointingRequest(boresight_aim="widefield"))
    assert r.ok and r.status.boresight.aim == "widefield", r.message
    time.sleep(1.0)
    _wait_tracking(svc)
    _relock(ctl)
    c = _centroid_arcsec(svc, time.time_ns())
    # The star sits at minus the C8 centre's offset from the widefield's, to the accuracy of one
    # widefield solve (38"/px: a few arcsec), which set the widefield's zero point.
    assert c == pytest.approx((100, -60), abs=10)
    # A new pointing model: model -> widefield goes stale, the C8's offset is kept.
    p = pointfit.model_path(settings)
    p.write_text(yaml.safe_dump({"version": "test2", "terms": dict(settings.widefield.sim_model)}))
    b = svc.pointing.status().boresight
    assert b.widefield_stale and not b.model_to_widefield.ok and b.widefield_to_c8.ok

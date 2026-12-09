# SPDX-License-Identifier: GPL-3.0-or-later
"""The widefield service's solve without the mount: a starting az/el (a camera on its own
tripod), a wide search, and the catalogue overlay in the result."""
import math
import time
from dataclasses import replace
from pathlib import Path

import numpy as np

from maxmount_svc import kinematics
from maxmount_svc.config import load_system
from maxmount_svc.proto import mpb
from maxmount_svc.widefield import WidefieldService, WidefieldSimBackend, icrs_of

REPO = Path(__file__).resolve().parents[2]


def test_solve_from_a_given_az_el_without_mount_telemetry(tmp_path):
    settings = load_system(REPO / "config/systems/sim-altaz/system.yaml")
    settings = replace(settings, widefield=replace(settings.widefield, data_dir=str(tmp_path), sim_cloudy=False))
    a, e = 4.0, 0.8  # encoder angles the simulated camera looks along
    cam = WidefieldSimBackend(settings.widefield, settings.site, pointing=lambda t: (a, e), time_scale=0.01)
    cam.open()
    svc = WidefieldService(None, cam, settings)
    az, el = (math.degrees(float(v)) for v in kinematics.from_mech(a, e))
    # No telemetry and no hint: a clear refusal.
    sol = svc.solve(mpb.Solve(), time.time_ns())
    assert not sol.ok and "starting az/el" in sol.message
    # A hint 12 deg off with a 16 deg search: tiles.
    sol = svc.solve(mpb.Solve(use_hint=True, hint_az_deg=az + 12 / math.cos(math.radians(el)), hint_el_deg=el, search_radius_deg=16),
                    time.time_ns())
    assert sol.ok, sol.message
    assert sol.from_hint and not sol.has_mount and "no mount telemetry" in sol.message
    assert abs(sol.az_deg - az) < 1.0 and abs(sol.el_deg - el) < 1.0  # the sim's pointing model is a few arcmin
    w, h = settings.widefield.width, settings.widefield.height
    assert (sol.width, sol.height) == (w, h)
    xs = np.array([s.x for s in sol.overlay])
    assert len(sol.overlay) >= 10 and (xs > -6).all() and (xs < w + 5).all()
    assert all(s.label for s in sol.overlay if s.mag < svc.LABEL_MAG)
    assert not (tmp_path / "widefield" / "solves.jsonl").exists()  # not a pointing-model point
    # The frame on screen (here a capture) by its time: that frame is solved, not a new one.
    shot = cam.capture(0, None, False)
    assert shot.t_ns
    time.sleep(0.05)
    hint = dict(use_hint=True, hint_az_deg=az, hint_el_deg=el, search_radius_deg=3)
    sol = svc.solve(mpb.Solve(frame_t_ns=shot.t_ns, **hint), time.time_ns())
    assert sol.ok and sol.t_ns == shot.t_ns, sol.message
    sol = svc.solve(mpb.Solve(frame_t_ns=shot.t_ns - 10**9, **hint), time.time_ns())
    assert not sol.ok and "no longer kept" in sol.message
    cam.close()

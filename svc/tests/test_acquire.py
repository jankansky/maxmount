# SPDX-License-Identifier: GPL-3.0-or-later
"""Acquire: the series planner (exposure from the star-trail limit, frames from the S/N model
and the motion needed to separate the object from the stars) and V from H."""
import math
import time
from pathlib import Path

import numpy as np
import pytest

from maxmount_svc import acquire, skyframe
from maxmount_svc.config import AcquireSettings, load_system


@pytest.fixture(scope="module")
def settings():
    return load_system(Path(__file__).resolve().parents[2] / "config/systems/sim-altaz/system.yaml")


def test_exposure_follows_the_rate():
    cfg = AcquireSettings()
    fast = acquire.plan_series(17.0, 60.0, 0.57, cfg)   # 60"/min: stars trail 12" in 12 s
    assert fast["exp_s"] == 12.0 and fast["star_trail_arcsec"] == pytest.approx(12.0)
    slow = acquire.plan_series(17.0, 2.0, 0.57, cfg)    # 2"/min: capped at 30 s
    assert slow["exp_s"] == 30.0
    very = acquire.plan_series(15.0, 1200.0, 0.57, cfg)  # 20"/s: 12" in 0.6 s
    assert very["exp_s"] == 0.6


def test_frames_for_snr_and_motion():
    cfg = AcquireSettings()
    bright = acquire.plan_series(16.0, 30.0, 0.57, cfg)
    faint = acquire.plan_series(19.0, 30.0, 0.57, cfg)
    assert bright["ok"] and faint["frames"] > bright["frames"]
    assert bright["snr"] >= cfg.target_snr or bright["frames"] == cfg.min_frames
    assert faint["snr"] >= cfg.target_snr - 0.5 or faint["warnings"]
    # Slow mover: the series must cover min_motion_fwhm seeing discs (12") whatever the S/N.
    slow = acquire.plan_series(15.0, 1.0, 0.57, cfg)
    assert slow["motion_arcsec"] >= cfg.min_motion_fwhm * cfg.seeing_arcsec - 1
    # Too faint: capped, with a warning and a lower S/N.
    dim = acquire.plan_series(21.0, 30.0, 0.57, cfg)
    assert dim["frames"] <= cfg.max_frames and any("too faint" in w for w in dim["warnings"]) and dim["snr"] < cfg.target_snr
    # Sets soon: capped by the time above the mask.
    soon = acquire.plan_series(19.0, 30.0, 0.57, cfg, up_until_s=180)
    assert soon["duration_s"] <= 120 + 1e-6 and soon["warnings"]
    # A mono camera is deeper per pixel (no 2x2 superpixel read noise or Bayer losses in the model).
    assert acquire.snr_model(18, 10, 10, 0.57, cfg, 1) > acquire.snr_model(18, 10, 10, 1.14, cfg, 4) * 0.5


def test_vmag_from_h_at_opposition(settings):
    """An object 1 au beyond the Earth, opposite the Sun: r = 2, delta = 1, phase 0."""
    t = time.time_ns()
    sun = skyframe.geocentric("sun", np.int64(t))
    u = -sun / np.linalg.norm(sun)
    g = u * acquire.AU_KM  # 1 au from the geocentre, away from the Sun
    v = acquire.vmag_hg(20.0, g, t, settings.site)
    assert v == pytest.approx(20.0 + 5 * math.log10(np.linalg.norm(u - sun) * 1.0), abs=0.02)

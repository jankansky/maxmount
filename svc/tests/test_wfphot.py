# SPDX-License-Identifier: GPL-3.0-or-later
"""Widefield photometry against Gaia (wfphot.py), on synthetic Bayer frames."""
import json
import math

import numpy as np
import pytest

from maxmount_svc import astrometry as am, platesolve, wfphot

DEG = math.pi / 180
ARCSEC = DEG / 3600
SCALE = 15.0  # "/px
W, H = 640, 480

# The "true" camera: m_c - G = Z_c + f_c(x), x = BP - RP - 1. No IR cut: red stars are bright in
# every channel's near infrared; blue stars bright in B.
TRUE_Z = {"R": -17.6, "G": -18.2, "B": -17.4}
TRUE_F = {"R": (-0.45, 0.06, -0.01), "G": (-0.10, 0.03, 0.0), "B": (0.55, -0.04, 0.01)}


def true_dm(c, col):
    x = np.asarray(col, float) - 1.0
    a = TRUE_F[c]
    return TRUE_Z[c] + a[0] * x + a[1] * x ** 2 + a[2] * x ** 3


def _sol():
    s = SCALE * ARCSEC
    return platesolve.Solution(True, "", ra=1.0, dec=0.5, cd=np.array([[-s, 0.0], [0.0, -s]]))


def _gaia(rng, n=420, pair=True):
    sol = _sol()
    x = rng.uniform(-30, W + 30, n)
    y = rng.uniform(-30, H + 30, n)
    g = rng.uniform(6.0, 13.0, n)
    col = rng.uniform(-0.2, 3.4, n)
    if pair:  # a bright star with a 0.6-mag fainter neighbour 3 px away: a blend
        x[:2], y[:2], g[:2], col[:2] = (300, 303), (200, 200), (8.0, 8.6), (1.0, 1.0)
    o = np.argsort(g, kind="stable")  # GaiaStars keeps them brightest first
    x, y, g, col = x[o], y[o], g[o], col[o]
    cx, cy = (W - 1) / 2, (H - 1) / 2
    xi, eta = sol.cd @ np.stack([x - cx, y - cy])
    ra, dec = _deproject(sol.ra, sol.dec, xi, eta)
    bp = g + 0.4 * col
    return am.GaiaStars(ra, dec, g, np.zeros(n), np.zeros(n), bp, bp - col), x, y


def _deproject(ra0, dec0, xi, eta):
    rho = np.hypot(xi, eta)
    c = np.arctan(rho)
    sc, cc = np.sin(c), np.cos(c)
    dec = np.arcsin(cc * math.sin(dec0) + np.where(rho > 0, eta * sc * math.cos(dec0) / np.maximum(rho, 1e-15), 0))
    ra = ra0 + np.arctan2(xi * sc, rho * math.cos(dec0) * cc - eta * math.sin(dec0) * sc)
    return ra, dec


def render(gaia, x, y, rng, exp_s=2.0, sky=(30.0, 60.0, 25.0), sigma=1.4, zp_shift=0.0, extra=()):
    """A flat-fielded, dark-subtracted RGGB mosaic (counts) of the stars, plus sources
    (x, y, {channel: counts/s}) in extra."""
    img = np.zeros((H, W), np.float64)
    chan = np.empty((H, W), "<U1")
    chan[0::2, 0::2], chan[0::2, 1::2], chan[1::2, 0::2], chan[1::2, 1::2] = "R", "G", "G", "B"
    col = gaia.bp - gaia.rp
    srcs = [(xx, yy, {c: 10 ** (-0.4 * (g + true_dm(c, cc) + zp_shift)) for c in "RGB"})
            for xx, yy, g, cc in zip(x, y, gaia.mag, col)] + list(extra)
    for c, s in zip("RGB", sky):
        img[chan == c] = s * exp_s
    r = 7
    for xx, yy, fl in srcs:
        xi, yi = int(round(xx)), int(round(yy))
        ys, xs = slice(max(yi - r, 0), min(yi + r + 1, H)), slice(max(xi - r, 0), min(xi + r + 1, W))
        if ys.start >= ys.stop or xs.start >= xs.stop:
            continue
        gy, gx = np.mgrid[ys, xs]
        psf = np.exp(-((gx - xx) ** 2 + (gy - yy) ** 2) / (2 * sigma ** 2)) / (2 * math.pi * sigma ** 2)
        for c in "RGB":
            m = chan[ys, xs] == c
            img[ys, xs][m] += fl[c] * exp_s * psf[m]
    img = img + rng.standard_normal(img.shape) * np.sqrt(np.maximum(img, 0) + 9.0)
    return img.astype(np.float32)


def test_channel_masks():
    m = wfphot.channel_masks("RGGB", 4, 4)
    assert list(m) == ["R", "G", "B"] and m["G"][1] == 2.0 and m["R"][1] == 4.0
    assert m["R"][0][0, 0] and m["G"][0][0, 1] and m["G"][0][1, 0] and m["B"][0][1, 1]
    assert list(wfphot.channel_masks("", 4, 4)) == ["L"]


def test_airmass():
    assert wfphot.airmass(np.array([90 * DEG]))[0] == pytest.approx(1.0, abs=1e-3)
    assert wfphot.airmass(np.array([30 * DEG]))[0] == pytest.approx(2.0, abs=0.01)


def test_one_frame_recovers_the_colour_terms_and_gives_g():
    rng = np.random.default_rng(5)
    gaia, x, y = _gaia(rng)
    # A "satellite": an M-type colour (BP-RP 2.6) at G 9.3, not in Gaia.
    sat_col, sat_g = 2.6, 9.3
    sat = (500.4, 120.7, {c: 10 ** (-0.4 * (sat_g + true_dm(c, sat_col))) for c in "RGB"})
    img = render(gaia, x, y, rng, extra=[sat])
    mm = wfphot.calibrate_frame(img, "RGGB", _sol(), gaia, 2016.0, 2.0, g_range=(5.0, 13.5))
    assert 2.5 < mm.fwhm_px < 4.5 and mm.radius_px >= wfphot.MIN_RADIUS_PX
    assert mm.blend[list(mm.gaia_index).index(np.flatnonzero(gaia.mag == 8.0)[0])] > 0.3  # the pair is a blend
    cal = wfphot.fit_session([mm])
    assert set(cal.channels) == {"R", "G", "B"}
    for c, cf in cal.channels.items():
        assert cf.n > 150 and cf.rms < 0.05, (c, cf.rms)
        # Z + f(col) against the truth, over the fitted colours (the aperture loses a constant)
        cols = np.array([0.0, 1.0, 2.0, 3.0])
        got = cf.zp[0] + cf.f(cols)
        diff = got - true_dm(c, cols)
        assert np.ptp(diff) < 0.04, (c, diff)
        assert abs(np.mean(diff)) < 0.06, (c, diff)
    # The satellite's G and colour from its three channels.
    flux, err, _sky, _n = wfphot.measure(img, "RGGB", np.array([[sat[0], sat[1]]]), 2.0, radius_px=mm.radius_px)
    g, col, gerr = cal.g_of({c: flux[c][0] for c in flux}, err={c: err[c][0] for c in err})
    assert g == pytest.approx(sat_g, abs=0.06) and col == pytest.approx(sat_col, abs=0.25) and gerr < 0.05
    lim = wfphot.limits(cal, mm, SCALE)
    assert 10.5 < lim["G"]["limit_g"] < 12.5 and 19 < lim["G"]["sky_mag_arcsec2"] < 20.3  # 60 counts/s/px of sky at 15"/px: 19.6
    assert "zero points R" in cal.summary()


def test_saturated_stars_are_left_out():
    rng = np.random.default_rng(9)
    gaia, x, y = _gaia(rng, pair=False)
    img = render(gaia, x, y, rng)
    raw = np.clip(img * 8 + 3200, 0, 65535)  # as a 16-bit frame would hold it: bright stars clip
    mm = wfphot.calibrate_frame(img, "RGGB", _sol(), gaia, 2016.0, 2.0, raw=raw, full_scale=65535)
    k = np.argmin(mm.g)
    assert np.isnan(mm.flux["G"][k])  # the brightest star clips: not measured
    assert np.isfinite(mm.flux["G"]).sum() > 150


def _fake(n_frames, rng, zp_of, xm_of):
    """Measured stars without images: m_c - G = Z_frame + f_c."""
    out = []
    for i in range(n_frames):
        n = 120
        g = rng.uniform(7, 12, n)
        col = rng.uniform(0, 3, n)
        flux, err = {}, {}
        for c in "RGB":
            dm = zp_of(i, c) + true_dm(c, col) - TRUE_Z[c] + rng.normal(0, 0.01, n)
            flux[c] = 10 ** (-0.4 * (g + dm))
            err[c] = np.full(n, 0.01)
        out.append(wfphot.Measured(np.arange(n), np.zeros(n), np.zeros(n), g, col, np.zeros(n), np.full(n, xm_of(i)),
                                   flux, err, {}, 5.0, 2.0, {}, 1.0))
    return out


def test_session_fit_gives_extinction():
    rng = np.random.default_rng(2)
    k = {"R": 0.12, "G": 0.18, "B": 0.30}
    z0 = {"R": -17.6, "G": -18.2, "B": -17.4}
    xm = [1.1, 1.4, 1.9, 2.5]
    meas = _fake(4, rng, lambda i, c: z0[c] + k[c] * xm[i], lambda i: xm[i])
    cal = wfphot.fit_session(meas, frame_ids=["a", "b", "c", "d"])
    for c in "RGB":
        cf = cal.channels[c]
        assert cf.extinction == pytest.approx(k[c], abs=0.01)
        assert cf.zp0 == pytest.approx(z0[c], abs=0.02)
        assert cf.zp["c"] == pytest.approx(z0[c] + k[c] * 1.9, abs=0.01)
    assert "extinction" in cal.summary("d")


def test_outliers_are_clipped():
    rng = np.random.default_rng(4)
    meas = _fake(1, rng, lambda i, c: TRUE_Z[c], lambda i: 1.2)
    mm = meas[0]
    mm.flux["G"][:6] *= 3.0  # variables, carbon stars, unresolved companions: 1.2 mag off
    cal = wfphot.fit_session(meas)
    assert cal.channels["G"].n_out >= 6 and cal.channels["G"].rms < 0.02


def test_widefield_service_photometry_logs_each_frame(tmp_path, monkeypatch):
    from dataclasses import replace
    from pathlib import Path

    from maxmount_svc.config import load_system
    from maxmount_svc.widefield import WidefieldService, WidefieldSimBackend

    repo = Path(__file__).resolve().parents[2]
    settings = load_system(repo / "config/systems/sim-altaz/system.yaml")
    settings = replace(settings, widefield=replace(settings.widefield, data_dir=str(tmp_path)))
    cam = WidefieldSimBackend(settings.widefield, settings.site, time_scale=0.01)
    svc = WidefieldService(None, cam, settings)
    rng = np.random.default_rng(12)
    gaia, x, y = _gaia(rng, pair=False)
    asked = []
    monkeypatch.setattr(am, "gaia_cone", lambda *a, **k: asked.append((a, k)) or gaia)
    cam.bayer = "RGGB"
    raw = np.full((H, W), 3200, np.uint16)
    assert "needs the dark" in svc._photometry(raw, _sol(), 0, 2.0)
    for k in range(3):
        img = render(gaia, x, y, rng, zp_shift=0.1 * k)  # thin cloud coming over
        cam.signal = lambda r, img=img: img
        svc.photometry(raw, _sol(), 1_800_000_000_000_000_000 + k * 60 * 10**9, 2.0)
    msg = svc.phot_note()
    assert asked[0][1]["colours"] and asked[0][1]["cache_dir"] == tmp_path / "widefield" / "gaia"
    assert msg.startswith("photometry ") and "zero points R" in msg and "from 3 frames" in msg, msg
    rows = [json.loads(ln) for ln in (tmp_path / "widefield" / "photometry.jsonl").read_text().splitlines()]
    assert len(rows) == 3 and set(rows[0]["channels"]) == {"R", "G", "B"}
    dz = [r["channels"]["G"]["zp"] for r in rows]
    assert dz[1] - dz[0] == pytest.approx(0.1, abs=0.02) and dz[2] - dz[0] == pytest.approx(0.2, abs=0.02)
    assert len(list((tmp_path / "widefield" / "photometry").glob("*.npz"))) == 3
    cam.v["photometry"] = "on"
    assert "\nPhotometry: photometry " in cam.dark_status()[1]

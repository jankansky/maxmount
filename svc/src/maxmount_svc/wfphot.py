# SPDX-License-Identifier: GPL-3.0-or-later
"""Widefield photometry calibrated on Gaia DR3: magnitudes in Gaia G from a colour (Bayer)
camera, per channel, with the stars' colours taken into account.

Per frame (calibrate_frame), from the dark-subtracted, flat-fielded frame and its plate
solution:
  1. Gaia stars (G, BP, RP) placed through the solution; for each, the light of fainter Gaia
     neighbours inside its aperture is estimated (from G and the separation) and stars with
     more than MAX_BLEND of their light from neighbours are left out;
  2. aperture photometry on the raw mosaic, channel by channel (R, G = both greens, B): the
     sum over the aperture's pixels of that colour, scaled to the whole aperture (x4 for R and
     B, x2 for G), the background from that colour's pixels in an annulus. The aperture's
     radius follows the stars' size (APERTURE_FWHM x the FWHM, at least MIN_RADIUS_PX): without
     an IR-cut filter the lens leaves a near-infrared halo, and light outside the aperture would
     be lost by colour;
  3. per channel c:  m_c - G = Z_c + f_c(BP - RP), with m_c = -2.5 log10(counts per second) and
     f_c a cubic in BP - RP about 1 (the stars' spectral types: what each channel's response,
     near infrared included, makes of them), fitted with 3-sigma clipping. The cubic is held
     inside the colours that fitted it.

Across frames (fit_session): one f_c for all, a zero point per frame; with frames spanning
0.3 airmasses or more, the zero points against airmass give the extinction k_c and the
zero point above the atmosphere.

From the calibration, a source measured in the channels (a satellite) gets its G and BP - RP:
the colour that makes the channels agree, then G from each channel, averaged (g_of).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from . import platesolve

MIN_RADIUS_PX = 4.0
APERTURE_FWHM = 2.5
ANNULUS = (1.6, 2.6)          # sky annulus, in aperture radii
MAX_BLEND = 0.10              # leave out stars with more than this of their light from neighbours
SAT_FRAC = 0.9                # raw level (of full scale) at which a pixel counts as saturated
COLOUR_REF = 1.0              # BP - RP about which the colour terms are expanded (and the default colour)
COLOUR_DEG = 3
ERR_FLOOR = 0.02              # mag added in quadrature to every star's error (flat, PSF, scintillation)
CLIP = 3.0


def channel_masks(bayer: str, h: int, w: int) -> dict[str, tuple[np.ndarray, float]]:
    """{channel: (mask of its pixels in an h x w mosaic, scale to the whole aperture)}: R, G, B
    for a Bayer mosaic (both greens together), L for mono."""
    if not bayer:
        return {"L": (np.ones((h, w), bool), 1.0)}
    out = {}
    for k, (i, j) in enumerate(((0, 0), (0, 1), (1, 0), (1, 1))):
        c = bayer[k]
        m = out.setdefault(c, [np.zeros((h, w), bool), 0])
        m[0][i::2, j::2] = True
        m[1] += 1
    return {c: (m, 4.0 / n) for c, (m, n) in sorted(out.items(), key=lambda kv: "RGB".index(kv[0]))}


def airmass(el: np.ndarray) -> np.ndarray:
    """Airmass at apparent elevation el (rad), Pickering (2002)."""
    h = np.degrees(np.asarray(el, float))
    return 1.0 / np.sin(np.radians(h + 244.0 / (165.0 + 47.0 * np.maximum(h, 0.1) ** 1.1)))


def fwhm_px(lum: np.ndarray, xy: np.ndarray, sat: np.ndarray | None = None, n: int = 30) -> float:
    """The stars' FWHM (px) from the second moments of up to n bright stars at xy (brightest
    first) on the luminance image, background removed; NaN if none."""
    h, w = lum.shape
    r = 6
    vals = []
    for x, y in xy:
        if len(vals) >= n:
            break
        xi, yi = int(round(x)), int(round(y))
        if not (r <= xi < w - r and r <= yi < h - r):
            continue
        cut = lum[yi - r:yi + r + 1, xi - r:xi + r + 1].astype(np.float64)
        if sat is not None and sat[yi - r:yi + r + 1, xi - r:xi + r + 1].any():
            continue
        edge = np.concatenate([cut[0], cut[-1], cut[:, 0], cut[:, -1]])
        c = cut - np.median(edge)
        if c.max() < 10 * (1.4826 * np.median(np.abs(edge - np.median(edge))) + 1e-9):
            continue
        # Adaptive (Gaussian-weighted) moments: the weight keeps the wings' noise out; for a
        # Gaussian star of sigma s seen through a weight of sigma sw, the moment is s^2 sw^2 / (s^2 + sw^2).
        gy, gx = np.mgrid[-r:r + 1, -r:r + 1]
        sw, mx, my = 1.5, 0.0, 0.0
        for _ in range(8):
            wgt = c * np.exp(-((gx - mx) ** 2 + (gy - my) ** 2) / (2 * sw ** 2))
            tot = wgt.sum()
            if tot <= 0:
                break
            mx, my = (wgt * gx).sum() / tot, (wgt * gy).sum() / tot
            m2 = (wgt * ((gx - mx) ** 2 + (gy - my) ** 2)).sum() / tot / 2
            if not 0 < m2 < sw ** 2:
                break
            s2 = m2 * sw ** 2 / (sw ** 2 - m2)
            sw = max(math.sqrt(s2), 0.4)
        else:
            vals.append(2.3548 * math.sqrt(max(sw ** 2 - 1 / 12, 0.04)))  # less the pixel's own width
    return float(np.median(vals)) if vals else math.nan


def _psf_fraction(d: np.ndarray, r: float, sigma: float) -> np.ndarray:
    """Roughly how much of a Gaussian star d px away falls inside an aperture of radius r."""
    from math import erf, sqrt
    return np.array([0.5 * (1 + erf((r - x) / (sqrt(2) * sigma))) for x in np.atleast_1d(d)])


@dataclass
class Measured:
    """The stars measured in one frame (arrays, one entry per star)."""
    gaia_index: np.ndarray
    x: np.ndarray
    y: np.ndarray
    g: np.ndarray
    bp_rp: np.ndarray
    blend: np.ndarray            # fraction of the aperture's light from Gaia neighbours (in G)
    airmass: np.ndarray
    flux: dict = field(default_factory=dict)   # channel -> counts per second (NaN: not measured)
    err: dict = field(default_factory=dict)    # channel -> mag
    sky: dict = field(default_factory=dict)    # channel -> median sky, counts per second per pixel
    radius_px: float = 0.0
    fwhm_px: float = math.nan
    sky_noise: dict = field(default_factory=dict)  # channel -> sky noise per pixel (counts) in the frame
    exp_s: float = 1.0


def measure(signal: np.ndarray, bayer: str, xy: np.ndarray, exp_s: float, *, sat: np.ndarray | None = None,
            radius_px: float, e_per_count: float = 1.0) -> tuple[dict, dict, dict, dict]:
    """Aperture photometry per channel at xy (N, 2) on the mosaic signal (dark subtracted,
    flat-fielded; any constant level is removed by the annulus). Returns (flux counts/s,
    error mag, sky counts/s/px, sky noise counts/px), each {channel: array (N,)}: NaN where
    the aperture leaves the frame or touches a saturated pixel."""
    h, w = signal.shape
    masks = channel_masks(bayer, h, w)
    r_in, r_out = ANNULUS[0] * radius_px, ANNULUS[1] * radius_px
    b = int(math.ceil(r_out)) + 1
    gy, gx = np.mgrid[-b:b + 1, -b:b + 1]
    n = len(xy)
    flux = {c: np.full(n, np.nan) for c in masks}
    err = {c: np.full(n, np.nan) for c in masks}
    sky = {c: np.full(n, np.nan) for c in masks}
    noise = {c: [] for c in masks}
    for k, (x, y) in enumerate(xy):
        xi, yi = int(round(x)), int(round(y))
        if not (b <= xi < w - b and b <= yi < h - b):
            continue
        ys, xs = slice(yi - b, yi + b + 1), slice(xi - b, xi + b + 1)
        cut = signal[ys, xs].astype(np.float64)
        d = np.hypot(gx + xi - x, gy + yi - y)
        ap, ann = d <= radius_px, (d >= r_in) & (d <= r_out)
        if sat is not None and sat[ys, xs][ap].any():
            continue
        for c, (m, scale) in masks.items():
            mc = m[ys, xs]
            a, s = cut[ap & mc], cut[ann & mc]
            if len(s) < 8 or not len(a):
                continue
            bg = float(np.median(s))
            sb = 1.4826 * float(np.median(np.abs(s - bg)))
            f = (a - bg).sum() * scale
            var = scale ** 2 * len(a) * sb ** 2 * (1 + math.pi / 2 * len(a) / len(s)) + scale * max(f, 0) / e_per_count
            flux[c][k] = f / exp_s
            sky[c][k] = bg / exp_s
            noise[c].append(sb)
            err[c][k] = 1.0857 * math.sqrt(var) / f if f > 0 else np.nan
    sky_noise = {c: float(np.median(v)) if v else math.nan for c, v in noise.items()}
    return flux, err, sky, sky_noise


def stars_in_frame(sol: platesolve.Solution, gaia, year: float, w: int, h: int, g_max: float, margin: float = 0.0):
    """Gaia stars brighter than g_max inside the frame (margin px in from the edges):
    (indices, xy (N, 2))."""
    ra, dec = gaia.at_epoch(year)
    idx = np.flatnonzero(gaia.mag <= g_max)
    xy, front = platesolve.sky_to_pixels(sol, ra[idx], dec[idx], w, h)
    ok = front & (xy[:, 0] >= margin) & (xy[:, 0] <= w - 1 - margin) & (xy[:, 1] >= margin) & (xy[:, 1] <= h - 1 - margin)
    return idx[ok], xy[ok]


def blends(xy_t: np.ndarray, g_t: np.ndarray, xy_all: np.ndarray, g_all: np.ndarray, radius: float, sigma: float) -> np.ndarray:
    """For each target, the light of the other Gaia stars inside its aperture over its own (G)."""
    out = np.zeros(len(xy_t))
    reach = radius + 3 * sigma
    for k, ((x, y), g) in enumerate(zip(xy_t, g_t)):
        d = np.hypot(xy_all[:, 0] - x, xy_all[:, 1] - y)
        near = (d < reach) & (d > 0.05)
        if near.any():
            out[k] = float((10 ** (-0.4 * (g_all[near] - g)) * _psf_fraction(d[near], radius, sigma)).sum())
    return out


def calibrate_frame(signal: np.ndarray, bayer: str, sol: platesolve.Solution, gaia, year: float, exp_s: float, *,
                    raw: np.ndarray | None = None, full_scale: float = 65535.0, el_of=None, g_range=(5.0, 13.5),
                    e_per_count: float = 1.0) -> Measured:
    """Measure the frame's Gaia stars (G in g_range, with BP and RP). signal: dark-subtracted,
    flat-fielded mosaic; raw: the raw frame, for saturation; el_of(gaia indices) -> the stars'
    apparent elevations (rad), for the airmass (None: airmass 1)."""
    h, w = signal.shape
    sat = raw >= SAT_FRAC * full_scale if raw is not None else None
    idx_all, xy_all = stars_in_frame(sol, gaia, year, w, h, 99.0, margin=-20)
    g_all = gaia.mag[idx_all]
    scale = 2 if bayer and h % 2 == 0 and w % 2 == 0 else 1  # a mosaic's 2 x 2 cells: luminance for the star size
    lum = signal.reshape(h // 2, 2, w // 2, 2).sum(axis=(1, 3)) if scale == 2 else signal
    bright = (g_all <= g_range[1]) & (g_all >= g_range[0])
    fw = fwhm_px(lum, xy_all[bright] / scale, None if sat is None else sat[::scale, ::scale]) * scale
    radius = max(MIN_RADIUS_PX, APERTURE_FWHM * fw) if math.isfinite(fw) else MIN_RADIUS_PX * 1.5
    sel = bright & np.isfinite(gaia.bp[idx_all]) & np.isfinite(gaia.rp[idx_all])
    idx, xy = idx_all[sel], xy_all[sel]
    sigma = (fw if math.isfinite(fw) else radius / APERTURE_FWHM) / 2.3548
    bl = blends(xy, gaia.mag[idx], xy_all, g_all, radius, sigma)
    flux, err, sky, noise = measure(signal, bayer, xy, exp_s, sat=sat, radius_px=radius, e_per_count=e_per_count)
    x_m = airmass(el_of(idx)) if el_of is not None and len(idx) else np.ones(len(idx))
    return Measured(idx, xy[:, 0], xy[:, 1], gaia.mag[idx], gaia.bp[idx] - gaia.rp[idx], bl, x_m, flux, err, sky,
                    radius, fw, noise, exp_s)


# -- the fit -------------------------------------------------------------------------------------
def _basis(col: np.ndarray) -> np.ndarray:
    x = np.asarray(col, float) - COLOUR_REF
    return np.stack([x ** p for p in range(1, COLOUR_DEG + 1)], axis=-1)


@dataclass
class ChannelFit:
    colour: np.ndarray            # f_c coefficients (x, x^2, x^3 about COLOUR_REF)
    zp: dict                      # frame id -> Z_c
    zp_err: dict
    rms: float
    n: int
    n_out: int
    col_range: tuple[float, float]
    extinction: float = math.nan  # k_c, mag per airmass
    zp0: float = math.nan         # Z_c above the atmosphere

    def f(self, col) -> np.ndarray:
        c = np.clip(np.asarray(col, float), *self.col_range)
        return _basis(c) @ self.colour


@dataclass
class Calibration:
    channels: dict                # name -> ChannelFit
    frames: list                  # frame ids, in order
    airmass: dict                 # frame id -> median airmass of its stars

    def summary(self, frame=None) -> str:
        frame = self.frames[-1] if frame is None else frame
        zs = " ".join(f"{c} {f.zp[frame]:.2f}" for c, f in self.channels.items() if frame in f.zp)
        rms = " ".join(f"{c} {f.rms:.3f}" for c, f in self.channels.items())
        n = max(f.n for f in self.channels.values())
        ext = [f"{c} {f.extinction:.2f}" for c, f in self.channels.items() if math.isfinite(f.extinction)]
        return (f"zero points {zs} (G for 1 count/s at BP−RP {COLOUR_REF:g}); {n} stars, rms {rms} mag"
                + (f"; extinction {' '.join(ext)} mag/airmass" if ext else ""))

    def g_of(self, flux: dict, frame=None, err: dict | None = None) -> tuple[float, float, float]:
        """(G, BP - RP, error in G) of a source with these fluxes (counts/s per channel) in this
        frame: with two or more channels, the colour that makes them agree; with one,
        COLOUR_REF."""
        frame = self.frames[-1] if frame is None else frame
        ch = [c for c, f in self.channels.items() if frame in f.zp and c in flux and flux[c] > 0]
        if not ch:
            return math.nan, math.nan, math.nan
        m = np.array([-2.5 * math.log10(flux[c]) for c in ch])
        z = np.array([self.channels[c].zp[frame] for c in ch])
        s = np.array([max((err or {}).get(c, 0.0) or 0.0, ERR_FLOOR) for c in ch])
        wts = 1 / s ** 2
        if len(ch) == 1:
            cols = np.array([COLOUR_REF])
        else:
            lo = min(self.channels[c].col_range[0] for c in ch)
            hi = max(self.channels[c].col_range[1] for c in ch)
            cols = np.linspace(lo, hi, 401)
        best = None
        for col in cols:
            g_c = m - z - np.array([float(self.channels[c].f(col)) for c in ch])
            g = float((g_c * wts).sum() / wts.sum())
            chi = float(((g_c - g) ** 2 * wts).sum())
            if best is None or chi < best[0]:
                best = (chi, g, float(col))
        return best[1], (best[2] if len(ch) > 1 else math.nan), float(1 / math.sqrt(wts.sum()))


def _rows(meas: list, channel: str):
    rows = []
    for fi, mm in enumerate(meas):
        if channel not in mm.flux:
            continue
        f, e = mm.flux[channel], mm.err[channel]
        ok = np.isfinite(f) & (f > 0) & np.isfinite(e) & np.isfinite(mm.bp_rp) & (mm.blend <= MAX_BLEND)
        g_eff = mm.g[ok] - 2.5 * np.log10(1 + mm.blend[ok])  # the neighbours' light, as if of the star's colour
        dm = -2.5 * np.log10(f[ok]) - g_eff
        rows.append((np.full(ok.sum(), fi), dm, mm.bp_rp[ok], np.hypot(e[ok], ERR_FLOOR), mm.airmass[ok]))
    if not rows:
        return None
    return tuple(np.concatenate(c) for c in zip(*rows))


def fit_session(meas: list, frame_ids: list | None = None, min_stars: int = 12) -> Calibration:
    """Colour terms shared by all frames and a zero point per frame, per channel; extinction
    when the frames span 0.3 airmasses or more."""
    frame_ids = list(range(len(meas))) if frame_ids is None else list(frame_ids)
    chans = sorted({c for mm in meas for c in mm.flux}, key=lambda c: "RGBL".index(c))
    out = {}
    nf = len(meas)
    for c in chans:
        r = _rows(meas, c)
        if r is None or len(r[0]) < min_stars:
            continue
        fi, dm, col, sig, xm = r
        fi = fi.astype(int)
        keep = np.ones(len(dm), bool)
        for _ in range(6):
            A = np.zeros((len(dm), nf + COLOUR_DEG))
            A[np.arange(len(dm)), fi] = 1.0
            A[:, nf:] = _basis(col)
            used = np.flatnonzero(np.bincount(fi[keep], minlength=nf))
            cols = np.concatenate([used, np.arange(nf, nf + COLOUR_DEG)])
            wk = keep / sig
            p_sub, *_ = np.linalg.lstsq(A[:, cols] * wk[:, None], dm * wk, rcond=None)
            p = np.full(nf + COLOUR_DEG, np.nan)
            p[cols] = p_sub
            res = dm - np.nan_to_num(A[:, cols] @ p_sub)
            z = res / sig
            s = 1.4826 * float(np.median(np.abs(z[keep]))) or 1.0
            new = np.abs(z) <= CLIP * max(s, 1.0)
            if np.array_equal(new, keep):
                break
            keep = new
        cov_scale = float(np.median(np.abs(res[keep]))) * 1.4826
        zp = {frame_ids[i]: float(p[i]) for i in range(nf) if np.isfinite(p[i])}
        zp_err = {frame_ids[i]: cov_scale / math.sqrt(max(int((keep & (fi == i)).sum()), 1)) for i in range(nf) if np.isfinite(p[i])}
        wk = keep / sig ** 2  # the scatter of the stars that weigh, not of the faintest
        rms = math.sqrt(float((wk * res ** 2).sum() / wk.sum()))
        out[c] = ChannelFit(p[nf:], zp, zp_err, rms, int(keep.sum()), int((~keep).sum()),
                            (float(np.percentile(col[keep], 1)), float(np.percentile(col[keep], 99))))
    xm_frame = {frame_ids[i]: float(np.median(mm.airmass)) if len(mm.airmass) else math.nan for i, mm in enumerate(meas)}
    cal = Calibration(out, frame_ids, xm_frame)
    xs = np.array([xm_frame[f] for f in frame_ids])
    if np.isfinite(xs).sum() >= 3 and np.nanmax(xs) - np.nanmin(xs) >= 0.3:
        for c, cf in out.items():
            fr = [f for f in frame_ids if f in cf.zp and math.isfinite(xm_frame[f])]
            if len(fr) >= 3:
                k, z0 = np.polyfit([xm_frame[f] for f in fr], [cf.zp[f] for f in fr], 1)
                cf.extinction, cf.zp0 = float(k), float(z0)
    return cal


def limits(cal: Calibration, mm: Measured, arcsec_per_px: float, frame=None) -> dict:
    """Per channel: the 5-sigma limit (G of a BP-RP COLOUR_REF point source in the frame's
    aperture) and the sky's brightness (mag/arcsec^2, G-equivalent for that colour)."""
    frame = cal.frames[-1] if frame is None else frame
    out = {}
    for c, cf in cal.channels.items():
        if frame not in cf.zp or c not in mm.sky:
            continue
        scale = 4.0 if c in "RB" else 2.0 if c == "G" else 1.0
        npx = math.pi * mm.radius_px ** 2 / scale  # this channel's pixels in the aperture
        sn = mm.sky_noise.get(c, math.nan)
        f_lim = 5 * scale * math.sqrt(npx) * sn  # counts in the exposure
        sky = float(np.nanmedian(mm.sky[c]))
        z = cf.zp[frame] + float(cf.f(COLOUR_REF))
        out[c] = {"limit_g": -2.5 * math.log10(f_lim / mm.exp_s) - z if f_lim > 0 else math.nan,
                  "sky_mag_arcsec2": -2.5 * math.log10(sky / arcsec_per_px ** 2) - z if sky > 0 else math.nan}
    return out

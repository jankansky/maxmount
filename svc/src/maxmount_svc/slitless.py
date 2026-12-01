# SPDX-License-Identifier: GPL-3.0-or-later
"""Slitless spectroscopy with a transmission grating in the filter wheel (an SA200, say).

Geometry (Grating): the grating sits distance_mm in front of the sensor. The first order of
wavelength lambda leaves it at sin(theta) = lambda * lines_per_mm and lands s = distance *
tan(theta) / pixel pixels from the zero order, along angle_deg on the sensor (x right, y
down). A converging beam focuses each wavelength on a sphere of radius distance around the
grating, so lambda's focus lies distance * (1 - cos theta) in front of the zero order's: no
single focus suits the whole spectrum, and focusing the zero order leaves the first order
blurred. Autofocus therefore measures the spectrum itself (cross_sigma), at focus_nm.

Extraction (extract): sampled along the dispersion one pixel at a time from wl_min to wl_max
(bilinear interpolation), summed across +-half_width pixels, minus the sky: the median of
two bands beside the spectrum, smoothed by a running median along it (field stars); the zero order is the tracked target (or the brightest object).
The dispersion direction is measured (find_angle): a threaded grating cell can end at any
rotation.

home(): where the camera loop holds the zero order, relative to the sensor centre, so that
the zero order and the whole spectrum lie on the sensor: by default the span from the zero
order to the red end is centred.

All positions here are in the frame's (binned) pixels unless named unbinned.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass
class Grating:
    lines_per_mm: float = 200.0
    distance_mm: float = 40.0
    angle_deg: float = 0.0
    pixel_um: float = 3.76       # unbinned
    wl_min_nm: float = 380.0
    wl_max_nm: float = 950.0
    focus_nm: float = 650.0
    home_px: tuple[float, float] | None = None  # unbinned px from the sensor centre

    @classmethod
    def from_slot(cls, g: dict, pixel_um: float) -> Grating:
        home = g.get("home_px")
        return cls(float(g.get("lines_per_mm", 200)), float(g.get("distance_mm", 40)), float(g.get("angle_deg", 0)),
                   pixel_um, float(g.get("wl_min_nm", 380)), float(g.get("wl_max_nm", 950)), float(g.get("focus_nm", 650)),
                   (float(home[0]), float(home[1])) if home else None)

    def theta(self, wl_nm):
        return np.arcsin(np.clip(np.asarray(wl_nm, float) * 1e-6 * self.lines_per_mm, -0.99, 0.99))

    def s_of(self, wl_nm, binning: int = 1):
        """Distance from the zero order along the dispersion, px."""
        return self.distance_mm * 1000 * np.tan(self.theta(wl_nm)) / (self.pixel_um * binning)

    def wl_of(self, s_px, binning: int = 1):
        th = np.arctan(np.asarray(s_px, float) * self.pixel_um * binning / (self.distance_mm * 1000))
        return np.sin(th) / (self.lines_per_mm * 1e-6)

    def focus_shift_um(self, wl_nm):
        """How far in front of the zero order's focus lambda's first-order focus lies, um."""
        return self.distance_mm * 1000 * (1 - np.cos(self.theta(wl_nm)))

    def unit(self) -> tuple[float, float]:
        a = math.radians(self.angle_deg)
        return math.cos(a), math.sin(a)

    def mid_offset(self) -> tuple[float, float]:
        """From the zero order to the middle of the span from it to the red end, unbinned px:
        where the ROI is centred, so it holds both the zero order and the spectrum."""
        s = 0.5 * float(self.s_of(self.wl_max_nm))
        c, n = self.unit()
        return s * c, s * n

    def home(self) -> tuple[float, float]:
        if self.home_px is not None:
            return self.home_px
        mx, my = self.mid_offset()
        return -mx, -my

    def nm_per_px(self, wl_nm: float, binning: int = 1) -> float:
        return float(1.0 / (self.s_of(wl_nm + 0.5, binning) - self.s_of(wl_nm - 0.5, binning)))


def _bilinear(img: np.ndarray, x: np.ndarray, y: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Values at (x, y) (pixel centres at integers) and whether each point was inside."""
    h, w = img.shape
    inside = (x >= 0) & (x <= w - 1) & (y >= 0) & (y <= h - 1)
    xc, yc = np.clip(x, 0, w - 1.001), np.clip(y, 0, h - 1.001)
    x0, y0 = np.floor(xc).astype(int), np.floor(yc).astype(int)
    fx, fy = xc - x0, yc - y0
    v = (img[y0, x0] * (1 - fx) * (1 - fy) + img[y0, x0 + 1] * fx * (1 - fy)
         + img[y0 + 1, x0] * (1 - fx) * fy + img[y0 + 1, x0 + 1] * fx * fy)
    return v, inside


def _strip(img, zx, zy, g: Grating, s, t, angle_deg=None):
    """Samples at distances s along the dispersion and t across it (positive t: 90 deg
    clockwise on the sensor, i.e. towards +y for a dispersion along +x)."""
    a = math.radians(g.angle_deg if angle_deg is None else angle_deg)
    c, n = math.cos(a), math.sin(a)
    S, T = np.meshgrid(s, t, indexing="ij")
    return _bilinear(img, zx + S * c - T * n, zy + S * n + T * c)


def _mono(frame: np.ndarray) -> np.ndarray:
    a = frame if frame.ndim == 2 else frame.mean(axis=2)
    return a.astype(np.float32, copy=False)


SKY_SMOOTH_PX = 31


def _running_median(v: np.ndarray, n: int) -> np.ndarray:
    if len(v) < n:
        return np.full_like(v, float(np.median(v)))
    h = n // 2
    p = np.pad(v, h, mode="edge")
    return np.median(np.lib.stride_tricks.sliding_window_view(p, n), axis=1).astype(v.dtype)


def extract(frame: np.ndarray, zx: float, zy: float, g: Grating, binning: int = 1, half_width: float = 6.0,
            sky_gap: float = 4.0, sky_width: float = 6.0) -> dict:
    """The spectrum of the object whose zero order is at (zx, zy) (frame px).

    Returns wl_nm, flux (sky-subtracted sum across the spectrum), sky (per pixel), valid (the
    whole cut was on the frame) and sigma (the width across the dispersion, px, per point; NaN
    where too faint)."""
    img = _mono(frame)
    s0, s1 = float(g.s_of(g.wl_min_nm, binning)), float(g.s_of(g.wl_max_nm, binning))
    s = np.arange(math.floor(s0), math.ceil(s1) + 1, dtype=np.float32)
    t_obj = np.arange(-half_width, half_width + 1, dtype=np.float32)
    t_sky = np.concatenate([np.arange(-half_width - sky_gap - sky_width, -half_width - sky_gap + 1),
                            np.arange(half_width + sky_gap, half_width + sky_gap + sky_width + 1)]).astype(np.float32)
    obj, in_o = _strip(img, zx, zy, g, s, t_obj)
    sky_v, in_s = _strip(img, zx, zy, g, s, t_sky)
    # Sky: the median across both bands, then a running median along the dispersion (a field
    # star in a sky band covers a few pixels along it and must not dent the spectrum).
    sky = _running_median(np.median(sky_v, axis=1), SKY_SMOOTH_PX)
    prof = obj - sky[:, None]
    flux = prof.sum(axis=1)
    valid = in_o.all(axis=1) & in_s.all(axis=1)
    # Width across: the second moment of the positive part of the profile.
    w = np.clip(prof, 0, None)
    tot = w.sum(axis=1)
    with np.errstate(invalid="ignore", divide="ignore"):
        mu = (w * t_obj).sum(axis=1) / tot
        var = (w * (t_obj[None, :] - mu[:, None]) ** 2).sum(axis=1) / tot
    noise = 1.4826 * np.median(np.abs(sky_v - sky[:, None]), axis=1) * math.sqrt(len(t_obj)) + 1e-6
    sigma = np.where(flux > 5 * noise, np.sqrt(np.clip(var, 0, None)), np.nan)
    return {"wl_nm": g.wl_of(s, binning), "flux": flux, "sky": sky, "valid": valid, "sigma": sigma,
            "snr": flux / noise, "s": s}


def cross_sigma(frame: np.ndarray, zx: float, zy: float, g: Grating, wl_nm: float | None = None, binning: int = 1,
                band_nm: float = 15.0, half_width: float = 12.0) -> tuple[float, float]:
    """The spectrum's width across the dispersion near wl_nm (the autofocus metric in spectrum
    mode): the FWHM of the profile across it (median over +-band_nm) as a sigma, px; and its S/N."""
    img = _mono(frame)
    wl = g.focus_nm if wl_nm is None else wl_nm
    s = np.arange(math.floor(float(g.s_of(wl - band_nm, binning))), math.ceil(float(g.s_of(wl + band_nm, binning))) + 1,
                  dtype=np.float32)
    t = np.arange(-half_width, half_width + 1, dtype=np.float32)
    v, inside = _strip(img, zx, zy, g, s, t)
    if not inside.any(axis=1).all():
        return float("nan"), 0.0
    # The median along the band, per offset across it (a hot pixel or a cosmic ray must not
    # widen the profile), times the number of samples.
    prof = np.median(v, axis=0) * len(s)
    edge = np.concatenate([prof[:3], prof[-3:]])
    bg = float(np.median(edge))
    p = prof - bg
    noise = 1.4826 * float(np.median(np.abs(edge - bg))) + 1e-6
    k = int(np.argmax(p))
    sig = fwhm_sigma(p, t)
    if not math.isfinite(sig):
        return float("nan"), 0.0
    snr = float(p[max(k - 3, 0):k + 4].sum()) / (noise * math.sqrt(7))
    return sig, snr


def fwhm_sigma(p: np.ndarray, t: np.ndarray) -> float:
    """A background-subtracted profile's full width at half maximum, interpolated at the two
    crossings (the wings, where the noise is, do not count), as a Gaussian sigma; NaN if the
    peak or a crossing is missing."""
    k = int(np.argmax(p))
    peak = float(p[k])
    if peak <= 0 or k == 0 or k == len(p) - 1:
        return float("nan")
    half = peak / 2
    i = k
    while i > 0 and p[i - 1] > half:
        i -= 1
    j = k
    while j < len(p) - 1 and p[j + 1] > half:
        j += 1
    if i == 0 or j == len(p) - 1:
        return float("nan")
    left = t[i - 1] + (half - p[i - 1]) / (p[i] - p[i - 1]) * (t[i] - t[i - 1])
    right = t[j] + (p[j] - half) / (p[j] - p[j + 1]) * (t[j + 1] - t[j])
    return float(right - left) / 2.3548


def find_angle(frame: np.ndarray, zx: float, zy: float, g: Grating, binning: int = 1, around: float | None = None,
               span_deg: float = 6.0) -> float | None:
    """The dispersion direction measured on the frame (deg): the direction from the zero order
    along which the light between 450 and 850 nm sums highest (rays 3 px wide), searched over
    the whole circle, or +-span_deg around `around`. None if no direction stands out. The
    target's own spectrum is the brightest line through its zero order; field stars'
    spectra are parallel to it but do not pass through it."""
    img = _mono(frame)
    s = np.arange(float(g.s_of(450, binning)), float(g.s_of(850, binning)), 1.0, dtype=np.float32)
    t = np.array([-1.0, 0.0, 1.0], np.float32)

    def score(angles):
        out = []
        for a in angles:
            v, inside = _strip(img, zx, zy, g, s, t, angle_deg=a)
            ok = inside.all(axis=1)
            out.append(float(v[ok].sum() / max(ok.sum(), 1)) if ok.sum() > 0.3 * len(s) else -np.inf)
        return np.array(out)

    if around is None:
        coarse = np.arange(0.0, 360.0, 1.0)
    else:
        coarse = np.arange(around - span_deg, around + span_deg + 1e-9, 0.5)
    sc = score(coarse)
    if not np.isfinite(sc).any():
        return None
    k = int(np.argmax(sc))
    fin = sc[np.isfinite(sc)]
    med, mad = float(np.median(fin)), 1.4826 * float(np.median(np.abs(fin - np.median(fin)))) + 1e-6
    if around is None and sc[k] < med + 6 * mad:
        return None
    fine = np.arange(coarse[k] - 1.0, coarse[k] + 1.0 + 1e-9, 0.1)
    sf = score(fine)
    j = int(np.argmax(sf))
    if 0 < j < len(sf) - 1 and np.isfinite(sf[j - 1:j + 2]).all():  # parabolic peak
        d = sf[j - 1] - 2 * sf[j] + sf[j + 1]
        off = 0.5 * (sf[j - 1] - sf[j + 1]) / d if d < 0 else 0.0
        return float((fine[j] + off * 0.1 + 180.0) % 360.0 - 180.0)
    return float((fine[j] + 180.0) % 360.0 - 180.0)


# -- simulation: what a star's or satellite's light looks like through the grating -------------
def _planck(wl_nm, t_k):
    wl = np.asarray(wl_nm, float) * 1e-9
    x = 0.0143877735 / (wl * t_k)
    return 1.0 / (wl ** 4 * np.expm1(x))  # photon flux per wavelength, arbitrary units


LINES_A = [(656.28, 0.55, 2.2), (486.13, 0.6, 2.6), (434.05, 0.55, 2.4), (410.17, 0.5, 2.2), (397.0, 0.45, 2.0)]
LINES_TELLURIC = [(760.5, 0.45, 2.5), (686.9, 0.25, 1.5), (934.0, 0.3, 6.0)]


def source_spectrum(wl_nm, kind: str = "star") -> np.ndarray:
    """Relative photon flux of a simulated source as the camera sees it (with the grating's
    first-order efficiency and the sensor's QE): an A0 star with Balmer absorption (stars),
    or sunlight (satellites), through the atmosphere's oxygen bands."""
    wl = np.asarray(wl_nm, float)
    base = _planck(wl, 9800.0 if kind == "star" else 5800.0)
    base = base / base.max()
    lines = (LINES_A if kind == "star" else []) + LINES_TELLURIC
    for c, depth, w in lines:
        base = base * (1 - depth * np.exp(-0.5 * ((wl - c) / w) ** 2))
    eff = 0.65 * np.exp(-0.5 * ((wl - 520) / 260) ** 2)           # first order, blazed near 500 nm
    qe = 0.8 * np.exp(-0.5 * ((wl - 520) / 220) ** 2) + 0.02       # an IMX533-like QE
    return base * eff * qe

# SPDX-License-Identifier: GPL-3.0-or-later
"""Is a NEO worth observing tonight from the site? The sky brightness where it is (the dark
sky plus moonlight), the faintest magnitude the C8 + ZWO can measure there at the object's
rate (Acquire's exposure model), and the object's predicted V against that limit over the
night's dark hours.

Moonlight: Krisciunas & Schaefer (1991, PASP 103, 1033), V band. The Moon's brightness from
its phase angle, scattered towards the object by Rayleigh and Mie terms of the angle between
them, dimmed by extinction along both lines of sight. The dark sky is the configured
sky_mag_arcsec2 (acquire). Good to a few tenths of a magnitude away from the Moon, worse within
~10 deg of it.

Limit: the magnitude where Acquire's series (exposure from the star-trail limit at the
object's rate, frames up to the series cap) reaches the target S/N, at that sky brightness,
minus extinction at the object's airmass (k = 0.2 mag/airmass, relative to the zenith, since
the zero point is a zenith one).

Twilight: the night runs from the end of evening civil twilight to the start of morning civil
twilight (Sun below -6 deg), so objects low in the dawn or dusk sky, near the Sun, where the
surveys rarely look, get a real verdict. The twilight sky adds to the dark sky and moonlight:
at the zenith, Patat et al. (2006, A&A 455, 385), V band, a fit for solar zenith distance
95-105 deg (11.8 mag/arcsec^2 at Sun -5 deg, 19.7 at -12; nothing below -18); away from the
zenith, brighter with airmass (a scattering column, (1 - 10^(-0.4 k X)) / (1 - 10^(-0.4 k)),
k = 0.4) and towards the Sun's azimuth (up to 0.8 mag at the horizon, as much fainter opposite).
An approximation good to about half a magnitude: enough to tell measurable from hopeless.

Verdict, from the best moment of the night: good (1 mag or more to spare), marginal (0-1),
too faint, or not up in the dark or twilight; and too uncertain when the object would be bright
enough but its 1-sigma position uncertainty then is larger than half the C8 field's short side
(Acquire points at one predicted position and does not search around it). The result also gives the Sun's elevation and
the object's solar elongation there, and flags low elongations (below LOW_ELONG_DEG), where
few surveys reach and follow-up is most needed."""
from __future__ import annotations

import math
from dataclasses import replace

import numpy as np

from . import acquire, astro, skyframe
from .config import AcquireSettings, Site

NS = 1_000_000_000
K_V = 0.2                 # V extinction, mag per airmass (a typical site)
DARK_SUN_DEG = -12.0      # astronomical "dark enough": nautical twilight and darker (labels)
TWILIGHT_SUN_DEG = -6.0   # the night's window: civil twilight's end (twilight sky added)
LOW_ELONG_DEG = 60.0      # solar elongation below which few surveys look
GOOD_MARGIN = 1.0         # mag below the limit for "good"
UNC_FIELD_FRACTION = 0.5  # "too uncertain": 1-sigma above this fraction of the field's short side


def airmass(el_rad) -> np.ndarray:
    """Kasten & Young (1989); large but finite at the horizon."""
    h = np.degrees(np.maximum(np.asarray(el_rad, float), 0.0))
    return 1.0 / (np.sin(np.radians(h)) + 0.50572 * (h + 6.07995) ** -1.6364)


def _nl(mag):  # surface brightness: V mag/arcsec^2 <-> nanolamberts (Garstang)
    return 34.08 * np.exp(20.7233 - 0.92104 * np.asarray(mag, float))


def _mag(nl):
    return (20.7233 - np.log(np.asarray(nl, float) / 34.08)) / 0.92104


def moon_sky_mag(dark_mag: float, obj_el, moon_el, moon_sep_rad, moon_phase_rad, k: float = K_V) -> np.ndarray:
    """Sky brightness (V mag/arcsec^2) where the object is: the dark sky plus moonlight
    (Krisciunas & Schaefer 1991). Angles in rad; phase angle 0 = full Moon."""
    alpha = np.degrees(np.abs(np.asarray(moon_phase_rad, float)))
    rho = np.degrees(np.asarray(moon_sep_rad, float))
    istar = 10 ** (-0.4 * (3.84 + 0.026 * alpha + 4e-9 * alpha ** 4))
    f = 10 ** 5.36 * (1.06 + np.cos(np.radians(rho)) ** 2) + 10 ** (6.15 - rho / 40)
    zm = np.pi / 2 - np.asarray(moon_el, float)
    zo = np.pi / 2 - np.maximum(np.asarray(obj_el, float), 0.0)
    xz = lambda z: (1 - 0.96 * np.sin(z) ** 2) ** -0.5  # noqa: E731 - KS91's airmass
    b_moon = f * istar * 10 ** (-0.4 * k * xz(zm)) * (1 - 10 ** (-0.4 * k * xz(zo)))
    b_moon = np.where(np.asarray(moon_el, float) > 0, b_moon, 0.0)
    return _mag(_nl(dark_mag) + b_moon)


def twilight_sky_mag(dark_mag, obj_az, obj_el, sun_az, sun_el) -> np.ndarray:
    """Sky brightness (V mag/arcsec^2) with the twilight added to dark_mag (scalar or array,
    e.g. the sky with moonlight). Angles in rad; see the module notes for the model."""
    h = np.degrees(np.asarray(sun_el, float))
    d = np.clip(-h - 5.0, 0.0, 13.0)  # solar zenith distance - 95 deg
    m_zen = 11.84 + 1.518 * d - 0.057 * d * d
    el = np.maximum(np.asarray(obj_el, float), np.radians(1.0))
    x = airmass(el)
    k = 0.4
    gain = (1 - 10 ** (-0.4 * k * x)) / (1 - 10 ** (-0.4 * k))
    daz = np.asarray(obj_az, float) - np.asarray(sun_az, float)
    dm_az = -0.8 * np.cos(daz) * np.cos(el)
    tw = _nl(m_zen + dm_az) * gain * np.clip((h + 18.0) / 3.0, 0.0, 1.0)  # fades out from -15 to -18 deg
    tw = np.where(h < -18.0, 0.0, np.where(h > -5.0, _nl(m_zen) * 1e3, tw))  # daylight: far too bright
    return _mag(_nl(dark_mag) + tw)


def solar_elongation(az, el, sun_az, sun_el) -> np.ndarray:
    """Angle (rad) between the object and the Sun on the sky."""
    u = astro.azel_to_enu(np.asarray(az, float), np.asarray(el, float))
    s = astro.azel_to_enu(np.asarray(sun_az, float), np.asarray(sun_el, float))
    return np.arccos(np.clip(np.sum(u * s, axis=-1), -1, 1))


def limit_table(rate_arcsec_min: float, pix_arcsec: float, color: bool, cfg: AcquireSettings,
                sky_grid=np.concatenate([np.arange(10.0, 15.0, 0.5), np.arange(15.0, 22.51, 0.25)])
                ) -> tuple[np.ndarray, np.ndarray]:
    """The limiting V (target S/N within the series cap) at the zenith for each sky brightness
    in sky_grid, at this rate: (sky_grid, limits), to interpolate."""
    out = []
    for sky in sky_grid:
        c = replace(cfg, sky_mag_arcsec2=float(sky))
        lo, hi = 8.0, 25.0
        for _ in range(22):
            mid = (lo + hi) / 2
            if acquire.plan_series(mid, rate_arcsec_min, pix_arcsec, c, color=color)["snr"] >= c.target_snr:
                lo = mid
            else:
                hi = mid
        out.append(lo)
    return np.asarray(sky_grid, float), np.asarray(out)


class Night:
    """Tonight at the site: sample times from now over the next hours while the Sun is below
    TWILIGHT_SUN_DEG (dark hours and the nautical/astronomical twilight at both ends), with the
    Sun's and Moon's positions and the Moon's phase there."""

    def __init__(self, site: Site, now_ns: int, hours: float = 18.0, step_s: float = 600.0):
        self.site = site
        t = now_ns + np.arange(0, int(hours * 3600 / step_s) + 1, dtype=np.int64) * int(step_s * NS)
        saz, sel, _ = skyframe.body_topocentric("sun", t, site)
        dark = sel < math.radians(TWILIGHT_SUN_DEG)
        # Tonight: the first dark stretch (from now if it is dark now).
        idx = np.nonzero(dark)[0]
        if len(idx):
            first = idx[0]
            end = first
            while end + 1 < len(t) and dark[end + 1]:
                end += 1
            keep = np.arange(first, end + 1)
        else:
            keep = np.array([], dtype=int)
        self.t = t[keep]
        if len(self.t):
            self.sun_el, self.sun_az = sel[keep], saz[keep]
            maz, mel, _ = skyframe.body_topocentric("moon", self.t, site)
            self.moon_az, self.moon_el = maz, mel
            gm, gs = skyframe.geocentric("moon", self.t), skyframe.geocentric("sun", self.t)
            cosel = np.sum(gm * gs, axis=-1) / (np.linalg.norm(gm, axis=-1) * np.linalg.norm(gs, axis=-1))
            self.moon_phase = np.pi - np.arccos(np.clip(cosel, -1, 1))  # phase angle ~ 180 deg - elongation
            self.moon_illum = (1 + np.cos(self.moon_phase)) / 2
            self._R = skyframe.frame_matrices(self.t, site)  # ICRS -> east/north/up, once per sample
        self.dark = len(self.t) > 0

    def azel_icrs(self, ra_rad: float, dec_rad: float) -> tuple[np.ndarray, np.ndarray]:
        """A fixed ICRS direction's az/el at each sample (geometric plus refraction): one
        matrix product per sample instead of ERFA's full chain (~0.7 ms each on a Pi)."""
        u = np.array([math.cos(dec_rad) * math.cos(ra_rad), math.cos(dec_rad) * math.sin(ra_rad), math.sin(dec_rad)])
        az, el = astro.enu_to_azel(self._R @ u)
        return az, skyframe.refract(el, self.site)

    def moon_sep(self, az, el) -> np.ndarray:
        u = astro.azel_to_enu(np.asarray(az, float), np.asarray(el, float))
        m = astro.azel_to_enu(self.moon_az, self.moon_el)
        return np.arccos(np.clip(np.sum(u * m, axis=-1), -1, 1))


def assess(night: Night, az, el, vmag, rate_arcsec_min: float, pix_arcsec: float, color: bool,
           cfg: AcquireSettings, mask_deg: float, table=None) -> dict:
    """Tonight for one object: az, el (rad) at night.t, vmag (scalar or per time; None: not
    known). The best moment (largest margin below the limit) and the verdict."""
    if not night.dark:
        return {"verdict": "no dark sky", "note": f"no night ahead (Sun below {TWILIGHT_SUN_DEG:g} deg)"}
    az, el = np.asarray(az, float), np.asarray(el, float)
    up = el >= math.radians(mask_deg)
    if not up.any():
        return {"verdict": "not up", "note": "not above the horizon mask in tonight's dark hours"}
    sep = night.moon_sep(az, el)
    sky = moon_sky_mag(cfg.sky_mag_arcsec2, el, night.moon_el, sep, night.moon_phase)
    sun_az = getattr(night, "sun_az", None)
    if sun_az is not None:
        sky = twilight_sky_mag(sky, az, el, sun_az, night.sun_el)
        elong = np.degrees(solar_elongation(az, el, sun_az, night.sun_el))
    else:
        elong = None
    grid, lims = table if table is not None else limit_table(rate_arcsec_min, pix_arcsec, color, cfg)
    limit = np.interp(sky, grid, lims) - K_V * (airmass(el) - 1)
    out = {"dark_start_ns": int(night.t[0]), "dark_end_ns": int(night.t[-1]),
           "moon_illum": round(float(np.mean(night.moon_illum)), 2)}
    i_up = np.nonzero(up)[0]
    if vmag is None:
        k = i_up[int(np.argmax(limit[i_up]))]
        out.update(verdict="no brightness", note="no V or H known", best_ns=int(night.t[k]), limit=round(float(limit[k]), 1))
    else:
        v = np.broadcast_to(np.asarray(vmag, float), el.shape)
        margin = limit - v
        k = i_up[int(np.argmax(margin[i_up]))]
        m = float(margin[k])
        ok = up & (margin >= 0)
        win = [int(night.t[ok].min()), int(night.t[ok].max())] if ok.any() else None
        out.update(verdict="good" if m >= GOOD_MARGIN else "marginal" if m >= 0 else "too faint",
                   best_ns=int(night.t[k]), v=round(float(v[k]), 1), limit=round(float(limit[k]), 1),
                   margin=round(m, 1), window=win)
    out.update(el_deg=round(math.degrees(float(el[k])), 0), sky_mag=round(float(sky[k]), 1),
               moon_sep_deg=round(math.degrees(float(sep[k])), 0), moon_el_deg=round(math.degrees(float(night.moon_el[k])), 0),
               moon_illum_best=round(float(night.moon_illum[k]), 2))
    if sun_az is not None:
        sun_k = math.degrees(float(night.sun_el[k]))
        out.update(sun_el_deg=round(sun_k, 0), twilight=sun_k > DARK_SUN_DEG, elong_deg=round(float(elong[k]), 0),
                   low_elong=bool(elong[k] < LOW_ELONG_DEG))
    return out


def apply_uncertainty(out: dict, unc_arcmin, field_arcmin) -> dict:
    """Downgrade a good or marginal verdict to "too uncertain" when the 1-sigma position
    uncertainty (arcmin, at the best moment) exceeds UNC_FIELD_FRACTION of the field's short
    side (arcmin). Records both either way when known."""
    if unc_arcmin is None or field_arcmin is None or not math.isfinite(float(unc_arcmin)):
        return out
    out["unc_arcmin"], out["field_arcmin"] = round(float(unc_arcmin), 1), round(float(field_arcmin), 1)
    if out.get("verdict") in ("good", "marginal") and unc_arcmin > UNC_FIELD_FRACTION * field_arcmin:
        out["verdict"] = "too uncertain"
    return out


def path_limits(site: Site, t_ns, az, el, rate_arcsec_min: float, pix_arcsec: float, color: bool,
                cfg: AcquireSettings) -> dict:
    """Per point of a sky path: the sky brightness there (with the Moon), the Moon's
    separation and illumination, and the limiting V (array per point)."""
    t = np.asarray(t_ns, dtype=np.int64)
    maz, mel, _ = skyframe.body_topocentric("moon", t, site)
    gm, gs = skyframe.geocentric("moon", t), skyframe.geocentric("sun", t)
    cosel = np.sum(gm * gs, axis=-1) / (np.linalg.norm(gm, axis=-1) * np.linalg.norm(gs, axis=-1))
    phase = np.pi - np.arccos(np.clip(cosel, -1, 1))
    u = astro.azel_to_enu(np.asarray(az, float), np.asarray(el, float))
    m = astro.azel_to_enu(maz, mel)
    sep = np.arccos(np.clip(np.sum(u * m, axis=-1), -1, 1))
    sky = moon_sky_mag(cfg.sky_mag_arcsec2, el, mel, sep, phase)
    saz, sel, _ = skyframe.body_topocentric("sun", t, site)
    sky = twilight_sky_mag(sky, az, el, saz, sel)
    grid, lims = limit_table(rate_arcsec_min, pix_arcsec, color, cfg)
    limit = np.interp(sky, grid, lims) - K_V * (airmass(el) - 1)
    return {"sky_mag": sky, "moon_sep_deg": np.degrees(sep), "moon_el_deg": np.degrees(mel),
            "moon_illum": (1 + np.cos(phase)) / 2, "limit": limit,
            "elong_deg": np.degrees(solar_elongation(az, el, saz, sel))}

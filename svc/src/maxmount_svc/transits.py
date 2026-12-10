# SPDX-License-Identifier: GPL-3.0-or-later
"""Exoplanet transits for the Transits screen: which transits tonight the C8 + ASI533MM can
observe from the site, and how well.

Sources (public lists, refreshed every transits.poll_s; nothing about the site goes out):

  ExoFOP TOIs   exofop.ipac.caltech.edu: TESS Objects of Interest. Listed: candidates (TFOPWG
                disposition PC or APC, or none yet and TESS's PC), with the TFOP SG1 priorities
                (SG1A, SG1B: 1 highest .. 5) as the priority.
  ExoClock      exoclock.space: known planets whose ephemerides need timing, with a priority
                (alert, high, medium, low) and the smallest telescope that can do each.
  NASA archive  exoplanetarchive.ipac.caltech.edu, pscomppars (TAP): every other transiting
                planet (practice targets, anything not on ExoClock's list).

Times: ephemerides are BJD_TDB. A transit's mid-time as UTC removes the Roemer delay along the
target's direction (the Earth's barycentric position, erfa.epv00) and TT - UTC (TDB = TT here,
within 2 ms). Its uncertainty at epoch n: sqrt(sigma_T0^2 + (n sigma_P)^2).

Window: ingress - baseline - sigma to egress + baseline + sigma, baseline = max(baseline_min_h,
duration / 2). Coverage on a 5-min grid where the Sun is below sun_max_deg and the target above
min_el_deg: full (the whole window), transit (all of ingress..egress with 30 min or more
outside), partial (a third of the transit or more, with 30 min or more outside), or none.

S/N of the depth: per frame, scintillation (Young's formula with Osborn et al. 2015's factor
1.5: 0.09 D^-2/3 X^1.75 exp(-h/8000) / sqrt(2 t), D in cm, h in m) and photon, sky (with the
Moon and twilight: neosky) and read noise in an aperture of radius 1.2 x the defocused FWHM,
times comparison_factor for the comparison stars; the exposure puts the star's peak pixel at
half the full well (min_exp_s..max_exp_s). Frames in and out of transit (weighted by their
noise) give the depth's white noise; red_noise_ppt is added in quadrature.

Verdict: good (S/N >= 10, full coverage, mid-time known to STALE_MIN), marginal (S/N >= 10 otherwise, or 5..10),
too shallow (< 5), not up (no coverage), aperture (ExoClock says it needs a larger telescope),
no magnitude. Flags: near the zenith (field rotation; the alt-az mount without a derotator),
a stale ephemeris (sigma over STALE_MIN), very bright (shortest exposure still saturates), Moon
close and bright.
"""
from __future__ import annotations

import csv
import io
import json
import logging
import math
import os
import re
import threading
import time
from pathlib import Path

import erfa
import numpy as np

from . import astro, neosky, skyframe
from .config import AcquireSettings, Site, TransitSettings

log = logging.getLogger(__name__)
NS = 1_000_000_000
DAY_NS = 86400 * NS
C_AU_DAY = 173.1446326846693
DEG = math.pi / 180

TOI_URL = "https://exofop.ipac.caltech.edu/tess/download_toi.php"
TOI_PARAMS = {"sort": "toi", "output": "csv"}
EXOCLOCK_URL = "https://www.exoclock.space/database/planets_json"
NASA_URL = "https://exoplanetarchive.ipac.caltech.edu/TAP/sync"
NASA_PARAMS = {"query": "select pl_name,hostname,ra,dec,sy_vmag,sy_tmag,pl_orbper,pl_orbpererr1,pl_tranmid,pl_tranmiderr1,"
                        "pl_trandur,pl_trandep,pl_ratror from pscomppars where tran_flag=1", "format": "csv"}

STEP_S = 300
STALE_MIN = 30.0   # a mid-time uncertainty (1 sigma) above this: at best marginal
VERDICTS = ("good", "marginal", "too shallow", "aperture", "no magnitude", "not up", "no dark sky")


def _f(v, default=None):
    try:
        x = float(v)
    except (TypeError, ValueError):
        return default
    return x if math.isfinite(x) else default


def _sexa(s: str, hours: bool) -> float | None:
    """'21:14:56.88' (hours) or '-55:52:18.71' to degrees; plain numbers pass through."""
    s = (s or "").strip()
    if not s:
        return None
    if ":" not in s:
        return _f(s)
    sign = -1.0 if s.startswith("-") else 1.0
    parts = [abs(float(p)) for p in s.lstrip("+-").split(":")]
    v = parts[0] + (parts[1] if len(parts) > 1 else 0) / 60 + (parts[2] if len(parts) > 2 else 0) / 3600
    return sign * v * (15.0 if hours else 1.0)


def norm_name(name: str) -> str:
    return re.sub(r"[^a-z0-9]", "", (name or "").lower())


# -- parsers: each returns targets as dicts ---------------------------------------------------------
def _target(**kw) -> dict:
    t = {"key": "", "name": "", "source": "", "priority": "", "rank": 0, "ra_deg": None, "dec_deg": None, "mag": None,
         "band": "", "t0_bjd": None, "t0_err_d": 0.0, "period_d": None, "period_err_d": 0.0, "duration_h": None,
         "depth_ppt": None, "info": {}, "links": []}
    t.update(kw)
    return t


def parse_toi(text: str) -> list[dict]:
    out = []
    for r in csv.DictReader(io.StringIO(text)):
        tfop, tess = (r.get("TFOPWG Disposition") or "").strip(), (r.get("TESS Disposition") or "").strip()
        if not (tfop in ("PC", "APC") or (not tfop and tess == "PC")):
            continue
        p, t0 = _f(r.get("Period (days)")), _f(r.get("Epoch (BJD)"))
        if not p or p <= 0 or not t0:
            continue
        sg = [int(x) for x in (r.get("SG1A", ""), r.get("SG1B", "")) if str(x).strip().isdigit()]
        best = min(sg) if sg else None
        toi = (r.get("TOI") or "").strip()
        out.append(_target(
            key=f"toi:{toi}", name=f"TOI-{toi}", source="TOI",
            priority=f"SG1 {best}" if best else "SG1 —", rank={1: 3, 2: 2, 3: 1}.get(best, 0),
            ra_deg=_sexa(r.get("RA", ""), True), dec_deg=_sexa(r.get("Dec", ""), False),
            mag=_f(r.get("TESS Mag")), band="T", t0_bjd=t0, t0_err_d=_f(r.get("Epoch (BJD) err"), 0.0) or 0.0,
            period_d=p, period_err_d=_f(r.get("Period (days) err"), 0.0) or 0.0, duration_h=_f(r.get("Duration (hours)")),
            depth_ppt=(_f(r.get("Depth (ppm)")) or 0) / 1000 or None,
            info={"tic": (r.get("TIC ID") or "").strip(), "tfopwg": tfop or "—", "tess_disp": tess,
                  "sg1a": r.get("SG1A", ""), "sg1b": r.get("SG1B", ""), "comments": (r.get("Comments") or "")[:200]},
            links=[["ExoFOP", f"https://exofop.ipac.caltech.edu/tess/target.php?id={(r.get('TIC ID') or '').strip()}"]]))
    return out


EXOCLOCK_RANK = {"alert": 3, "high": 2, "medium": 1, "low": 0}


def parse_exoclock(text: str) -> list[dict]:
    out = []
    for name, d in json.loads(text).items():
        p = _f(d.get("period_days")) or _f(d.get("ephem_period"))
        t0 = _f(d.get("t0_bjd_tdb")) or _f(d.get("ephem_mid_time"))
        if not p or not t0:
            continue
        mag, band = next(((m, b) for m, b in ((_f(d.get("r_mag")), "R"), (_f(d.get("v_mag")), "V"), (_f(d.get("gaia_g_mag")), "G")) if m), (None, ""))
        dep = _f(d.get("depth_r_mmag"))
        prio = str(d.get("priority") or "low")
        out.append(_target(
            key=f"exoclock:{name}", name=str(d.get("name") or name), source="ExoClock", priority=prio, rank=EXOCLOCK_RANK.get(prio, 0),
            ra_deg=_sexa(str(d.get("ra_j2000") or ""), True), dec_deg=_sexa(str(d.get("dec_j2000") or ""), False),
            mag=mag, band=band, t0_bjd=t0, t0_err_d=_f(d.get("t0_unc"), 0.0) or abs(_f(d.get("ephem_mid_time_e1"), 0.0) or 0.0),
            period_d=p, period_err_d=_f(d.get("period_unc"), 0.0) or abs(_f(d.get("ephem_period_e1"), 0.0) or 0.0),
            duration_h=_f(d.get("duration_hours")), depth_ppt=dep * 0.921 if dep else None,  # mmag -> ppt: 1 - 10^(-0.4 m)
            info={"min_aperture_in": _f(d.get("min_telescope_inches")), "star": d.get("star", ""),
                  "o_c_min": _f(d.get("current_oc_min")), "observations": d.get("total_observations")},
            links=[["ExoClock", "https://www.exoclock.space/database/planets/" + str(d.get("name") or name) + "/"]]))
    return out


def parse_nasa(text: str) -> list[dict]:
    out = []
    for r in csv.DictReader(io.StringIO(text)):
        p, t0 = _f(r.get("pl_orbper")), _f(r.get("pl_tranmid"))
        if not p or not t0:
            continue
        dep = _f(r.get("pl_trandep"))  # percent
        k = _f(r.get("pl_ratror"))
        depth = dep * 10 if dep else (k * k * 1000 if k else None)
        vm, tm = _f(r.get("sy_vmag")), _f(r.get("sy_tmag"))
        name = r.get("pl_name", "")
        out.append(_target(
            key=f"nasa:{norm_name(name)}", name=name, source="NASA", priority="known", rank=0,
            ra_deg=_f(r.get("ra")), dec_deg=_f(r.get("dec")), mag=vm or tm, band="V" if vm else "T",
            t0_bjd=t0, t0_err_d=abs(_f(r.get("pl_tranmiderr1"), 0.0) or 0.0), period_d=p,
            period_err_d=abs(_f(r.get("pl_orbpererr1"), 0.0) or 0.0), duration_h=_f(r.get("pl_trandur")), depth_ppt=depth,
            info={"host": r.get("hostname", "")},
            links=[["NASA", "https://exoplanetarchive.ipac.caltech.edu/overview/" + (r.get("hostname") or name).replace(" ", "%20")]]))
    return out


def merge(toi: list[dict], exoclock: list[dict], nasa: list[dict]) -> list[dict]:
    """All targets; a planet on ExoClock's list comes from there rather than the archive."""
    have = {norm_name(t["name"]) for t in exoclock}
    return toi + exoclock + [t for t in nasa if norm_name(t["name"]) not in have]


# -- time ---------------------------------------------------------------------------------------------
def bjd_to_utc_ns(bjd_tdb, ra_deg: float, dec_deg: float) -> np.ndarray:
    """BJD_TDB of an event at this ICRS direction -> UTC ns at the geocentre."""
    bjd = np.atleast_1d(np.asarray(bjd_tdb, float))
    ra, dec = math.radians(ra_deg), math.radians(dec_deg)
    n = np.array([math.cos(dec) * math.cos(ra), math.cos(dec) * math.sin(ra), math.sin(dec)])
    jd = bjd.copy()
    for _ in range(2):  # the Earth's position at the arrival time
        _pvh, pvb = erfa.epv00(2400000.5, jd - 2400000.5)
        jd = bjd - (pvb["p"] @ n) / C_AU_DAY
    # TDB ~ TT -> TAI -> UTC
    tai1, tai2 = erfa.tttai(np.full_like(jd, 2400000.5), jd - 2400000.5)
    u1, u2 = erfa.taiutc(tai1, tai2)
    days = (u1 - astro.UNIX_EPOCH_JD) + u2
    return np.round(days * DAY_NS).astype(np.int64)


def utc_ns_to_bjd(t_ns, ra_deg: float, dec_deg: float) -> np.ndarray:
    """The inverse of bjd_to_utc_ns (for tests and headers)."""
    t = np.atleast_1d(np.asarray(t_ns, dtype=np.int64))
    tt1, tt2 = astro.tt_jd(t)
    ra, dec = math.radians(ra_deg), math.radians(dec_deg)
    n = np.array([math.cos(dec) * math.cos(ra), math.cos(dec) * math.sin(ra), math.sin(dec)])
    _pvh, pvb = erfa.epv00(tt1, tt2)
    return tt1 + tt2 + (pvb["p"] @ n) / C_AU_DAY


# -- noise model -------------------------------------------------------------------------------------------
def scintillation(exp_s, airmass, cfg: TransitSettings, height_m: float) -> np.ndarray:
    """Fractional scintillation noise of one exposure (Young; Osborn's factor 1.5)."""
    return 1.5 * 0.09 * cfg.aperture_cm ** (-2 / 3) * np.asarray(airmass, float) ** 1.75 * math.exp(-height_m / 8000) / np.sqrt(2 * exp_s)


def exposure(mag: float, cfg: TransitSettings, acq: AcquireSettings, pix_arcsec: float) -> tuple[float, bool]:
    """(exposure s, saturates at the shortest): the peak pixel at half the full well."""
    flux = 10 ** (-0.4 * (mag + cfg.filter_loss_mag - acq.zp_mag))  # e-/s
    sig = cfg.defocus_fwhm_arcsec / 2.3548
    peak = flux * pix_arcsec ** 2 / (2 * math.pi * sig * sig)
    t = 0.5 * cfg.full_well_e / max(peak, 1e-9)
    return float(min(max(t, cfg.min_exp_s), cfg.max_exp_s)), t < cfg.min_exp_s


def frame_noise(mag: float, exp_s: float, airmass, sky_mag, cfg: TransitSettings, acq: AcquireSettings, pix_arcsec: float,
                height_m: float) -> np.ndarray:
    """Fractional noise of the target's relative flux in one frame (per sample)."""
    zp = acq.zp_mag - cfg.filter_loss_mag
    ext = neosky.K_V * (np.asarray(airmass, float) - 1)
    s = 10 ** (-0.4 * (mag + ext - zp)) * exp_s
    sky_px = 10 ** (-0.4 * (np.asarray(sky_mag, float) - zp)) * pix_arcsec ** 2 * exp_s
    npix = math.pi * (1.2 * cfg.defocus_fwhm_arcsec / pix_arcsec) ** 2
    phot = np.sqrt(s + npix * (sky_px + acq.read_noise_e ** 2)) / s
    return cfg.comparison_factor * np.sqrt(scintillation(exp_s, airmass, cfg, height_m) ** 2 + phot ** 2)


# -- tonight -----------------------------------------------------------------------------------------------
class Tonight:
    """Tonight at the site on a 5-minute grid: the Sun, the Moon, the frame matrices."""

    def __init__(self, site: Site, now_ns: int, cfg: TransitSettings, hours: float = 20.0):
        self.site, self.cfg = site, cfg
        self.night = neosky.Night(site, now_ns, hours=hours, step_s=STEP_S)
        n = self.night
        self.t = n.t
        self.ok_sun = n.sun_el < math.radians(cfg.sun_max_deg) if n.dark else np.zeros(0, bool)
        self.dark = bool(n.dark and self.ok_sun.any())
        if self.dark:
            d = np.flatnonzero(self.ok_sun)
            self.dark_start, self.dark_end = int(self.t[d[0]]), int(self.t[d[-1]])

    def altitudes(self, ra_deg, dec_deg) -> np.ndarray:
        """Observed elevation (rad) of many targets over the grid: (targets, times)."""
        el = skyframe.fixed_altitudes(self.night._R, ra_deg, dec_deg)
        return skyframe.refract(el, self.site)

    def azel(self, ra_deg: float, dec_deg: float):
        return self.night.azel_icrs(math.radians(ra_deg), math.radians(dec_deg))


def _coverage(ok: np.ndarray, t: np.ndarray, ing: int, egr: int, w0: int, w1: int) -> tuple[str, dict]:
    """Coverage of a transit from the grid samples t where ok (observable)."""
    step = STEP_S * NS
    def frac(a, b):
        need = max(1, int(round((b - a) / step)))
        have = int(np.count_nonzero(ok & (t >= a) & (t < b)))
        return min(have / need, 1.0), have
    f_in, n_in = frac(ing, egr)
    f_pre, n_pre = frac(w0, ing)
    f_post, n_post = frac(egr, w1)
    out_min = (n_pre + n_post) * STEP_S / 60
    if f_in >= 0.98 and f_pre >= 0.9 and f_post >= 0.9:
        cov = "full"
    elif f_in >= 0.98 and out_min >= 30:
        cov = "transit"
    elif f_in >= 1 / 3 and out_min >= 30:
        cov = "partial"
    else:
        cov = "none"
    return cov, {"in_frac": round(f_in, 2), "pre_frac": round(f_pre, 2), "post_frac": round(f_post, 2), "out_min": round(out_min)}


def plan_transits(targets: list[dict], tonight: Tonight, acq: AcquireSettings, pix_arcsec: float,
                  mask_deg: float | None = None) -> list[dict]:
    """Tonight's transits of the targets that are observable at all: one row per transit."""
    cfg, site = tonight.cfg, tonight.site
    if not tonight.dark:
        return []
    min_el = max(cfg.min_el_deg, mask_deg or 0.0)
    lat = site.latitude_deg
    cand = [x for x in targets if x["ra_deg"] is not None and x["dec_deg"] is not None and x["duration_h"] and x["period_d"]
            and (x["mag"] is None or x["mag"] <= cfg.mag_max) and 90 - abs(lat - x["dec_deg"]) >= min_el]
    if not cand:
        return []
    t = tonight.t
    el_all = tonight.altitudes([x["ra_deg"] for x in cand], [x["dec_deg"] for x in cand])
    up_all = (el_all >= math.radians(min_el)) & tonight.ok_sun[None, :]
    rows = []
    t_lo, t_hi = int(t[0]), int(t[-1])
    for i, x in enumerate(cand):
        if not up_all[i].any():
            continue
        p_ns = x["period_d"] * DAY_NS
        dur_ns = int(x["duration_h"] * 3600 * NS)
        base_ns = int(max(cfg.baseline_min_h, x["duration_h"] / 2) * 3600 * NS)
        # Epochs whose transit (with baseline) touches tonight's grid (in BJD; the UTC offset is < 10 min).
        mid0 = int(bjd_to_utc_ns(x["t0_bjd"], x["ra_deg"], x["dec_deg"])[0])
        n0 = math.ceil((t_lo - dur_ns / 2 - mid0) / p_ns)
        n1 = math.floor((t_hi + dur_ns / 2 - mid0) / p_ns)
        if n1 < n0 or n1 - n0 > 50:
            continue
        for n in range(n0, n1 + 1):
            mid = int(bjd_to_utc_ns(x["t0_bjd"] + n * x["period_d"], x["ra_deg"], x["dec_deg"])[0])
            sig_ns = int(math.sqrt(x["t0_err_d"] ** 2 + (n * x["period_err_d"]) ** 2) * DAY_NS)
            ing, egr = mid - dur_ns // 2, mid + dur_ns // 2
            w0, w1 = ing - base_ns - sig_ns, egr + base_ns + sig_ns
            cov, cinfo = _coverage(up_all[i], t, ing, egr, ing - base_ns, egr + base_ns)
            if cov == "none":
                continue
            rows.append(_assess(x, n, mid, sig_ns, ing, egr, w0, w1, cov, cinfo, tonight, acq, pix_arcsec, up_all[i]))
    return rows


def _assess(x, n, mid, sig_ns, ing, egr, w0, w1, cov, cinfo, tonight: Tonight, acq, pix_arcsec, ok) -> dict:
    cfg, site, night = tonight.cfg, tonight.site, tonight.night
    t = tonight.t
    sel = (t >= w0) & (t <= w1)
    az, el = tonight.azel(x["ra_deg"], x["dec_deg"])
    row = {"key": f"{x['key']}@{n}", "target": x["key"], "epoch": n, "name": x["name"], "source": x["source"],
           "priority": x["priority"], "rank": x["rank"], "mag": x["mag"], "band": x["band"], "depth_ppt": x["depth_ppt"],
           "duration_h": x["duration_h"], "period_d": x["period_d"], "ra_deg": x["ra_deg"], "dec_deg": x["dec_deg"],
           "mid_ns": mid, "ingress_ns": ing, "egress_ns": egr, "start_ns": w0, "end_ns": w1, "sigma_min": round(sig_ns / NS / 60, 1),
           "coverage": cov, **cinfo, "flags": [], "links": x["links"], "info": x["info"]}
    idx = lambda tt: int(np.clip(np.searchsorted(t, tt), 0, len(t) - 1))  # noqa: E731
    row["el_deg"] = [round(math.degrees(float(el[idx(tt)])), 0) for tt in (ing, mid, egr)]
    elw = el[sel & ok] if (sel & ok).any() else el[sel]
    max_el = math.degrees(float(elw.max())) if len(elw) else math.degrees(float(el[idx(mid)]))
    if max_el >= cfg.zenith_max_deg:
        row["flags"].append(f"passes {max_el:.0f}° high: field rotation too fast near the zenith")
    # field rotation: w cos(lat) cos(az) / cos(el), deg/h
    rot = 15.041 * math.cos(math.radians(site.latitude_deg)) * np.abs(np.cos(az[sel])) / np.maximum(np.cos(el[sel]), 1e-3)
    row["rotation_deg_h"] = round(float(rot.max()), 1) if len(rot) else None
    sep = night.moon_sep(az, el)
    k = idx(mid)
    row["moon_sep_deg"] = round(math.degrees(float(sep[k])))
    row["moon_illum"] = round(float(night.moon_illum[k]), 2)
    row["moon_up"] = bool(night.moon_el[k] > 0)
    if row["moon_up"] and row["moon_illum"] > 0.5 and row["moon_sep_deg"] < 30:
        row["flags"].append(f"Moon {row['moon_illum'] * 100:.0f}% lit, {row['moon_sep_deg']}° away")
    if row["sigma_min"] > STALE_MIN:
        row["flags"].append(f"ephemeris ±{row['sigma_min']:.0f} min: the window is widened by it (at best marginal)")
    aperture = x["info"].get("min_aperture_in")
    if x["mag"] is None or not x["depth_ppt"]:
        row.update(verdict="no magnitude" if x["mag"] is None else "no depth", snr=None)
        return row
    # The host's magnitude in the filter: R ~ V - 0.2, ~ T + 0.4 for a Sun-like star.
    mag = x["mag"] + {"V": -0.2, "T": 0.4, "G": -0.1}.get(x["band"], 0.0)
    exp_s, sat = exposure(mag, cfg, acq, pix_arcsec)
    cadence = exp_s + cfg.overhead_s
    sky = neosky.moon_sky_mag(acq.sky_mag_arcsec2, el, night.moon_el, sep, night.moon_phase)
    sky = neosky.twilight_sky_mag(sky, az, el, night.sun_az, night.sun_el)
    noise = frame_noise(mag, exp_s, neosky.airmass(el), sky, cfg, acq, pix_arcsec, site.height_m)
    w = (STEP_S / cadence) / noise ** 2  # frames per grid step, inverse variance
    inn = ok & (t >= ing) & (t < egr)
    out = ok & (((t >= w0) & (t < ing)) | ((t >= egr) & (t <= w1)))
    if not inn.any() or not out.any():
        row.update(verdict="not up", snr=None)
        return row
    white = math.sqrt(1 / w[inn].sum() + 1 / w[out].sum())
    sigma_depth = math.hypot(white, cfg.red_noise_ppt / 1000)
    snr = x["depth_ppt"] / 1000 / sigma_depth
    row.update(snr=round(snr, 1), exp_s=round(exp_s), noise_ppt=round(float(np.median(noise[inn])) * 1000, 2),
               noise_10min_ppt=round(float(np.median(noise[inn])) * 1000 / math.sqrt(600 / cadence), 2),
               sigma_depth_ppt=round(sigma_depth * 1000, 2), frames=int(round((w1 - w0) / NS / cadence)))
    if sat:
        row["flags"].append("very bright: saturates at the shortest exposure; defocus more")
    if aperture and aperture > cfg.aperture_in:
        verdict = "aperture"
        row["flags"].append(f"ExoClock: needs {aperture:g}″ or more")
    elif snr >= 10:
        verdict = "good" if cov == "full" and row["sigma_min"] <= STALE_MIN else "marginal"
    elif snr >= 5:
        verdict = "marginal"
    else:
        verdict = "too shallow"
    row["verdict"] = verdict
    return row


def detail(row: dict, tonight: Tonight, acq: AcquireSettings, pix_arcsec: float) -> dict:
    """A transit's curves over the night: elevation, the Sun, the per-frame noise."""
    night, cfg, site = tonight.night, tonight.cfg, tonight.site
    az, el = tonight.azel(row["ra_deg"], row["dec_deg"])
    sep = night.moon_sep(az, el)
    sky = neosky.moon_sky_mag(acq.sky_mag_arcsec2, el, night.moon_el, sep, night.moon_phase)
    sky = neosky.twilight_sky_mag(sky, az, el, night.sun_az, night.sun_el)
    out = {"t_ns": [int(x) for x in tonight.t], "el_deg": np.round(np.degrees(el), 1).tolist(),
           "az_deg": np.round(np.degrees(az) % 360, 1).tolist(), "sun_el_deg": np.round(np.degrees(night.sun_el), 1).tolist(),
           "moon_el_deg": np.round(np.degrees(night.moon_el), 1).tolist(), "sky_mag": np.round(sky, 2).tolist(),
           "dark_start_ns": tonight.dark_start, "dark_end_ns": tonight.dark_end, "min_el_deg": cfg.min_el_deg}
    if row.get("mag") is not None:
        mag = row["mag"] + {"V": -0.2, "T": 0.4, "G": -0.1}.get(row.get("band", ""), 0.0)
        exp_s, _ = exposure(mag, cfg, acq, pix_arcsec)
        noise = frame_noise(mag, exp_s, neosky.airmass(el), sky, cfg, acq, pix_arcsec, site.height_m)
        out["noise_ppt"] = np.round(noise * 1000, 2).tolist()
    return out


# -- feeds --------------------------------------------------------------------------------------------------
class TransitFeeds:
    """The three lists, refreshed in a background thread and cached on disk; a list that failed
    is tried again within the hour. fetch(url, params, timeout) -> text can be replaced (tests)."""

    # name: (url, params, parser, file type, timeout s); ExoClock builds its file on request (up to minutes)
    SOURCES = {"toi": (TOI_URL, TOI_PARAMS, parse_toi, "csv", 180), "exoclock": (EXOCLOCK_URL, None, parse_exoclock, "json", 600),
               "nasa": (NASA_URL, NASA_PARAMS, parse_nasa, "csv", 180)}

    def __init__(self, cfg: TransitSettings, fetch, cache_dir: Path | None = None):
        self.cfg, self.fetch = cfg, fetch
        base = Path(os.environ.get("XDG_CACHE_HOME") or Path.home() / ".cache")
        self.dir = Path(cache_dir) if cache_dir else base / "maxmount" / "transits"
        self.data: dict[str, list[dict]] = {k: [] for k in self.SOURCES}
        self.status: dict[str, dict] = {}
        self.version = 0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        for name, (_u, _p, parse, ext, _to) in self.SOURCES.items():
            path = self.dir / f"{name}.{ext}"
            if path.exists():
                try:
                    self.data[name] = parse(path.read_text())
                    self.status[name] = {"ok": True, "t": path.stat().st_mtime, "n": len(self.data[name]), "note": "cached"}
                except (ValueError, OSError) as e:
                    log.warning("transit cache %s unreadable: %s", path, e)

    def age_s(self) -> float:
        ts = [v.get("t", 0) for v in self.status.values() if v.get("ok")]
        return time.time() - min(ts) if len(ts) == len(self.SOURCES) else math.inf

    def refresh(self) -> None:
        for name, (url, params, parse, ext, timeout) in self.SOURCES.items():
            try:
                text = self.fetch(url, params, timeout)
                rows = parse(text)
                if not rows:
                    raise ValueError("no targets in the reply")
                self.dir.mkdir(parents=True, exist_ok=True)
                (self.dir / f"{name}.{ext}").write_text(text)
                with self._lock:
                    self.data[name] = rows
                    self.status[name] = {"ok": True, "t": time.time(), "n": len(rows), "note": "downloaded"}
                    self.version += 1
            except Exception as e:  # noqa: BLE001 - one failed list must not stop the others
                log.warning("transit list %s failed: %s", name, e)
                with self._lock:
                    old = self.status.get(name, {})
                    self.status[name] = {**old, "ok": False, "error": f"{type(e).__name__}: {e}"[:200]}

    def start(self) -> None:
        def loop():
            while not self._stop.is_set():
                if self.age_s() >= self.cfg.poll_s:
                    self.refresh()
                self._stop.wait(min(3600.0, max(60.0, self.cfg.poll_s / 4)))
        threading.Thread(target=loop, daemon=True, name="transit-lists").start()

    def stop(self) -> None:
        self._stop.set()

    def targets(self) -> list[dict]:
        with self._lock:
            return merge(self.data["toi"], self.data["exoclock"], self.data["nasa"])

    def feed_status(self) -> dict:
        with self._lock:
            return {k: dict(v) for k, v in self.status.items()}

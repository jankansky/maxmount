# SPDX-License-Identifier: GPL-3.0-or-later
"""Reduce a slitless spectrum session (specrec.py) to a 1D FITS spectrum for ARAS and AAVSO
AVSpec (`mount-svc spec-reduce`, the gateway's spec_reduce, the GUI's Spectra list).

  1. Calibration frames: the master dark recorded with the same exposure, gain, binning and
     format (nearest in time, within 5 degC; or none, said in the log), subtracted from each
     cut-out at its place on the sensor; a master flat (optional) divides.
  2. Frame selection: frames whose zero order is fainter than min_zero_flux x the median
     (cloud), that jumped more than max_jump_px from their neighbours (a tracking glitch), or
     have no zero order, are dropped.
  3. Dispersion direction: measured on the frames shifted onto one zero order and averaged
     (near the camera's live measurement, or over the whole circle without one).
     Rectify and stack: every frame is resampled along the dispersion and across it around its
     own zero order (that aligns them, sub-pixel), then the frames are combined per pixel with
     clip_sigma clipping (cosmic rays, satellites crossing the field).
  4. Extraction: the sum across +-half_width minus the sky (two bands beside the spectrum,
     smoothed along it), in ADU per second.
  5. Wavelength: the grating geometry, then refined with the lines found (Balmer, the oxygen
     A band; absorption or emission): an offset, and a scale with three lines or more over
     150 nm; the residual rms is reported.
  6. Instrument response: with a standard star's session (an A or late-B dwarf observed the
     same night, near the object's airmass), response = its counts / a blackbody of its
     temperature (from its B-V in the catalogue, or A0 V's 9700 K), lines and telluric bands
     masked and smoothed; the object is divided by it and corrected for the difference in
     airmass with a mean extinction curve (Rayleigh + aerosol, for the site's height).
     Without a standard the spectrum stays in ADU/s and says so (BUNIT).
  7. Output in <session>/reduced/: the spectrum on a linear wavelength grid in Angstrom
     (CRVAL1, CDELT1), relative flux 1 at normalize_nm, named _object_yyyymmdd_fff_observer.fit
     as ARAS asks, with the BeSS keywords ARAS and AVSpec read (OBJNAME, DATE-OBS, MID-HJD,
     EXPTIME, BSS_INST, BSS_SITE, BSS_RA/DEC, BSS_ITRP...); a CSV; reduction.json (frames
     used and why others were not, the dark, the lines and the response used). With an AAVSO
     obscode also _..._avspec.fits for AVSpec (technical guide v1.4): OBSERVER = the obscode
     (ARAS wants the name there), JD = mid-exposure, AAV_INST / AAV_SITE = the equipment and
     site nicknames of the AAVSO profile. OBJNAME must be a name VSX knows.
     time_bin_s > 0 also writes one spectrum per time bin (satellites, variable objects).

Telluric bands are left in (BSS_TELL = 'None') and marked in the GUI. Nothing is uploaded.
"""
from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from . import fitsio, slitless

NS = 1_000_000_000
AU_M = 149_597_870_700.0
C_M_S = 299_792_458.0

# Lines used for the wavelength refinement (air, nm): Balmer and the oxygen bands.
REF_LINES = [("H-alpha", 656.28), ("H-beta", 486.13), ("H-gamma", 434.05), ("H-delta", 410.17), ("O2 A", 760.5),
             ("O2 B", 686.9)]
# Masked when fitting the response: stellar lines and telluric bands (nm).
RESPONSE_MASK = [(645, 668), (476, 496), (426, 442), (403, 417), (390, 400), (684, 694), (715, 735), (755, 772),
                 (810, 840), (890, 990)]


@dataclass
class Options:
    dark: str = "auto"          # auto | none | a session directory
    flat: str = "none"          # none | auto | a session directory
    standard: str = ""          # a standard star's session directory ("" none)
    standard_teff_k: float = 0  # 0: from its B-V in the catalogue (else A0 V)
    time_bin_s: float = 0.0


def airmass(el_deg: float) -> float:
    """Kasten & Young (1989)."""
    el = max(el_deg, 1.0)
    return 1.0 / (math.sin(math.radians(el)) + 0.50572 * (el + 6.07995) ** -1.6364)


def extinction(wl_nm, height_m: float = 0.0) -> np.ndarray:
    """A mean extinction curve, mag per airmass: Rayleigh scattering for the site's height
    plus a typical aerosol term (0.05 mag at 550 nm)."""
    um = np.asarray(wl_nm, float) / 1000
    return 0.0088 * um ** -4.05 * math.exp(-height_m / 8000) + 0.05 * (um / 0.55) ** -1.3


# Main-sequence B-V -> Teff (Pecaut & Mamajek 2013): B8 V ... K0 V.
_BV = [-0.11, -0.07, 0.00, 0.04, 0.07, 0.15, 0.30, 0.44, 0.59, 0.65, 0.82]
_TEFF = [12500, 10700, 9700, 9300, 8800, 8100, 7200, 6500, 5900, 5770, 5280]


def teff_from_bv(bv: float) -> float:
    """A dwarf's effective temperature from its B-V (Pecaut & Mamajek 2013, interpolated)."""
    return float(np.interp(bv, _BV, _TEFF))


def planck_flambda(wl_nm, t_k: float) -> np.ndarray:
    wl = np.asarray(wl_nm, float) * 1e-9
    return 1.0 / (wl ** 5 * np.expm1(0.0143877735 / (wl * t_k)))


def _running_median(v, n):
    return slitless._running_median(np.asarray(v, np.float64), n)


# -- loading -----------------------------------------------------------------------------------------
def load_session(d: Path) -> tuple[dict, list[dict]]:
    meta = json.loads((d / "session.json").read_text())
    rows = [json.loads(line) for line in (d / "frames.jsonl").read_text().splitlines() if line.strip()]
    return meta, rows


def _sessions(base: Path) -> list[tuple[Path, dict]]:
    out = []
    for p in sorted(base.iterdir()) if base.exists() else []:
        try:
            out.append((p, json.loads((p / "session.json").read_text())))
        except (OSError, ValueError):
            pass
    return out


def find_master(session_dir: Path, meta: dict, kind: str = "dark") -> Path | None:
    """The master dark (or flat) that matches: same exposure (darks), gain, binning and format,
    within 5 degC, nearest in time."""
    best, best_dt = None, None
    for p, m in _sessions(session_dir.parent):
        if m.get("kind") != kind or not (p / "master.fits").exists():
            continue
        if m.get("bin") != meta.get("bin") or m.get("image_type") != meta.get("image_type") or m.get("gain") != meta.get("gain"):
            continue
        if kind == "dark" and abs(float(m.get("exposure_s", 0)) - float(meta.get("exposure_s", 0))) > 0.01 * float(meta.get("exposure_s", 1)):
            continue
        t1, t2 = m.get("temperature_c"), meta.get("temperature_c")
        if t1 is not None and t2 is not None and abs(t1 - t2) > 5:
            continue
        dt = abs(int(m.get("start_ns", 0)) - int(meta.get("start_ns", 0)))
        if best_dt is None or dt < best_dt:
            best, best_dt = p, dt
    return best


class _Cubes:
    def __init__(self, d: Path):
        self.d, self.cache = d, {}

    def frame(self, row) -> np.ndarray:
        f = row["file"]
        if f not in self.cache:
            self.cache.clear()
            self.cache[f] = fitsio.read(self.d / f)[0]
        return self.cache[f][row["k"]]


def _master(path: Path | None):
    if path is None:
        return None, None
    data, hdr = fitsio.read(path / "master.fits")
    return data, (int(hdr.get("XORGSUBF", 0)), int(hdr.get("YORGSUBF", 0)))


def _sub(master, origin, box, shape):
    """The master's pixels under a cut-out (box: its origin on the sensor, binned px)."""
    x0, y0 = box[0] - origin[0], box[1] - origin[1]
    h, w = shape
    if x0 < 0 or y0 < 0 or y0 + h > master.shape[0] or x0 + w > master.shape[1]:
        return None
    return master[y0:y0 + h, x0:x0 + w]


# -- the reduction ------------------------------------------------------------------------------------
def select_frames(rows: list[dict], min_flux: float, max_jump: float) -> tuple[list[dict], dict]:
    why = {"no zero order": 0, "faint zero order (cloud?)": 0, "jumped (tracking)": 0}
    rows = [r for r in rows if "file" in r]
    ok = []
    fl = np.array([r["zero_flux"] if r.get("zero_flux") is not None else np.nan for r in rows], float)
    med = float(np.nanmedian(fl)) if np.isfinite(fl).any() else float("nan")
    pos = np.array([[r["box"][0] + r["zero"][0], r["box"][1] + r["zero"][1]] for r in rows], float) if rows else np.zeros((0, 2))
    for i, r in enumerate(rows):
        if r.get("zero") is None:
            why["no zero order"] += 1
            continue
        if math.isfinite(med) and math.isfinite(fl[i]) and fl[i] < min_flux * med:
            why["faint zero order (cloud?)"] += 1
            continue
        lo, hi = max(i - 5, 0), min(i + 6, len(rows))
        ref = np.median(pos[lo:hi], axis=0)
        if float(np.hypot(*(pos[i] - ref))) > max_jump:
            why["jumped (tracking)"] += 1
            continue
        ok.append(r)
    return ok, why


def stack(session: Path, meta: dict, rows: list[dict], g: slitless.Grating, b: int, dark, dark_origin, flat, flat_origin,
          half: float, clip: float) -> dict:
    """Rectified, aligned, clipped mean strip (n_s x n_t, ADU per frame) and the grids."""
    cubes = _Cubes(session)
    s0, s1 = float(g.s_of(g.wl_min_nm, b)), float(g.s_of(g.wl_max_nm, b))
    s = np.arange(math.floor(s0), math.ceil(s1) + 1, dtype=np.float32)
    tmax = half + 4 + 8
    t = np.arange(-tmax, tmax + 1, dtype=np.float32)
    strips, used_dark, used_flat = [], 0, 0
    for r in rows:
        img = cubes.frame(r).astype(np.float32)
        if dark is not None:
            sub = _sub(dark, dark_origin, r["box"], img.shape)
            if sub is not None:
                img = img - sub
                used_dark += 1
        if flat is not None:
            sub = _sub(flat, flat_origin, r["box"], img.shape)
            if sub is not None:
                img = img / np.clip(sub, 0.2, 5)
                used_flat += 1
        v, inside = slitless._strip(img, r["zero"][0], r["zero"][1], g, s, t)
        v = np.where(inside, v, np.nan)
        strips.append(v.astype(np.float32))
    a = np.stack(strips)
    if len(strips) >= 5:
        med = np.nanmedian(a, axis=0)
        mad = 1.4826 * np.nanmedian(np.abs(a - med), axis=0) + 1e-3
        bad = np.abs(a - med) > clip * mad
        clipped = int(bad.sum())
        a = np.where(bad, np.nan, a)
    else:
        clipped = 0
    with np.errstate(invalid="ignore"):
        mean = np.nanmean(a, axis=0)
        n_ok = np.sum(np.isfinite(a), axis=0)
    return {"strip": mean, "n": n_ok, "s": s, "t": t, "clipped": clipped, "frames": len(strips),
            "dark_frames": used_dark, "flat_frames": used_flat}


def extract_strip(st: dict, half: float) -> dict:
    strip, t = st["strip"], st["t"]
    obj = np.abs(t) <= half
    sky_rows = (np.abs(t) >= half + 4) & (np.abs(t) <= half + 12)
    sky = _running_median(np.nanmedian(strip[:, sky_rows], axis=1), slitless.SKY_SMOOTH_PX)
    prof = strip[:, obj] - sky[:, None]
    flux = np.nansum(prof, axis=1)
    valid = np.isfinite(strip[:, obj]).all(axis=1) & np.isfinite(strip[:, sky_rows]).any(axis=1)
    resid = strip[:, sky_rows] - sky[:, None]
    noise_px = 1.4826 * np.nanmedian(np.abs(resid - np.nanmedian(resid)), axis=1)
    nfr = np.maximum(np.nanmedian(st["n"], axis=1), 1)
    err = np.sqrt(np.clip(flux, 0, None) / nfr + obj.sum() * noise_px ** 2)
    # Width across the spectrum (the resolution estimate): the FWHM of the profile across it,
    # summed along the spectrum, over the object and sky rows.
    rows = np.abs(t) <= half + 12
    full = strip[:, rows] - sky[:, None]
    p = np.nansum(np.where(valid[:, None], full, 0), axis=0)
    sig = slitless.fwhm_sigma(p, t[rows])
    return {"flux": np.where(valid, flux, np.nan), "err": err, "sky": sky, "valid": valid, "sigma_px": sig}


def refine_wavelength(wl: np.ndarray, flux: np.ndarray) -> dict:
    """Lines found near their geometric places -> lambda_true = wl + a + b (wl - 600)."""
    ok = np.isfinite(flux)
    if ok.sum() < 100:
        return {"a": 0.0, "b": 0.0, "lines": [], "rms_nm": float("nan")}
    f = np.where(ok, flux, np.interp(wl, wl[ok], flux[ok]))
    cont = _running_median(f, 81)
    r = f / np.where(np.abs(cont) > 1e-9, cont, np.nan) - 1
    # Lines are ~5 px wide at R ~ 250: a 3 px running mean lowers the noise, not the lines.
    r = np.convolve(np.nan_to_num(r), np.ones(3) / 3, mode="same")
    mask = np.ones(len(wl), bool)
    for _, c in REF_LINES:
        mask &= np.abs(wl - c) > 8
    noise = 1.4826 * float(np.nanmedian(np.abs(r[mask] - np.nanmedian(r[mask])))) + 1e-6
    found = []
    for name, c in REF_LINES:
        win = (wl > c - 7) & (wl < c + 7) & np.isfinite(r)
        if win.sum() < 7:
            continue
        idx = np.nonzero(win)[0]
        k = idx[int(np.argmax(np.abs(r[idx])))]
        depth = float(r[k])
        if abs(depth) < max(4 * noise, 0.04) or k <= idx[0] + 1 or k >= idx[-1] - 1:
            continue
        y0, y1, y2 = r[k - 1], r[k], r[k + 1]
        dd = y0 - 2 * y1 + y2
        off = 0.5 * (y0 - y2) / dd if dd != 0 else 0.0
        x = float(np.interp(k + np.clip(off, -1, 1), np.arange(len(wl)), wl))
        found.append({"line": name, "rest_nm": c, "measured_nm": x, "depth": depth, "kind": "absorption" if depth < 0 else "emission"})
    a = b = 0.0
    for _ in range(2):
        if not found:
            break
        x = np.array([L["measured_nm"] for L in found])
        y = np.array([L["rest_nm"] for L in found])
        if len(found) >= 3 and np.ptp(x) >= 150:
            b, a = (float(v) for v in np.polyfit(x - 600, y - x, 1))
        else:
            a, b = float(np.median(y - x)), 0.0
        res = y - (x + a + b * (x - 600))
        keep = np.abs(res) < max(2.0, 3 * float(np.std(res)) if len(res) > 2 else 2.0)
        if keep.all():
            break
        found = [L for L, k in zip(found, keep) if k]
    for L in found:
        L["fitted_nm"] = L["measured_nm"] + a + b * (L["measured_nm"] - 600)
    rms = float(np.sqrt(np.mean([(L["fitted_nm"] - L["rest_nm"]) ** 2 for L in found]))) if found else float("nan")
    return {"a": a, "b": b, "lines": found, "rms_nm": rms}


def _response(wl_std, counts_std, teff_k: float) -> np.ndarray:
    """Smoothed counts / reference F_lambda over the unmasked wavelengths (a polynomial in
    wavelength), evaluated on wl_std."""
    ref = planck_flambda(wl_std, teff_k)
    ratio = counts_std / ref
    m = np.isfinite(ratio) & (ratio > 0)
    for lo, hi in RESPONSE_MASK:
        m &= (wl_std < lo) | (wl_std > hi)
    if m.sum() < 50:
        raise ValueError("too little of the standard's spectrum to fit a response")
    x = (wl_std - 650) / 300
    lr = np.log(ratio[m])
    lr = _running_median(lr, 31)
    coef = np.polyfit(x[m], lr, 7)
    return np.exp(np.polyval(coef, x))


def _teff_for(name: str, given: float) -> tuple[float, str]:
    if given > 0:
        return given, f"{given:.0f} K (given)"
    try:
        import re

        from . import skycat

        st = skycat.stars()
        m = re.match(r"\s*HIP\s*(\d+)", name or "", re.I)
        hip = int(m.group(1)) if m else next((h["hip"] for h in skycat.find(name, limit=3) if h.get("kind") == "star" and h.get("hip")), 0)
        idx = np.nonzero(st.hip == hip)[0] if hip else []
        if len(idx):
            bv = float(st.bv[idx[0]])
            if math.isfinite(bv):
                return teff_from_bv(bv), f"{teff_from_bv(bv):.0f} K from B-V {bv:+.2f}"
    except Exception:  # noqa: BLE001
        pass
    return 9700.0, "9700 K (A0 V assumed: the star's B-V was not found)"


def _hjd(jd_mid: float, ra: float, dec: float) -> float:
    import erfa

    pvh, _pvb = erfa.epv00(2400000.5, jd_mid - 2400000.5)
    u = np.array([math.cos(dec) * math.cos(ra), math.cos(dec) * math.sin(ra), math.sin(dec)])
    return jd_mid + float(np.dot(pvh[0], u)) * AU_M / C_M_S / 86400


def _jd(t_ns: int) -> float:
    return 2440587.5 + t_ns / NS / 86400


def _radec(meta: dict, t_ns: int, el: float, az: float):
    site = meta.get("site")
    if not site or not math.isfinite(el):
        return None
    from .config import Site
    from .widefield import icrs_of

    st = Site(site["lat_deg"], site["lon_deg"], site.get("height_m", 0.0))
    return icrs_of(st, int(t_ns), math.radians(az), math.radians(el))


def measure_angle(session: Path, rows: list[dict], g: slitless.Grating, b: int, measured: bool) -> float:
    """The dispersion direction from up to 40 frames shifted onto the first one's zero order
    (whole pixels) and averaged: the live measurement if the camera had one (searched near
    it), else over the whole circle."""
    cubes = _Cubes(session)
    ref = rows[0]
    acc, n = None, 0
    step = max(1, len(rows) // 40)
    for r in rows[::step]:
        img = cubes.frame(r).astype(np.float32)
        if acc is None:
            acc = np.zeros_like(img)
        if img.shape != acc.shape:
            continue
        dx = int(round(ref["zero"][0] - r["zero"][0] + ref["box"][0] - r["box"][0]))
        dy = int(round(ref["zero"][1] - r["zero"][1] + ref["box"][1] - r["box"][1]))
        acc += np.roll(np.roll(img, dy, axis=0), dx, axis=1)
        n += 1
    a = slitless.find_angle(acc / max(n, 1), ref["zero"][0], ref["zero"][1], g, b, around=g.angle_deg if measured else None)
    return g.angle_deg if a is None else a


def reduce_core(session: Path, meta: dict, rows: list[dict], opts: Options, cfg, dark_path, flat_path) -> dict:
    """Stack, extract and calibrate the wavelengths of the given frames (counts per second)."""
    gm = meta["grating"]
    b = int(meta.get("bin", 1))
    g = slitless.Grating(gm["lines_per_mm"], gm["distance_mm"], gm["angle_deg"], gm["pixel_um"], gm["wl_min_nm"], gm["wl_max_nm"],
                         gm.get("focus_nm", 650))
    angle = measure_angle(session, rows, g, b, bool(gm.get("angle_measured")))
    g = slitless.Grating(g.lines_per_mm, g.distance_mm, angle, g.pixel_um, g.wl_min_nm, g.wl_max_nm, g.focus_nm)
    dark, dark_o = _master(dark_path)
    flat, flat_o = _master(flat_path)
    if flat is not None:
        if dark is not None and dark.shape == flat.shape:
            flat = flat - dark  # a flat's own dark is assumed to match well enough for a ratio
        flat = flat / max(float(np.nanmedian(flat)), 1e-6)
    st = stack(session, meta, rows, g, b, dark, dark_o, flat, flat_o, cfg.half_width_px, cfg.clip_sigma)
    ex = extract_strip(st, cfg.half_width_px)
    exp_s = float(meta.get("exposure_s") or 1.0)
    counts = ex["flux"] / exp_s
    wl_geom = g.wl_of(st["s"], b)
    cal = refine_wavelength(wl_geom, counts)
    wl = wl_geom + cal["a"] + cal["b"] * (wl_geom - 600)
    nm_px = float(np.median(np.diff(wl)))
    fwhm_nm = 2.355 * ex["sigma_px"] * nm_px if math.isfinite(ex["sigma_px"]) else float("nan")
    return {"wl": wl, "counts": counts, "err": ex["err"] / exp_s, "sky": ex["sky"] / exp_s, "valid": ex["valid"],
            "stack": {k: st[k] for k in ("frames", "clipped", "dark_frames", "flat_frames")}, "wavecal": cal,
            "nm_per_px": nm_px, "resolution": 650.0 / fwhm_nm if fwhm_nm and math.isfinite(fwhm_nm) else float("nan"),
            "sigma_px": ex["sigma_px"], "angle_deg": angle}


def _pointing(meta: dict, frac: float) -> tuple[float, float]:
    a, e = meta.get("mount") or {}, meta.get("mount_end") or {}
    if not a:
        return float("nan"), float("nan")
    el0, az0 = float(a.get("el_deg", float("nan"))), float(a.get("az_deg", float("nan")))
    if not e:
        return el0, az0
    el1, az1 = float(e["el_deg"]), float(e["az_deg"])
    daz = (az1 - az0 + 180) % 360 - 180
    return el0 + frac * (el1 - el0), (az0 + frac * daz) % 360


def reduce_session(session: str | Path, opts: Options | None = None, settings=None) -> dict:
    """Reduce a session (object or standard) and write <session>/reduced/. Returns the summary
    (also reduction.json)."""
    from .config import SpectraSettings

    opts = opts or Options()
    cfg = settings.spectra if settings is not None else SpectraSettings()
    session = Path(session)
    meta, rows_all = load_session(session)
    if meta.get("kind") not in ("object", "standard"):
        raise ValueError(f"{session.name} is a {meta.get('kind')} session, not a spectrum")
    if "grating" not in meta:
        raise ValueError("the session has no grating geometry")
    rows, why = select_frames(rows_all, cfg.min_zero_flux, cfg.max_jump_px)
    if len(rows) < 1:
        raise ValueError(f"no usable frames ({len(rows_all)} recorded: {why})")
    dark_path = find_master(session, meta, "dark") if opts.dark == "auto" else (None if opts.dark in ("", "none") else Path(opts.dark))
    flat_path = find_master(session, meta, "flat") if opts.flat == "auto" else (None if opts.flat in ("", "none") else Path(opts.flat))
    core = reduce_core(session, meta, rows, opts, cfg, dark_path, flat_path)
    t0, t1 = int(rows[0]["t_mid_ns"]), int(rows[-1]["t_mid_ns"])
    exp_s = float(meta.get("exposure_s") or 0)
    t_mid = (t0 + t1) // 2
    el, az = _pointing(meta, 0.5)
    x_obj = airmass(el) if math.isfinite(el) else float("nan")
    site = meta.get("site") or {}
    out = {"session": str(session), "target": meta.get("target", ""), "kind": meta["kind"], "frames_recorded": len(rows_all),
           "frames_used": len(rows), "rejected": why, "dark": str(dark_path) if dark_path else None,
           "flat": str(flat_path) if flat_path else None, "t_start_ns": t0 - int(exp_s * NS / 2), "t_end_ns": t1 + int(exp_s * NS / 2),
           "exposure_total_s": len(rows) * exp_s, "airmass": x_obj, "el_deg": el, **{k: core[k] for k in ("stack", "wavecal", "nm_per_px",
                                                                                                    "resolution", "sigma_px", "angle_deg")}}
    wl, counts = core["wl"], core["counts"]
    flux, unit, resp_note = counts.copy(), "ADU/s", "none (instrument response not removed)"
    if opts.standard:
        std_dir = Path(opts.standard)
        smeta, srows_all = load_session(std_dir)
        srows, _ = select_frames(srows_all, cfg.min_zero_flux, cfg.max_jump_px)
        sdark = find_master(std_dir, smeta, "dark") if opts.dark == "auto" else dark_path
        sc = reduce_core(std_dir, smeta, srows, opts, cfg, sdark, flat_path)
        teff, tnote = _teff_for(smeta.get("target", ""), opts.standard_teff_k)
        sel, _ = _pointing(smeta, 0.5)
        x_std = airmass(sel) if math.isfinite(sel) else x_obj
        resp = _response(sc["wl"], sc["counts"], teff)
        resp_on = np.interp(wl, sc["wl"], resp, left=np.nan, right=np.nan)
        k = extinction(wl, float(site.get("height_m", 0.0)))
        dx = (x_obj - x_std) if math.isfinite(x_obj) and math.isfinite(x_std) else 0.0
        flux = counts / resp_on * 10 ** (0.4 * k * dx)
        unit = "Relative flux"
        am = f"X {x_std:.2f} vs {x_obj:.2f}" if math.isfinite(x_std) and math.isfinite(x_obj) else "airmass unknown"
        resp_note = f"{smeta.get('target', 'standard')}, {tnote.split(' from')[0].split(' (')[0]}, {am}"
        out["standard"] = {"session": str(std_dir), "target": smeta.get("target"), "teff": tnote, "airmass": x_std,
                           "frames_used": len(srows), "wavecal_rms_nm": sc["wavecal"]["rms_nm"]}
    norm = np.nanmedian(flux[(wl > cfg.normalize_nm - 10) & (wl < cfg.normalize_nm + 10)])
    if unit == "Relative flux" and np.isfinite(norm) and norm != 0:
        flux = flux / norm
    out["response"] = resp_note
    out["unit"] = unit
    out["warnings"] = []
    # OBJNAME: VSX's name. Resolved when the integration started; again here if VSX could
    # not be reached then (or for sessions recorded before).
    vinfo = meta.get("vsx") or {"status": "not checked"}
    if vinfo.get("status") != "found" and cfg.vsx_lookup:
        from . import vsx

        rd = _radec(meta, t_mid, el, az)
        vinfo = vsx.resolve(meta.get("target_given") or meta.get("target", ""),
                            math.degrees(rd[0]) if rd else None, math.degrees(rd[1]) if rd else None)
    out["vsx"] = vinfo
    if vinfo.get("status") == "found":
        out["target"] = vinfo["name"]
    else:
        out["warnings"].append(f"'{out['target']}' is not a VSX name ({vinfo.get('status')}): AVSpec will reject OBJNAME "
                               "(name the integration as VSX does)")
    if not dark_path:
        out["warnings"].append("no matching dark: AVSpec requires dark-subtracted spectra (take darks at this exposure, gain and format)")
    if not opts.standard:
        out["warnings"].append("no standard star: flux in ADU/s (the instrument response is not removed)")
    out["files"] = _write_outputs(session, meta, out, wl, flux, settings, t_mid, el, az, suffix="")
    out["spectrum"] = {"wl": [round(float(v), 2) for v in wl], "flux": [None if not np.isfinite(v) else round(float(v), 5) for v in flux]}
    if opts.time_bin_s > 0 and len(rows) > 1:
        out["time_bins"] = []
        span = (t1 - t0) / NS
        nb = max(1, int(math.ceil(span / opts.time_bin_s)))
        for i in range(nb):
            lo, hi = t0 + int(i * opts.time_bin_s * NS), t0 + int((i + 1) * opts.time_bin_s * NS)
            sub = [r for r in rows if lo <= int(r["t_mid_ns"]) < hi or (i == nb - 1 and int(r["t_mid_ns"]) == hi)]
            if len(sub) < 2:
                continue
            c = reduce_core(session, meta, sub, opts, cfg, dark_path, flat_path)
            f = np.interp(wl, c["wl"], c["counts"])
            if opts.standard:
                f = f / resp_on * 10 ** (0.4 * k * dx) / (norm if np.isfinite(norm) and norm else 1)
            tm = (int(sub[0]["t_mid_ns"]) + int(sub[-1]["t_mid_ns"])) // 2
            o = {**out, "t_start_ns": int(sub[0]["t_mid_ns"]), "t_end_ns": int(sub[-1]["t_mid_ns"]), "frames_used": len(sub),
                 "exposure_total_s": len(sub) * exp_s}
            files = _write_outputs(session, meta, o, wl, f, settings, tm, *_pointing(meta, (tm - t0) / max(t1 - t0, 1)),
                                   suffix=f"_t{i + 1:03d}")
            out["time_bins"].append({"t_mid_ns": tm, "frames": len(sub), "files": files})
    (session / "reduced").mkdir(exist_ok=True)
    (session / "reduced" / "reduction.json").write_text(json.dumps({k: v for k, v in out.items() if k != "spectrum"}, indent=1, default=str))
    return out


def _write_outputs(session: Path, meta: dict, out: dict, wl: np.ndarray, flux: np.ndarray, settings, t_mid: int, el: float,
                   az: float, suffix: str) -> list[str]:
    from .config import SpectraSettings

    cfg = settings.spectra if settings is not None else SpectraSettings()
    red = session / "reduced"
    red.mkdir(exist_ok=True)
    # A linear grid in Angstrom, the native sampling rounded to 0.1 A.
    ok = np.isfinite(flux)
    lo, hi = float(np.min(wl[ok])), float(np.max(wl[ok]))
    step = max(round(out["nm_per_px"] * 10, 1), 0.1)
    grid = np.arange(math.ceil(lo * 10), math.floor(hi * 10) + 1e-6, step)
    data = np.interp(grid / 10, wl[ok], flux[ok]).astype(np.float32)
    jd_mid = _jd(t_mid)
    radec = _radec(meta, t_mid, el, az)
    gm = meta["grating"]
    cam = str(meta.get("camera", "")).replace("ZWO ", "").replace(" (simulated)", "")
    inst = cfg.instrument or f"{cfg.telescope}, {gm.get('name', 'grating')} {gm['lines_per_mm']:g} l/mm at {gm['distance_mm']:g} mm, {cam}"
    obj = out.get("target") or meta.get("target") or "object"
    cards = [("CRVAL1", float(grid[0]), "wavelength of the first pixel"), ("CDELT1", float(step), "Angstrom per pixel"),
             ("CRPIX1", 1.0), ("CTYPE1", "Wavelength"), ("CUNIT1", "Angstrom"), ("BUNIT", out["unit"]),
             ("OBJNAME", obj), ("OBJECT", obj), ("DATE-OBS", _iso(out["t_start_ns"]), "start, UTC"),
             ("DATE-END", _iso(out["t_end_ns"]), "end, UTC"), ("JD-MID", round(jd_mid, 6), "mid-exposure, UTC")]
    if radec is not None:
        cards += [("MID-HJD", round(_hjd(jd_mid, *radec), 6), "heliocentric"), ("BSS_RA", round(math.degrees(radec[0]), 5), "deg"),
                  ("BSS_DEC", round(math.degrees(radec[1]), 5), "deg")]
    cards += [("JD", round(jd_mid, 6), "mid-exposure, UTC"),
              ("EXPTIME", round(out["exposure_total_s"], 3), "total of the frames used, s"),
              ("EXPTIME2", f"{int(out['frames_used'])}x{float(meta.get('exposure_s', 0)):g}s", "frames x exposure"),
              ("NCOMBINE", int(out["frames_used"])), ("OBSERVER", cfg.observer or "unknown")]
    if cfg.obscode:
        cards.append(("OBSCODE", cfg.obscode, "AAVSO observer code"))
    cards += [("BSS_INST", inst[:68]), ("BSS_SITE", cfg.site_name or ""), ("SWCREATE", "maxmount specreduce")]
    site = meta.get("site") or {}
    if cfg.include_site and site:
        cards += [("BSS_LAT", round(site["lat_deg"], 4)), ("BSS_LONG", round(site["lon_deg"], 4)), ("BSS_ELEV", round(site.get("height_m", 0.0)))]
    res = out.get("resolution", float("nan"))
    cards += [("BSS_VHEL", 0.0, "no heliocentric velocity correction applied"), ("BSS_TELL", "None", "telluric bands not removed"),
              ("BSS_COSM", f"sigma clip {cfg.clip_sigma:g} across frames"), ("BSS_ITRP", round(res) if math.isfinite(res) else 0, "resolving power at 650 nm"),
              ("SPE_RPOW", round(res) if math.isfinite(res) else 0), ("AIRMASS", round(out["airmass"], 3) if math.isfinite(out["airmass"]) else 0.0),
              ("TELESCOP", cfg.telescope[:68]), ("INSTRUME", meta.get("camera", "")), ("GRATING", gm.get("name", "")),
              ("EXPOSURE", float(meta.get("exposure_s", 0))), ("GAIN", float(meta.get("gain", 0)))]
    if meta.get("temperature_c") is not None:
        cards.append(("CCD-TEMP", round(float(meta["temperature_c"]), 1)))
    wc = out["wavecal"]
    cards += [("MM_WLRMS", round(wc["rms_nm"], 3) if math.isfinite(wc["rms_nm"]) else -1.0, "wavelength fit rms, nm"),
              ("MM_WLN", len(wc["lines"]), "lines used for the wavelength scale"),
              ("MM_DARK", Path(out["dark"]).name if out.get("dark") else "none"), ("MM_RESP", out.get("response", "none")[:68]),
              ("MM_REJ", int(out["frames_recorded"] - out["frames_used"]), "frames not used"),
              ("HISTORY", "maxmount specreduce: dark, align on the zero order, sigma-clipped stack, sky-subtracted extraction"),
              ("HISTORY", f"wavelengths: grating geometry + {len(wc['lines'])} lines (rms {wc['rms_nm']:.2f} nm)" if wc["lines"] else "wavelengths: grating geometry only"),
              ("HISTORY", f"response: {out.get('response', 'none')}"[:72])]
    if out["unit"] == "Relative flux":
        cards.append(("HISTORY", f"normalised to 1 at {cfg.normalize_nm:g} nm"))
    day = time.strftime("%Y%m%d", time.gmtime(t_mid / NS))
    frac = (t_mid / NS % 86400) / 86400
    name = f"_{''.join(ch for ch in obj.lower() if ch.isalnum())}_{day}_{int(frac * 1000):03d}_{''.join(ch for ch in (cfg.observer or 'obs').lower() if ch.isalnum())}{suffix}"
    fits = fitsio.write(red / f"{name}.fit", data, cards)
    csv = red / f"{name}.csv"
    csv.write_text("wavelength_A,flux\n" + "\n".join(f"{w:.1f},{v:.6g}" for w, v in zip(grid, data)) + "\n")
    files = [str(fits), str(csv)]
    if cfg.obscode:
        # AVSpec: OBSERVER is the AAVSO obscode (it must match the login) and the instrument
        # and site are the nicknames of the equipment and site in the AAVSO profile.
        av = []
        for c in cards:
            if c[0] == "OBSERVER":
                av.append(("OBSERVER", cfg.obscode, "AAVSO obscode"))
                if cfg.observer:
                    av.append(("OBSNAME", cfg.observer))
            elif c[0] == "OBSCODE":
                continue
            elif c[0] == "BSS_INST":
                av.append(("AAV_INST", (cfg.avspec_equipment or inst)[:68], "AAVSO equipment nickname"))
            elif c[0] == "BSS_SITE":
                av.append(("AAV_SITE", cfg.site_name or "", "AAVSO site nickname"))
            elif c[0] == "BSS_ITRP":
                av.append(("AAV_ITRP", c[1], "resolving power"))
            else:
                av.append(c)
        files.insert(1, str(fitsio.write(red / f"{name}_avspec.fits", data, av)))
    return files


def _iso(t_ns: int) -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(t_ns / NS)) + f".{t_ns % NS // 1_000_000:03d}"


def suggest_standards(site, t_ns: int, target_az_deg: float, target_el_deg: float, n: int = 8) -> list[dict]:
    """Bright A0-A2 dwarfs-like stars (B-V -0.05..+0.08, V 3.5..6.5) above 25 deg, nearest in
    airmass to the target and then in angle: candidates for the instrument response."""
    from . import astro, skycat

    st = skycat.stars()
    sel = (st.bv > -0.05) & (st.bv < 0.08) & (st.mag > 3.5) & (st.mag < 6.5)
    idx = np.nonzero(sel)[0]
    year = 2000.0 + (t_ns / NS - 946728000) / (365.25 * 86400)
    ra, dec = st.at_epoch(year)
    az, el = astro.observed_from_icrs(np.int64(t_ns), site, ra[idx], dec[idx])
    az, el = np.degrees(np.asarray(az)), np.degrees(np.asarray(el))
    up = el > 25
    x_t = airmass(target_el_deg) if math.isfinite(target_el_deg) else 1.3
    out = []
    for j in np.nonzero(up)[0]:
        i = int(idx[j])
        sep = math.degrees(astro.separation(math.radians(az[j]), math.radians(el[j]), math.radians(target_az_deg),
                                            math.radians(target_el_deg))) if math.isfinite(target_el_deg) else float("nan")
        names = st.names.get(i) or []
        nm = next((x for x in names if x), "") or f"HIP {int(st.hip[i])}"
        out.append({"name": nm, "hip": int(st.hip[i]), "v": round(float(st.mag[i]), 2), "bv": round(float(st.bv[i]), 3),
                    "teff_k": round(teff_from_bv(float(st.bv[i]))), "az_deg": round(float(az[j]), 1), "el_deg": round(float(el[j]), 1),
                    "airmass": round(airmass(float(el[j])), 3), "d_airmass": round(airmass(float(el[j])) - x_t, 3),
                    "sep_deg": round(sep, 1) if math.isfinite(sep) else None, "ra_deg": round(math.degrees(float(ra[i])), 5), "dec_deg": round(math.degrees(float(dec[i])), 5)})
    out.sort(key=lambda s: (abs(s["d_airmass"]) > 0.15,
                            (s["sep_deg"] or 0.0) if abs(s["d_airmass"]) <= 0.15 else abs(s["d_airmass"]), s["v"]))
    return out[:n]

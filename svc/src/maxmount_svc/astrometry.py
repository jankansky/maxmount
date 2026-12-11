# SPDX-License-Identifier: GPL-3.0-or-later
"""Astrometry of a moving object (NEOs screen, Measure & report): from a series of frames to a
checked tracklet in ADES, ready to submit to the Minor Planet Center.

  1. frames: FITS (camera Capture) or SER (camera Record) from the Pi; mid-exposure UTC from
     the camera's time stamp, exposure and the configured latency; Bayer frames summed 2x2.
  2. plate solution of every frame against Gaia DR3 (VizieR cone search, cached; positions
     propagated with proper motion to the frame's epoch): platesolve.solve with Gaia as the
     catalogue, hinted with the object's predicted position.
  3. every frame reprojected onto the middle frame's grid; the median of the series is the
     static sky (stars, galaxies), subtracted from each frame: what is left moves.
  4. search: the residual frames shifted along trial motions (the predicted rate and
     direction, -15..+15 % and -12..+12 deg) and stacked; the strongest peak within the
     position uncertainty of the prediction is the candidate (synthetic tracking: an object
     too faint for one frame shows in the stack).
  5. tracklet: the series in up to five groups, each stacked along the found motion and
     centroided: time, RA, Dec (topocentric astrometric, ICRS) with 1-sigma uncertainties
     (centroid S/N, plate solution, a 0.1" floor), and a G magnitude from the Gaia stars.
  6. checks (identify.py does the network ones): straight-line motion, rate and direction as
     predicted, near the predicted position, not a Gaia source, not another known asteroid,
     not a satellite, fits the ephemeris (Horizons) or one of Scout's sampled orbits.
  7. ADES PSV (MPC's format) with the observer details from the system file's reporting:.

Nothing here sends the site's position anywhere: Gaia and the known-object checks are sky
cone searches; the parallax is applied locally (topo_radec).
"""
from __future__ import annotations

import io
import json
import math
import time
from dataclasses import dataclass, field
from pathlib import Path

import erfa
import numpy as np

from . import astro, platesolve
from .config import Site

NS = 1_000_000_000
DEG = math.pi / 180
ARCSEC = DEG / 3600
VIZIER_MIRRORS = ("https://vizier.cfa.harvard.edu", "https://vizier.cds.unistra.fr", "https://vizier.nao.ac.jp")


# -- frames -------------------------------------------------------------------------------------
def read_fits(data: bytes) -> tuple[np.ndarray, dict]:
    """Primary HDU of a simple FITS file: (image as float32 (H x W, or 3 x H x W), header)."""
    hdr, pos = {}, 0
    while True:
        block = data[pos:pos + 2880]
        if len(block) < 2880:
            raise ValueError("FITS header not terminated")
        pos += 2880
        done = False
        for i in range(36):
            card = block[i * 80:(i + 1) * 80].decode("ascii", "replace")
            key = card[:8].strip()
            if key == "END":
                done = True
                break
            if card[8:10] != "= ":
                continue
            val = card[10:]
            if val.lstrip().startswith("'"):
                v = val.lstrip()[1:]
                end = v.find("'")
                while end >= 0 and v[end + 1:end + 2] == "'":
                    end = v.find("'", end + 2)
                hdr[key] = v[:end].replace("''", "'").rstrip()
            else:
                v = val.split("/")[0].strip()
                if v in ("T", "F"):
                    hdr[key] = v == "T"
                else:
                    try:
                        hdr[key] = int(v)
                    except ValueError:
                        try:
                            hdr[key] = float(v)
                        except ValueError:
                            hdr[key] = v
        if done:
            break
    bitpix, naxis = int(hdr["BITPIX"]), int(hdr["NAXIS"])
    shape = tuple(int(hdr[f"NAXIS{i}"]) for i in range(naxis, 0, -1))
    dt = {8: ">u1", 16: ">i2", 32: ">i4", -32: ">f4", -64: ">f8"}[bitpix]
    n = int(np.prod(shape))
    arr = np.frombuffer(data, dtype=dt, count=n, offset=pos).reshape(shape).astype(np.float32)
    arr = arr * float(hdr.get("BSCALE", 1.0)) + float(hdr.get("BZERO", 0.0))
    if str(hdr.get("ROWORDER", "TOP-DOWN")).upper() == "BOTTOM-UP":
        arr = arr[..., ::-1, :]
    return arr, hdr


def _parse_date_obs(s: str) -> int:
    s = s.strip().rstrip("Z")
    frac = 0.0
    if "." in s:
        s, f = s.split(".", 1)
        frac = float("0." + f)
    import calendar

    return int(calendar.timegm(time.strptime(s, "%Y-%m-%dT%H:%M:%S"))) * NS + int(round(frac * NS))


def superpixel(img: np.ndarray) -> np.ndarray:
    """Bayer (any 2x2 pattern) to luminance: each 2x2 cell summed (half the resolution)."""
    h, w = img.shape[0] // 2 * 2, img.shape[1] // 2 * 2
    i = img[:h, :w]
    return (i[0::2, 0::2] + i[0::2, 1::2] + i[1::2, 0::2] + i[1::2, 1::2]).astype(np.float32)


@dataclass
class Frame:
    t_mid_ns: int
    exp_s: float
    img: np.ndarray          # mono, background not removed, per second of exposure
    pixel_um: float          # effective pixel (binning and superpixel included)
    source: str
    scale_rad_px: float = 0.0
    sol: platesolve.Solution | None = None
    ok: bool = False
    note: str = ""


def load_frames(paths, focal_mm: float, latency_ms: float = 0.0, default_pixel_um: float = 3.75,
                max_frames: int = 400) -> list[Frame]:
    """FITS (DATE-OBS = start, EXPTIME) and SER (per-frame time = start of the exposure;
    exposure from the .json written beside it) files to mono frames, sorted by time. focal_mm gives the pixel
    scale (with the pixel size, binning and Bayer superpixels of each file)."""
    from . import ser

    out: list[Frame] = []
    for p in paths:
        p = Path(p)
        if p.suffix.lower() in (".fits", ".fit", ".fts"):
            img, hdr = read_fits(p.read_bytes())
            if img.ndim == 3:
                img = img.sum(axis=0)
            exp = float(hdr.get("EXPTIME", 0) or 0)
            px = float(hdr.get("XPIXSZ", default_pixel_um))
            if hdr.get("BAYERPAT"):
                img, px = superpixel(img), px * 2
            t0 = _parse_date_obs(str(hdr["DATE-OBS"]))
            out.append(Frame(t0 + int(exp / 2 * NS) - int(latency_ms * 1e6), exp, img / max(exp, 1e-3), px, p.name))
        elif p.suffix.lower() == ".ser":
            s = ser.read_ser(p)
            side = p.with_suffix(".json")
            meta = json.loads(side.read_text()) if side.exists() else {}
            sett = meta.get("settings") or meta
            exp = float(sett.get("exposure_ms", 0) or 0) / 1000
            px = float(meta.get("pixel_um", default_pixel_um)) * float(sett.get("bin", 1) or 1)
            times = s["times_ns"] or []
            bayer = s["color"].startswith("BAYER")
            for i in range(s["count"]):
                if len(out) >= max_frames or i >= len(times):
                    break
                img = np.asarray(s["frames"][i], dtype=np.float32)
                if img.ndim == 3:
                    img = img.sum(axis=2)
                pxi = px
                if bayer:
                    img, pxi = superpixel(img), px * 2
                # maxmount's SER time stamps are the start of each exposure (arrival - exposure).
                t_mid = int(times[i]) + int(exp / 2 * NS) - int(latency_ms * 1e6)
                out.append(Frame(t_mid, exp, img / max(exp, 1e-3), pxi, f"{p.name}#{i}"))
    out.sort(key=lambda f: f.t_mid_ns)
    for f in out:
        f.scale_rad_px = f.pixel_um * 1e-3 / focal_mm
    return out[:max_frames]


# -- Gaia DR3 -------------------------------------------------------------------------------------
class GaiaStars:
    """Gaia DR3 stars in a cone, in the shape platesolve wants (skycat.Stars): positions at
    epoch 2016.0, proper motion (rad/yr, RA one times cos dec), G magnitude; BP and RP
    magnitudes when asked for (NaN where Gaia has none)."""

    EPOCH = 2016.0

    def __init__(self, ra, dec, mag, pmra, pmdec, bp=None, rp=None):
        self.ra, self.dec, self.mag = (np.asarray(v, float) for v in (ra, dec, mag))
        self.pmra, self.pmdec = np.asarray(pmra, float), np.asarray(pmdec, float)
        nan = np.full(self.mag.shape, np.nan)
        self.bp = nan if bp is None else np.asarray(bp, float)
        self.rp = nan.copy() if rp is None else np.asarray(rp, float)
        o = np.argsort(self.mag)  # brightest first (the solver takes the first ones for patterns)
        self.ra, self.dec, self.mag, self.pmra, self.pmdec, self.bp, self.rp = (
            a[o] for a in (self.ra, self.dec, self.mag, self.pmra, self.pmdec, self.bp, self.rp))
        self.bv = np.zeros_like(self.mag)

    @property
    def bp_rp(self) -> np.ndarray:
        return self.bp - self.rp

    def at_epoch(self, year: float):
        dt = year - self.EPOCH
        dec = self.dec + self.pmdec * dt
        ra = self.ra + self.pmra * dt / np.maximum(np.cos(self.dec), 1e-6)
        return np.mod(ra, 2 * math.pi), dec

    def unit(self, year: float = 2016.0):
        ra, dec = self.at_epoch(year)
        return np.stack([np.cos(dec) * np.cos(ra), np.cos(dec) * np.sin(ra), np.sin(dec)], axis=-1)

    def cone(self, ra: float, dec: float, radius: float, mag_max: float = 99.0, year: float = 2016.0):
        c = np.array([math.cos(dec) * math.cos(ra), math.cos(dec) * math.sin(ra), math.sin(dec)])
        return np.flatnonzero((self.unit(year) @ c >= math.cos(radius)) & (self.mag <= mag_max))

    def __len__(self):
        return len(self.mag)


def parse_vizier_tsv(text: str) -> GaiaStars:
    rows = []
    for ln in text.splitlines():
        if not ln.strip() or ln.startswith("#") or ln.startswith("RA_ICRS") or ln.startswith("deg") or ln.startswith("-"):
            continue
        p = ln.split("\t")
        if len(p) < 5:
            continue
        try:
            ra, dec, g = float(p[0]), float(p[1]), float(p[2])
        except ValueError:
            continue
        pmra = float(p[3]) if p[3].strip() else 0.0
        pmdec = float(p[4]) if p[4].strip() else 0.0
        num = lambda v: float(v) if v.strip() else math.nan  # noqa: E731
        bp, rp = (num(p[5]), num(p[6])) if len(p) >= 7 else (math.nan, math.nan)
        rows.append((ra, dec, g, pmra, pmdec, bp, rp))
    if not rows:
        raise ValueError("no Gaia stars in the reply")
    a = np.array(rows)
    mas = ARCSEC / 1000
    return GaiaStars(a[:, 0] * DEG, a[:, 1] * DEG, a[:, 2], a[:, 3] * mas, a[:, 4] * mas, a[:, 5], a[:, 6])


def gaia_cone(ra_deg: float, dec_deg: float, radius_deg: float, g_max: float = 19.0, fetch=None,
              cache_dir: Path | None = None, colours: bool = False) -> GaiaStars:
    """Gaia DR3 in a cone (VizieR, the first mirror that answers), cached on disk by position;
    colours: with BP and RP magnitudes (photometry)."""
    from .neo import _http

    fetch = fetch or _http
    key = f"{ra_deg:.3f}_{dec_deg:+.3f}_{radius_deg:.3f}_{g_max:.1f}" + ("_c" if colours else "")
    path = Path(cache_dir) / f"gaia_{key}.tsv" if cache_dir else None
    if path and path.exists():
        return parse_vizier_tsv(path.read_text())
    params = {"-source": "I/355/gaiadr3", "-c": f"{ra_deg:.6f} {dec_deg:+.6f}", "-c.rm": f"{radius_deg * 60:.2f}",
              "-out": "RA_ICRS,DE_ICRS,Gmag,pmRA,pmDE" + (",BPmag,RPmag" if colours else ""), "-out.max": "50000", "Gmag": f"<{g_max}", "-sort": "Gmag"}
    errors = []
    for base in VIZIER_MIRRORS:
        try:
            text = fetch(f"{base}/viz-bin/asu-tsv", params, 120)
            stars = parse_vizier_tsv(text)
            if path:
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(text)
            return stars
        except Exception as e:  # noqa: BLE001 - try the next mirror
            errors.append(f"{base.split('//')[1]}: {type(e).__name__}: {e}"[:120])
    raise RuntimeError("Gaia DR3 cone search failed: " + "; ".join(errors))


# -- coordinates ---------------------------------------------------------------------------------
def observer_gcrs_km(site: Site, t_ns) -> np.ndarray:
    """The site's geocentric position (km) in GCRS (ICRS axes) at UTC times: ERFA's
    celestial-to-terrestrial matrix (IAU 2006/2000A; polar motion neglected, < 15 m)."""
    t = np.atleast_1d(np.asarray(t_ns, dtype=np.int64))
    tt1, tt2 = astro.tt_jd(t)
    u1, u2 = astro.ut1_jd(t, site.dut1_s)
    c2t = erfa.c2t06a(tt1, tt2, u1, u2, 0.0, 0.0)          # (n, 3, 3): itrs = c2t @ gcrs
    return np.einsum("nji,j->ni", c2t, astro.site_itrs_km(site))


def topo_radec(site: Site, t_ns, g_km) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Topocentric astrometric (ICRS) RA, Dec (rad) and range (km) of an object from its
    astrometric geocentric positions g_km (n, 3): the MPC's reporting frame."""
    v = np.asarray(g_km, float) - observer_gcrs_km(site, t_ns)
    r = np.linalg.norm(v, axis=-1)
    return np.mod(np.arctan2(v[:, 1], v[:, 0]), 2 * math.pi), np.arcsin(v[:, 2] / r), r


def sky_offset_arcsec(ra1, dec1, ra2, dec2):
    """(east, north) offset of 2 from 1, arcsec (small angles)."""
    de = (np.asarray(ra2) - np.asarray(ra1) + math.pi) % (2 * math.pi) - math.pi
    return de * np.cos(dec1) / ARCSEC, (np.asarray(dec2) - np.asarray(dec1)) / ARCSEC


class Wcs:
    """A frame's TAN solution: (xi, eta) = cd @ (x - cx, y - cy), about (ra0, dec0)."""

    def __init__(self, sol: platesolve.Solution, w: int, h: int):
        self.ra0, self.dec0, self.cd = sol.ra, sol.dec, np.asarray(sol.cd, float)
        self.icd = np.linalg.inv(self.cd)
        self.cx, self.cy = (w - 1) / 2, (h - 1) / 2

    def pix2sky(self, x, y):
        xi = self.cd[0, 0] * (np.asarray(x) - self.cx) + self.cd[0, 1] * (np.asarray(y) - self.cy)
        eta = self.cd[1, 0] * (np.asarray(x) - self.cx) + self.cd[1, 1] * (np.asarray(y) - self.cy)
        ra, dec = platesolve.tan_deproject(self.ra0, self.dec0, xi, eta)
        return np.mod(ra, 2 * math.pi), dec

    def sky2pix(self, ra, dec):
        xi, eta, _ = platesolve.tan_project(self.ra0, self.dec0, np.asarray(ra, float), np.asarray(dec, float))
        return (self.icd[0, 0] * xi + self.icd[0, 1] * eta + self.cx, self.icd[1, 0] * xi + self.icd[1, 1] * eta + self.cy)


def bilinear(img: np.ndarray, x, y) -> np.ndarray:
    """img sampled at (x, y) (float arrays); NaN outside."""
    h, w = img.shape
    x0, y0 = np.floor(x).astype(np.int64), np.floor(y).astype(np.int64)
    fx, fy = (x - x0).astype(np.float32), (y - y0).astype(np.float32)
    ok = (x0 >= 0) & (y0 >= 0) & (x0 < w - 1) & (y0 < h - 1)
    x0c, y0c = np.clip(x0, 0, w - 2), np.clip(y0, 0, h - 2)
    v = (img[y0c, x0c] * (1 - fx) * (1 - fy) + img[y0c, x0c + 1] * fx * (1 - fy)
         + img[y0c + 1, x0c] * (1 - fx) * fy + img[y0c + 1, x0c + 1] * fx * fy)
    return np.where(ok, v, np.nan).astype(np.float32)


def _gauss_smooth(img: np.ndarray, sigma: float) -> np.ndarray:
    r = max(1, int(round(2.5 * sigma)))
    k = np.exp(-0.5 * (np.arange(-r, r + 1) / sigma) ** 2)
    k /= k.sum()
    out = np.apply_along_axis(lambda m: np.convolve(m, k, mode="same"), 1, img)
    return np.apply_along_axis(lambda m: np.convolve(m, k, mode="same"), 0, out)


def _robust_std(a: np.ndarray) -> float:
    a = a[np.isfinite(a)]
    if not len(a):
        return math.inf
    return float(1.4826 * np.median(np.abs(a - np.median(a)))) or 1e-9


# -- the measurement ------------------------------------------------------------------------------
@dataclass
class Point:
    t_ns: int
    ra: float               # rad, topocentric astrometric ICRS
    dec: float
    sig_ra_arcsec: float    # 1 sigma, on the sky (RA times cos dec)
    sig_dec_arcsec: float
    snr: float
    mag: float | None
    n_frames: int
    x: float = 0.0          # reference-grid pixel
    y: float = 0.0


@dataclass
class Result:
    ok: bool
    message: str
    frames: list[dict] = field(default_factory=list)       # per frame: time, solved, stars, rms
    points: list[Point] = field(default_factory=list)
    detection: dict = field(default_factory=dict)          # snr, rate, pa, offsets from the prediction
    predicted: list[dict] = field(default_factory=list)    # per point: predicted RA/Dec, O-C
    stamp_jpeg: bytes = b""                                # the stack along the motion around the object
    fwhm_arcsec: float = math.nan
    zp_mag: float | None = None
    ref: dict = field(default_factory=dict)                # reference frame centre, scale


def measure(frames: list[Frame], predict, gaia_for, *, unc_arcsec: float = 60.0, pointing_err_arcsec: float = 900.0,
            min_frames: int = 4, progress=None) -> Result:
    """Measure a moving object in frames. predict(t_ns array) -> (ra, dec) rad, the predicted
    topocentric astrometric position; gaia_for(ra, dec, radius) -> GaiaStars; unc_arcsec: the
    1-sigma position uncertainty of the prediction (the search reaches 3 sigma, at least 30",
    at most the frame); progress(text, fraction 0..1) is called as it goes; pointing_err_arcsec: how far a frame's centre may be from the
    prediction (the frames were taken tracking it: the mount's pointing error)."""
    say = progress or (lambda *_: None)  # say(text, fraction done 0..1)
    if len(frames) < min_frames:
        return Result(False, f"{len(frames)} frames: at least {min_frames} are needed (8-20 is better)")
    # 1. Plate solutions against Gaia, hinted by the prediction.
    t_arr = np.array([f.t_mid_ns for f in frames], dtype=np.int64)
    p_ra, p_dec = predict(t_arr)
    year = 2000.0 + (float(np.median(t_arr)) / NS - 946728000) / (365.25 * 86400)
    rows = []
    stars = None
    offset = (0.0, 0.0)  # the mount's pointing error, learnt from the first solved frame
    for i, f in enumerate(frames):
        h, w = f.img.shape
        say(f"solving frame {i + 1} of {len(frames)}", 0.45 * i / len(frames))
        search = max(pointing_err_arcsec * ARCSEC, 0.05 * DEG)
        hra, hdec = float(p_ra[i]) + offset[0] / math.cos(float(p_dec[i])), float(p_dec[i]) + offset[1]
        sol = platesolve.Solution(False, "not solved")
        try:
            if stars is None:
                diag = math.hypot(w, h) * f.scale_rad_px
                stars = gaia_for(float(p_ra[i]), float(p_dec[i]), diag / 2 + search)
            # Small search first: the deep catalogue over a wide cone has too many stars for
            # the pattern match; widen only if needed.
            dets = detect(f.img)
            for rad in sorted({min(r, search) for r in (60 * ARCSEC, 180 * ARCSEC, 600 * ARCSEC, search)}):
                sol = platesolve.solve(f.img, hra, hdec, f.scale_rad_px, search_radius=rad, scale_tol=0.06,
                                       year=year, stars=stars, fit_distortion=False, detections=dets)
                if sol.ok:
                    break
        except Exception as e:  # noqa: BLE001
            sol = platesolve.Solution(False, f"{type(e).__name__}: {e}")
        if sol.ok:
            de = ((sol.ra - float(p_ra[i]) + math.pi) % (2 * math.pi) - math.pi) * math.cos(float(p_dec[i]))
            offset = (de, sol.dec - float(p_dec[i]))
        if sol.ok:
            try:
                sol = refine_wcs(f.img - platesolve.background(f.img), sol, stars, year)
            except Exception as e:  # noqa: BLE001 - keep the first solution
                sol.message += f" (refinement failed: {e})"
        f.sol, f.ok, f.note = sol, bool(sol.ok), sol.message
        rows.append({"source": f.source, "t_ns": f.t_mid_ns, "exp_s": f.exp_s, "ok": bool(sol.ok), "matched": sol.matched,
                     "stars": sol.stars, "rms_arcsec": None if not sol.ok else round(sol.rms_arcsec, 3), "note": sol.message})
    good = [f for f in frames if f.ok]
    if len(good) < min_frames:
        return Result(False, f"plate solutions for {len(good)} of {len(frames)} frames (need {min_frames})", frames=rows)
    # 2. Reproject onto the middle solved frame; static sky = median; residuals.
    ref = good[len(good) // 2]
    h, w = ref.img.shape
    wref = Wcs(ref.sol, w, h)
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float64)
    gra, gdec = wref.pix2sky(xx.ravel(), yy.ravel())
    cube = np.empty((len(good), h, w), np.float32)
    for k, f in enumerate(good):
        say(f"aligning frame {k + 1} of {len(good)}", 0.45 + 0.15 * k / len(good))
        bg = f.img - platesolve.background(f.img)
        fx, fy = Wcs(f.sol, *f.img.shape[::-1]).sky2pix(gra, gdec)
        cube[k] = bilinear(bg.astype(np.float32), fx, fy).reshape(h, w)
    with np.errstate(all="ignore"):
        import warnings
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)  # all-NaN columns at the edges
            static = np.nanmedian(cube, axis=0)
    resid = cube - static[None]
    # Bright static sources (stars, galaxies): their residuals (small misregistration, seeing
    # changes) would outshine a faint mover; blank them in every frame.
    st0 = np.nan_to_num(static)
    bright = st0 > 6 * _robust_std(st0[::4, ::4])
    grow = int(max(2, 2 + 0.5 * 2.5))
    if bright.any():
        acc = np.zeros_like(bright, dtype=np.int32)
        for dy in range(-grow, grow + 1):
            for dx in range(-grow, grow + 1):
                acc += np.roll(np.roll(bright, dy, 0), dx, 1)
        resid[:, acc > 0] = np.nan
    t_g = np.array([f.t_mid_ns for f in good], dtype=np.int64)
    t_ref = int(ref.t_mid_ns)
    dt = (t_g - t_ref) / NS
    scale = math.sqrt(abs(np.linalg.det(wref.cd)))  # rad/px
    # PSF from the static sky: second moments of bright isolated stars.
    det, noise = platesolve.detect_stars(np.nan_to_num(static), max_stars=40)
    fwhm_px = _fwhm(np.nan_to_num(static), det[:20, :2]) if len(det) else 2.5
    sig_psf = max(0.8, fwhm_px / 2.355)
    # 3. Predicted motion in the reference grid.
    pr, pd = predict(t_g)
    px, py = wref.sky2pix(pr, pd)
    A = np.stack([np.ones_like(dt), dt], axis=1)
    cx_ = np.linalg.lstsq(A, px, rcond=None)[0]
    cy_ = np.linalg.lstsq(A, py, rcond=None)[0]
    x0p, y0p, vx, vy = cx_[0], cy_[0], cx_[1], cy_[1]
    rad_px = max(3 * unc_arcsec, 30.0) * ARCSEC / scale
    xa, xb = int(max(0, x0p - rad_px)), int(min(w, x0p + rad_px + 1))
    ya, yb = int(max(0, y0p - rad_px)), int(min(h, y0p + rad_px + 1))
    if xb - xa < 8 or yb - ya < 8:
        return Result(False, "the predicted position is outside the frames", frames=rows)
    wy, wx = np.mgrid[ya:yb, xa:xb].astype(np.float64)
    sp, ang = math.hypot(vx, vy), math.atan2(vy, vx)
    travel_px = sp * (dt.max() - dt.min())
    if travel_px < 3 * fwhm_px:
        return Result(False, f"the object moves only {travel_px * scale / ARCSEC:.1f}\" over the series, under three star "
                      f"widths ({3 * fwhm_px * scale / ARCSEC:.1f}\"): the static-sky subtraction would remove it; take a "
                      "longer series", frames=rows, fwhm_arcsec=fwhm_px * scale / ARCSEC)

    def stack(vx_, vy_, idx, wx_=wx, wy_=wy):
        acc = np.zeros(wx_.shape, np.float32)
        cnt = np.zeros(wx_.shape, np.float32)
        for k in idx:
            v = bilinear(resid[k], wx_ + vx_ * dt[k], wy_ + vy_ * dt[k])
            m = np.isfinite(v)
            acc[m] += v[m]
            cnt[m] += 1
        return np.where(cnt > 0, acc / np.maximum(cnt, 1), np.nan)

    # 4. Search the trial motions.
    best = None
    trials = [(s, a) for s in np.arange(0.85, 1.151, 0.05) for a in np.radians(np.arange(-12, 12.1, 3))]
    allk = range(len(good))
    for n, (s, a) in enumerate(trials):
        if n % 9 == 0:
            say(f"searching motions {n + 1}-{min(n + 9, len(trials))} of {len(trials)}", 0.60 + 0.32 * n / len(trials))
        tvx, tvy = sp * s * math.cos(ang + a), sp * s * math.sin(ang + a)
        st = stack(tvx, tvy, allk)
        sm = _gauss_smooth(np.nan_to_num(st), sig_psf)
        sd = _robust_std(sm)
        snr = sm / sd
        snr[~np.isfinite(st)] = 0
        # Distance from the prediction: inside the search circle only.
        snr[np.hypot(wx - x0p, wy - y0p) > rad_px] = 0
        k = int(np.argmax(snr))
        if best is None or snr.flat[k] > best[0]:
            best = (float(snr.flat[k]), wx.flat[k], wy.flat[k], tvx, tvy, s, a, st)
    # Finer pass about the best trial: 1 % in rate, 1 deg in direction.
    say("refining the motion", 0.92)
    s1, a1 = best[5], best[6]
    for s in np.arange(s1 - 0.04, s1 + 0.041, 0.01):
        for a in np.radians(np.arange(math.degrees(a1) - 2, math.degrees(a1) + 2.1, 1.0)):
            tvx, tvy = sp * s * math.cos(ang + a), sp * s * math.sin(ang + a)
            st = stack(tvx, tvy, allk)
            sm = _gauss_smooth(np.nan_to_num(st), sig_psf)
            snr = sm / _robust_std(sm)
            snr[~np.isfinite(st)] = 0
            snr[np.hypot(wx - x0p, wy - y0p) > rad_px] = 0
            k = int(np.argmax(snr))
            if snr.flat[k] > best[0]:
                best = (float(snr.flat[k]), wx.flat[k], wy.flat[k], tvx, tvy, s, a, st)
    snr0, bx, by, bvx, bvy, bs, ba, bst = best
    # Threshold: many trial motions over a wide search area: the largest noise peak alone
    # reaches ~5.5 sigma (look-elsewhere), so ask for 6.5.
    if snr0 < 6.5:
        return Result(False, f"no moving object found within {rad_px * scale / ARCSEC:.0f}\" of the prediction "
                      f"(best S/N {snr0:.1f} along the predicted motion)", frames=rows, fwhm_arcsec=fwhm_px * scale / ARCSEC)
    # The object's trail within one exposure (it trails when the mount holds the stars, not
    # when it tracks the object): from the stack's second moments along and across the motion.
    u = np.array([bvx, bvy]) / max(math.hypot(bvx, bvy), 1e-9)
    trail_meas = _trail_length(bst, bx - xa, by - ya, u, fwhm_px)
    # Predicted: the object's motion during an exposure minus the frame's drift against the
    # stars (the stars' own trail, whose sign the shape does not tell: take the sign that
    # matches the measured trail best). Sidereal tracking: the object trails by v * exposure.
    exp_s = float(np.median([f.exp_s for f in good]))
    d = np.array([bvx, bvy]) * exp_s
    st_tr = [getattr(f.sol, "trail", (np.array([1.0, 0.0]), 0.0)) for f in good]
    us = np.median(np.array([t[0] * (1 if t[0][0] >= 0 else -1) for t in st_tr]), axis=0)
    ls = float(np.median([t[1] for t in st_tr]))
    cands = [d - ls * us, d + ls * us] if ls > 0 else [d]
    vec = min(cands, key=lambda c: abs(np.linalg.norm(c) - trail_meas))
    trail_px = float(np.linalg.norm(vec))
    if trail_px > 0.5:
        u = vec / trail_px
    else:
        trail_px = 0.0
    # 5. Tracklet: up to five groups of consecutive frames, each stacked along the motion.
    say("measuring the positions", 0.97)
    n_groups = min(5, len(good))
    groups = [list(g) for g in np.array_split(np.arange(len(good)), n_groups) if len(g)]
    groups += [[k] for k in range(len(good))]  # single frames: a fallback when groups fall on stars
    zp = _zero_point(static, wref, stars, year, fwhm_px)
    plate_sig = float(np.median([f.sol.rms_arcsec / math.sqrt(max(f.sol.matched, 1)) for f in good]))
    points, skipped = [], []
    for gi, g in enumerate(groups):
        if gi == n_groups:
            if len(points) >= 3:
                break
            points, skipped = [], []  # not enough groups: measure frame by frame instead
        tg = int(np.mean(t_g[g]))
        dtg = (tg - t_ref) / NS
        ex, ey = bx + bvx * dtg, by + bvy * dtg     # expected position in the grid at tg
        r = int(max(6, 3 * fwhm_px))
        gy, gx = np.mgrid[int(ey) - r:int(ey) + r + 1, int(ex) - r:int(ex) + r + 1].astype(np.float64)
        # Stack the group in the frame of the object at tg: sample frame k at the object's
        # position at t_k, i.e. offset by v (t_k - tg).
        acc = np.zeros(gx.shape, np.float32)
        cnt = np.zeros(gx.shape, np.float32)
        for k in g:
            v = bilinear(resid[k], gx + bvx * (dt[k] - dtg), gy + bvy * (dt[k] - dtg))
            m = np.isfinite(v)
            acc[m] += v[m]
            cnt[m] += 1
        # Masked pixels (a bright star under the object in some frames) would bias the
        # centroid: skip the group if any part of the object's footprint is incomplete.
        fw_ = _trail_weight(gx - ex, gy - ey, u, trail_px, max(0.8, fwhm_px / 2.355))
        missing = float((fw_ * (1 - cnt / len(g))).sum() / max(fw_.sum(), 1e-9))
        if missing > 0.05:
            skipped.append(tg)
            continue
        img = np.where(cnt > 0, acc / np.maximum(cnt, 1), 0.0)
        sd = _robust_std(np.concatenate([img[:2].ravel(), img[-2:].ravel(), img[:, :2].ravel(), img[:, -2:].ravel()]))
        cx, cy, flux, ok = _centroid(img, gx, gy, ex, ey, fwhm_px, u, trail_px)
        if not ok:
            continue
        n_ap = math.pi * (1.5 * fwhm_px) ** 2 + 3 * fwhm_px * trail_px
        snr_g = flux / (sd * math.sqrt(n_ap)) if sd > 0 else 0.0
        if snr_g < 3:
            continue
        ra, dec = wref.pix2sky(cx, cy)
        sig_c = 1.5 * fwhm_px * scale / ARCSEC / (2.355 * max(snr_g, 1e-3))  # x1.5: centroid S/N errors run large
        sig_t = 1.5 * trail_px * scale / ARCSEC / (math.sqrt(12) * max(snr_g, 1e-3))  # along a trail
        sig = math.sqrt(sig_c ** 2 + sig_t ** 2 + plate_sig ** 2 + 0.1 ** 2)
        mag = (zp - 2.5 * math.log10(flux)) if (zp is not None and flux > 0) else None
        points.append(Point(tg, float(ra), float(dec), round(sig, 3), round(sig, 3), round(snr_g, 1),
                            None if mag is None else round(mag, 2), len(g), float(cx), float(cy)))
    if len(points) < 3:
        return Result(False, f"found a candidate (S/N {snr0:.1f}) but measured it in only {len(points)} groups (need 3)",
                      frames=rows)
    pts_t = np.array([p.t_ns for p in points], dtype=np.int64)
    qr, qd = predict(pts_t)
    pred = []
    for p, a_, d_ in zip(points, qr, qd):
        e, n = sky_offset_arcsec(a_, d_, p.ra, p.dec)
        pred.append({"ra_deg": math.degrees(a_), "dec_deg": math.degrees(d_), "o_c_east_arcsec": round(float(e), 2),
                     "o_c_north_arcsec": round(float(n), 2)})
    rate_found = math.hypot(bvx, bvy) * scale / ARCSEC * 60
    rate_pred = sp * scale / ARCSEC * 60
    stamp = _stamp_jpeg(bst, bx - xa, by - ya, fwhm_px)
    det_info = {"snr": round(snr0, 1), "rate_arcsec_min": round(rate_found, 2), "rate_pred_arcsec_min": round(rate_pred, 2),
                "rate_ratio": round(bs, 3), "pa_offset_deg": round(math.degrees(ba), 1),
                "offset_arcsec": round(math.hypot(bx - x0p, by - y0p) * scale / ARCSEC, 1),
                "search_radius_arcsec": round(rad_px * scale / ARCSEC, 0), "trials": len(trials),
                "trail_arcsec": round(trail_px * scale / ARCSEC, 1), "groups_near_stars": len(skipped)}
    return Result(True, f"measured {len(points)} positions from {len(good)} frames (stack S/N {snr0:.1f})", frames=rows,
                  points=points, detection=det_info, predicted=pred, stamp_jpeg=stamp, fwhm_arcsec=round(fwhm_px * scale / ARCSEC, 2),
                  zp_mag=None if zp is None else round(zp, 2),
                  ref={"ra_deg": math.degrees(wref.ra0), "dec_deg": math.degrees(wref.dec0), "arcsec_per_px": round(scale / ARCSEC, 4),
                       "width": w, "height": h, "stars_used": len(stars) if stars is not None else 0})


def detect(img: np.ndarray, max_stars: int = 80, merge_px: float = 6.0):
    """platesolve.detect_stars without duplicates: a saturated star's flat top (or a trail)
    gives several local maxima; keep the brightest within merge_px. Trailed stars (the mount
    tracking a fast object): the image is first smoothed along the trail (a matched filter),
    so each trail gives one peak at its middle."""
    det, noise = platesolve.detect_stars(img, max_stars=max_stars * 3)
    if len(det) >= 5:
        bg = img - platesolve.background(img)
        fw = _fwhm(bg, det[:15, :2])
        u, L = _stars_trail(bg, det[:15, 0], det[:15, 1], fw)
        if L > 1.5 * fw:
            sm = np.zeros_like(bg, dtype=np.float32)
            offs = np.linspace(-L / 2, L / 2, max(3, int(L) + 1))
            yy, xx = np.mgrid[0:bg.shape[0], 0:bg.shape[1]].astype(np.float64)
            for o in offs:
                sm += np.nan_to_num(bilinear(bg.astype(np.float32), xx + o * u[0], yy + o * u[1]))
            det, noise = platesolve.detect_stars(sm / len(offs) + platesolve.background(img), max_stars=max_stars * 3)
            merge_px = max(merge_px, 0.5 * L + fw)
    keep = []
    for i in range(len(det)):  # brightest first
        if all(math.hypot(det[i, 0] - det[j, 0], det[i, 1] - det[j, 1]) > merge_px for j in keep):
            keep.append(i)
        if len(keep) >= max_stars:
            break
    return det[keep], noise


def refine_wcs(img_bg: np.ndarray, sol: platesolve.Solution, stars: GaiaStars, year: float,
               g_max: float = 16.5, iterations: int = 2) -> platesolve.Solution:
    """Re-measure the Gaia stars in the frame with centroids weighted by their own shape (stars
    trail when the mount tracks a fast object; the detector's small-box centroids then sit on
    part of the trail) and refit the TAN solution (centre and CD), clipping outliers."""
    h, w = img_bg.shape
    wcs = Wcs(sol, w, h)
    ra, dec = stars.at_epoch(year)
    sel = stars.mag <= g_max
    ra, dec = ra[sel], dec[sel]
    x, y = wcs.sky2pix(ra, dec)
    inside = (x > 12) & (x < w - 13) & (y > 12) & (y < h - 13)
    ra, dec, x, y = ra[inside], dec[inside], x[inside], y[inside]
    if len(ra) < 8:
        return sol
    # The stars' shape: second moments of the brightest few.
    fw = _fwhm(img_bg, np.stack([x[:15], y[:15]], axis=1))
    u, L = _stars_trail(img_bg, x[:15], y[:15], fw)
    r = int(max(6, 1.5 * fw + L / 2 + 3))
    mx, my, ok = [], [], []
    for xi, yi in zip(x, y):
        X, Y = int(round(xi)), int(round(yi))
        if X - r < 0 or Y - r < 0 or X + r + 1 > w or Y + r + 1 > h:
            ok.append(False); mx.append(0); my.append(0)
            continue
        gy, gx = np.mgrid[Y - r:Y + r + 1, X - r:X + r + 1].astype(np.float64)
        cx, cy, flux, good = _centroid(img_bg[Y - r:Y + r + 1, X - r:X + r + 1], gx, gy, xi, yi, fw, u, L)
        mx.append(cx); my.append(cy); ok.append(good and flux > 0)
    mx, my, ok = np.array(mx), np.array(my), np.array(ok)
    ra0, dec0 = sol.ra, sol.dec
    keep = ok.copy()
    cd = np.asarray(sol.cd, float)
    rms = math.nan
    for _ in range(iterations + 1):
        if keep.sum() < 8:
            return sol
        xi, eta, _ = platesolve.tan_project(ra0, dec0, ra[keep], dec[keep])
        px, py = mx[keep] - wcs.cx, my[keep] - wcs.cy
        A = np.stack([px, py, np.ones_like(px)], axis=1)
        cxi = np.linalg.lstsq(A, xi, rcond=None)[0]
        ceta = np.linalg.lstsq(A, eta, rcond=None)[0]
        cd = np.array([[cxi[0], cxi[1]], [ceta[0], ceta[1]]])
        # Re-centre on the image centre's sky position.
        ra0, dec0 = (float(v) for v in platesolve.tan_deproject(ra0, dec0, cxi[2], ceta[2]))
        xi2, eta2, _ = platesolve.tan_project(ra0, dec0, ra, dec)
        pxa, pya = mx - wcs.cx, my - wcs.cy
        res = np.hypot(cd[0, 0] * pxa + cd[0, 1] * pya - xi2, cd[1, 0] * pxa + cd[1, 1] * pya - eta2) / ARCSEC
        rms = float(np.sqrt(np.mean(res[keep] ** 2)))
        keep = ok & (res < max(3 * rms, 0.3))
    out = platesolve.Solution(True, f"solved: {int(keep.sum())} Gaia stars, rms {rms:.2f}\"" + (f", stars trail {L * math.sqrt(abs(np.linalg.det(cd))) / ARCSEC:.1f}\"" if L > 1 else ""),
                              ra=ra0, dec=dec0, cd=cd, stars=sol.stars, matched=int(keep.sum()), rms_arcsec=rms,
                              solve_s=sol.solve_s, solver="builtin+gaia")
    out.trail = (np.asarray(u, float), float(L))  # the stars' trail in this frame (px; sign unknown)
    return out


def _stars_trail(img, xs, ys, fw):
    """Direction and length (px) of the star trails: per bright star, the moments above a
    local background in a box that grows to hold the trail; the median over the stars."""
    lens, dirs = [], []
    noise = _robust_std(img[::4, ::4])
    for x, y in zip(xs, ys):
        X, Y = int(round(x)), int(round(y))
        r = int(max(8, 4 * fw))
        if X - r < 0 or Y - r < 0 or X + r + 1 > img.shape[1] or Y + r + 1 > img.shape[0]:
            continue
        s = img[Y - r:Y + r + 1, X - r:X + r + 1]
        s = np.where(s > 3 * noise, s, 0.0)
        tot = s.sum()
        if tot <= 0:
            continue
        gy, gx = np.mgrid[-r:r + 1, -r:r + 1]
        mx, my = (s * gx).sum() / tot, (s * gy).sum() / tot
        dx, dy = gx - mx, gy - my
        m = np.array([[(s * dx * dx).sum(), (s * dx * dy).sum()], [(s * dx * dy).sum(), (s * dy * dy).sum()]]) / tot
        vals, vecs = np.linalg.eigh(m)
        lens.append(math.sqrt(max(0.0, 12 * (vals[1] - vals[0]))))
        v = vecs[:, 1]
        dirs.append(v if v[0] >= 0 else -v)
    if len(lens) < 3:
        return np.array([1.0, 0.0]), 0.0
    L = float(np.median(lens))
    d = np.median(np.array(dirs), axis=0)
    d = d / max(np.linalg.norm(d), 1e-9)
    return d, (L if L > 1.0 * fw else 0.0)


def _fwhm(img, xy) -> float:
    vals = []
    for x, y in xy:
        xi, yi = int(round(x)), int(round(y))
        if xi < 9 or yi < 9 or xi >= img.shape[1] - 9 or yi >= img.shape[0] - 9:  # the background box is +-8
            continue
        s = img[yi - 5:yi + 6, xi - 5:xi + 6]
        s = s - np.median(img[yi - 8:yi + 9, xi - 8:xi + 9])
        s = np.clip(s, 0, None)
        tot = s.sum()
        if tot <= 0:
            continue
        gy, gx = np.mgrid[-5:6, -5:6]
        mx, my = (s * gx).sum() / tot, (s * gy).sum() / tot
        var = (s * ((gx - mx) ** 2 + (gy - my) ** 2)).sum() / tot / 2
        if var > 0:
            vals.append(2.355 * math.sqrt(var))
    return float(np.clip(np.median(vals), 1.2, 15)) if vals else 2.5


def _trail_weight(dx, dy, u, trail_px, sig):
    """A trail of length trail_px along u convolved with a Gaussian of sigma sig, at offsets
    (dx, dy) from its centre (unnormalised)."""
    s = dx * u[0] + dy * u[1]
    p = -dx * u[1] + dy * u[0]
    half = trail_px / 2
    d2 = (s - np.clip(s, -half, half)) ** 2 + p ** 2
    return np.exp(-0.5 * d2 / sig ** 2)


def _trail_length(st, cx, cy, u, fwhm_px) -> float:
    """Trail length (px) of the source at (cx, cy) in st: 12 (var_along - var_across)."""
    h, w = st.shape
    r = int(max(6, 3 * fwhm_px))
    x0, x1, y0, y1 = max(0, int(cx) - r), min(w, int(cx) + r + 1), max(0, int(cy) - r), min(h, int(cy) + r + 1)
    s = np.clip(np.nan_to_num(st[y0:y1, x0:x1]), 0, None)
    tot = s.sum()
    if tot <= 0:
        return 0.0
    gy, gx = np.mgrid[y0:y1, x0:x1]
    mx, my = (s * gx).sum() / tot, (s * gy).sum() / tot
    a = (gx - mx) * u[0] + (gy - my) * u[1]
    c = -(gx - mx) * u[1] + (gy - my) * u[0]
    va, vc = (s * a ** 2).sum() / tot, (s * c ** 2).sum() / tot
    return float(min(2 * r, math.sqrt(max(0.0, 12 * (va - vc)))))


def _centroid(img, gx, gy, ex, ey, fwhm_px, u=(1.0, 0.0), trail_px: float = 0.0):
    """Peak near (ex, ey) refined by an iterated centroid weighted with the source's own shape
    (a PSF-wide trail along u; unbiased along the trail, unlike a round weight); flux in an
    aperture that covers the trail."""
    sig = max(0.8, fwhm_px / 2.355)
    u = np.asarray(u, float)
    sm = _gauss_smooth(img, sig)
    d = np.hypot(gx - ex, gy - ey)
    sm = np.where(d <= max(4, 2 * fwhm_px + trail_px / 2), sm, -np.inf)
    k = int(np.argmax(sm))
    cx, cy = gx.flat[k], gy.flat[k]
    for _ in range(12):
        wgt = _trail_weight(gx - cx, gy - cy, u, trail_px, sig) * np.clip(img, 0, None)
        s = wgt.sum()
        if s <= 0:
            return cx, cy, 0.0, False
        nx, ny = (wgt * gx).sum() / s, (wgt * gy).sum() / s
        if math.hypot(nx - cx, ny - cy) < 1e-3:
            cx, cy = nx, ny
            break
        cx, cy = nx, ny
    ap = _trail_weight(gx - cx, gy - cy, u, trail_px, 1.5 * fwhm_px / 2.0) > math.exp(-0.5 * 4)
    return float(cx), float(cy), float(img[ap].sum()), True


def _zero_point(static, wref: Wcs, stars, year, fwhm_px):
    """G = zp - 2.5 log10(flux per second): median over unsaturated Gaia stars G 11-17."""
    if stars is None:
        return None
    ra, dec = stars.at_epoch(year)
    x, y = wref.sky2pix(ra, dec)
    h, w = static.shape
    r = 1.5 * fwhm_px
    ri = int(math.ceil(r)) + 1
    vals = []
    for xi, yi, g in zip(x, y, stars.mag):
        if not (11 <= g <= 17) or not (ri + 2 <= xi < w - ri - 2 and ri + 2 <= yi < h - ri - 2):
            continue
        X, Y = int(round(xi)), int(round(yi))
        s = static[Y - ri:Y + ri + 1, X - ri:X + ri + 1]
        gy, gx = np.mgrid[-ri:ri + 1, -ri:ri + 1]
        ap = np.hypot(gx + X - xi, gy + Y - yi) <= r
        f = float(np.nansum(s[ap]))
        if f > 0 and np.isfinite(f):
            vals.append(g + 2.5 * math.log10(f))
    return float(np.median(vals)) if len(vals) >= 3 else None


def _stamp_jpeg(st, cx, cy, fwhm_px, size: int = 64) -> bytes:
    try:
        from PIL import Image
    except ImportError:
        return b""
    h, w = st.shape
    r = size // 2
    x0, y0 = int(cx) - r, int(cy) - r
    out = np.zeros((size, size), np.float32)
    ys, xs = slice(max(0, y0), min(h, y0 + size)), slice(max(0, x0), min(w, x0 + size))
    out[ys.start - y0:ys.stop - y0, xs.start - x0:xs.stop - x0] = np.nan_to_num(st[ys, xs])
    lo, hi = np.percentile(out, 5), np.percentile(out, 99.7)
    img = np.clip((out - lo) / max(hi - lo, 1e-9), 0, 1) ** 0.6 * 255
    im = Image.fromarray(img.astype(np.uint8)).resize((size * 3, size * 3), Image.NEAREST)
    buf = io.BytesIO()
    im.save(buf, "JPEG", quality=90)
    return buf.getvalue()


# -- checks -----------------------------------------------------------------------------------
def motion_fit(points: list[Point]) -> dict:
    """Straight line in (east, north) vs time: residual rms (arcsec) and chi2 per point."""
    t = np.array([p.t_ns for p in points], float) / NS
    t -= t.mean()
    ra0, dec0 = points[0].ra, points[0].dec
    e, n = sky_offset_arcsec(ra0, dec0, np.array([p.ra for p in points]), np.array([p.dec for p in points]))
    sig = np.array([p.sig_ra_arcsec for p in points])
    A = np.stack([np.ones_like(t), t], axis=1)
    out = {}
    res = []
    for name, y in (("east", e), ("north", n)):
        c = np.linalg.lstsq(A / sig[:, None], y / sig, rcond=None)[0]
        res.append(y - A @ c)
        out[f"rate_{name}_arcsec_min"] = round(float(c[1]) * 60, 3)
    r = np.hypot(res[0], res[1])
    out["rms_arcsec"] = round(float(np.sqrt((r ** 2).mean())), 3)
    out["chi2_per_point"] = round(float(((res[0] / sig) ** 2 + (res[1] / sig) ** 2).sum() / max(1, len(points) * 2 - 4)), 2)
    out["max_arcsec"] = round(float(r.max()), 3)
    return out


def gaia_conflicts(points: list[Point], stars: GaiaStars | None, year: float, radius_arcsec: float = 2.0) -> list[dict]:
    """Gaia sources within radius of any measured position (a star or galaxy, not the object)."""
    if stars is None:
        return []
    ra, dec = stars.at_epoch(year)
    out = []
    for p in points:
        e, n = sky_offset_arcsec(p.ra, p.dec, ra, dec)
        d = np.hypot(e, n)
        k = np.flatnonzero(d < radius_arcsec)
        for j in k:
            out.append({"t_ns": p.t_ns, "sep_arcsec": round(float(d[j]), 2), "g": round(float(stars.mag[j]), 2)})
    return out


# -- ADES -------------------------------------------------------------------------------------
def ades_psv(points: list[Point], obj: dict, rep) -> str:
    """ADES PSV (MPC's format), version 2017. obj: {des, kind} (unconfirmed NEOs go as trkSub,
    numbered objects as permID, others as provID); rep: ReportingSettings."""
    des = obj["des"].strip()
    perm = prov = trk = ""
    if obj.get("kind") == "unconfirmed NEO":
        trk = des
    elif des.isdigit():
        perm = des
    else:
        prov = des
    lines = ["# version=2017", "# observatory", f"! mpcCode {rep.mpc_code or 'XXX'}", "# submitter", f"! name {rep.submitter}"]
    if rep.institution:
        lines.append(f"! institution {rep.institution}")
    lines += ["# observers"] + [f"! name {n.strip()}" for n in rep.observers.split(";") if n.strip()]
    lines += ["# measurers"] + [f"! name {n.strip()}" for n in rep.measurers.split(";") if n.strip()]
    lines += ["# telescope", f"! aperture {rep.aperture_m:.3f}", f"! design {rep.design}", f"! detector {rep.detector}"]
    if rep.f_ratio:
        lines.append(f"! fRatio {rep.f_ratio:.1f}")
    if rep.comment:
        lines += ["# comment", f"! line {rep.comment}"]
    cols = ["permID", "provID", "trkSub", "mode", "stn", "obsTime", "ra", "dec", "rmsRA", "rmsDec", "astCat",
            "mag", "rmsMag", "band", "photCat", "remarks"]
    lines.append("|".join(cols))
    for p in points:
        t = p.t_ns / NS
        ts = time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(t)) + f".{int(round((t % 1) * 100)) % 100:02d}Z"
        mag = f"{p.mag:.1f}" if p.mag is not None else ""
        rms_mag = f"{max(0.1, 1.0857 / max(p.snr, 1)):.2f}" if p.mag is not None else ""
        lines.append("|".join([perm, prov, trk, rep.mode, rep.mpc_code or "XXX", ts, f"{math.degrees(p.ra):.7f}",
                               f"{math.degrees(p.dec):+.7f}", f"{p.sig_ra_arcsec:.3f}", f"{p.sig_dec_arcsec:.3f}", "Gaia3",
                               mag, rms_mag, "G" if mag else "", "Gaia3" if mag else "", ""]))
    return "\n".join(lines) + "\n"


# -- synthetic frames (tests, and trying the step in the simulator) ------------------------------------
def synth_series(site: Site, g_km_at, stars: GaiaStars, t_start_ns: int, n: int = 12, exp_s: float = 10.0,
                 cadence_s: float = 15.0, size=(976, 1304), pixel_um: float = 3.75, focal_mm: float = 1280.0,
                 obj_g: float = 17.5, sky_e_s: float = 30.0, fwhm_arcsec: float = 3.0, roll_deg: float = 12.0,
                 point_err_arcsec: float = 40.0, track: str = "sidereal", seed: int = 1, zp: float = 23.0,
                 gain_e_adu: float = 1.0, read_e: float = 2.0) -> list[tuple[str, bytes]]:
    """A series of FITS frames as a C8 + camera would take them: Gaia stars and the object at
    its topocentric astrometric positions (g_km_at(t_ns array) -> geocentric km), Gaussian
    PSFs integrated over the exposure (stars trail when tracking the object), sky and read
    noise. zp: G magnitude giving 1 e-/s. Returns [(name, fits bytes)]."""
    from .zwo import fits_bytes

    rng = np.random.default_rng(seed)
    h, w = size
    scale = pixel_um * 1e-3 / focal_mm  # rad/px
    sig = fwhm_arcsec * ARCSEC / scale / 2.355
    cr, sr = math.cos(math.radians(roll_deg)), math.sin(math.radians(roll_deg))
    cd = scale * np.array([[-cr, sr], [sr, cr]])  # east left, north up (y down), rolled
    year = 2000.0 + (t_start_ns / NS - 946728000) / (365.25 * 86400)
    sra, sdec = stars.at_epoch(year)
    yy, xx = np.mgrid[0:h, 0:w]
    out = []
    t0_mid = t_start_ns + int(exp_s / 2 * NS)
    ora0, odec0, _ = topo_radec(site, [t0_mid], g_km_at(np.array([t0_mid])))
    perr = rng.normal(0, point_err_arcsec / math.sqrt(2), 2) * ARCSEC
    for i in range(n):
        t_beg = t_start_ns + int(i * cadence_s * NS)
        subs = np.linspace(t_beg, t_beg + int(exp_s * NS), 7).astype(np.int64)
        ora, odec, _ = topo_radec(site, subs, g_km_at(subs))
        img = np.full((h, w), sky_e_s * exp_s, np.float64)
        for j, ts in enumerate(subs):
            # Pointing: on the object (track=object) or fixed on the sky at its start (sidereal).
            if track == "object":
                c_ra, c_dec = ora[j], odec[j]
            else:
                c_ra, c_dec = ora0[0], odec0[0]
            c_ra, c_dec = c_ra + perr[0] / math.cos(c_dec), c_dec + perr[1]
            icd = np.linalg.inv(cd)
            xi, eta, den = platesolve.tan_project(c_ra, c_dec, sra, sdec)
            sx = icd[0, 0] * xi + icd[0, 1] * eta + (w - 1) / 2
            sy = icd[1, 0] * xi + icd[1, 1] * eta + (h - 1) / 2
            m = (den > 0) & (sx > -10) & (sx < w + 10) & (sy > -10) & (sy < h + 10)
            ox, oy = (icd @ np.array(platesolve.tan_project(c_ra, c_dec, ora[j], odec[j])[:2])) + ((w - 1) / 2, (h - 1) / 2)
            srcs = [(x, y, 10 ** (-0.4 * (g - zp)) * exp_s / len(subs)) for x, y, g in zip(sx[m], sy[m], stars.mag[m])]
            srcs.append((ox, oy, 10 ** (-0.4 * (obj_g - zp)) * exp_s / len(subs)))
            for x, y, e in srcs:
                r = int(4 * sig) + 2
                x0, x1, y0, y1 = max(0, int(x) - r), min(w, int(x) + r + 1), max(0, int(y) - r), min(h, int(y) + r + 1)
                if x1 <= x0 or y1 <= y0:
                    continue
                gx, gy = xx[y0:y1, x0:x1], yy[y0:y1, x0:x1]
                img[y0:y1, x0:x1] += e / (2 * math.pi * sig ** 2) * np.exp(-0.5 * ((gx - x) ** 2 + (gy - y) ** 2) / sig ** 2)
        img = rng.poisson(np.clip(img, 0, None)).astype(np.float64) + rng.normal(0, read_e, img.shape)
        adu = np.clip(img / gain_e_adu + 100, 0, 65535).astype(np.uint16)
        hdr = {"DATE-OBS": time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(t_beg / NS)) + f".{t_beg % NS // 1_000_000:03d}",
               "EXPTIME": exp_s, "XPIXSZ": pixel_um, "YPIXSZ": pixel_um, "XBINNING": 1, "YBINNING": 1,
               "INSTRUME": "synthetic", "IMAGETYP": "Light Frame", "TIMESYS": "UTC", "FOCALLEN": focal_mm}
        out.append((f"synth_{i:03d}.fits", fits_bytes(adu, hdr)))
    return out



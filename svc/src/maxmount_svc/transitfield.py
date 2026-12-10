# SPDX-License-Identifier: GPL-3.0-or-later
"""The field around a transit target (Transits screen, Field): Gaia DR3 stars for the plate
solution and the comparison ensemble, and the neighbours that could be the real source of the
signal (the nearby-eclipsing-binary check).

Query (VizieR's Gaia DR3, cached on disk per target; only the target's position goes out):
  field       a cone of the sensor's half-diagonal: stars to G = max(target + field_g_extra,
              solve_g_min), for the plate solutions and the comparisons;
  neighbours  a cone of neb_radius_arcmin, deeper: down to the faintest star whose total
              eclipse could still show as the transit's depth in TESS's 21" pixels.

Target: the Gaia star within 10" of the list's position whose G best matches the host's
magnitude (G ~ T + 0.4, V - 0.15, R + 0.2 for a Sun-like star).

Comparisons: stars that stay on the sensor at every field rotation (inside the inscribed
circle, less a margin; the alt-az mount turns the field through the night), at least 30" from
the target, G within comp_dg (not much brighter: the exposure puts the target's peak at half
the full well), and isolated (no star within 20" less than 2.5 mag fainter than them). Ranked
by |dG| and the colour difference (BP - RP: extinction changes with airmass by colour), the
best comparisons are kept.

Neighbours (TFOP SG1's NEB check): a neighbour dG fainter than the target, blended with it,
shows the observed depth d if it eclipses by d_n = d (1 + 10^(0.4 dG)). d_n > 1 cannot
happen: that neighbour is cleared by its brightness alone. The rest are measured through the
transit (transitphot.py) and cleared when an eclipse of d_n is excluded.
"""
from __future__ import annotations

import json
import logging
import math
import os
import re
import time
from pathlib import Path

import numpy as np

from . import astrometry as am

log = logging.getLogger(__name__)
DEG = math.pi / 180
ARCSEC = DEG / 3600
G_FROM = {"T": 0.4, "V": -0.15, "R": 0.2, "G": 0.0}
COLS = "RA_ICRS,DE_ICRS,Gmag,BP-RP,pmRA,pmDE"


def parse_gaia(text: str) -> np.ndarray:
    """VizieR TSV (COLS) -> rows (ra deg, dec deg, G, BP-RP (NaN if none), pmra, pmdec mas/yr)."""
    rows = []
    for ln in text.splitlines():
        if not ln.strip() or ln[0] in "#-" or ln.startswith("RA_ICRS") or ln.startswith("deg"):
            continue
        p = ln.split("\t")
        if len(p) < 6:
            continue
        try:
            ra, dec, g = float(p[0]), float(p[1]), float(p[2])
        except ValueError:
            continue
        f = lambda s: float(s) if s.strip() else math.nan  # noqa: E731
        rows.append((ra, dec, g, f(p[3]), f(p[4]) if p[4].strip() else 0.0, f(p[5]) if p[5].strip() else 0.0))
    return np.array(rows, float).reshape(-1, 6)


def gaia_query(ra_deg: float, dec_deg: float, radius_arcmin: float, g_max: float, fetch) -> str:
    """Gaia DR3 in a cone from the first VizieR mirror that answers (TSV text)."""
    params = {"-source": "I/355/gaiadr3", "-c": f"{ra_deg:.6f} {dec_deg:+.6f}", "-c.rm": f"{radius_arcmin:.2f}",
              "-out": COLS, "-out.max": "20000", "Gmag": f"<{g_max:.2f}", "-sort": "Gmag"}
    errors = []
    for base in am.VIZIER_MIRRORS:
        try:
            text = fetch(f"{base}/viz-bin/asu-tsv", params, 120)
            if not len(parse_gaia(text)):
                raise ValueError("no stars in the reply")
            return text
        except Exception as e:  # noqa: BLE001 - try the next mirror
            errors.append(f"{base.split('//')[1]}: {type(e).__name__}: {e}"[:120])
    raise RuntimeError("Gaia DR3 query failed: " + "; ".join(errors))


def neb_dg_max(depth_ppt: float) -> float:
    """The faintest neighbour (dG) whose total eclipse could still show as this depth."""
    d = min(max(depth_ppt / 1000, 1e-5), 0.5)
    return 2.5 * math.log10(1 / d - 1)


def needed_depth(depth_ppt: float, dg: float) -> float:
    """The eclipse depth (fraction) a neighbour dG fainter needs to show depth_ppt blended."""
    return depth_ppt / 1000 * (1 + 10 ** (0.4 * dg))


class Field:
    """Stars around one target (arrays sorted by G), with the target, comparisons and
    neighbours picked. Positions at epoch `year` (proper motion applied)."""

    def __init__(self, row: dict, field_rows: np.ndarray, neb_rows: np.ndarray, cfg, pix_arcsec: float,
                 sensor_px: tuple[int, int], year: float):
        self.row, self.cfg, self.pix, self.sensor, self.year = row, cfg, pix_arcsec, sensor_px, year
        allr = np.concatenate([field_rows, neb_rows]) if len(neb_rows) else field_rows
        # one entry per star: the two cones overlap
        key = np.round(allr[:, 0] * 3.6e5).astype(np.int64) * 10_000_000 + np.round(allr[:, 1] * 3.6e5).astype(np.int64)
        _, first = np.unique(key, return_index=True)
        s = allr[np.sort(first)]
        s = s[np.argsort(s[:, 2])]
        dt = year - 2016.0
        dec = s[:, 1] + s[:, 5] / 3.6e6 * dt
        ra = s[:, 0] + s[:, 4] / 3.6e6 * dt / np.maximum(np.cos(np.radians(s[:, 1])), 1e-6)
        self.ra, self.dec, self.g, self.bp_rp = ra, dec, s[:, 2], s[:, 3]
        self.pm = s[:, 4:6]
        # offsets from the list position: east, north (arcsec)
        ra0, dec0 = math.radians(row["ra_deg"]), math.radians(row["dec_deg"])
        e, n = am.sky_offset_arcsec(ra0, dec0, np.radians(ra), np.radians(dec))
        self.dx, self.dy = np.asarray(e, float), np.asarray(n, float)
        self.target = self._find_target()
        if self.target is not None:
            self.dx, self.dy = self.dx - self.dx[self.target], self.dy - self.dy[self.target]
        self.sep = np.hypot(self.dx, self.dy)

    # -- picks ------------------------------------------------------------------------------
    def _find_target(self) -> int | None:
        r = self.row
        g_est = None if r.get("mag") is None else r["mag"] + G_FROM.get(r.get("band", ""), 0.0)
        sep = np.hypot(self.dx, self.dy)
        near = np.flatnonzero(sep <= 10.0)
        if not len(near):
            return None
        cost = (sep[near] / 3.0) ** 2 + (0 if g_est is None else (self.g[near] - g_est) ** 2)
        return int(near[np.argmin(cost)])

    @property
    def g_target(self) -> float | None:
        if self.target is not None:
            return float(self.g[self.target])
        r = self.row
        return None if r.get("mag") is None else r["mag"] + G_FROM.get(r.get("band", ""), 0.0)

    def keep_radius_arcsec(self) -> float:
        """Stars inside this stay on the sensor at any rotation (the inscribed circle less a margin)."""
        return min(self.sensor) * self.pix / 2 - self.cfg.comp_edge_arcsec

    def comparisons(self) -> list[dict]:
        cfg = self.cfg
        gt = self.g_target
        if gt is None:
            return []
        c_t = float(self.bp_rp[self.target]) if self.target is not None else math.nan
        lo, hi = gt + cfg.comp_dg_min, gt + cfg.comp_dg_max
        cand = np.flatnonzero((self.sep >= 30) & (self.sep <= self.keep_radius_arcsec()) & (self.g >= lo) & (self.g <= hi))
        out = []
        for i in cand:
            d = np.hypot(self.dx - self.dx[i], self.dy - self.dy[i])
            crowd = np.flatnonzero((d > 0.1) & (d < cfg.comp_isolation_arcsec) & (self.g < self.g[i] + 2.5))
            if len(crowd):
                continue
            dg = float(self.g[i] - gt)
            dc = float(self.bp_rp[i] - c_t) if math.isfinite(c_t) and math.isfinite(self.bp_rp[i]) else math.nan
            score = abs(dg) / 1.0 + (abs(dc) / 0.4 if math.isfinite(dc) else 1.0)
            out.append({"i": int(i), "dg": round(dg, 2), "dcolor": None if not math.isfinite(dc) else round(dc, 2),
                        "score": round(score, 2)})
        out.sort(key=lambda c: c["score"])
        return out[:cfg.comparisons]

    def neighbours(self) -> list[dict]:
        cfg, r = self.cfg, self.row
        gt = self.g_target
        if gt is None or not r.get("depth_ppt"):
            return []
        rad = cfg.neb_radius_arcmin * 60
        res_arcsec = 2 * cfg.defocus_fwhm_arcsec
        out = []
        for i in np.flatnonzero((self.sep > 0.5) & (self.sep <= rad)):
            if self.target is not None and i == self.target:
                continue
            dg = float(self.g[i] - gt)
            need = needed_depth(r["depth_ppt"], dg)
            pa = math.degrees(math.atan2(self.dx[i], self.dy[i])) % 360
            if need > 1.0:
                status = "too faint"   # cannot make the depth even fully eclipsed
            elif self.sep[i] < res_arcsec:
                status = "blended"     # inside our defocused image of the target: not separable here
            else:
                status = "to check"
            out.append({"i": int(i), "sep_arcsec": round(float(self.sep[i]), 1), "pa_deg": round(pa), "g": round(float(self.g[i]), 2),
                        "dg": round(dg, 2), "needed_pct": round(100 * need, 1), "status": status})
        return out

    # -- the chart ----------------------------------------------------------------------------
    def chart(self, max_stars: int = 700) -> dict:
        """What the GUI draws: offsets (arcsec east, north) from the target, G, BP-RP."""
        gt = self.g_target
        comps = self.comparisons()
        nbs = self.neighbours()
        half = math.hypot(*self.sensor) * self.pix / 2
        show = np.flatnonzero(self.sep <= half)[:max_stars]
        check = [n for n in nbs if n["status"] != "too faint"]
        resolved = [n for n in check if n["status"] == "to check"]
        msg = []
        if self.target is None:
            msg.append("the host is not identified in Gaia within 10″ (positions are offsets from the list's)")
        if nbs:
            msg.append(f"{len(nbs)} Gaia stars within {self.cfg.neb_radius_arcmin:g}′: {len(nbs) - len(check)} too faint to matter, "
                       f"{len(resolved)} to check in the light curve" + (f", {len(check) - len(resolved)} too close to separate" if len(check) > len(resolved) else ""))
        else:
            msg.append(f"no Gaia stars within {self.cfg.neb_radius_arcmin:g}′ bright enough to matter")
        if len(comps) < 3:
            msg.append(f"only {len(comps)} comparison stars: the ensemble will be noisy")
        t = self.target
        return {
            "target": {"g": None if gt is None else round(gt, 2), "found": t is not None,
                       "bp_rp": None if t is None or not math.isfinite(self.bp_rp[t]) else round(float(self.bp_rp[t]), 2),
                       "ra_deg": float(self.ra[t]) if t is not None else self.row["ra_deg"],
                       "dec_deg": float(self.dec[t]) if t is not None else self.row["dec_deg"]},
            "stars": [[round(float(self.dx[i]), 1), round(float(self.dy[i]), 1), round(float(self.g[i]), 2),
                       None if not math.isfinite(self.bp_rp[i]) else round(float(self.bp_rp[i]), 2)] for i in show],
            "comparisons": [{**c, "n": k + 1, "dx": round(float(self.dx[c["i"]]), 1), "dy": round(float(self.dy[c["i"]]), 1),
                             "g": round(float(self.g[c["i"]]), 2), "sep_arcmin": round(float(self.sep[c["i"]]) / 60, 1)}
                            for k, c in enumerate(comps)],
            "neighbours": [{**n, "dx": round(float(self.dx[n["i"]]), 1), "dy": round(float(self.dy[n["i"]]), 1)} for n in nbs],
            "sensor_arcmin": [round(s * self.pix / 60, 1) for s in self.sensor],
            "keep_radius_arcmin": round(self.keep_radius_arcsec() / 60, 1),
            "neb_radius_arcmin": self.cfg.neb_radius_arcmin, "neb_dg_max": round(neb_dg_max(self.row["depth_ppt"] or 1), 1),
            "message": "; ".join(msg),
        }

    def gaia_stars(self) -> am.GaiaStars:
        """The field as astrometry.GaiaStars (rad; epoch 2016 positions back from `year`), for plate solutions."""
        dt = self.year - 2016.0
        dec = self.dec - self.pm[:, 1] / 3.6e6 * dt
        ra = self.ra - self.pm[:, 0] / 3.6e6 * dt / np.maximum(np.cos(np.radians(dec)), 1e-6)
        mas = ARCSEC / 1000
        return am.GaiaStars(np.radians(ra), np.radians(dec), self.g, self.pm[:, 0] * mas, self.pm[:, 1] * mas)


def _safe(name: str) -> str:
    return re.sub(r"[^A-Za-z0-9.+-]+", "_", name)[:60]


class FieldCache:
    """Gaia fields per target, on disk (~/.cache/maxmount/transits/fields): fetched once."""

    def __init__(self, cfg, fetch, cache_dir: Path | None = None):
        self.cfg, self.fetch = cfg, fetch
        base = Path(os.environ.get("XDG_CACHE_HOME") or Path.home() / ".cache")
        self.dir = Path(cache_dir) if cache_dir else base / "maxmount" / "transits" / "fields"

    def get(self, row: dict, pix_arcsec: float, sensor_px: tuple[int, int], now_ns: int | None = None) -> Field:
        cfg = self.cfg
        g_est = None if row.get("mag") is None else row["mag"] + G_FROM.get(row.get("band", ""), 0.0)
        g_t = g_est if g_est is not None else 12.0
        half_diag = math.hypot(*sensor_px) * pix_arcsec / 2 / 60
        g_field = min(max(g_t + cfg.field_g_extra, cfg.solve_g_min), 18.0)
        g_neb = min(g_t + neb_dg_max(row.get("depth_ppt") or 1.0) + 0.5, 21.0)
        path = self.dir / f"{_safe(row['target'])}.json"
        doc = None
        if path.exists():
            try:
                doc = json.loads(path.read_text())
                if doc.get("g_field", 0) < g_field - 0.01 or doc.get("g_neb", 0) < g_neb - 0.01 or doc.get("radius", 0) < half_diag - 0.01:
                    doc = None
            except (OSError, ValueError):
                doc = None
        if doc is None:
            f_text = gaia_query(row["ra_deg"], row["dec_deg"], half_diag + 0.5, g_field, self.fetch)
            n_text = gaia_query(row["ra_deg"], row["dec_deg"], cfg.neb_radius_arcmin + 0.2, g_neb, self.fetch)
            doc = {"name": row["name"], "ra_deg": row["ra_deg"], "dec_deg": row["dec_deg"], "g_field": g_field, "g_neb": g_neb,
                   "radius": half_diag + 0.5, "t": time.time(), "field": f_text, "neb": n_text}
            self.dir.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(doc))
        now = now_ns or time.time_ns()
        year = 1970.0 + now / 1e9 / (365.25 * 86400)
        return Field(row, parse_gaia(doc["field"]), parse_gaia(doc["neb"]), cfg, pix_arcsec, tuple(sensor_px), year)

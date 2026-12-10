# SPDX-License-Identifier: GPL-3.0-or-later
"""Quick-look transit photometry on the Pi (Transits screen, Observe): enough to see whether
the night is working, not for reporting (AstroImageJ reduces the frames for that).

Per frame:
  1. the plate solution against the field's Gaia stars (transitfield.py), on the frame binned
     so a defocused star is ~3 px across: the first frame is solved from the target's
     position; later ones refine the previous solution (the field turns a little between
     frames: the alt-az mount has no derotator, so the rotation seen so far is extrapolated);
  2. the target, the comparisons and the neighbours placed from the solution and re-centred;
  3. aperture photometry at 1.4 x the frame's FWHM, the sky from an annulus.

The light curve: the target over the sum of the comparisons, normalised to the out-of-transit
median. Each comparison is checked against the others (a variable one is dropped). The depth
so far is in-transit against out-of-transit; each neighbour's light curve gives the eclipse it
shows, against the one it would need to be the source (transitfield.needed_depth): cleared
when that is excluded at 3 sigma.

SynthSky makes frames for the simulator: the field's real Gaia stars, defocused, turning with
the parallactic angle, a slowly wandering pointing, scintillation, the transit (a trapezoid)
on the target, photon and read noise.
"""
from __future__ import annotations

import math
import time

import numpy as np

from . import astro, astrometry as am, neosky, platesolve
from .zwo import fits_card

NS = 1_000_000_000
DEG = math.pi / 180
ARCSEC = DEG / 3600


# -- FITS ----------------------------------------------------------------------------------------------
def fits_add_cards(data: bytes, cards: list[tuple[str, object, str]]) -> bytes:
    """The FITS file with these header cards added (replacing any with the same keys)."""
    keys = {k for k, _v, _c in cards}
    pos, kept = 0, []
    while True:
        block = data[pos:pos + 2880]
        if len(block) < 2880:
            raise ValueError("FITS header not terminated")
        pos += 2880
        done = False
        for i in range(36):
            c = block[i * 80:(i + 1) * 80].decode("ascii", "replace")
            k = c[:8].strip()
            if k == "END":
                done = True
                break
            if k and k not in keys:
                kept.append(c)
        if done:
            break
    head = "".join(kept) + "".join(fits_card(*c) for c in cards) + "END".ljust(80)
    head += " " * (-len(head) % 2880)
    return head.encode("ascii") + data[pos:]


def sexagesimal(v: float, hours: bool) -> str:
    x = v / 15 if hours else v
    sign = "-" if x < 0 else ("" if hours else "+")
    x = abs(x)
    d = int(x)
    m = int((x - d) * 60)
    s = (x - d - m / 60) * 3600
    if s >= 59.995:
        s, m = 0.0, m + 1
    if m >= 60:
        m, d = 0, d + 1
    return f"{sign}{d:02d} {m:02d} {s:05.2f}" if hours else f"{sign}{d:02d} {m:02d} {s:04.1f}"


# -- image helpers ----------------------------------------------------------------------------------------
def bin_image(img: np.ndarray, b: int) -> np.ndarray:
    if b <= 1:
        return img.astype(np.float32)
    h, w = img.shape[0] // b * b, img.shape[1] // b * b
    return img[:h, :w].reshape(h // b, b, w // b, b).sum(axis=(1, 3), dtype=np.float32)


def _stamp(img, x, y, r):
    h, w = img.shape
    X, Y = int(round(x)), int(round(y))
    x0, x1, y0, y1 = X - r, X + r + 1, Y - r, Y + r + 1
    if x0 < 0 or y0 < 0 or x1 > w or y1 > h:
        return None
    gy, gx = np.mgrid[y0:y1, x0:x1]
    return img[y0:y1, x0:x1].astype(np.float64), gx, gy


def centroid(img, x, y, r: int, iters: int = 3):
    """Intensity-weighted centroid in a box of half-size r, local background removed."""
    for _ in range(iters):
        s = _stamp(img, x, y, r + 4)
        if s is None:
            return x, y, False
        a, gx, gy = s
        edge = np.concatenate([a[:3].ravel(), a[-3:].ravel(), a[:, :3].ravel(), a[:, -3:].ravel()])
        a = np.clip(a - np.median(edge), 0, None)
        a[(np.abs(gx - x) > r) | (np.abs(gy - y) > r)] = 0
        t = a.sum()
        if t <= 0:
            return x, y, False
        x, y = float((a * gx).sum() / t), float((a * gy).sum() / t)
    return x, y, True


def fwhm_px(img, xy, r: int) -> float:
    """Median FWHM (px) of the stars at xy: from the second moments (a Gaussian's 2.355 sigma)."""
    vals = []
    for x, y in xy:
        s = _stamp(img, x, y, r + 4)
        if s is None:
            continue
        a, gx, gy = s
        edge = np.concatenate([a[:3].ravel(), a[-3:].ravel(), a[:, :3].ravel(), a[:, -3:].ravel()])
        a = a - np.median(edge)
        a[(gx - x) ** 2 + (gy - y) ** 2 > r * r] = 0
        a = np.clip(a, 0, None)
        t = a.sum()
        if t <= 0:
            continue
        var = (a * ((gx - x) ** 2 + (gy - y) ** 2)).sum() / t / 2
        if var > 0:
            vals.append(2.355 * math.sqrt(var))
    return float(np.median(vals)) if vals else math.nan


def aperture(img, x, y, r_ap: float, r_in: float, r_out: float):
    """(flux, its variance from the sky's scatter, sky per px, peak, ok) in ADU."""
    s = _stamp(img, x, y, int(math.ceil(r_out)) + 1)
    if s is None:
        return math.nan, math.nan, math.nan, math.nan, False
    a, gx, gy = s
    d2 = (gx - x) ** 2 + (gy - y) ** 2
    ann = a[(d2 >= r_in * r_in) & (d2 <= r_out * r_out)]
    sky = float(np.median(ann))
    sd = float(1.4826 * np.median(np.abs(ann - sky)))
    inside = d2 <= r_ap * r_ap
    n = int(inside.sum())
    flux = float((a[inside] - sky).sum())
    var = n * sd * sd + (n * sd) ** 2 / max(len(ann), 1)
    return flux, var, sky, float(a[inside].max()), True


def trapezoid(t_ns, mid_ns: int, dur_ns: int, depth: float, tau_frac: float = 0.12) -> np.ndarray:
    """Relative flux of a transit: 1 - depth inside, linear over ingress and egress (tau_frac of the duration)."""
    t = np.asarray(t_ns, float)
    half, tau = dur_ns / 2, max(dur_ns * tau_frac, 1.0)
    x = np.abs(t - mid_ns)
    f = np.clip((half - x) / tau, 0, 1)
    return 1 - depth * f


# -- the plate solution per frame -----------------------------------------------------------------------------
class Tracker:
    """The frames' plate solutions against the field (astrometry.GaiaStars), at full resolution."""

    def __init__(self, stars: am.GaiaStars, scale_rad_px: float, fwhm_px_guess: float, year: float,
                 search_arcsec: float = 900.0):
        self.stars, self.scale, self.year, self.search = stars, scale_rad_px, year, search_arcsec
        self.b = max(1, int(round(fwhm_px_guess / 3)))
        self.sol: platesolve.Solution | None = None
        self.t_ns: int | None = None
        self.rate = 0.0          # roll rate seen so far, rad/s
        self.note = ""

    @staticmethod
    def _rot(cd, a):
        c, s = math.cos(a), math.sin(a)
        return np.array([[c, -s], [s, c]]) @ cd

    def nudge(self, d_east_arcsec: float, d_north_arcsec: float) -> None:
        """The pointing was moved by this (a guide correction): the next frame's centre moves with it."""
        if self.sol is not None:
            self.sol.ra += d_east_arcsec * ARCSEC / max(math.cos(self.sol.dec), 1e-6)
            self.sol.dec += d_north_arcsec * ARCSEC

    def _catalogue_px(self, sol, w: int, h: int, n: int = 60):
        """The brightest field stars' pixels under sol (inside the frame)."""
        ra, dec = self.stars.at_epoch(self.year)
        x, y = am.Wcs(sol, w, h).sky2pix(ra, dec)
        x, y = np.asarray(x, float), np.asarray(y, float)
        inside = np.flatnonzero((x > 3) & (x < w - 4) & (y > 3) & (y < h - 4))[:n]
        return np.stack([x[inside], y[inside]], axis=1)

    def _shift(self, det: np.ndarray, cat: np.ndarray, max_px: float) -> tuple[float, float, int] | None:
        """The translation of the detections against the catalogue: the densest cell of all their
        differences (a vote), refined by the mean of the differences there."""
        if len(det) < 4 or len(cat) < 4:
            return None
        d = (det[:30, None, :2] - cat[None, :, :]).reshape(-1, 2)
        d = d[(np.abs(d) <= max_px).all(axis=1)]
        if len(d) < 4:
            return None
        cell = 2.0
        cells, counts = np.unique(np.floor(d / cell).astype(np.int64), axis=0, return_counts=True)
        mid = (cells[np.argmax(counts)] + 0.5) * cell
        near = d[np.hypot(*(d - mid).T) <= 1.5 * cell]
        if len(near) < max(4, 0.25 * min(len(det), 30)):
            return None
        m = near.mean(axis=0)
        return float(m[0]), float(m[1]), len(near)

    def _agrees(self, sol, det: np.ndarray, w: int, h: int) -> int:
        """How many of the brightest detections have a catalogue star within 1.5 px under sol."""
        cat = self._catalogue_px(sol, w, h, n=200)
        if not len(cat) or not len(det):
            return 0
        top = det[:30, :2]
        dist = np.hypot(top[:, None, 0] - cat[None, :, 0], top[:, None, 1] - cat[None, :, 1]).min(axis=1)
        return int((dist <= 1.5).sum())

    def solve(self, img: np.ndarray, t_ns: int, hint_ra: float, hint_dec: float) -> platesolve.Solution | None:
        b = self.b
        imgb = bin_image(img, b)
        bgb = imgb - platesolve.background(imgb)
        hb, wb = imgb.shape
        det, _noise = am.detect(imgb, max_stars=60)
        need = max(5, int(0.5 * min(len(det), 30)))
        sol = None
        if self.sol is not None:
            dt = (t_ns - self.t_ns) / NS
            pred = platesolve.Solution(True, "predicted", ra=self.sol.ra, dec=self.sol.dec,
                                       cd=self._rot(np.asarray(self.sol.cd) * b, self.rate * dt))
            sh = self._shift(det, self._catalogue_px(pred, wb, hb), max_px=150 * ARCSEC / (self.scale * b))
            if sh is not None:
                # the sky now at the centre is what the prediction put at centre - shift
                cx, cy = (wb - 1) / 2, (hb - 1) / 2
                ra_c, dec_c = am.Wcs(pred, wb, hb).pix2sky(cx - sh[0], cy - sh[1])
                pred = platesolve.Solution(True, "predicted", ra=float(ra_c), dec=float(dec_c), cd=pred.cd)
                r = am.refine_wcs(bgb, pred, self.stars, self.year, g_max=99.0)
                if r.solver == "builtin+gaia" and self._agrees(r, det, wb, hb) >= need:
                    sol, self.note = r, "refined"
        if sol is None:
            s = platesolve.solve(imgb, hint_ra, hint_dec, self.scale * b, search_radius=self.search * ARCSEC, scale_tol=0.08,
                                 year=self.year, stars=self.stars, fit_distortion=False, detections=(det, _noise))
            if not s.ok:
                self.note = s.message
                return None
            r = am.refine_wcs(bgb, s, self.stars, self.year, g_max=99.0)
            s = r if r.solver == "builtin+gaia" else s
            if self._agrees(s, det, wb, hb) < need:
                self.note = "a plate solution that does not fit the brightest stars"
                return None
            sol, self.note = s, "solved"
        full = platesolve.Solution(True, sol.message, ra=sol.ra, dec=sol.dec, cd=np.asarray(sol.cd) / b, stars=sol.stars,
                                   matched=sol.matched, rms_arcsec=sol.rms_arcsec, solver=sol.solver)
        if self.sol is not None:
            d = self._angle(full.cd) - self._angle(self.sol.cd)
            d = (d + math.pi) % (2 * math.pi) - math.pi
            dt = (t_ns - self.t_ns) / NS
            if dt > 0:
                self.rate = d / dt
        self.sol, self.t_ns = full, t_ns
        return full

    @staticmethod
    def _angle(cd) -> float:
        return math.atan2(cd[1, 0], cd[0, 0])


# -- one frame ---------------------------------------------------------------------------------------------------
def measure_frame(img: np.ndarray, sol: platesolve.Solution, ra_rad: np.ndarray, dec_rad: np.ndarray, roles: list[str],
                  fwhm_guess: float, sat_adu: float) -> dict:
    """Photometry of the stars (target first) in one frame with its solution."""
    h, w = img.shape
    wcs = am.Wcs(sol, w, h)
    x, y = wcs.sky2pix(ra_rad, dec_rad)
    x, y = np.asarray(x, float), np.asarray(y, float)
    r_c = int(max(4, round(fwhm_guess)))
    comps = [i for i, r in enumerate(roles) if r == "comp"]
    fw = fwhm_px(img, [(x[i], y[i]) for i in comps[:8]] or [(x[0], y[0])], int(max(6, 2 * fwhm_guess)))
    if not math.isfinite(fw):
        fw = fwhm_guess
    r_ap = float(np.clip(1.4 * fw, 4, 60))
    r_in, r_out = r_ap + 5, r_ap + 5 + max(8.0, r_ap)
    flux, var, sky, peak, ok, xs, ys = [], [], [], [], [], [], []
    for i in range(len(roles)):
        cx, cy, good = centroid(img, x[i], y[i], r_c)
        if not good or math.hypot(cx - x[i], cy - y[i]) > max(r_ap, 6):
            cx, cy = x[i], y[i]  # too faint to centroid, or a wrong peak: the solution's place
        f, v, s, p, g = aperture(img, cx, cy, r_ap, r_in, r_out)
        flux.append(f); var.append(v); sky.append(s); peak.append(p); ok.append(g)
        xs.append(cx); ys.append(cy)
    return {"flux": np.array(flux), "var": np.array(var), "sky": np.array(sky), "peak": np.array(peak),
            "ok": np.array(ok) & np.isfinite(flux), "sat": np.array(peak) >= sat_adu,
            "x": np.array(xs), "y": np.array(ys), "fwhm_px": fw, "r_ap": r_ap}


# -- the light curve ----------------------------------------------------------------------------------------------
class LightCurve:
    """Frames measured so far, and what they show."""

    def __init__(self, names: list[str], roles: list[str], row: dict, needed: dict[int, float], egain: float,
                 read_e: float):
        self.names, self.roles, self.row, self.needed = names, roles, row, needed
        self.egain, self.read_e = egain, read_e
        self.t: list[int] = []
        self.bjd: list[float] = []
        self.airmass: list[float] = []
        self.fwhm: list[float] = []
        self.sky: list[float] = []
        self.F: list[np.ndarray] = []
        self.V: list[np.ndarray] = []
        self.OK: list[np.ndarray] = []
        self.SAT: list[np.ndarray] = []
        self.xy: list[tuple[float, float]] = []

    def add(self, t_mid_ns: int, bjd: float, airmass: float, m: dict, fwhm_arcsec: float) -> None:
        self.t.append(int(t_mid_ns)); self.bjd.append(float(bjd)); self.airmass.append(float(airmass))
        self.fwhm.append(float(fwhm_arcsec)); self.sky.append(float(m["sky"][0]))
        # variance (ADU^2): the star's photons, and the sky's scatter (read noise included) over the aperture
        var = np.clip(m["flux"], 0, None) / self.egain + m["var"]
        self.F.append(m["flux"]); self.V.append(var); self.OK.append(m["ok"]); self.SAT.append(m["sat"])
        self.xy.append((float(m["x"][0]), float(m["y"][0])))

    def __len__(self):
        return len(self.t)

    def _arrays(self):
        return (np.array(self.t, np.int64), np.vstack(self.F), np.vstack(self.V), np.vstack(self.OK), np.vstack(self.SAT))

    def summary(self, bin_min: float = 10.0) -> dict:
        r = self.row
        if not self.t:
            return {"n": 0}
        t, F, V, OK, SAT = self._arrays()
        comps = [i for i, x in enumerate(self.roles) if x == "comp"]
        bad_comp: dict[int, str] = {}
        for i in comps:
            if SAT[:, i].mean() > 0.2:
                bad_comp[i] = "saturated"
            elif (~OK[:, i]).mean() > 0.3:
                bad_comp[i] = "off the frame"
        out_mask = (t < r["ingress_ns"]) | (t > r["egress_ns"])
        comp_rms = {}
        for _ in range(2):  # drop a variable comparison, once
            use = [i for i in comps if i not in bad_comp]
            if len(use) < 2:
                break
            for i in use:
                others = [j for j in use if j != i]
                rel = F[:, i] / F[:, others].sum(axis=1)
                rel = rel / np.nanmedian(rel)
                comp_rms[i] = float(np.nanstd(rel) * 1000)
            vals = [comp_rms[i] for i in use]
            med = float(np.median(vals))
            worst = max(use, key=lambda i: comp_rms[i])
            if len(use) >= 4 and comp_rms[worst] > max(3 * med, med + 5) and len(t) >= 10:
                bad_comp[worst] = f"variable? {comp_rms[worst]:.1f} ppt rms against the others"
            else:
                break
        use = [i for i in comps if i not in bad_comp]
        res = {"n": len(t), "comps_used": len(use), "comp_check": [
            {"name": self.names[i], "rms_ppt": round(comp_rms.get(i, math.nan), 2) if i in comp_rms else None,
             "dropped": bad_comp.get(i)} for i in comps]}
        if not use:
            res["message"] = "no usable comparison stars"
            return res
        ens = F[:, use].sum(axis=1)
        ens_var = V[:, use].sum(axis=1)
        good = OK[:, 0] & np.all(OK[:, use], axis=1) & (ens > 0) & (F[:, 0] > 0)

        def rel_curve(i):
            rel = F[:, i] / ens
            err = rel * np.sqrt(V[:, i] / np.maximum(F[:, i], 1e-9) ** 2 + ens_var / ens ** 2)
            g = good & OK[:, i] & (F[:, i] > 0)
            base = g & out_mask
            norm = np.nanmedian(rel[base]) if base.sum() >= 3 else (np.nanmedian(rel[g]) if g.any() else math.nan)
            return rel / norm, err / norm, g

        rel, err, g = rel_curve(0)
        res.update({"t_ns": [int(x) for x in t], "rel": np.round(rel, 5).tolist(), "err": np.round(err, 5).tolist(),
                    "good": g.tolist(), "airmass": np.round(self.airmass, 3).tolist(), "fwhm_arcsec": np.round(self.fwhm, 2).tolist(),
                    "sky_adu": np.round(self.sky, 1).tolist(), "saturated": bool(SAT[:, 0].any())})
        # Scatter out of transit, per frame and per bin.
        o = g & out_mask
        if o.sum() >= 5:
            res["rms_ppt"] = round(float(np.std(rel[o] - np.median(rel[o]))) * 1000, 2)
        # Bins.
        step = bin_min * 60 * NS
        bt, bv, be = [], [], []
        if g.any():
            t0 = t[g].min()
            k = (t - t0) // step
            for kk in np.unique(k[g]):
                s = g & (k == kk)
                if s.sum() >= 2:
                    bt.append(int(t[s].mean())); bv.append(float(rel[s].mean())); be.append(float(rel[s].std() / math.sqrt(s.sum())))
        res["bins"] = {"t_ns": bt, "rel": np.round(bv, 5).tolist(), "err": np.round(be, 5).tolist(), "minutes": bin_min}
        if len(bv) >= 4:
            ob = np.array([(x < r["ingress_ns"]) or (x > r["egress_ns"]) for x in bt])
            if ob.sum() >= 3:
                res["rms_bin_ppt"] = round(float(np.std(np.array(bv)[ob])) * 1000, 2)
        res["depth"] = self._depth(t, rel, g)
        res["neighbours"] = []
        for i, role in enumerate(self.roles):
            if role != "neighbour":
                continue
            rn, _en, gn = rel_curve(i)
            d = self._depth(t, rn, gn)
            need = self.needed.get(i, math.nan)
            if d.get("ppt") is None:
                verdict = "not enough data"
            elif need * 1000 - d["ppt"] > 3 * d["sigma_ppt"]:
                verdict = "cleared"
            elif d["ppt"] > 3 * d["sigma_ppt"] and abs(d["ppt"] - need * 1000) < 3 * d["sigma_ppt"] + 0.3 * need * 1000:
                verdict = "eclipsing? the depth it needs"
            else:
                verdict = "not cleared yet"
            res["neighbours"].append({"name": self.names[i], "depth_ppt": d.get("ppt"), "sigma_ppt": d.get("sigma_ppt"),
                                      "needed_ppt": round(need * 1000, 1), "verdict": verdict})
        return res

    def _depth(self, t, rel, g) -> dict:
        r = self.row
        inn = g & (t >= r["ingress_ns"] + 0.1 * (r["egress_ns"] - r["ingress_ns"])) & (t <= r["egress_ns"] - 0.1 * (r["egress_ns"] - r["ingress_ns"]))
        out = g & ((t < r["ingress_ns"]) | (t > r["egress_ns"]))
        if inn.sum() < 3 or out.sum() < 3:
            return {"ppt": None, "n_in": int(inn.sum()), "n_out": int(out.sum())}
        a, b = rel[inn], rel[out]
        d = 1 - a.mean() / b.mean()
        sd = float(np.std(b)) or 1e-4
        sig = math.sqrt(sd ** 2 / len(a) + sd ** 2 / len(b))
        return {"ppt": round(d * 1000, 2), "sigma_ppt": round(sig * 1000, 2), "n_in": int(inn.sum()), "n_out": int(out.sum())}

    def csv(self) -> str:
        """Per frame: times, conditions, the target's relative flux and every star's raw flux (ADU)."""
        if not self.t:
            return ""
        s = self.summary()
        t, F, V, OK, _ = self._arrays()
        head = ["JD_UTC_mid", "BJD_TDB_mid", "airmass", "fwhm_arcsec", "sky_adu", "rel_flux", "rel_err", "x_target", "y_target"]
        head += [f"flux_{n}" for n in self.names] + [f"err_{n}" for n in self.names]
        lines = [",".join(head)]
        rel = s.get("rel") or [math.nan] * len(t)
        err = s.get("err") or [math.nan] * len(t)
        for k in range(len(t)):
            jd = t[k] / NS / 86400 + astro.UNIX_EPOCH_JD
            vals = [f"{jd:.6f}", f"{self.bjd[k]:.6f}", f"{self.airmass[k]:.4f}", f"{self.fwhm[k]:.2f}", f"{self.sky[k]:.1f}",
                    f"{rel[k]:.6f}", f"{err[k]:.6f}", f"{self.xy[k][0]:.2f}", f"{self.xy[k][1]:.2f}"]
            vals += [f"{v:.1f}" for v in F[k]] + [f"{math.sqrt(max(v, 0)):.1f}" for v in V[k]]
            lines.append(",".join(vals))
        return "\n".join(lines) + "\n"


# -- the simulator's sky ---------------------------------------------------------------------------------------------
class SynthSky:
    """Frames of the field as the C8 + ASI533MM would take them (see the module docstring)."""

    def __init__(self, field, row: dict, site, cfg, acq, pix_arcsec: float, sensor_px: tuple[int, int], seed: int = 3):
        self.field, self.row, self.site, self.cfg, self.acq = field, row, site, cfg, acq
        self.scale = pix_arcsec * ARCSEC
        self.w, self.h = sensor_px
        self.rng = np.random.default_rng(seed)
        self.point = self.rng.normal(0, 25, 2)   # pointing error, arcsec east, north
        self.roll0 = self.rng.uniform(0, 360) * DEG
        self.egain = cfg.full_well_e / 65536
        t = field.target
        self.ra0 = math.radians(field.ra[t] if t is not None else row["ra_deg"])
        self.dec0 = math.radians(field.dec[t] if t is not None else row["dec_deg"])
        self.sig = cfg.defocus_fwhm_arcsec / pix_arcsec / 2.355
        yy, xx = np.mgrid[-int(4 * self.sig) - 1:int(4 * self.sig) + 2, -int(4 * self.sig) - 1:int(4 * self.sig) + 2]
        self._yy, self._xx = yy, xx

    def north_angle(self, t_ns: int) -> float:
        """The angle of north in the alt-az frame (what turns the field on a fixed sensor)."""
        d = 30 * ARCSEC
        az, el = astro.observed_from_icrs(np.int64(t_ns), self.site, np.array([self.ra0, self.ra0]),
                                          np.array([self.dec0, self.dec0 + d]))
        az, el = np.atleast_1d(az), np.atleast_1d(el)
        dx = ((az[1] - az[0] + math.pi) % (2 * math.pi) - math.pi) * math.cos(el[0])
        return math.atan2(dx, el[1] - el[0])

    def guide(self, d_east_arcsec: float, d_north_arcsec: float) -> None:
        self.point -= np.array([d_east_arcsec, d_north_arcsec])

    def frame(self, t_start_ns: int, exp_s: float) -> tuple[np.ndarray, dict]:
        cfg, acq, f = self.cfg, self.acq, self.field
        t_mid = t_start_ns + int(exp_s / 2 * NS)
        self.point += self.rng.normal(0, 0.8, 2)          # the pointing wanders
        roll = self.roll0 + self.north_angle(t_mid)
        c, s = math.cos(roll), math.sin(roll)
        cd = self.scale * np.array([[-c, s], [s, c]])
        icd = np.linalg.inv(cd)
        ra_c = self.ra0 + self.point[0] * ARCSEC / math.cos(self.dec0)
        dec_c = self.dec0 + self.point[1] * ARCSEC
        ra, dec = np.radians(f.ra), np.radians(f.dec)
        xi, eta, den = platesolve.tan_project(ra_c, dec_c, ra, dec)
        x = icd[0, 0] * xi + icd[0, 1] * eta + (self.w - 1) / 2
        y = icd[1, 0] * xi + icd[1, 1] * eta + (self.h - 1) / 2
        _az, el = astro.observed_from_icrs(np.int64(t_mid), self.site, self.ra0, self.dec0)
        X = float(neosky.airmass(np.array([float(el)]))[0])
        zp = acq.zp_mag - cfg.filter_loss_mag - neosky.K_V * (X - 1)
        e = 10 ** (-0.4 * (f.g - zp)) * exp_s
        scint = 1.5 * 0.09 * cfg.aperture_cm ** (-2 / 3) * X ** 1.75 * math.exp(-self.site.height_m / 8000) / math.sqrt(2 * exp_s)
        e = e * (1 + self.rng.normal(0, scint, len(e)))
        if f.target is not None:
            r = self.row
            e[f.target] *= float(trapezoid([t_mid], r["mid_ns"], r["egress_ns"] - r["ingress_ns"], (r["depth_ppt"] or 0) / 1000)[0])
        sky_e = 10 ** (-0.4 * (acq.sky_mag_arcsec2 - zp)) * (self.scale / ARCSEC) ** 2 * exp_s
        img = np.full((self.h, self.w), sky_e, np.float64)
        m = (den > 0) & (x > -20) & (x < self.w + 20) & (y > -20) & (y < self.h + 20)
        norm = 1 / (2 * math.pi * self.sig ** 2)
        for xi_, yi_, ei in zip(x[m], y[m], e[m]):
            X0, Y0 = int(round(xi_)), int(round(yi_))
            gx, gy = self._xx + X0, self._yy + Y0
            prof = ei * norm * np.exp(-0.5 * ((gx - xi_) ** 2 + (gy - yi_) ** 2) / self.sig ** 2)
            ok = (gx >= 0) & (gx < self.w) & (gy >= 0) & (gy < self.h)
            np.add.at(img, (gy[ok], gx[ok]), prof[ok])
        img = self.rng.poisson(img).astype(np.float64) + self.rng.normal(0, cfg.read_noise_e, img.shape)
        adu = np.clip(img / self.egain + 200, 0, 65535).astype(np.uint16)
        hdr = {"DATE-OBS": time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(t_start_ns / NS)) + f".{t_start_ns % NS // 1_000_000:03d}",
               "EXPTIME": float(exp_s), "XPIXSZ": 3.76, "YPIXSZ": 3.76, "XBINNING": 1, "YBINNING": 1, "GAIN": float(cfg.gain),
               "INSTRUME": "synthetic ASI533MM (simulator)", "IMAGETYP": "Light Frame", "TIMESYS": "UTC"}
        return adu, hdr

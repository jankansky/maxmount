# SPDX-License-Identifier: GPL-3.0-or-later
"""Focus metrics for autofocus: the stars' half-flux radius (HFR), and the V-curve fit.

star_hfr: stars are the local maxima more than snr_min times the noise (MAD) above the
background (median), the brightest max_stars of them at least 2 radii apart, not touching
the frame's edge or saturated; each one's HFR is sum(r I) / sum(I) of the background-
subtracted light within 3 times a first estimate (at least 6 px, at most radius; unclipped,
so the noise does not bias it). The median over the stars is the metric (px).

fit_vcurve: near focus a star's size grows linearly with the distance from best focus and
levels off at the seeing, so metric^2 = a (x - best)^2 + c is a parabola in x: a linear
least-squares fit, weighted towards the lower (better-measured) points.

donuts: far from focus each star is the image of the C8's pupil, a ring of light around the
secondary's shadow. The ring is found where the frame, smoothed over the expected radius,
peaks; its edge is half the ring's level; the outer disc is everything not reached from the
window's edge, the hole is the dark part inside it. Centroids and radii come from those masks
(the edge pixels weighted by how far they are above or below the half level, for sub-pixel
centres). The hole's offset from the disc's centre is the collimation signal.

collimation: decentring the secondary (miscollimation) adds coma; coma shifts the ring's
outer edge more than its inner edge, so the hole moves off centre the same way on both sides
of focus. The corrector's own field coma grows linearly away from the axis, radially; a fit
of offset = c + k * field position over the stars separates the two: c is the collimation.
The donuts' radii also say where each star focuses: a sensor tilt is a linear trend of best
focus across the field.
"""
from __future__ import annotations

import math

import numpy as np


def _local_max(a: np.ndarray) -> np.ndarray:
    p = np.pad(a, 1, mode="edge")
    h, w = a.shape
    m = np.ones_like(a, dtype=bool)
    for dy in (0, 1, 2):
        for dx in (0, 1, 2):
            if dy == 1 and dx == 1:
                continue
            m &= a >= p[dy:dy + h, dx:dx + w]
    return m


def star_hfr(frame: np.ndarray, max_stars: int = 12, snr_min: float = 20.0, radius: int = 24,
             saturation: float | None = None) -> dict:
    a = (frame if frame.ndim == 2 else frame.mean(axis=2)).astype(np.float32)
    h, w = a.shape
    step = max(1, int(math.sqrt(a.size / 250_000)))
    sub = a[::step, ::step]
    bg = float(np.median(sub))
    noise = 1.4826 * float(np.median(np.abs(sub - bg))) + 1e-3
    # Smooth 3 x 3 for peak finding (defocused stars are flat-topped and noisy).
    p = np.pad(a, 1, mode="edge")
    sm = sum(p[dy:dy + h, dx:dx + w] for dy in range(3) for dx in range(3)) / 9.0
    cand = (sm > bg + snr_min * noise / 3.0) & _local_max(sm)
    ys, xs = np.nonzero(cand)
    if len(ys) == 0:
        return {"ok": False, "hfr": float("nan"), "stars": 0, "snr": 0.0}
    order = np.argsort(sm[ys, xs])[::-1]
    picked: list[tuple[int, int]] = []
    hfrs, snrs = [], []
    yy, xx = np.mgrid[-radius:radius + 1, -radius:radius + 1]
    rr = np.hypot(yy, xx)
    inside = rr <= radius
    for k in order:
        y, x = int(ys[k]), int(xs[k])
        if y < radius or x < radius or y >= h - radius or x >= w - radius:
            continue
        if any((y - py) ** 2 + (x - px) ** 2 < (2 * radius) ** 2 for py, px in picked):
            continue
        win = a[y - radius:y + radius + 1, x - radius:x + radius + 1]
        if saturation is not None and float(win.max()) >= saturation:
            continue
        ring = win[(rr > radius - 3) & inside]
        lb = float(np.median(ring))
        v = np.clip(win - lb, 0, None) * inside
        tot = float(v.sum())
        if tot <= 0:
            continue
        # Re-centre on the light (positive part), then the HFR about the centroid from the
        # unclipped light: clipping the noise to positive values would push the HFR outward.
        cy, cx = float((v * yy).sum() / tot), float((v * xx).sum() / tot)
        r = np.hypot(yy - cy, xx - cx)
        # Within 3x a first estimate (at least 6 px): far out the window holds only noise.
        hfr0 = float((v * r).sum() / tot)
        near = r <= max(6.0, 3.0 * hfr0)
        u = (win - lb) * near
        tot_u = float(u.sum())
        if tot_u <= 0:
            continue
        hfr = float((u * r).sum() / tot_u)
        tot = tot_u
        snr = tot / (noise * math.sqrt(float(inside.sum())))
        if snr < snr_min:
            continue
        picked.append((y, x))
        hfrs.append(hfr)
        snrs.append(snr)
        if len(picked) >= max_stars:
            break
    if not hfrs:
        return {"ok": False, "hfr": float("nan"), "stars": 0, "snr": 0.0}
    return {"ok": True, "hfr": float(np.median(hfrs)), "stars": len(hfrs), "snr": float(np.median(snrs))}


def fit_vcurve(x, m) -> dict:
    """Best focus from metric m at positions x: metric^2 = a (x - best)^2 + c. Returns best,
    a, c, the metric at best and whether the minimum lies inside the measured range."""
    x, m = np.asarray(x, float), np.asarray(m, float)
    ok = np.isfinite(m) & (m > 0)
    x, m = x[ok], m[ok]
    if len(x) < 4:
        return {"ok": False, "why": f"only {len(x)} usable points"}
    x0, sc = float(x.mean()), float(np.ptp(x)) or 1.0
    u = (x - x0) / sc
    y = m * m
    wts = 1.0 / np.maximum(m, 1e-3) ** 2  # the lower points matter most for the minimum
    A = np.stack([u * u, u, np.ones_like(u)], axis=1)
    coef, *_ = np.linalg.lstsq(A * wts[:, None], y * wts, rcond=None)
    qa, qb, qc = (float(v) for v in coef)
    if qa <= 0:
        return {"ok": False, "why": "no minimum in the measured range (the curve does not turn up on both sides)"}
    ub = -qb / (2 * qa)
    best = x0 + ub * sc
    c = qc - qb * qb / (4 * qa)
    a = qa / sc ** 2
    inside = float(x.min()) <= best <= float(x.max())
    return {"ok": True, "best": best, "a": a, "c": c, "metric": math.sqrt(max(c, 0.0)), "inside": inside,
            "rms": float(np.sqrt(np.mean((np.sqrt(np.clip(A @ coef, 0, None)) - m) ** 2)))}


def _box_mean(a: np.ndarray, k: int) -> np.ndarray:
    """Mean over a k x k box (k odd), same shape (edges padded)."""
    r = k // 2
    p = np.pad(a, r + 1, mode="edge").astype(np.float64)
    c = p.cumsum(0).cumsum(1)
    h, w = a.shape
    s = c[k:k + h, k:k + w] - c[0:h, k:k + w] - c[k:k + h, 0:w] + c[0:h, 0:w]
    return (s / (k * k)).astype(np.float32)


def _outside(dark: np.ndarray) -> np.ndarray:
    """The dark pixels connected (4-neighbour) to the window's edge."""
    reach = np.zeros_like(dark)
    reach[0, :], reach[-1, :], reach[:, 0], reach[:, -1] = dark[0, :], dark[-1, :], dark[:, 0], dark[:, -1]
    while True:
        g = reach.copy()
        g[1:, :] |= reach[:-1, :]
        g[:-1, :] |= reach[1:, :]
        g[:, 1:] |= reach[:, :-1]
        g[:, :-1] |= reach[:, 1:]
        g &= dark
        if (g == reach).all():
            return reach
        reach = g


def donuts(frame: np.ndarray, radius_px: float, max_stars: int = 12, snr_min: float = 30.0,
           saturation: float | None = None) -> list[dict]:
    """Defocused stars (rings around the secondary's shadow) in frame, expected about
    radius_px in radius (found from half to twice that). Each: x, y (the outer disc's centre,
    px), radius, hole_radius, dx, dy (the hole's centre minus the disc's, px), ellipticity
    (1 - minor/major of the disc) and its angle (deg, x right, y down), snr."""
    a = (frame if frame.ndim == 2 else frame.mean(axis=2)).astype(np.float32)
    h, w = a.shape
    R = max(4.0, float(radius_px))
    step = max(1, int(math.sqrt(a.size / 250_000)))
    sub = a[::step, ::step]
    bg = float(np.median(sub))
    noise = 1.4826 * float(np.median(np.abs(sub - bg))) + 1e-3
    # Candidates: peaks of the frame smoothed over the disc (a donut is brightest there).
    s = max(1, int(R // 4))
    H2, W2 = h // s, w // s
    small = a[:H2 * s, :W2 * s].reshape(H2, s, W2, s).mean(axis=(1, 3))
    k = max(3, int(round(1.4 * R / s)) | 1)
    sm = _box_mean(small, k)
    cand = (sm - bg > 8.0 * noise / (k * s)) & _local_max(sm)
    ys, xs = np.nonzero(cand)
    order = np.argsort(sm[ys, xs])[::-1]
    hw = int(2.2 * R) + 4
    out: list[dict] = []
    yy, xx = np.mgrid[-hw:hw + 1, -hw:hw + 1].astype(np.float32)
    for i in order:
        y, x = int((ys[i] + 0.5) * s), int((xs[i] + 0.5) * s)
        if y < hw or x < hw or y >= h - hw or x >= w - hw:
            continue
        if any((y - d["_y"]) ** 2 + (x - d["_x"]) ** 2 < (2 * hw) ** 2 for d in out):
            continue
        win = a[y - hw:y + hw + 1, x - hw:x + hw + 1]
        if saturation is not None and float(win.max()) >= saturation:
            continue
        edge = np.concatenate([win[:2].ravel(), win[-2:].ravel(), win[:, :2].ravel(), win[:, -2:].ravel()])
        v = win - float(np.median(edge))
        p = np.pad(v, 1, mode="edge")
        vs = sum(p[dy:dy + 2 * hw + 1, dx:dx + 2 * hw + 1] for dy in range(3) for dx in range(3)) / 9.0
        level = float(np.percentile(vs, 99))
        if level < 5 * noise / 3:
            continue
        t = 0.5 * level
        lit = vs > t
        if lit[0].any() or lit[-1].any() or lit[:, 0].any() or lit[:, -1].any():
            continue  # clipped, or a neighbour in the window
        outside = _outside(~lit)
        filled = ~outside
        hole = filled & ~lit
        m = np.clip((vs - t) / (0.5 * level) + 0.5, 0.0, 1.0)
        F = np.where(outside, m, 1.0)        # the disc, soft at its outer edge
        Hm = np.where(hole, 1.0 - m, 0.0)    # the hole, soft at its edge
        fa, ha = float(F.sum()), float(Hm.sum())
        ro, rh = math.sqrt(fa / math.pi), math.sqrt(ha / math.pi)
        if ro < 4 or ro < 0.5 * R or ro > 2.0 * R or rh < 0.1 * ro or rh > 0.8 * ro:
            continue
        cx, cy = float((F * xx).sum() / fa), float((F * yy).sum() / fa)
        hx, hy = float((Hm * xx).sum() / ha), float((Hm * yy).sum() / ha)
        mxx = float((F * (xx - cx) ** 2).sum() / fa)
        myy = float((F * (yy - cy) ** 2).sum() / fa)
        mxy = float((F * (xx - cx) * (yy - cy)).sum() / fa)
        tr, det = mxx + myy, mxx * myy - mxy * mxy
        disc = math.sqrt(max(tr * tr / 4 - det, 0.0))
        l1, l2 = tr / 2 + disc, max(tr / 2 - disc, 1e-9)
        ell = 1.0 - math.sqrt(l2 / l1)
        ang = 0.5 * math.degrees(math.atan2(2 * mxy, mxx - myy))
        lit_n = float(filled.sum())
        snr = float(v[filled].sum()) / (noise * math.sqrt(max(lit_n, 1.0)))
        if snr < snr_min:
            continue
        out.append({"x": x + cx, "y": y + cy, "radius": ro, "hole_radius": rh, "dx": hx - cx, "dy": hy - cy,
                    "ellipticity": ell, "angle_deg": ang, "snr": snr, "_x": x, "_y": y})
        if len(out) >= max_stars:
            break
    for d in out:
        del d["_x"], d["_y"]
    return out


def collimation(sides: dict, width: float, height: float, f_ratio: float, pixel_um: float) -> dict:
    """Collimation and sensor tilt from donuts on both sides of focus. sides: {"below": (pos,
    [donut...]), "above": (pos, [donut...])}, pos the focuser position (steps), donut
    coordinates in sensor px (pixel_um each) on a width x height sensor.

    Returns offset (the hole's offset over the disc's radius, the corrector's field coma
    removed; 0 is collimated) and its direction on the sensor, per side and combined;
    field_coma (the same per half sensor width); obstruction; ellipticity (astigmatism shows
    as ellipses turned 90 deg between the sides); um_per_step (at the focal plane: the donuts'
    size against the steps between the sides); tilt_steps and tilt_um (best focus from edge
    to edge of the sensor width, in the direction tilt_angle_deg where best focus is at
    larger steps)."""
    half = width / 2.0
    res: dict = {"ok": False, "sides": {}}
    every = []
    for name in ("below", "above"):
        pos, ds = sides.get(name, (None, []))
        if not ds:
            continue
        u = np.array([(d["x"] - width / 2) / half for d in ds])
        v = np.array([(d["y"] - height / 2) / half for d in ds])
        ox = np.array([d["dx"] / d["radius"] for d in ds])
        oy = np.array([d["dy"] / d["radius"] for d in ds])
        keep = np.ones(len(ds), bool)
        for _ in range(3):  # blended stars and the like: clipped
            uk, vk = u[keep], v[keep]
            if keep.sum() >= 4 and np.ptp(np.hypot(uk, vk)) > 0.2:
                A = np.zeros((2 * int(keep.sum()), 3))
                A[0::2, 0], A[1::2, 1] = 1, 1
                A[0::2, 2], A[1::2, 2] = uk, vk
                sol, *_ = np.linalg.lstsq(A, np.stack([ox[keep], oy[keep]], 1).ravel(), rcond=None)
                c, kc = (float(sol[0]), float(sol[1])), float(sol[2])
                kk = kc
            else:
                c, kc, kk = (float(np.median(ox[keep])), float(np.median(oy[keep]))), float("nan"), 0.0
            resid = np.hypot(ox - c[0] - kk * u, oy - c[1] - kk * v)
            lim = max(3 * 1.4826 * float(np.median(resid[keep])), 0.02)
            new = resid <= lim
            if new.sum() == 0 or (new == keep).all():
                break
            keep = new
        for d, k in zip(ds, keep):
            d["rejected"] = not bool(k)
        ds = [d for d in ds if not d["rejected"]]
        u, v = u[keep], v[keep]
        r0 = float(np.median([d["radius"] for d in ds]))
        res["sides"][name] = {"pos": pos, "n": len(ds), "offset": (c[0], c[1]), "field_coma": kc, "radius": r0,
                              "obstruction": float(np.median([d["hole_radius"] / d["radius"] for d in ds])),
                              "ellipticity": float(np.median([d["ellipticity"] for d in ds]))}
        every += [(name, pos, d, ui, vi) for d, ui, vi in zip(ds, u, v)]
    S = res["sides"]
    if not S:
        res["message"] = "no defocused stars measured"
        return res
    n = sum(s["n"] for s in S.values())
    cx = sum(s["offset"][0] * s["n"] for s in S.values()) / n
    cy = sum(s["offset"][1] * s["n"] for s in S.values()) / n
    kcs = [s["field_coma"] for s in S.values() if math.isfinite(s["field_coma"])]
    res.update(ok=True, n=n, offset=math.hypot(cx, cy), offset_angle_deg=math.degrees(math.atan2(cy, cx)),
               field_coma=float(np.mean(kcs)) if kcs else float("nan"),
               obstruction=float(np.median([s["obstruction"] for s in S.values()])),
               ellipticity=float(np.median([s["ellipticity"] for s in S.values()])))
    res["um_per_step"] = res["tilt_steps"] = res["tilt_um"] = res["tilt_angle_deg"] = float("nan")
    if "below" in S and "above" in S and S["above"]["pos"] != S["below"]["pos"]:
        span = float(S["above"]["pos"] - S["below"]["pos"])
        # Disc radius per step of defocus (the two sides together span the two radii).
        rps = (S["above"]["radius"] + S["below"]["radius"]) / span
        # The disc's diameter is the defocus over the f-ratio.
        res["um_per_step"] = 2 * rps * pixel_um * f_ratio
        # Each star's own best focus: above it, radius = rps (pos - best); below, rps (best - pos).
        bu, bv, bb = [], [], []
        for name, pos, d, ui, vi in every:
            bb.append(pos - d["radius"] / rps if name == "above" else pos + d["radius"] / rps)
            bu.append(ui)
            bv.append(vi)
        if len(bb) >= 3 and np.ptp(bu) + np.ptp(bv) > 0.3:
            bu, bv, bb = np.array(bu), np.array(bv), np.array(bb)
            A = np.stack([np.ones(len(bb)), bu, bv], 1)
            if len(bb) >= 6:  # field curvature: a radial term
                A = np.concatenate([A, (bu ** 2 + bv ** 2)[:, None]], 1)
            keep = np.ones(len(bb), bool)
            for _ in range(3):
                sol, *_ = np.linalg.lstsq(A[keep], bb[keep], rcond=None)
                resid = np.abs(A @ sol - bb)
                new = resid <= max(3 * 1.4826 * float(np.median(resid[keep])), 1.0)
                if new.sum() < A.shape[1] + 1 or (new == keep).all():
                    break
                keep = new
            g = math.hypot(sol[1], sol[2])
            res["tilt_steps"] = 2 * g           # u runs -1 .. 1 across the width
            res["tilt_um"] = 2 * g * res["um_per_step"]
            res["tilt_angle_deg"] = math.degrees(math.atan2(sol[2], sol[1]))
    res["stars"] = [{"side": name, **d} for name, _pos, d, _u, _v in every]
    res["rejected"] = [{"side": name, **d} for name in S for d in sides[name][1] if d.get("rejected")]
    return res

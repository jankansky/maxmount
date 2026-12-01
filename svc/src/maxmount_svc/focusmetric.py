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

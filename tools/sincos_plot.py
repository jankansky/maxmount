#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Plots a tools/sincos_log.py recording and prints the levels (needs numpy and matplotlib;
on the Pi the system python3 has both).

    python3 tools/sincos_plot.py in.csv out.png "title" [--lines-per-rev N]

Panels: the Lissajous figure against the ADC range, both signals over one encoder line
(slow samples only: the two reads within 120 counts of each other), the level distribution
while moving, and the motion. Printed: each channel's range and share of samples pinned at
the top or bottom, and a sine fit against the drive's interpolated phase (position
interpolated to each read) with its residual as an electrical phase error.
A line is 1024 counts (4 x 256 interpolation, SINCOS_FRACT 8).
"""
from __future__ import annotations

import argparse
import csv

import numpy as np

LINE, FULL, MID = 1024, 65520, 32752  # counts per line; 12-bit ADC << 4; factory SINOFF/COSOFF


def load(path):
    r = list(csv.DictReader(open(path)))
    col = lambda k: np.array([float(x[k]) for x in r])  # noqa: E731
    return col("t0"), col("apos0"), col("ad3"), col("ad6"), col("t1"), col("apos1")


def phase_fit(p0, p1, v, frac, slow):
    """Sine fit of one channel against the interpolated phase; returns centre, amplitude,
    residual rms in counts and as electrical degrees (where the slope is useful)."""
    p = p0 + frac * (p1 - p0)
    ph = np.mod(p, LINE) / LINE * 2 * np.pi
    m = slow & (v < FULL - 2000) & (v > 9000)  # unclipped, away from the turning points
    if m.sum() < 10:
        return None
    X = np.c_[np.ones(m.sum()), np.sin(ph[m]), np.cos(ph[m])]
    co, *_ = np.linalg.lstsq(X, v[m], rcond=None)
    amp = np.hypot(co[1], co[2])
    res = v[m] - X @ co
    slope = amp * np.abs(np.cos(ph[m] + np.arctan2(co[2], co[1])))
    ok = slope > 0.5 * amp
    return co[0], amp, float(np.sqrt(np.mean(res ** 2))), float(np.degrees(np.sqrt(np.mean((res[ok] / slope[ok]) ** 2))))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv"), ap.add_argument("png"), ap.add_argument("title")
    ap.add_argument("--lines-per-rev", type=float, default=11840)
    a_ = ap.parse_args()
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t0, p0, a, b, t1, p1 = load(a_.csv)
    cpd = a_.lines_per_rev * LINE / 360
    moving = np.r_[False, np.abs(np.diff(p0)) > 20]
    slow = moving & (np.abs(p1 - p0) < 120)
    ph = np.mod((p0 + p1) / 2, LINE) / LINE * 360
    fig, ax = plt.subplots(2, 2, figsize=(13, 10))
    fig.suptitle(a_.title, fontsize=13)
    A = ax[0, 0]
    A.scatter(a[moving], b[moving], s=2, c="0.6", label="moving (all)")
    A.scatter(a[slow], b[slow], s=4, c="C0", label="slow (reads within 120 counts)")
    for v in (0, FULL):
        A.axvline(v, c="r", lw=0.8), A.axhline(v, c="r", lw=0.8)
    A.axvline(MID, c="k", lw=0.5, ls=":"), A.axhline(MID, c="k", lw=0.5, ls=":")
    A.set(xlim=(-2000, FULL + 2000), ylim=(-2000, FULL + 2000), aspect="equal",
          xlabel="AD3 (sin) [ADC counts]", ylabel="AD6 (cos) [ADC counts]",
          title="Lissajous: a circle inside the box (red: ADC range)")
    A.legend(loc="lower left", fontsize=8)
    B = ax[0, 1]
    B.scatter(ph[slow], a[slow], s=4, c="C0", label="AD3 (sin)")
    B.scatter(ph[slow], b[slow], s=4, c="C1", label="AD6 (cos)")
    B.axhline(FULL, c="r", lw=0.8), B.axhline(0, c="r", lw=0.8), B.axhline(MID, c="k", lw=0.5, ls=":")
    B.set(xlim=(0, 360), ylim=(-2000, FULL + 2000), ylabel="ADC counts",
          xlabel="interpolated position within one encoder line [deg of electrical phase]",
          title=f"Signals over one line ({int(slow.sum())} slow samples)")
    B.legend(fontsize=8)
    C = ax[1, 0]
    bins = np.linspace(0, FULL, 65)
    C.hist(a[moving], bins, alpha=0.6, label="AD3 (sin)"), C.hist(b[moving], bins, alpha=0.6, label="AD6 (cos)")
    C.axvline(MID, c="k", lw=0.5, ls=":")
    C.set(xlabel="ADC counts", ylabel="samples while moving", title="Levels: a clean sine piles up evenly at both ends")
    C.legend(fontsize=8)
    D = ax[1, 1]
    D.plot(t0, p0 / cpd, lw=0.8, c="k")
    D.set(xlabel="time [s]", ylabel="drive position [deg, drive frame]", title="Motion during the recording")
    speed = np.r_[0, np.abs(np.diff(p0)) / np.maximum(np.diff(t0), 1e-3)] / cpd
    D2 = D.twinx()
    D2.plot(t0[moving], speed[moving], ".", ms=1, c="C2")
    D2.set_ylabel("speed [deg/s]", color="C2")
    fig.tight_layout()
    fig.savefig(a_.png, dpi=110)
    for name, v, frac in (("AD3 (sin)", a, 1 / 3), ("AD6 (cos)", b, 2 / 3)):  # reads: APOS, AD3, AD6, APOS
        mv = v[moving]
        if not mv.size:
            print(f"{name}: no motion")
            continue
        line = (f"{name}: moving {mv.size}, min {mv.min():.0f} max {mv.max():.0f}, "
                f"pinned at max {np.mean(mv >= mv.max() - 16) * 100:.0f} % at min {np.mean(mv <= mv.min() + 16) * 100:.0f} %")
        f = phase_fit(p0, p1, v, frac, slow)
        if f:
            line += f"; fit centre {f[0]:.0f} amplitude {f[1]:.0f}, residual {f[2]:.0f} counts = {f[3]:.1f} deg rms"
        print(line)
    print(f"slow samples {int(slow.sum())}; plot in {a_.png}")


if __name__ == "__main__":
    main()

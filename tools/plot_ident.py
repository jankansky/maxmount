#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Plots swept-sine measurements (ident JSON, as the GUI saves them) against the tuning model:
the plant (torque -> position) with the fitted plant, and the closed loop (command ->
position) with the model of the drive's loop at given register values. Needs numpy and
matplotlib (on the Pi the system python3 has both; on a Mac, any venv with matplotlib).

    python3 tools/plot_ident.py out.png a.json [b.json ...] [--regs regs.json]
        [--resonances 72,200,222] [--delay 2.2] [--title "..."]

Several measurements of one axis are merged per frequency (the best-measured wins), as
tuning.fit_plant does. Points with a relative error of 0.35 or more are drawn faded.
--regs: the drive's gain registers as JSON ({"KPP": 786, "SFTKPP": 0, "KIP": 12, ...,
"KFFA": 31764, "SFTAFFW": 6, "SFTKFF": 0}); without it only the plant model is drawn.
--resonances: candidate mode frequencies for the plant fit when ident missed some.
The drive's scale (--kif, --kt, --counts-per-rev) defaults to az's iPOS4808 and ADRT150.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "svc" / "src"))
from maxmount_svc import tuning  # noqa: E402

MEAS, MODEL, INK, MUTED, GRID = "#2a6fdb", "#e0782f", "#222222", "#888888", "#e6e6e6"
NOISY = 0.35


def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out")
    ap.add_argument("ident", nargs="+")
    ap.add_argument("--regs", help="JSON of the drive's gain registers for the closed-loop model")
    ap.add_argument("--resonances", help="comma-separated mode candidates (Hz) for the plant fit")
    ap.add_argument("--delay", type=float, default=2.2, help="loop delay in slow-loop samples (default 2.2)")
    ap.add_argument("--kif", type=float, default=65520 / 40, help="current units per A (default 1638)")
    ap.add_argument("--kt", type=float, default=0.75, help="torque constant N m/A (default 0.75)")
    ap.add_argument("--counts-per-rev", type=float, default=12124160)
    ap.add_argument("--fs", type=float, default=1000.0, help="slow-loop rate Hz (default 1000)")
    ap.add_argument("--title")
    a = ap.parse_args(argv)

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        raise SystemExit("needs matplotlib (pip install matplotlib in a venv, or the Pi's python3)")

    rs = [json.loads(Path(p).read_text()) for p in a.ident]
    if a.resonances:
        cand = [float(x) for x in a.resonances.split(",")]
        for r in rs:
            r["resonances"] = [{"freq_hz": f, "zeta": 0.03, "prominence_db": 10} for f in cand]
    pl = tuning.fit_plant(rs)
    fG, G, eG = tuning._merge(rs, "plant_load")
    fT, T, eT = tuning._merge(rs, "closed_loop")
    f_hi = max([fG.max() if len(fG) else 1, fT.max() if len(fT) else 1, 10.0])
    fm = np.geomspace(1, f_hi, 2000)

    c = None
    if a.regs:
        ds = tuning.DriveScale(kif=a.kif, kt=a.kt, counts_per_rad=a.counts_per_rev / (2 * math.pi), ts=1 / a.fs)
        c = tuning.controller_from_drive(json.loads(Path(a.regs).read_text()), ds, pl.inertia, delay_samples=a.delay)

    fig, ax = plt.subplots(2, 2, figsize=(13, 8), sharex=True)

    def panel(col, f, H, e, Hmod, title, unit):
        a_mag, a_ph = ax[0, col], ax[1, col]
        if len(f):
            good = e < NOISY
            for sel, alpha, lab in ((good, 0.9, "measured"), (~good, 0.25, f"measured (noisy, rel. err ≥ {NOISY})")):
                a_mag.semilogx(f[sel], 20 * np.log10(abs(H[sel])), "o", ms=3.5, color=MEAS, alpha=alpha,
                               label=lab, mec="white", mew=0.4)
                a_ph.semilogx(f[sel], np.degrees(np.angle(H[sel])), "o", ms=3.5, color=MEAS, alpha=alpha,
                              mec="white", mew=0.4)
        if Hmod is not None:
            a_mag.semilogx(fm, 20 * np.log10(abs(Hmod)), "-", lw=2, color=MODEL, label="model")
            a_ph.semilogx(fm, np.degrees(np.angle(Hmod)), "-", lw=2, color=MODEL)
        a_mag.set_title(title, color=INK, loc="left", fontsize=11)
        a_mag.set_ylabel(unit, color=INK)
        a_ph.set_ylabel("phase (deg)", color=INK)
        a_ph.set_ylim(-185, 185)
        a_ph.set_yticks(range(-180, 181, 90))
        a_ph.set_xlabel("frequency (Hz)", color=INK)
        for x in (a_mag, a_ph):
            x.grid(True, which="both", color=GRID, lw=0.6)
            x.set_xlim(1, f_hi)
            for s in ("top", "right"):
                x.spines[s].set_visible(False)
            for s in ("left", "bottom"):
                x.spines[s].set_color(MUTED)
            x.tick_params(colors="#555555")
        a_mag.legend(frameon=False, fontsize=9)

    modes = " / ".join(f"{m['freq_hz']:.0f}" for m in pl.modes) or "none"
    panel(0, fG, G, eG, pl.resp(fm, "load"), f"Plant, torque → position\nfit: J {pl.inertia:.3f} kg·m², modes {modes} Hz",
          "dB re 1 rad/(N·m)")
    if c is not None:
        sub = f"model: kp {c.kp_pos:.1f}/s, kv {c.kv:.2f}, ki {c.ki_speed:.1f}/s, ff {100 * c.accel_ff:.0f} %, delay {a.delay:g}"
        Tmod = tuning.loop(pl, c, fm, a.fs)["T"]
    else:
        sub, Tmod = "no model (no --regs)", None
    panel(1, fT, T, eT, Tmod, f"Closed loop, command → position\n{sub}", "dB")

    r0 = rs[0]
    spec = r0.get("spec", {})
    mv = spec.get("move_deg_s")
    title = a.title or f"{r0.get('axis', '?')} swept sine{f', moving at ±{abs(mv):g}°/s' if mv else ''}: measured vs model"
    fig.suptitle(title, x=0.01, ha="left", fontsize=13, color=INK)
    fig.tight_layout()
    fig.savefig(a.out, dpi=130)
    print(a.out)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))

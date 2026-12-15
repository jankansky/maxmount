#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Fits an axis's inertia and friction to the swings of its a/b motor-start search, from
recordings of tools/search_log.py (hardware/commissioning.md, "What the search swings say").

    svc/.venv/bin/python tools/search_swing_fit.py search_0907.csv [search_0911.csv ...]

In the a/b search (voltage mode) the drive holds a current vector at a fixed angle for ~10 s,
and the rotor swings toward it like a pendulum, with a torque Kt x |I| x sin(pole pairs x angle
to the field), and settles. Each step's swing is simulated from the logged current magnitude
and compared with the logged position. Fitted, in load units (motor = load on az):

    J  inertia, kg m^2
    Tc Coulomb (sliding) friction, N m; also the static friction in the model
    b  viscous friction, N m s/rad, including the motor's back-EMF damping in voltage mode
       (about 0.13 for the ADRT150: (3/2) Ke_phase^2 / R_phase)

The field direction of each step is taken as the position the rotor settles at (the search's
error is ~1 deg electrical at REFTST >= 12500); the field switches at an unknown time between
two samples, tried at 20, 50 and 80 % of the gap. Steps that move less than 2 deg are left out.
The constants below are the az motor's (ADRT150-115, ADRT manual): change them for another.
Several files are fitted together; the per-step rms tells whether one model fits them all.
"""
from __future__ import annotations

import csv
import math
import sys

import numpy as np

COUNTS_PER_REV = 12_124_160
POLE_PAIRS = 9
KT = 0.75  # N m per A (peak)
MIN_MOVE_DEG = 2.0
SWITCH_FRACTIONS = (0.2, 0.5, 0.8)


def load(fn: str) -> list[dict]:
    """The search steps of one recording: samples while the drive applies its test voltage."""
    rows = list(csv.DictReader(open(fn)))
    steps, cur, before = [], None, None
    for x in rows:
        on = x["state"] == "READY_TO_SWITCH_ON" and x["UQREF"] != "0"
        if not on:
            if x["state"] == "SWITCH_ON_DISABLED":
                before = x
            cur = None
            continue
        if cur is None or cur["th"] != x["THTST"]:
            cur = {"th": x["THTST"], "rows": [], "before": before}
            steps.append(cur)
        cur["rows"].append(x)
        before = x
    out = []
    rad = 2 * math.pi / COUNTS_PER_REV
    for s in steps:
        if s["before"] is None:
            continue
        p = np.array([int(x["apos"]) for x in s["rows"]], float) * rad
        if np.ptp(p) * 180 / math.pi < MIN_MOVE_DEG:
            continue
        out.append(dict(
            fn=fn, t=np.array([float(x["t"]) for x in s["rows"]]), p=p,
            i=np.array([float(x["i_mag_A"]) for x in s["rows"]]),
            tb=float(s["before"]["t"]), pb=int(s["before"]["apos"]) * rad))
    return out


def simulate(st: dict, J: float, Tc: float, b: float, frac: float, dt: float = 5e-4) -> np.ndarray:
    """Positions (rad) at the step's sample times, for one switch time."""
    t, p, i = st["t"], st["p"], st["i"]
    target = float(np.median(p[-20:]))
    imag = float(np.median(i[len(i) // 3:]))
    x, v, tt = st["pb"], 0.0, st["tb"] + frac * (t[0] - st["tb"])
    out = np.empty_like(p)
    for k in range(len(t)):
        while tt < t[k]:
            torque = KT * imag * math.sin(POLE_PAIRS * (target - x))
            if v == 0.0 and abs(torque) <= Tc:
                a = 0.0  # stuck
            else:
                a = (torque - Tc * math.copysign(1.0, v if v != 0.0 else torque) - b * v) / J
            vn = v + a * dt
            if v != 0.0 and vn * v < 0.0:
                vn = 0.0  # friction stops it rather than reversing it
            v = vn
            x += v * dt
            tt += dt
        out[k] = x
    return out


def step_rms(st: dict, J: float, Tc: float, b: float) -> float:
    return min(math.sqrt(float(np.mean((simulate(st, J, Tc, b, f) - st["p"]) ** 2)))
               for f in SWITCH_FRACTIONS)


def cost(steps: list[dict], J: float, Tc: float, b: float) -> float:
    """Rms position error over all samples, degrees of the axis."""
    e = sum(step_rms(st, J, Tc, b) ** 2 * len(st["p"]) for st in steps)
    return math.sqrt(e / sum(len(st["p"]) for st in steps)) * 180 / math.pi


def fit(steps: list[dict]) -> tuple[float, float, float, float]:
    """A coarse grid, then coordinate descent with shrinking steps."""
    best = min((cost(steps, J, Tc, b), J, Tc, b) for J in np.geomspace(0.05, 3, 18)
               for Tc in (0.05, 0.2, 0.5, 1.0) for b in (0.0, 0.5, 2.0, 5.0))
    c, J, Tc, b = best
    q, sc = [J, Tc, b], [J * 0.3, 0.15, 0.5]
    for _ in range(60):
        improved = False
        for k in range(3):
            for sgn in (1, -1):
                trial = list(q)
                trial[k] = max(1e-4, trial[k] + sgn * sc[k])
                ct = cost(steps, *trial)
                if ct < c:
                    c, q, improved = ct, trial, True
        if not improved:
            sc = [s * 0.5 for s in sc]
            if max(sc[0] / q[0], sc[1], sc[2]) < 1e-3:
                break
    return c, q[0], q[1], q[2]


def main(argv: list[str]) -> int:
    if len(argv) < 2:
        print(__doc__)
        return 2
    steps = [s for fn in argv[1:] for s in load(fn)]
    if not steps:
        print("no search steps that moved the axis", file=sys.stderr)
        return 1
    c, J, Tc, b = fit(steps)
    print(f"{len(steps)} steps: J {J:.3f} kg m^2, Tc {Tc:.3f} N m, b {b:.3f} N m s/rad, "
          f"rms {c:.3f} deg")
    for st in steps:
        print(f"  {st['fn']}: swing {np.ptp(st['p']) * 180 / math.pi:5.1f} deg at "
              f"{np.median(st['i']):.2f} A, rms {step_rms(st, J, Tc, b) * 180 / math.pi:.3f} deg")
    k = KT * float(np.median(np.concatenate([s["i"] for s in steps]))) * POLE_PAIRS
    print(f"small-swing frequency {math.sqrt(k / J) / (2 * math.pi):.2f} Hz "
          f"(stiffness {k:.1f} N m/rad at the median current)")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))

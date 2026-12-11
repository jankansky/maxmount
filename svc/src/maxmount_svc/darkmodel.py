# SPDX-License-Identifier: GPL-3.0-or-later
"""A dark-frame model for an uncooled camera: a dark for any exposure, gain, temperature, bin,
ROI and bit depth, fitted to dark sweeps (sets of full-frame masters, darks.py) taken at one
offset, on as many nights (temperatures) as there are.

Each pixel p of the full-resolution RAW16 frame is modelled as

    dark(p; g, t, T) = a(p) + k(g) s(p) + k(g) t (2^((T - T0) / Td) D(p) + G(p)) + [t >= LONG_MODE_S] e(p)
                       + [t < LONG_MODE_S] k(g) (P_r(p) (1 - exp(-t / tau)) + Q_r(p) t)

with r the glow regime of gain g (the ASI224MC's bottom-edge glow per k doubles between 6 and 7 dB).

- a: the bias pattern added after the amplifier (the same at every gain);
- s: the bias pattern ahead of it, which the gain scales;
- D: the thermal dark signal per second at 0 dB and T0 (dark current, hot pixels);
- G: the dark signal per second that does not depend on temperature (amplifier glow, the
  readout electronics): the ASI224MC cooling from 24 to 11 C kept ~4 counts per 10 s at 20 dB
  in every pixel while the rest halved every ~6.5 C. Fitted (with Td) when the exposures span
  MIN_SPAN_C at three or more temperatures (cool-down series give many); until then it is
  part of D;
- e: a step between the shortest exposures (bias frames) and real ones: the ASI224MC's frames
  of 1 s and more sit ~0.6 counts (12-bit) above its 32 us ones at 0 dB, ~0 from 10 dB;
- k(g): the conversion gain relative to 0 dB, measured from the hot pixels at each gain the
  sweeps cover (the median ratio of their dark slopes: a few hot pixels are erratic), log-interpolated between them (the camera's dB, 10^(g/20), beyond them);
- Td: the temperature over which the thermal dark signal doubles, fitted when the masters span
  MIN_SPAN_C (DOUBLING_C otherwise). With temperature series (below) it is fitted for each of
  TD_CLASSES classes of pixel by thermal strength: on the ASI224MC ordinary pixels double
  every ~5 C, hot ones every ~7 C.

The per-pixel terms come from one weighted least-squares fit over every master, which averages
their noise down. A pixel that clips in a master leaves that master out of its own fit. The fit
streams the masters from disk, so many nights of sweeps fit in a Pi's memory.

The bias must sit clear of zero (the camera's offset): with the read noise clipped at zero no
model can be linear. fit() refuses masters whose bias clips.

Other settings come from the full-frame RAW16 prediction (transform()): an ROI is a crop; bin 2
the camera's 2x2 combination, a sum or a mean (fit() picks the one a bin-2 master agrees with);
RAW8 is RAW16 / 256.

validate() predicts each master from a fit without it (on a sample of pixels: every hot pixel
and a random set of the rest) and reports the residual beside the in-sample one (the masters'
own noise): when the two agree, the model adds no error of its own.
"""
from __future__ import annotations

import logging
import math
import re
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from . import fitsio

DOUBLING_C = 6.0          # Sony CMOS dark current doubles every ~5-7 C: used until fitted
MIN_SPAN_C = 4.0          # the masters must span this much temperature to fit Td
CLIP = 0.95 * 65535       # a master pixel this high leaves that master out of its fit
FLOOR = 16                # one 12-bit count in RAW16: a bias master this low ...
FLOOR_FRACTION = 0.001    # ... with more pixels than this at its minimum clips at zero
KEY = re.compile(r"dark_(?P<fmt>RAW16|RAW8|MONO16|MONO8)_bin(?P<bin>\d)_(?P<roi>\d+x\d+|full)_(?P<ms>[\d.]+)ms_(?P<db>[\d.]+)dB"
                 r"(?:_o(?P<off>\d+))?\.fits$")
CHUNK = 131072            # pixels per block of the full fit
BIAS_MAX_S = 0.01         # exposures this short are bias frames
LONG_MODE_S = 1.0         # ZWO cameras read out in another mode from 1 s: the step e from there; below
                          # it, a glow that rises over ~0.1 s (P) and then slowly (Q): the ASI224MC's
                          # bottom rows ~7 counts over the model at 999 ms, 20 dB, none at 1000 ms
SUB_EXPOSURES = 3         # distinct exposures between BIAS_MAX_S and LONG_MODE_S needed to fit P, Q
REGIME_CHANGE = 0.3       # a gain whose sub-second glow (per k) differs by this much of the regime's
                          # largest starts a new glow regime
VALIDATE_PER_SETTING = 2  # the leave-one-out check: at most this many masters per (gain, exposure)
SIGNIFICANT = 20          # a hot pixel measures the gain when its slope is this many sigma clear
RIDGE = 1e-3             # the weak pull of e and G toward 0 (relative to their own weight)
TD_CLASSES = (90.0, 99.0, 99.9)  # percentiles of the thermal signal D: the classes with their own Td
UNSTABLE = 5.0            # a pixel whose fit residual is this many times the masters' noise (rms) is unstable


@dataclass
class Master:
    path: Path
    fmt: str
    bin: int
    roi: str
    t: float               # exposure, s
    gain: float            # dB
    temp: float            # C (nan if unknown)
    n: int                 # frames combined
    offset: int | None

    @property
    def full(self) -> bool:
        return self.fmt in ("RAW16", "MONO16") and self.bin == 1 and self.roi == "full"

    def data(self) -> np.ndarray:
        return np.asarray(fitsio.read(self.path)[0], np.float32)


def scan(directory: str | Path, recursive: bool = True) -> list[Master]:
    """The masters under directory (headers only)."""
    d = Path(directory).expanduser()
    out = []
    for p in sorted(d.rglob("dark_*.fits") if recursive else d.glob("dark_*.fits")):
        m = KEY.search(p.name)
        if not m:
            continue
        try:
            _, hdr = fitsio.read(p)
        except Exception:  # noqa: BLE001 - unreadable: skipped
            continue
        try:
            temp = float(hdr.get("CCD-TEMP"))
        except (TypeError, ValueError):
            temp = math.nan
        off = m["off"] if m["off"] is not None else hdr.get("OFFSET")
        out.append(Master(p, m["fmt"], int(m["bin"]), m["roi"], float(m["ms"]) / 1000, float(m["db"]), temp,
                          int(hdr.get("NCOMBINE", 1) or 1), None if off is None else int(float(off))))
    return out


def roi_origin(sensor: tuple[int, int], bin_: int, w: int, h: int) -> tuple[int, int]:
    """Where the ZWO backend puts a w x h ROI in the binned sensor: centred, even origin."""
    sw, sh = sensor[0] // bin_, sensor[1] // bin_
    return (sw - w) // 2 // 2 * 2, (sh - h) // 2 // 2 * 2


def transform(f: np.ndarray, bin_: int, roi, fmt: str, bin_mode: str = "sum") -> np.ndarray:
    """A full-resolution RAW16 frame as the camera delivers it with these settings; roi:
    (x0, y0, w, h) in binned pixels, or None for all of the binned sensor."""
    b = int(bin_)
    if b > 1:
        h, w = f.shape[0] // b * b, f.shape[1] // b * b
        f = f[:h, :w].reshape(h // b, b, w // b, b).sum(axis=(1, 3), dtype=np.float32)
        if bin_mode == "mean":
            f /= b * b
        f = np.minimum(f, np.float32(65535))
    if roi is not None:
        x0, y0, w, h = roi
        f = f[y0:y0 + h, x0:x0 + w]
    if fmt in ("RAW8", "MONO8"):
        f = f / np.float32(256)
    return np.ascontiguousarray(f, np.float32)


def _kgain(gains: np.ndarray, k: np.ndarray, g: float) -> float:
    g = float(g)
    if len(gains) == 0:
        return 10 ** (g / 20)
    if g <= gains[0]:
        return float(k[0] * 10 ** ((g - gains[0]) / 20))
    if g >= gains[-1]:
        return float(k[-1] * 10 ** ((g - gains[-1]) / 20))
    return float(np.exp(np.interp(g, gains, np.log(k))))


@dataclass
class DarkModel:
    a: np.ndarray
    s: np.ndarray
    D: np.ndarray
    gains: np.ndarray       # dB, where k was measured
    k: np.ndarray           # conversion gain relative to 0 dB at those gains
    t0: float               # reference temperature, C
    td: float               # doubling temperature, C
    td_fitted: bool
    offset: int | None
    bin_mode: str = "sum"
    n_masters: int = 0
    temp_range: tuple[float, float] = (math.nan, math.nan)
    fitted_utc: str = ""
    report: str = ""        # validate()'s summary
    extra: dict = field(default_factory=dict)
    e: np.ndarray | None = None  # the step for exposures of long_s and over (None: none)
    G: np.ndarray | None = None  # dark signal per second at 0 dB that does not depend on temperature (None: none)
    td_vals: np.ndarray | None = None  # Td of each class of pixel (None: td for all)
    td_cls: np.ndarray | None = None   # each pixel's class (uint8), indexing td_vals
    bad: np.ndarray | None = None      # unstable pixels (bool): telegraph hot pixels, ones that fill at once
    b_gains: np.ndarray | None = None  # dB, where the level was measured ...
    b: np.ndarray | None = None        # ... a bias frame's departure there from the rest (RAW16, every pixel alike)
    be: np.ndarray | None = None       # ... and a long exposure's (t >= long_s)
    P: np.ndarray | None = None        # sub-second glow per regime (regimes, H, W): its fast part at 0 dB (RAW16) ...
    Q: np.ndarray | None = None        # ... and its slow part (RAW16 per s)
    sub_gains: np.ndarray | None = None  # dB, the gains with sub-second masters, ...
    sub_reg: np.ndarray | None = None    # ... and each one's glow regime (index into P, Q)
    tau: float = 0.0                   # the fast part's time constant, s
    long_s: float = BIAS_MAX_S + 1e-6  # exposures this long and over get e (models before LONG_MODE_S: over BIAS_MAX_S)
    adc_bits: int = 12                 # the camera's ADC (RAW16 counts per ADC count: 2^(16 - adc_bits)); for reports

    @property
    def lsb(self) -> float:
        """RAW16 units per ADC count."""
        return float(2 ** (16 - self.adc_bits))

    def long(self, t: float) -> bool:
        return t >= self.long_s

    def regime(self, g: float) -> int:
        """The glow regime of gain g: that of the highest measured gain at or below it."""
        if self.sub_gains is None or len(self.sub_gains) == 0:
            return 0
        j = int(np.searchsorted(self.sub_gains, float(g) + 1e-9)) - 1
        return int(self.sub_reg[max(j, 0)])

    def kgain(self, g: float) -> float:
        return _kgain(self.gains, self.k, g)

    def level_offset(self, g: float, t: float) -> float:
        """The frame's level departure from the per-pixel terms at gain g, for a bias frame or an
        exposed one (interpolated in dB; flat outside)."""
        v = self.be if self.long(t) else self.b
        if v is None or len(v) == 0:
            return 0.0
        return float(np.interp(float(g), self.b_gains, v))

    def temp_factor(self, temp: float):
        """2^((T - t0) / Td): a number, or per pixel (float32) with classes of Td."""
        if not math.isfinite(temp):
            return 1.0
        if self.td_cls is None:
            return 2 ** ((temp - self.t0) / self.td)
        return (2 ** ((temp - self.t0) / np.asarray(self.td_vals, np.float64))).astype(np.float32)[self.td_cls]

    def full_frame(self, t: float, gain: float, temp: float) -> np.ndarray:
        """The RAW16 full-frame prediction (float32)."""
        k = self.kgain(gain)
        fac = self.temp_factor(temp)
        f = self.a + np.float32(k) * self.s + np.float32(self.level_offset(gain, t)) + (np.float32(k * t) * fac if isinstance(fac, np.ndarray) else np.float32(k * t * fac)) * self.D
        if self.G is not None:
            f = f + np.float32(k * t) * self.G
        if self.e is not None and self.long(t):
            f = f + self.e
        if self.P is not None and not self.long(t):
            r = self.regime(gain)
            f = f + np.float32(k * (1 - math.exp(-t / self.tau))) * self.P[r] + np.float32(k * t) * self.Q[r]
        return np.minimum(f, np.float32(65535))

    def predict(self, fmt: str, bin_: int, roi, t: float, gain: float, temp: float) -> np.ndarray:
        """The dark for these settings in the frame's own units (float32); roi as transform()."""
        return transform(self.full_frame(t, gain, temp), bin_, roi, fmt, self.bin_mode)

    def bad_pixels(self, bin_: int, roi) -> np.ndarray | None:
        """The unstable pixels in a frame with these settings (a binned pixel is unstable when
        any of its pixels is), or None."""
        if self.bad is None:
            return None
        return transform(self.bad.astype(np.float32), bin_, roi, "RAW16", "sum") > 0

    def describe(self) -> str:
        lo, hi = self.temp_range
        td = f"doubling every {self.td:.1f} °C" + ("" if self.td_fitted else " (assumed: sweeps span too little temperature)")
        if self.td_vals is not None:
            td = "doubling every " + " / ".join(f"{x:.1f}" for x in self.td_vals) + " °C (ordinary pixels … the hottest)"
        if self.G is not None:  # the typical pixel's share of dark signal that stays when it cools
            tot = float(np.median(self.D + self.G))
            td += f", {100 * float(np.median(self.G)) / tot:.0f} % of the typical pixel's dark at {self.t0:.0f} °C not thermal" if tot > 0 else ""
        bad = "" if self.bad is None else f", {int(self.bad.sum())} unstable pixels"
        if self.P is not None:
            bad += f", sub-second glow fitted (rising over {1000 * self.tau:.0f} ms"
            if len(self.P) > 1:
                starts = [f"{g:g}" for j, g in enumerate(self.sub_gains) if j and self.sub_reg[j] != self.sub_reg[j - 1]]
                bad += f"; {len(self.P)} regimes, changing at {', '.join(starts)} dB"
            bad += ")"
        if self.b is not None and len(self.b):
            bad += f", level by gain within {max(np.abs(self.b).max(), np.abs(self.be).max()) / self.lsb:.2f} counts"
        return (f"dark model from {self.n_masters} masters, {lo:.1f} to {hi:.1f} °C, gains {self.gains.min():g}–{self.gains.max():g} dB, "
                f"{td}{bad}")

    # -- persistence ----------------------------------------------------------------------------
    def save(self, path: str | Path) -> Path:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        tmp = p.with_name(p.stem + ".tmp.npz")
        np.savez(tmp, a=self.a, s=self.s, D=self.D, gains=self.gains, k=self.k,
                 **({} if self.e is None else {"e": self.e}), **({} if self.G is None else {"G": self.G}),
                 **({} if self.td_cls is None else {"td_vals": self.td_vals, "td_cls": self.td_cls}),
                 **({} if self.bad is None else {"bad": self.bad}),
                 **({} if self.b is None else {"b_gains": self.b_gains, "b": self.b, "be": self.be}),
                 **({} if self.P is None else {"P": self.P, "Q": self.Q, "sub_gains": self.sub_gains, "sub_reg": self.sub_reg}),
                 modes=np.array([self.long_s, self.tau, self.adc_bits]),
                 meta=np.array([self.t0, self.td, float(self.td_fitted), -1 if self.offset is None else self.offset,
                                self.n_masters, *self.temp_range]),
                 text=np.array([self.bin_mode, self.fitted_utc, self.report]))
        tmp.replace(p)
        return p

    @classmethod
    def read(cls, path: str | Path) -> "DarkModel":
        with np.load(Path(path)) as z:
            t0, td, fitted, off, n, tlo, thi = (float(x) for x in z["meta"])
            bin_mode, when, report = (str(x) for x in z["text"])
            return cls(z["a"], z["s"], z["D"], z["gains"], z["k"], t0, td, bool(fitted), None if off < 0 else int(off),
                       bin_mode, int(n), (tlo, thi), when, report, e=z["e"] if "e" in z.files else None,
                       G=z["G"] if "G" in z.files else None, td_vals=z["td_vals"] if "td_vals" in z.files else None,
                       td_cls=z["td_cls"] if "td_cls" in z.files else None, bad=z["bad"] if "bad" in z.files else None,
                       b_gains=z["b_gains"] if "b_gains" in z.files else None, b=z["b"] if "b" in z.files else None,
                       be=z["be"] if "be" in z.files else None, P=z["P"] if "P" in z.files else None,
                       Q=z["Q"] if "Q" in z.files else None, sub_gains=z["sub_gains"] if "sub_gains" in z.files else None,
                       sub_reg=z["sub_reg"] if "sub_reg" in z.files else None,
                       **({"long_s": float(z["modes"][0]), "tau": float(z["modes"][1])} if "modes" in z.files else {}),
                       **({"adc_bits": int(z["modes"][2])} if "modes" in z.files and len(z["modes"]) > 2 else {}))


def model_path(directory: str | Path, offset: int | None) -> Path:
    return Path(directory).expanduser() / ("darkmodel.npz" if offset is None else f"darkmodel_o{offset}.npz")


# -- fitting ------------------------------------------------------------------------------------
def _saturated(ms: list[Master], Y: np.ndarray) -> np.ndarray:
    """Which values (masters x pixels) are saturated: at the ADC's top (CLIP), or full well
    below it (the ASI224MC's 0 dB pixels fill at ~3827 of 4095 counts): bright, and no higher
    in the next longer exposure at that gain (both then are)."""
    sat = Y >= CLIP
    for g in {m.gain for m in ms}:
        ix = sorted((i for i, m in enumerate(ms) if m.gain == g and m.t > BIAS_MAX_S), key=lambda i: ms[i].t)
        for i, j in zip(ix, ix[1:]):
            flat = (Y[i] > 0.5 * CLIP) & (Y[j] <= 1.02 * Y[i])
            sat[i] |= flat
            sat[j] |= flat
    return sat


def _no_glow(ms: list[Master], series: list[list[int]], ok: np.ndarray) -> np.ndarray:
    """Pixels without unsaturated values at three temperatures in any series: their G is 0."""
    good = np.zeros(ok.shape[1], bool)
    for ix in series:
        temps = np.array([round(ms[i].temp) for i in ix])
        cnt = np.zeros(ok.shape[1], int)
        for T in np.unique(temps):
            cnt += ok[[i for i, x in zip(ix, temps) if x == T]].any(0)
        good |= cnt >= 3
    return ~good


class _Sample:
    """Every master's values at a set of pixels (hot ones and a random set), kept in memory for
    the parts of the fit that iterate: the gain curve, Td and validation."""

    def __init__(self, ms: list[Master], shape: tuple[int, int], n_random: int = 40000, seed: int = 1):
        self.ms = ms
        longest = max(ms, key=lambda m: (m.t, -m.gain))
        bias = min((m for m in ms if m.gain == longest.gain), key=lambda m: m.t)
        sig = (longest.data() - bias.data()).ravel()
        top = max(int(sig.size * 0.001), 200)  # the strongest 0.1 % (at least 200)
        hot = np.argsort(sig)[-top:]
        hot = hot[sig[hot] > 0]
        rng = np.random.default_rng(seed)
        rnd = rng.choice(sig.size, size=min(n_random, sig.size), replace=False)
        self.idx = np.unique(np.concatenate([hot, rnd]))
        self.hot = np.isin(self.idx, hot)
        self.y = np.stack([m.data().ravel()[self.idx] for m in ms]).astype(np.float64)  # (masters, pixels)
        # the step e: only with both bias frames and real exposures (else it is the bias)
        self.step = any(m.t < LONG_MODE_S for m in ms) and any(m.t >= LONG_MODE_S for m in ms)
        # the sub-second glow: with enough exposures between bias frames and LONG_MODE_S
        self.sub = len({round(m.t, 4) for m in ms if BIAS_MAX_S < m.t < LONG_MODE_S}) >= SUB_EXPOSURES
        self.subm = None  # (tau, gains, regimes) once fitted
        # Temperature series: one setting (gain, exposure) at three or more temperatures spanning
        # MIN_SPAN_C (a cool-down, sweeps on several nights). Td comes from them, and with them
        # G (temperature-independent dark signal) can be told from D: at two temperatures any Td
        # fits each pixel exactly with some D and G.
        groups: dict = {}
        for i, m in enumerate(ms):
            if m.t > BIAS_MAX_S and math.isfinite(m.temp):
                groups.setdefault((m.gain, round(m.t, 4)), []).append(i)
        self.series = [ix for ix in groups.values()
                       if len({round(ms[i].temp) for i in ix}) >= 3 and max(ms[i].temp for i in ix) - min(ms[i].temp for i in ix) >= MIN_SPAN_C]
        self.glow = bool(self.series)
        self.ok = ~_saturated(ms, self.y)
        self.kill = _no_glow(ms, self.series, self.ok) if self.glow else None


def _td_score(S: _Sample, t0: float, td: float, mask: np.ndarray | None = None) -> float:
    """How well a doubling temperature td explains the temperature series: each pixel's values
    in each series fitted as c + A 2^((T - t0) / td) (weighted by frames combined; pixels that
    clip left out), the residual summed over pixels without the worst 2 % (erratic hot pixels)."""
    tot = 0.0
    for ix in S.series:
        T = np.array([S.ms[i].temp for i in ix])
        w = np.array([S.ms[i].n for i in ix], np.float64)
        Y = S.y[ix]
        keep = S.ok[ix].all(0) & (True if mask is None else mask)
        Y = Y[:, keep]
        if Y.shape[1] == 0:
            continue
        X = np.stack([np.ones_like(T), 2 ** ((T - t0) / td)], 1)
        Xw = X * w[:, None]
        beta = np.linalg.solve(X.T @ Xw, Xw.T @ Y)
        rss = (w[:, None] * (Y - X @ beta) ** 2).sum(0)
        tot += float(np.sort(rss)[: max(1, int(0.98 * rss.size))].sum())
    return tot


def _x(m: Master, t0: float, td: float) -> float:
    return m.t * (2 ** ((m.temp - t0) / td) if math.isfinite(m.temp) else 1.0)


def _gain_curve(S: _Sample, t0: float, td: float):
    """k(g) relative to 0 dB: the median ratio of the hot pixels' dark slopes at each gain to
    those at the lowest gain, each pixel's slope from its unclipped exposures of LONG_MODE_S and over at
    that gain (gains with fewer left out; all exposures if no gain has two). Only pixels whose slope at the lowest gain
    stands SIGNIFICANT times the ordinary pixels' scatter above theirs count, and of many, the
    stronger half. A median: some hot pixels are erratic (a least-squares ratio followed the
    strongest few: 3.4 for 1.7 at 5 dB on the ASI224MC)."""
    slopes = {}
    has_long = any(sum(m.gain == g and m.t >= LONG_MODE_S for m in S.ms) >= 2 for g in {m.gain for m in S.ms})
    for g in sorted({m.gain for m in S.ms}):
        rows = [i for i, m in enumerate(S.ms) if m.gain == g and m.t >= LONG_MODE_S]
        if len(rows) < 2:
            if has_long:  # sub-second masters only: their glow is not dark current; k comes from neighbours
                continue
            rows = [i for i, m in enumerate(S.ms) if m.gain == g]
        x = np.array([_x(S.ms[i], t0, td) for i in rows])[:, None]
        y = S.y[rows]
        w = S.ok[rows].astype(np.float64)
        nw = w.sum(0)
        ok = nw >= 2
        with np.errstate(invalid="ignore", divide="ignore"):
            xm = (w * x).sum(0) / nw
            ym = (w * y).sum(0) / nw
            sxx = (w * (x - xm) ** 2).sum(0)
            ok &= sxx > 1e-12 * np.maximum(xm, 1) ** 2
            slopes[g] = (np.where(ok, (w * (x - xm) * (y - ym)).sum(0) / np.where(ok, sxx, 1), 0.0), ok)
    gains = np.array([g for g in sorted(slopes) if (slopes[g][1] & S.hot).any()])
    if gains.size == 0:
        raise ValueError("no gain has unclipped hot pixels at two exposures")
    ref, ok0 = slopes[gains[0]]
    cold = ok0 & ~S.hot
    base = float(np.median(ref[cold])) if cold.any() else 0.0
    spread = 1.4826 * float(np.median(np.abs(ref[cold] - base))) if cold.any() else 0.0
    strong = S.hot & ok0 & (ref > base + SIGNIFICANT * spread) & (ref > 0)
    k = []
    for g in gains:
        sl, ok = slopes[g]
        use = strong & ok
        if use.sum() >= 6:
            use &= ref >= np.median(ref[use])
        k.append(float(np.median(sl[use] / ref[use])) if use.sum() >= 1 else 10 ** ((g - gains[0]) / 20))
    return gains, np.array(k) * 10 ** (gains[0] / 20)


def _solve(rows, kill: np.ndarray | None = None, n: int | None = None, q: int | None = None):
    """Per-pixel weighted least squares for (a, s, D[, e][, G]): rows of (design vector, y,
    weight) with y one master's values and the weight per pixel (0 where y saturates); kill:
    pixels whose last term (G) is held at 0. rows may be a generator when n (pixels) and q
    (terms) are given."""
    if n is None:
        n, q = rows[0][1].size, len(rows[0][0])
    A = np.zeros((n, q, q))
    r = np.zeros((n, q))
    for v, y, w in rows:
        wy = w * (y < CLIP)
        V = (v if v.ndim == 2 else v[:, None]).T  # (pixels or 1, q): a design per pixel or shared
        A += wy[:, None, None] * (V[:, :, None] * V[:, None, :])
        r += (wy * y)[:, None] * V
    A += np.eye(q)[None] * 1e-9 * (A.trace(axis1=1, axis2=2)[:, None, None] + 1)
    # The step e and the temperature-independent G lean (weakly) to 0: a pixel whose data
    # cannot tell them from the rest (saturated in every cool series) gets them near 0 instead
    # of large opposite values. Costs a well-measured pixel ~RIDGE of them.
    for j in range(3, q):
        A[:, j, j] *= 1 + RIDGE
    if kill is not None:
        A[kill, q - 1, q - 1] += 1e9 * (A[kill].trace(axis1=1, axis2=2) + 1)
    return np.linalg.solve(A, r[..., None])[..., 0]


def _regime_of(sub, g: float) -> int:
    _tau, gains, reg = sub
    j = int(np.searchsorted(gains, float(g) + 1e-9)) - 1
    return int(reg[max(j, 0)])


def _design(m: Master, kf, t0: float, td, step: bool = True, glow: bool = False, sub=None):
    """The design vector (a, s, D[, e][, P_r, Q_r for each glow regime r][, G]) and weight of a
    master; sub: (tau, gains, regimes) of the sub-second glow, or None. With td per pixel (an
    array) the design is per pixel: (terms, pixels)."""
    k = kf(m.gain)
    short = m.t < LONG_MODE_S
    v = [1.0, k, k * _x(m, t0, td)] + ([0.0 if short else 1.0] if step else [])
    if sub is not None:
        tau, _g, reg = sub
        r = _regime_of(sub, m.gain)
        for j in range(int(reg.max()) + 1):
            on = short and j == r
            v += [k * (1 - math.exp(-m.t / tau)) if on else 0.0, k * m.t if on else 0.0]
    v += [k * m.t] if glow else []
    if any(np.ndim(x) for x in v):
        return np.stack(np.broadcast_arrays(*[np.asarray(x, np.float64) for x in v])), m.n / k ** 2
    return np.array(v), m.n / k ** 2


def _dot(sol: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Each pixel's prediction from its solution (pixels, q) and a design (q,) or (q, pixels)."""
    return sol @ v if v.ndim == 1 else (sol * v.T).sum(1)


def _sample_fit(S: _Sample, kf, t0, td, use: np.ndarray):
    rows = []
    for i, m in enumerate(S.ms):
        if use[i]:
            v, w = _design(m, kf, t0, td, S.step, S.glow, S.subm)
            rows.append((v, S.y[i], w * S.ok[i]))
    return _solve(rows, S.kill)


def _sample_resid(S: _Sample, kf, t0, td, sol, i):
    v, _ = _design(S.ms[i], kf, t0, td, S.step, S.glow, S.subm)
    return S.y[i] - _dot(sol, v)


def _glow_regimes(ms: list[Master], kf):
    """The sub-second glow's regimes: (gains with sub-second masters, each one's regime). Each
    gain's glow per k (its longest sub-second master less its bias, over 8 x 4 blocks); a gain
    whose glow differs from its regime's first gain by REGIME_CHANGE of that one's largest starts
    a new regime. Gains whose longest sub-second exposures differ: one regime."""
    gains = sorted({m.gain for m in ms if BIAS_MAX_S < m.t < LONG_MODE_S})
    prof, longest = {}, set()
    for g in gains:
        sub = max((m for m in ms if m.gain == g and BIAS_MAX_S < m.t < LONG_MODE_S), key=lambda m: m.t)
        bias = [m for m in ms if m.gain == g and m.t <= BIAS_MAX_S]
        if not bias:
            return np.array(gains, float), np.zeros(len(gains), np.int64)
        longest.add(round(sub.t, 4))
        d = (sub.data() - min(bias, key=lambda m: abs(m.temp - sub.temp) if math.isfinite(m.temp) else 0).data()) / kf(g)
        h, w = d.shape
        prof[g] = np.array([[np.median(d[r * h // 8:(r + 1) * h // 8, c * w // 4:(c + 1) * w // 4]) for c in range(4)] for r in range(8)])
    reg = np.zeros(len(gains), np.int64)
    if len(longest) == 1:
        ref = prof[gains[0]]
        for j, g in enumerate(gains[1:], 1):
            if np.abs(prof[g] - ref).max() > REGIME_CHANGE * max(np.abs(ref).max(), 1e-6):
                ref = prof[g]
                reg[j] = reg[j - 1] + 1
            else:
                reg[j] = reg[j - 1]
    return np.array(gains, float), reg


def _fit_tau(S: _Sample, kf, t0, td, gains, reg) -> float:
    """The sub-second glow's time constant: the one (20 ms to 0.5 s; 9 on a log grid, then a
    parabola through the best three) whose fit leaves the least weighted residual in the
    sub-second masters (ordinary pixels and hot alike, the worst 2 % left out)."""
    sub = [i for i, m in enumerate(S.ms) if BIAS_MAX_S < m.t < LONG_MODE_S]

    def cost(tau):
        S.subm = (float(tau), gains, reg)
        sol = _sample_fit(S, kf, t0, td, np.ones(len(S.ms), bool))
        tot = 0.0
        for i in sub:
            r2 = (S.ms[i].n / kf(S.ms[i].gain) ** 2) * S.ok[i] * _sample_resid(S, kf, t0, td, sol, i) ** 2
            tot += float(np.sort(r2)[: int(0.98 * r2.size)].sum())
        return tot
    try:
        lt = np.linspace(math.log(0.02), math.log(0.5), 9)
        c = np.array([cost(math.exp(x)) for x in lt])
        b = int(np.argmin(c))
        if 0 < b < len(lt) - 1:
            y0, y1, y2 = c[b - 1:b + 2]
            den = y0 - 2 * y1 + y2
            step = lt[1] - lt[0]
            x = lt[b] + (0.5 * step * (y0 - y2) / den if den > 0 else 0.0)
            return float(math.exp(x))
        return float(math.exp(lt[b]))
    finally:
        S.subm = None


def _tmean(r: np.ndarray) -> float:
    lo, hi = np.percentile(r, [2, 98])
    r = r[(r >= lo) & (r <= hi)]
    return float(r.mean()) if r.size else 0.0


def _level_offsets(S: _Sample, kf, t0, td):
    """Each gain's level offsets, the same for every pixel: one for bias frames, one for exposed
    frames (the ordinary pixels' trimmed mean residual of that gain's masters, found by
    alternating with the sample fit; the bias offsets less their weighted fit by c1 + c2 k, which
    a and s carry). The ASI224MC's levels miss a + k s + step by gain in the same way in every
    session: +0.4 counts at 5 dB, -0.37 for 10 dB biases but +0.1 for its exposures, -0.7 at 30 dB.
    Fewer than three gains with bias frames: none."""
    ms = S.ms
    exposed = np.array([m.t >= LONG_MODE_S for m in ms])
    gains = np.array(sorted({m.gain for m in ms if m.t <= BIAS_MAX_S}))
    if gains.size < 3:
        return None, None, None, np.zeros(len(ms))
    y0 = S.y
    kk = np.array([kf(g) for g in gains])
    off = np.zeros(len(ms))
    b = np.zeros(gains.size)
    be = np.zeros(gains.size)
    try:
        for _ in range(4):
            S.y = y0 - off[:, None]
            sol = _sample_fit(S, kf, t0, td, np.ones(len(ms), bool))
            res = [_tmean(_sample_resid(S, kf, t0, td, sol, i)[S.ok[i] & ~S.hot]) for i in range(len(ms))]
            wb = np.zeros(gains.size)
            for j, g in enumerate(gains):
                rb = [res[i] for i, m in enumerate(ms) if m.gain == g and not exposed[i]]
                re_ = [res[i] for i, m in enumerate(ms) if m.gain == g and exposed[i]]
                b[j] += np.mean(rb)
                wb[j] = len(rb)
                be[j] += np.mean(re_) if re_ else 0.0
            X = np.stack([np.ones_like(kk), kk], 1) * np.sqrt(wb)[:, None]
            c = np.linalg.lstsq(X, b * np.sqrt(wb), rcond=None)[0]
            b -= c[0] + c[1] * kk
            be -= c[0] + c[1] * kk
            has_e = np.array([any(exposed[i] for i, m in enumerate(ms) if m.gain == g) for g in gains])
            if has_e.any() and not has_e.all():  # gains with bias and sub-second masters only: from their neighbours
                be[~has_e] = np.interp(gains[~has_e], gains[has_e], be[has_e])
            off = np.array([np.interp(m.gain, gains, be if exposed[i] else b) for i, m in enumerate(ms)])
    finally:
        S.y = y0
    return gains, b, be, off


def clipped_bias(ms: list[Master]) -> list[Master]:
    """The bias masters (shortest exposure per gain) whose read noise clips at zero."""
    out = []
    for g in {m.gain for m in ms}:
        b = min((m for m in ms if m.gain == g), key=lambda m: m.t)
        d = b.data()
        if d.min() <= FLOOR and np.count_nonzero(d <= d.min() + 1e-3) > FLOOR_FRACTION * d.size:
            out.append(b)
    return out


log = logging.getLogger(__name__)

FIT_STAGES = ("reading the masters", "doubling temperature", "gain curve", "sub-second glow", "level by gain",
              "doubling temperature by class", "full fit", "leave-one-out check")


class FitProgress:
    """The fit's progress: stage (of FIT_STAGES), the fraction of it done, the time so far and,
    within a stage that reports fractions, its time left. on_change(text) gets each update
    (at most every 2 s within a stage); the log gets each stage's end with its time."""

    def __init__(self, on_change=None):
        self.on_change = on_change
        self.t0 = time.monotonic()
        self.stage, self.stage_t0, self.frac, self.last = None, self.t0, 0.0, 0.0
        self.times: dict[str, float] = {}

    def __call__(self, stage: str, frac: float | None = None) -> None:
        now = time.monotonic()
        if stage != self.stage:
            self._end(now)
            self.stage, self.stage_t0, self.frac, self.last = stage, now, 0.0, 0.0
        elif frac is not None and now - self.last < 2.0:
            self.frac = frac
            return
        self.frac = frac or 0.0
        self.last = now
        if self.on_change:
            self.on_change(self.text())

    def _end(self, now: float) -> None:
        if self.stage is not None:
            self.times[self.stage] = now - self.stage_t0
            log.info("dark model fit: %s took %.1f min", self.stage, self.times[self.stage] / 60)

    def done(self) -> str:
        self._end(time.monotonic())
        self.stage = None
        parts = ", ".join(f"{k} {v / 60:.1f}" for k, v in self.times.items() if v >= 30)
        return f"fitted in {(time.monotonic() - self.t0) / 60:.1f} min" + (f" ({parts} min)" if parts else "")

    def text(self) -> str:
        now = time.monotonic()
        n = FIT_STAGES.index(self.stage) + 1 if self.stage in FIT_STAGES else 0
        out = f"fitting the dark model: {self.stage} ({n}/{len(FIT_STAGES)}"
        if self.frac > 0:
            out += f", {100 * self.frac:.0f} %"
            if self.frac >= 0.05:
                out += f", ~{(now - self.stage_t0) * (1 - self.frac) / self.frac / 60:.0f} min left in it"
        return out + f") · {(now - self.t0) / 60:.0f} min so far"


def fit(masters: list[Master], offset: int | None = None, td: float | None = None, validate_model: bool = True,
        progress: FitProgress | None = None, adc_bits: int = 12) -> DarkModel:
    """Fit the model to the full-frame 16-bit masters at this offset (at least two gains and
    two exposures). Bin-2 masters, if any, choose the bin mode. progress: reported to as it goes
    (its done() text ends the report)."""
    prog = progress or FitProgress()
    prog(FIT_STAGES[0])
    ms = [m for m in masters if m.full and m.offset == offset]
    if len({m.gain for m in ms}) < 2 or len({m.t for m in ms}) < 2:
        raise ValueError(f"the dark model needs full-frame 16-bit masters at offset {offset} at two or more gains and exposures")
    bad = clipped_bias(ms)
    if bad:
        raise ValueError(f"the bias clips at zero in {', '.join(sorted(b.path.name for b in bad))}: raise the offset and take the sweep again")
    temps = np.array([m.temp for m in ms if math.isfinite(m.temp)])
    t0 = float(np.round(np.median(temps), 1)) if temps.size else 20.0
    shape = ms[0].data().shape
    S = _Sample(ms, shape)
    allm = np.ones(len(ms), bool)

    def score(cand):
        g, k = _gain_curve(S, t0, cand)
        kf = lambda x: _kgain(g, k, x)  # noqa: E731
        sol = _sample_fit(S, kf, t0, cand, allm)
        tot = 0.0
        for i, m in enumerate(ms):
            r = _sample_resid(S, kf, t0, cand, sol, i)
            tot += float(((m.n / kf(m.gain) ** 2) * S.ok[i] * r ** 2).sum())
        return tot

    prog(FIT_STAGES[1])
    td_fitted = False
    if td is None and S.series:  # from the temperature series
        cands = np.arange(3.0, 20.01, 0.1)
        scores = [_td_score(S, t0, c) for c in cands]
        best = int(np.argmin(scores))
        td, td_fitted = (float(cands[best]), True) if 0 < best < len(cands) - 1 else (None, False)  # at the edge: not measured
    if td is None:
        td = DOUBLING_C
        if temps.size and temps.max() - temps.min() >= MIN_SPAN_C:
            cands = np.arange(3.0, 20.01, 0.25)
            scores = [score(c) for c in cands]
            td, td_fitted = float(cands[int(np.argmin(scores))]), True
    prog(FIT_STAGES[2])
    gains, k = _gain_curve(S, t0, td)
    kf = lambda x: _kgain(gains, k, x)  # noqa: E731

    # The sub-second glow's time constant, from the sample (the rest of the fit uses it).
    if S.sub:
        prog(FIT_STAGES[3])
        sg, sr = _glow_regimes(ms, kf)
        S.subm = (_fit_tau(S, kf, t0, td, sg, sr), sg, sr)

    # Each gain's level offsets; the rest of the fit sees the masters less them.
    prog(FIT_STAGES[4])
    b_gains, b, be, boff = _level_offsets(S, kf, t0, td)
    S.y = S.y - boff[:, None]

    # Td by class of pixel (thermal strength D from a fit at the one Td), from the series.
    edges = td_vals = None
    S.td_px = td
    if td_fitted and S.series:
        prog(FIT_STAGES[5])
        d_s = _sample_fit(S, kf, t0, td, allm)[:, 2]
        edges = np.percentile(d_s[~S.hot], TD_CLASSES)
        cls_s = np.digitize(d_s, edges)
        cands = np.arange(3.0, 20.01, 0.1)
        td_vals = []
        for c in range(len(edges) + 1):
            mask = cls_s == c
            best = int(np.argmin([_td_score(S, t0, x, mask) for x in cands])) if mask.sum() >= 30 else -1
            td_vals.append(float(cands[best]) if 0 < best < len(cands) - 1 else td)
        td_vals = np.array(td_vals)
        S.td_px = td_vals[cls_s]

    # Each master's noise (robust, ordinary pixels) for telling unstable pixels.
    sol_s = _sample_fit(S, kf, t0, S.td_px, allm)
    noise = []
    for i in range(len(ms)):
        r = _sample_resid(S, kf, t0, S.td_px, sol_s, i)[S.ok[i] & ~S.hot]
        noise.append(max(1.4826 * float(np.median(np.abs(r - np.median(r)))), 1.0) if r.size else 1.0)
    noise = np.array(noise)

    # The full fit, a block of pixels at a time; each block reads every master once. With Td
    # classes: a fit at the one Td gives each pixel's class, then the fit at its class' Td.
    npx = shape[0] * shape[1]
    bad = np.zeros(npx, bool)
    nreg = 0 if S.subm is None else int(S.subm[2].max()) + 1
    q = 3 + S.step + 2 * nreg + S.glow
    cols = [np.zeros(npx, np.float32) for _ in range(q)]
    cls_map = np.zeros(npx, np.uint8) if td_vals is not None else None
    designs = [_design(m, kf, t0, td, S.step, S.glow, S.subm) for m in ms]
    block = CHUNK * 2  # memory: masters x block x 4 bytes (28 masters: 29 MB)
    prog(FIT_STAGES[6])
    for lo in range(0, npx, block):
        prog(FIT_STAGES[6], lo / npx)
        hi = min(npx, lo + block)
        ys = [m.data().ravel()[lo:hi].copy() for m in ms]
        for c in range(0, hi - lo, CHUNK):
            Y = np.stack([y[c:c + CHUNK] for y in ys])
            ok = ~_saturated(ms, Y)
            Y = Y - boff[:, None]
            kill = _no_glow(ms, S.series, ok) if S.glow else None
            sol = _solve([(v, Y[i], w * ok[i]) for i, (v, w) in enumerate(designs)], kill)
            if td_vals is not None:
                cl = np.digitize(sol[:, 2], edges)
                cls_map[lo + c:lo + c + len(sol)] = cl
                tdp = td_vals[cl]
                per = lambda: (_design(m, kf, t0, tdp, S.step, S.glow, S.subm) for m in ms)  # noqa: E731 - one at a time (memory)
                sol = _solve(((v, Y[i], w * ok[i]) for i, (v, w) in enumerate(per())), kill, n=Y.shape[1], q=q)
            else:
                per = lambda: iter(designs)  # noqa: E731
            z2 = np.zeros(Y.shape[1])
            for i, (v, _w) in enumerate(per()):
                z2 += np.where(ok[i], ((Y[i] - np.minimum(_dot(sol, v), 65535)) / noise[i]) ** 2, 0.0)
            rms = np.sqrt(z2 / np.maximum(ok.sum(0), 1))
            bad[lo + c:lo + c + len(sol)] = (rms > UNSTABLE) | (ok.sum(0) < ok.shape[0] // 3)
            for col, x in zip(cols, sol.T):
                col[lo + c:lo + c + len(sol)] = x
    a, s, D, *rest = (c.reshape(shape) for c in cols)
    e = rest.pop(0) if S.step else None
    P = Q = None
    if nreg:
        P = np.stack([rest[2 * r] for r in range(nreg)])
        Q = np.stack([rest[2 * r + 1] for r in range(nreg)])
        rest = rest[2 * nreg:]
    G = rest.pop(0) if S.glow else None
    model = DarkModel(a, s, D, gains, k, t0, td, td_fitted, offset,
                      n_masters=len(ms), temp_range=(float(temps.min()), float(temps.max())) if temps.size else (t0, t0),
                      fitted_utc=time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime()), e=e, G=G,
                      td_vals=td_vals, td_cls=None if cls_map is None else cls_map.reshape(shape), bad=bad.reshape(shape),
                      b_gains=b_gains, b=b, be=be, P=P, Q=Q, tau=S.subm[0] if nreg else 0.0,
                      sub_gains=S.subm[1] if nreg else None, sub_reg=S.subm[2] if nreg else None, long_s=LONG_MODE_S)
    model.adc_bits = int(adc_bits)
    model.bin_mode = _pick_bin_mode(model, [m for m in masters if m.offset == offset and not m.full and m.bin > 1])
    if validate_model:
        prog(FIT_STAGES[7])
        model.report, model.extra["validation"] = validate(model, S, kf, prog)
    done = prog.done()
    model.report = f"{model.report}; {done}" if model.report else done
    return model


def _pick_bin_mode(model: DarkModel, binned: list[Master]) -> str:
    if not binned:
        return "sum"
    errs = {}
    for mode in ("sum", "mean"):
        e = 0.0
        for m in binned:
            d = m.data()
            p = transform(model.full_frame(m.t, m.gain, m.temp), m.bin, _roi_of(model, m, d.shape), m.fmt, mode)
            e += float(np.median(np.abs(d - p)))
        errs[mode] = e
    return min(errs, key=errs.get)


def _roi_of(model: DarkModel, m: Master, shape) -> tuple[int, int, int, int] | None:
    sensor = (model.a.shape[1], model.a.shape[0])
    if m.roi == "full" and shape == (sensor[1] // m.bin, sensor[0] // m.bin):
        return None
    h, w = shape
    return (*roi_origin(sensor, m.bin, w, h), w, h)


def validate(model: DarkModel, S: _Sample, kf, prog: FitProgress | None = None) -> tuple[str, list[dict]]:
    """Leave each master out in turn, predict it from the rest (sampled pixels), and compare
    the residual with the master's own noise (from the in-sample fit's scatter)."""
    ms = S.ms
    out = []
    sol_all = _sample_fit(S, kf, model.t0, S.td_px, np.ones(len(ms), bool))
    # at most VALIDATE_PER_SETTING masters per (gain, exposure), the coldest and warmest first
    # (a cool-down's dozens of one setting add time, not information)
    groups: dict = {}
    for i, m in enumerate(ms):
        groups.setdefault((m.gain, round(m.t, 4), m.bin, m.roi), []).append(i)
    check = set()
    for ix in groups.values():
        ix = sorted(ix, key=lambda i: ms[i].temp if math.isfinite(ms[i].temp) else 0.0)
        check.update(ix[:: max(len(ix) - 1, 1)][:VALIDATE_PER_SETTING])
    for i, m in enumerate(ms):
        if i not in check:
            continue
        if prog:
            prog(FIT_STAGES[7], len(out) / len(check))
        use = np.ones(len(ms), bool)
        use[i] = False
        # leaving out a gain's only exposure of some length is fine; leaving out its last two is not
        if len({mm.t for j, mm in enumerate(ms) if use[j] and mm.gain == m.gain}) < 1:
            continue
        sol = _sample_fit(S, kf, model.t0, S.td_px, use)
        r = _sample_resid(S, kf, model.t0, S.td_px, sol, i)
        ok = S.ok[i]
        sig = S.y[i] - sol @ np.array([1.0, kf(m.gain), 0.0] + ([float(m.t >= LONG_MODE_S)] if S.step else [])
                                      + [0.0] * (2 * (int(S.subm[2].max()) + 1) if S.subm else 0)
                                      + ([0.0] if S.glow else []))  # the dark signal
        cold = ok & ~S.hot
        r_in = _sample_resid(S, kf, model.t0, S.td_px, sol_all, i)
        # hot pixels whose signal stands SIGNIFICANT times the master's noise clear: in fewer, the
        # noise of the master (cold, few frames) and not the model sets the relative error
        noise = float(np.sqrt(np.mean(r_in[cold] ** 2))) if cold.any() else math.inf
        hot = S.hot & ok & (sig > SIGNIFICANT * noise)
        hot = hot if hot.sum() >= 10 else np.zeros_like(hot)
        out.append({"name": m.path.name, "gain": m.gain, "t": m.t, "temp": m.temp,
                    "rms": float(np.sqrt(np.mean(r[cold] ** 2))) if cold.any() else math.nan,
                    "rms_in": float(np.sqrt(np.mean(r_in[cold] ** 2))) if cold.any() else math.nan,
                    "hot_rel": float(np.median(np.abs(r[hot]) / np.maximum(sig[hot], 1))) if hot.any() and m.t > 0.5 else math.nan})
    longest = [o for o in out if o["t"] >= 9]
    rel = [o["hot_rel"] for o in longest if math.isfinite(o["hot_rel"])]
    rms = [o["rms"] / model.lsb for o in out]
    rms_in = [o["rms_in"] / model.lsb for o in out]
    txt = (f"left-out masters: typical pixel residual {np.median(rms):.2f} ADU ({model.adc_bits}-bit; {np.median(rms_in):.2f} fitted with them), "
           f"worst {np.max(rms):.2f}; "
           + (f"hot pixels at ≥ 9 s ({SIGNIFICANT}σ clear of the noise, {len(rel)} masters) within {100 * np.median(rel):.1f} % (median), "
              f"worst {100 * np.max(rel):.1f} %" if rel else ""))
    return txt, out

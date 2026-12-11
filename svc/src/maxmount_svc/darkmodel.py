# SPDX-License-Identifier: GPL-3.0-or-later
"""A dark-frame model for an uncooled camera: a dark for any exposure, gain, temperature, bin,
ROI and bit depth, fitted to dark sweeps (sets of full-frame masters, darks.py) taken at one
offset, on as many nights (temperatures) as there are.

Each pixel p of the full-resolution RAW16 frame is modelled as

    dark(p; g, t, T) = a(p) + k(g) s(p) + k(g) t 2^((T - T0) / Td) D(p) + [t > BIAS_MAX_S] e(p)

- a: the bias pattern added after the amplifier (the same at every gain);
- s: the bias pattern ahead of it, which the gain scales;
- D: the dark signal per second at 0 dB and T0 (dark current, hot pixels, amplifier glow);
- e: a step between the shortest exposures (bias frames) and real ones: the ASI224MC's frames
  of 1 s and more sit ~0.6 counts (12-bit) above its 32 us ones at 0 dB, ~0 from 10 dB;
- k(g): the conversion gain relative to 0 dB, measured from the hot pixels at each gain the
  sweeps cover (the median ratio of their dark slopes: a few hot pixels are erratic), log-interpolated between them (the camera's dB, 10^(g/20), beyond them);
- Td: the temperature over which the dark signal doubles, fitted when the masters span
  MIN_SPAN_C (DOUBLING_C otherwise).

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
BIAS_MAX_S = 0.01         # exposures this short are bias frames (no step e)
SIGNIFICANT = 20          # a hot pixel measures the gain when its slope is this many sigma clear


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
    e: np.ndarray | None = None  # the step for exposures over BIAS_MAX_S (None: none)

    def kgain(self, g: float) -> float:
        return _kgain(self.gains, self.k, g)

    def temp_factor(self, temp: float) -> float:
        return 1.0 if not math.isfinite(temp) else 2 ** ((temp - self.t0) / self.td)

    def full_frame(self, t: float, gain: float, temp: float) -> np.ndarray:
        """The RAW16 full-frame prediction (float32)."""
        k = self.kgain(gain)
        f = self.a + np.float32(k) * self.s + np.float32(k * t * self.temp_factor(temp)) * self.D
        return f + self.e if self.e is not None and t > BIAS_MAX_S else f

    def predict(self, fmt: str, bin_: int, roi, t: float, gain: float, temp: float) -> np.ndarray:
        """The dark for these settings in the frame's own units (float32); roi as transform()."""
        return transform(self.full_frame(t, gain, temp), bin_, roi, fmt, self.bin_mode)

    def describe(self) -> str:
        lo, hi = self.temp_range
        td = f"doubling every {self.td:.1f} °C" + ("" if self.td_fitted else " (assumed: sweeps span too little temperature)")
        return (f"dark model from {self.n_masters} masters, {lo:.1f} to {hi:.1f} °C, gains {self.gains.min():g}–{self.gains.max():g} dB, "
                f"{td}")

    # -- persistence ----------------------------------------------------------------------------
    def save(self, path: str | Path) -> Path:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        tmp = p.with_name(p.stem + ".tmp.npz")
        np.savez(tmp, a=self.a, s=self.s, D=self.D, gains=self.gains, k=self.k,
                 **({} if self.e is None else {"e": self.e}),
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
                       bin_mode, int(n), (tlo, thi), when, report, e=z["e"] if "e" in z.files else None)


def model_path(directory: str | Path, offset: int | None) -> Path:
    return Path(directory).expanduser() / ("darkmodel.npz" if offset is None else f"darkmodel_o{offset}.npz")


# -- fitting ------------------------------------------------------------------------------------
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
        self.step = any(m.t <= BIAS_MAX_S for m in ms) and any(m.t > BIAS_MAX_S for m in ms)


def _x(m: Master, t0: float, td: float) -> float:
    return m.t * (2 ** ((m.temp - t0) / td) if math.isfinite(m.temp) else 1.0)


def _gain_curve(S: _Sample, t0: float, td: float):
    """k(g) relative to 0 dB: the median ratio of the hot pixels' dark slopes at each gain to
    those at the lowest gain, each pixel's slope from its unclipped exposures over BIAS_MAX_S at
    that gain (all exposures if fewer than two are). Only pixels whose slope at the lowest gain
    stands SIGNIFICANT times the ordinary pixels' scatter above theirs count, and of many, the
    stronger half. A median: some hot pixels are erratic (a least-squares ratio followed the
    strongest few: 3.4 for 1.7 at 5 dB on the ASI224MC)."""
    slopes = {}
    for g in sorted({m.gain for m in S.ms}):
        rows = [i for i, m in enumerate(S.ms) if m.gain == g and m.t > BIAS_MAX_S]
        if len(rows) < 2:
            rows = [i for i, m in enumerate(S.ms) if m.gain == g]
        x = np.array([_x(S.ms[i], t0, td) for i in rows])[:, None]
        y = S.y[rows]
        w = (y < CLIP).astype(np.float64)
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


def _solve(rows: list[tuple[np.ndarray, np.ndarray, float]]):
    """Per-pixel weighted least squares for (a, s, D[, e]): rows of (design vector, y, weight)
    with y one master's values; weight 0 where y clips."""
    n, q = rows[0][1].size, len(rows[0][0])
    A = np.zeros((n, q, q))
    r = np.zeros((n, q))
    for v, y, w in rows:
        wy = w * (y < CLIP)
        A += wy[:, None, None] * np.outer(v, v)[None]
        r += (wy * y)[:, None] * v[None]
    A += np.eye(q)[None] * 1e-9 * (A.trace(axis1=1, axis2=2)[:, None, None] + 1)
    return np.linalg.solve(A, r[..., None])[..., 0]


def _design(m: Master, kf, t0: float, td: float, step: bool = True):
    k = kf(m.gain)
    v = [1.0, k, k * _x(m, t0, td)] + ([1.0 if m.t > BIAS_MAX_S else 0.0] if step else [])
    return np.array(v), m.n / k ** 2


def _sample_fit(S: _Sample, kf, t0, td, use: np.ndarray):
    rows = []
    for i, m in enumerate(S.ms):
        if use[i]:
            v, w = _design(m, kf, t0, td, S.step)
            rows.append((v, S.y[i], w))
    return _solve(rows)


def _sample_resid(S: _Sample, kf, t0, td, sol, i):
    v, _ = _design(S.ms[i], kf, t0, td, S.step)
    return S.y[i] - sol @ v


def clipped_bias(ms: list[Master]) -> list[Master]:
    """The bias masters (shortest exposure per gain) whose read noise clips at zero."""
    out = []
    for g in {m.gain for m in ms}:
        b = min((m for m in ms if m.gain == g), key=lambda m: m.t)
        d = b.data()
        if d.min() <= FLOOR and np.count_nonzero(d <= d.min() + 1e-3) > FLOOR_FRACTION * d.size:
            out.append(b)
    return out


def fit(masters: list[Master], offset: int | None = None, td: float | None = None, validate_model: bool = True) -> DarkModel:
    """Fit the model to the full-frame 16-bit masters at this offset (at least two gains and
    two exposures). Bin-2 masters, if any, choose the bin mode."""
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
            tot += float(((m.n / kf(m.gain) ** 2) * (S.y[i] < CLIP) * r ** 2).sum())
        return tot

    td_fitted = False
    if td is None:
        td = DOUBLING_C
        if temps.size and temps.max() - temps.min() >= MIN_SPAN_C:
            cands = np.arange(3.0, 20.01, 0.25)
            scores = [score(c) for c in cands]
            td, td_fitted = float(cands[int(np.argmin(scores))]), True
    gains, k = _gain_curve(S, t0, td)
    kf = lambda x: _kgain(gains, k, x)  # noqa: E731

    # The full fit, a block of pixels at a time; each block reads every master once.
    npx = shape[0] * shape[1]
    q = 4 if S.step else 3
    cols = [np.zeros(npx, np.float32) for _ in range(q)]
    designs = [_design(m, kf, t0, td, S.step) for m in ms]
    block = CHUNK * 2  # memory: masters x block x 4 bytes (28 masters: 29 MB)
    for lo in range(0, npx, block):
        hi = min(npx, lo + block)
        ys = [m.data().ravel()[lo:hi].copy() for m in ms]
        for c in range(0, hi - lo, CHUNK):
            sol = _solve([(v, y[c:c + CHUNK], w) for (v, w), y in zip(designs, ys)])
            for col, x in zip(cols, sol.T):
                col[lo + c:lo + c + len(sol)] = x
    a, s, D, *e = (c.reshape(shape) for c in cols)
    model = DarkModel(a, s, D, gains, k, t0, td, td_fitted, offset,
                      n_masters=len(ms), temp_range=(float(temps.min()), float(temps.max())) if temps.size else (t0, t0),
                      fitted_utc=time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime()), e=e[0] if e else None)
    model.bin_mode = _pick_bin_mode(model, [m for m in masters if m.offset == offset and not m.full and m.bin > 1])
    if validate_model:
        model.report, model.extra["validation"] = validate(model, S, kf)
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


def validate(model: DarkModel, S: _Sample, kf) -> tuple[str, list[dict]]:
    """Leave each master out in turn, predict it from the rest (sampled pixels), and compare
    the residual with the master's own noise (from the in-sample fit's scatter)."""
    ms = S.ms
    out = []
    sol_all = _sample_fit(S, kf, model.t0, model.td, np.ones(len(ms), bool))
    for i, m in enumerate(ms):
        use = np.ones(len(ms), bool)
        use[i] = False
        # leaving out a gain's only exposure of some length is fine; leaving out its last two is not
        if len({mm.t for j, mm in enumerate(ms) if use[j] and mm.gain == m.gain}) < 1:
            continue
        sol = _sample_fit(S, kf, model.t0, model.td, use)
        r = _sample_resid(S, kf, model.t0, model.td, sol, i)
        ok = S.y[i] < CLIP
        sig = S.y[i] - sol @ np.array([1.0, kf(m.gain), 0.0] + ([float(m.t > BIAS_MAX_S)] if S.step else []))  # dark signal
        hot = S.hot & ok
        cold = ok & ~S.hot
        r_in = _sample_resid(S, kf, model.t0, model.td, sol_all, i)
        out.append({"name": m.path.name, "gain": m.gain, "t": m.t, "temp": m.temp,
                    "rms": float(np.sqrt(np.mean(r[cold] ** 2))) if cold.any() else math.nan,
                    "rms_in": float(np.sqrt(np.mean(r_in[cold] ** 2))) if cold.any() else math.nan,
                    "hot_rel": float(np.median(np.abs(r[hot]) / np.maximum(sig[hot], 1))) if hot.any() and m.t > 0.5 else math.nan})
    longest = [o for o in out if o["t"] >= 9]
    rel = [o["hot_rel"] for o in longest if math.isfinite(o["hot_rel"])]
    rms = [o["rms"] / 16 for o in out]
    rms_in = [o["rms_in"] / 16 for o in out]
    txt = (f"left-out masters: typical pixel residual {np.median(rms):.2f} ADU (12-bit; {np.median(rms_in):.2f} fitted with them), "
           f"worst {np.max(rms):.2f}; "
           + (f"hot pixels at ≥ 9 s within {100 * np.median(rel):.1f} % (median), worst series {100 * np.max(rel):.1f} %" if rel else ""))
    return txt, out

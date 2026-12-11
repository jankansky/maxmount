# SPDX-License-Identifier: GPL-3.0-or-later
"""Dark frames for an uncooled camera (the widefield finder): master darks taken with the lens
capped, matched to the frame's settings, and subtracted from what is shown and solved.

A master dark is the per-pixel mean of N frames with each pixel's lowest and highest value
left out (cosmic rays, a stray light leak in one frame), kept as 32-bit float FITS in the
library's directory, one per (format, bin, ROI, exposure, gain): dark_<key>.fits. Exposure and
gain must match the frame's (dark current scales with neither exactly); the sensor temperature
when it was taken is recorded, and the status says how far the sensor has drifted from it.

Subtraction removes the dark's pattern (hot pixels, amplifier glow, column offsets) but keeps
its median level: frame - (dark - median(dark)). The sky level then stays where it was and
nothing clips at zero; the result keeps the frame's dtype. Saved frames stay raw (their
DARKFILE card names the matching master) so they can be calibrated properly later.
"""
from __future__ import annotations

import math
import threading
import time
from pathlib import Path

import numpy as np

from . import fitsio


def dark_key(fmt: str, bin_: int, roi: str, exposure_ms: float, gain_db: float) -> str:
    return f"{fmt}_bin{int(bin_)}_{roi}_{exposure_ms:g}ms_{gain_db:.1f}dB"


class Stack:
    """Running per-pixel sum, minimum and maximum: the mean without the extremes."""

    def __init__(self):
        self.n = 0
        self.sum = self.lo = self.hi = None

    def add(self, frame: np.ndarray) -> None:
        f = np.asarray(frame)
        if self.sum is None:
            self.sum, self.lo, self.hi = f.astype(np.float64), f.copy(), f.copy()
        else:
            if f.shape != self.sum.shape:
                raise ValueError(f"dark frame size changed: {f.shape} after {self.sum.shape}")
            self.sum += f
            np.minimum(self.lo, f, out=self.lo)
            np.maximum(self.hi, f, out=self.hi)
        self.n += 1

    def master(self) -> np.ndarray:
        if self.n >= 3:
            return ((self.sum - self.lo - self.hi) / (self.n - 2)).astype(np.float32)
        return (self.sum / max(self.n, 1)).astype(np.float32)


def subtract(frame: np.ndarray, dark: np.ndarray, pedestal: float, full_scale: float) -> np.ndarray:
    """frame - (dark - pedestal), clipped to the frame's range, in the frame's dtype."""
    out = frame.astype(np.float32) - (dark - np.float32(pedestal))
    return np.clip(np.rint(out), 0, full_scale).astype(frame.dtype)


def fill_bad(frame: np.ndarray, bad: np.ndarray, step: int = 1) -> np.ndarray:
    """frame with its bad pixels (bool mask) replaced by the median of their good neighbours
    step pixels away (left, right, up, down; step 2 keeps a Bayer mosaic's colour). A pixel
    with no good neighbour stays as it is."""
    ys, xs = np.nonzero(bad)
    if ys.size == 0:
        return frame
    h, w = frame.shape[:2]
    vals = np.full((4, ys.size), np.nan, np.float32)
    for k, (dy, dx) in enumerate(((0, -step), (0, step), (-step, 0), (step, 0))):
        y, x = ys + dy, xs + dx
        inside = (y >= 0) & (y < h) & (x >= 0) & (x < w)
        yy, xx = np.clip(y, 0, h - 1), np.clip(x, 0, w - 1)
        good = inside & ~bad[yy, xx]
        vals[k, good] = frame[yy[good], xx[good]]
    have = np.isfinite(vals).any(0)
    out = frame.copy()
    with np.errstate(all="ignore"):
        med = np.nanmedian(vals[:, have], axis=0)
    out[ys[have], xs[have]] = np.rint(med).astype(frame.dtype) if np.issubdtype(frame.dtype, np.integer) else med
    return out


class DarkLibrary:
    """Master darks on disk (directory), cached in memory once read."""

    def __init__(self, directory: str | Path):
        self.dir = Path(directory).expanduser()
        self._lock = threading.Lock()
        self._cache: dict[str, tuple[float, np.ndarray, float, dict]] = {}  # key -> (mtime, dark, median, header)

    def path(self, key: str) -> Path:
        return self.dir / f"dark_{key}.fits"

    def get(self, key: str):
        """(dark float32, median, header) for key, or None."""
        p = self.path(key)
        try:
            mt = p.stat().st_mtime
        except OSError:
            return None
        with self._lock:
            c = self._cache.get(key)
            if c is not None and c[0] == mt:
                return c[1], c[2], c[3]
        try:
            data, hdr = fitsio.read(p)
        except Exception:  # noqa: BLE001 - unreadable: as if there were none
            return None
        dark = np.asarray(data, dtype=np.float32)
        med = float(np.median(dark))
        with self._lock:
            self._cache[key] = (mt, dark, med, hdr)
        return dark, med, hdr

    def save(self, key: str, master: np.ndarray, cards: list) -> Path:
        self.dir.mkdir(parents=True, exist_ok=True)
        p = fitsio.write(self.path(key), master.astype(np.float32), cards)
        with self._lock:
            self._cache.pop(key, None)
        return p


class DarkJob:
    """Taking N darks in a thread: frames from grab() (raw, the lens capped) into a master."""

    def __init__(self, n: int, key: str, grab, on_done):
        self.n, self.key = n, key
        self.done_frames = 0
        self.stack = Stack()
        self.error = ""
        self.finished = threading.Event()
        self.started = time.time()
        self._cancel = threading.Event()
        self._grab, self._on_done = grab, on_done
        self.thread = threading.Thread(target=self._run, daemon=True, name="darks")
        self.thread.start()

    def cancel(self) -> None:
        self._cancel.set()

    def _run(self) -> None:
        try:
            while self.done_frames < self.n and not self._cancel.is_set():
                self.stack.add(self._grab())
                self.done_frames += 1
            if self._cancel.is_set():
                self.error = "cancelled"
        except Exception as e:  # noqa: BLE001 - reported in the status
            self.error = str(e) or type(e).__name__
        finally:
            try:
                self._on_done(self)  # the master saved before anyone waiting on finished looks
            finally:
                self.finished.set()


def temp_text(t_now: float, t_dark) -> str:
    try:
        t_dark = float(t_dark)
    except (TypeError, ValueError):
        return ""
    if not (math.isfinite(t_now) and math.isfinite(t_dark)):
        return ""
    d = t_now - t_dark
    return f", sensor {d:+.1f} °C since" + (": take new darks" if abs(d) > 3 else "")

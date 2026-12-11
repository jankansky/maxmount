# SPDX-License-Identifier: GPL-3.0-or-later
"""Flat fields for the widefield camera, from the twilight sky.

The run (WidefieldService "twilight_flats", widefield.py):
  1. the mount goes to the flattest patch of the twilight sky, 13 deg from the zenith away
     from the Sun (Chromey & Hasselbacher 1996), and to a different point on a 0.7 deg ring
     around it for every frame, so a median removes the stars (they also drift: the mount
     holds alt-az); the points go round the ring, so the sky's residual gradient across the
     5 deg field partly averages out;
  2. the exposure follows the sky: each frame's brightest channel aims at TARGET of the
     range above the dark, extrapolating the sky's fading (or brightening, at dawn) from the
     frames so far; frames outside LO..HI are not used;
  3. each frame, its dark subtracted (the dark model's, for any exposure and temperature),
     is divided by each colour channel's median in the middle of the frame: the flat is per
     channel, its colour balance left to the photometric calibration;
  4. the frames are combined per pixel (mean after clipping at 3 sigma about the median)
     and each channel scaled to a median of 1.

The flat is kept full frame, bin 1 (FlatLibrary); for_frame bins and crops it to a frame's
settings. Vignetting depends on the lens' f-stop and focus, and dust moves: the status shows
the flat's age, and a new flat is due after changing either.
"""
from __future__ import annotations

import math
import re
import threading
import time
from pathlib import Path

import numpy as np

from . import darkmodel, fitsio

DEG = math.pi / 180
GOLDEN = math.pi * (3 - math.sqrt(5))
FLAT_ZD_DEG = 13.0        # the flattest patch of twilight sky: this far from the zenith, away from the Sun
DITHER_DEG = 0.7          # frames on a ring this far around it
SUN_HIGH_DEG = -1.0       # twilight: the Sun between these elevations
SUN_LOW_DEG = -12.0
TARGET, LO, HI = 0.35, 0.15, 0.60   # the brightest channel's level: aimed at, and kept (fractions of the range)
N_FRAMES = 20
MIN_FRAMES = 7
MAX_EXPOSURE_MS = 15000.0
CLIP_SIGMA = 3.0


def flat_spot(sun_az: float, sun_el: float) -> tuple[float, float]:
    """(az, el), rad: FLAT_ZD_DEG from the zenith, on the side away from the Sun."""
    return (sun_az + math.pi) % (2 * math.pi), math.pi / 2 - FLAT_ZD_DEG * DEG


def dither(k: int, az: float, el: float) -> tuple[float, float]:
    """The k-th pointing on the DITHER_DEG ring around (az, el): steps of the golden angle, so
    every few frames go all the way round."""
    ang = k * GOLDEN
    d = DITHER_DEG * DEG
    return (az + d * math.cos(ang) / max(math.cos(el), 0.05)) % (2 * math.pi), el + d * math.sin(ang)


def channels(bayer: str) -> list[tuple[slice, slice]]:
    """The colour channels of a frame: the four 2 x 2 sub-lattices of a Bayer mosaic (one per
    position, both greens separate), or the whole frame."""
    if not bayer:
        return [(slice(None), slice(None))]
    return [(slice(i, None, 2), slice(j, None, 2)) for i in (0, 1) for j in (0, 1)]


def channel_names(bayer: str) -> list[str]:
    if not bayer:
        return ["mono"]
    out, seen = [], {}
    for c in bayer:
        seen[c] = seen.get(c, 0) + 1
        out.append(c + (str(seen[c]) if bayer.count(c) > 1 else ""))
    return out


def _centre(a: np.ndarray) -> np.ndarray:
    h, w = a.shape
    return a[h // 4: h - h // 4, w // 4: w - w // 4]


def levels(signal: np.ndarray, bayer: str) -> list[float]:
    """Each channel's median in the middle half of the frame (signal: dark subtracted)."""
    return [float(np.median(_centre(signal[s]))) for s in channels(bayer)]


def normalise(signal: np.ndarray, bayer: str) -> np.ndarray:
    """The frame divided, channel by channel, by that channel's median in the middle (float16:
    near 1, so 0.05 % steps, well under a frame's noise; half the memory)."""
    out = np.empty(signal.shape, np.float16)
    for s, lv in zip(channels(bayer), levels(signal, bayer)):
        out[s] = signal[s] / max(lv, 1e-6)
    return out


def next_exposure(history: list[tuple[float, float, float]], t_next: float, full: float, lo_ms: float, hi_ms: float) -> float:
    """The exposure (ms) for a frame starting at t_next (s) to reach TARGET * full: history is
    (start time s, exposure ms, brightest channel's level) of the frames so far. The sky's rate
    (level per ms) is extrapolated in log from the last frames, to the frame's middle."""
    rate = [(t + e / 2000, lv / e) for t, e, lv in history if lv > 0 and e > 0]
    if not rate:
        return lo_ms
    t1, r1 = rate[-1]
    slope = 0.0
    if len(rate) >= 2:
        t0, r0 = rate[-2] if rate[-1][0] - rate[-2][0] > 1 else rate[0]
        if t1 - t0 > 1:
            slope = (math.log(r1) - math.log(r0)) / (t1 - t0)
    e = TARGET * full / r1
    for _ in range(3):  # the level at the middle of the frame itself
        e = TARGET * full / (r1 * math.exp(slope * (t_next + e / 2000 - t1)))
    return float(min(max(e, lo_ms), hi_ms))


def combine(frames: list[np.ndarray], bayer: str) -> tuple[np.ndarray, dict]:
    """The flat from normalised frames: per pixel, the mean of the frames within CLIP_SIGMA of
    their median (stars and satellites out); each channel then scaled to a median of 1.
    Returns (flat float32, stats: per channel the corner level, the pixel noise)."""
    n = len(frames)
    h, w = frames[0].shape
    flat = np.empty((h, w), np.float32)
    a = np.empty((h, w), np.float32)
    b = np.empty((h, w), np.float32)
    for y0 in range(0, h, 64):  # in strips: 20 frames of a full sensor stay small on the Pi
        cube = np.stack([f[y0:y0 + 64] for f in frames]).astype(np.float32)
        med = np.median(cube, axis=0)
        sig = np.maximum(np.median(np.abs(cube - med), axis=0) * np.float32(1.4826), np.float32(1e-4))
        keep = np.abs(cube - med) <= CLIP_SIGMA * sig
        cnt = keep.sum(axis=0)
        flat[y0:y0 + 64] = np.where(cnt > 0, (cube * keep).sum(axis=0) / np.maximum(cnt, 1), med)
        # Noise: the halves of the frames against each other (independent of the flat's structure).
        a[y0:y0 + 64] = np.median(cube[0::2], axis=0) if n >= 4 else cube[0]
        b[y0:y0 + 64] = np.median(cube[1::2], axis=0) if n >= 4 else cube[-1]
    stats = {"n": n, "channels": []}
    for name, s in zip(channel_names(bayer), channels(bayer)):
        flat[s] /= float(np.median(flat[s]))
        f = flat[s]
        ch, cw = f.shape
        k = max(4, min(ch, cw) // 10)
        corners = np.concatenate([f[:k, :k].ravel(), f[:k, -k:].ravel(), f[-k:, :k].ravel(), f[-k:, -k:].ravel()])
        d = _centre(a[s] - b[s])
        noise = 1.4826 * float(np.median(np.abs(d - np.median(d)))) / 2  # one half's mean noise, ~ the flat's
        stats["channels"].append({"name": name, "corner": float(np.median(corners)) / float(np.median(_centre(f))),
                                  "noise": noise})
    return flat, stats


def for_frame(flat: np.ndarray, sensor: tuple[int, int], bin_: int, w: int, h: int, origin=None) -> np.ndarray | None:
    """The full-frame flat as a frame with bin_ and a w x h ROI sees it (the mean of each
    bin x bin block; the ROI at origin (binned px), or where darkmodel.roi_origin centres it),
    or None if it does not fit."""
    f = flat
    if bin_ > 1:
        H, W = f.shape[0] // bin_ * bin_, f.shape[1] // bin_ * bin_
        f = f[:H, :W].reshape(H // bin_, bin_, W // bin_, bin_).mean(axis=(1, 3))
    x0, y0 = darkmodel.roi_origin(sensor, bin_, w, h) if origin is None else (int(origin[0]), int(origin[1]))
    if (w, h) == (f.shape[1], f.shape[0]):
        x0 = y0 = 0
    out = f[y0:y0 + h, x0:x0 + w]
    return out if out.shape == (h, w) else None


def apply(frame: np.ndarray, flat: np.ndarray, pedestal: float, full_scale: float) -> np.ndarray:
    """A dark-subtracted frame (darks.subtract: signal above pedestal) divided by the flat,
    the pedestal kept; same dtype."""
    sig = frame.astype(np.float32) - np.float32(pedestal)
    out = sig / np.maximum(flat, np.float32(0.05)) + np.float32(pedestal)
    if np.issubdtype(frame.dtype, np.integer):
        return np.clip(np.rint(out), 0, full_scale).astype(frame.dtype)
    return out.astype(frame.dtype)


def summary(stats: dict) -> str:
    ch = stats["channels"]
    corner = ", ".join(f"{c['name']} {c['corner'] * 100:.0f}" for c in ch)
    noise = max(c["noise"] for c in ch)
    return f"{stats['n']} frames; corners at {corner} % of the centre; pixel noise {noise * 100:.2f} %"


FLAT_NAME = re.compile(r"^flat_(?:(?P<key>.+)_)?(?P<stamp>\d{8}-\d{6})\.fits$")


def safe_key(key: str) -> str:
    """A flat's key (a filter name) as it goes in a file name."""
    return re.sub(r"[^A-Za-z0-9.+-]+", "-", key).strip("-")


class FlatLibrary:
    """Flats on disk, flat_<UTC>.fits or, keyed (a filter), flat_<key>_<UTC>.fits; the newest
    for a key is used. Cached once read."""

    def __init__(self, directory: str | Path):
        self.dir = Path(directory).expanduser()
        self._lock = threading.Lock()
        self._cache: dict = {}   # key -> (path, mtime, flat, header)

    def files(self, key: str = "") -> list[Path]:
        """The flats for key, oldest first."""
        want = safe_key(key)
        out = []
        for p in self.dir.glob("flat_*.fits"):
            m = FLAT_NAME.match(p.name)
            if m and (m["key"] or "") == want:
                out.append((m["stamp"], p))
        return [p for _, p in sorted(out)]

    def latest(self, key: str = ""):
        """(flat float32, header, path) of the newest flat for key, or None."""
        fs = self.files(key)
        if not fs:
            return None
        p = fs[-1]
        try:
            mt = p.stat().st_mtime
        except OSError:
            return None
        with self._lock:
            c = self._cache.get(key)
            if c is not None and c[0] == p and c[1] == mt:
                return c[2], c[3], p
        try:
            data, hdr = fitsio.read(p)
        except Exception:  # noqa: BLE001 - unreadable: as if there were none
            return None
        flat = np.asarray(data, np.float32)
        with self._lock:
            self._cache[key] = (p, mt, flat, hdr)
        return flat, hdr, p

    def save(self, flat: np.ndarray, cards: list, t: float | None = None, key: str = "") -> Path:
        self.dir.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y%m%d-%H%M%S", time.gmtime(time.time() if t is None else t))
        k = safe_key(key)
        return fitsio.write(self.dir / (f"flat_{k}_{stamp}.fits" if k else f"flat_{stamp}.fits"), flat.astype(np.float32), cards)


def age_text(hdr: dict, now: float | None = None) -> str:
    when = str(hdr.get("DATE-OBS", ""))
    try:
        t = time.mktime(time.strptime(when[:19], "%Y-%m-%dT%H:%M:%S")) - time.timezone
    except ValueError:
        return "of unknown age"
    days = ((time.time() if now is None else now) - t) / 86400
    return "from today" if days < 1 else f"{days:.0f} days old"

# SPDX-License-Identifier: GPL-3.0-or-later
"""Spectrum integrations: the raw frames of a slitless observation kept for reduction
(specreduce.py), and the calibration frames it needs.

A session is a directory <data_dir>/zwo/spectra/<UTC start>_<kind>_<target>/ holding
  session.json     what, when, how: kind, target, grating geometry, camera settings, site,
                   the mount's target position at the start and the end
  frames.jsonl     one line per frame: time, cube file and index, the cut-out's origin on the
                   sensor, the zero order in it and its flux
  frames_NNN.fits  object / standard: cubes (uint16, up to CUBE_FRAMES frames) of cut-outs
                   around the zero order and the spectrum (the box from the zero order to the
                   red end, plus margins), not whole frames: a 3008 x 512 strip is 3 MB, the
                   cut-out about 0.4 MB
  master.fits      dark / flat: the mean of the frames without each pixel's highest and
                   lowest value, over the whole sensor (the ROI is set to full for these, so
                   it covers wherever tracking later puts the object's cut-outs)

Frames are written by a thread, so the camera's video thread never waits for the disk.
"""
from __future__ import annotations

import json
import logging
import math
import queue
import threading
import time
from pathlib import Path

import numpy as np

from . import fitsio

log = logging.getLogger(__name__)
NS = 1_000_000_000
CUBE_FRAMES = 60
MARGIN_PX = 48      # around the spectrum's line, each side (binned px)
KINDS = ("object", "standard", "dark", "flat")


def utc(t_ns: int) -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(t_ns / NS)) + f".{t_ns % NS // 1_000_000:03d}"


def _safe(s: str) -> str:
    return "".join(ch if ch.isalnum() or ch in "-_+" else "_" for ch in s)[:40] or "unnamed"


def cutout_box(z: tuple[float, float], g, binning: int, shape: tuple[int, int]) -> tuple[int, int, int, int]:
    """(x0, y0, w, h) in frame px: the zero order, the spectrum to the red end and margins."""
    s1 = float(g.s_of(g.wl_max_nm, binning)) + 20
    a = math.radians(g.angle_deg)
    xs = [z[0], z[0] + s1 * math.cos(a)]
    ys = [z[1], z[1] + s1 * math.sin(a)]
    h, w = shape
    x0 = max(int(math.floor(min(xs))) - MARGIN_PX, 0)
    x1 = min(int(math.ceil(max(xs))) + MARGIN_PX + 1, w)
    y0 = max(int(math.floor(min(ys))) - MARGIN_PX, 0)
    y1 = min(int(math.ceil(max(ys))) + MARGIN_PX + 1, h)
    return x0, y0, max(x1 - x0, 1), max(y1 - y0, 1)


class SpecRecorder:
    """One integration. offer() from the video thread; stop() finishes the files."""

    def __init__(self, directory: Path, kind: str, meta: dict, max_s: float = 0.0, max_frames: int = 0):
        if kind not in KINDS:
            raise ValueError(f"kind must be one of {', '.join(KINDS)}")
        self.kind, self.meta = kind, dict(meta)
        self.t0 = time.time_ns()
        name = meta.get("target") or ("calibration" if kind in ("dark", "flat") else "target")
        self.dir = Path(directory) / "spectra" / f"{time.strftime('%Y%m%dT%H%M%S', time.gmtime(self.t0 / NS))}_{kind}_{_safe(name)}"
        self.dir.mkdir(parents=True, exist_ok=True)
        self.max_s, self.max_frames = max_s, max_frames
        self.frames = 0
        self.rejected_no_zero = 0
        self.done = threading.Event()
        self.reason = ""
        self._q: queue.Queue = queue.Queue(maxsize=400)
        self._box: tuple | None = None
        self._cube: list = []
        self._cube_meta: list = []
        self._cubes = 0
        self._sum = self._min = self._max = None
        self._exp: set = set()
        self._stopping = False
        self._log = open(self.dir / "frames.jsonl", "w")
        self._t_last = self.t0
        self._thread = threading.Thread(target=self._run, daemon=True, name="spec-writer")
        self._thread.start()
        self._write_session()

    @property
    def active(self) -> bool:
        return not self._stopping and not self.done.is_set()

    def elapsed_s(self) -> float:
        return (time.time_ns() - self.t0) / NS

    def offer(self, frame: np.ndarray, t_mid_ns: int, origin: tuple[int, int], z: tuple[float, float] | None,
              g=None, binning: int = 1, exposure_s: float = 0.0, zero_flux: float = float("nan")) -> None:
        """A video frame (origin: its ROI's position on the sensor, binned px; z: the zero
        order in frame px, or None)."""
        if not self.active:
            return
        if (self.max_frames and self.frames >= self.max_frames) or (self.max_s and self.elapsed_s() >= self.max_s):
            self.stop("the planned length was reached")
            return
        if self.kind in ("object", "standard"):
            if z is None or g is None:
                self.rejected_no_zero += 1
                return
            box = cutout_box(z, g, binning, frame.shape[:2])
            if self._box is None or box[2:] != self._box[2:] or abs(box[0] - self._box[0]) > MARGIN_PX // 2 or abs(box[1] - self._box[1]) > MARGIN_PX // 2:
                self._q.put(("flush", None))
                self._box = box
            x0, y0, w, h = self._box
            if x0 + w > frame.shape[1] or y0 + h > frame.shape[0]:
                return
            cut = frame[y0:y0 + h, x0:x0 + w]
            cut = (cut.astype(np.uint16) << 8) if cut.dtype == np.uint8 else cut.astype(np.uint16)
            meta = {"t_mid_ns": int(t_mid_ns), "exp_s": exposure_s, "box": [int(origin[0] + x0), int(origin[1] + y0)],
                    "zero": [float(z[0] - x0), float(z[1] - y0)], "zero_flux": float(zero_flux) if math.isfinite(zero_flux) else None}
            item = ("cut", (cut.copy(), meta))
        else:
            f = (frame.astype(np.uint16) << 8) if frame.dtype == np.uint8 else frame.astype(np.uint16)
            item = ("full", (f.copy(), {"t_mid_ns": int(t_mid_ns), "exp_s": exposure_s, "origin": list(origin)}))
        try:
            self._q.put_nowait(item)
            self.frames += 1
            self._t_last = t_mid_ns
        except queue.Full:
            pass  # the disk is behind: the frame is dropped (and not counted)

    def stop(self, reason: str = "stopped") -> None:
        if self._stopping:
            return
        self._stopping = True
        self.reason = reason
        self._q.put(("end", None))

    def wait(self, timeout: float | None = None) -> bool:
        return self.done.wait(timeout)

    def status(self) -> dict:
        return {"spec_session": str(self.dir), "spec_kind": self.kind, "spec_frames": self.frames,
                "spec_elapsed_s": self.elapsed_s() if self.active else (self._t_last - self.t0) / NS,
                "spec_active": self.active}

    # -- writer thread -------------------------------------------------------------------------
    def _run(self) -> None:
        try:
            while True:
                kind, item = self._q.get()
                if kind == "end":
                    break
                if kind == "flush":
                    self._flush()
                elif kind == "cut":
                    cut, meta = item
                    self._cube.append(cut)
                    self._cube_meta.append(meta)
                    if len(self._cube) >= CUBE_FRAMES:
                        self._flush()
                elif kind == "full":
                    f, meta = item
                    self._accumulate(f, meta)
            self._flush()
            if self.kind in ("dark", "flat"):
                self._write_master()
        except Exception as e:  # noqa: BLE001
            log.exception("spectrum recorder")
            self.reason = f"{self.reason}; writing failed: {e}"
        finally:
            self._log.close()
            self.meta["end_ns"] = self._t_last
            self._write_session(final=True)
            self.done.set()

    def _flush(self) -> None:
        if not self._cube:
            return
        name = f"frames_{self._cubes:03d}.fits"
        cube = np.stack(self._cube)
        fitsio.write(self.dir / name, cube, [("OBJECT", self.meta.get("target", "")), ("IMAGETYP", self.kind),
                                             ("DATE-OBS", utc(self._cube_meta[0]["t_mid_ns"])),
                                             ("XORGSUBF", self._cube_meta[0]["box"][0]), ("YORGSUBF", self._cube_meta[0]["box"][1]),
                                             ("COMMENT", "slitless spectrum cut-outs; per-frame data in frames.jsonl")])
        for k, m in enumerate(self._cube_meta):
            self._log.write(json.dumps({"file": name, "k": k, **m}) + "\n")
        self._log.flush()
        self._cubes += 1
        self._cube, self._cube_meta = [], []

    def _accumulate(self, f: np.ndarray, meta: dict) -> None:
        if self._sum is None or self._sum.shape != f.shape:
            self._sum = np.zeros(f.shape, np.float64)
            self._min = np.full(f.shape, np.iinfo(np.uint16).max, np.uint16)
            self._max = np.zeros(f.shape, np.uint16)
            self._n = 0
            self._origin = meta["origin"]
        self._sum += f
        np.minimum(self._min, f, out=self._min)
        np.maximum(self._max, f, out=self._max)
        self._n += 1
        self._exp.add(round(meta["exp_s"], 6))
        self._log.write(json.dumps(meta) + "\n")

    def _write_master(self) -> None:
        if self._sum is None:
            return
        n = self._n
        if n >= 5:  # without each pixel's highest and lowest value (cosmic rays, a stray glint)
            m = (self._sum - self._min - self._max) / (n - 2)
        else:
            m = self._sum / n
        fitsio.write(self.dir / "master.fits", m.astype(np.float32),
                     [("IMAGETYP", self.kind), ("NCOMBINE", n), ("EXPTIME", max(self._exp) if self._exp else 0.0),
                      ("XORGSUBF", self._origin[0]), ("YORGSUBF", self._origin[1]),
                      ("COMMENT", "mean without each pixel's min and max" if n >= 5 else "mean")])

    def _write_session(self, final: bool = False) -> None:
        d = {**self.meta, "kind": self.kind, "start_ns": self.t0, "frames": self.frames, "cubes": self._cubes,
             "dropped_no_zero_order": self.rejected_no_zero, "complete": final, "reason": self.reason}
        (self.dir / "session.json").write_text(json.dumps(d, indent=1))


def list_sessions(data_dir: Path, limit: int = 100) -> list[dict]:
    """The sessions under <data_dir>/spectra, newest first."""
    out = []
    base = Path(data_dir) / "spectra"
    if not base.exists():
        return out
    for d in sorted((p for p in base.iterdir() if p.is_dir()), reverse=True)[:limit]:
        try:
            s = json.loads((d / "session.json").read_text())
        except (OSError, ValueError):
            continue
        red = d / "reduced"
        s["dir"] = str(d)
        s["name"] = d.name
        s["reduced"] = sorted(p.name for p in red.glob("*.fit")) if red.exists() else []
        out.append(s)
    return out

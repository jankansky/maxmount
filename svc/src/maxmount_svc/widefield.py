# SPDX-License-Identifier: GPL-3.0-or-later
"""The widefield (finder) camera service, `mount-svc widefield` (camera id "widefield").

A GigE or USB camera with its own lens, like a finder scope, fixed to the tube: live view at a few
frames per second, single frames saved as FITS on the Pi, and plate solving (platesolve.py):
where a frame really points on the sky, compared with where the mount believed it pointed.
Every solve is logged as a candidate pointing-model point (<data_dir>/widefield/solves.jsonl);
pointing model runs (pointrun.py, in mount-svc) use the same solve command.

A solve takes the first frame whose exposure starts after the request, and the mount's
encoder angles at its mid-exposure time, interpolated from mount telemetry this service keeps
for the last minutes. The hint for the solver is where the mount believes it points: the
encoders through the active pointing model (pointfit.load_model), as RA/Dec.

Backends:
  AravisBackend   a GigE Vision camera (Allied Vision GS1380 and others) through Aravis 0.8
                  (PyGObject: gi.repository.Aravis; apt install gir1.2-aravis-0.8 python3-gi).
                  Mono8/Mono16, exposure, gain. Imported only when used.
  ZwoWidefieldBackend  a ZWO ASI camera over USB (the ASI462MC and others) through the ASI SDK,
                  as the main camera (zwo.py): raw Bayer mosaic or mono, exposure, gain (dB).
  WidefieldSimBackend  renders catalogue stars (skycat, mag <= 8) where the camera REALLY
                  points: the encoder angles through the inverse of a "true" pointing model
                  (cameras.widefield.sim_model) and a sensor rotation, with sky background,
                  photon and read noise, so plate solves and pointing runs have real errors
                  to find.
"""
from __future__ import annotations

import functools
import json
import logging
import math
import threading
import time
from collections import deque
from pathlib import Path

import erfa
import numpy as np

from . import astro, boresight, darkmodel, darks, flats, gvsp, kinematics, platesolve, pointfit, skycat, wfphot
from .camera import CameraError, CameraService, Shot
from .zwo import Recorder
from .closedloop import CameraGeometry
from .config import SystemSettings, WidefieldSettings
from .pointing import PointingModel
from .proto import mpb
from .zwo import fits_bytes, set_white_balance

log = logging.getLogger(__name__)
NS = 1_000_000_000
DEG = math.pi / 180
ARCSEC = DEG / 3600
FORMATS = ["MONO16", "MONO8"]
# Frame geometry offered by cameras that can bin and crop (the Aravis backend): ROIs are centred
# in the (binned) sensor; "full" is all of it.
ROI_PRESETS = ["full", "1920x1080", "1280x720"]
# A colour (Bayer) camera's formats: 16 or 8 bits of the raw mosaic.
BAYER_FORMATS = ["RAW16", "RAW8"]
# GenICam Bayer pixel formats (first row, first two pixels) -> FITS BAYERPAT (the 2 x 2 cell).
BAYERPAT = {"GR": "GRBG", "RG": "RGGB", "GB": "GBRG", "BG": "BGGR"}


def bayer_rgb(a: np.ndarray, pattern: str) -> np.ndarray:
    """A Bayer mosaic (pattern: FITS BAYERPAT, e.g. GRBG) as RGB at half resolution, one pixel
    per 2 x 2 cell, white-balanced so that the frame's median (the sky background) is grey.
    Same dtype; for previews."""
    h, w = a.shape[0] // 2 * 2, a.shape[1] // 2 * 2
    cells = {(0, 0): a[0:h:2, 0:w:2], (0, 1): a[0:h:2, 1:w:2], (1, 0): a[1:h:2, 0:w:2], (1, 1): a[1:h:2, 1:w:2]}
    pos = {c: [] for c in "RGB"}
    for k, (i, j) in enumerate(((0, 0), (0, 1), (1, 0), (1, 1))):
        pos[pattern[k]].append(cells[(i, j)].astype(np.float32))
    ch = [sum(pos[c]) / len(pos[c]) for c in "RGB"]
    g = float(np.median(ch[1])) or 1.0
    gains = [min(4.0, max(0.25, g / (float(np.median(c)) or g))) for c in ch]
    rgb = np.stack([c * k for c, k in zip(ch, gains)], axis=-1)
    top = np.iinfo(a.dtype).max if np.issubdtype(a.dtype, np.integer) else None
    return np.clip(rgb, 0, top).astype(a.dtype) if top else rgb


def bayer_luminance(a: np.ndarray) -> np.ndarray:
    """A Bayer mosaic as luminance at full resolution: the mean of each 2 x 2 cell (one R, two G,
    one B), centred on the pixel by averaging the four cells that contain it. The colour pattern
    averages out, so stars come out round for plate solving. Same dtype and shape."""
    f = np.pad(a.astype(np.float32), 1, mode="edge")
    k = np.array([[1, 2, 1], [2, 4, 2], [1, 2, 1]], np.float32) / 16.0  # the four 2 x 2 cells around each pixel
    h, w = a.shape
    out = sum(k[dy, dx] * f[dy:dy + h, dx:dx + w] for dy in range(3) for dx in range(3))
    return np.clip(np.round(out), 0, np.iinfo(a.dtype).max).astype(a.dtype) if np.issubdtype(a.dtype, np.integer) else out


# -- simulated sky ------------------------------------------------------------------------------
def boresight_frame(a: float, e: float):
    """Unit vectors (ENU) of a mechanical pose: boresight b, +azimuth-axis motion h and
    +elevation-axis motion g (as simsky.project)."""
    b = np.array([math.sin(a) * math.cos(e), math.cos(a) * math.cos(e), math.sin(e)])
    h = np.array([math.cos(a), -math.sin(a), 0.0])
    g = np.array([-math.sin(a) * math.sin(e), -math.cos(a) * math.sin(e), math.cos(e)])
    return b, h, g


def icrs_of(site, t_ns: int, az: float, el: float) -> tuple[float, float]:
    """Observed (refracted) az/el -> ICRS RA/Dec (rad)."""
    u1, u2 = astro.utc_jd(np.int64(t_ns))
    elong, phi, hm, xp, yp, phpa, tc, rh, wl = astro._site_args(site)
    ra, dec = erfa.atoc13("A", az, math.pi / 2 - el, u1, u2, site.dut1_s, elong, phi, hm, xp, yp, phpa, tc, rh, wl)
    return float(ra), float(dec)


class ObservedFrame:
    """Plate solving in observed (refracted) azimuth/elevation at one instant: the frame the
    camera really sees, so refraction is in the catalogue positions instead of bending the
    field (platesolve.solve's frame)."""

    def __init__(self, site, t_ns: int, cat: skycat.Stars | None = None):
        self.site, self.t_ns = site, np.int64(t_ns)
        self.cat = cat or skycat.stars()

    def stars(self, idx):
        c = self.cat
        pmr = c.pmra[idx] / np.maximum(np.cos(c.dec[idx]), 1e-6)  # ERFA: dRA/dt
        return astro.observed_from_icrs(self.t_ns, self.site, c.ra[idx], c.dec[idx], pmr, c.pmdec[idx])

    def from_icrs(self, ra, dec):
        return astro.observed_from_icrs(self.t_ns, self.site, ra, dec)

    def to_icrs(self, az, el):
        az, el = np.atleast_1d(np.asarray(az, float)), np.atleast_1d(np.asarray(el, float))
        out = np.array([icrs_of(self.site, int(self.t_ns), float(a), float(e)) for a, e in zip(az, el)])
        return (out[0, 0], out[0, 1]) if out.shape[0] == 1 else (out[:, 0], out[:, 1])


def render_sky(cfg: WidefieldSettings, site, t_ns: int, a: float, e: float, exposure_s: float, gain_db: float,
               rng: np.random.Generator, rotation_deg: float | None = None, flip: bool | None = None,
               cloudy: bool = False, mag_limit: float = 8.0, sky_e_s: float = 25.0) -> np.ndarray:
    """A 12-bit frame (uint16 ADU, not shifted) of the sky seen by a camera whose boresight is
    the ideal mechanical pose (a, e), at t_ns. Sensor +x at rotation_deg from +azimuth."""
    w, h = cfg.width, cfg.height
    rot = cfg.sim_rotation_deg if rotation_deg is None else rotation_deg
    geom = CameraGeometry.from_config(cfg.arcsec_per_px, rot, cfg.sim_flip if flip is None else flip)
    e_img = np.full((h, w), sky_e_s * exposure_s, np.float32)  # sky background, e-/px
    if not cloudy and site is not None:
        az, el = (float(v) for v in kinematics.from_mech(a, e))
        rc, dc = icrs_of(site, t_ns, az, el)
        cat = skycat.stars()
        radius = 0.5 * math.hypot(w, h) * cfg.arcsec_per_px * ARCSEC + 0.5 * DEG
        idx = cat.cone(rc, dc, radius, mag_max=mag_limit)
        if len(idx):
            u1, u2 = astro.utc_jd(np.int64(t_ns))
            elong, phi, hm, xp, yp, phpa, tc, rh, wl = astro._site_args(site)
            pmr = cat.pmra[idx] / np.maximum(np.cos(cat.dec[idx]), 1e-6)
            aob, zob, *_ = erfa.atco13(cat.ra[idx], cat.dec[idx], pmr, cat.pmdec[idx], 0.0, 0.0, u1, u2, site.dut1_s,
                                       elong, phi, hm, xp, yp, phpa, tc, rh, wl)
            u = astro.azel_to_enu(aob, math.pi / 2 - zob)
            b, hh, gg = boresight_frame(a, e)
            ub = u @ b
            ok = ub > math.cos(radius)
            x, y = (u[ok] @ hh) / ub[ok], (u[ok] @ gg) / ub[ok]
            px = np.linalg.solve(geom.m, np.stack([x, y]))  # (2, N) sensor px from the centre
            k1 = cfg.sim_distortion_k1
            if k1:  # the lens' radial distortion (platesolve's convention), inverted by iteration
                r2_of = lambda q: (q ** 2).sum(axis=0) / (0.5 * math.hypot(w, h)) ** 2  # noqa: E731
                pu, px = px, px.copy()
                for _ in range(6):
                    px = pu / (1 + k1 * r2_of(px))
            cx, cy = px[0] + (w - 1) / 2, px[1] + (h - 1) / 2
            flux = 10 ** (-0.4 * (cat.mag[idx][ok] - 17.0)) * exposure_s  # e-: mag 8 ~ 4000 e-/s
            sigma, r = 1.3, 6
            for x0, y0, f in zip(cx, cy, flux):
                if not (-r < x0 < w + r and -r < y0 < h + r):
                    continue
                xi, yi = int(round(x0)), int(round(y0))
                xs, ys = slice(max(xi - r, 0), min(xi + r + 1, w)), slice(max(yi - r, 0), min(yi + r + 1, h))
                gx = np.arange(xs.start, xs.stop) - x0
                gy = np.arange(ys.start, ys.stop) - y0
                if not len(gx) or not len(gy):
                    continue
                e_img[ys, xs] += (f / (2 * math.pi * sigma ** 2)) * np.exp(-(gy[:, None] ** 2 + gx[None, :] ** 2) / (2 * sigma ** 2))
    if cfg.sim_vignetting:
        e_img *= response(w, h, cfg.sim_vignetting)
    if cfg.sim_hot_pixels:
        e_img += hot_pixels(w, h) * exposure_s
    noise = rng.standard_normal(e_img.shape, dtype=np.float32)
    noise *= np.sqrt(e_img + 3.5 ** 2)
    e_img += noise
    adu = e_img * (0.25 * 10 ** (gain_db / 20)) + 200
    return np.clip(adu, 0, 4095).astype(np.uint16)


_HOT_SEED = 7


@functools.lru_cache(maxsize=4)
def response(w: int, h: int, vignetting: float) -> np.ndarray:
    """The simulated lens and sensor's response (what a flat measures): light falling off as
    r^2 to 1 - vignetting at the corners, off centre a little, times 1 % rms pixel to pixel.
    Shared: do not modify."""
    rng = np.random.default_rng(_HOT_SEED + 1)
    y, x = np.mgrid[0:h, 0:w].astype(np.float32)
    r2 = ((x - 0.52 * w) ** 2 + (y - 0.48 * h) ** 2) / ((0.5 * w) ** 2 + (0.5 * h) ** 2)
    return ((1 - vignetting * r2) * (1 + 0.01 * rng.standard_normal((h, w)))).astype(np.float32)


def twilight_sky(sun_el: float) -> float:
    """Simulated sky brightness, e-/s per pixel, with the Sun at sun_el (rad): about a
    magnitude fainter per degree of the Sun's depression, down to the night's 25."""
    d = -math.degrees(sun_el)
    return 25.0 + 5e5 * 10 ** (-0.4 * max(d - 1.0, 0.0)) if d < 18 else 25.0


@functools.lru_cache(maxsize=4)
def hot_pixels(w: int, h: int) -> np.ndarray:
    """The simulated sensor's dark current (e-/s per pixel): mostly ~0.5, a fixed set of hot
    pixels (1 in 20,000) at 50-2000 e-/s, as an uncooled CMOS shows them. Shared: do not modify."""
    rng = np.random.default_rng(_HOT_SEED)
    d = np.full((h, w), 0.5, np.float32)
    n = max(1, w * h // 20000)
    d[rng.integers(0, h, n), rng.integers(0, w, n)] = rng.uniform(50, 2000, n).astype(np.float32)
    return d


def render_dark(cfg: WidefieldSettings, exposure_s: float, gain_db: float, rng: np.random.Generator) -> np.ndarray:
    """A 12-bit frame with the lens capped: bias, dark current with its hot pixels, noise."""
    e_img = hot_pixels(cfg.width, cfg.height) * exposure_s
    e_img = e_img + rng.standard_normal(e_img.shape, dtype=np.float32) * np.sqrt(e_img + 3.5 ** 2)
    adu = e_img * (0.25 * 10 ** (gain_db / 20)) + 200
    return np.clip(adu, 0, 4095).astype(np.uint16)


# -- backends -----------------------------------------------------------------------------------
class _WidefieldBase:
    storage = ("pi",)
    bulb_supported = False
    records_video = True
    simulated = False
    record_buffer_bytes = 512_000_000
    record_min_free_bytes = 2_000_000_000

    def __init__(self, cfg: WidefieldSettings):
        self.cfg = cfg
        self.model = "widefield"
        self.sensor = (cfg.width, cfg.height)
        self.pixel_um = cfg.pixel_um
        self.limits = {"exposure_ms": (0.1, 30000.0, 0.1), "gain": (0.0, 48.0, 0.1)}
        self.v = {"exposure_ms": float(cfg.exposure_ms), "gain": float(cfg.gain), "format": "MONO16"}
        self._lock = threading.Lock()
        self._cam = threading.RLock()  # the camera itself: video thread or a single exposure
        self._video = False
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._latest: np.ndarray | None = None
        self._latest_t = 0      # mid-exposure, ns
        self._latest_exp = 0.0
        self._seq = 0
        self._fps = 0.0
        self._dropped = 0
        self._temperature = float("nan")
        self.bayer = ""         # colour camera: its FITS BAYERPAT (e.g. GRBG); "" for mono
        self.formats = list(FORMATS)
        self.bins: list[int] = []  # binning factors the camera offers ([]: no bin / ROI settings)
        self.v["bin"], self.v["roi"] = "1", "full"
        self._rec: Recorder | None = None
        # Dark frames (darks.py): the library is set by the service; "dark" on: subtract the
        # matching master from previews and solves.
        self.dark_lib: darks.DarkLibrary | None = None
        self.v["dark"] = "on"
        self._dark_job: darks.DarkJob | None = None
        self._dark_msg = ""
        self.capped = False  # simulator: darks are taken with the lens capped
        # The dark model (darkmodel.py), fitted to the dark sweeps under <darks>/sweeps: the dark
        # for settings without a master. Read from disk when its file changes.
        self._model: tuple[float, darkmodel.DarkModel | None] = (0.0, None)
        self._model_cache: tuple | None = None  # (settings and temperature, dark, median)
        self._sweep: threading.Thread | None = None
        self._sweep_cancel = threading.Event()
        self._sweep_msg = ""
        self._fitting = False
        # Flat fields (flats.py): the library is set by the service, with the mount (mount_goto,
        # mount_settled) and the site for twilight flats; "flat" on: divide frames by the newest.
        self.flat_lib: flats.FlatLibrary | None = None
        self.v["flat"] = "on"
        self.v["photometry"] = "off"  # each solve also calibrates against Gaia (WidefieldService.photometry)
        self.mount_goto = None     # (az, el rad, name) -> "" or why the mount would not go
        self.mount_settled = None  # (timeout s) -> True once the mount holds still
        self.flat_site = None
        self._flat_run: threading.Thread | None = None
        self._flat_cancel = threading.Event()
        self._flat_msg = ""
        self._flat_cache: tuple | None = None  # (flat path and mtime, bin, shape, flat for the frame)
        self.phot_note = None      # () -> the photometry's line (set by the service)
        # The frames last shown (previews and captures), raw, by mid-exposure time: Solve can
        # take the one on screen. preview_t_ns: the time of the frame preview_array returned.
        self._recent: deque = deque(maxlen=6)
        self.preview_t_ns = 0

    @property
    def bin(self) -> int:
        return int(self.v["bin"])

    def frame_size(self) -> tuple[int, int]:
        """The frames' width and height with the current bin and ROI."""
        w, h = self.sensor[0] // self.bin, self.sensor[1] // self.bin
        if self.v["roi"] != "full":
            rw, rh = (int(x) for x in self.v["roi"].split("x"))
            w, h = min(rw, w), min(rh, h)
        return w, h

    def rois(self) -> list[str]:
        w, h = self.sensor[0] // self.bin, self.sensor[1] // self.bin
        return [r for r in ROI_PRESETS if r == "full" or (int(r.split("x")[0]) < w and int(r.split("x")[1]) < h)]

    def luminance(self, frame: np.ndarray) -> np.ndarray:
        """What plate solving sees: the frame, or a colour camera's mosaic as luminance
        (bayer_luminance)."""
        return bayer_luminance(frame) if self.bayer else frame

    def display(self, frame: np.ndarray) -> np.ndarray:
        """What the preview shows: the frame, or a colour camera's mosaic in colour (bayer_rgb)."""
        return bayer_rgb(frame, self.bayer) if self.bayer else frame

    # -- settings -------------------------------------------------------------------------------
    def settings(self) -> list[dict]:
        def num(name, label, unit):
            lo, hi, step = self.limits[name]
            return {"name": name, "label": label, "value": f"{self.v[name]:g}", "numeric": True, "min": lo, "max": hi,
                    "step": step, "unit": unit}
        out = [num("exposure_ms", "Exposure", "ms"), num("gain", "Gain", "dB")]
        if "offset" in self.limits:
            out.append(num("offset", "Offset", ""))
        out.append({"name": "format", "label": "Format", "value": self.v["format"], "choices": self.formats})
        if self.bins:
            out += [{"name": "bin", "label": "Bin", "value": self.v["bin"], "choices": [str(b) for b in self.bins]},
                    {"name": "roi", "label": "ROI", "value": self.v["roi"], "choices": self.rois()}]
        out.append({"name": "dark", "label": "Dark", "value": self.v["dark"], "choices": ["on", "off"]})
        out.append({"name": "flat", "label": "Flat", "value": self.v["flat"], "choices": ["on", "off"]})
        out.append({"name": "photometry", "label": "Photometry", "value": self.v["photometry"], "choices": ["on", "off"]})
        return out

    def set(self, name: str, value: str) -> None:
        if name == "take_darks":  # an action: N frames with the lens capped
            self.take_darks(value)
            return
        if name == "dark_sweep":  # an action: masters over gain and exposure for the dark model
            self.dark_sweep(value)
            return
        if name == "dark_model":  # an action: fit the dark model to the sweeps
            self.fit_dark_model()
            return
        if name == "find_offset":  # an action: the lowest offset whose bias clears zero
            self.find_offset(value)
            return
        if name == "twilight_flats":  # an action: flats from the twilight sky (or "here": a panel)
            self.twilight_flats(value)
            return
        if name in ("dark", "flat", "photometry"):
            if value not in ("on", "off"):
                raise CameraError(f"{name}: '{value}' not offered (on, off)")
            self.v[name] = value
            return
        if self._flat_run is not None and self._flat_run.is_alive() and threading.current_thread() is not self._flat_run:
            raise CameraError("taking flats: wait for them to finish (or cancel them)")
        if self._dark_job is not None and not self._dark_job.finished.is_set():
            raise CameraError("taking darks: wait for them to finish (or set take_darks to 0 to cancel)")
        if self._sweep is not None and self._sweep.is_alive() and threading.current_thread() is not self._sweep:
            raise CameraError(f"{self._sweep.name.replace('-', ' ')}: wait for it to finish (or set take_darks to 0 to cancel)")
        if name in self.limits:
            try:
                x = float(value)
            except ValueError:
                raise CameraError(f"{name}: '{value}' is not a number") from None
            lo, hi, _ = self.limits[name]
            if not lo <= x <= hi:
                raise CameraError(f"{name}: {x:g} outside {lo:g}..{hi:g}")
            new = x
        elif name == "format" and value in self.formats:
            new = value
        elif name == "bin" and value in [str(b) for b in self.bins]:
            new = value
        elif name == "roi" and value in self.rois():
            new = value
        else:
            raise CameraError(f"{name}: '{value}' not offered")
        geometry = name in ("format", "bin", "roi")
        if geometry and self.recording:
            raise CameraError(f"stop recording before changing {name}")
        was = self._video and geometry
        if was:
            self._stop_video()
        self.v[name] = new
        if name == "bin" and self.v["roi"] not in self.rois():
            self.v["roi"] = "full"
        with self._cam:
            self._apply(name)
        if was:
            self._start_video()

    def battery(self) -> int:
        return -1

    def exposure_s(self) -> float:
        return self.v["exposure_ms"] / 1000

    def full_scale(self) -> float:
        return 65535.0 if self.v["format"] in ("MONO16", "RAW16") else 255.0

    def extra_status(self) -> dict:
        sw, sh = self.sensor
        w, h = self.frame_size()
        out = {"fps": self._fps if self._video else 0.0, "dropped": self._dropped, "temperature_c": self._temperature,
               "roi": [(sw // self.bin - w) // 2, (sh // self.bin - h) // 2, w, h], "sensor_width": sw, "sensor_height": sh}
        if self._rec is not None:
            out.update(self._rec.status())
        return out

    # -- dark frames (darks.py) ------------------------------------------------------------------
    def dark_key(self) -> str:
        key = darks.dark_key(self.v["format"], self.bin, self.v["roi"], self.v["exposure_ms"], self.v["gain"])
        return key if self.offset is None else f"{key}_o{self.offset}"

    @property
    def offset(self) -> int | None:
        """The black level (ZWO), part of every dark's key; None for a camera without one."""
        return int(self.v["offset"]) if "offset" in self.v else None

    def _master(self):
        """The master dark matching the current settings: (dark, median, header) or None."""
        if self.dark_lib is None:
            return None
        m = self.dark_lib.get(self.dark_key())
        if m is None or m[0].shape != self.frame_size()[::-1]:
            return None
        return m

    def dark_model(self) -> darkmodel.DarkModel | None:
        """The fitted dark model for this offset, or None."""
        if self.dark_lib is None:
            return None
        p = darkmodel.model_path(self.dark_lib.dir, self.offset)
        try:
            mt = p.stat().st_mtime
        except OSError:
            self._model = (0.0, None)
            return None
        if mt != self._model[0]:
            try:
                m = darkmodel.DarkModel.read(p)
            except Exception as e:  # noqa: BLE001 - unreadable: no model
                log.warning("widefield: dark model %s: %s", p, e)
                m = None
            if m is not None and m.a.shape != self.sensor[::-1]:
                m = None
            self._model, self._model_cache = (mt, m), None
        return self._model[1]

    def _modelled(self, shape):
        """The dark model's dark for the current settings and temperature: (dark, median, T)
        or None. Kept while the settings hold and the temperature moves less than 0.5 C."""
        m = self.dark_model()
        if m is None:
            return None
        temp = self._temperature if math.isfinite(self._temperature) else m.t0
        key = (self.v["format"], self.bin, self.v["roi"], self.v["exposure_ms"], self.v["gain"], shape)
        c = self._model_cache
        if c is not None and c[0] == key and abs(c[3] - temp) < 0.5:
            return c[1], c[2], c[3]
        h, w = shape[:2]
        sensor_b = (self.sensor[0] // self.bin, self.sensor[1] // self.bin)
        roi = None if (w, h) == sensor_b else (*darkmodel.roi_origin(self.sensor, self.bin, w, h), w, h)
        dark = m.predict(self.v["format"], self.bin, roi, self.v["exposure_ms"] / 1000, self.v["gain"], temp)
        if dark.shape != tuple(shape[:2]):
            return None
        med = float(np.median(dark))
        self._model_cache = (key, dark, med, temp)
        return dark, med, temp

    def _bad(self, shape) -> np.ndarray | None:
        """The dark model's unstable pixels (telegraph hot pixels and ones that fill at once:
        no dark fits them) in a frame of this shape with the current bin and ROI, or None."""
        m = self.dark_model()
        if m is None or m.bad is None:
            return None
        h, w = shape[:2]
        key = (id(m), self.bin, h, w)
        if getattr(self, "_bad_cache", (None,))[0] != key:
            sensor_b = (self.sensor[0] // self.bin, self.sensor[1] // self.bin)
            roi = None if (w, h) == sensor_b else (*darkmodel.roi_origin(self.sensor, self.bin, w, h), w, h)
            b = m.bad_pixels(self.bin, roi)
            self._bad_cache = (key, b if b is not None and b.shape == (h, w) else None)
        return self._bad_cache[1]

    def calibrate(self, frame: np.ndarray) -> np.ndarray:
        """The frame with its dark subtracted (dark on): the matching master, or else the dark
        model's prediction for these settings and the sensor's temperature; then the model's
        unstable pixels filled from their (same-colour) neighbours; then divided by the flat
        (flat on; only with the dark subtracted: a flat divides the light, not the dark)."""
        if self.v["dark"] != "on":
            return frame
        m = self._master()
        if m is not None and m[0].shape == frame.shape[:2]:
            out, ped = darks.subtract(frame, m[0], m[1], self.full_scale()), m[1]
        else:
            md = self._modelled(frame.shape)
            if md is None:
                return frame
            out, ped = darks.subtract(frame, md[0], md[1], self.full_scale()), md[1]
        bad = self._bad(frame.shape)
        if bad is not None:
            out = darks.fill_bad(out, bad, 2 if self.bayer and self.bin == 1 else 1)
        if self.v["flat"] == "on":
            f = self._flat_for(frame.shape)
            if f is not None:
                out = flats.apply(out, f, ped, self.full_scale())
        return out

    def flat(self):
        """The newest flat: (flat, header, path) or None."""
        if self.flat_lib is None:
            return None
        got = self.flat_lib.latest()
        if got is None or got[0].shape != self.sensor[::-1]:
            return None
        return got

    def signal(self, raw: np.ndarray) -> np.ndarray | None:
        """The light in a raw frame (float32): (frame - dark) / flat, unstable pixels filled;
        the flat only with Flat on. None without a dark (master or model)."""
        md = self._master() or self._modelled(raw.shape)
        if md is None or md[0].shape != raw.shape[:2]:
            return None
        out = raw.astype(np.float32) - md[0]
        bad = self._bad(raw.shape)
        if bad is not None:
            out = darks.fill_bad(out, bad, 2 if self.bayer and self.bin == 1 else 1)
        if self.v["flat"] == "on" and (f := self._flat_for(raw.shape)) is not None:
            out /= np.maximum(f, np.float32(0.05))
        return out

    def _flat_for(self, shape) -> np.ndarray | None:
        """The newest flat binned and cropped to a frame of this shape (cached)."""
        got = self.flat()
        if got is None:
            return None
        flat, _hdr, p = got
        h, w = shape[:2]
        key = (p, id(flat), self.bin, h, w)
        c = self._flat_cache
        if c is None or c[0] != key:
            self._flat_cache = c = (key, flats.for_frame(flat, self.sensor, self.bin, w, h))
        return c[1]

    def take_darks(self, value: str, lib: darks.DarkLibrary | None = None) -> darks.DarkJob | None:
        """Start (n >= 3) or cancel (0, also a dark sweep) taking n darks at the current
        settings, into lib (the dark library). The lens must be capped: this camera has no
        shutter."""
        try:
            n = int(float(value))
        except ValueError:
            raise CameraError(f"take_darks: '{value}' is not a number") from None
        job = self._dark_job
        if n == 0:
            self._sweep_cancel.set()
            if job is not None and not job.finished.is_set():
                job.cancel()
            return None
        if not 3 <= n <= 200:
            raise CameraError("take_darks: 3 to 200 frames")
        if job is not None and not job.finished.is_set():
            raise CameraError("already taking darks")
        lib = lib or self.dark_lib
        if lib is None:
            raise CameraError("no dark library (data directory)")
        if self.recording:
            raise CameraError("stop recording before taking darks")
        key, temp0, t0 = self.dark_key(), self._temperature, time.time()
        settings = dict(self.v)
        self.capped = True

        def grab():
            if dict(self.v) != settings:
                raise CameraError("settings changed while taking darks")
            frame, _t, _e = self.frame_after(time.time_ns(), calibrated=False)
            return frame

        def done(job):
            self.capped = False
            if job.error:
                self._dark_msg = f"darks not saved: {job.error} ({job.done_frames} of {job.n} frames)"
                return
            temps = [t for t in (temp0, self._temperature) if math.isfinite(t)]
            master = job.stack.master()
            cards = [("IMAGETYP", "Master Dark"), ("EXPTIME", settings["exposure_ms"] / 1000), ("GAIN", float(settings["gain"])),
                     ("NCOMBINE", job.n, "frames: mean without each pixel's min and max"),
                     ("XBINNING", self.bin), ("YBINNING", self.bin), ("FORMAT", settings["format"]), ("ROI", settings["roi"]),
                     ("DATE-OBS", time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(t0))), ("INSTRUME", self.model)]
            if self.offset is not None:
                cards.append(("OFFSET", self.offset, "black level"))
            if temps:
                cards.append(("CCD-TEMP", round(sum(temps) / len(temps), 1), "sensor temperature, C"))
            try:
                p = lib.save(key, master, cards)
            except OSError as e:
                self._dark_msg = f"darks not saved: {e}"
                return
            hot = int(np.count_nonzero(master > np.median(master) + 10 * max(np.std(master[::4, ::4]), 1.0)))
            self._dark_msg = f"master dark saved: {p.name} ({job.n} frames, {hot} hot pixels)"

        self._dark_msg = ""
        self._dark_job = darks.DarkJob(n, key, grab, done)
        return self._dark_job

    def dark_status(self) -> tuple[bool, str]:
        """(taking darks now, a line for the GUI)."""
        job = self._dark_job
        sweeping = self._sweep is not None and self._sweep.is_alive()
        if job is not None and not job.finished.is_set():
            return True, (self._sweep_msg + ": " if sweeping else "") + f"taking darks {job.done_frames}/{job.n} (lens capped)"
        if sweeping:
            return True, self._sweep_msg
        m = self._master()
        if m is not None:
            hdr = m[2]
            when = str(hdr.get("DATE-OBS", ""))[:16].replace("T", " ")
            note = (("subtracting" if self.v["dark"] == "on" else "not subtracting (off)")
                    + f" master dark of {hdr.get('NCOMBINE', '?')} frames, {when} UTC"
                    + darks.temp_text(self._temperature, hdr.get("CCD-TEMP")))
        elif (model := self.dark_model()) is not None:
            lo, hi = model.temp_range
            t = self._temperature
            outside = math.isfinite(t) and not lo - 3 <= t <= hi + 3
            note = (("subtracting" if self.v["dark"] == "on" else "not subtracting (off)")
                    + f" the dark model's dark ({model.n_masters} masters, {lo:.0f}–{hi:.0f} °C"
                    + (f"; sensor {t:.1f} °C, outside: a sweep at this temperature would help)" if outside else ")"))
        else:
            off = "" if self.offset is None else f", offset {self.offset}"
            note = (f"no master dark for {self.v['exposure_ms']:g} ms, {self.v['gain']:g} dB, {self.v['format']}, "
                    f"bin {self.bin}, {self.v['roi']}{off}, and no dark model")
        msg = " · ".join(x for x in (self._dark_msg, self._sweep_msg) if x)
        phot = self.phot_note() if self.phot_note else ""
        return False, ((msg + " · " if msg else "") + note + "\nFlat: " + self.flat_note()
                       + ("\nPhotometry: " + (phot or "on: each solve is calibrated against Gaia") if phot or self.v["photometry"] == "on" else ""))

    def flat_note(self) -> str:
        """The flat's line for the GUI: a run in progress, or the flat in use."""
        if self._flat_run is not None and self._flat_run.is_alive():
            return self._flat_msg
        got = self.flat()
        if got is None:
            note = "none yet: Twilight flats takes them at dusk or dawn"
        else:
            _f, hdr, p = got
            note = (("dividing by" if self.v["flat"] == "on" and self.v["dark"] == "on" else
                     "not dividing (flat off)" if self.v["flat"] != "on" else "not dividing (needs the dark on)")
                    + f" {p.name}, {hdr.get('NCOMBINE', '?')} frames, {flats.age_text(hdr)}"
                    + (f" ({hdr['FLATNOTE']})" if hdr.get("FLATNOTE") else "")
                    + "; take new ones after changing the lens' f-stop or focus")
        return (self._flat_msg + " · " if self._flat_msg else "") + note

    # -- the dark model (darkmodel.py) ------------------------------------------------------------
    SWEEP_GAINS_DB = (0, 5, 10, 20, 30)
    SWEEP_EXPOSURES = ((0, 20), (1000, 10), (4000, 10), (10000, 8), (30000, 6))  # (ms, frames); 0 = the shortest
    # under 1 s ZWO cameras read out in another mode, with a glow of its own (darkmodel.LONG_MODE_S)
    SWEEP_SUBSECOND = ((10, 10), (30, 10), (100, 10), (300, 10), (999, 10))
    # ... at these gains (with their bias): the ASI224MC's bottom-edge glow per gain doubles between 6 and 7 dB
    SWEEP_SUBSECOND_GAINS_DB = (0, 5, 6, 7, 10, 20, 30)
    SWEEP_CHECKS = (({"bin": "2"}, 10, 10000, 8),)  # other settings, to check the model's bin mode

    def sweep_dir(self) -> Path:
        return self.dark_lib.dir / "sweeps" / time.strftime("%Y%m%d-%H%M", time.gmtime())

    def dark_sweep(self, value: str) -> None:
        """Start a dark sweep (value "start"; "0" cancels, as take_darks 0): full-frame masters
        over SWEEP_GAINS_DB x SWEEP_EXPOSURES and SWEEP_SUBSECOND_GAINS_DB x SWEEP_SUBSECOND into a new directory under
        <darks>/sweeps, then a fit of the dark model to every sweep at this offset. About 40
        minutes, the lens capped. "subsecond": the bias and SWEEP_SUBSECOND only (a few minutes).
        The settings return to what they were."""
        if value in ("0", "cancel", "stop"):
            self.take_darks("0")
            return
        if self.dark_lib is None:
            raise CameraError("no dark library (data directory)")
        if self._sweep is not None and self._sweep.is_alive():
            raise CameraError("already taking a dark sweep")
        if self._dark_job is not None and not self._dark_job.finished.is_set():
            raise CameraError("already taking darks")
        if self.recording:
            raise CameraError("stop recording before taking darks")
        lo_exp = self.limits["exposure_ms"][0]
        lo_g, hi_g = self.limits["gain"][:2]
        if value not in ("start", "subsecond"):
            raise CameraError(f"dark_sweep: '{value}' (start, subsecond or cancel)")
        sub = self.SWEEP_EXPOSURES[:1] + self.SWEEP_SUBSECOND  # with the bias
        plan = {g: set(sub) for g in self.SWEEP_SUBSECOND_GAINS_DB if self.SWEEP_SUBSECOND}
        if value == "start":
            for g in self.SWEEP_GAINS_DB:
                plan.setdefault(g, set()).update(self.SWEEP_EXPOSURES)
        steps = [({}, g, max(ms, lo_exp), n) for g in sorted(plan) if lo_g <= g <= hi_g for ms, n in sorted(plan[g])]
        steps += [(c, g, ms, n) for c, g, ms, n in (self.SWEEP_CHECKS if value == "start" else ())
                  if all(str(v) in ([str(b) for b in self.bins] if k == "bin" else self.formats if k == "format" else self.rois()) for k, v in c.items())]
        lib = darks.DarkLibrary(self.sweep_dir())
        saved = {k: self.v[k] for k in ("exposure_ms", "gain", "format", "bin", "roi")}
        self._sweep_cancel.clear()

        def run():
            done = 0
            try:
                for change, g, ms, n in steps:
                    if self._sweep_cancel.is_set():
                        break
                    for k, v in {**{k: saved[k] for k in ("format", "bin", "roi")}, **change}.items():
                        if self.v[k] != v:
                            self.set(k, str(v))
                    self.set("gain", f"{g:g}")
                    self.set("exposure_ms", f"{ms:g}")
                    self._sweep_msg = f"dark sweep {done + 1}/{len(steps)}: {ms:g} ms, {g:g} dB" + (f", {change}" if change else "")
                    job = self.take_darks(str(n), lib)
                    job.finished.wait()
                    if job.error:
                        raise CameraError(job.error)
                    done += 1
            except Exception as e:  # noqa: BLE001 - reported in the status
                self._sweep_msg = f"dark sweep stopped after {done} of {len(steps)} masters: {e}"
            else:
                self._sweep_msg = (f"dark sweep cancelled after {done} of {len(steps)} masters" if self._sweep_cancel.is_set()
                                   else f"dark sweep done: {done} masters in {lib.dir.name}")
            finally:
                for k in ("format", "bin", "roi", "gain", "exposure_ms"):
                    try:
                        if self.v[k] != saved[k]:
                            self.set(k, str(saved[k]))
                    except Exception as e:  # noqa: BLE001
                        log.warning("widefield: restoring %s after the dark sweep: %s", k, e)
            if done == len(steps):
                self._fit()

        self._sweep = threading.Thread(target=run, daemon=True, name="dark-sweep")
        self._sweep_msg = f"dark sweep: {len(steps)} masters, about {sum(n * (ms / 1000 + 0.2) for _, _, ms, n in steps) / 60:.0f} min"
        self._sweep.start()

    # -- the offset (black level) ---------------------------------------------------------------
    OFFSET_CLEAR_SIGMA = 5.0    # the bias must sit this many read-noise sigmas above the floor
    OFFSET_PILE = 0.01          # the lowest offset's frames clip when this many pixels sit at their minimum

    def _bias_stats(self) -> dict:
        """Bias frames at the current settings: the median level, the read noise (from the
        difference of two frames) and the fraction of pixels at the frame's minimum, in 12-bit
        counts (pixels there in both frames, dead ones, left out). The first frame after a change is
        dropped."""
        scale = 4095.0 / self.full_scale()
        frames = []
        for _ in range(3):
            f, _t, _e = self.frame_after(time.time_ns(), calibrated=False)
            frames.append(np.asarray(f, np.float32) * scale)
        a, b = frames[1], frames[2]
        d = (a - b)[::2, ::2]
        sigma = 1.4826 * float(np.median(np.abs(d - np.median(d)))) / math.sqrt(2)
        lo = min(float(a.min()), float(b.min()))
        la, lb = a <= lo, b <= lo  # at the minimum in one frame only: noise clipped (dead pixels are in both)
        pile = (np.count_nonzero(la) + np.count_nonzero(lb) - 2 * np.count_nonzero(la & lb)) / (2 * a.size)
        return {"level": float(np.median(a)), "sigma": max(sigma, 0.3), "min": lo, "pile": pile}

    def find_offset(self, value: str = "start") -> None:
        """Find the lowest offset at which the bias clears the floor at both ends of the dark
        sweep's gains, with the lens capped: shortest exposures, full 16-bit frames. The floor
        is the lowest value of the lowest offset's frames when more than OFFSET_PILE of the
        pixels pile up there (0 otherwise); an offset is clear when the bias sits
        OFFSET_CLEAR_SIGMA read-noise sigmas above it (Gaussian noise: 3e-7 of the pixels
        clip). Steps up from the
        lowest offset, doubling, then bisects. Leaves the camera at the offset found (put it in
        cameras.widefield.offset); the other settings return. "0" cancels."""
        if value in ("0", "cancel", "stop"):
            self.take_darks("0")
            return
        if "offset" not in self.limits:
            raise CameraError("this camera has no offset setting")
        if self._sweep is not None and self._sweep.is_alive():
            raise CameraError(f"already busy: {self._sweep.name.replace('-', ' ')}")
        if self._dark_job is not None and not self._dark_job.finished.is_set():
            raise CameraError("already taking darks")
        if self.recording:
            raise CameraError("stop recording before finding the offset")
        lo_o, hi_o = (int(x) for x in self.limits["offset"][:2])
        lo_g, hi_g = self.limits["gain"][:2]
        gains = sorted({min(max(g, lo_g), hi_g) for g in (min(self.SWEEP_GAINS_DB), max(self.SWEEP_GAINS_DB))}, reverse=True)
        deep = next((f for f in ("RAW16", "MONO16") if f in self.formats), None)
        if deep is None:
            raise CameraError("no 16-bit format to measure the bias with")
        saved = {k: self.v[k] for k in ("exposure_ms", "gain", "format", "bin", "roi", "offset")}
        self._sweep_cancel.clear()

        floor = 0.0

        def clear(out: list[dict]) -> bool:
            for st in out:
                st["clear"] = (st["level"] - floor) / st["sigma"]
            return all(st["clear"] >= self.OFFSET_CLEAR_SIGMA for st in out)

        def probe(o: int) -> list[dict]:
            if self._sweep_cancel.is_set():
                raise CameraError("cancelled")
            self.set("offset", str(o))
            out = []
            for g in gains:
                self.set("gain", f"{g:g}")
                self._sweep_msg = f"finding the offset: trying {o} at {g:g} dB (lens capped)"
                out.append(dict(self._bias_stats(), gain=g))
            log.info("widefield: offset %d: %s", o, "; ".join(
                f"{s['gain']:g} dB level {s['level']:.1f} sigma {s['sigma']:.2f} min {s['min']:.0f} pile {s['pile']:.1e}" for s in out))
            return out

        def run():
            nonlocal floor
            found, result = None, None
            self.capped = True
            try:
                for k, v in (("format", deep), ("bin", "1"), ("roi", "full"), ("exposure_ms", f"{self.limits['exposure_ms'][0]:g}")):
                    if str(self.v[k]) != v:
                        self.set(k, v)
                first = probe(lo_o)
                if any(st["pile"] > self.OFFSET_PILE for st in first):
                    floor = min(st["min"] for st in first)  # the lowest value the camera gives
                bad = good = None
                if clear(first):
                    good, result = lo_o, first
                else:
                    bad, step = lo_o, 1
                    while good is None and bad < hi_o:
                        o = min(bad + step, hi_o)
                        out = probe(o)
                        if clear(out):
                            good, result = o, out
                        else:
                            bad, step = o, step * 2
                    if good is None:
                        raise CameraError(f"the bias clips even at offset {hi_o}")
                    while good - bad > 1:
                        o = (good + bad) // 2
                        out = probe(o)
                        if clear(out):
                            good, result = o, out
                        else:
                            bad = o
                found = good
            except Exception as e:  # noqa: BLE001 - reported in the status
                self._sweep_msg = ("finding the offset cancelled" if self._sweep_cancel.is_set()
                                   else f"finding the offset stopped: {e}")
            else:
                parts = ", ".join(f"{s['gain']:g} dB: bias {s['level']:.0f}, read noise {s['sigma']:.1f}" for s in result)
                self._sweep_msg = (f"offset {found}: {parts} (12-bit counts), {min(s['clear'] for s in result):.1f} sigma above the "
                                   f"floor {floor:.0f}. Set cameras.widefield.offset: {found} in the system config, then run a dark sweep")
                log.info("widefield: %s", self._sweep_msg)
            finally:
                self.capped = False
                keep = dict(saved, offset=found if found is not None else saved["offset"])
                for k in ("format", "bin", "roi", "gain", "exposure_ms", "offset"):
                    try:
                        if self.v[k] != keep[k]:
                            self.set(k, f"{keep[k]:g}" if isinstance(keep[k], float) else str(keep[k]))
                    except Exception as e:  # noqa: BLE001
                        log.warning("widefield: restoring %s after finding the offset: %s", k, e)

        self._sweep = threading.Thread(target=run, daemon=True, name="finding-the-offset")
        self._sweep_msg = "finding the offset (lens capped)"
        self._sweep.start()

    def fit_dark_model(self) -> None:
        """Fit the dark model to every sweep at this offset, in the background."""
        if self.dark_lib is None:
            raise CameraError("no dark library (data directory)")
        if self._fitting:
            raise CameraError("already fitting the dark model")
        threading.Thread(target=self._fit, daemon=True, name="dark-model").start()

    def _fit(self) -> None:
        self._fitting = True
        self._sweep_msg = "fitting the dark model…"
        try:
            masters = darkmodel.scan(self.dark_lib.dir / "sweeps")
            prog = darkmodel.FitProgress(lambda text: setattr(self, "_sweep_msg", text))  # the dark status shows it
            model = darkmodel.fit(masters, offset=self.offset, progress=prog)
            model.save(darkmodel.model_path(self.dark_lib.dir, self.offset))
            self._sweep_msg = model.describe() + "; " + model.report
            log.info("widefield: %s", self._sweep_msg)
        except Exception as e:  # noqa: BLE001 - reported in the status
            self._sweep_msg = f"dark model not fitted: {e}"
            log.warning("widefield: %s", self._sweep_msg)
        finally:
            self._fitting = False

    # -- flat fields (flats.py) -------------------------------------------------------------------
    FLAT_WAIT_S = 2 * 3600   # how long a run waits for twilight
    FLAT_TOO_BRIGHT_WAIT_S = 15

    def twilight_flats(self, value: str) -> None:
        """Start flats ("start": the mount goes to the flat patch of the twilight sky and steps
        round it; waits for the Sun to be between SUN_HIGH_DEG and SUN_LOW_DEG; "here": where
        the camera points now, at once, for a light panel or a hand-pointed mount) or cancel
        them ("0"). flats.N_FRAMES frames, the exposure following the sky, then the flat is
        saved and used. The exposure returns to what it was."""
        if value in ("0", "cancel", "stop"):
            self._flat_cancel.set()
            return
        if value not in ("start", "here"):
            raise CameraError(f"twilight_flats: '{value}' (start, here or cancel)")
        if self.flat_lib is None:
            raise CameraError("no flat library (data directory)")
        if self._flat_run is not None and self._flat_run.is_alive():
            raise CameraError("already taking flats")
        if (self._dark_job is not None and not self._dark_job.finished.is_set()) or (self._sweep is not None and self._sweep.is_alive()):
            raise CameraError("taking darks: wait for them to finish")
        if self.recording:
            raise CameraError("stop recording before taking flats")
        if self.dark_model() is None:
            raise CameraError("flats need the dark model (Dark sweep): their exposures change with the sky")
        move = value == "start"
        if move and (self.mount_goto is None or self.flat_site is None):
            raise CameraError("no mount here: point the camera yourself and use 'here'")
        self._flat_cancel.clear()
        self._flat_msg = "flats: starting"
        self._flat_run = threading.Thread(target=self._flats, args=(move,), daemon=True, name="twilight-flats")
        self._flat_run.start()

    def _sun_el(self) -> tuple[float, float] | None:
        if self.flat_site is None:
            return None
        az, el = astro.sun_observed(np.int64(time.time_ns()), self.flat_site)
        return float(az), float(el)

    def _sun_rising(self) -> bool:
        if self.flat_site is None:
            return False
        t = time.time_ns()
        e0 = astro.sun_observed(np.int64(t), self.flat_site)[1]
        e1 = astro.sun_observed(np.int64(t + 60 * NS), self.flat_site)[1]
        return float(e1) > float(e0)

    def _flats(self, move: bool) -> None:
        saved = self.v["exposure_ms"]
        lo_ms, hi_ms = self.limits["exposure_ms"][0], min(self.limits["exposure_ms"][1], flats.MAX_EXPOSURE_MS)
        frames: list[np.ndarray] = []
        history: list[tuple[float, float, float]] = []
        info = {"exp": [], "sun": [], "temp": [], "t0": time.time()}
        why = ""
        try:
            if move:
                why = self._wait_twilight()
                if why:
                    return
            exp_ms, k, bright_since = min(max(saved, lo_ms), hi_ms), 0, None
            while len(frames) < flats.N_FRAMES and not self._flat_cancel.is_set():
                sun = self._sun_el()
                if move:
                    if not flats.SUN_LOW_DEG * DEG <= sun[1] <= (flats.SUN_HIGH_DEG + 2) * DEG:
                        why = f"the Sun left twilight ({math.degrees(sun[1]):.1f}°)"
                        break
                    az, el = flats.dither(k, *flats.flat_spot(*sun))
                    err = self.mount_goto(az, el, f"flat {len(frames) + 1}/{flats.N_FRAMES}")
                    if err:
                        why = f"the mount would not go: {err}"
                        break
                    if not self.mount_settled(60.0):
                        why = "the mount did not settle"
                        break
                if self.v["exposure_ms"] != exp_ms:
                    self.set("exposure_ms", f"{exp_ms:.6g}")
                t_start = time.time()
                frame, _t, _e = self.frame_after(time.time_ns(), calibrated=False)
                md = self._master() or self._modelled(frame.shape)
                if md is None:
                    why = "no dark for the flats"
                    break
                signal = frame.astype(np.float32) - md[0]
                bad = self._bad(frame.shape)
                if bad is not None:
                    signal = darks.fill_bad(signal, bad, 2 if self.bayer and self.bin == 1 else 1)
                lv = flats.levels(signal, self.bayer)
                full = self.full_scale() - md[1]
                frac = max(lv) / full
                history.append((t_start, exp_ms, max(lv)))
                k += 1
                if flats.LO <= frac <= flats.HI and min(lv) > 0:
                    frames.append(flats.normalise(signal, self.bayer))
                    info["exp"].append(exp_ms)
                    if sun:
                        info["sun"].append(math.degrees(sun[1]))
                    if math.isfinite(self._temperature):
                        info["temp"].append(self._temperature)
                    bright_since = None
                state = f"{len(frames)}/{flats.N_FRAMES} kept, last {exp_ms:g} ms at {frac * 100:.0f} % of full scale" + (
                    f", Sun {math.degrees(sun[1]):.1f}°" if sun else "")
                nxt = flats.next_exposure(history, time.time(), full, lo_ms, hi_ms)
                if frac > flats.HI and exp_ms <= lo_ms * 1.001:  # too bright even at the shortest
                    bright_since = bright_since or time.time()
                    if not move or self._sun_rising() or time.time() - bright_since > 1800:  # dawn: only brighter
                        why = "the sky is too bright for the shortest exposure"
                        break
                    self._flat_msg = f"flats: {state}; too bright, waiting"
                    if self._flat_cancel.wait(self.FLAT_TOO_BRIGHT_WAIT_S):
                        break
                    continue
                if frac < flats.LO and exp_ms >= hi_ms * 0.999:
                    why = "the sky got too dark for the longest exposure"
                    break
                exp_ms = nxt
                self._flat_msg = f"flats: {state}"
        except Exception as e:  # noqa: BLE001 - reported in the status
            log.exception("widefield: flats")
            why = f"{type(e).__name__}: {e}"
        finally:
            try:
                if self.v["exposure_ms"] != saved:
                    self.set("exposure_ms", f"{saved:g}")
            except Exception as e:  # noqa: BLE001
                log.warning("widefield: restoring the exposure after flats: %s", e)
            self._finish_flats(frames, info, why, move)

    def _wait_twilight(self) -> str:
        """Wait until the Sun is in twilight (dusk or dawn); "" when it is, or why not."""
        end = time.time() + self.FLAT_WAIT_S
        while not self._flat_cancel.is_set():
            _az, el = self._sun_el()
            d = math.degrees(el)
            if flats.SUN_LOW_DEG <= d <= flats.SUN_HIGH_DEG:
                return ""
            if time.time() > end:
                return f"no twilight within {self.FLAT_WAIT_S / 3600:.0f} h"
            self._flat_msg = (f"flats: waiting for twilight (Sun {d:.1f}°; flats between {flats.SUN_HIGH_DEG:g}° "
                              f"and {flats.SUN_LOW_DEG:g}°)")
            self._flat_cancel.wait(30)
        return "cancelled"

    def _finish_flats(self, frames, info, why, move) -> None:
        if self._flat_cancel.is_set() and not why:
            why = "cancelled"
        if len(frames) < flats.MIN_FRAMES:
            self._flat_msg = f"flats not saved: {why or 'stopped'} ({len(frames)} frames kept, {flats.MIN_FRAMES} needed)"
            log.info("widefield: %s", self._flat_msg)
            return
        try:
            flat, stats = flats.combine(frames, self.bayer)
            frames.clear()
            cards = [("IMAGETYP", "Master Flat"), ("NCOMBINE", stats["n"], "frames, clipped mean"),
                     ("DATE-OBS", time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(info["t0"]))),
                     ("INSTRUME", self.model), ("GAIN", float(self.v["gain"])),
                     ("EXPMIN", min(info["exp"]) / 1000, "s"), ("EXPMAX", max(info["exp"]) / 1000, "s"),
                     ("FLATSRC", "twilight sky" if move else "here (panel or pointed by hand)")]
            if self.bayer:
                cards.append(("BAYERPAT", self.bayer))
            if info["sun"]:
                cards += [("SUNELMIN", round(min(info["sun"]), 2), "deg"), ("SUNELMAX", round(max(info["sun"]), 2), "deg")]
            if info["temp"]:
                cards.append(("CCD-TEMP", round(sum(info["temp"]) / len(info["temp"]), 1), "sensor temperature, C"))
            for c in stats["channels"]:
                cards.append((f"CORN_{c['name']}"[:8], round(c["corner"], 4), f"{c['name']}: corners / centre"))
            cards.append(("FLATNOIS", round(max(c["noise"] for c in stats["channels"]), 5), "pixel noise, fraction"))
            p = self.flat_lib.save(flat, cards, info["t0"])
            self._flat_msg = f"flat saved: {p.name}, " + flats.summary(stats) + (f" (stopped: {why})" if why else "")
        except Exception as e:  # noqa: BLE001
            log.exception("widefield: combining flats")
            self._flat_msg = f"flats not saved: {type(e).__name__}: {e}"
        log.info("widefield: %s", self._flat_msg)

    # -- SER recording (raw Bayer for colour cameras) -------------------------------------------
    @property
    def recording(self) -> bool:
        return self._rec is not None and not self._rec.done.is_set()

    def start_record(self, directory: Path, stem: str, max_frames: int = 0, max_s: float = 0.0, on_done=None) -> Recorder:
        """Record the video stream (which must be running) to <directory>/<stem>_<format>_<w>x<h>.ser:
        every frame, the raw mosaic for a colour camera (SER BAYER_..), with its time."""
        if self.recording:
            raise CameraError("still writing the last recording" if self._rec.stopping else "already recording")
        if not self._video:
            raise CameraError("start live view before recording")
        w, h = self.frame_size()
        deep = self.v["format"] in ("MONO16", "RAW16")
        color = f"BAYER_{self.bayer}" if self.bayer else "MONO"
        directory = Path(directory)
        directory.mkdir(parents=True, exist_ok=True)
        path = directory / f"{stem}_{self.v['format']}_{w}x{h}_{self.v['exposure_ms']:g}ms.ser"
        try:
            self._rec = Recorder(path, (h, w), np.uint16 if deep else np.uint8, color, 16 if deep else 8, self.model,
                                 max_frames=max_frames, max_s=max_s, pool_bytes=self.record_buffer_bytes,
                                 min_free_bytes=self.record_min_free_bytes, on_done=on_done)
        except OSError as e:
            raise CameraError(f"cannot record to {path}: {e}") from None
        return self._rec

    def stop_record(self, reason: str = "stopped", wait_s: float = 0.0) -> Recorder | None:
        rec = self._rec
        if rec is not None and not rec.done.is_set():
            rec.stop(reason)
            if wait_s:
                rec.wait(wait_s)
        return rec

    def _out(self, adu12: np.ndarray) -> np.ndarray:
        """12-bit ADU -> the frame in the current format (16-bit: left-aligned, like the camera)."""
        return (adu12 << 4).astype(np.uint16) if self.v["format"] == "MONO16" else (adu12 >> 4).astype(np.uint8)

    # -- video --------------------------------------------------------------------------------
    def set_liveview(self, on: bool) -> None:
        if on and not self._video:
            self._start_video()
        elif not on and self._video:
            self._stop_video()

    def _start_video(self) -> None:
        self._stop.clear()
        with self._lock:
            self._latest, self._seq, self._fps = None, 0, 0.0
        with self._cam:
            self._begin_video()
        self._video = True
        self._thread = threading.Thread(target=self._video_loop, daemon=True, name="widefield-video")
        self._thread.start()

    def _stop_video(self) -> None:
        self.stop_record("video stopped")
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=10)
        self._video = False
        with self._cam:
            self._end_video()

    def _video_loop(self) -> None:
        t_last, n = time.monotonic(), 0
        while not self._stop.is_set():
            try:
                with self._cam:
                    frame, t_mid = self._grab()
            except Exception:  # noqa: BLE001 - a timeout; the next frame may come
                if self._stop.is_set():
                    break
                self._dropped += 1
                time.sleep(0.05)
                continue
            rec = self._rec
            if rec is not None and not rec.stopping:
                # SER times are the start of each exposure (mid-exposure minus half of it).
                x, y, w, h = self.extra_status()["roi"]
                rec.offer(frame, t_mid - int(self.exposure_s() * NS / 2), (x, y, self.bin, None, None, None, ""))
            with self._lock:
                self._latest, self._latest_t, self._latest_exp = frame, t_mid, self.exposure_s()
                self._seq += 1
            n += 1
            now = time.monotonic()
            if now - t_last >= 2.0:
                self._fps, t_last, n = n / (now - t_last), now, 0

    def preview_array(self):
        if not self._video:
            raise CameraError("live view is off")
        end = time.monotonic() + max(3.0, 2 * self.exposure_s() + 2)
        while time.monotonic() < end:
            with self._lock:
                if self._latest is not None:
                    latest, t, exp = self._latest.copy(), self._latest_t, self._latest_exp
                    break
            time.sleep(0.01)
        else:
            raise CameraError("no frame from the camera")
        self._remember(latest, t, exp)
        self.preview_t_ns = t
        return self.display(self.calibrate(latest)), self.full_scale()

    def _remember(self, raw: np.ndarray, t_mid: int, exp_s: float) -> None:
        with self._lock:
            if not self._recent or self._recent[-1][0] != t_mid:
                self._recent.append((t_mid, raw, exp_s))

    def shown_frame(self, t_ns: int, calibrated: bool = True) -> tuple[np.ndarray, int, float]:
        """A frame recently shown (preview or capture) by its mid-exposure time: (frame, t, exp)."""
        with self._lock:
            hit = next((r for r in reversed(self._recent) if abs(r[0] - t_ns) < 1_000_000), None)
        if hit is None:
            raise CameraError("that frame is no longer kept: solve again")
        t, raw, exp = hit
        return (self.calibrate(raw) if calibrated else raw), t, exp

    def frame_after(self, t_ns: int, timeout_s: float | None = None, calibrated: bool = True) -> tuple[np.ndarray, int, float]:
        """The first frame whose exposure starts at or after t_ns: (frame, mid-exposure ns,
        exposure s); calibrated: with the matching master dark subtracted (dark on)."""
        fix = self.calibrate if calibrated else (lambda f: f)
        timeout_s = timeout_s if timeout_s is not None else 3 * self.exposure_s() + 8
        if not self._video:
            with self._cam:
                frame, t_mid = self._snapshot()
            return fix(frame), t_mid, self.exposure_s()
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            with self._lock:
                if self._latest is not None and self._latest_t - int(self._latest_exp * NS / 2) >= t_ns:
                    frame, t_mid, exp = self._latest.copy(), self._latest_t, self._latest_exp
                    break
            time.sleep(0.01)
        else:
            raise CameraError("no new frame from the camera")
        return fix(frame), t_mid, exp

    def capture(self, bulb_s: float, abort: threading.Event, download_raw: bool) -> Shot:
        frame, t_mid, exp_s = self.frame_after(time.time_ns(), calibrated=False)  # the file stays raw
        self._remember(frame, t_mid, exp_s)
        t_start = t_mid - int(exp_s * NS / 2)
        hdr = {
            "DATE-OBS": time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(t_start / NS)) + f".{t_start % NS // 1_000_000:03d}",
            "EXPTIME": exp_s, "GAIN": float(self.v["gain"]), "XPIXSZ": self.pixel_um, "YPIXSZ": self.pixel_um,
            "FOCALLEN": self.cfg.focal_mm, "INSTRUME": self.model, "IMAGETYP": "Light Frame", "TIMESYS": "UTC",
            "TIMENOTE": "approximate: frame arrival minus exposure",
        }
        if self.bayer:  # the raw mosaic is saved; debayering software reads the pattern
            hdr.update(BAYERPAT=self.bayer, XBAYROFF=0, YBAYROFF=0)
        if self.offset is not None:
            hdr["OFFSET"] = self.offset
        if math.isfinite(self._temperature):
            hdr["CCD-TEMP"] = round(self._temperature, 1)
        if self._master() is not None:  # raw on disk; this master matches it (the preview has it subtracted)
            hdr["DARKFILE"] = self.dark_lib.path(self.dark_key()).name
        elif self.dark_model() is not None:  # or the dark model's prediction does
            hdr["DARKFILE"] = darkmodel.model_path(self.dark_lib.dir, self.offset).name
        if (fl := self.flat()) is not None:  # the flat the preview is divided by
            hdr["FLATFILE"] = fl[2].name
        if self.bin > 1:
            hdr.update(XBINNING=self.bin, YBINNING=self.bin, XPIXSZ=self.pixel_um * self.bin, YPIXSZ=self.pixel_um * self.bin)
        h, w = frame.shape[:2]
        name = f"{self.v['format']}_{w}x{h}_{self.v['exposure_ms']:g}ms.fits"
        bits = 16 if frame.dtype == np.uint16 else 8
        return Shot(files=[(name, fits_bytes(frame, hdr))], preview_array=self.display(self.calibrate(frame)), full_scale=self.full_scale(),
                    gain=float(self.v["gain"]), bit_depth=bits, note="widefield", t_ns=t_mid)

    # Implemented by the backends.
    def _apply(self, name: str) -> None: ...
    def _begin_video(self) -> None: ...
    def _end_video(self) -> None: ...
    def _grab(self) -> tuple[np.ndarray, int]: ...
    def _snapshot(self) -> tuple[np.ndarray, int]: ...
    def open(self) -> str: ...
    def close(self) -> None: ...


class WidefieldSimBackend(_WidefieldBase):
    """The sky as the widefield camera would see it. pointing(t_ns) -> encoder (A, E) in rad,
    or None (no telemetry: an empty sky)."""

    simulated = True

    OFFSET_COUNTS = 1.0  # simulated offset: 12-bit counts of bias per unit

    def __init__(self, cfg: WidefieldSettings, site, pointing=None, seed: int = 11, time_scale: float = 1.0,
                 offset: int | None = None):
        super().__init__(cfg)
        self.model = "GigE widefield (simulated)"
        if offset is not None:  # a ZWO-like black level: the bias is offset * OFFSET_COUNTS, clipping at 0 when low
            self.limits["offset"] = (0.0, 255.0, 1.0)
            self.v["offset"] = float(offset)
        self.site = site
        self.pointing = pointing
        self.truth = PointingModel(dict(cfg.sim_model))
        self.time_scale = time_scale  # tests: exposures take this fraction of their time
        self._rng = np.random.default_rng(seed)
        self._temperature = 18.0
        self.panel_e_s = 0.0  # tests: a light panel over the lens, e-/s per pixel

    def open(self) -> str:
        return self.model

    def close(self) -> None:
        if self._video:
            self._stop_video()

    def true_pose(self, t_ns: int):
        """The ideal pose the camera really looks along (rad), or None."""
        p = self.pointing(t_ns) if self.pointing else None
        if p is None:
            return None
        a, e = pointfit.ideal_from_commanded(self.truth, p[0], p[1])
        return float(a), float(e)

    def _render(self) -> tuple[np.ndarray, int]:
        exp = self.exposure_s()
        t0 = time.time_ns()
        if self._stop.wait(min(max(exp, 0.2), 30) * self.time_scale):
            raise CameraError("stopped")
        t_mid = t0 + int(exp * NS / 2) if self.time_scale >= 1 else (t0 + time.time_ns()) // 2
        pose = self.true_pose(t_mid)
        sky = 25.0
        if self.cfg.sim_twilight and self.site is not None:
            sky = twilight_sky(float(astro.sun_observed(np.int64(t_mid), self.site)[1]))
        if self.capped:
            adu = render_dark(self.cfg, exp, self.v["gain"], self._rng)
        elif self.panel_e_s:
            adu = render_sky(self.cfg, None, t_mid, 0.0, 0.5, exp, self.v["gain"], self._rng, cloudy=True, sky_e_s=self.panel_e_s)
        elif pose is None:
            adu = render_sky(self.cfg, None, t_mid, 0.0, 0.5, exp, self.v["gain"], self._rng, cloudy=True)
        else:
            adu = render_sky(self.cfg, self.site, t_mid, pose[0], pose[1], exp, self.v["gain"], self._rng,
                             cloudy=self.cfg.sim_cloudy, sky_e_s=sky)
        if "offset" in self.v:  # the renders' bias is 200 counts: move it to the offset's
            adu = np.clip(adu.astype(np.int32) - 200 + int(round(self.v["offset"] * self.OFFSET_COUNTS)), 0, 4095).astype(np.uint16)
        return self._out(adu), t_mid

    def _grab(self):
        return self._render()

    def _snapshot(self):
        self._stop.clear()
        return self._render()


class AravisBackend(_WidefieldBase):
    """A GigE Vision camera through Aravis 0.8 (PyGObject). Untested without the camera: kept
    small and close to Aravis' documented API (arv_camera_*)."""

    def __init__(self, cfg: WidefieldSettings):
        super().__init__(cfg)
        try:
            import gi

            gi.require_version("Aravis", "0.8")
            from gi.repository import Aravis  # type: ignore[import-not-found]
        except (ImportError, ValueError) as e:
            raise CameraError(f"Aravis not available ({e}): apt install gir1.2-aravis-0.8 python3-gi "
                              "and give the venv system site packages (see svc/README.md)") from None
        self.Aravis = Aravis
        self.cam = None
        self.stream = None
        self._payload = 0
        self._bits = 16
        self._offered: set[str] = set()
        self._bayer_code = ""
        self._bufs: list = []  # frame buffers, reused by every stream
        self._legacy = bool(cfg.legacy_gvsp)  # gvsp.LegacyStream instead of Aravis' stream
        self._lstream: gvsp.LegacyStream | None = None

    def full_scale(self) -> float:
        return float((1 << self._bits) - 1)

    def open(self) -> str:
        A = self.Aravis
        try:
            self.cam = A.Camera.new(self.cfg.camera or None)
        except Exception as e:  # noqa: BLE001 - GLib.Error
            raise CameraError(f"no GigE camera{f' {self.cfg.camera}' if self.cfg.camera else ''}: {e}") from None
        cam = self.cam
        self.model = f"{cam.get_vendor_name()} {cam.get_model_name()}".strip()
        _x, _y, w, h = cam.get_region()
        sw, sh = cam.get_sensor_size()
        if (w, h) != (sw, sh):
            cam.set_region(0, 0, sw, sh)
        self.sensor = (sw, sh)
        if (sw, sh) != (self.cfg.width, self.cfg.height):
            log.warning("widefield: sensor %dx%d differs from cameras.widefield width/height %dx%d (field of view uses the config)",
                        sw, sh, self.cfg.width, self.cfg.height)
        # Colour cameras (Bayer only, e.g. The Imaging Source's): the raw mosaic, luminance for
        # solving and the preview (bayer_luminance).
        try:
            offered = list(cam.dup_available_pixel_formats_as_strings() or [])
        except Exception:  # noqa: BLE001 - GLib.Error
            offered = []
        self._offered = set(offered)
        if offered and not any(f.startswith("Mono") for f in offered):
            codes = [f[5:7] for f in offered if f.startswith("Bayer")]
            if codes and codes[0] in BAYERPAT:
                self.bayer = BAYERPAT[codes[0]]
                self._bayer_code = codes[0]
                self.formats = list(BAYER_FORMATS)
                self.v["format"] = "RAW16" if self.v["format"] in ("MONO16", "RAW16") else "RAW8"
        # Plate solving needs fixed settings: no auto exposure, gain or white balance (many
        # industrial cameras start with them running).
        for setter in ("set_exposure_time_auto", "set_gain_auto"):
            try:
                getattr(cam, setter)(self.Aravis.Auto.OFF)
            except Exception:  # noqa: BLE001 - not available on this camera
                pass
        try:
            cam.get_device().set_string_feature_value("BalanceWhiteAuto", "Off")
        except Exception:  # noqa: BLE001
            pass
        try:
            if cam.is_binning_available():
                bmax = int(cam.get_x_binning_bounds()[1])
                self.bins = [b for b in (1, 2, 4) if b <= bmax]
        except Exception:  # noqa: BLE001 - no binning: no bin / ROI settings
            self.bins = []
        lo, hi = cam.get_exposure_time_bounds()
        self.limits["exposure_ms"] = (lo / 1000, min(hi / 1000, 30000.0), 0.01)
        if cam.is_gain_available():
            glo, ghi = cam.get_gain_bounds()
            self.limits["gain"] = (glo, ghi, 0.1)
        if cam.is_gv_device():
            if self.cfg.packet_size:
                cam.gv_set_packet_size(int(self.cfg.packet_size))
            else:
                cam.gv_auto_packet_size()
        for n in ("geometry", "format", "exposure_ms", "gain"):
            self._apply(n)
        return self.model

    def close(self) -> None:
        if self._video:
            self._stop_video()
        self.stream = None
        self._bufs = []
        self.cam = None

    def _apply(self, name: str) -> None:
        if self.cam is None:
            return
        A = self.Aravis
        if name in ("bin", "roi", "geometry"):
            # Binning, then the ROI centred in the binned sensor (offsets even: the Bayer phase).
            b = self.bin
            if self.bins:
                self.cam.set_binning(b, b)
            w, h = self.frame_size()
            sw, sh = self.sensor[0] // b, self.sensor[1] // b
            self.cam.set_region((sw - w) // 2 // 8 * 8, (sh - h) // 2 // 2 * 2, w, h)
            self._free_run()
        elif name == "exposure_ms":
            self.cam.set_exposure_time(self.v["exposure_ms"] * 1000)
            self._free_run()
        elif name == "gain" and self.cam.is_gain_available():
            self.cam.set_gain(self.v["gain"])
        elif name == "format" and self.bayer:
            # The mosaic: Bayer..16 (12 or more bits in 16-bit words) or Bayer..8.
            deep = self.v["format"] == "RAW16" and f"Bayer{self._bayer_code}16" in self._offered
            self.cam.set_pixel_format_from_string(f"Bayer{self._bayer_code}{16 if deep else 8}")
            self._bits = 16 if deep else 8
            self._free_run()
        elif name == "format":
            # Deep frames: Mono16 if the camera has it, else Mono12 in 16-bit words (the
            # Allied Vision GS1380 offers Mono8 / Mono12 / Mono12Packed, not Mono16).
            self._bits = 8
            if self.v["format"] == "MONO16":
                try:
                    offered = set(self.cam.dup_available_pixel_formats_as_strings() or [])
                except Exception:  # noqa: BLE001 - GLib.Error: try Mono16 anyway
                    offered = {"Mono16"}
                for fmt, name_, bits in ((A.PIXEL_FORMAT_MONO_16, "Mono16", 16), (A.PIXEL_FORMAT_MONO_12, "Mono12", 12)):
                    if name_ in offered:
                        self.cam.set_pixel_format(fmt)
                        self._bits = bits
                        return
                log.warning("widefield: neither Mono16 nor Mono12 offered (%s); using Mono8", sorted(offered))
            self.cam.set_pixel_format(A.PIXEL_FORMAT_MONO_8)

    def _free_run(self) -> None:
        """As many frames per second as the exposure and the geometry allow (video at 30 fps
        needs exposures under 33 ms)."""
        try:
            self.cam.set_frame_rate(self.cam.get_frame_rate_bounds()[1])
        except Exception:  # noqa: BLE001 - no frame rate control: the camera free-runs anyway
            pass

    N_BUFFERS = 6

    def _begin_video(self) -> None:
        """Start acquiring on a new stream, with frame buffers kept between acquisitions
        (captures with live view off start and stop one each) and allocated again only when
        the frame size changes: allocating and freeing ~60 MB per capture maps and unmaps
        memory, and on ARM that broadcasts TLB invalidations to every core, the real-time one
        too. (A stream kept across start/stop hands back cut-off buffers that time out one
        after another, so the stream is new each time; the buffers are not.)"""
        A = self.Aravis
        self.cam.set_acquisition_mode(A.AcquisitionMode.CONTINUOUS)
        if self._legacy:
            _x, _y, w, h = self.cam.get_region()
            dev = self.cam.get_device()
            try:
                ip = gvsp.ipv4(dev.get_device_address().to_string())
            except Exception:  # noqa: BLE001 - the configured id is the address
                ip = gvsp.ipv4(self.cfg.camera)
            self._lstream = gvsp.LegacyStream(dev, ip, w, h, 2 if self._bits > 8 else 1, self.cfg.legacy_stream_rate)
            self._lstream.start()
            self.cam.start_acquisition()
            return
        payload = self.cam.get_payload()
        if payload != self._payload or not self._bufs:
            self._bufs = [A.Buffer.new_allocate(payload) for _ in range(self.N_BUFFERS)]
            self._payload = payload
        self.stream = self.cam.create_stream(None, None)
        for b in self._bufs:
            self.stream.push_buffer(b)
        self.cam.start_acquisition()

    def _end_video(self) -> None:
        if self.cam is not None:
            try:
                self.cam.stop_acquisition()
            except Exception:  # noqa: BLE001
                pass
        self.stream = None  # the buffers stay (self._bufs)
        if self._lstream is not None:
            self._dropped += self._lstream.dropped
            self._lstream.stop()
            self._lstream = None

    def _switch_to_legacy(self) -> None:
        """Aravis rejected the stream's payload (old firmware): read it with gvsp.py from now on."""
        log.warning("widefield: %s sends a stream Aravis cannot read (payload not supported); "
                    "switching to the built-in stream reader (set legacy_gvsp: true to start with it)", self.model)
        self._end_video()
        self._legacy = True
        self._begin_video()

    def _pop(self, timeout_s: float, skip_bad: bool = False) -> tuple[np.ndarray, int]:
        """The next complete frame. skip_bad: incomplete buffers (one cut off when the last
        acquisition stopped comes back first from a reused stream) are put back and waited past
        until timeout_s; otherwise the first one is reported as lost."""
        A = self.Aravis
        if self._lstream is not None:
            try:
                a, t_arrive = self._lstream.pop(timeout_s)
            except TimeoutError as e:
                raise CameraError(str(e)) from None
            if self._bits not in (8, 16):
                a = gvsp.repair(a, self._bits)
            return a, t_arrive - int(self.exposure_s() * NS / 2) - int(self.cfg.latency_ms * 1e6)
        end = time.monotonic() + timeout_s
        while True:
            left = end - time.monotonic()
            buf = self.stream.timeout_pop_buffer(int(max(left, 0.001) * 1e6)) if left > 0 else None
            if buf is None:
                raise CameraError("no frame from the camera (timeout)")
            if buf.get_status() == A.BufferStatus.SUCCESS:
                break
            status = buf.get_status().value_nick
            self.stream.push_buffer(buf)
            if status == "payload-not-supported" and not self._legacy:
                self._switch_to_legacy()
                return self._pop(max(end - time.monotonic(), 0.0) + self.exposure_s() + 3.0)
            if not skip_bad:
                self._dropped += 1
                raise CameraError(f"frame lost ({status})")
        try:
            w, h = buf.get_image_width(), buf.get_image_height()
            dtype = np.uint16 if self._bits > 8 else np.uint8
            a = np.frombuffer(buf.get_data(), dtype=dtype)[: w * h].reshape(h, w).copy()
            # Host time when the frame arrived (ns since the epoch), minus half the exposure and
            # the camera's readout + transfer (cameras.widefield.latency_ms, to be measured).
            t_arrive = int(buf.get_system_timestamp()) or time.time_ns()
        finally:
            self.stream.push_buffer(buf)
        return a, t_arrive - int(self.exposure_s() * NS / 2) - int(self.cfg.latency_ms * 1e6)

    def _grab(self):
        return self._pop(self.exposure_s() + 3.0)

    def _snapshot(self):
        self._begin_video()
        try:
            return self._pop(self.exposure_s() + 5.0, skip_bad=True)
        finally:
            self._end_video()


class ZwoWidefieldBackend(_WidefieldBase):
    """A ZWO ASI camera (USB 3) through the ASI SDK and `zwoasi`, as the main camera
    (zwo.ZwoSdkBackend), e.g. the ASI462MC: the raw mosaic (RAW16 / RAW8) of a colour camera,
    MONO16 / MONO8 of a mono one. Gain is in dB (the SDK's gain unit is 0.1 dB); the offset stays
    at the camera's default; the USB share is cameras.widefield.usb_bandwidth so the main
    camera keeps the rest. sdk_lib: the SDK library (cameras.zwo.sdk_lib); exclude: the main
    camera's name, so with camera "" this opens the other one."""

    BAYER = {0: "RGGB", 1: "BGGR", 2: "GRBG", 3: "GBRG"}  # ASI_BAYER_RG, _BG, _GR, _GB

    def __init__(self, cfg: WidefieldSettings, sdk_lib: str, exclude: str = ""):
        super().__init__(cfg)
        try:
            import zwoasi as asi  # type: ignore[import-not-found]
        except ImportError as e:
            raise CameraError("zwoasi is not installed: pip install 'maxmount-svc[zwo]'") from e
        self.asi = asi
        self.sdk_lib = sdk_lib
        self.exclude = exclude
        self.cam = None
        self._buf: bytearray | None = None
        self._deep = True

    def open(self) -> str:
        from .zwo import pick_camera

        asi = self.asi
        try:
            asi.init(self.sdk_lib)
        except asi.ZWO_Error as e:
            if "already" not in str(e).lower():
                raise CameraError(f"ASI SDK {self.sdk_lib}: {e}") from None
        except OSError as e:
            raise CameraError(f"cannot load the ASI SDK library '{self.sdk_lib}' ({e}); set cameras.zwo.sdk_lib") from None
        cam = asi.Camera(pick_camera(asi.list_cameras(), self.cfg.camera, self.exclude))
        info = cam.get_camera_property()
        self.model = str(info.get("Name", "ZWO"))
        self.sensor = (int(info["MaxWidth"]), int(info["MaxHeight"]))
        self.pixel_um = float(info.get("PixelSize", self.cfg.pixel_um))
        if self.sensor != (self.cfg.width, self.cfg.height):
            log.warning("widefield: sensor %dx%d differs from cameras.widefield width/height %dx%d (field of view uses the config)",
                        *self.sensor, self.cfg.width, self.cfg.height)
        if info.get("IsColorCam"):
            self.bayer = self.BAYER.get(int(info.get("BayerPattern", 0)), "RGGB")
            self.formats = list(BAYER_FORMATS)
            self.v["format"] = "RAW16" if self.v["format"] in ("MONO16", "RAW16") else "RAW8"
        self.bins = [b for b in (1, 2, 4) if b in [int(x) for x in info.get("SupportedBins", [1]) if x]]
        ctl = cam.get_controls()
        if "Exposure" in ctl:
            c = ctl["Exposure"]
            self.limits["exposure_ms"] = (c["MinValue"] / 1000, min(c["MaxValue"] / 1000, 30000.0), 0.01)
        if "Gain" in ctl:
            c = ctl["Gain"]
            self.limits["gain"] = (c["MinValue"] / 10, c["MaxValue"] / 10, 0.1)
            self.v["gain"] = min(max(self.v["gain"], self.limits["gain"][0]), self.limits["gain"][1])
        self.cam = cam
        try:
            # Fixed settings for plate solving: no auto exposure or gain (set_control_value
            # turns auto off); the USB share; the offset at the camera's default.
            if "BandWidth" in ctl:
                c = ctl["BandWidth"]
                cam.set_control_value(asi.ASI_BANDWIDTHOVERLOAD, int(min(max(self.cfg.usb_bandwidth, c["MinValue"]), c["MaxValue"])))
            if "Offset" in ctl:
                c = ctl["Offset"]
                self.limits["offset"] = (float(c["MinValue"]), float(c["MaxValue"]), 1.0)
                want = self.cfg.offset if self.cfg.offset >= 0 else int(c["DefaultValue"])
                self.v["offset"] = float(min(max(want, c["MinValue"]), c["MaxValue"]))
            # Raw frames at unity white balance (see zwo.WB_UNITY); the colour preview balances
            # itself on the sky.
            set_white_balance(cam, ctl, unity=True)
        except asi.ZWO_Error as e:
            raise CameraError(f"widefield {self.model}: {e}") from None
        for n in ("geometry", "exposure_ms", "gain", "offset"):
            self._apply(n)
        self._read_temperature()
        return self.model

    def close(self) -> None:
        if self._video:
            self._stop_video()
        if self.cam is not None:
            try:
                self.cam.close()
            except Exception:  # noqa: BLE001
                pass
            self.cam = None

    def full_scale(self) -> float:
        return 65535.0 if self._deep else 255.0

    def _read_temperature(self) -> None:
        try:
            self._temperature = self.cam.get_control_value(self.asi.ASI_TEMPERATURE)[0] / 10
        except Exception:  # noqa: BLE001
            pass

    def _apply(self, name: str) -> None:
        asi, cam = self.asi, self.cam
        if cam is None:
            return
        try:
            if name == "exposure_ms":
                cam.set_control_value(asi.ASI_EXPOSURE, int(round(self.v["exposure_ms"] * 1000)))
            elif name == "gain":
                cam.set_control_value(asi.ASI_GAIN, int(round(self.v["gain"] * 10)))
            elif name == "offset":
                if "offset" in self.v:
                    cam.set_control_value(asi.ASI_OFFSET, int(self.v["offset"]))
            elif name in ("format", "bin", "roi", "geometry"):
                # The ROI centred in the binned sensor, with the SDK's alignment (width % 8,
                # height % 2) and an even origin (the Bayer phase stays).
                b = self.bin
                w, h = self.frame_size()
                w, h = w // 8 * 8, h // 2 * 2
                sw, sh = self.sensor[0] // b, self.sensor[1] // b
                self._deep = self.v["format"] in ("MONO16", "RAW16")
                cam.set_roi(start_x=(sw - w) // 2 // 2 * 2, start_y=(sh - h) // 2 // 2 * 2, width=w, height=h, bins=b,
                            image_type=asi.ASI_IMG_RAW16 if self._deep else asi.ASI_IMG_RAW8)
                self._buf = bytearray(w * h * (2 if self._deep else 1))  # reused for every frame
        except asi.ZWO_Error as e:
            raise CameraError(f"{name}: {e}") from None

    def frame_size(self) -> tuple[int, int]:
        w, h = super().frame_size()
        return w // 8 * 8, h // 2 * 2

    def _stamp(self) -> int:
        """Mid-exposure time of the frame just read: now, minus half the exposure and the
        readout + transfer (cameras.widefield.latency_ms)."""
        return time.time_ns() - int(self.exposure_s() * NS / 2) - int(self.cfg.latency_ms * 1e6)

    def _begin_video(self) -> None:
        self.cam.start_video_capture()

    def _end_video(self) -> None:
        try:
            self._dropped = int(self.cam.get_dropped_frames())
            self.cam.stop_video_capture()
        except Exception:  # noqa: BLE001
            pass
        self._read_temperature()

    def _grab(self):
        try:
            a = self.cam.capture_video_frame(buffer_=self._buf, timeout=int(self.v["exposure_ms"] * 2 + 1500))  # the first frame after starting video takes longer than ZWO's suggested 2 x exposure + 0.5 s
        except self.asi.ZWO_Error as e:
            raise CameraError(f"no frame from the camera ({e})") from None
        t = self._stamp()
        try:
            self._dropped = int(self.cam.get_dropped_frames())
        except Exception:  # noqa: BLE001
            pass
        return a.copy(), t  # the SDK fills the same buffer every frame

    def _snapshot(self):
        try:
            a = self.cam.capture(buffer_=self._buf)
        except self.asi.ZWO_Error as e:
            raise CameraError(f"exposure failed ({e})") from None
        t = self._stamp()
        self._read_temperature()
        return a.copy(), t


# -- the service ----------------------------------------------------------------------------------
class TelemetryHistory:
    """Mount axis angles over the last minutes, from mount/telemetry, for frame times."""

    def __init__(self, seconds: float = 300.0):
        self._q: deque = deque()
        self._lock = threading.Lock()
        self.seconds = seconds

    def add(self, m) -> None:
        ax = {a.axis: a for a in m.axes}
        if "az" not in ax or "el" not in ax:
            return
        row = (int(m.t_ns), ax["az"].act_position_rad, ax["el"].act_position_rad, ax["az"].cmd_position_rad,
               ax["el"].cmd_position_rad, ax["az"].cmd_velocity_rad_s, ax["el"].cmd_velocity_rad_s)
        with self._lock:
            self._q.append(row)
            while self._q and self._q[0][0] < row[0] - self.seconds * NS:
                self._q.popleft()

    def latest(self) -> dict | None:
        """The newest sample: t_ns and the axes' actual and commanded angles and rates (rad)."""
        with self._lock:
            if not self._q:
                return None
            r = self._q[-1]
        return {"t_ns": r[0], "act_a": r[1], "act_e": r[2], "cmd_a": r[3], "cmd_e": r[4], "vel_a": r[5], "vel_e": r[6]}

    def at(self, t_ns: int, max_gap_s: float = 2.0) -> dict | None:
        """Axis angles (rad) at t_ns: interpolated, or extrapolated up to max_gap_s past the newest sample."""
        with self._lock:
            q = list(self._q) if self._q and (self._q[-1][0] >= t_ns - max_gap_s * NS) else None
        if not q or t_ns < q[0][0]:
            return None
        ts = np.array([r[0] for r in q], dtype=np.int64)
        k = int(np.searchsorted(ts, t_ns))
        if k >= len(q):
            r = q[-1]
            dt = (t_ns - r[0]) / NS
            return {"act_a": r[1] + r[5] * dt, "act_e": r[2] + r[6] * dt, "cmd_a": r[3] + r[5] * dt, "cmd_e": r[4] + r[6] * dt}
        r0, r1 = q[max(k - 1, 0)], q[k]
        f = 0.0 if r1[0] == r0[0] else (t_ns - r0[0]) / (r1[0] - r0[0])
        lerp = lambda i: r0[i] + (r1[i] - r0[i]) * f  # noqa: E731
        return {"act_a": lerp(1), "act_e": lerp(2), "cmd_a": lerp(3), "cmd_e": lerp(4)}


class WidefieldService(CameraService):
    def __init__(self, client, backend, settings: SystemSettings):
        cfg = settings.widefield
        super().__init__(client, backend, "widefield", cfg.data_dir, cfg.liveview_fps)
        self.settings = settings
        self.cfg = cfg
        self.history = TelemetryHistory()
        self._solution: mpb.PlateSolution | None = None
        self._solving = False
        self._pmodel = PointingModel()
        self._pmodel_key = None
        backend.dark_lib = darks.DarkLibrary(data_path(cfg) / "darks")
        backend.flat_lib = flats.FlatLibrary(data_path(cfg) / "flats")
        backend.flat_site = settings.site
        backend.mount_goto, backend.mount_settled = self._goto, self._settled
        backend.phot_note = self.phot_note
        self._photometering = False
        self._phot: list = []        # this session's frames: (frame id, wfphot.Measured, gain)
        self._phot_msg = ""

    def start(self) -> None:
        super().start()
        self._decls.append(self.client.session.declare_subscriber(self.client.key("mount/telemetry"), self._on_telemetry))

    def _on_telemetry(self, sample) -> None:
        m = mpb.MountTelemetry()
        try:
            m.ParseFromString(sample.payload.to_bytes())
        except Exception:  # noqa: BLE001
            return
        self.history.add(m)

    def _goto(self, az: float, el: float, name: str) -> str:
        """Send the mount to an alt-az point (held for 10 minutes): "" or why it would not go."""
        cmd = mpb.TargetCommand(goto_altaz=mpb.AltAz(az_deg=math.degrees(az), el_deg=math.degrees(el), hold_s=600, name=name))
        out = self.client.query("svc/target", cmd.SerializeToString(), timeout=30)
        if out is None:
            return "no reply from mount-svc: is 'mount-svc serve' running?"
        r = mpb.TargetReply()
        r.ParseFromString(out)
        return "" if r.accepted else (r.message or "rejected")

    def _settled(self, timeout_s: float) -> bool:
        """Wait until the mount holds still on its target (both axes within 0.02 deg of the
        command and not moving, for a second), up to timeout_s."""
        time.sleep(1.0)  # the new target reaches the axes
        end, still = time.monotonic() + timeout_s, None
        while time.monotonic() < end:
            r = self.history.latest()
            ok = r is not None and time.time_ns() - r["t_ns"] < 2 * NS and all(
                abs(r[f"act_{x}"] - r[f"cmd_{x}"]) < 0.02 * DEG and abs(r[f"vel_{x}"]) < 1e-4 for x in "ae")
            if ok:
                still = still or time.monotonic()
                if time.monotonic() - still >= 1.0:
                    return True
            else:
                still = None
            time.sleep(0.1)
        return False

    def pointing(self, t_ns: int):
        """Encoder (A, E) at t_ns for the simulator, or None."""
        p = self.history.at(t_ns)
        return None if p is None else (p["act_a"], p["act_e"])

    def model(self) -> PointingModel:
        """Where the mount believes this camera points: the active pointing model with its
        measured zero point (boresight.py: model -> widefield), reloaded when either file
        changes (a run or a boresight measurement was applied)."""
        def mtime(p):
            try:
                return p.stat().st_mtime
            except OSError:
                return None
        p, b = pointfit.model_path(self.settings), boresight.path(self.settings)
        key = (str(p), mtime(p), mtime(b))
        if key != self._pmodel_key:
            self._pmodel_key = key
            zero = boresight.Boresights.load(self.settings).widefield_valid(boresight.model_version(self.settings))
            self._pmodel = boresight.shifted(pointfit.load_model(self.settings), zero or (0.0, 0.0))
        return self._pmodel

    # -- commands -----------------------------------------------------------------------------
    def handle(self, cmd) -> tuple[bool, str]:
        if cmd.WhichOneof("command") != "solve":
            return super().handle(cmd)
        with self._lock:
            connected, solving = self._connected, self._solving
            self._solving = connected and not solving
        if not connected:
            return False, f"camera not connected ({self._message})"
        if solving:
            return False, "already solving"
        arg = mpb.Solve()
        arg.CopyFrom(cmd.solve)
        threading.Thread(target=self._solve_thread, args=(arg, time.time_ns()), daemon=True, name="solve").start()
        return True, "solving the frame shown" if arg.frame_t_ns else "solving the next frame"

    def _solve_thread(self, arg, t_req: int) -> None:
        self._set(message="solving: waiting for a frame")
        try:
            sol = self.solve(arg, t_req)
        except Exception as e:  # noqa: BLE001 - always report
            log.exception("solve failed")
            sol = mpb.PlateSolution(t_ns=time.time_ns(), ok=False, message=f"{type(e).__name__}: {e}", id=arg.id)
        with self._lock:
            self._solution, self._solving = sol, False
        self._set(message=sol.message)

    def solve(self, arg, t_req: int) -> mpb.PlateSolution:
        site = self.settings.site
        cfg = self.cfg
        if arg.frame_t_ns:  # the frame on screen
            try:
                raw, t_mid, exp_s = self.backend.shown_frame(arg.frame_t_ns, calibrated=False)
            except CameraError as e:
                return mpb.PlateSolution(t_ns=time.time_ns(), ok=False, message=f"no solve: {e}", id=arg.id, solver=cfg.solver)
        else:
            raw, t_mid, exp_s = self.backend.frame_after(t_req, calibrated=False)
        frame = self.backend.calibrate(raw)
        sol = mpb.PlateSolution(t_ns=t_mid, id=arg.id, exposure_s=exp_s, solver=cfg.solver)
        if site is not None:
            sol.temperature_c, sol.pressure_hpa = site.temperature_c, site.pressure_hpa
        if site is None:
            sol.ok, sol.message = False, "no site"
            return sol
        mount = self.history.at(t_mid)
        if mount is None and not arg.use_hint:
            sol.ok, sol.message = False, ("no solve: no mount telemetry at the frame's time (is mount-rt running?); "
                                          "or give a starting az/el")
            return sol
        if mount is not None:
            sol.has_mount = True
            sol.enc_az_deg, sol.enc_el_deg = math.degrees(mount["act_a"]), math.degrees(mount["act_e"])
            sol.cmd_az_deg, sol.cmd_el_deg = math.degrees(mount["cmd_a"]), math.degrees(mount["cmd_e"])
            a_i, e_i = pointfit.ideal_from_commanded(self.model(), mount["act_a"], mount["act_e"])
            baz, bel = (float(v) for v in kinematics.from_mech(a_i, e_i))
            mra, mdec = icrs_of(site, t_mid, baz, bel)
            sol.mount_az_deg, sol.mount_el_deg = math.degrees(baz), math.degrees(bel)
            sol.mount_ra_deg, sol.mount_dec_deg = math.degrees(mra), math.degrees(mdec)
        if arg.use_hint:  # a given starting position (a camera off the mount, or the mount lost)
            sol.from_hint = True
            bra, bdec = icrs_of(site, t_mid, math.radians(arg.hint_az_deg), math.radians(arg.hint_el_deg))
        else:
            bra, bdec = mra, mdec
        radius = (arg.search_radius_deg or cfg.search_radius_deg) * DEG
        lum = self.backend.luminance(frame)  # a colour camera's mosaic as luminance
        adu = lum.astype(np.float32)
        sol.height, sol.width = lum.shape[:2]
        obs = ObservedFrame(site, t_mid)
        if cfg.solver == "astap":
            hdr = {"EXPTIME": exp_s, "XPIXSZ": cfg.pixel_um, "YPIXSZ": cfg.pixel_um, "FOCALLEN": cfg.focal_mm}
            r = platesolve.solve_astap(fits_bytes(lum, hdr), frame.shape[1], frame.shape[0], bra, bdec, cfg.fov_deg[1],
                                       math.degrees(radius), cfg.astap_path)
        else:
            above = lambda ra, dec: float(obs.from_icrs(ra, dec)[1]) > -2 * DEG  # noqa: E731 - wide searches: skip the ground
            r = platesolve.solve(adu, bra, bdec, cfg.arcsec_per_px * getattr(self.backend, "bin", 1) * ARCSEC, search_radius=radius,
                                 frame=obs, k1=cfg.distortion_k1, keep=above)
        sol.ok, sol.message, sol.solve_s = r.ok, r.message, r.solve_s
        sol.stars, sol.matched = r.stars, r.matched
        if not r.ok:
            return sol
        sol.ra_deg, sol.dec_deg, sol.roll_deg = math.degrees(r.ra), math.degrees(r.dec), r.roll_deg
        sol.arcsec_per_px, sol.mirrored = r.arcsec_per_px, r.mirrored
        sol.rms_arcsec = r.rms_arcsec if math.isfinite(r.rms_arcsec) else 0.0
        az, el = astro.observed_from_icrs(np.int64(t_mid), site, r.ra, r.dec)
        az, el = float(az), float(el)
        sol.az_deg, sol.el_deg = math.degrees(az), math.degrees(el)
        try:
            self._overlay(sol, r, t_mid)
        except Exception as e:  # noqa: BLE001 - the solve stands without its overlay
            log.warning("widefield: star overlay: %s", e)
        if self.backend.v.get("photometry") == "on" and not self._photometering:
            self._photometering = True
            threading.Thread(target=self.photometry, args=(raw, r, t_mid, exp_s), daemon=True, name="photometry").start()
        if mount is None:
            sol.message = f"{r.message}; centre az {sol.az_deg:.2f}, el {sol.el_deg:.2f} (no mount telemetry)"
            return sol
        daz = (az - baz + math.pi) % (2 * math.pi) - math.pi
        sol.err_xel_arcsec = daz * math.cos(el) / ARCSEC
        sol.err_el_arcsec = (el - bel) / ARCSEC
        sol.message = (f"{r.message}; pointing error {sol.err_xel_arcsec:+.0f}\" x-el, {sol.err_el_arcsec:+.0f}\" el")
        if not arg.use_hint:  # a pointing-model point only when the camera is the mount's
            self._log(sol)
        return sol

    # -- photometry against Gaia (wfphot.py) -----------------------------------------------------
    PHOT_FRAMES = 40       # the session's last frames fitted together (shared colour terms)
    PHOT_SESSION_S = 6 * 3600
    PHOT_G_MAX = 15.0      # Gaia stars fetched: to here for the neighbours' light; measured to 13.5

    def photometry(self, raw: np.ndarray, r: platesolve.Solution, t_mid: int, exp_s: float) -> None:
        """Calibrate a solved frame against Gaia (in the background): measure its stars per
        channel, fit the colour terms with the session's other frames at this gain, and log
        the frame's zero points, limit and sky to <data>/widefield/photometry.jsonl (its stars
        to photometry/<UTC>.npz)."""
        try:
            self._phot_msg = "photometry: measuring"
            self._phot_msg = self._photometry(raw, r, t_mid, exp_s)
        except Exception as e:  # noqa: BLE001 - reported in the status
            log.exception("widefield: photometry")
            self._phot_msg = f"photometry failed: {type(e).__name__}: {e}"
        finally:
            self._photometering = False

    def _photometry(self, raw, r, t_mid, exp_s) -> str:
        be, site = self.backend, self.settings.site
        sig = be.signal(raw)
        if sig is None:
            return "photometry: needs the dark (a master or the dark model)"
        h, w = raw.shape[:2]
        half = 0.5 * math.hypot(w, h) * r.arcsec_per_px * ARCSEC
        from . import astrometry as am
        gaia = am.gaia_cone(math.degrees(r.ra), math.degrees(r.dec), math.degrees(half) * 1.05, self.PHOT_G_MAX,
                            cache_dir=self.data_dir / "gaia", colours=True)
        year = 2000.0 + (t_mid / NS - 946728000) / (365.25 * 86400)
        ra, dec = gaia.at_epoch(year)
        el_of = lambda idx: astro.observed_from_icrs(np.int64(t_mid), site, ra[idx], dec[idx])[1]  # noqa: E731
        bayer = be.bayer if be.bin == 1 else ""  # binned colour frames mix the colours
        mm = wfphot.calibrate_frame(sig, bayer, r, gaia, year, exp_s, raw=raw, full_scale=be.full_scale(), el_of=el_of)
        gain = float(be.v["gain"])
        fid = time.strftime("%Y%m%dT%H%M%S", time.gmtime(t_mid / NS))
        now = time.time()
        self._phot = [p for p in self._phot if p[2] == gain and now - p[3] < self.PHOT_SESSION_S][-(self.PHOT_FRAMES - 1):]
        self._phot.append((fid, mm, gain, now))
        cal = wfphot.fit_session([p[1] for p in self._phot], [p[0] for p in self._phot])
        if not cal.channels:
            return f"photometry: too few Gaia stars measured ({len(mm.g)} in the frame)"
        lim = wfphot.limits(cal, mm, r.arcsec_per_px, fid)
        best = "G" if "G" in lim else next(iter(lim), None)
        row = {"t": fid, "exp_s": exp_s, "gain": gain, "bin": be.bin, "flat": (be.flat() or (None, None, Path("")))[2].name or None,
               "fwhm_px": round(mm.fwhm_px, 2), "radius_px": round(mm.radius_px, 2), "airmass": round(cal.airmass[fid], 3),
               "frames": len(self._phot), "channels": {
                   c: {"zp": round(f.zp[fid], 4), "zp_err": round(f.zp_err[fid], 4), "rms": round(f.rms, 4), "n": f.n,
                       "colour": [round(v, 4) for v in f.colour], "colour_range": [round(v, 2) for v in f.col_range],
                       **({k: round(v, 2) for k, v in lim[c].items()} if c in lim else {})}
                   for c, f in cal.channels.items() if fid in f.zp}}
        try:
            self.data_dir.mkdir(parents=True, exist_ok=True)
            with open(self.data_dir / "photometry.jsonl", "a") as f:
                f.write(json.dumps(row) + "\n")
            d = self.data_dir / "photometry"
            d.mkdir(exist_ok=True)
            np.savez_compressed(d / f"{fid}.npz", gaia_index=mm.gaia_index, x=mm.x, y=mm.y, g=mm.g, bp_rp=mm.bp_rp,
                                blend=mm.blend, airmass=mm.airmass, exp_s=exp_s, gain=gain, radius_px=mm.radius_px,
                                **{f"flux_{c}": v for c, v in mm.flux.items()}, **{f"err_{c}": v for c, v in mm.err.items()},
                                **{f"sky_{c}": v for c, v in mm.sky.items()})
        except OSError as e:
            log.warning("widefield: photometry log: %s", e)
        tail = (f"; 5σ limit G {lim[best]['limit_g']:.1f}, sky {lim[best]['sky_mag_arcsec2']:.1f} mag/″² ({best})" if best else "")
        return (f"photometry {fid[9:11]}:{fid[11:13]}:{fid[13:15]} UTC: {cal.summary(fid)}{tail}; FWHM {mm.fwhm_px:.1f} px, "
                f"aperture {mm.radius_px:.1f} px; colour terms from {len(self._phot)} frame{'s' if len(self._phot) > 1 else ''}")

    def phot_note(self) -> str:
        return self._phot_msg

    OVERLAY_MAG = 8.0   # the catalogue's limit
    LABEL_MAG = 6.5     # unnamed stars brighter than this get their magnitude as a label

    def _overlay(self, sol: mpb.PlateSolution, r: platesolve.Solution, t_ns: int) -> None:
        """Catalogue stars in the solved frame (sol.overlay), labelled with a name or designation."""
        cat = skycat.stars()
        year = 2000.0 + (t_ns / NS - 946728000) / (365.25 * 86400)
        w, h = sol.width, sol.height
        half = 0.5 * math.hypot(w, h) * r.arcsec_per_px * ARCSEC
        idx = cat.cone(r.ra, r.dec, half * 1.05, mag_max=self.OVERLAY_MAG, year=year)
        ra, dec = cat.at_epoch(year)
        xy, front = platesolve.sky_to_pixels(r, ra[idx], dec[idx], w, h)
        for k, (x, y), ok in zip(idx, xy, front):
            if not ok or not (-5 <= x <= w + 4 and -5 <= y <= h + 4):
                continue
            m = float(cat.mag[k])
            nm = cat.names.get(int(k)) or ["", ""]
            label = nm[0] or nm[1] or (f"{m:.1f}" if m < self.LABEL_MAG else "")
            sol.overlay.add(x=float(x), y=float(y), mag=m, label=label)

    def _log(self, sol) -> None:
        """Every solve is a candidate pointing point (design: keep learning)."""
        try:
            self.data_dir.mkdir(parents=True, exist_ok=True)
            from google.protobuf import json_format

            row = json_format.MessageToDict(sol, preserving_proto_field_name=True)
            with open(self.data_dir / "solves.jsonl", "a") as f:
                f.write(json.dumps(row) + "\n")
        except OSError as e:
            log.warning("widefield: solve log: %s", e)

    # -- status -------------------------------------------------------------------------------
    def status(self) -> mpb.CameraStatus:
        st = super().status()
        cfg = self.cfg
        st.fov_w_deg, st.fov_h_deg = cfg.fov_deg
        st.arcsec_per_px = cfg.arcsec_per_px
        with self._lock:
            if self._solution is not None:
                st.solution.CopyFrom(self._solution)
            st.solving = self._solving
        try:
            st.dark_active, st.dark_note = self.backend.dark_status()
        except Exception:  # noqa: BLE001 - status must not fail
            pass
        return st


def data_path(cfg: WidefieldSettings) -> Path:
    return Path(cfg.data_dir).expanduser() / "widefield"

# SPDX-License-Identifier: GPL-3.0-or-later
"""Camera service for a stills camera over USB (the Nikon D500), via libgphoto2.

`mount-svc dslr` serves one camera on Zenoh (camera.proto; keys camera/<id>/status, frame, cmd):
settings (ISO, shutter speed, image quality), capture (the camera's shutter speed, or bulb
timed here), live view, and a stretched JPEG preview of each capture with a histogram. Files
go to the camera's card, the Pi (data_dir/<date>/), or both; each capture saved on the Pi gets
a JSON sidecar with the times, settings and what the mount was tracking. Video cameras (the
ZWO, zwo.py) also record SER video on the Pi (the record command), with a sidecar likewise.

One thread owns the camera (libgphoto2 is not thread-safe): commands are queued to it, and it
polls live view frames while nothing else is happening.

Backends: GphotoBackend (python-gphoto2: pip install 'maxmount-svc[dslr]') and SimBackend, a
synthetic star field for development and tests (--sim).

Real-time note: downloads allocate large buffers; on the Pi, freeing memory can disturb the
real-time core (see deploy/README.md). Keep raw files on the card (save_to card) while
tracking, and download afterwards.
"""
from __future__ import annotations

import io
import json
import logging
import math
import queue
import re
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .proto import mpb

log = logging.getLogger(__name__)
NS = 1_000_000_000
SETTINGS = ("iso", "shutterspeed", "imagequality")
LABELS = {"iso": "ISO", "shutterspeed": "Shutter", "imagequality": "Quality", "capturetarget": "Capture to"}


class CameraError(RuntimeError):
    pass


# -- image helpers -----------------------------------------------------------------------------
def _pil():
    try:
        from PIL import Image
    except ImportError as e:  # pragma: no cover - a dependency of maxmount-svc
        raise CameraError("Pillow is needed for previews (pip install pillow)") from e
    return Image


SCALES = ("zscale", "asinh", "minmax", "linear")


def zscale(a: np.ndarray, nsamples: int = 1000, contrast: float = 0.25, max_reject: float = 0.5,
           min_npixels: int = 5, krej: float = 2.5, max_iterations: int = 5) -> tuple[float, float]:
    """IRAF's zscale (as in astropy's ZScaleInterval and JS9/DS9): a line fitted to the sorted
    sample of pixel values, with outliers rejected, its slope divided by contrast, around the
    median. Shows the background and faint stars; bright stars saturate."""
    v = np.asarray(a, dtype=np.float64).ravel()
    v = v[np.isfinite(v)]
    if v.size == 0:
        return 0.0, 1.0
    stride = int(max(1.0, v.size / nsamples))
    samples = np.sort(v[::stride][:nsamples])
    npix = samples.size
    vmin, vmax = float(samples[0]), float(samples[-1])
    x = np.arange(npix)
    good, last = npix, npix + 1
    bad = np.zeros(npix, bool)
    minpix = max(min_npixels, int(npix * max_reject))
    kernel = np.ones(max(1, int(npix * 0.01)))
    fit = None
    for _ in range(max_iterations):
        if good >= last or good < minpix:
            break
        fit = np.polyfit(x[~bad], samples[~bad], 1)
        flat = samples - np.polyval(fit, x)
        thr = krej * float(flat[~bad].std())
        bad |= (flat < -thr) | (flat > thr)
        bad = np.convolve(bad, kernel, mode="same") > 0
        last, good = good, int((~bad).sum())
    if fit is not None and good >= minpix:
        slope = fit[0] / contrast if contrast > 0 else fit[0]
        centre = (npix - 1) // 2
        med = float(np.median(samples))
        vmin = max(vmin, med - (centre - 1) * slope)
        vmax = min(vmax, med + (npix - centre) * slope)
    return float(vmin), float(vmax)


def scale_limits(lum: np.ndarray, scale: str, full: float) -> tuple[float, float]:
    """The values shown as black and white for a preview scale (SCALES). A frame with no range
    to speak of (three values or fewer, e.g. a dark at 8 bits) is shown mid-grey, not black or
    white."""
    if scale == "zscale":
        lo, hi = zscale(lum)
    elif scale == "minmax":
        lo, hi = float(lum.min()), float(lum.max())
    elif scale == "asinh":
        lo, hi = (float(v) for v in np.percentile(lum, (0.5, 99.9)))
    else:
        lo, hi = 0.0, float(full)
    sample = lum.ravel()[:: max(1, lum.size // 20000)]
    if hi - lo < full * 1e-6 or hi <= lo or (scale != "linear" and np.unique(sample).size <= 3):
        c = float(np.median(lum))
        half = max(full / 512, 0.5)
        lo, hi = c - half, c + half
    return lo, hi


def frame_from_jpeg(jpeg: bytes, kind: str, stretch, max_px: int = 1600) -> mpb.CameraFrame:
    """A frame from a camera's JPEG: downscaled to max_px on decode, then frame_from_array."""
    Image = _pil()
    im = Image.open(io.BytesIO(jpeg))
    im.draft("RGB", (max_px, max_px))  # fast JPEG downscale on decode
    im = im.convert("RGB")
    if max(im.size) > max_px:
        im.thumbnail((max_px, max_px))
    return frame_from_array(np.asarray(im), kind, stretch)


def frame_from_array(a: np.ndarray, kind: str, stretch, max_px: int = 1600, full_scale: float | None = None) -> mpb.CameraFrame:
    """Statistics and a JPEG preview of an image (H x W mono or H x W x 3 RGB; 8 or 16 bit).
    Statistics are on luminance scaled to 0-255 (histogram: 64 bins); saturated = within 2 %
    of full scale (255 or 65535 unless given). stretch: a scale (SCALES; True: zscale, False:
    linear): zscale, linear between IRAF's zscale limits; asinh, asinh between the 0.5th and
    99.9th percentiles; minmax, linear from the minimum to the maximum; linear, 0 to full
    scale. The browser applies colour maps, contrast and bias to the JPEG."""
    scale = ("zscale" if stretch else "linear") if isinstance(stretch, bool) else (stretch if stretch in SCALES else "zscale")
    Image = _pil()
    full = full_scale or (65535.0 if a.dtype == np.uint16 else 255.0)
    if max(a.shape[:2]) > max_px:  # decimate large frames (cheap and good enough for a preview)
        k = int(math.ceil(max(a.shape[:2]) / max_px))
        a = a[::k, ::k]
    lum = a.mean(axis=-1) if a.ndim == 3 else a
    lum8 = np.clip(lum.astype(np.float32) * (255.0 / full), 0, 255)
    hist = np.bincount(lum8.astype(np.uint8).ravel() >> 2, minlength=64)
    lo, hi = scale_limits(lum, scale, full)
    f = mpb.CameraFrame(t_ns=time.time_ns(), kind=kind, width=a.shape[1], height=a.shape[0], stretched=scale != "linear",
                        median=float(np.median(lum8)), p99=float(np.percentile(lum8, 99)),
                        saturated_frac=float(np.mean(lum >= 0.98 * full)), scale=scale, lo=lo, hi=hi,
                        data_min=float(lum.min()), data_max=float(lum.max()), color=a.ndim == 3)
    f.histogram.extend(int(x) for x in hist)
    x = np.clip((a.astype(np.float32) - lo) / (hi - lo), 0, 1)
    if scale == "asinh":
        k = 8.0
        x = np.arcsinh(k * x) / math.asinh(k)
    im = Image.fromarray((x * 255 + 0.5).astype(np.uint8))
    out = io.BytesIO()
    im.save(out, "JPEG", quality=85)
    f.jpeg = out.getvalue()
    return f


# -- backends -----------------------------------------------------------------------------------
@dataclass
class Shot:
    files: list[tuple[str, bytes | None]] = field(default_factory=list)  # (name, data or None if left on the card)
    preview_jpeg: bytes | None = None
    card_paths: list[str] = field(default_factory=list)
    preview_array: np.ndarray | None = None  # video cameras: the frame itself
    full_scale: float | None = None
    gain: float = 0.0
    bit_depth: int = 0
    note: str = ""
    t_ns: int = 0  # the frame's mid-exposure time, when known (its preview carries it as t_ns)


class SimBackend:
    """A synthetic camera: a fixed star field with noise that scales with ISO and exposure.
    Exposures really take their time, scaled by time_scale (tests use a small one)."""

    simulated = True
    SHUTTERS = ["1/4000", "1/1000", "1/250", "1/60", "1/15", "1/4", "1", "2", "5", "10", "30", "Bulb"]
    ISOS = ["100", "200", "400", "800", "1600", "3200", "6400", "12800"]
    QUALITY = ["JPEG Basic", "NEF (Raw)", "NEF+Basic"]

    def __init__(self, time_scale: float = 1.0, seed: int = 3):
        self.time_scale = time_scale
        self.values = {"iso": "1600", "shutterspeed": "2", "imagequality": "NEF+Basic", "capturetarget": "Memory card"}
        rng = np.random.default_rng(seed)
        self._stars = (rng.uniform(0, 1, (120, 2)), 10 ** rng.uniform(0, 2.5, 120))
        self._n = 0
        self._bulb_end = None

    def open(self) -> str:
        return "Nikon D500 (simulated)"

    def close(self) -> None:
        pass

    def battery(self) -> int:
        return 87

    def settings(self) -> list[dict]:
        ch = {"iso": self.ISOS, "shutterspeed": self.SHUTTERS, "imagequality": self.QUALITY,
              "capturetarget": ["Internal RAM", "Memory card"]}
        return [{"name": n, "value": self.values[n], "choices": ch[n]} for n in (*SETTINGS, "capturetarget")]

    def set(self, name: str, value: str) -> None:
        choices = {d["name"]: d["choices"] for d in self.settings()}
        if name not in choices or value not in choices[name]:
            raise CameraError(f"{name}: '{value}' not offered")
        self.values[name] = value

    bulb_supported = True

    def _image(self, w: int, h: int, exposure_s: float, jitter: float = 0.0) -> bytes:
        Image = _pil()
        gain = float(self.values["iso"]) / 1600 * max(exposure_s, 1e-3)
        y, x = np.mgrid[0:h, 0:w].astype(np.float32)
        img = np.full((h, w), 12.0 + 6 * gain, np.float32)
        (pos, flux) = self._stars
        sigma = 1.6 * w / 1000
        for (u, v), fl in zip(pos, flux):
            cx, cy = u * w + jitter, v * h + jitter
            if 0 <= cx < w and 0 <= cy < h:
                x0, x1, y0, y1 = int(max(0, cx - 8 * sigma)), int(min(w, cx + 8 * sigma)), int(max(0, cy - 8 * sigma)), int(min(h, cy + 8 * sigma))
                img[y0:y1, x0:x1] += fl * gain * np.exp(-((x[y0:y1, x0:x1] - cx) ** 2 + (y[y0:y1, x0:x1] - cy) ** 2) / (2 * sigma**2))
        img += np.random.default_rng(self._n).normal(0, 2 + 2 * math.sqrt(float(self.values["iso"]) / 400), img.shape)
        rgb = np.repeat(np.clip(img, 0, 255).astype(np.uint8)[..., None], 3, axis=-1)
        out = io.BytesIO()
        Image.fromarray(rgb).save(out, "JPEG", quality=90)
        return out.getvalue()

    def preview(self) -> bytes:
        self._n += 1
        return self._image(640, 424, 0.5, jitter=(self._n % 10) * 0.3)

    def _exposure_s(self) -> float:
        s = self.values["shutterspeed"]
        return eval_shutter(s)

    def capture(self, bulb_s: float, abort: threading.Event, download_raw: bool) -> Shot:
        t = bulb_s if bulb_s > 0 else self._exposure_s()
        if abort.wait(t * self.time_scale) and bulb_s > 0:
            t = t * 0.5  # aborted early: shorter exposure
        self._n += 1
        jpg = self._image(1800, 1200, t)
        name = f"DSC_{self._n:04d}"
        q = self.values["imagequality"]
        shot = Shot(preview_jpeg=jpg)
        if "Basic" in q or "JPEG" in q:
            shot.files.append((name + ".JPG", jpg))
        if "NEF" in q:
            shot.files.append((name + ".NEF", b"NEF-SIM" + jpg if download_raw else None))
        if self.values["capturetarget"] == "Memory card":
            shot.card_paths = [f"/store_00010001/DCIM/100D500/{n}" for n, _d in shot.files]
        return shot


def eval_shutter(s: str) -> float:
    """'1/250' -> 0.004, '2' -> 2, '30"' -> 30; 0 if not a time (e.g. 'Bulb')."""
    s = s.strip().rstrip('"s')
    m = re.fullmatch(r"(\d+(?:\.\d+)?)/(\d+(?:\.\d+)?)", s)
    if m:
        return float(m.group(1)) / float(m.group(2))
    try:
        return float(s)
    except ValueError:
        return 0.0


class GphotoBackend:
    """A real camera through python-gphoto2 (libgphoto2's PTP driver for Nikon)."""

    simulated = False
    NAMES = {  # config names to try, in order
        "iso": ("iso", "isospeed"),
        "shutterspeed": ("shutterspeed", "shutterspeed2"),
        "imagequality": ("imagequality", "imageformat"),
        "capturetarget": ("capturetarget",),
        "battery": ("batterylevel",),
        "bulb": ("bulb",),
        "viewfinder": ("viewfinder",),
    }

    def __init__(self):
        try:
            import gphoto2 as gp
        except ImportError as e:
            raise CameraError("python-gphoto2 is not installed: pip install 'maxmount-svc[dslr]'") from e
        self.gp = gp
        self.cam = None
        self.bulb_supported = False

    def open(self) -> str:
        gp = self.gp
        cam = gp.Camera()
        try:
            cam.init()
        except gp.GPhoto2Error as e:
            raise CameraError(f"no camera found over USB ({e})") from None
        self.cam = cam
        self.bulb_supported = self._widget("bulb") is not None
        try:
            return cam.get_abilities().model
        except gp.GPhoto2Error:
            return "camera"

    def close(self) -> None:
        if self.cam is not None:
            try:
                self.cam.exit()
            except self.gp.GPhoto2Error:
                pass
            self.cam = None

    def _widget(self, key: str):
        cfg = self.cam.get_config()
        for n in self.NAMES.get(key, (key,)):
            try:
                return cfg, cfg.get_child_by_name(n)
            except self.gp.GPhoto2Error:
                continue
        return None

    def battery(self) -> int:
        w = self._widget("battery")
        if w is None:
            return -1
        m = re.search(r"\d+", str(w[1].get_value()))
        return int(m.group()) if m else -1

    def settings(self):
        out = []
        for key in (*SETTINGS, "capturetarget"):
            w = self._widget(key)
            if w is None:
                continue
            wd = w[1]
            try:
                choices = [wd.get_choice(i) for i in range(wd.count_choices())]
            except self.gp.GPhoto2Error:
                choices = []
            out.append({"name": key, "value": str(wd.get_value()), "choices": choices, "read_only": bool(wd.get_readonly())})
        return out

    def set(self, name: str, value: str) -> None:
        w = self._widget(name)
        if w is None:
            raise CameraError(f"the camera has no '{name}' setting")
        cfg, wd = w
        try:
            if wd.get_type() == self.gp.GP_WIDGET_TOGGLE:  # bulb, viewfinder: 0/1
                value = int(value)
            wd.set_value(value)
            self.cam.set_config(cfg)
        except self.gp.GPhoto2Error as e:
            raise CameraError(f"{name} = {value}: {e}") from None

    def preview(self) -> bytes:
        cf = self.cam.capture_preview()
        return bytes(cf.get_data_and_size())

    def end_liveview(self) -> None:
        w = self._widget("viewfinder")
        if w is not None:
            try:
                w[1].set_value(0)
                self.cam.set_config(w[0])
            except self.gp.GPhoto2Error:
                pass

    def _collect(self, first, timeout_s: float):
        """The files a capture produced (RAW+JPEG gives two): the first path, then any
        FILE_ADDED events until CAPTURE_COMPLETE or the timeout."""
        gp = self.gp
        paths = [first] if first is not None else []
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            ev, data = self.cam.wait_for_event(500)
            if ev == gp.GP_EVENT_FILE_ADDED:
                paths.append(data)
            elif ev == gp.GP_EVENT_CAPTURE_COMPLETE and paths:
                break
            elif ev == gp.GP_EVENT_TIMEOUT and paths:
                break
        return paths

    def capture(self, bulb_s: float, abort: threading.Event, download_raw: bool) -> Shot:
        gp = self.gp
        if bulb_s > 0:
            if not self.bulb_supported:
                raise CameraError("this camera does not offer bulb control over USB")
            shutters = {d["name"]: d["choices"] for d in self.settings()}.get("shutterspeed", [])
            bulb = next((c for c in shutters if "bulb" in c.lower()), None)
            if bulb:
                self.set("shutterspeed", bulb)
            self.set("bulb", "1")
            abort.wait(bulb_s)
            self.set("bulb", "0")
            paths = self._collect(None, 30)
        else:
            first = self.cam.capture(gp.GP_CAPTURE_IMAGE)
            paths = self._collect(first, 5)
        shot = Shot()
        to_card = "card" in {d["name"]: d["value"] for d in self.settings()}.get("capturetarget", "").lower()
        for p in paths:
            name = p.name
            is_jpeg = name.lower().endswith((".jpg", ".jpeg"))
            if is_jpeg or download_raw or not to_card:
                data = bytes(self.cam.file_get(p.folder, name, gp.GP_FILE_TYPE_NORMAL).get_data_and_size())
                if not to_card:
                    try:
                        self.cam.file_delete(p.folder, name)  # free the camera's RAM
                    except gp.GPhoto2Error:
                        pass
            else:
                data = None
            shot.files.append((name, data))
            if to_card:
                shot.card_paths.append(f"{p.folder}/{name}")
            if is_jpeg and data:
                shot.preview_jpeg = data
        if shot.preview_jpeg is None and paths:
            # No JPEG (raw only): the camera's thumbnail of the first file.
            try:
                shot.preview_jpeg = bytes(self.cam.file_get(paths[0].folder, paths[0].name, gp.GP_FILE_TYPE_PREVIEW).get_data_and_size())
            except gp.GPhoto2Error:
                pass
        return shot


# -- the service ----------------------------------------------------------------------------------
class CameraService:
    def __init__(self, client, backend, camera_id: str = "dslr", data_dir: str | Path = "~/maxmount-data",
                 liveview_fps: float = 8.0, wheel_id: str | None = None, vsx_lookup: bool = False):
        self.client = client
        self.vsx_lookup = vsx_lookup  # name spectrum integrations as VSX does (vsx.py; needs the internet)
        self.wheel_id = wheel_id      # filterwheel/<id>: a grating in the beam switches on spectrum mode
        self._filter = ""
        self._wheel_key = None
        self._wheel_slots: list = []      # the wheel's slots, from its status
        self._saving: dict | None = None  # Save spectrum: the stack being collected
        self._integ: dict | None = None   # a spectrum integration's running sum (object / standard)
        self._integ_rec = None
        self.backend = backend
        self.id = camera_id
        self.data_dir = Path(data_dir).expanduser() / camera_id
        self.liveview_fps = liveview_fps
        # Where captures can go: a DSLR has a card; a video camera saves on the Pi only.
        self.storage = tuple(getattr(backend, "storage", ("card", "pi", "both")))
        self._q: queue.Queue = queue.Queue()
        self._abort = threading.Event()
        self._closing = threading.Event()
        self._lock = threading.Lock()
        # Guarded by _lock.
        self._connected = False
        self._model = ""
        self._state = "disconnected"
        self._message = "starting"
        self._battery = -1
        self._settings: list = []
        self._liveview = False
        self._captures = 0
        self._exposure_s = 0.0
        self._exposure_end = 0
        self._save_to = self.storage[0]
        self._stretch = True
        self._scale = "zscale"
        self._last_shot = None  # (preview array, preview JPEG, full scale, frame fields) of the last capture
        self._svc_status = None
        self._threads: list[threading.Thread] = []
        self._decls = []

    def key(self, s: str) -> str:
        return self.client.key(f"camera/{self.id}/{s}")

    def start(self) -> None:
        s = self.client.session
        self._status_pub = s.declare_publisher(self.key("status"))
        self._frame_pub = s.declare_publisher(self.key("frame"))
        self._centroid_pub = s.declare_publisher(self.key("centroid"))
        self._spectrum_pub = s.declare_publisher(self.key("spectrum"))
        if hasattr(self.backend, "on_measure"):
            self.backend.on_measure = self._on_measure
        if hasattr(self.backend, "on_spectrum"):
            self.backend.on_spectrum = self._on_spectrum
        self._decls = [s.declare_queryable(self.key("cmd"), self._on_cmd), self._status_pub, self._frame_pub, self._centroid_pub,
                       self._spectrum_pub, s.declare_subscriber(self.client.key("svc/status"), self._on_svc_status)]
        if self.wheel_id:
            self._decls.append(s.declare_subscriber(self.client.key(f"filterwheel/{self.wheel_id}/status"), self._on_wheel))
            # The focuser on the same optics: flats record its position (their dust donuts move with focus).
            self._decls.append(s.declare_subscriber(self.client.key(f"focuser/{self.wheel_id}/status"), self._on_focuser))
        for fn in (self._camera_loop, self._status_loop):
            t = threading.Thread(target=fn, daemon=True, name=fn.__name__)
            t.start()
            self._threads.append(t)

    def close(self) -> None:
        self._closing.set()
        self._abort.set()
        for t in self._threads:
            t.join(timeout=10)
        for d in self._decls:
            try:
                d.undeclare()
            except Exception:  # noqa: BLE001
                pass

    # -- Zenoh --------------------------------------------------------------------------------
    def _on_svc_status(self, sample) -> None:
        st = mpb.ServiceStatus()
        try:
            st.ParseFromString(sample.payload.to_bytes())
        except Exception:  # noqa: BLE001
            return
        with self._lock:
            self._svc_status = st

    def _on_wheel(self, sample) -> None:
        """The filter wheel moved: a grating in the beam switches the backend to spectrum mode."""
        st = mpb.FilterWheelStatus()
        try:
            st.ParseFromString(sample.payload.to_bytes())
        except Exception:  # noqa: BLE001
            return
        if st.position < 0 or st.position >= len(st.slots):
            return
        slot = st.slots[st.position]
        self._wheel_slots = [(s.name, s.kind) for s in st.slots]
        key = (slot.name, slot.kind, slot.grating.SerializeToString())
        if key == self._wheel_key:
            return
        self._wheel_key = key
        with self._lock:
            self._filter = slot.name
        if hasattr(self.backend, "set_filter"):
            self.backend.set_filter(slot.name, slot.kind)
        if hasattr(self.backend, "set_spectro"):
            from . import slitless
            from .filterwheel import grating_dict

            g = (slitless.Grating.from_slot(grating_dict(slot.grating), float(getattr(self.backend, "pixel_um", 3.76)))
                 if slot.kind == "grating" else None)
            self.backend.set_spectro(g, slot.name)
            self._set(message=f"{slot.name} in the beam: spectrum mode" if g else f"{slot.name} in the beam")

    def _on_focuser(self, sample) -> None:
        st = mpb.FocuserStatus()
        try:
            st.ParseFromString(sample.payload.to_bytes())
        except Exception:  # noqa: BLE001
            return
        if hasattr(self.backend, "focus_position"):
            self.backend.focus_position = int(st.position) if st.connected else None

    def wheel_slots(self) -> list[tuple[str, str]]:
        """The filter wheel's slots, (name, kind), from its status ([] until it has reported)."""
        return list(self._wheel_slots)

    def wheel_to(self, target: str, timeout_s: float = 60.0) -> tuple[bool, str, str]:
        """Turn the filter wheel to a slot (by kind, e.g. "dark", or by name) and wait until its
        status says it is there: (ok, message, the slot that was in the beam before)."""
        if not self.wheel_id:
            return False, "no filter wheel", ""
        with self._lock:
            before = self._filter
        name = next((n for n, k in self._wheel_slots if k == target), None) or next((n for n, _k in self._wheel_slots if n == target), None)
        if name is None:
            return False, f"the wheel has no '{target}' slot", before
        if before == name:
            return True, "", before
        out = self.client.query(f"filterwheel/{self.wheel_id}/cmd", mpb.FilterWheelCommand(slot_name=name).SerializeToString(), timeout=30)
        if out is None:
            return False, "no reply from the filter wheel service", before
        rep = mpb.FilterWheelReply()
        rep.ParseFromString(out)
        if not rep.ok:
            return False, rep.message, before
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            with self._lock:
                if self._filter == name:
                    return True, "", before
            time.sleep(0.2)
        return False, f"the wheel did not reach {name} in {timeout_s:.0f} s", before

    def _on_spectrum(self, d: dict) -> None:
        """A stacked spectrum from the backend's video thread -> camera/<id>/spectrum; also
        collected while saving."""
        with self._lock:
            svc, saving, integ = self._svc_status, self._saving, self._integ
        if integ is not None:
            import numpy as np

            n = int(d["frames"])
            if integ["flux"] is None or len(integ["flux"]) != len(d["flux"]):
                integ.update(flux=np.zeros(len(d["flux"])), sky=np.zeros(len(d["sky"])), n=0)
            integ["flux"] += np.nan_to_num(np.asarray(d["flux"], float)) * n
            integ["sky"] += np.asarray(d["sky"], float) * n
            integ["n"] += n
            tot = integ["n"]
            d = {**d, "flux": integ["flux"] / tot, "sky": integ["sky"] / tot,
                 "snr": float(d["snr"]) * math.sqrt(tot / max(n, 1))}
        sp = mpb.CameraSpectrum(t_ns=int(d["t_ns"]), camera_id=self.id, grating=d["grating"], frames=int(d["frames"]),
                                exposure_s=float(d["exposure_s"]), zero_x=float(d["zero_x"]), zero_y=float(d["zero_y"]),
                                angle_deg=float(d["angle_deg"]), cross_sigma_px=float(d["cross_sigma_px"]),
                                focus_nm=float(d["focus_nm"]), snr=float(d["snr"]),
                                target=svc.target_name if svc is not None else "")
        if integ is not None:
            sp.integrating, sp.total_frames = True, int(integ["n"])
            sp.total_s, sp.session = float(integ["n"] * d["exposure_s"]), str(integ["dir"])
        sp.wavelength_nm.extend(float(v) for v in d["wl_nm"])
        sp.flux.extend(float(v) for v in d["flux"])
        sp.sky.extend(float(v) for v in d["sky"])
        if saving is not None:
            import numpy as np

            n = int(d["frames"])
            if saving["flux"] is None or len(saving["flux"]) != len(d["flux"]):
                saving.update(flux=np.zeros(len(d["flux"])), sky=np.zeros(len(d["sky"])), wl=np.asarray(d["wl_nm"]), n=0, t0=d["t_ns"])
            saving["flux"] += np.nan_to_num(np.asarray(d["flux"], float)) * n
            saving["sky"] += np.asarray(d["sky"], float) * n
            saving["n"] += n
            saving["t1"] = d["t_ns"]
            if time.monotonic() >= saving["end"]:
                with self._lock:
                    self._saving = None
                sp.saved = self._write_spectrum(saving, d, svc)
                self._set(message=f"spectrum saved: {Path(sp.saved).name} ({saving['n']} frames)")
        try:
            self._spectrum_pub.put(sp.SerializeToString())
        except Exception:  # noqa: BLE001
            pass

    def _spec_integrate(self, a) -> tuple[bool, str]:
        """Start or stop recording a spectrum integration (specrec.py)."""
        b = self.backend
        if not hasattr(b, "start_spec"):
            return False, "this camera cannot record spectra"
        if not a.on:
            rec = b.stop_spec("stopped")
            if rec is None:
                return False, "no integration running"
            with self._lock:
                self._integ = None
            return True, f"{rec.kind} integration stopped: {rec.frames} frames in {rec.dir.name}"
        kind = a.kind or "object"
        with self._lock:
            svc, filt = self._svc_status, self._filter
            liveview = self._liveview
        target = a.name or (svc.target_name if svc is not None else "") or ""
        if kind in ("object", "standard") and not target:
            return False, "name the object (or track it with the mount)"
        given, vinfo = target, {"status": "not checked"}
        if kind in ("object", "standard") and self.vsx_lookup:
            from . import vsx

            vinfo = vsx.resolve_target(target, svc)
            if vinfo.get("status") == "found":
                target = vinfo["name"]
        meta = {"target": target, "target_given": given, "vsx": vinfo, "filter": filt, "camera_id": self.id}
        if svc is not None:
            if svc.target_name:  # where the mount points (airmass, RA/Dec in the reduced FITS)
                meta["mount"] = {"target": svc.target_name, "kind": svc.target_kind, "az_deg": svc.target_az_deg,
                                 "el_deg": svc.target_el_deg, "t_ns": svc.t_ns}
            if svc.site_lat_deg or svc.site_lon_deg:
                meta["site"] = {"lat_deg": svc.site_lat_deg, "lon_deg": svc.site_lon_deg, "height_m": svc.site_height_m}
        # The camera thread owns the camera (darks switch the ROI).
        done, result = threading.Event(), {}
        self._q.put(("spec_start", (kind, meta, a.max_s, a.max_frames), done, result))
        if not done.wait(20):
            return False, "camera busy"
        if not result.get("ok"):
            return False, result.get("message", "failed")
        rec = result["rec"]
        if not liveview:
            self._set(liveview=True, state="liveview")
        with self._lock:
            self._integ = {"flux": None, "sky": None, "n": 0, "dir": rec.dir} if kind in ("object", "standard") else None
            self._integ_rec = rec
        limits = [f"{a.max_s:g} s" if a.max_s else "", f"{a.max_frames} frames" if a.max_frames else ""]
        msg = f"{kind} integration: recording to {rec.dir.name} ({' or '.join(x for x in limits if x) or 'until stopped'})"
        if kind in ("object", "standard"):
            st = vinfo.get("status")
            msg += (f"; VSX name {target}" + (f" (for {given})" if given != target else "") if st == "found" else
                    f"; '{given}' not found in VSX: AVSpec needs a VSX name" if st == "not found" else
                    "; VSX not reachable: the name is checked again when reducing" if st == "offline" else "")
        self._set(message=msg)
        return True, msg

    def _spec_housekeeping(self) -> None:
        """Camera thread: an integration that ended by itself (its length, or darks done):
        the ROI back, the mount's end position into the session, the live sum dropped."""
        rec = self._integ_rec
        if rec is None or rec.active:
            return
        if not rec.wait(0):
            return
        with self._lock:
            self._integ_rec, self._integ, svc = None, None, self._svc_status
        if hasattr(self.backend, "spec_cleanup"):
            self.backend.spec_cleanup()
        try:
            p = rec.dir / "session.json"
            d = json.loads(p.read_text())
            if svc is not None and svc.target_name:
                d["mount_end"] = {"target": svc.target_name, "az_deg": svc.target_az_deg, "el_deg": svc.target_el_deg, "t_ns": svc.t_ns}
            p.write_text(json.dumps(d, indent=1))
        except (OSError, ValueError):
            pass
        self._set(message=f"{rec.kind} integration done: {rec.frames} frames ({rec.reason}) in {rec.dir.name}")

    def _write_spectrum(self, sv: dict, d: dict, svc) -> str:
        """The stacked spectrum as CSV (wavelength, flux and sky per frame) with a commented
        header: what, when, where the mount pointed."""
        n = max(sv["n"], 1)
        t0, t1 = sv["t0"], sv.get("t1", sv["t0"])
        day = self.data_dir / time.strftime("%Y%m%d", time.gmtime(t0 / NS))
        day.mkdir(parents=True, exist_ok=True)
        tgt = (svc.target_name if svc is not None else "") or "spectrum"
        safe = "".join(ch if ch.isalnum() or ch in "-_" else "_" for ch in tgt)[:40]
        path = day / f"{time.strftime('%Y%m%dT%H%M%S', time.gmtime(t0 / NS))}_{safe}_{d['grating']}.csv"
        hdr = [f"# maxmount slitless spectrum ({d['grating']}), camera {self._model}",
               f"# target: {tgt}" + (f" (az {svc.target_az_deg:.2f}, el {svc.target_el_deg:.2f} deg)" if svc is not None and svc.target_name else ""),
               f"# utc_start_ns: {t0}  utc_end_ns: {t1}  frames: {n}  exposure_s: {d['exposure_s']}",
               f"# dispersion angle_deg: {d['angle_deg']:.2f}  cross_sigma_px: {d['cross_sigma_px']:.2f}",
               "# flux: sky-subtracted ADU per frame summed across the spectrum; sky: ADU per pixel per frame",
               "wavelength_nm,flux,sky"]
        rows = [f"{w:.2f},{f / n:.3f},{k / n:.3f}" for w, f, k in zip(sv["wl"], sv["flux"], sv["sky"])]
        path.write_text("\n".join(hdr + rows) + "\n")
        return str(path)

    def _on_cmd(self, query) -> None:
        cmd = mpb.CameraCommand()
        rep = mpb.CameraReply()
        try:
            cmd.ParseFromString(query.payload.to_bytes() if query.payload is not None else b"")
            if cmd.WhichOneof("command") == "focus_measure":
                rep = self._focus_measure(cmd.focus_measure)
            else:
                rep.ok, rep.message = self.handle(cmd)
        except Exception as e:  # noqa: BLE001 - always answer
            rep.ok, rep.message = False, f"{type(e).__name__}: {e}"
        query.reply(self.key("cmd"), rep.SerializeToString())

    def _focus_measure(self, fm) -> mpb.CameraReply:
        b = self.backend
        if not hasattr(b, "focus_measure"):
            return mpb.CameraReply(ok=False, message="this camera cannot measure focus")
        if not self._connected:
            return mpb.CameraReply(ok=False, message=f"camera not connected ({self._message})")
        if not self._liveview:
            b.set_liveview(True)
            self._set(liveview=True, state="liveview")
        try:
            if fm.mode == "donut":
                r = b.focus_measure("donut", 0.0, fm.frames or 4, donut_radius_px=fm.donut_radius_px or 20.0)
            else:
                r = b.focus_measure(fm.mode or "stars", fm.wavelength_nm, fm.frames or 2)
        except CameraError as e:
            return mpb.CameraReply(ok=False, message=str(e))
        out = mpb.CameraReply(ok=True, message=f"{fm.mode or 'stars'}: {r['metric']:.2f} px" if r["ok"] else "nothing measured")
        out.focus.ok, out.focus.metric, out.focus.stars = bool(r["ok"]), float(r["metric"]), int(r["stars"])
        out.focus.snr, out.focus.frames = float(r["snr"]), int(r["frames"])
        for d in r.get("donuts", []):
            out.focus.donuts.add(x_px=d["x"], y_px=d["y"], radius_px=d["radius"], hole_radius_px=d["hole_radius"],
                                 dx_px=d["dx"], dy_px=d["dy"], ellipticity=d["ellipticity"], angle_deg=d["angle_deg"], snr=d["snr"])
        if "sensor" in r:
            out.focus.sensor_width, out.focus.sensor_height = (int(v) for v in r["sensor"])
            out.focus.pixel_um = float(r["pixel_um"])
        return out

    def handle(self, cmd) -> tuple[bool, str]:
        which = cmd.WhichOneof("command")
        if which == "abort":
            self._abort.set()
            return True, "abort requested"
        if which == "spec_integrate":
            return self._spec_integrate(cmd.spec_integrate)
        if which == "save_spectrum":
            if getattr(self.backend, "spectro", None) is None:
                return False, "no grating in the beam (choose it on the filter wheel)"
            if not self._liveview:
                return False, "start video first"
            secs = cmd.save_spectrum.seconds or 10.0
            with self._lock:
                self._saving = {"end": time.monotonic() + secs, "flux": None, "n": 0}
            self._set(message=f"stacking spectra for {secs:g} s")
            return True, f"stacking spectra for {secs:g} s"
        if which == "save_to":
            if cmd.save_to not in self.storage:
                return False, f"save_to must be {' or '.join(self.storage)}, not '{cmd.save_to}'"
            with self._lock:
                self._save_to = cmd.save_to
        elif which == "stretch":
            with self._lock:
                self._stretch = cmd.stretch
                self._scale = ("zscale" if self._scale == "linear" else self._scale) if cmd.stretch else "linear"
            return True, f"stretch {'on' if cmd.stretch else 'off'}"
        elif which == "scale":
            if cmd.scale not in SCALES:
                return False, f"scale must be one of {', '.join(SCALES)}, not '{cmd.scale}'"
            with self._lock:
                self._scale = cmd.scale
                self._stretch = cmd.scale != "linear"
            threading.Thread(target=self._publish_capture, args=(cmd.scale,), daemon=True).start()
            self._publish_status()
            return True, f"preview scale {cmd.scale}"
        with self._lock:
            connected, state = self._connected, self._state
        if which == "save_to" and not connected:
            return True, f"will save to {cmd.save_to} when the camera connects"
        if not connected:
            return False, f"camera not connected ({self._message})"
        if which == "capture" and state in ("exposing", "downloading"):
            return False, "a capture is already in progress"
        done = threading.Event()
        result = {}
        self._q.put((which, getattr(cmd, which) if which else None, done, result))
        if which == "capture":
            return True, "capture started"  # long: report progress through the status
        if not done.wait(15):
            return False, "camera busy"
        return result.get("ok", False), result.get("message", "")

    # -- camera thread -------------------------------------------------------------------------
    def _set(self, **kw) -> None:
        with self._lock:
            for k, v in kw.items():
                setattr(self, "_" + k, v)
        self._publish_status()

    def _refresh(self) -> None:
        settings = self.backend.settings()
        battery = self.backend.battery()
        with self._lock:
            self._settings, self._battery = settings, battery

    def _apply_save_to(self) -> None:
        """capturetarget follows save_to: card or both -> the memory card; pi -> internal RAM."""
        with self._lock:
            save_to = self._save_to
        want = "card" if save_to in ("card", "both") else "ram"
        cur = next((d for d in self._settings if d["name"] == "capturetarget"), None)
        if cur and want not in cur["value"].lower():
            target = next((c for c in cur["choices"] if want in c.lower()), None)
            if target:
                self.backend.set("capturetarget", target)

    def _camera_loop(self) -> None:
        last_try = 0.0
        while not self._closing.is_set():
            if not self._connected:
                if time.monotonic() - last_try < 5:
                    time.sleep(0.2)
                    continue
                last_try = time.monotonic()
                try:
                    model = self.backend.open()
                    self._refresh()
                    self._set(connected=True, model=model, state="idle", message=f"{model} connected")
                except CameraError as e:
                    self._set(connected=False, state="disconnected", message=str(e))
                continue
            try:
                item = self._q.get(timeout=1 / self.liveview_fps if self._liveview else 0.5)
            except queue.Empty:
                item = None
            try:
                self._spec_housekeeping()
                if item:
                    self._run(*item)
                elif self._liveview:
                    self._publish_frame(self._liveview_frame())
                else:
                    self._refresh()
            except CameraError as e:
                self._set(state="error", message=str(e))
            except Exception as e:  # noqa: BLE001 - usually the camera went away
                log.warning("camera: %s", e)
                try:
                    self.backend.close()
                except Exception:  # noqa: BLE001
                    pass
                self._set(connected=False, liveview=False, state="disconnected", message=f"camera lost: {e}")

    def _run(self, which, arg, done, result) -> None:
        try:
            if which == "set":
                self.backend.set(arg.name, arg.value)
                self._refresh()
                result.update(ok=True, message=f"{LABELS.get(arg.name, arg.name)} {arg.value}")
            elif which == "save_to":
                self._apply_save_to()
                self._refresh()
                result.update(ok=True, message=f"saving to {self._save_to}")
            elif which == "liveview":
                if hasattr(self.backend, "set_liveview"):
                    self.backend.set_liveview(bool(arg))  # a video camera starts or stops streaming
                elif not arg and self._liveview and hasattr(self.backend, "end_liveview"):
                    self.backend.end_liveview()
                self._set(liveview=bool(arg), state="liveview" if arg else "idle")
                result.update(ok=True, message=f"live view {'on' if arg else 'off'}")
            elif which == "capture":
                self._capture(arg.bulb_s)
                result.update(ok=True, message="captured")
            elif which == "record":
                result.update(ok=True, message=self._record(arg))
            elif which == "roi_track":
                result.update(ok=True, message=self._roi_track(arg))
            elif which == "spec_start":
                kind, meta, max_s, max_frames = arg
                rec = self.backend.start_spec(self.data_dir, kind, meta, max_s, max_frames)
                result.update(ok=True, rec=rec)
        except CameraError as e:
            self._set(state="error" if which == "capture" else self._state, message=str(e))
            result.update(ok=False, message=str(e))
        finally:
            done.set()

    def _capture(self, bulb_s: float) -> None:
        self._apply_save_to()
        values = {d["name"]: d["value"] for d in self._settings}
        exposure = bulb_s if bulb_s > 0 else (self.backend.exposure_s() if hasattr(self.backend, "exposure_s")
                                               else eval_shutter(values.get("shutterspeed", "")))
        was_live = self._liveview
        if was_live and hasattr(self.backend, "end_liveview"):
            self.backend.end_liveview()
        self._abort.clear()
        t0 = time.time_ns()
        self._set(state="exposing", exposure_s=exposure, exposure_end=t0 + int(exposure * NS),
                  message=f"exposing {exposure:g} s" if exposure else "exposing")
        with self._lock:
            save_to, svc = self._save_to, self._svc_status
        shot = self.backend.capture(bulb_s, self._abort, download_raw=save_to in ("pi", "both"))
        t1 = time.time_ns()
        self._set(state="downloading", message="downloading")
        saved = []
        if save_to in ("pi", "both"):
            day = self.data_dir / time.strftime("%Y%m%d", time.gmtime(t0 / NS))
            day.mkdir(parents=True, exist_ok=True)
            stem = time.strftime("%Y%m%dT%H%M%S", time.gmtime(t0 / NS))
            for name, data in shot.files:
                if data is None:
                    continue
                p = day / f"{stem}_{name}"
                p.write_bytes(data)
                saved.append(str(p))
            if saved:
                side = {
                    "camera": self._model, "start_utc_ns": t0, "end_utc_ns": t1, "exposure_s": exposure,
                    "bulb": bulb_s > 0, "settings": values, "files": [Path(p).name for p in saved],
                    "card_paths": shot.card_paths,
                    "note": "times are when the USB trigger was sent and the capture returned (tens of ms jitter)",
                }
                if svc is not None and svc.target_name:
                    side["mount"] = {"target": svc.target_name, "kind": svc.target_kind, "state": mpb.ServiceState.Name(svc.state),
                                     "target_az_deg": svc.target_az_deg, "target_el_deg": svc.target_el_deg}
                (day / f"{stem}.json").write_text(json.dumps(side, indent=1))
        files = saved + [f"card:{p}" for p in shot.card_paths]
        with self._lock:
            self._captures += 1
            n = self._captures
            stretch = self._scale
        if shot.preview_array is not None or shot.preview_jpeg:
            meta = {"gain": shot.gain, "bit_depth": shot.bit_depth, "files": files, "exposure_s": exposure,
                    "iso": values.get("iso", ""), "shutter": values.get("shutterspeed", ""), "t_ns": shot.t_ns}
            with self._lock:
                self._last_shot = (shot.preview_array, shot.preview_jpeg, shot.full_scale, meta)
            self._publish_capture(stretch)
        self._refresh()
        where = {"card": "on the card", "pi": "on the Pi", "both": "on the card and the Pi"}[save_to]
        if shot.note:
            where += f" ({shot.note})"
        self._set(state="liveview" if was_live else "idle", exposure_s=0.0, exposure_end=0,
                  message=f"capture {n}: {len(shot.files)} file(s) {where}")

    def _roi_track(self, arg) -> str:
        b = self.backend
        if not hasattr(b, "set_roi_track"):
            raise CameraError("this camera has no ROI tracking")
        pick = None
        if arg.has_pick:
            if not (0 <= arg.pick_x <= 1 and 0 <= arg.pick_y <= 1):
                raise CameraError("pick_x and pick_y are fractions of the ROI (0..1)")
            pick = (arg.pick_x, arg.pick_y)
        if arg.on and not self._liveview:
            b.set_liveview(True)
            self._set(liveview=True, state="liveview")
        b.set_roi_track(arg.on, pick, arg.recenter)
        if arg.on:
            msg = "ROI tracking: acquiring " + ("the object picked" if pick else "the brightest object")
        else:
            msg = "ROI tracking off"
        if arg.recenter:
            msg += "; ROI back to the sensor centre"
        self._set(message=msg)
        return msg

    def _on_measure(self, m: dict) -> None:
        """A tracking measurement from the backend's video thread -> camera/<id>/centroid."""
        c = mpb.CameraCentroid(t_ns=int(m["t_ns"]), camera_id=self.id, state=m["state"], x=m["x"], y=m["y"], dx=m["dx"],
                               dy=m["dy"], bin=int(m["bin"]), flux=m["flux"], snr=m["snr"], vx=m["vx"], vy=m["vy"],
                               pixel_um=m["pixel_um"])
        c.roi.extend(int(v) for v in m["roi"])
        try:
            self._centroid_pub.put(c.SerializeToString())
        except Exception:  # noqa: BLE001
            pass

    def _mount_snapshot(self) -> dict | None:
        with self._lock:
            svc = self._svc_status
        if svc is None or not svc.target_name:
            return None
        return {"target": svc.target_name, "kind": svc.target_kind, "state": mpb.ServiceState.Name(svc.state),
                "target_az_deg": svc.target_az_deg, "target_el_deg": svc.target_el_deg}

    def _record(self, arg) -> str:
        """Start or stop SER recording of the video stream (video cameras)."""
        b = self.backend
        if not getattr(b, "records_video", False):
            raise CameraError("this camera cannot record video")
        if not arg.on:
            rec = b.stop_record("stopped")
            if rec is None:
                return "not recording"
            left = rec.queued
            return f"recording stopped; writing {left} queued frames" if left else "recording stopped"
        if arg.duration_s < 0 or arg.max_frames < 0:
            raise CameraError("duration and frame limit must be >= 0")
        if not self._liveview:
            b.set_liveview(True)
            self._set(liveview=True, state="liveview")
        t0 = time.time_ns()
        day = self.data_dir / time.strftime("%Y%m%d", time.gmtime(t0 / NS))
        stem = time.strftime("%Y%m%dT%H%M%S", time.gmtime(t0 / NS))
        values = {d["name"]: d["value"] for d in self._settings}
        side = {"camera": self._model, "start_utc_ns": t0, "settings": values, "duration_limit_s": arg.duration_s,
                "frame_limit": arg.max_frames,
                "note": "SER timestamps are the start of each exposure: frame arrival on the Pi minus the exposure (approximate)"}
        mount = self._mount_snapshot()
        if mount:
            side["mount_at_start"] = mount

        def done(rec):
            side.update(file=rec.path.name, frames=rec.frames, dropped=rec.dropped, end_utc_ns=rec.end_ns,
                        elapsed_s=round(rec.elapsed_s, 3), bytes=rec.writer.bytes_written, stopped_because=rec.reason)
            try:
                rec.path.with_suffix(".json").write_text(json.dumps(side, indent=1))
            except OSError as e:
                log.warning("camera: sidecar: %s", e)
            fps = rec.frames / rec.elapsed_s if rec.elapsed_s > 0 else 0.0
            msg = (f"recorded {rec.frames} frames ({rec.writer.bytes_written / 1e6:.0f} MB, {rec.elapsed_s:.1f} s, "
                   f"{fps:.1f} fps) to {rec.path.name} on the Pi: {rec.reason}")
            if rec.dropped:
                msg += f"; {rec.dropped} frames dropped (disk too slow)"
            self._set(message=msg)

        rec = b.start_record(day, stem, max_frames=arg.max_frames, max_s=arg.duration_s, on_done=done)
        limits = [f"{arg.duration_s:g} s" if arg.duration_s else "", f"{arg.max_frames} frames" if arg.max_frames else ""]
        limit = " or ".join(x for x in limits if x) or "until stopped"
        msg = f"recording to {rec.path.name} on the Pi ({limit})"
        self._set(message=msg)
        return msg

    def _liveview_frame(self):
        """The backend's latest live frame: a JPEG (DSLR live view) or an array (video camera)."""
        with self._lock:
            stretch = self._scale
        a = getattr(self.backend, "preview_array", None)
        if a is not None:
            img, full = a()
            f = frame_from_array(img, "liveview", stretch, 1024, full_scale=full)
            t = getattr(self.backend, "preview_t_ns", 0)  # the frame's own time, when the backend knows it
            if t:
                f.t_ns = int(t)
            info = getattr(self.backend, "preview_info", None) or {}
            if info.get("roi"):
                f.roi.extend(int(v) for v in info["roi"])
                f.track_state = info.get("state", "")
                f.track_x, f.track_y = float(info.get("x", math.nan)), float(info.get("y", math.nan))
            return f
        return frame_from_jpeg(self.backend.preview(), "liveview", stretch, 1024)

    # -- publishing ----------------------------------------------------------------------------
    def status(self) -> mpb.CameraStatus:
        with self._lock:
            st = mpb.CameraStatus(
                t_ns=time.time_ns(), camera_id=self.id, connected=self._connected, model=self._model, state=self._state,
                message=self._message, battery_percent=self._battery, liveview=self._liveview, captures=self._captures,
                exposure_s=self._exposure_s, exposure_end_ns=self._exposure_end, save_to=self._save_to,
                data_dir=str(self.data_dir), simulated=bool(getattr(self.backend, "simulated", False)),
                stretch=self._stretch, scale=self._scale, bulb_supported=bool(getattr(self.backend, "bulb_supported", False)),
                records_video=bool(getattr(self.backend, "records_video", False)), filter=self._filter,
            )
            for d in self._settings:
                st.settings.add(name=d["name"], label=d.get("label") or LABELS.get(d["name"], d["name"]), value=str(d["value"]),
                                choices=d.get("choices") or [], read_only=bool(d.get("read_only")), numeric=bool(d.get("numeric")),
                                min=float(d.get("min", 0)), max=float(d.get("max", 0)), step=float(d.get("step", 0)),
                                unit=str(d.get("unit", "")))
            st.storage.extend(self.storage)
        ds = getattr(self.backend, "dark_status", None)
        if ds:
            try:
                st.dark_active, st.dark_note = ds()
            except Exception:  # noqa: BLE001 - status must not fail
                pass
        extra = getattr(self.backend, "extra_status", None)
        if extra:
            try:
                x = extra()
                st.fps, st.dropped = float(x.get("fps", 0)), int(x.get("dropped", 0))
                st.temperature_c = float(x.get("temperature_c", float("nan")))
                if x.get("has_cooler"):
                    st.has_cooler, st.cooler_on, st.anti_dew = True, bool(x["cooler_on"]), bool(x.get("anti_dew"))
                    st.target_temp_c, st.cooler_power_pct = float(x["target_temp_c"]), float(x["cooler_power_pct"])
                st.roi.extend(int(v) for v in x.get("roi", []))
                st.sensor_width, st.sensor_height = int(x.get("sensor_width", 0)), int(x.get("sensor_height", 0))
                st.recording = bool(x.get("recording", False))
                if "record_file" in x:
                    st.record_file = str(x["record_file"])
                    st.record_frames, st.record_dropped = int(x["record_frames"]), int(x["record_dropped"])
                    st.record_elapsed_s, st.record_bytes = float(x["record_elapsed_s"]), int(x["record_bytes"])
                    st.record_queued, st.record_pool = int(x["record_queued"]), int(x["record_pool"])
                    st.disk_free_bytes = int(x["disk_free_bytes"])
                    st.record_max_s, st.record_max_frames = float(x["record_max_s"]), int(x["record_max_frames"])
                    st.record_stopping = bool(x.get("record_stopping", False))
                if "track_state" in x:
                    st.roi_tracking, st.track_state = bool(x["roi_tracking"]), str(x["track_state"])
                    st.track_x, st.track_y = float(x["track_x"]), float(x["track_y"])
                    st.track_err_x, st.track_err_y = float(x["track_err_x"]), float(x["track_err_y"])
                    st.track_snr, st.track_speed = float(x["track_snr"]), float(x["track_speed"])
                    st.roi_moves, st.roi_centered = int(x["roi_moves"]), bool(x.get("roi_centered", True))
                if x.get("spec_session"):
                    st.spec_active, st.spec_kind = bool(x["spec_active"]), str(x["spec_kind"])
                    st.spec_frames, st.spec_elapsed_s = int(x["spec_frames"]), float(x["spec_elapsed_s"])
                    st.spec_session = str(x["spec_session"])
                if x.get("spectrum_mode"):
                    st.spectrum_mode, st.grating = True, str(x["grating"])
                    st.spectrum_home_x, st.spectrum_home_y = float(x["spectrum_home_x"]), float(x["spectrum_home_y"])
                    st.spectrum_angle_deg = float(x["spectrum_angle_deg"])
            except Exception:  # noqa: BLE001 - status must not fail
                pass
        return st

    def _publish_status(self) -> None:
        try:
            self._status_pub.put(self.status().SerializeToString())
        except Exception:  # noqa: BLE001
            pass

    def _publish_capture(self, scale) -> None:
        """The last capture's preview at a scale (again when the scale changes)."""
        with self._lock:
            last = self._last_shot
        if last is None:
            return
        arr, jpeg, full, m = last
        f = frame_from_array(arr, "capture", scale, full_scale=full) if arr is not None else frame_from_jpeg(jpeg, "capture", scale)
        f.gain, f.bit_depth = m["gain"], m["bit_depth"]
        f.files.extend(m["files"])
        f.exposure_s, f.iso, f.shutter = m["exposure_s"], m["iso"], m["shutter"]
        if m.get("t_ns"):
            f.t_ns = int(m["t_ns"])
        self._publish_frame(f)

    def _publish_frame(self, f) -> None:
        f.camera_id = self.id
        self._frame_pub.put(f.SerializeToString())

    def _status_loop(self) -> None:
        while not self._closing.wait(1.0):
            self._publish_status()

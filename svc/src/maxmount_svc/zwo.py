# SPDX-License-Identifier: GPL-3.0-or-later
"""ZWO ASI camera backends for the camera service (`mount-svc zwo`; camera id "zwo").

Video streaming with a region of interest (ROI), binning, exposure, gain, offset, image type
and USB bandwidth; single frames saved as FITS on the Pi; video recorded as SER on the Pi
(for lucky imaging: AutoStakkert!, PIPP, Siril). Live view previews are debayered (2x2
superpixel) and stretched by the camera service.

ROI tracking (roitrack.py) runs in the video thread: it finds the target in each frame and
moves the ROI's start position on the sensor (the size stays, so a recording continues) to
keep it centred. A move reaches the frames latency_frames later (frames already in the
camera's pipeline keep the old position); the origin history accounts for that, so each
frame is measured, logged and saved with the ROI position it was read with.

Backends:
  ZwoSdkBackend  a real camera through ZWO's ASI SDK (libASICamera2, a binary library from
                 ZWO's developer page, loaded with the MIT-licensed `zwoasi` package:
                 pip install 'maxmount-svc[zwo]'; cameras.zwo.sdk_lib in the system file).
  ZwoSimBackend  an ASI224MC (1304 x 976, RGGB) or ASI533MM (3008 x 3008, mono) simulator,
                 12-bit: a star field and a target (a bright extended satellite that wanders
                 like an imperfectly tracked one, or a star), with shot and read noise, a gain
                 model and a USB frame-rate model; defocus from the simulated focuser
                 (focuser.SimOptics) and, with a grating in the beam, slitless spectra.

Spectrum mode (set_spectro, from the filter wheel: a grating in the beam): ROI tracking
follows the zero order but places the ROI over the spectrum (the zero order near one end),
centroids are reported relative to the zero order's home (slitless.Grating.home: where the
camera loop should hold it so the spectrum lies on the sensor), and every frame's spectrum
is extracted, stacked and handed to on_spectrum about twice a second. The dispersion
direction is measured on the frames (slitless.refine_angle) and used once it is steady.

focus_measure: the autofocus metric from the next frames: the stars' half-flux radius, or
the spectrum's width across the dispersion at a wavelength (focusmetric.py, slitless.py).

One video thread per backend grabs frames into reused buffers (on the Pi, allocating and
freeing large buffers disturbs the real-time core: see deploy/README.md). While recording,
the video thread copies each frame into a pool of buffers allocated when recording starts,
and a writer thread writes them to the SER file; when the card falls behind and the pool is
empty, frames are dropped (and counted) rather than stalling the camera.
"""
from __future__ import annotations

import dataclasses
import logging
import math
import queue
import shutil
import threading
import time
from pathlib import Path

import numpy as np

from . import calib, darkmodel, darks, focusmetric, slitless, specrec
from .camera import CameraError, Shot
from .roitrack import RoiTracker, measure

log = logging.getLogger(__name__)
from .ser import SerWriter

NS = 1_000_000_000
ROI_PRESETS = ["full", "3008x512", "3008x256", "2048x512", "2048x256", "1024x768", "800x600", "640x480", "512x512", "320x240", "256x256", "128x128",
               "64x64"]
SPECTRUM_EVERY_S = 0.5  # stacked spectra handed to on_spectrum this often
ZERO_ORDER_BLOCK = 4    # detection blocks (px) in spectrum mode
IMAGE_TYPES = ["RAW8", "RAW16", "RGB24"]


def pick_camera(names: list[str], want: str = "", exclude: str = "") -> int:
    """Which of the connected ZWO cameras (names as the SDK lists them, e.g. "ZWO ASI462MC") to
    open: the one whose name contains `want` (case ignored), else the only one whose name does
    not contain `exclude` (the camera another service uses). Raises CameraError when none or,
    with no `want`, more than one is left."""
    low = [n.lower() for n in names]
    if want:
        hits = [i for i, n in enumerate(low) if want.lower() in n]
    else:
        hits = [i for i, n in enumerate(low) if not (exclude and exclude.lower() in n)]
    if not hits:
        raise CameraError(f"no ZWO camera {want!r} found over USB (connected: {', '.join(names) or 'none'})"
                          if want else f"no ZWO camera found over USB (connected: {', '.join(names) or 'none'})")
    if not want and len(hits) > 1:
        raise CameraError(f"several ZWO cameras ({', '.join(names[i] for i in hits)}): name the one to use (camera: in the system file)")
    return hits[0]


# -- FITS -------------------------------------------------------------------------------------
def fits_card(k: str, v, c: str = "") -> str:
    """One 80-character header card."""
    if isinstance(v, (bool, np.bool_)):
        val = f"{'T' if v else 'F':>20}"
    elif isinstance(v, (int, np.integer)):
        val = f"{int(v):>20}"
    elif isinstance(v, (float, np.floating)):
        val = f"{float(v):>20.10G}"
    else:
        val = "'" + str(v).replace("'", "''")[:68].ljust(8) + "'"
    s = f"{k:<8}= {val}" + (f" / {c}" if c else "")
    return s[:80].ljust(80)


def fits_bytes(data: np.ndarray, header: dict) -> bytes:
    """A minimal FITS file: 8-bit unsigned or 16-bit (BZERO 32768) data, mono (H x W) or RGB
    (3 planes, H x W x 3 in). Rows are written in array order (ROWORDER = TOP-DOWN)."""
    if data.ndim == 3:
        data = np.moveaxis(data, -1, 0)  # planes first: NAXIS3 = 3
    if data.dtype == np.uint8:
        bitpix, raw = 8, data.astype(">u1")
        extra = {}
    elif data.dtype == np.uint16:
        bitpix, raw = 16, (data.astype(np.int32) - 32768).astype(">i2")
        extra = {"BZERO": 32768, "BSCALE": 1}
    else:
        raise ValueError(f"unsupported dtype {data.dtype}")
    cards = [("SIMPLE", True, "conforms to FITS"), ("BITPIX", bitpix, ""), ("NAXIS", data.ndim, "")]
    for i, n in enumerate(reversed(data.shape)):
        cards.append((f"NAXIS{i + 1}", int(n), ""))
    cards += [(k, v, "") for k, v in extra.items()]
    cards += [("ROWORDER", "TOP-DOWN", "first row is the top of the image")]
    cards += [(k, v, "") for k, v in header.items()]
    head = "".join(fits_card(*c) for c in cards) + "END".ljust(80)
    head += " " * (-len(head) % 2880)
    body = raw.tobytes()
    return head.encode("ascii") + body + b"\0" * (-len(body) % 2880)


def superpixel_rgb(raw: np.ndarray, wb: tuple[float, float] = (1.0, 1.0), full_scale: float = 0.0) -> np.ndarray:
    """RGGB Bayer mosaic -> RGB at half resolution (cheap, for previews), red and blue times
    wb (clipped to full_scale when given)."""
    h, w = raw.shape[0] // 2 * 2, raw.shape[1] // 2 * 2
    a = raw[:h, :w].astype(np.float32)
    r, g1, g2, b = a[0::2, 0::2], a[0::2, 1::2], a[1::2, 0::2], a[1::2, 1::2]
    if wb != (1.0, 1.0):
        r, b = r * np.float32(wb[0]), b * np.float32(wb[1])
    rgb = np.stack([r, (g1 + g2) / 2, b], axis=-1)
    if full_scale and np.issubdtype(raw.dtype, np.integer):
        rgb = np.minimum(rgb, np.float32(full_scale))
    return rgb.astype(raw.dtype)


# White balance in the ASI SDK multiplies the red and blue pixels by value/50 after the ADC,
# also in RAW8 and RAW16: with a camera's defaults (e.g. 52 and 95 on the ASI224MC) raw frames
# show a Bayer checkerboard even in a dark, blue clips at about half the ADC's range, and its
# values are no longer whole 12-bit steps. Raw frames are taken at unity; colour previews
# apply the defaults in software instead.
WB_UNITY = 50


def set_white_balance(cam, ctl: dict, unity: bool) -> tuple[float, float]:
    """WB_R and WB_B at unity (raw frames) or at the camera's defaults (the camera's own RGB24);
    returns the defaults as factors (red, blue) for colouring raw previews. A camera without
    white balance (mono) gives (1, 1)."""
    wb = []
    for name in ("WB_R", "WB_B"):
        c = ctl.get(name)
        if not c:
            wb.append(1.0)
            continue
        default = int(c["DefaultValue"])
        cam.set_control_value(int(c["ControlType"]), WB_UNITY if unity else default)
        wb.append(default / WB_UNITY)
    return wb[0], wb[1]


# -- SER recording ---------------------------------------------------------------------------
class Recorder:
    """Records video frames to a SER file. offer() is called by the video thread for every
    frame and only copies it into a free buffer from a fixed pool; a writer thread writes
    them to the file. Stops at max_frames, after max_s, when the disk gets nearly full, on a
    write error, or on stop(); then the writer finishes the file and calls on_done(self)."""

    def __init__(self, path: Path, shape: tuple, dtype, color: str, bit_depth: int, instrument: str,
                 max_frames: int = 0, max_s: float = 0.0, pool_bytes: int = 512_000_000,
                 min_free_bytes: int = 2_000_000_000, on_done=None):
        self.path = Path(path)
        self.shape, self.dtype = tuple(shape), np.dtype(dtype)
        self.max_frames, self.max_s = int(max_frames), float(max_s)
        self.min_free_bytes = int(min_free_bytes)
        self.on_done = on_done
        self.free_bytes = shutil.disk_usage(self.path.parent).free
        if self.free_bytes < self.min_free_bytes:
            raise CameraError(f"only {self.free_bytes / 1e9:.1f} GB free on the Pi; not recording")
        local_offset = -time.altzone if time.localtime().tm_isdst > 0 else -time.timezone
        self.writer = SerWriter(self.path, shape[1], shape[0], color, bit_depth, instrument=instrument,
                                utc_offset_s=local_offset)
        # Per-frame log: where the ROI was and where the target was found (sensor pixels, binned).
        self.csv_path = self.path.with_suffix(".csv")
        self._csv = open(self.csv_path, "w")
        self._csv.write("frame,t_utc_ns,roi_x,roi_y,bin,target_x,target_y,snr,track\n")
        frame_bytes = int(np.prod(self.shape)) * self.dtype.itemsize
        n = int(min(max(pool_bytes // max(frame_bytes, 1), 4), 4096))
        self._free: queue.Queue = queue.Queue()
        for _ in range(n):
            self._free.put(np.empty(self.shape, self.dtype))
        self.pool_frames = n
        self._full: queue.Queue = queue.Queue()
        self._lock = threading.Lock()
        self.accepted = 0
        self.dropped = 0
        self.reason = ""
        self.error = False
        self.stopping = False
        self.done = threading.Event()
        self.t0 = time.monotonic()
        self.t_end = 0.0
        self.start_ns = time.time_ns()
        self.end_ns = 0
        self._thread = threading.Thread(target=self._write_loop, daemon=True, name="ser-writer")
        self._thread.start()

    @property
    def frames(self) -> int:
        return self.writer.frames

    @property
    def elapsed_s(self) -> float:
        return (self.t_end or time.monotonic()) - self.t0

    @property
    def queued(self) -> int:
        return self._full.qsize()

    def offer(self, frame: np.ndarray, t_ns: int, meta: tuple = ()) -> None:
        """One video frame, its UTC time (ns), and (roi_x, roi_y, bin, target_x, target_y, snr,
        track state) for the log. Never blocks."""
        with self._lock:
            if self.stopping:
                return
            if self.max_s and time.monotonic() - self.t0 >= self.max_s:
                self._stop_locked(f"{self.max_s:g} s recorded")
                return
            if frame.shape != self.shape or frame.dtype.itemsize != self.dtype.itemsize:
                self._stop_locked("the frame size or format changed", error=True)
                return
            try:
                buf = self._free.get_nowait()
            except queue.Empty:
                self.dropped += 1  # the card is behind and the pool is used up
                return
            np.copyto(buf, frame, casting="unsafe")
            self._full.put((buf, t_ns, meta))
            self.accepted += 1
            if self.max_frames and self.accepted >= self.max_frames:
                self._stop_locked(f"{self.max_frames} frames recorded")

    def stop(self, reason: str = "stopped") -> None:
        with self._lock:
            self._stop_locked(reason)

    def _stop_locked(self, reason: str, error: bool = False) -> None:
        if self.stopping:
            return
        self.stopping, self.reason, self.error = True, reason, error
        self.t_end = time.monotonic()
        self._full.put(None)

    def wait(self, timeout: float | None = None) -> bool:
        return self.done.wait(timeout)

    def _write_loop(self) -> None:
        last_check = time.monotonic()
        try:
            while True:
                try:
                    item = self._full.get(timeout=0.25)
                except queue.Empty:
                    item = False
                if item is None:
                    break
                if item is not False:
                    buf, t_ns, meta = item
                    self.writer.write(buf, t_ns)
                    self._free.put(buf)
                    self._csv.write(_csv_row(self.writer.frames - 1, t_ns, meta))
                now = time.monotonic()
                if now - last_check >= 1.0:
                    last_check = now
                    self.free_bytes = shutil.disk_usage(self.path.parent).free
                    if self.free_bytes < self.min_free_bytes:
                        self.stop(f"disk nearly full ({self.free_bytes / 1e9:.1f} GB free)")
                    if self.max_s and now - self.t0 >= self.max_s:
                        self.stop(f"{self.max_s:g} s recorded")  # also when no frames arrive
        except OSError as e:
            with self._lock:
                self._stop_locked(f"write error: {e}", error=True)
        finally:
            try:
                self._csv.close()
                self.writer.close()
            except OSError as e:
                self.reason, self.error = f"{self.reason}; closing: {e}", True
            self.end_ns = time.time_ns()
            self.done.set()
            # Release the pool (one large free when recording ends, not during it).
            self._free = queue.Queue()
            self._full = queue.Queue()
            if self.on_done:
                try:
                    self.on_done(self)
                except Exception:  # noqa: BLE001
                    pass

    def status(self) -> dict:
        return {"recording": not self.done.is_set(), "record_file": str(self.path), "record_frames": self.frames,
                "record_dropped": self.dropped, "record_elapsed_s": self.elapsed_s, "record_bytes": self.writer.bytes_written,
                "record_queued": self.queued, "record_pool": self.pool_frames, "disk_free_bytes": self.free_bytes,
                "record_max_s": self.max_s, "record_max_frames": self.max_frames,
                "record_stopping": self.stopping and not self.done.is_set()}


def _csv_row(i: int, t_ns: int, meta: tuple) -> str:
    def f(v):
        if v is None or (isinstance(v, float) and not math.isfinite(v)):
            return ""
        return f"{v:.2f}" if isinstance(v, float) else str(v)
    return ",".join([str(i), str(t_ns), *(f(v) for v in meta)]) + "\n"


# -- shared base: settings, ROI, video thread ------------------------------------------------
class _ZwoBase(calib.Calibrated):
    storage = ("pi",)
    bulb_supported = False
    records_video = True
    record_buffer_bytes = 512_000_000
    record_min_free_bytes = 2_000_000_000

    def __init__(self):
        self.model = "ZWO"
        self.sensor = (1304, 976)
        self.pixel_um = 3.75
        self.color = True
        self.bins = [1, 2]
        self.types = list(IMAGE_TYPES)
        self.limits = {"gain": (0, 510, 1), "offset": (0, 255, 1), "bandwidth": (40, 100, 1), "exposure_ms": (0.032, 60000, 0.001)}
        self.v = {"exposure_ms": 10.0, "gain": 200.0, "offset": 8.0, "bandwidth": 80.0, "image_type": "RAW8", "bin": "1", "roi": "640x480"}
        self.display_wb = (1.0, 1.0)  # red and blue factors for colour previews of raw frames
        self._lock = threading.Lock()
        self._video = False
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._latest: np.ndarray | None = None  # the newest frame (a reused buffer, copied out under the lock)
        self._latest_t = 0
        self._seq = 0
        self._fps = 0.0
        self._dropped = 0
        self._temperature = float("nan")
        # Cooled cameras (the ASI533MM Pro): cooler on/off, target temperature, anti-dew heater.
        self.has_cooler = False
        self.has_anti_dew = False
        self._cooler_power = float("nan")
        self._rec: Recorder | None = None       # the recording in progress (or the last one)
        # ROI position and tracking.
        self._center: tuple[float, float] | None = None  # ROI centre, unbinned sensor px; None: sensor centre
        self.roi_latency_frames = 2              # frames read with the old position after a move
        self.tracker = RoiTracker(self.roi_latency_frames)
        self._track_cmd = None                   # (on, pick, recenter) for the video thread
        self._origin_hist: list[tuple[int, int, int]] = [(0, 0, 0)]  # (first frame number, x, y)
        self._grabbed = 0                        # frames grabbed since video started
        self._latest_info: dict = {}
        self._copied_info: dict = {}
        self.preview_info: dict = {}             # the ROI and target of the latest preview
        self.on_measure = None                   # called with each tracking measurement (dict)
        # Spectrum mode (a grating in the beam).
        self.spectro: slitless.Grating | None = None
        self.spectro_name = ""
        self.on_spectrum = None                  # called with each stacked spectrum (dict)
        self._spec_lock = threading.Lock()
        self._spec_acc: dict | None = None
        self._angles: list[float] = []           # recent measurements of the dispersion direction
        self._angle: float | None = None         # the measured direction, once steady
        self._spec_t = 0.0
        self._spec_rec: specrec.SpecRecorder | None = None  # an integration being recorded
        self._spec_roi: str | None = None        # the ROI to go back to after darks / flats
        self.filter_kind = ""                    # what the wheel has in the beam (the simulator darkens for "dark")
        self.filter_name = ""                    # ... and its name (flats are per filter)
        # Calibration (calib.py): the libraries are set by the service; previews and captures'
        # previews get the dark subtracted (Dark on) and the filter's flat divided (Flat on).
        self.v["dark"] = "on"
        self.v["flat"] = "on"
        self.adc_bits = 12                       # the ADC (the SDK's BitDepth): the dark model reports in its counts
        # Dark sweeps (dark_sweep): through the wheel's blank (wheel_to, set by the service) or capped.
        self.wheel_to = None                     # (kind or name) -> (ok, message, the slot that was in the beam)
        self.wheel_slots = None                  # () -> [(name, kind)] of the wheel (set by the service)
        self.focus_position: int | None = None   # the C8's focuser, from its status (flats record it)
        self.sweep_gains = (0, 100)              # SDK gain units (0.1 dB); config: zwo.dark_gains
        self._sweep: threading.Thread | None = None
        self._sweep_cancel = threading.Event()
        self._sweep_msg = ""
        self._fitting = False

    # ROI in binned pixels, centred, with the SDK's alignment (width % 8, height % 2, even origin).
    def roi(self) -> tuple[int, int, int, int]:
        b = int(self.v["bin"])
        fw, fh = self.sensor[0] // b // 8 * 8, self.sensor[1] // b // 2 * 2
        if self.v["roi"] == "full":
            return 0, 0, fw, fh
        w, h = (int(x) for x in self.v["roi"].split("x"))
        w, h = min(w, fw) // 8 * 8, min(h, fh) // 2 * 2
        if self._center is None:
            x, y = (fw - w) // 2 // 2 * 2, (fh - h) // 2 // 2 * 2
        else:  # even origin (keeps the Bayer phase), inside the sensor
            x = int(round((self._center[0] / b - (w - 1) / 2) / 2)) * 2
            y = int(round((self._center[1] / b - (h - 1) / 2) / 2)) * 2
            x, y = min(max(x, 0), (fw - w) // 2 * 2), min(max(y, 0), (fh - h) // 2 * 2)
        return x, y, w, h

    # -- calibration hooks (calib.Calibrated) -----------------------------------------------------
    @property
    def bin(self) -> int:
        return int(self.v["bin"])

    @property
    def bayer(self) -> str:
        return "RGGB" if self.color else ""

    @property
    def offset(self) -> int | None:
        return int(self.v["offset"])

    def cal_format(self) -> str:
        return self.v["image_type"]

    def cal_gain_db(self) -> float:
        return float(self.v["gain"]) / 10  # the SDK's gain counts 0.1 dB

    def frame_size(self) -> tuple[int, int]:
        return self.roi()[2:]

    def dark_key(self) -> str:
        return darks.dark_key(self.v["image_type"], self.bin, self.v["roi"], self.v["exposure_ms"], self.cal_gain_db()) + f"_o{self.offset}"

    def flat_key(self) -> str:
        return self.filter_name

    def dark_status(self) -> tuple[bool, str]:
        """(taking darks now, the dark's and the flat's lines for the GUI)."""
        busy = self._sweep is not None and self._sweep.is_alive()
        note = self.cal_note()
        if busy:
            return True, self._sweep_msg + note[note.index("\n"):]
        return False, (self._sweep_msg + " · " if self._sweep_msg else "") + note

    # -- dark sweeps (for the dark model) --------------------------------------------------------
    # (ms, frames); 0 = the shortest. At a fixed sensor temperature (the cooler's set point) the
    # model needs exposures and gains only. The sub-second ones show (and model) a readout mode
    # under 1 s, as the ASI224MC has.
    SWEEP_EXPOSURES = ((0, 20), (1000, 10), (10000, 8), (30000, 6), (60000, 5))
    SWEEP_SUBSECOND = ((10, 10), (100, 10), (999, 10))
    COOLER_SETTLE_S = 900        # wait this long for the sensor to reach the cooler's target and hold it
    COOLER_TOLERANCE_C = 0.5
    COOLER_HOLD_S = 300          # ... staying within the tolerance this long (the cooler overshoots, then settles)
    COOLER_POLL_S = 5.0
    LEAK_COUNTS = 8              # a long master this many ADC counts over its gain's bias: light gets in

    def sweep_plan(self, value: str = "start") -> list[tuple[float, float, int]]:
        """(gain, exposure ms, frames) for a sweep: every gain in sweep_gains with the bias, the
        sub-second and the long exposures; value "quick": the bias and 1 s only."""
        lo = self.limits["exposure_ms"][0]
        exps = (self.SWEEP_EXPOSURES[:2] if value == "quick" else
                tuple(sorted(set(self.SWEEP_EXPOSURES) | set(self.SWEEP_SUBSECOND))))
        hi = self.limits["exposure_ms"][1]
        return [(float(g), max(float(ms), lo), n) for g in self.sweep_gains for ms, n in exps if ms <= hi]

    def dark_sweep(self, value: str) -> None:
        """Start a dark sweep or cancel it ("0"). "start": the wheel turns to its blank (kind
        dark) and back afterwards; "capped": the C8 is capped (no wheel); "quick": through the
        blank, bias and 1 s only (a nightly check of the bias). Full frames, RAW16, bin 1, at
        the cooler's target (waits for it); masters into <darks>/sweeps/<UTC>/, then the dark
        model is fitted to every sweep at this offset. The settings, live view and filter come
        back afterwards."""
        if value in ("0", "cancel", "stop"):
            self._sweep_cancel.set()
            return
        if value not in ("start", "capped", "quick"):
            raise CameraError(f"dark_sweep: '{value}' (start, capped, quick or cancel)")
        if self.dark_lib is None:
            raise CameraError("no dark library (data directory)")
        if self._sweep is not None and self._sweep.is_alive():
            raise CameraError("already taking a dark sweep")
        if self.recording or (self._spec_rec is not None and self._spec_rec.active):
            raise CameraError("stop recording before taking darks")
        if self.has_cooler and self.v.get("cooler") != "on":
            raise CameraError("turn the cooler on: darks are for the temperature the camera works at")
        if value != "capped" and self.wheel_to is None:
            raise CameraError("no filter wheel: cap the C8 and use 'capped'")
        if "RAW16" not in self.types:
            raise CameraError("this camera has no RAW16")
        plan = self.sweep_plan(value)
        self._sweep_cancel.clear()
        self._sweep = threading.Thread(target=self._sweep_run, args=(value, plan), daemon=True, name="dark-sweep")
        mins = sum(n * (ms / 1000 + 0.3) for _g, ms, n in plan) / 60
        self._sweep_msg = f"dark sweep: {len(plan)} masters, about {mins:.0f} min"
        self._sweep.start()

    def _wait_cooler(self, label: str = "dark sweep") -> str:
        if not self.has_cooler:
            return ""
        start = time.monotonic()
        end = start + self.COOLER_SETTLE_S
        target = float(self.v["target_temp_c"])
        held = None  # since when the sensor has stayed within the tolerance
        while not self._sweep_cancel.is_set():
            self._update_cooler()
            t = self._temperature
            now = time.monotonic()
            if math.isfinite(t) and abs(t - target) <= self.COOLER_TOLERANCE_C:
                held = now if held is None else held
                if now - held >= self.COOLER_HOLD_S:
                    return ""
                self._sweep_msg = (f"{label}: holding {target:g} °C ({t:.1f} °C) for "
                                   f"{self.COOLER_HOLD_S - (now - held):.0f} s more")
            else:
                held = None
                self._sweep_msg = f"{label}: waiting for the sensor to reach {target:g} °C ({t:.1f} °C)"
            if now > end + (self.COOLER_HOLD_S if held is not None else 0):
                return (f"the sensor did not settle at {target:g} °C in {(now - start) / 60:.0f} min ({t:.1f} °C, "
                        f"cooler {self._cooler_power:.0f} %): too warm for this set point?")
            self._sweep_cancel.wait(self.COOLER_POLL_S)
        return "cancelled"

    def _sweep_run(self, value: str, plan) -> None:
        saved = {k: self.v[k] for k in ("image_type", "bin", "roi", "gain", "exposure_ms")}
        was_video, back, done, leaks = self._video, None, 0, []
        lib = darks.DarkLibrary(self.dark_lib.dir / "sweeps" / time.strftime("%Y%m%d-%H%M", time.gmtime()))
        why = ""
        try:
            if value != "capped":
                self._sweep_msg = "dark sweep: turning the wheel to the blank"
                ok, msg, back = self.wheel_to("dark")
                if not ok:
                    raise CameraError(f"the wheel: {msg}")
            why = self._wait_cooler()
            if why:
                return
            if self._video:
                self._stop_video()
            for k, v in (("image_type", "RAW16"), ("bin", "1"), ("roi", "full")):
                if self.v[k] != v:
                    self.set(k, v)
            bias: dict[float, float] = {}
            for g, ms, n in plan:
                if self._sweep_cancel.is_set():
                    why = "cancelled"
                    break
                self.set("gain", f"{g:g}")
                self.set("exposure_ms", f"{ms:g}")
                self._sweep_msg = f"dark sweep {done + 1}/{len(plan)}: {ms:g} ms, gain {g:g} ({g / 10:g} dB), {n} frames"
                stack = darks.Stack()
                temps = []
                for _ in range(n):
                    if self._sweep_cancel.is_set():
                        break
                    stack.add(self._snapshot(self._sweep_cancel))
                    self._update_cooler()
                    if math.isfinite(self._temperature):
                        temps.append(self._temperature)
                if self._sweep_cancel.is_set():
                    why = "cancelled"
                    break
                master = stack.master()
                cards = [("IMAGETYP", "Master Dark"), ("EXPTIME", ms / 1000), ("GAIN", g / 10, "dB (SDK gain / 10)"),
                         ("NCOMBINE", n, "frames: mean without each pixel's min and max"), ("XBINNING", 1), ("YBINNING", 1),
                         ("FORMAT", "RAW16"), ("ROI", "full"), ("OFFSET", self.offset, "black level"),
                         ("DATE-OBS", time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime())), ("INSTRUME", self.model),
                         ("DARKSRC", "blank filter" if value != "capped" else "capped")]
                if temps:
                    cards.append(("CCD-TEMP", round(sum(temps) / len(temps), 2), "sensor temperature, C"))
                lib.save(self.dark_key(), master, cards)
                med = float(np.median(master))
                if ms <= self.limits["exposure_ms"][0] * 1.001:
                    bias[g] = med
                elif g in bias and ms >= 10000 and med - bias[g] > self.LEAK_COUNTS * 2 ** (16 - self.adc_bits):
                    leaks.append(f"{ms / 1000:g} s at gain {g:g}: {(med - bias[g]) / 2 ** (16 - self.adc_bits):.0f} counts over the bias")
                done += 1
        except Exception as e:  # noqa: BLE001 - reported in the status
            why = f"{type(e).__name__}: {e}"
        finally:
            for k in ("image_type", "bin", "roi", "gain", "exposure_ms"):
                try:
                    if self.v[k] != saved[k]:
                        self.set(k, str(saved[k]))
                except Exception as e:  # noqa: BLE001
                    log.warning("zwo: restoring %s after the dark sweep: %s", k, e)
            if back and value != "capped":
                try:
                    self.wheel_to(back)
                except Exception as e:  # noqa: BLE001
                    log.warning("zwo: turning the wheel back to %s: %s", back, e)
            if was_video and not self._video:
                self._start_video()
        leak = f"; light gets in? {'; '.join(leaks)}" if leaks else ""
        if why or done < len(plan):
            self._sweep_msg = f"dark sweep stopped after {done} of {len(plan)} masters: {why or 'stopped'}{leak}"
            return
        self._sweep_msg = f"dark sweep done: {done} masters in {lib.dir.name}{leak}"
        if value != "quick":
            self._fit()

    # -- panel flats ------------------------------------------------------------------------------
    PANEL_FLAT_FRAMES = 40
    PANEL_FLAT_LEVEL = 0.40          # of full scale: ~20k e- at gain 0, well inside the linear range
    PANEL_FLAT_OK = (0.25, 0.60)     # a frame outside this is not used (the panel drifted)
    PANEL_FLAT_MIN_MS = 1000.0       # a PWM-dimmed panel bands a rolling shutter's shorter frames
    PANEL_FLAT_MAX_MS = 60000.0
    FLAT_FOCUS_TOL = 300             # focuser steps: beyond this the flat's dust donuts no longer match

    def panel_flats(self, value: str) -> None:
        """Flats from a panel on the C8, or cancel ("0"). "start": every filter slot of the wheel
        (kind filter), turning back to the one in the beam afterwards; "here": the filter in the
        beam only; or the filters by name, comma-separated. Per filter: the exposure for about
        40 % of full scale (at least 1 s), PANEL_FLAT_FRAMES frames, each minus its dark (master
        or model: take darks first) and normalised, combined (mean without each pixel's extremes)
        and saved as flat_<filter>_<UTC>.fits with the focuser position (FOCUSPOS). Full frames,
        RAW16, bin 1, at the current gain and the cooler's target."""
        if value in ("0", "cancel", "stop"):
            self._sweep_cancel.set()
            return
        if self.flat_lib is None:
            raise CameraError("no flat library (data directory)")
        if self._sweep is not None and self._sweep.is_alive():
            raise CameraError("already taking darks or flats")
        if self.recording or (self._spec_rec is not None and self._spec_rec.active):
            raise CameraError("stop recording before taking flats")
        if self.has_cooler and self.v.get("cooler") != "on":
            raise CameraError("turn the cooler on: the flats' darks are for the temperature the camera works at")
        if "RAW16" not in self.types:
            raise CameraError("this camera has no RAW16")
        slots = list(self.wheel_slots()) if self.wheel_slots is not None else []
        here = self.filter_name
        if value == "here":
            if self.filter_kind in ("dark", "grating"):
                raise CameraError(f"{here} is in the beam: not a filter for flats")
            filters = [here]
        elif value == "start":
            if self.wheel_to is None or not slots:
                raise CameraError("no filter wheel: put the filter in and use 'here'")
            filters = [n for n, k in slots if k in ("filter", "empty")]
        else:
            filters = [f.strip() for f in value.split(",") if f.strip()]
            unknown = [f for f in filters if f not in {n for n, _k in slots}]
            if unknown:
                raise CameraError(f"panel_flats: no slot {', '.join(unknown)} (start, here, a list of filters, or cancel)")
            if self.wheel_to is None:
                raise CameraError("no filter wheel to turn")
        if not filters:
            raise CameraError("the wheel has no filter slots")
        self._sweep_cancel.clear()
        self._sweep = threading.Thread(target=self._panel_run, args=(filters, value != "here"), daemon=True, name="panel-flats")
        self._sweep_msg = f"panel flats: {', '.join(filters)}"
        self._sweep.start()

    def _panel_level(self, raw) -> float | None:
        """A frame's light as a fraction of full scale (dark subtracted), or None without a dark."""
        sig = self.signal(raw, flat=False)
        if sig is None:
            return None
        h, w = sig.shape
        return float(np.median(sig[h // 4:3 * h // 4, w // 4:3 * w // 4])) / self.full_scale()

    def _panel_exposure(self, name: str) -> float:
        """The exposure (ms) giving PANEL_FLAT_LEVEL, from test frames; raises CameraError."""
        ms = max(self.PANEL_FLAT_MIN_MS, min(float(self.v["exposure_ms"]), self.PANEL_FLAT_MAX_MS))
        lo, hi = self.PANEL_FLAT_OK
        for _ in range(8):
            if self._sweep_cancel.is_set():
                raise CameraError("cancelled")
            self.set("exposure_ms", f"{ms:g}")
            self._sweep_msg = f"panel flats, {name}: finding the exposure ({ms / 1000:g} s)"
            level = self._panel_level(self._snapshot(self._sweep_cancel))
            if level is None:
                raise CameraError(f"no dark for {ms / 1000:g} s at this gain: take a dark sweep first")
            if lo <= level <= hi:
                return ms
            if level <= 0.002:
                new = ms * 10
            elif level >= 0.95:
                new = ms / 4  # saturated: the level says little
            else:
                new = ms * self.PANEL_FLAT_LEVEL / level
            if new < self.PANEL_FLAT_MIN_MS and ms <= self.PANEL_FLAT_MIN_MS:
                raise CameraError(f"{level:.0%} of full scale at {ms / 1000:g} s: dim the panel (DC or ND layers; "
                                  f"PWM bands frames shorter than {self.PANEL_FLAT_MIN_MS / 1000:g} s)")
            if new > self.PANEL_FLAT_MAX_MS and ms >= self.PANEL_FLAT_MAX_MS:
                raise CameraError(f"only {level:.1%} of full scale at {ms / 1000:g} s: is the panel on?")
            ms = min(max(new, self.PANEL_FLAT_MIN_MS), self.PANEL_FLAT_MAX_MS)
        raise CameraError("the level did not settle (is the panel flickering?)")

    def _panel_one(self, name: str) -> str:
        """Take, combine and save one filter's flat; returns its summary."""
        ms = self._panel_exposure(name)
        n_want = self.PANEL_FLAT_FRAMES
        stack, halves, levels, temps, skipped = darks.Stack(), [None, None], [], [], 0
        lo, hi = self.PANEL_FLAT_OK
        while stack.n < n_want and skipped <= n_want // 4:
            if self._sweep_cancel.is_set():
                raise CameraError("cancelled")
            self._sweep_msg = f"panel flats, {name}: frame {stack.n + 1}/{n_want}, {ms / 1000:g} s"
            sig = self.signal(self._snapshot(self._sweep_cancel), flat=False)
            if sig is None:
                raise CameraError("the dark went away")
            h, w = sig.shape
            level = float(np.median(sig[h // 4:3 * h // 4, w // 4:3 * w // 4])) / self.full_scale()
            if not lo <= level <= hi:
                skipped += 1
                continue
            norm = (sig / np.float32(level * self.full_scale())).astype(np.float32)
            stack.add(norm)
            k = stack.n % 2
            halves[k] = norm.copy() if halves[k] is None else halves[k] + norm
            levels.append(level)
            self._update_cooler()
            if math.isfinite(self._temperature):
                temps.append(self._temperature)
        if stack.n < max(4, n_want // 2):
            raise CameraError(f"only {stack.n} frames in range ({skipped} out of {lo:.0%}–{hi:.0%}): the panel drifts?")
        flat = stack.master()
        h, w = flat.shape
        flat /= np.float32(np.median(flat[h // 4:3 * h // 4, w // 4:3 * w // 4]))
        # Noise per pixel of the flat: the two halves of the frames against each other.
        na, nb = (stack.n + 1) // 2, stack.n // 2
        d = halves[1] / na - halves[0] / nb
        c = d[h // 4:3 * h // 4, w // 4:3 * w // 4]
        noise = 1.4826 * float(np.median(np.abs(c - np.median(c)))) / 2
        k = max(4, min(h, w) // 10)
        corners = float(np.median(np.concatenate([flat[:k, :k].ravel(), flat[:k, -k:].ravel(), flat[-k:, :k].ravel(), flat[-k:, -k:].ravel()])))
        level = float(np.median(levels))
        cards = [("IMAGETYP", "Master Flat"), ("FILTER", name), ("FLATSRC", "panel"), ("EXPTIME", ms / 1000),
                 ("GAIN", self.cal_gain_db(), "dB (SDK gain / 10)"), ("NCOMBINE", stack.n, "frames: mean without each pixel's min and max"),
                 ("FLATLEV", round(level, 3), "frames' level, fraction of full scale"), ("FLATNOIS", round(noise, 5), "per-pixel noise"),
                 ("DATE-OBS", time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime())), ("INSTRUME", self.model)]
        if self.focus_position is not None:
            cards.append(("FOCUSPOS", int(self.focus_position), "focuser steps"))
        if temps:
            cards.append(("CCD-TEMP", round(sum(temps) / len(temps), 2), "sensor temperature, C"))
        p = self.flat_lib.save(flat, cards, key=name)
        log.info("zwo: panel flat %s: %d x %g s, level %.2f, noise %.4f, corners %.3f", p.name, stack.n, ms / 1000, level, noise, corners)
        return (f"{name} ({stack.n} × {ms / 1000:g} s at {level:.0%}, noise {noise:.2%}, corners {corners:.0%}"
                + (f", {skipped} frames out of range" if skipped else "") + ")")

    def _panel_run(self, filters: list[str], turn: bool) -> None:
        saved = {k: self.v[k] for k in ("image_type", "bin", "roi", "exposure_ms")}
        was_video, back, done, failed = self._video, None, [], []
        try:
            why = self._wait_cooler("panel flats")
            if why:
                self._sweep_msg = f"panel flats: {why}"
                return
            if self._video:
                self._stop_video()
            for k, v in (("image_type", "RAW16"), ("bin", "1"), ("roi", "full")):
                if self.v[k] != v:
                    self.set(k, v)
            for name in filters:
                if self._sweep_cancel.is_set():
                    break
                if turn:
                    self._sweep_msg = f"panel flats: turning the wheel to {name}"
                    ok, msg, before = self.wheel_to(name)
                    back = back or before
                    if not ok:
                        failed.append(f"{name}: the wheel: {msg}")
                        continue
                try:
                    done.append(self._panel_one(name))
                except CameraError as e:
                    if self._sweep_cancel.is_set():
                        break
                    failed.append(f"{name}: {e}")
        except Exception as e:  # noqa: BLE001 - reported in the status
            failed.append(f"{type(e).__name__}: {e}")
        finally:
            for k, v in saved.items():
                try:
                    if self.v[k] != v:
                        self.set(k, str(v))
                except Exception as e:  # noqa: BLE001
                    log.warning("zwo: restoring %s after the panel flats: %s", k, e)
            if back:
                try:
                    self.wheel_to(back)
                except Exception as e:  # noqa: BLE001
                    log.warning("zwo: turning the wheel back to %s: %s", back, e)
            if was_video and not self._video:
                self._start_video()
        head = "panel flats cancelled" if self._sweep_cancel.is_set() else "panel flats done" if not failed else "panel flats"
        self._sweep_msg = (head + (": " + "; ".join(done) if done else ": none taken")
                           + ("; failed: " + "; ".join(failed) if failed else ""))

    def fit_dark_model(self) -> None:
        if self.dark_lib is None:
            raise CameraError("no dark library (data directory)")
        if self._fitting:
            raise CameraError("already fitting the dark model")
        threading.Thread(target=self._fit, daemon=True, name="dark-model").start()

    def _fit(self) -> None:
        self._fitting = True
        prefix = self._sweep_msg + "; " if self._sweep_msg.startswith("dark sweep done") else ""
        try:
            masters = darkmodel.scan(self.dark_lib.dir / "sweeps")
            prog = darkmodel.FitProgress(lambda text: setattr(self, "_sweep_msg", prefix + text))
            model = darkmodel.fit(masters, offset=self.offset, progress=prog, adc_bits=self.adc_bits)
            model.save(darkmodel.model_path(self.dark_lib.dir, self.offset))
            self._sweep_msg = prefix + model.describe() + "; " + model.report
        except Exception as e:  # noqa: BLE001 - reported in the status
            self._sweep_msg = prefix + f"dark model not fitted: {e}"
        finally:
            self._fitting = False
        log.info("zwo: %s", self._sweep_msg)

    def roi_center(self) -> tuple[float, float]:
        """The ROI's centre in unbinned sensor pixels."""
        x, y, w, h = self.roi()
        b = int(self.v["bin"])
        return (x + (w - 1) / 2) * b, (y + (h - 1) / 2) * b

    def _enable_cooler(self, tmin: float = -40.0, tmax: float = 30.0, anti_dew: bool = True) -> None:
        """This camera has a cooler (and an anti-dew heater): offer them as settings."""
        self.has_cooler, self.has_anti_dew = True, anti_dew
        self.limits["target_temp_c"] = (float(tmin), float(tmax), 1)
        self.v.setdefault("target_temp_c", 0.0)
        self.v.setdefault("cooler", "off")
        if anti_dew:
            self.v.setdefault("anti_dew", "off")

    def settings(self) -> list[dict]:
        def num(name, label, unit):
            lo, hi, step = self.limits[name]
            return {"name": name, "label": label, "value": f"{self.v[name]:g}", "numeric": True, "min": lo, "max": hi, "step": step, "unit": unit}
        fw, fh = self.sensor[0] // int(self.v["bin"]), self.sensor[1] // int(self.v["bin"])
        rois = [r for r in ROI_PRESETS if r == "full" or (int(r.split("x")[0]) <= fw and int(r.split("x")[1]) <= fh)]
        return [
            num("exposure_ms", "Exposure", "ms"), num("gain", "Gain", ""), num("offset", "Offset", ""),
            {"name": "image_type", "label": "Format", "value": self.v["image_type"], "choices": self.types},
            {"name": "bin", "label": "Bin", "value": self.v["bin"], "choices": [str(b) for b in self.bins]},
            {"name": "roi", "label": "ROI", "value": self.v["roi"], "choices": rois},
            num("bandwidth", "USB", "%"),
        ] + ([
            {"name": "cooler", "label": "Cooler", "value": self.v["cooler"], "choices": ["off", "on"]},
            num("target_temp_c", "Target", "°C"),
        ] if self.has_cooler else []) + ([
            {"name": "anti_dew", "label": "Anti-dew", "value": self.v["anti_dew"], "choices": ["off", "on"]},
        ] if self.has_anti_dew else []) + [
            {"name": "dark", "label": "Dark", "value": self.v["dark"], "choices": ["on", "off"]},
            {"name": "flat", "label": "Flat", "value": self.v["flat"], "choices": ["on", "off"]},
        ]

    def set(self, name: str, value: str) -> None:
        if name == "dark_sweep":  # an action: masters through the blank (or capped) for the dark model
            self.dark_sweep(value)
            return
        if name == "panel_flats":  # an action: flats from a panel, per filter
            self.panel_flats(value)
            return
        if name == "dark_model":  # an action: fit the dark model to the sweeps
            self.fit_dark_model()
            return
        if (self._sweep is not None and self._sweep.is_alive() and threading.current_thread() is not self._sweep
                and name not in ("dark", "flat", "anti_dew")):
            raise CameraError("taking darks or flats: wait for them to finish (or cancel)")
        if name in ("dark", "flat"):
            if value not in ("on", "off"):
                raise CameraError(f"{name}: '{value}' not offered (on, off)")
            self.v[name] = value
            return
        if name in self.limits:
            try:
                x = float(value)
            except ValueError:
                raise CameraError(f"{name}: '{value}' is not a number") from None
            lo, hi, _ = self.limits[name]
            if not lo <= x <= hi:
                raise CameraError(f"{name}: {x:g} outside {lo:g}..{hi:g}")
            new = x
        elif name == "image_type" and value in self.types:
            new = value
        elif name == "bin" and value in [str(b) for b in self.bins]:
            new = value
        elif name == "roi" and value in ROI_PRESETS:
            new = value
        elif (name == "cooler" and self.has_cooler or name == "anti_dew" and self.has_anti_dew) and value in ("on", "off"):
            new = value
        else:
            raise CameraError(f"{name}: '{value}' not offered")
        was = self._video
        geometry = name in ("image_type", "bin", "roi")
        if geometry and self.recording:
            raise CameraError(f"stop recording before changing {name}")
        if was and geometry:
            self._stop_video()
        self.v[name] = new
        self._apply(name)
        if geometry:
            self.tracker.reacquire()
        if was and geometry:
            self._start_video()

    def battery(self) -> int:
        return -1

    def exposure_s(self) -> float:
        return self.v["exposure_ms"] / 1000

    def full_scale(self) -> float:
        return 255.0 if self.v["image_type"] in ("RAW8", "RGB24") else 65535.0

    def extra_status(self) -> dict:
        x, y, w, h = self.roi()
        out = {"fps": self._fps if self._video else 0.0, "dropped": self._dropped, "temperature_c": self._temperature,
               "roi": [x, y, w, h], "sensor_width": self.sensor[0], "sensor_height": self.sensor[1]}
        if self.has_cooler:
            self._update_cooler()
            out.update(has_cooler=True, cooler_on=self.v["cooler"] == "on", target_temp_c=float(self.v["target_temp_c"]),
                       cooler_power_pct=self._cooler_power, anti_dew=self.v.get("anti_dew") == "on",
                       temperature_c=self._temperature)
        if self._rec is not None:
            out.update(self._rec.status())
        out.update(self.tracker.status((x, y), (w, h), int(self.v["bin"])))
        out["roi_centered"] = self._center is None
        if self._spec_rec is not None:
            out.update(self._spec_rec.status())
        g = self.spectro
        if g is not None:
            hx, hy = g.home()
            out.update(spectrum_mode=True, grating=self.spectro_name, spectrum_home_x=hx, spectrum_home_y=hy,
                       spectrum_angle_deg=self._geom().angle_deg)
        return out

    # -- spectrum mode ----------------------------------------------------------------------
    def set_spectro(self, g: slitless.Grating | None, name: str = "") -> None:
        """A grating went into (g) or out of (None) the beam."""
        with self._spec_lock:
            changed = (g is None) != (self.spectro is None) or name != self.spectro_name
            self.spectro, self.spectro_name = g, name if g is not None else ""
            self._spec_acc, self._angles, self._angle = None, [], None
        # The zero order is compact, the spectra (the target's and the field stars') are long:
        # small detection blocks keep the tracker on the zero order.
        self.tracker.block = ZERO_ORDER_BLOCK if g is not None else None
        if changed and self.tracker.state != "off":
            self.tracker.reacquire()

    def _geom(self) -> slitless.Grating:
        g = self.spectro
        return g if self._angle is None or g is None else dataclasses.replace(g, angle_deg=self._angle)

    def _zero_order(self, frame: np.ndarray, info: dict) -> tuple[float, float] | None:
        """The zero order in frame px: the tracked target, or the brightest object."""
        if info.get("state") == "locked" and math.isfinite(info.get("x", math.nan)):
            return info["x"], info["y"]
        d = measure(frame, snr_min=8.0, block=ZERO_ORDER_BLOCK)
        if d is not None:
            info["zero_flux"] = d.flux
        return (d.x, d.y) if d is not None else None

    # -- spectrum integrations (specrec.py) ------------------------------------------------------
    def start_spec(self, directory, kind: str, meta: dict, max_s: float = 0.0, max_frames: int = 0) -> specrec.SpecRecorder:
        """Start recording an integration. Darks and flats switch the ROI to the full sensor
        (back afterwards: spec_cleanup)."""
        if self._spec_rec is not None and self._spec_rec.active:
            raise CameraError(f"a {self._spec_rec.kind} integration is running")
        if kind in ("object", "standard") and self.spectro is None:
            raise CameraError("no grating in the beam")
        if not self._video:
            self.set_liveview(True)
        if kind in ("dark", "flat") and self.v["roi"] != "full":
            self._spec_roi = self.v["roi"]
            self.set("roi", "full")
        g = self._geom()
        if self.spectro is not None:
            meta = {**meta, "grating": {"name": self.spectro_name, "lines_per_mm": g.lines_per_mm, "distance_mm": g.distance_mm,
                                        "angle_deg": g.angle_deg, "angle_measured": self._angle is not None,
                                        "wl_min_nm": g.wl_min_nm, "wl_max_nm": g.wl_max_nm, "focus_nm": g.focus_nm,
                                        "pixel_um": g.pixel_um}}
        x, y, w, h = self.roi()
        meta.update(camera=self.model, pixel_um=self.pixel_um, sensor=list(self.sensor), exposure_s=self.v["exposure_ms"] / 1000,
                    gain=self.v["gain"], offset=self.v["offset"], image_type=self.v["image_type"], bin=int(self.v["bin"]),
                    roi=[x, y, w, h], temperature_c=self._temperature if math.isfinite(self._temperature) else None,
                    full_scale=65535.0 if self.v["image_type"] == "RAW16" else 65280.0)
        self._spec_rec = specrec.SpecRecorder(Path(directory), kind, meta, max_s, max_frames)
        return self._spec_rec

    def stop_spec(self, reason: str = "stopped") -> specrec.SpecRecorder | None:
        rec = self._spec_rec
        if rec is not None and rec.active:
            rec.stop(reason)
        return rec

    def spec_cleanup(self) -> None:
        """After darks / flats: the ROI back to what it was (camera thread)."""
        rec = self._spec_rec
        if rec is not None and not rec.active and self._spec_roi is not None:
            roi, self._spec_roi = self._spec_roi, None
            try:
                self.set("roi", roi)
            except CameraError:
                pass

    def set_filter(self, name: str, kind: str) -> None:
        self.filter_kind, self.filter_name = kind, name

    def _spectrum_frame(self, frame: np.ndarray, info: dict, t_mid_ns: int) -> None:
        """Video thread, spectrum mode: extract this frame's spectrum and stack it."""
        g = self.spectro
        recording = self._spec_rec is not None and self._spec_rec.active
        if g is None or (self.on_spectrum is None and not self._angles_wanted() and not recording):
            return None
        z = self._zero_order(frame, info)
        info["zero"] = z
        if z is None:
            return None
        b = int(self.v["bin"])
        geom = self._geom()
        try:
            sp = slitless.extract(frame, z[0], z[1], geom, b)
        except Exception:  # noqa: BLE001 - never stop the video
            return z
        now = time.monotonic()
        with self._spec_lock:
            if self.spectro is not g:
                return z
            acc = self._spec_acc
            if acc is None or len(acc["flux"]) != len(sp["flux"]):
                acc = self._spec_acc = {"flux": np.zeros_like(sp["flux"]), "sky": np.zeros_like(sp["sky"]),
                                        "valid": np.ones(len(sp["flux"]), bool), "n": 0, "t": 0, "zero": [0.0, 0.0, 0.0],
                                        "wl": sp["wl_nm"], "frame_sum": None, "z": z}
            acc["flux"] += sp["flux"]
            acc["sky"] += sp["sky"]
            acc["valid"] &= sp["valid"]
            acc["n"] += 1
            acc["t"] += t_mid_ns
            ox, oy = info["roi"][0], info["roi"][1]
            acc["zero"][0] += (ox + z[0]) * b
            acc["zero"][1] += (oy + z[1]) * b
            # A stacked image around the spectrum for measuring its direction and width.
            if acc["frame_sum"] is None or acc["frame_sum"].shape != frame.shape[:2] or acc.get("roi") != tuple(info["roi"][:2]):
                acc["frame_sum"] = np.zeros(frame.shape[:2], np.float32)
                acc["frame_n"], acc["roi"], acc["z"] = 0, tuple(info["roi"][:2]), z
            if abs(z[0] - acc["z"][0]) < 3 and abs(z[1] - acc["z"][1]) < 3:
                acc["frame_sum"] += frame if frame.ndim == 2 else frame.mean(axis=2)
                acc["frame_n"] += 1
            if now - self._spec_t < SPECTRUM_EVERY_S:
                return z
            self._spec_t = now
            self._spec_acc = None
        n = acc["n"]
        fs = acc["frame_sum"]
        angle_now, sigma = None, float("nan")
        if fs is not None and acc["frame_n"] >= 1:
            img = fs / acc["frame_n"]
            angle_now = slitless.find_angle(img, acc["z"][0], acc["z"][1], geom, b,
                                            around=self._angle if self._angle is not None else None)
            sigma, _ = slitless.cross_sigma(img, acc["z"][0], acc["z"][1], geom, binning=b)
        if angle_now is not None:
            self._angles.append(angle_now)
            del self._angles[:-9]
            last = self._angles[-3:]
            if len(last) == 3 and max(abs((a - last[0] + 180) % 360 - 180) for a in last) < 0.6:
                self._angle = float(np.median(last))
        flux, sky = acc["flux"] / n, acc["sky"] / n
        noise = np.sqrt(np.clip(flux, 0, None) + 13 * np.clip(sky, 1, None)) / math.sqrt(n)
        snr = float(np.nanmedian(np.where(acc["valid"], flux / np.maximum(noise, 1e-6), np.nan))) if acc["valid"].any() else 0.0
        if self.on_spectrum:
            try:
                self.on_spectrum({"t_ns": acc["t"] // n, "frames": n, "exposure_s": self.v["exposure_ms"] / 1000,
                                  "wl_nm": acc["wl"], "flux": np.where(acc["valid"], flux, np.nan), "sky": sky,
                                  "zero_x": acc["zero"][0] / n, "zero_y": acc["zero"][1] / n, "angle_deg": self._geom().angle_deg,
                                  "cross_sigma_px": sigma, "focus_nm": g.focus_nm, "snr": snr, "grating": self.spectro_name})
            except Exception:  # noqa: BLE001
                pass
        return z

    def _angles_wanted(self) -> bool:
        return self._angle is None

    def spectrum_angle(self) -> float | None:
        """The measured dispersion direction, once steady (None before)."""
        return self._angle

    # -- focus -------------------------------------------------------------------------------
    def focus_measure(self, mode: str = "stars", wavelength_nm: float = 0.0, frames: int = 2,
                      donut_radius_px: float = 20.0) -> dict:
        """The autofocus metric (px) from the next frames (video is started if off): the
        median of the frames' metric. donut: the defocused stars of the frames' average, in
        sensor px (focusmetric.donuts)."""
        if not self._video:
            self.set_liveview(True)
        if mode == "spectrum" and self.spectro is None:
            raise CameraError("no grating in the beam")
        if mode == "donut":
            return self._donut_measure(frames, donut_radius_px)
        exp_s = self.v["exposure_ms"] / 1000
        with self._lock:
            seq = self._seq
        # Skip the frame being exposed now (it may straddle a focuser move).
        _f, _t, seq = self._latest_copy(after_seq=seq, timeout_s=exp_s * 3 + 5)
        vals, stars, snrs = [], 0, []
        b = int(self.v["bin"])
        full = self.full_scale()
        for _ in range(max(1, frames)):
            f, _t, seq = self._latest_copy(after_seq=seq, timeout_s=exp_s * 3 + 5)
            info = dict(self._copied_info)
            if mode == "spectrum":
                z = self._zero_order(f, info)
                if z is None:
                    continue
                sig, snr = slitless.cross_sigma(f, z[0], z[1], self._geom(), wavelength_nm or None, b)
                if math.isfinite(sig) and snr > 5:
                    vals.append(sig)
                    snrs.append(snr)
            else:
                r = focusmetric.star_hfr(f, saturation=0.98 * full)
                if r["ok"]:
                    vals.append(r["hfr"])
                    stars = max(stars, r["stars"])
                    snrs.append(r["snr"])
        if not vals:
            return {"ok": False, "metric": float("nan"), "stars": 0, "snr": 0.0, "frames": frames}
        return {"ok": True, "metric": float(np.median(vals)), "stars": stars, "snr": float(np.median(snrs)), "frames": len(vals)}

    def _donut_measure(self, frames: int, radius_px: float) -> dict:
        exp_s = self.v["exposure_ms"] / 1000
        with self._lock:
            seq = self._seq
        _f, _t, seq = self._latest_copy(after_seq=seq, timeout_s=exp_s * 3 + 5)
        acc, origin = None, None
        for _ in range(max(1, frames)):
            f, _t, seq = self._latest_copy(after_seq=seq, timeout_s=exp_s * 3 + 5)
            o = tuple(self._copied_info.get("roi", (0, 0))[:2])
            if origin is not None and o != origin:  # the ROI moved: start again from here
                acc = None
            origin = o
            f = (f if f.ndim == 2 else f.mean(axis=2)).astype(np.float32)
            acc = f if acc is None or acc.shape != f.shape else acc + f
        b = int(self.v["bin"])
        n = max(1, frames)
        ds = focusmetric.donuts(acc / n, radius_px / b, saturation=0.98 * self.full_scale())
        ox, oy = origin if origin and None not in origin else (0, 0)
        for d in ds:  # to unbinned sensor px
            d["x"], d["y"] = (d["x"] + ox) * b, (d["y"] + oy) * b
            for k in ("radius", "hole_radius", "dx", "dy"):
                d[k] *= b
        return {"ok": bool(ds), "metric": float(np.median([d["radius"] for d in ds])) if ds else float("nan"),
                "stars": len(ds), "snr": float(np.median([d["snr"] for d in ds])) if ds else 0.0, "frames": n,
                "donuts": ds, "sensor": list(self.sensor), "pixel_um": float(self.pixel_um)}

    # -- ROI tracking -----------------------------------------------------------------------
    def set_roi_track(self, on: bool, pick: tuple[float, float] | None = None, recenter: bool = False) -> None:
        """Start (acquiring the brightest object, or the one nearest pick: fractions of the
        ROI's width and height) or stop ROI tracking; recenter: move the ROI back to the
        sensor's centre. Applied by the video thread when video runs."""
        if pick is not None:
            x, y, w, h = self.roi()
            b = int(self.v["bin"])
            pick = ((x + pick[0] * w) * b, (y + pick[1] * h) * b)
        if self._video:
            self._track_cmd = (on, pick, recenter)
        else:
            self._do_track_cmd(on, pick, recenter, self._grabbed)

    def _do_track_cmd(self, on, pick, recenter, k) -> None:
        if on:
            self.tracker.start(pick)
        else:
            self.tracker.stop()
        if recenter:
            self._move_roi(None, k)

    def _move_roi(self, center, k: int) -> None:
        """Put the ROI centre at center (sensor px; None: the sensor's centre). Frame k is the
        last one read before the move."""
        old = self.roi()
        self._center = center
        x, y, w, h = self.roi()
        if (x, y) == old[:2]:
            return
        if self._video:
            self._set_start_pos(x, y)
            self._origin_hist.append((k + 1 + self.roi_latency_frames, x, y))
            del self._origin_hist[:-8]
        else:
            self._apply("roi")

    def _origin_at(self, k: int) -> tuple[int, int]:
        for first, x, y in reversed(self._origin_hist):
            if k >= first:
                return x, y
        return self._origin_hist[0][1:]

    # -- SER recording ----------------------------------------------------------------------
    @property
    def recording(self) -> bool:
        return self._rec is not None and not self._rec.done.is_set()

    def frame_shape(self) -> tuple[tuple, type]:
        """The shape and dtype of the video frames with the current settings."""
        _x, _y, w, h = self.roi()
        t = self.v["image_type"]
        return ((h, w, 3) if t == "RGB24" else (h, w)), (np.uint16 if t == "RAW16" else np.uint8)

    def start_record(self, directory: Path, stem: str, max_frames: int = 0, max_s: float = 0.0, on_done=None) -> Recorder:
        """Record the video stream (which must be running) to <directory>/<stem>_<format>_<w>x<h>.ser."""
        if self.recording:
            raise CameraError("still writing the last recording" if self._rec.stopping else "already recording")
        if not self._video:
            raise CameraError("start video before recording")
        shape, dtype = self.frame_shape()
        t = self.v["image_type"]
        color = "RGB" if t == "RGB24" else ("BAYER_RGGB" if self.color else "MONO")
        directory = Path(directory)
        directory.mkdir(parents=True, exist_ok=True)
        path = directory / f"{stem}_{t}_{shape[1]}x{shape[0]}_{self.v['exposure_ms']:g}ms.ser"
        try:
            self._rec = Recorder(path, shape, dtype, color, 16 if dtype == np.uint16 else 8, self.model,
                                 max_frames=max_frames, max_s=max_s, pool_bytes=self.record_buffer_bytes,
                                 min_free_bytes=self.record_min_free_bytes, on_done=on_done)
        except OSError as e:
            raise CameraError(f"cannot record to {path}: {e}") from None
        return self._rec

    def stop_record(self, reason: str = "stopped", wait_s: float = 0.0) -> Recorder | None:
        """Stop recording. The writer finishes the frames still queued in RAM afterwards (with
        a slow card, many seconds); wait_s > 0 waits for that."""
        rec = self._rec
        if rec is not None and not rec.done.is_set():
            rec.stop(reason)
            if wait_s:
                rec.wait(wait_s)
        return rec

    # -- video ------------------------------------------------------------------------------
    def set_liveview(self, on: bool) -> None:
        if on and not self._video:
            self._start_video()
        elif not on and self._video:
            self._stop_video()

    def _start_video(self) -> None:
        self._stop.clear()
        with self._lock:
            self._latest = None  # a frame from before (another ROI or format) must not be shown
            self._seq, self._fps = 0, 0.0
        x, y, _w, _h = self.roi()
        self._origin_hist, self._grabbed = [(0, x, y)], 0
        self._begin_video()
        self._video = True
        self._thread = threading.Thread(target=self._video_loop, daemon=True, name="zwo-video")
        self._thread.start()

    def _stop_video(self) -> None:
        self.stop_record("video stopped")
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=5)
        self._video = False
        self._end_video()

    def _video_loop(self) -> None:
        t_last, n = time.monotonic(), 0
        while not self._stop.is_set():
            self._grabbed += 1
            try:
                frame = self._grab_video_frame()
            except Exception:  # noqa: BLE001 - a timeout; the next one may succeed
                self._grabbed -= 1
                if self._stop.is_set():
                    break
                time.sleep(0.01)
                continue
            t_ns = time.time_ns()
            k = self._grabbed
            exp_ns = int(self.v["exposure_ms"] * 1_000_000)
            info = self._track(frame, k, t_ns - exp_ns // 2)
            if self.spectro is not None:
                self._spectrum_frame(frame, info, t_ns - exp_ns // 2)
            srec = self._spec_rec
            if srec is not None and srec.active:
                z = info.get("zero")
                zf = tr_flux = info.get("zero_flux", float("nan"))
                if info.get("state") == "locked" and self.tracker.last is not None:
                    zf = self.tracker.last.flux
                srec.offer(frame, t_ns - exp_ns // 2, (info["roi"][0], info["roi"][1]), z, self._geom() if self.spectro else None,
                           int(self.v["bin"]), exp_ns / NS, zf if zf is not None else tr_flux)
            rec = self._rec
            if rec is not None and not rec.stopping:
                # SER times are the start of each exposure (approximate: arrival minus exposure).
                rec.offer(frame, t_ns - exp_ns, (info["roi"][0], info["roi"][1], int(self.v["bin"]),
                                                 info["sensor_x"], info["sensor_y"], info["snr"], info["state"]))
            with self._lock:
                if self._latest is None or self._latest.shape != frame.shape or self._latest.dtype != frame.dtype:
                    self._latest = np.empty_like(frame)
                np.copyto(self._latest, frame)
                self._latest_t = t_ns
                self._latest_info = info
                self._seq += 1
            n += 1
            now = time.monotonic()
            if now - t_last >= 1.0:
                self._fps, t_last, n = n / (now - t_last), now, 0

    def _track(self, frame: np.ndarray, k: int, t_mid_ns: int) -> dict:
        """Tracking for frame k (video thread): measure, maybe move the ROI; the frame's info."""
        cmd, self._track_cmd = self._track_cmd, None
        if cmd is not None:
            self._do_track_cmd(*cmd, k - 1)
        ox, oy = self._origin_at(k)
        h, w = frame.shape[:2]
        b = int(self.v["bin"])
        tr = self.tracker
        info = {"roi": [ox, oy, w, h], "state": tr.state, "x": float("nan"), "y": float("nan"),
                "sensor_x": float("nan"), "sensor_y": float("nan"), "snr": float("nan")}
        if tr.state == "off":
            return info
        # Spectrum mode: the ROI covers the spectrum, the zero order near one end of it.
        g = self.spectro
        anchor = g.mid_offset() if g is not None else (0.0, 0.0)
        rc = self.roi_center()
        new = tr.update(frame, (ox, oy), b, t_mid_ns, (rc[0] - anchor[0], rc[1] - anchor[1]),
                        1 / self._fps if self._fps > 1 else 0.05)
        if new is not None:
            new = (new[0] + anchor[0], new[1] + anchor[1])
        info["state"] = tr.state
        if tr.last is not None and tr.misses == 0:
            d = tr.last
            info.update(x=d.x, y=d.y, sensor_x=ox + d.x, sensor_y=oy + d.y, snr=d.snr)
            if self.on_measure:
                cx, cy = self.sensor[0] / b / 2 - 0.5, self.sensor[1] / b / 2 - 0.5
                if g is not None:  # relative to where the zero order should be
                    hx, hy = g.home()
                    cx, cy = cx + hx / b, cy + hy / b
                try:
                    self.on_measure({"t_ns": t_mid_ns, "state": tr.state, "x": ox + d.x, "y": oy + d.y,
                                     "dx": ox + d.x - cx, "dy": oy + d.y - cy, "roi": [ox, oy, w, h], "bin": b,
                                     "flux": d.flux, "snr": d.snr, "vx": float(tr.vel[0]) / b, "vy": float(tr.vel[1]) / b,
                                     "pixel_um": self.pixel_um * b})
                except Exception:  # noqa: BLE001 - a subscriber problem must not stop the video
                    pass
        if new is not None:
            self._move_roi(new, k)
        return info

    def _latest_copy(self, after_seq: int = -1, timeout_s: float = 5.0):
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            with self._lock:
                if self._latest is not None and self._seq > after_seq:
                    self._copied_info = dict(self._latest_info)
                    return self._latest.copy(), self._latest_t, self._seq
            time.sleep(0.002)
        raise CameraError("no frame from the camera")

    def _display(self, frame: np.ndarray) -> np.ndarray:
        if frame.ndim == 2 and self.color and self.v["image_type"] != "RGB24":
            return superpixel_rgb(frame, self.display_wb, self.full_scale())
        return frame

    def preview_array(self):
        """The latest live frame for display, and its full scale."""
        if not self._video:
            raise CameraError("live view is off")
        frame, _t, _s = self._latest_copy(timeout_s=max(2.0, self.v["exposure_ms"] / 1000 * 2 + 1))
        self.preview_info = self._copied_info
        return self._display(self.calibrate(frame, self._origin_of(self._copied_info))), self.full_scale()

    def _origin_of(self, info: dict):
        """A frame's ROI origin (binned px) from its info, or None (centred)."""
        r = info.get("roi") if info else None
        return (int(r[0]), int(r[1])) if r and r[0] is not None else None

    def capture(self, bulb_s: float, abort: threading.Event, download_raw: bool) -> Shot:
        """One frame at full bit depth, as FITS: the next video frame while streaming, else a
        single exposure."""
        exp_s = self.v["exposure_ms"] / 1000
        if self._video:
            with self._lock:
                seq = self._seq
            frame, t_end, _ = self._latest_copy(after_seq=seq, timeout_s=exp_s * 2 + 5)
            origin = self._copied_info.get("roi", [None, None])[:2]
            note = "from the video stream"
        else:
            frame = self._snapshot(abort)
            t_end = time.time_ns()
            origin = [None, None]
            note = "single exposure"
        t_start = t_end - int(exp_s * NS)
        x, y, w, h = self.roi()
        if origin[0] is not None:
            x, y = origin
        b = int(self.v["bin"])
        hdr = {
            "DATE-OBS": time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(t_start / NS)) + f".{t_start % NS // 1_000_000:03d}",
            "EXPTIME": exp_s, "GAIN": float(self.v["gain"]), "OFFSET": float(self.v["offset"]),
            "XBINNING": b, "YBINNING": b, "XPIXSZ": self.pixel_um * b, "YPIXSZ": self.pixel_um * b,
            "XORGSUBF": x, "YORGSUBF": y, "INSTRUME": self.model, "IMAGETYP": "Light Frame",
            "TIMESYS": "UTC", "TIMENOTE": "approximate: frame arrival minus exposure",
        }
        if math.isfinite(self._temperature):
            hdr["CCD-TEMP"] = round(self._temperature, 1)
        if self.color and frame.ndim == 2:
            hdr.update({"BAYERPAT": "RGGB", "XBAYROFF": 0, "YBAYROFF": 0})
        if self.filter_name:
            hdr["FILTER"] = self.filter_name
        hdr.update(self.calib_headers())  # the file stays raw; the dark and flat the preview has applied
        name = f"{self.v['image_type']}_{w}x{h}_{self.v['exposure_ms']:g}ms.fits"
        bits = 8 if frame.dtype == np.uint8 else 16
        shown = self.calibrate(frame, (x, y))
        return Shot(files=[(name, fits_bytes(frame, hdr))], preview_array=self._display(shown), full_scale=self.full_scale(),
                    gain=float(self.v["gain"]), bit_depth=bits, note=note)

    # Implemented by the backends.
    def _update_cooler(self) -> None: ...  # read the temperature and cooler power
    def _apply(self, name: str) -> None: ...
    def _begin_video(self) -> None: ...
    def _end_video(self) -> None: ...
    def _grab_video_frame(self) -> np.ndarray: ...
    def _snapshot(self, abort: threading.Event) -> np.ndarray: ...
    def _set_start_pos(self, x: int, y: int) -> None: ...


# -- simulator --------------------------------------------------------------------------------
class ZwoSimBackend(_ZwoBase):
    """An ASI224MC (or ASI533MM) on the C8: stars, sky glow and a target, with photon and read
    noise. The target is a bright extended satellite that drifts across the sensor (up to ~350
    px from the centre, ~100 px/s) unless a sky model says where it really is (sky: SimSky),
    and then a star for slow targets (sky_kind). Gain is in the SDK's 0.1 dB units (e/ADU =
    3.6 * 10^(-gain / 200)); 12-bit ADC. ROI moves reach the frames roi_latency_frames later,
    like a real camera's pipeline. optics (focuser.SimOptics.state) gives the defocus and the
    image shift; with a grating set (set_spectro) every object shows its zero order (20 % of
    its light) and first-order spectrum, each wavelength blurred by its own defocus."""

    simulated = True
    MAX_FPS = 60  # the simulator's own limit (frames are computed in numpy)
    SEEING_PX = 1.6  # star sigma in unbinned px when in focus
    ZERO_ORDER = 0.2
    FIRST_ORDER = 0.6

    def __init__(self, seed: int = 7, model: str = "ASI224MC"):
        super().__init__()
        mono = "533" in model.upper()
        self.model = "ZWO ASI533MM Pro (simulated)" if mono else "ZWO ASI224MC (simulated)"
        if mono:
            self.sensor, self.pixel_um, self.color, self.bins = (3008, 3008), 3.76, False, [1, 2, 4]
            self.types = ["RAW8", "RAW16"]
            self._enable_cooler()
        self._temperature = 24.5
        self.ambient_c = 24.5
        self.time_scale = 1.0  # tests: single exposures take this fraction of their time
        self.panel_e_ms: float | None = None  # a panel on the aperture: its light, e-/ms per pixel (0: switched off)
        self._cool_t = time.monotonic()
        rng = np.random.default_rng(seed)
        w, h = self.sensor
        n = int(60 * w * h / (1304 * 976))
        # Field stars: position (unbinned px) and peak brightness (e-/px/ms when in focus).
        self._stars = np.stack([rng.uniform(0, w, n), rng.uniform(0, h, n), 10 ** rng.uniform(1.0, 2.2, n)], axis=1)
        # Hot pixels: a fixed pattern of dark current (e-/s), as dark frames show.
        nh = int(0.0005 * w * h)
        self._hot = np.stack([rng.integers(0, w, nh), rng.integers(0, h, nh)], axis=1)
        self._hot_rate = (10 ** rng.uniform(1.5, 3.5, nh)).astype(np.float32)
        self._rng = rng
        self._t0 = time.monotonic()
        self._next = 0.0
        self.drift = (350.0, 250.0)  # the target's slow excursion from the sensor centre, px
        # While the mount tracks: the target's offset from the boresight (unbinned px) where it
        # really is (simsky.SimSky.offset_px), or None to drift as above.
        self.sky = None
        self.sky_kind = None         # () -> the tracked target's kind (simsky.SimSky.kind)
        self.optics = None           # () -> {"defocus_um", "shift_px"} (focuser.SimOptics.state)
        self.f_ratio = 6.3
        self.star_flux = 5000.0      # e-/ms in a star target (all orders)
        self.angle_error_deg = 1.0   # the real dispersion direction minus the configured one
        self._field = (0, 0)  # the star field's shift (px) while the sky model is active
        self._bayer = None
        if self.color:
            bayer = np.ones((h, w), np.float32)
            bayer[0::2, 0::2], bayer[1::2, 1::2] = 0.8, 0.65
            self._bayer = bayer

    def open(self) -> str:
        return self.model

    # The simulated cooler: the sensor approaches the target (on; at most 35 degC below the
    # ambient) or the ambient (off) with a 60 s time constant; the power follows the load.
    COOL_TAU_S, COOL_MAX_DELTA = 60.0, 35.0

    def _update_cooler(self) -> None:
        now = time.monotonic()
        dt, self._cool_t = now - self._cool_t, now
        on = self.v.get("cooler") == "on"
        goal = max(float(self.v["target_temp_c"]), self.ambient_c - self.COOL_MAX_DELTA) if on else self.ambient_c
        self._temperature = goal + (self._temperature - goal) * math.exp(-dt / self.COOL_TAU_S)
        self._cooler_power = min(100.0, max(0.0, 100 * (self.ambient_c - self._temperature) / self.COOL_MAX_DELTA)) if on else 0.0

    def close(self) -> None:
        if self._video:
            self._stop_video()
        self.stop_record("camera closed", wait_s=300)

    def target_xy(self, t: float | None = None) -> tuple[float, float]:
        """Where the simulated target is (unbinned sensor px) at monotonic time t."""
        w, h = self.sensor
        if self.sky is not None and t is None:
            try:
                off = self.sky()
            except Exception:  # noqa: BLE001 - the sky model must not stop the video
                off = None
            self._field = (int(round(off[2])), int(round(off[3]))) if off is not None else (0, 0)
            if off is not None:  # plus ~0.4 px of seeing jitter
                return (w / 2 - 0.5 + off[0] + float(self._rng.normal(0, 0.4)),
                        h / 2 - 0.5 + off[1] + float(self._rng.normal(0, 0.4)))
        t = (time.monotonic() if t is None else t) - self._t0
        return (w / 2 + self.drift[0] * math.sin(0.2 * t) + 30 * math.sin(0.7 * t),
                h / 2 + self.drift[1] * math.sin(0.15 * t + 1.0) + 20 * math.cos(0.9 * t) - self.drift[1] * math.sin(1.0))

    def _kind(self) -> str:
        try:
            k = self.sky_kind() if (self.sky_kind and self.sky is not None) else None
        except Exception:  # noqa: BLE001
            k = None
        return "satellite" if k in (None, "", "tle", "aircraft") else "star"

    @staticmethod
    def _blob(e: np.ndarray, cx: float, cy: float, flux: float, sig: float) -> None:
        """Add a Gaussian of total flux at (cx, cy) (frame px, sigma px) to e."""
        r = int(math.ceil(4 * sig)) + 1
        h, w = e.shape
        x0, x1, y0, y1 = max(int(cx) - r, 0), min(int(cx) + r + 1, w), max(int(cy) - r, 0), min(int(cy) + r + 1, h)
        if x0 >= x1 or y0 >= y1:
            return
        xx = (np.arange(x0, x1, dtype=np.float32) - cx)[None, :]
        yy = (np.arange(y0, y1, dtype=np.float32) - cy)[:, None]
        e[y0:y1, x0:x1] += (flux / (2 * math.pi * sig * sig)) * np.exp(-(xx * xx + yy * yy) / (2 * sig * sig))

    def _donut(self, e: np.ndarray, cx: float, cy: float, flux: float, defocus_um: float, b: int,
               opt: dict | None, u: float, v: float) -> bool:
        """Add a defocused star (the pupil: a disc around the secondary's shadow, edges blurred
        by the seeing) at (cx, cy) (frame px) if the defocus makes one; u, v: its place on the
        sensor (per half width) for the field coma and the tilt. False: in focus enough for
        a Gaussian."""
        tx, ty = opt.get("tilt_um", (0.0, 0.0)) if opt else (0.0, 0.0)
        dz = defocus_um + tx * u + ty * v
        R = abs(dz) / self.f_ratio / self.pixel_um / 2 / b
        s = self.SEEING_PX / b
        if R < 3 * s:
            return False
        kx, ky = opt.get("collim", (0.0, 0.0)) if opt else (0.0, 0.0)
        kc = opt.get("field_coma", 0.0) if opt else 0.0
        eps = opt.get("obstruction", 0.36) if opt else 0.36
        hx, hy = (kx + kc * u) * R, (ky + kc * v) * R
        r = int(math.ceil(R * 1.3 + 4 * s)) + 1
        h, w = e.shape
        x0, x1, y0, y1 = max(int(cx) - r, 0), min(int(cx) + r + 1, w), max(int(cy) - r, 0), min(int(cy) + r + 1, h)
        if x0 >= x1 or y0 >= y1:
            return True
        xx = (np.arange(x0, x1, dtype=np.float32) - cx)[None, :]
        yy = (np.arange(y0, y1, dtype=np.float32) - cy)[:, None]
        outer = 1 / (1 + np.exp(-1.7 * (R - np.hypot(xx, yy)) / s))
        inner = 1 / (1 + np.exp(-1.7 * (np.hypot(xx - hx, yy - hy) - eps * R) / s))
        d = outer * inner
        area = math.pi * R * R * (1 - eps * eps)
        e[y0:y1, x0:x1] += (flux / area) * d
        return True

    def _sigma(self, defocus_um: float, b: int) -> float:
        """Image sigma (frame px) for a defocus: seeing plus the blur disc (diameter defocus/N),
        as wide as gives the half-flux radius of the C8's pupil (a ring with a 36 % obstruction:
        0.364 of the diameter; a Gaussian's is 1.2533 sigma), so the V-curve runs on smoothly
        into the donuts (_donut) far from focus."""
        disc = abs(defocus_um) / self.f_ratio / self.pixel_um
        return math.hypot(self.SEEING_PX, disc * 0.364 / 1.2533) / b

    def _spectrum(self, e, cx, cy, flux, kind, defocus_um, g, b, sx, sy) -> None:
        """The first order of a source whose zero order is at (cx, cy) (frame px)."""
        wl = np.arange(max(g.wl_min_nm - 20, 340), min(g.wl_max_nm + 30, 1050), 0.5)
        wts = slitless.source_spectrum(wl, "star" if kind == "star" else "sun")
        wts = wts / wts.sum() * flux * self.FIRST_ORDER
        a = math.radians(g.angle_deg + self.angle_error_deg)
        c, n = math.cos(a), math.sin(a)
        s = g.s_of(wl, b)
        dz = g.focus_shift_um(wl)
        h, w = e.shape
        for si, fl, d in zip(s, wts, dz):
            x, y = cx + si * c, cy + si * n
            if -20 <= x < w + 20 and -20 <= y < h + 20:
                self._blob(e, x, y, float(fl), self._sigma(defocus_um - float(d), b))

    def _frame(self, origin: tuple[int, int] | None = None) -> np.ndarray:
        x, y, w, h = self.roi()
        if origin is not None:
            x, y = origin
        b = int(self.v["bin"])
        exp_ms = self.v["exposure_ms"]
        sx, sy, sw, sh = x * b, y * b, w * b, h * b
        # The target first: with the sky model it also says where the star field is.
        tx, ty = self.target_xy()
        fx, fy = self._field
        opt = None
        if self.optics is not None:
            try:
                opt = self.optics()
            except Exception:  # noqa: BLE001
                opt = None
        defocus = opt["defocus_um"] if opt else 0.0
        shx, shy = opt["shift_px"] if opt else (0.0, 0.0)
        g = self.spectro
        dark = self.filter_kind == "dark"
        e = np.full((h, w), 0.0 if dark else 2.0 * b * b, np.float32)  # sky, e-/ms per (binned) px
        panel = self.panel_e_ms is not None and not dark
        if panel:  # a flat panel on the aperture: even light through the optics' response, no stars
            e = self.panel_response(sx, sy, sw, sh, b) * np.float32(self.panel_e_ms * b * b)
        hx, hy = self._hot[:, 0], self._hot[:, 1]
        hin = (hx >= sx) & (hx < sx + sw) & (hy >= sy) & (hy < sy + sh)
        np.add.at(e, ((hy[hin] - sy) // b, (hx[hin] - sx) // b), self._hot_rate[hin] / 1000.0)
        sig = self._sigma(defocus, b)
        W, H = self.sensor
        # Field stars: positions move with the pointing (wrapping round the sensor).
        px = (self._stars[:, 0] + fx + shx) % W
        py = (self._stars[:, 1] + fy + shy) % H
        flux = self._stars[:, 2] * 2 * math.pi * self.SEEING_PX ** 2
        reach = 40 * b + (float(g.s_of(g.wl_max_nm)) if g is not None else 0)
        near = (px > sx - reach) & (px < sx + sw + reach) & (py > sy - reach) & (py < sy + sh + reach) & (not dark) & (not panel)
        idx = np.nonzero(near)[0]
        bright = set(idx[np.argsort(flux[idx])[::-1][:6]].tolist()) if g is not None else set()
        for i in idx:
            cx, cy = (px[i] - sx) / b, (py[i] - sy) / b
            if g is None:
                if not self._donut(e, cx, cy, float(flux[i]), defocus, b, opt, (px[i] - W / 2) / (W / 2), (py[i] - H / 2) / (W / 2)):
                    self._blob(e, cx, cy, float(flux[i]), sig)
            else:
                self._blob(e, cx, cy, float(flux[i]) * self.ZERO_ORDER, sig)
                if i in bright:
                    self._spectrum(e, cx, cy, float(flux[i]), "star", defocus, g, b, sx, sy)
        cx, cy = (tx + shx - sx) / b, (ty + shy - sy) / b
        if dark or panel:
            pass
        elif self._kind() == "star":
            if g is None:
                if not self._donut(e, cx, cy, self.star_flux, defocus, b, opt, (tx + shx - W / 2) / (W / 2), (ty + shy - H / 2) / (W / 2)):
                    self._blob(e, cx, cy, self.star_flux, sig)
            else:
                self._blob(e, cx, cy, self.star_flux * self.ZERO_ORDER, sig)
                self._spectrum(e, cx, cy, self.star_flux, "star", defocus, g, b, sx, sy)
        else:
            # The satellite: a body and solar panels (computed in a small window around it).
            k = sig * b / self.SEEING_PX
            ccx, ccy = tx + shx - sx, ty + shy - sy
            ee = np.zeros((sh, sw), np.float32) if b > 1 else e
            x0, x1 = max(int(ccx) - int(90 * k), 0), min(int(ccx) + int(90 * k), sw)
            y0, y1 = max(int(ccy) - int(24 * k), 0), min(int(ccy) + int(24 * k), sh)
            frac = self.ZERO_ORDER if g is not None else 1.0
            if x0 < x1 and y0 < y1:
                xx = (np.arange(x0, x1, dtype=np.float32) - ccx)[None, :]
                yy = (np.arange(y0, y1, dtype=np.float32) - ccy)[:, None]
                ee[y0:y1, x0:x1] += frac * 1500 / k ** 2 * np.exp(-(xx**2 / (50 * k * k) + yy**2 / (18 * k * k)))
                ee[y0:y1, x0:x1] += frac * 800 / k ** 2 * np.exp(-(xx**2 / (900 * k * k) + yy**2 / (4 * k * k))) * (np.abs(xx) > 6 * k)
            if b > 1:
                e += ee.reshape(h, b, w, b).sum(axis=(1, 3))
            if g is not None:
                self._spectrum(e, cx, cy, 1500 * 2 * math.pi * 6 + 800 * 2 * math.pi * 30, "sun", defocus, g, b, sx, sy)
        e *= exp_ms * (self._bayer_bin(sx, sy, sw, sh, b) if self.color else 1.0)
        noise = self._rng.standard_normal(e.shape, dtype=np.float32)
        noise *= np.sqrt(e + 4.0)  # photons + 2 e- read noise
        e += noise
        egain = 3.6 * 10 ** (-self.v["gain"] / 200)
        adu = np.clip(e / egain + self.v["offset"] * 4, 0, 4095)
        t_ = self.v["image_type"]
        if t_ == "RAW16":
            return (adu.astype(np.uint16) << 4)
        a8 = (adu / 16).astype(np.uint8)
        if t_ == "RGB24":
            return superpixel_rgb(a8).repeat(2, 0).repeat(2, 1)[:h, :w] if self.color else np.repeat(a8[..., None], 3, -1)
        return a8

    def panel_response(self, sx=0, sy=0, sw=None, sh=None, b=1) -> np.ndarray:
        """What a flat of the simulated C8 should measure (unbinned window, binned by b): light
        falling to 85 % at the corners, a dust donut (a ring 3 % deep, 16 % of the sensor across) and 0.5 % rms pixel
        to pixel. Fixed: tests compare flats with it."""
        W, H = self.sensor
        if getattr(self, "_resp", None) is None or self._resp.shape != (H, W):
            rng = np.random.default_rng(1533)
            y, x = np.mgrid[0:H, 0:W].astype(np.float32)
            r2 = ((x - 0.51 * W) ** 2 + (y - 0.49 * H) ** 2) / ((0.5 * W) ** 2 + (0.5 * H) ** 2)
            dr = np.hypot(x - 0.3 * W, y - 0.62 * H)
            donut = 0.03 * np.exp(-(((dr - 0.08 * min(W, H)) / (0.02 * min(W, H))) ** 2))
            self._resp = ((1 - 0.15 * r2 - donut) * (1 + 0.005 * rng.standard_normal((H, W)))).astype(np.float32)
        sw = W if sw is None else sw
        sh = H if sh is None else sh
        m = self._resp[sy:sy + sh, sx:sx + sw]
        return m if b == 1 else m.reshape(sh // b, b, sw // b, b).mean(axis=(1, 3))

    def _bayer_bin(self, sx, sy, sw, sh, b):
        m = self._bayer[sy:sy + sh, sx:sx + sw]
        return m if b == 1 else m.reshape(sh // b, b, sw // b, b).mean(axis=(1, 3))

    def _interval(self) -> float:
        x, y, w, h = self.roi()
        bpp = 2 if self.v["image_type"] == "RAW16" else 3 if self.v["image_type"] == "RGB24" else 1
        usb = 2.0e8 * self.v["bandwidth"] / 100  # bytes/s; full-frame RAW8 ~150 fps on a real ASI224
        return max(self.v["exposure_ms"] / 1000, w * h * bpp / usb, 1 / self.MAX_FPS)

    def _grab_video_frame(self) -> np.ndarray:
        now = time.monotonic()
        wait = self._next - now
        if wait > 0 and self._stop.wait(wait):
            raise CameraError("stopped")
        self._next = max(self._next, now) + self._interval()
        return self._frame(self._origin_at(self._grabbed))

    def _snapshot(self, abort: threading.Event) -> np.ndarray:
        abort.wait(min(self.v["exposure_ms"] / 1000, 30) * self.time_scale)
        return self._frame()


# -- the real camera --------------------------------------------------------------------------
class ZwoSdkBackend(_ZwoBase):
    """A ZWO camera through the ASI SDK (libASICamera2) and `zwoasi`."""

    simulated = False

    def __init__(self, sdk_lib: str, camera: str = "", exclude: str = ""):
        super().__init__()
        self.want, self.exclude = camera, exclude  # pick_camera: which camera, which to leave alone
        # The real camera starts in RAW16: the sensor's full depth (RAW8 keeps only the top 8
        # bits, so dim frames and darks come out as 0s and 1s).
        self.v["image_type"] = "RAW16"
        try:
            import zwoasi as asi
        except ImportError as e:
            raise CameraError("zwoasi is not installed: pip install 'maxmount-svc[zwo]'") from e
        self.asi = asi
        self.sdk_lib = sdk_lib
        self.cam = None
        self._buf: bytearray | None = None
        self._ctl_ids: dict[str, int] = {}

    def open(self) -> str:
        asi = self.asi
        try:
            asi.init(self.sdk_lib)
        except asi.ZWO_Error as e:
            if "already" not in str(e).lower():
                raise CameraError(f"ASI SDK {self.sdk_lib}: {e}") from None
        except OSError as e:
            raise CameraError(f"cannot load the ASI SDK library '{self.sdk_lib}' ({e}); set cameras.zwo.sdk_lib") from None
        cam = asi.Camera(pick_camera(asi.list_cameras(), self.want, self.exclude))
        info = cam.get_camera_property()
        self.model = str(info.get("Name", "ZWO"))
        self.sensor = (int(info["MaxWidth"]), int(info["MaxHeight"]))
        self.pixel_um = float(info.get("PixelSize", 3.75))
        self.adc_bits = int(info.get("BitDepth", 12) or 12)  # the ASI533MM: 14
        self.color = bool(info.get("IsColorCam", True))
        self.bins = [int(b) for b in info.get("SupportedBins", [1, 2]) if b]
        fmts = {asi.ASI_IMG_RAW8: "RAW8", asi.ASI_IMG_RAW16: "RAW16", asi.ASI_IMG_RGB24: "RGB24"}
        self.types = [fmts[f] for f in info.get("SupportedVideoFormat", []) if f in fmts] or ["RAW8", "RAW16"]
        if not self.color and "RGB24" in self.types:
            self.types.remove("RGB24")
        ctl = cam.get_controls()
        for key, name in (("gain", "Gain"), ("offset", "Offset"), ("bandwidth", "BandWidth")):
            c = ctl.get(name) or (ctl.get("Brightness") if key == "offset" else None)
            if c:
                self.limits[key] = (float(c["MinValue"]), float(c["MaxValue"]), 1)
                self.v[key] = min(max(self.v[key], self.limits[key][0]), self.limits[key][1])
        if "Exposure" in ctl:
            c = ctl["Exposure"]
            self.limits["exposure_ms"] = (c["MinValue"] / 1000, c["MaxValue"] / 1000, 0.001)
        self.cam = cam
        self._ctl = ctl
        self._ctl_ids = {name: int(c["ControlType"]) for name, c in ctl.items()}
        for name in ("gain", "offset", "bandwidth", "exposure_ms", "roi"):
            self._apply(name)
        if info.get("IsCoolerCam") and "CoolerOn" in ctl:
            t = ctl.get("TargetTemp") or {"MinValue": -40, "MaxValue": 30}
            self._enable_cooler(t["MinValue"], t["MaxValue"], anti_dew="AntiDewHeater" in ctl)
            # Keep what the camera is doing (it may still be cooling from an earlier session).
            try:
                self.v["cooler"] = "on" if cam.get_control_value(self._ctl_ids["CoolerOn"])[0] else "off"
                if "TargetTemp" in ctl:
                    self.v["target_temp_c"] = float(cam.get_control_value(self._ctl_ids["TargetTemp"])[0])
                if self.has_anti_dew:
                    self.v["anti_dew"] = "on" if cam.get_control_value(self._ctl_ids["AntiDewHeater"])[0] else "off"
            except asi.ZWO_Error:
                pass
        self._read_temperature()
        return self.model

    def close(self) -> None:
        if self._video:
            self._stop_video()
        self.stop_record("camera closed", wait_s=300)
        if self.cam is not None:
            try:
                self.cam.close()
            except Exception:  # noqa: BLE001
                pass
            self.cam = None

    def _read_temperature(self) -> None:
        try:
            self._temperature = self.cam.get_control_value(self.asi.ASI_TEMPERATURE)[0] / 10
            if self.has_cooler:
                self._cooler_power = float(self.cam.get_control_value(self.asi.ASI_COOLER_POWER_PERC)[0])
        except Exception:  # noqa: BLE001
            pass

    def _update_cooler(self) -> None:
        if self.cam is not None:
            self._read_temperature()

    def settings(self) -> list[dict]:
        if self.cam is not None and not self._video:
            self._read_temperature()
        return super().settings()

    def _apply(self, name: str) -> None:
        asi, cam = self.asi, self.cam
        if cam is None:
            return
        try:
            if name == "gain":
                cam.set_control_value(asi.ASI_GAIN, int(self.v["gain"]))
            elif name == "offset":
                cam.set_control_value(getattr(asi, "ASI_OFFSET", asi.ASI_BRIGHTNESS), int(self.v["offset"]))
            elif name == "bandwidth":
                cam.set_control_value(asi.ASI_BANDWIDTHOVERLOAD, int(self.v["bandwidth"]))
            elif name == "exposure_ms":
                cam.set_control_value(asi.ASI_EXPOSURE, int(round(self.v["exposure_ms"] * 1000)))
            elif name == "cooler":
                cam.set_control_value(asi.ASI_COOLER_ON, 1 if self.v["cooler"] == "on" else 0)
                if self.v["cooler"] == "on":  # the target too, in case the camera lost it
                    cam.set_control_value(asi.ASI_TARGET_TEMP, int(round(self.v["target_temp_c"])))
            elif name == "target_temp_c":
                cam.set_control_value(asi.ASI_TARGET_TEMP, int(round(self.v["target_temp_c"])))
            elif name == "anti_dew":
                # ASI_ANTI_DEW_HEATER (21 in ASICamera2.h; zwoasi has no name for it).
                cam.set_control_value(self._ctl_ids.get("AntiDewHeater", 21), 1 if self.v["anti_dew"] == "on" else 0)
            else:  # image_type, bin, roi
                x, y, w, h = self.roi()
                it = {"RAW8": asi.ASI_IMG_RAW8, "RAW16": asi.ASI_IMG_RAW16, "RGB24": asi.ASI_IMG_RGB24}[self.v["image_type"]]
                cam.set_roi(start_x=x, start_y=y, width=w, height=h, bins=int(self.v["bin"]), image_type=it)
                # Raw formats at unity white balance; the camera's RGB24 with its own.
                self.display_wb = set_white_balance(cam, getattr(self, "_ctl", {}), unity=self.v["image_type"] != "RGB24")
                bpp = {"RAW8": 1, "RAW16": 2, "RGB24": 3}[self.v["image_type"]]
                self._buf = bytearray(w * h * bpp)  # reused for every frame
        except asi.ZWO_Error as e:
            raise CameraError(f"{name}: {e}") from None

    def _set_start_pos(self, x: int, y: int) -> None:
        """Move the ROI while video runs (ASISetStartPos; the size stays)."""
        self.cam.set_roi_start_position(x, y)

    def _begin_video(self) -> None:
        self.cam.start_video_capture()

    def _end_video(self) -> None:
        try:
            self._dropped = int(self.cam.get_dropped_frames())
            self.cam.stop_video_capture()
        except Exception:  # noqa: BLE001
            pass

    def _grab_video_frame(self) -> np.ndarray:
        timeout_ms = int(self.v["exposure_ms"] * 2 + 500)
        a = self.cam.capture_video_frame(buffer_=self._buf, timeout=timeout_ms)
        try:
            self._dropped = int(self.cam.get_dropped_frames())
        except Exception:  # noqa: BLE001
            pass
        return self._fix(a)

    def _snapshot(self, abort: threading.Event) -> np.ndarray:
        return self._fix(self.cam.capture(buffer_=self._buf))

    def _fix(self, a: np.ndarray) -> np.ndarray:
        if a.ndim == 3:
            a = a[..., ::-1]  # the SDK's RGB24 is BGR
        return a

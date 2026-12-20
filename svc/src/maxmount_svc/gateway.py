# SPDX-License-Identifier: GPL-3.0-or-later
"""GUI gateway (`mount-svc gui`): serves the web GUI and bridges a WebSocket to Zenoh.

The browser never talks to Zenoh, mount-rt or mount-svc directly; this is the one place where
authentication and a single-controller lock will go. For now it is meant for the local network
only (no authentication): bind it to the observatory LAN, and use a VPN for remote access.

WebSocket messages (JSON):
  server -> client
    {"type": "hello", ...}            site, axes, limits, park position, tracking settings
    {"type": "telemetry", ...}        10 Hz: drive states, axis angles, sky position, loop, bus
    {"type": "status", ...}           mount-svc ServiceStatus (2 Hz)
    {"type": "groundtrack", ...}      sub-satellite track and visibility radius for the target
    {"type": "reply", "id", "ok", "message", "data"}
  client -> server
    {"type": "request", "id", "op", "args"}
      op: target (TargetCommand as JSON), stop, hold, park, tle_names,
          passes {group, names | all, hours, min_max_el_deg}, pass_plan {name, line1, line2, rise_ns, set_ns},
          pass_preview {name, line1, line2, rise_ns, culmination_ns, set_ns} (ground track + sky path),
          conjunctions {hours, max_range_km, lighting, max_mag, coorbiting} (SOCRATES, visible from the site),
          aircraft {max_range_km, show, selected} (local ADS-B receiver: list, map, sky, the selected one's path),
          set_imaging {profile} (the active narrow-field imaging profile; broadcast as {"type": "imaging"}),
          camera {camera_id, set {name, value} | capture {bulb_s} | liveview | save_to | stretch | scale | abort
                  | record {on, duration_s, max_frames} | roi_track {on, x, y, recenter} | solve {search_radius_deg, hint_az_deg, hint_el_deg, frame_t_ns, id}
                  | save_spectrum {seconds}}
            (to camera/<id>/cmd; status arrives as {"type": "camera"}, frames as {"type": "camframe"}),
          focuser {id, move_to | move_by | stop | abort | autofocus {mode, wavelength_nm, points, step, collimation}
                   | auto_refocus | backlash} and filterwheel {id, slot | slot_name} (mount-svc optics;
            status arrives as {"type": "focuser"} and {"type": "filterwheel"}; slitless spectra as
            {"type": "spectrum"}),
          pointing {op: start {mode, points, settle_s, flipped} | abort | apply | discard | status}
            | boresight_measure {avg_s} | boresight_apply | boresight_discard | boresight_aim {aim} | boresight_clear
            (pointing model runs, svc/pointing in mount-svc; data: the run's status),
          conjunction_detail {cat1, cat2, primary, tca_ns} (both paths, separation, the pass to track),
          enable/disable {axis} and fault_reset (straight to mount-rt),
          jog {axis, by_deg | to_deg + absolute, vel_deg_s, acc_deg_s2} (through mount-svc)
"""
from __future__ import annotations

import asyncio
import base64
import dataclasses
import collections
import json
import logging
import math
import os
import threading
import time
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import erfa
import numpy as np
from aiohttp import WSMsgType, web
from google.protobuf import json_format

from . import acquire, adsb, astro, drivemem, gnss, ident, kinematics, neo, neomeasure, neosky, notify, planner, satcat, socrates, transients, transitfield, transitrun, transits, tuning
from .skyops import SkyOps
from .config import SystemSettings
from .mount import MountClient, MountError
from .proto import mpb
from .targets import SatelliteTarget, SgpError

log = logging.getLogger(__name__)

# Job-status polls: answered on the event loop (no thread hop) so they always reply quickly.
_INLINE_OPS = frozenset({"neo_measure_status", "neo_acquire_status", "ident_status", "transit_run"})
DEG = math.pi / 180
NS = 1_000_000_000
REPO = Path(__file__).resolve().parents[3]
STATIC_DIR = REPO / "gui"
CELESTRAK = "https://celestrak.org/NORAD/elements/gp.php?GROUP={group}&FORMAT=tle"
TLE_GROUPS = ("stations", "visual", "active", "starlink", "weather", "science")
TLE_MAX_AGE_S = 6 * 3600
ALL_MAX = 400          # largest group searched with "all objects"
PASS_ROWS_MAX = 300    # passes returned to the GUI
LIVEVIEW_MAX_FPS = 8   # live view frames forwarded to browsers
CENTROID_MAX_HZ = 10   # ROI-tracking centroids forwarded to browsers (the stripchart)
SPECTRUM_MAX_HZ = 2    # slitless spectra forwarded to browsers


class _Client:
    """One browser's WebSocket. Its messages go out in order through one sender task, one at a
    time. A stream that only matters as its latest value (telemetry, status, live view frames,
    centroids, quick-look spectra) keeps its place in the queue but only its newest message
    while the link is busy: a slow link (WiFi) drops frames instead of falling behind, and
    replies, captures and the clock never wait behind a backlog of stale ones."""

    def __init__(self, ws: web.WebSocketResponse):
        self.ws = ws
        self.queue: collections.deque = collections.deque()  # (key, data); data None: in latest[key]
        self.latest: dict[str, str] = {}
        self.wake = asyncio.Event()
        self.dropped = 0
        self.task = asyncio.ensure_future(self._run())

    def put(self, data: str, key: str | None = None) -> None:
        if key is not None:
            if key in self.latest:  # the previous one has not gone out yet: replace it
                self.latest[key] = data
                self.dropped += 1
                return
            self.latest[key] = data
            data = None
        self.queue.append((key, data))
        self.wake.set()

    async def _run(self) -> None:
        try:
            while not self.ws.closed:
                if not self.queue:
                    self.wake.clear()
                    await self.wake.wait()
                    continue
                key, data = self.queue.popleft()
                if data is None:
                    data = self.latest.pop(key)
                await self.ws.send_str(data)
        except (ConnectionError, RuntimeError, asyncio.CancelledError):
            pass  # closed: the receive side cleans up

    def close(self) -> None:
        self.task.cancel()
SPECTRUM_MAX_POINTS = 700
COORBIT_KM_S = 0.1     # conjunctions slower than this are formation flyers or co-located


def _jsonable(o):
    """NaN and numpy values made JSON-safe (NaN -> None)."""
    import numpy as np

    if isinstance(o, dict):
        return {k: _jsonable(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_jsonable(v) for v in o]
    if isinstance(o, (np.floating, float)):
        return float(o) if math.isfinite(o) else None
    if isinstance(o, np.integer):
        return int(o)
    if isinstance(o, np.ndarray):
        return _jsonable(o.tolist())
    return o


def _msg_to_dict(m) -> dict:
    return json_format.MessageToDict(m, preserving_proto_field_name=True, always_print_fields_with_no_presence=True)


WATCH_MAX = 30         # objects one watch-list term may match


def _norad(line1: str) -> str:
    return line1[2:7].strip().lstrip("0")


def _match_names(sats: dict, terms: list[str]):
    """Watch-list terms -> object names. A term matches, in order of preference: the exact
    name, a catalog number, or every name containing it (case-insensitive), so 'ISS' finds
    'ISS (ZARYA)' and 'ISS (NAUKA)'."""
    out, notes = [], {"missing": [], "capped": "", "count": 0}
    for term in (t.strip() for t in terms):
        if not term:
            continue
        if term in sats:
            found = [term]
        elif term.isdigit():
            found = [n for n, (l1, _l2) in sats.items() if _norad(l1) == term.lstrip("0")]
        else:
            found = [n for n in sats if term.casefold() in n.casefold()]
        if not found:
            notes["missing"].append(term)
        elif len(found) > WATCH_MAX:
            notes.update(capped=term, count=len(found))
            return [], notes
        out += [n for n in found if n not in out]
    return out, notes


def _lit_enough(row: dict, lighting: str) -> bool:
    if lighting == "any":
        return True
    lit = (row.get("sunlit_frac") or 0) > 0
    return lit and (lighting == "sunlit" or (row["sun_el_deg"] is not None and row["sun_el_deg"] < -6))


def _merge_docked(rows: list[dict]) -> list[dict]:
    """Objects docked together (ISS modules, CSS modules) have separate element sets with the
    same passes; keep one row (lowest catalog number) and list the others in 'also'."""
    rows = sorted(rows, key=lambda r: (int(r["rise_ns"]), int(_norad(r["line1"]) or 0)))
    out: list[dict] = []
    for r in rows:
        for k in out[-8:]:
            if (abs(int(k["rise_ns"]) - int(r["rise_ns"])) < 15 * NS and abs(int(k["set_ns"]) - int(r["set_ns"])) < 15 * NS
                    and abs(k["max_el_deg"] - r["max_el_deg"]) < 0.5):
                k.setdefault("also", []).append(r["name"])
                break
        else:
            out.append(r)
    return out



# AxisTelemetry.homing_state / homing_result (schemas/maxmount/v1/mount.proto).
BRAKE_STATES = ("", "applied", "releasing", "released")
# Motor-start phasing checks (mount.proto AxisTelemetry.commutation_state / commutation_fault).
COMMUTATION_STATES = ("", "searching", "searched", "fault")
COMMUTATION_FAULTS = ("", "the motor-start search hardly moved the axis",
                      "runaway: torque against the acceleration (wrong commutation angle)",
                      "the drive's commutation angle is outside the Hall sector")
HOMING_STATES = ("idle", "starting", "seek", "back off", "approach", "seek reference mark", "stopping")
HOMING_RESULTS = ("", "homed", "aborted", "flag not found", "reference mark not found", "no homing section",
                  "no position hint", "reference mark not where expected (axis moved?)",
                  "stopped short of the Sun keep-out zone")
# mount-rt's Sun keep-out (mount.proto SunKeepout.state / stop_reason).
KEEPOUT_STATES = ("off", "no site", "no az/el axis", "active")
KEEPOUT_STOPS = ("", "trajectory cut off", "homing aborted", "excitation stopped")

def _keepout_json(k) -> dict:
    """mount-rt's Sun keep-out for the GUI (mount.proto SunKeepout)."""
    def name(names, i):
        return names[i] if i < len(names) else str(i)

    return {
        "state": name(KEEPOUT_STATES, k.state),
        "radius_deg": math.degrees(k.radius_rad),
        "sun_az_deg": math.degrees(k.sun_az_rad) if k.has_sun else None,
        "sun_el_deg": math.degrees(k.sun_el_rad) if k.has_sun else None,
        "separation_deg": math.degrees(k.separation_rad) if k.has_separation else None,
        "inside": k.inside,
        "stop": name(KEEPOUT_STOPS, k.stop_reason),
        "stop_t_ns": k.stop_t_ns,
    }


class TleCache:
    """CelesTrak element sets by group, cached on disk for offline use."""

    def __init__(self):
        base = Path(os.environ.get("XDG_CACHE_HOME") or Path.home() / ".cache")
        self.dir = base / "maxmount" / "tle"

    def group(self, group: str) -> tuple[dict[str, tuple[str, str]], str]:
        if group not in TLE_GROUPS:
            raise ValueError(f"unknown TLE group '{group}'")
        path = self.dir / f"{group}.txt"
        note = "cached"
        if not path.exists() or time.time() - path.stat().st_mtime > TLE_MAX_AGE_S:
            try:
                req = urllib.request.Request(CELESTRAK.format(group=group), headers={"User-Agent": "maxmount"})
                with urllib.request.urlopen(req, timeout=20) as r:  # noqa: S310 - fixed https URL
                    data = r.read().decode("ascii", "replace")
                if "1 " not in data:
                    raise OSError("no element sets in the reply")
                self.dir.mkdir(parents=True, exist_ok=True)
                path.write_text(data)
                note = "downloaded"
            except OSError as e:
                # CelesTrak answers 403 with an explanation (e.g. one download per 2 h update).
                why = e.read().decode("utf-8", "replace").strip().replace("\n", " ")[:200] if hasattr(e, "read") else ""
                if not path.exists():
                    raise RuntimeError(f"cannot fetch TLE group '{group}': {e}{': ' + why if why else ''}") from None
                log.warning("TLE download failed (%s); using the cached copy", e)
        lines = [ln.rstrip() for ln in path.read_text().splitlines() if ln.strip()]
        sats: dict[str, tuple[str, str]] = {}
        for i in range(len(lines) - 2):
            if lines[i + 1].startswith("1 ") and lines[i + 2].startswith("2 ") and not lines[i].startswith(("1 ", "2 ")):
                sats[lines[i].strip()] = (lines[i + 1], lines[i + 2])
        age_h = (time.time() - path.stat().st_mtime) / 3600
        return sats, f"{note}, {age_h:.1f} h old"


class ImagingState:
    """The active imaging profile, chosen in the GUI and remembered across restarts in
    $XDG_STATE_HOME/maxmount/<system>-imaging.json (default ~/.local/state)."""

    def __init__(self, settings: SystemSettings, state_dir: Path | None = None):
        self.settings = settings
        base = Path(os.environ.get("XDG_STATE_HOME") or Path.home() / ".local" / "state")
        self.path = (state_dir or base / "maxmount") / f"{settings.name}-imaging.json"
        self.key = settings.imaging.default
        try:
            saved = json.loads(self.path.read_text()).get("active")
            if saved in settings.imaging.profiles:
                self.key = saved
        except (OSError, ValueError, AttributeError):
            pass

    @property
    def active(self):
        return self.settings.imaging.profiles[self.key]

    def set(self, key: str) -> None:
        if key not in self.settings.imaging.profiles:
            raise ValueError(f"unknown imaging profile '{key}'")
        self.key = key
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.write_text(json.dumps({"active": key}))

    def message(self) -> dict:
        return {"type": "imaging", "active": self.key,
                "profiles": [p.summary() for p in self.settings.imaging.profiles.values()]}


def _binned_fits(path: Path, b: int, lum: bool = False) -> tuple[None, bytes]:
    """A FITS frame binned b x b (mean), its header kept (WCS scaled to the binned pixels);
    lum: a colour camera's raw mosaic (BAYERPAT) as luminance first."""
    from . import fitsio
    from .widefield import bayer_luminance

    data, hdr = fitsio.read(path)
    if data.ndim != 2:
        raise web.HTTPBadRequest(text="only 2-D frames can be binned")
    if lum and hdr.get("BAYERPAT"):
        data = bayer_luminance(data)
        hdr = {k: v for k, v in hdr.items() if k not in ("BAYERPAT", "XBAYROFF", "YBAYROFF")}
    h, w = (data.shape[0] // b) * b, (data.shape[1] // b) * b
    binned = data[:h, :w].reshape(h // b, b, w // b, b).mean(axis=(1, 3))
    if hdr.get("BITPIX", 16) in (8, 16):
        binned = np.clip(np.round(binned), 0, 65535).astype(np.uint16)
    skip = {"SIMPLE", "BITPIX", "NAXIS", "NAXIS1", "NAXIS2", "BZERO", "BSCALE", "EXTEND", "END"}
    cards = []
    for k, v in hdr.items():
        if k in skip:
            continue
        if k in ("CRPIX1", "CRPIX2"):
            v = (float(v) - 0.5) / b + 0.5
        elif k in ("CDELT1", "CDELT2", "CD1_1", "CD1_2", "CD2_1", "CD2_2", "XPIXSZ", "YPIXSZ", "XBINNING", "YBINNING"):
            v = float(v) * b if not k.endswith("BINNING") else int(v) * b
        cards.append((k, v))
    if lum:
        cards.append(("HISTORY", "Bayer mosaic as luminance (2x2 cells averaged) by maxmount"))
    if b > 1:
        cards.append(("HISTORY", f"binned {b}x{b} (mean) for display by maxmount"))
    return None, fitsio.fits_bytes(binned, cards)


class Gateway:
    def __init__(self, settings: SystemSettings, host: str = "0.0.0.0", port: int = 8080, static_dir: Path = STATIC_DIR,
                 park_az_deg: float = 0.0, park_el_deg: float = 45.0):
        self.settings = settings
        self.host, self.port = host, port
        self.static_dir = Path(static_dir)
        self.park = (park_az_deg, park_el_deg)
        self.tles = TleCache()
        self.imaging = ImagingState(settings)
        self.satcat = satcat.SatCatalog()
        self.socrates = socrates.Socrates()
        self.adsb = adsb.AdsbSource(settings.adsb.source)
        self.sky = SkyOps(settings)  # Sky chart screen: sky_frame, sky_search, sky_object, sky_tonight
        # NEO alerts (neo.py): feeds polled in a thread; alerts pushed to every GUI.
        self.neo = neo.NeoFeeds(settings.neo)
        self._neo_alerts: list[dict] = []
        self._conj_alerts: list[dict] = []   # SOCRATES conjunctions to alert on (_conj_alert_loop)
        self._conj_note = ""
        self._conj_stop = threading.Event()
        # Transient alerts (transients.py): bright supernovae, neutron-star mergers.
        self.transients = transients.TransientFeeds(settings.transients, neo._http)
        # Exoplanet transits (transits.py): the lists refreshed daily; tonight's plan cached.
        self.transit_feeds = transits.TransitFeeds(settings.transits, neo._http)
        self._transit_plan = None  # (10-min bucket, feeds version, Tonight, rows)
        self._transit_lock = threading.Lock()
        self._transient_alerts: list[dict] = []
        # Push notifications (notify.py, ntfy): impacts, transients; works with no browser open.
        state = Path(os.environ.get("XDG_STATE_HOME") or Path.home() / ".local" / "state") / "maxmount"
        self.notifier = notify.Notifier(settings.notify, state)
        # Axes whose counts_per_rev is set: the others report raw counts, not angles.
        self._commissioned = {a["name"]: bool(a.get("commissioned", True)) for a in (settings.axes_info or [])}
        self._tonight_cache: dict = {}   # event key -> (time bucket, assessment): neo_list's "Tonight"
        self._limit_tables: dict = {}    # (rate bin, pixel, colour, sky) -> neosky.limit_table
        self._night = None               # (time bucket, neosky.Night)
        # Measure & report (neomeasure.py): frames -> checked tracklet -> ADES file.
        self.measurer = neomeasure.Measurer(settings, self.neo, tles=self._active_satellites)
        self.acquirer = self._make_acquirer()
        self.transit_fields = transitfield.FieldCache(settings.transits, neo._http)
        self.transit_runner = self._make_transit_runner()
        # System identification (ident.py): one job at a time; results in <state>/ident/.
        self._ident_jobs: dict[int, ident.Job] = {}
        self._ident_abort: dict[int, threading.Event] = {}
        self._ident_next = 1
        self._ident_lock = threading.Lock()
        self.ident_dir = Path(os.environ.get("XDG_STATE_HOME") or Path.home() / ".local" / "state") / "maxmount" / "ident"
        self.clients: dict[web.WebSocketResponse, _Client] = {}
        # Requests run in their own pool: some wait on the network or the mount (up to tens
        # of seconds), and must not hold up the quick ones behind them.
        self._pool = ThreadPoolExecutor(max_workers=32, thread_name_prefix="gw-req")
        self.loop: asyncio.AbstractEventLoop | None = None
        self.client: MountClient | None = None
        self._latest_tel = None
        self._latest_status = None
        self._sun = None  # (az, el) deg, refreshed every 10 s
        self._sun_t = 0.0
        self._track_key = None
        self._track_msg = None
        self._subs = []
        self._runner: web.AppRunner | None = None
        self._cameras: dict[str, dict] = {}       # latest {"type": "camera", ...} per camera id
        self._optics: dict[str, dict] = {}        # latest {"type": "focuser" | "filterwheel", ...} per id
        self._spec_sent: dict[str, float] = {}    # spectra: at most SPECTRUM_MAX_HZ per camera
        self._last_capture: dict[str, dict] = {}  # latest capture frame per camera id
        self._lv_sent: dict[str, float] = {}      # live view frames are sent at most LIVEVIEW_MAX_FPS
        self._cen_sent: dict[str, float] = {}     # centroids: at most CENTROID_MAX_HZ per camera

    # -- Zenoh side ----------------------------------------------------------------------------
    def _on_zenoh(self, kind: str, payload: bytes) -> None:
        if self.loop:
            self.loop.call_soon_threadsafe(self._store, kind, payload)

    def _store(self, kind: str, payload: bytes) -> None:
        if kind == "camstatus":
            m = mpb.CameraStatus()
            m.ParseFromString(payload)
            msg = {"type": "camera", **_msg_to_dict(m)}
            self._cameras[m.camera_id] = msg
            self._broadcast(msg, f"camstatus/{m.camera_id}")
            return
        if kind == "camframe":
            self._camera_frame(payload)
            return
        if kind in ("focuser", "filterwheel"):
            m = mpb.FocuserStatus() if kind == "focuser" else mpb.FilterWheelStatus()
            m.ParseFromString(payload)
            msg = {"type": kind, **_msg_to_dict(m)}
            k = f"{kind}/{m.focuser_id if kind == 'focuser' else m.wheel_id}"
            self._optics[k] = msg
            self._broadcast(msg, k)
            return
        if kind == "spectrum":
            self._spectrum(payload)
            return
        if kind == "centroid":
            self._centroid(payload)
            return
        if kind == "telemetry":
            m = mpb.MountTelemetry()
            m.ParseFromString(payload)
            self._latest_tel = m
        else:
            m = mpb.ServiceStatus()
            m.ParseFromString(payload)
            self._latest_status = m
            self._broadcast({"type": "status", **_msg_to_dict(m)}, "status")
            self._maybe_groundtrack(m)

    def _centroid(self, payload: bytes) -> None:
        """An ROI-tracking centroid to the browsers, thinned to CENTROID_MAX_HZ per camera:
        {"type": "centroid", camera_id, t_ns, state, dx, dy (unbinned px from the sensor centre), snr}."""
        c = mpb.CameraCentroid()
        try:
            c.ParseFromString(payload)
        except Exception:  # noqa: BLE001
            return
        now = time.monotonic()
        if now - self._cen_sent.get(c.camera_id, 0) < 1 / CENTROID_MAX_HZ:
            return
        self._cen_sent[c.camera_id] = now
        b = max(int(c.bin), 1)
        fin = lambda v: v * b if math.isfinite(v) else None  # noqa: E731 - JSON has no NaN
        self._broadcast({"type": "centroid", "camera_id": c.camera_id, "t_ns": str(c.t_ns), "state": c.state,
                         "dx": fin(c.dx), "dy": fin(c.dy), "snr": c.snr if math.isfinite(c.snr) else None}, f"centroid/{c.camera_id}")

    def _spectrum(self, payload: bytes) -> None:
        """A slitless spectrum to the browsers, at most SPECTRUM_MAX_HZ per camera and binned to
        SPECTRUM_MAX_POINTS (saved ones always go through): {"type": "spectrum", camera_id,
        grating, wl, flux, sky, frames, snr, angle_deg, cross_sigma_px, focus_nm, saved, ...}."""
        sp = mpb.CameraSpectrum()
        try:
            sp.ParseFromString(payload)
        except Exception:  # noqa: BLE001
            return
        now = time.monotonic()
        if not sp.saved and now - self._spec_sent.get(sp.camera_id, 0) < 1 / SPECTRUM_MAX_HZ:
            return
        self._spec_sent[sp.camera_id] = now
        import numpy as np

        wl, fl, sky = (np.asarray(v, float) for v in (sp.wavelength_nm, sp.flux, sp.sky))
        k = max(1, int(math.ceil(len(wl) / SPECTRUM_MAX_POINTS)))
        n = len(wl) // k * k
        if k > 1 and n:
            wl, fl, sky = (a[:n].reshape(-1, k).mean(axis=1) for a in (wl, fl, sky))
        fin = lambda v: round(float(v), 2) if math.isfinite(v) else None  # noqa: E731 - JSON has no NaN
        self._broadcast({"type": "spectrum", "camera_id": sp.camera_id, "t_ns": str(sp.t_ns), "grating": sp.grating,
                         "frames": sp.frames, "exposure_s": sp.exposure_s, "wl": [fin(v) for v in wl],
                         "flux": [fin(v) for v in fl], "sky": [fin(v) for v in sky], "snr": fin(sp.snr),
                         "angle_deg": fin(sp.angle_deg), "cross_sigma_px": fin(sp.cross_sigma_px), "focus_nm": sp.focus_nm,
                         "zero_x": fin(sp.zero_x), "zero_y": fin(sp.zero_y), "saved": sp.saved, "target": sp.target,
                         "integrating": sp.integrating, "total_frames": sp.total_frames, "total_s": fin(sp.total_s),
                         "session": sp.session}, None if sp.saved else f"spectrum/{sp.camera_id}")

    def _focuser_cmd(self, args: dict):
        """focuser {id, move_to | move_by | stop | abort | autofocus {mode, wavelength_nm, points,
        step} | auto_refocus | backlash} -> focuser/<id>/cmd."""
        fid = str(args.get("id") or "c8")
        cmd = mpb.FocuserCommand()
        if "move_to" in args:
            cmd.move_to = int(args["move_to"])
        elif "move_by" in args:
            cmd.move_by = int(args["move_by"])
        elif args.get("stop"):
            cmd.stop = True
        elif args.get("abort"):
            cmd.abort = True
        elif "autofocus" in args:
            a = args["autofocus"] or {}
            cmd.autofocus.mode = str(a.get("mode") or "")
            cmd.autofocus.wavelength_nm = float(a.get("wavelength_nm") or 0)
            cmd.autofocus.points, cmd.autofocus.step = int(a.get("points") or 0), int(a.get("step") or 0)
            if "collimation" in a:  # true / false; absent: as configured
                cmd.autofocus.collimation = 1 if a["collimation"] else -1
        elif "auto_refocus" in args:
            cmd.auto_refocus = bool(args["auto_refocus"])
        elif "backlash" in args:
            cmd.backlash = int(args["backlash"])
        else:
            return False, "empty focuser command", None
        out = self.client.query(f"focuser/{fid}/cmd", cmd.SerializeToString(), timeout=10)
        if out is None:
            return False, "no reply from the focuser: is 'mount-svc optics' running?", None
        r = mpb.FocuserReply()
        r.ParseFromString(out)
        return r.ok, r.message, None

    # -- spectra: sessions, reduction, standards, darks (specrec.py, specreduce.py) -------------------
    def _spec_dir(self):
        from pathlib import Path

        return Path(self.settings.zwo.data_dir).expanduser() / "zwo"

    def _spec_op(self, op: str, args: dict):
        """spec_sessions | spec_reduce {session, standard, dark, flat, time_bin_s} | spec_result
        {session} | spec_standards | spec_darks {frames}: spectrum sessions on the Pi and their
        reduction to ARAS / AVSpec FITS (nothing is uploaded)."""
        import json
        from pathlib import Path

        from . import specrec, specreduce

        base = self._spec_dir() / "spectra"

        def session(name):
            p = (base / str(name or "")).resolve()
            if p.parent != base.resolve() or not (p / "session.json").exists():
                raise ValueError(f"no session '{name}'")
            return p
        if op == "spec_sessions":
            rows = specrec.list_sessions(self._spec_dir())
            keep = ("name", "kind", "target", "start_ns", "end_ns", "frames", "complete", "reason", "exposure_s", "reduced", "filter")
            return True, f"{len(rows)} sessions", {"sessions": [{k: r.get(k) for k in keep} for r in rows]}
        if op == "spec_reduce":
            s = session(args.get("session"))
            std = session(args["standard"]) if args.get("standard") else None
            opts = specreduce.Options(dark=str(args.get("dark") or "auto"), flat=str(args.get("flat") or "none"),
                                      standard=str(std) if std else "", time_bin_s=float(args.get("time_bin_s") or 0))
            out = specreduce.reduce_session(s, opts, self.settings)
            msg = (f"{out['frames_used']}/{out['frames_recorded']} frames, R {out['resolution']:.0f}, "
                   f"{len(out['wavecal']['lines'])} lines (rms {out['wavecal']['rms_nm']:.2f} nm), response: {out['response']}")
            return True, msg, _jsonable(out)
        if op == "spec_result":
            s = session(args.get("session"))
            try:
                out = json.loads((s / "reduced" / "reduction.json").read_text())
            except OSError:
                return False, "not reduced yet", None
            fit = next((f for f in out.get("files", []) if f.endswith(".fit")), None)
            if fit:
                from . import fitsio
                data, hdr = fitsio.read(fit)
                out["spectrum"] = {"wl": [round((hdr["CRVAL1"] + hdr["CDELT1"] * i) / 10, 2) for i in range(len(data))],
                                   "flux": [round(float(v), 5) for v in data]}
            return True, "", _jsonable(out)
        if op == "spec_standards":
            st = self._latest_status
            if self.settings.site is None:
                return False, "no site", None
            az = st.target_az_deg if st is not None and st.target_name else float("nan")
            el = st.target_el_deg if st is not None and st.target_name else float("nan")
            rows = specreduce.suggest_standards(self.settings.site, time.time_ns(), az, el)
            return True, f"{len(rows)} candidates", {"standards": rows, "target": st.target_name if st is not None else ""}
        if op == "spec_darks":
            import threading

            n = int(args.get("frames") or 20)
            threading.Thread(target=self._spec_darks, args=(n,), daemon=True, name="spec-darks").start()
            return True, f"darks: wheel to the opaque slot, {n} frames, then back", None
        return False, f"unknown op {op}", None

    def _spec_darks(self, n: int) -> None:
        """The opaque slot, n dark frames (same exposure, gain, format), the wheel back."""
        wheel = (self._optics.get("filterwheel/c8") or {})
        slots = wheel.get("slots") or []
        back = wheel.get("position", -1)
        dark = next((s["index"] for s in slots if s.get("kind") == "dark"), None)
        if dark is None:
            log.warning("darks: no opaque slot on the wheel")
            return
        def wheel_to(i):
            self._filterwheel_cmd({"slot": i})
            end = time.monotonic() + 30
            while time.monotonic() < end:
                w = self._optics.get("filterwheel/c8") or {}
                if w.get("position") == i and not w.get("moving"):
                    return True
                time.sleep(0.2)
            return False
        if not wheel_to(dark):
            log.warning("darks: the wheel did not reach the opaque slot")
            return
        time.sleep(1.0)
        ok, msg, _ = self._camera_cmd({"camera_id": "zwo", "spec_integrate": {"on": True, "kind": "dark", "max_frames": n}})
        if ok:
            time.sleep(2.0)
            end = time.monotonic() + 600
            while time.monotonic() < end:
                cam = self._cameras.get("zwo") or {}
                if not cam.get("spec_active"):
                    break
                time.sleep(0.5)
        else:
            log.warning("darks: %s", msg)
        if back is not None and back >= 0:
            wheel_to(back)

    def _filterwheel_cmd(self, args: dict):
        """filterwheel {id, slot | slot_name} -> filterwheel/<id>/cmd."""
        wid = str(args.get("id") or "c8")
        cmd = mpb.FilterWheelCommand()
        if "slot" in args:
            cmd.slot = int(args["slot"])
        elif "slot_name" in args:
            cmd.slot_name = str(args["slot_name"])
        else:
            return False, "empty filter wheel command", None
        out = self.client.query(f"filterwheel/{wid}/cmd", cmd.SerializeToString(), timeout=10)
        if out is None:
            return False, "no reply from the filter wheel: is 'mount-svc optics' running?", None
        r = mpb.FilterWheelReply()
        r.ParseFromString(out)
        return r.ok, r.message, None

    def _camera_frame(self, payload: bytes) -> None:
        """A camera frame to the browsers as {"type": "camframe", ..., "jpeg": base64}; live view
        is thinned to LIVEVIEW_MAX_FPS (WiFi), captures always go through."""
        f = mpb.CameraFrame()
        f.ParseFromString(payload)
        if f.kind == "liveview":
            now = time.monotonic()
            if now - self._lv_sent.get(f.camera_id, 0) < 1 / LIVEVIEW_MAX_FPS:
                return
            self._lv_sent[f.camera_id] = now
        msg = {"type": "camframe", "camera_id": f.camera_id, "kind": f.kind, "t_ns": str(f.t_ns), "width": f.width,
               "height": f.height, "stretched": f.stretched, "histogram": list(f.histogram), "median": f.median,
               "p99": f.p99, "saturated_frac": f.saturated_frac, "files": list(f.files), "exposure_s": f.exposure_s,
               "iso": f.iso, "shutter": f.shutter, "gain": f.gain, "bit_depth": f.bit_depth,
               "scale": f.scale, "lo": f.lo, "hi": f.hi, "data_min": f.data_min, "data_max": f.data_max, "color": f.color,
               "jpeg": base64.b64encode(f.jpeg).decode("ascii")}
        if f.roi:
            fin = lambda v: v if math.isfinite(v) else None  # noqa: E731 - JSON has no NaN
            msg.update(roi=list(f.roi), track_state=f.track_state, track_x=fin(f.track_x), track_y=fin(f.track_y))
        if f.kind == "capture":
            self._last_capture[f.camera_id] = msg
        self._broadcast(msg, f"liveview/{f.camera_id}" if f.kind == "liveview" else None)

    def _camera_cmd(self, args: dict):
        cam = str(args.get("camera_id") or "dslr")
        cmd = mpb.CameraCommand()
        if "set" in args:
            cmd.set.name, cmd.set.value = str(args["set"]["name"]), str(args["set"]["value"])
        elif "capture" in args:
            cmd.capture.bulb_s = float((args["capture"] or {}).get("bulb_s", 0))
        elif "liveview" in args:
            cmd.liveview = bool(args["liveview"])
        elif "save_to" in args:
            cmd.save_to = str(args["save_to"])
        elif "stretch" in args:
            cmd.stretch = bool(args["stretch"])
        elif "scale" in args:
            cmd.scale = str(args["scale"])
        elif "abort" in args:
            cmd.abort = True
        elif "roi_track" in args:
            r = args["roi_track"] or {}
            cmd.roi_track.on = bool(r.get("on", True))
            cmd.roi_track.recenter = bool(r.get("recenter", False))
            if r.get("x") is not None and r.get("y") is not None:
                cmd.roi_track.has_pick, cmd.roi_track.pick_x, cmd.roi_track.pick_y = True, float(r["x"]), float(r["y"])
        elif "solve" in args:
            sv = args["solve"] or {}
            cmd.solve.search_radius_deg = float(sv.get("search_radius_deg") or 0)
            cmd.solve.id = str(sv.get("id") or "")
            if sv.get("frame_t_ns"):
                cmd.solve.frame_t_ns = int(sv["frame_t_ns"])
            if sv.get("hint_az_deg") is not None and sv.get("hint_el_deg") is not None:
                cmd.solve.use_hint = True
                cmd.solve.hint_az_deg, cmd.solve.hint_el_deg = float(sv["hint_az_deg"]), float(sv["hint_el_deg"])
        elif "spec_integrate" in args:
            a = args["spec_integrate"] or {}
            cmd.spec_integrate.on = bool(a.get("on", True))
            cmd.spec_integrate.kind = str(a.get("kind") or "object")
            cmd.spec_integrate.max_s = float(a.get("max_s") or 0)
            cmd.spec_integrate.max_frames = int(a.get("max_frames") or 0)
            cmd.spec_integrate.name = str(a.get("name") or "")
        elif "save_spectrum" in args:
            cmd.save_spectrum.seconds = float((args["save_spectrum"] or {}).get("seconds") or 0)
        elif "record" in args:
            r = args["record"] or {}
            cmd.record.on = bool(r.get("on", True))
            cmd.record.duration_s = float(r.get("duration_s") or 0)
            cmd.record.max_frames = int(r.get("max_frames") or 0)
        else:
            return False, "empty camera command", None
        timeout = max(20.0, float(args.get("timeout_s") or 0))  # a capture waits for its exposure
        out = self.client.query(f"camera/{cam}/cmd", cmd.SerializeToString(), timeout=timeout)
        if out is None:
            return False, f"no reply from the {cam} camera service: is 'mount-svc dslr' running?", None
        r = mpb.CameraReply()
        r.ParseFromString(out)
        return r.ok, r.message, None

    # -- derived quantities --------------------------------------------------------------------
    def _sky(self, az_axis: float, el_axis: float, t_ns: int) -> dict:
        """Sky position of the mount (ignoring the pointing model): az/el, ICRS RA/Dec, LST."""
        site = self.settings.site
        az, el = kinematics.from_mech(az_axis, el_axis)
        out = {"az_deg": float(np.degrees(az)), "el_deg": float(np.degrees(el))}
        if site is None:
            return out
        u1, u2 = astro.utc_jd(np.int64(t_ns))
        ut1 = erfa.utcut1(u1, u2, site.dut1_s)
        tt = astro.tt_jd(np.int64(t_ns))
        lst = (erfa.gst06a(ut1[0], ut1[1], tt[0], tt[1]) + math.radians(site.longitude_deg)) % (2 * math.pi)
        ra, dec = erfa.atoc13(
            "A", float(az), math.pi / 2 - float(el), u1, u2, site.dut1_s, math.radians(site.longitude_deg),
            math.radians(site.latitude_deg), site.height_m, 0.0, 0.0, site.pressure_hpa, site.temperature_c,
            site.humidity, site.wavelength_um,
        )
        out.update(ra_h=float(ra) * 12 / math.pi, dec_deg=float(np.degrees(dec)), lst_h=float(lst) * 12 / math.pi)
        return out

    def _sun_pos(self):
        if self.settings.site is None:
            return None
        if time.monotonic() - self._sun_t > 10:
            self._sun_t = time.monotonic()
            az, el = astro.sun_observed(np.int64(time.time_ns()), self.settings.site)
            self._sun = (float(np.degrees(az)), float(np.degrees(el)))
        return self._sun

    def _telemetry_msg(self, m) -> dict:
        axes = []
        pos = {}
        for a in m.axes:
            pos[a.axis] = a.act_position_rad
            axes.append({
                "axis": a.axis,
                "state": mpb.DriveState.Name(a.state).replace("DRIVE_STATE_", ""),
                "cmd_deg": math.degrees(a.cmd_position_rad),
                "act_deg": math.degrees(a.act_position_rad),
                "err_arcsec": math.degrees(a.cmd_position_rad - a.act_position_rad) * 3600,
                "cmd_vel_deg_s": math.degrees(a.cmd_velocity_rad_s),
                "flags": a.flags,
                "ferr_counts": a.following_error_counts,
                "di": a.digital_inputs,
                "sw": a.statusword,
                "error_code": a.error_code,
                "vendor_error": a.vendor_error_register,
                "buffered": a.buffered_points,
                "homing": HOMING_STATES[a.homing_state] if a.homing_state < len(HOMING_STATES) else str(a.homing_state),
                "homing_result": (HOMING_RESULTS[a.homing_result] if a.homing_result < len(HOMING_RESULTS)
                                  else str(a.homing_result)),
                "home_offset_deg": math.degrees(a.home_offset_rad),
                "home_hint_deg": math.degrees(a.home_hint_rad) if a.has_home_hint else None,
                "brake": BRAKE_STATES[a.brake_state] if a.brake_state < len(BRAKE_STATES) else str(a.brake_state),
                "brake_free": a.brake_free,
                "commutation": (COMMUTATION_STATES[a.commutation_state] if a.commutation_state < len(COMMUTATION_STATES)
                                else str(a.commutation_state)),
                "commutation_fault": (COMMUTATION_FAULTS[a.commutation_fault]
                                      if a.commutation_fault < len(COMMUTATION_FAULTS) else str(a.commutation_fault)),
                "searches": a.searches,
                "search_move_deg": math.degrees(a.search_move_rad),
            })
        msg = {
            "type": "telemetry",
            "t_ns": m.t_ns,
            "enabled": m.enabled,
            "tripped": m.tripped,
            "inputs_fresh": m.inputs_fresh,
            "cycle": m.cycle,
            "axes": axes,
            "loop": {"max_lat_us": m.loop.max_wake_latency_ns / 1000, "overruns": m.loop.overruns, "cycles": m.loop.cycles},
            "bus": {"lost": m.bus.lost_frames, "wkc": m.bus.working_counter_errors},
            "sun_keepout": _keepout_json(m.sun_keepout),
        }
        if "az" in pos and "el" in pos:
            msg["sky"] = self._sky(pos["az"], pos["el"], m.t_ns)
            # An axis without counts_per_rev reads raw counts (1 count = 1 rad in mount-rt):
            # no sky position from it, only the sidereal time.
            raw = [n for n in ("az", "el") if not self._commissioned.get(n, True)]
            if raw:
                for k in ("az_deg", "el_deg", "ra_h", "dec_deg"):
                    msg["sky"][k] = None
                msg["sky"]["unknown"] = f"{' and '.join(raw)} not commissioned (counts_per_rev unset): no sky position"
        for ax in axes:
            ax["commissioned"] = self._commissioned.get(ax["axis"], True)
        sun = self._sun_pos()
        if sun:
            msg["sun"] = {"az_deg": sun[0], "el_deg": sun[1]}
        return msg

    def _maybe_groundtrack(self, st) -> None:
        """Sub-satellite track (±50 min) and visibility radius when the target is a satellite."""
        if not st.tle_line1 or self.settings.site is None:
            return
        minute = int(time.time() // 60)
        key = (st.tle_line1, st.tle_line2, minute)
        if key == self._track_key:
            return
        self._track_key = key
        try:
            sat = SatelliteTarget(self.settings.site, st.tle_line1, st.tle_line2)
            now = time.time_ns()
            t = np.arange(now - 50 * 60 * NS, now + 50 * 60 * NS, 30 * NS, dtype=np.int64)
            lon, lat, alt = self._subsat(sat, t)
            i_now = int(np.argmin(np.abs(t - now)))
            self._track_msg = {
                "type": "groundtrack",
                "points": [[round(float(a), 2), round(float(b), 2), int(ti > now)] for a, b, ti in zip(lon, lat, t)],
                "now": [round(float(lon[i_now]), 2), round(float(lat[i_now]), 2)],
                "visibility_deg": self._visibility_deg(alt[i_now]),
                "site": [self.settings.site.longitude_deg, self.settings.site.latitude_deg],
            }
            self._broadcast(self._track_msg)
        except Exception:  # noqa: BLE001 - a ground track must not take the gateway down
            log.exception("ground track failed")

    def _subsat(self, sat: SatelliteTarget, t):
        """Sub-satellite longitude, latitude (deg) and altitude (km) at times t (ns)."""
        jd1, jd2 = astro.utc_jd(t)
        _e, r, _v = sat._sat.sgp4_array(jd1, jd2)
        pef = astro.teme_to_pef(np.asarray(r), t, self.settings.site.dut1_s)
        lon = np.degrees(np.arctan2(pef[:, 1], pef[:, 0]))
        lat = np.degrees(np.arctan2(pef[:, 2], np.hypot(pef[:, 0], pef[:, 1])))
        return lon, lat, np.linalg.norm(pef, axis=1) - 6378.137

    def _visibility_deg(self, alt_km: float) -> float:
        """Ground radius (deg of arc) from which the satellite is above the horizon mask."""
        mask = math.radians(self.settings.tracking.horizon_min_el_deg)
        re = 6378.137
        return math.degrees(math.acos(re / (re + alt_km) * math.cos(mask)) - mask)

    def _pass_preview(self, args: dict):
        """Ground track and sky path of one pass, for previewing it before tracking it."""
        if self.settings.site is None:
            return False, "no site location", None
        sat = SatelliteTarget(self.settings.site, str(args["line1"]), str(args["line2"]), name=str(args.get("name", "")))
        rise, set_ = int(args["rise_ns"]), int(args["set_ns"])
        culm = int(args.get("culmination_ns") or (rise + set_) // 2)
        # Ground track: the pass plus 15 min either side; flag 1 = above the horizon mask.
        t = np.arange(rise - 15 * 60 * NS, set_ + 15 * 60 * NS, 20 * NS, dtype=np.int64)
        t = np.unique(np.concatenate([t, [rise, culm, set_]]))
        lon, lat, alt = self._subsat(sat, t)
        i_c = int(np.searchsorted(t, culm))
        ground = {
            "points": [[round(float(a), 2), round(float(b), 2), int(rise <= ti <= set_)] for a, b, ti in zip(lon, lat, t)],
            "now": [round(float(lon[i_c]), 2), round(float(lat[i_c]), 2)],
            "aos": [round(float(lon[int(np.searchsorted(t, rise))]), 2), round(float(lat[int(np.searchsorted(t, rise))]), 2)],
            "los": [round(float(lon[int(np.searchsorted(t, set_))]), 2), round(float(lat[int(np.searchsorted(t, set_))]), 2)],
            "visibility_deg": self._visibility_deg(float(alt[i_c])),
            "site": [self.settings.site.longitude_deg, self.settings.site.latitude_deg],
        }
        # Sky path from rise to set (apparent az/el), whether the satellite is sunlit, the sky at
        # the site and the range: [az, el, sunlit, tone, t_ns, sun_el, range_km]. Tone: 'dark'
        # sunlit under a dark sky (Sun below -18 deg), 'twilight' sunlit in twilight, 'day' in
        # shadow or in daylight.
        ts = np.unique(np.concatenate([np.arange(rise, set_, 5 * NS, dtype=np.int64), [set_]]))
        az, el = sat.observed(ts)
        lit = sat.sunlit(ts)
        rng = np.linalg.norm(sat.geometric_enu_km(ts), axis=-1)
        from .skyframe import BodyTarget
        from .targets import Sampled

        sun = Sampled(BodyTarget(self.settings.site, "sun"), rise - 120 * NS, set_ + 120 * NS, step_s=60)
        sun_el = np.degrees(sun.observed(ts)[1])

        def tone(s, se):
            return "day" if not s or se >= -6 else "dark" if se < -18 else "twilight"

        sky = [[round(math.degrees(a), 2), round(math.degrees(e), 2), int(bool(s)), tone(s, se), int(t), round(float(se), 1),
                round(float(r), 1)]
               for a, e, s, t, se, r in zip(az, el, lit, ts, sun_el, rng)]
        n_lit = int(np.count_nonzero(lit))
        sunlit = "sunlit" if n_lit == len(ts) else "in shadow" if n_lit == 0 else "partly sunlit"
        return True, f"preview {sat.name}: {sunlit}", {"ground": ground, "sky": sky, "sunlit": sunlit}

    # -- WebSocket ------------------------------------------------------------------------------
    def _broadcast(self, msg: dict, key: str | None = None) -> None:
        """To every browser; with a key, only the newest message of that stream is kept for a
        browser whose link is behind (_Client)."""
        if not self.clients:
            return
        data = json.dumps(msg)
        for ws, c in list(self.clients.items()):
            if not ws.closed:
                c.put(data, key)

    def _hello(self) -> dict:
        s = self.settings
        lim = lambda a: {"min_deg": math.degrees(a.min_rad), "max_deg": math.degrees(a.max_rad),  # noqa: E731
                         "max_vel_deg_s": math.degrees(a.max_vel), "max_acc_deg_s2": math.degrees(a.max_acc)}
        site = s.site
        return {
            "type": "hello",
            "system": s.name,
            "backend": s.backend,
            "site": None if site is None else {
                "lat_deg": site.latitude_deg, "lon_deg": site.longitude_deg, "height_m": site.height_m,
                "source": site.position_source, "dut1_s": site.dut1_s,
            },
            "limits": {"az": lim(s.az), "el": lim(s.el)},
            "tracking": {"horizon_min_el_deg": s.tracking.horizon_min_el_deg, "sun_min_sep_deg": s.tracking.sun_min_sep_deg},
            "park": {"az_deg": self.park[0], "el_deg": self.park[1]},
            "max_clock_error_us": s.max_clock_error_us,
            "imaging": self.imaging.message(),
            "tle_groups": list(TLE_GROUPS),
            "axes": s.axes_info,
            "fieldbus": {k: s.fieldbus.get(k) for k in ("backend", "interface", "cycle_us")},
            "widefield": {"fov_deg": list(s.widefield.fov_deg), "arcsec_per_px": s.widefield.arcsec_per_px,
                          "focal_mm": s.widefield.focal_mm, "pixel_um": s.widefield.pixel_um,
                          "width": s.widefield.width, "height": s.widefield.height,
                          "search_radius_deg": s.widefield.search_radius_deg},
        }

    async def _ws(self, request: web.Request) -> web.WebSocketResponse:
        ws = web.WebSocketResponse(heartbeat=20)
        await ws.prepare(request)
        client = _Client(ws)
        client.put(json.dumps(self._hello()))
        if self._latest_status is not None:
            client.put(json.dumps({"type": "status", **_msg_to_dict(self._latest_status)}), "status")
        if self._track_msg:
            client.put(json.dumps(self._track_msg))
        client.put(json.dumps(self._neo_alert_msg()))
        for msg in [*self._cameras.values(), *self._last_capture.values(), *self._optics.values()]:
            client.put(json.dumps(msg))
        self.clients[ws] = client
        try:
            async for msg in ws:
                if msg.type != WSMsgType.TEXT:
                    continue
                try:
                    req = json.loads(msg.data)
                except ValueError:
                    continue
                if req.get("type") == "request":
                    asyncio.ensure_future(self._handle(ws, req))
        finally:
            self.clients.pop(ws, None)
            client.close()
            if client.dropped:
                log.info("browser link: %d stale stream messages skipped while it was behind", client.dropped)
        return ws

    async def _handle(self, ws, req: dict) -> None:
        rid, op, args = req.get("id"), req.get("op"), req.get("args") or {}
        t0 = time.monotonic()
        try:
            if op in _INLINE_OPS:  # a dict lookup: answered at once, never queued behind slow requests
                ok, message, data = self._do(op, args)
            else:
                ok, message, data = await asyncio.get_running_loop().run_in_executor(self._pool, self._do, op, args)
        except Exception as e:  # noqa: BLE001 - every request gets a reply
            ok, message, data = False, f"{type(e).__name__}: {e}", None
        dt = time.monotonic() - t0
        if dt > 10:
            log.warning("request %s took %.1f s", op, dt)
        c = self.clients.get(ws)
        if c is not None and not ws.closed:
            c.put(json.dumps({"type": "reply", "id": rid, "ok": ok, "message": message, "data": data}))

    def _target(self, cmd) -> tuple[bool, str, dict | None]:
        out = self.client.query("svc/target", cmd.SerializeToString(), timeout=30)
        if out is None:
            return False, "no reply from mount-svc: is 'mount-svc serve' running?", None
        r = mpb.TargetReply()
        r.ParseFromString(out)
        return r.accepted, r.message, _msg_to_dict(r)

    def _do(self, op: str, args: dict):
        """Runs in a worker thread (Zenoh queries block)."""
        if op == "target":
            cmd = json_format.ParseDict(args, mpb.TargetCommand())
            return self._target(cmd)
        if op == "stop":
            # STOP goes straight to mount-rt: every axis decelerates to rest at its limits and is
            # then disabled, so the drive applies the brake before its power stage turns off
            # (the setup's brake apply delay). Should that command fail, a drive quick stop.
            # Then mount-svc's target is cleared.
            notes = []
            try:
                ok, msg = self.client.disable("")
                notes.append(f"mount-rt: stop and disable: {msg}")
                if not ok:
                    ok, msg = self.client.quick_stop()
                    notes.append(f"mount-rt: quick stop: {msg}")
            except MountError as e:
                ok = False
                notes.append(f"mount-rt: {e}")
                try:
                    ok, msg = self.client.quick_stop()
                    notes.append(f"mount-rt: quick stop: {msg}")
                except MountError as e2:
                    notes.append(f"mount-rt: quick stop: {e2}")
            svc_ok, svc_msg, _ = self._target(mpb.TargetCommand(stop=mpb.Stop()))
            notes.append(f"mount-svc: {svc_msg}")
            return ok, "; ".join(notes), None
        if op == "hold":
            return self._target(mpb.TargetCommand(stop=mpb.Stop(keep_enabled=True)))
        if op == "park":
            return self._target(mpb.TargetCommand(goto_altaz=mpb.AltAz(az_deg=self.park[0], el_deg=self.park[1], name="park")))
        if op in ("enable", "disable"):
            axis = str(args.get("axis", ""))
            ok, msg = getattr(self.client, op)(axis)
            return ok, f"{op} {axis or 'all axes'}: {msg}", None
        if op == "brake":
            axis = str(args.get("axis", ""))
            release = bool(args.get("release", False))
            ok, msg = self.client.brake(axis, release)
            return ok, f"brake {axis or 'all axes'} {'release' if release else 'engage'}: {msg}", None
        if op == "home":
            axis = str(args.get("axis", ""))
            hint = args.get("hint_deg")
            ok, msg = self.client.home(axis, None if hint in (None, "") else math.radians(float(hint)))
            return ok, f"home {axis}: {msg}", None
        if op == "set_position":
            axis = str(args.get("axis", ""))
            deg = float(args.get("position_deg", 0.0))
            ok, msg = self.client.set_position(axis, math.radians(deg))
            return ok, f"set {axis} to {deg:g} deg here: {msg}", None
        if op == "fault_reset":
            ok, msg = self.client.fault_reset()
            return ok, f"fault reset: {msg}", None
        if op == "jog":
            jog = mpb.JogAxis(
                axis=str(args.get("axis", "")), by_deg=float(args.get("by_deg", 0)), to_deg=float(args.get("to_deg", 0)),
                absolute=bool(args.get("absolute", False)), vel_deg_s=float(args.get("vel_deg_s", 0)),
                acc_deg_s2=float(args.get("acc_deg_s2", 0)),
            )
            return self._target(mpb.TargetCommand(jog_axis=jog))
        if op == "tle_names":
            sats, note = self.tles.group(args.get("group", "stations"))
            return True, f"{len(sats)} objects ({note})", {"names": sorted(sats)}
        if op == "passes":
            return self._passes(args)
        if op == "camera":
            return self._camera_cmd(args)
        if op == "focuser":
            return self._focuser_cmd(args)
        if op.startswith("spec_"):
            return self._spec_op(op, args)
        if op == "filterwheel":
            return self._filterwheel_cmd(args)
        if op == "set_imaging":
            self.imaging.set(str(args.get("profile", "")))
            msg = self.imaging.message()
            self.loop.call_soon_threadsafe(self._broadcast, msg)  # every open GUI follows (_do runs in a worker thread)
            p = self.imaging.active
            return True, f"imaging profile: {p.name} ({p.arcsec_per_px:.2f}\"/px)", msg
        if op == "aircraft":
            return self._aircraft(args)
        if op == "pointing":
            return self._pointing(args)
        if op == "conjunctions":
            return self._conjunctions(args)
        if op == "conjunction_detail":
            return self._conjunction_detail(args)
        if op == "pass_plan":
            return self._pass_plan(args)
        if op == "pass_preview":
            return self._pass_preview(args)
        if op.startswith("sky_"):
            return self.sky.handle(op, args)
        if op == "neo_list":
            return self._neo_list(args)
        if op.startswith("transit_"):
            return self._transit_op(op, args)
        if op == "neo_detail":
            return self._neo_detail(args)
        if op == "neo_track":
            return self._neo_track(args)
        if op == "neo_frames":
            m = self.measurer.frames_summary(str(args.get("camera") or "zwo"), float(args.get("minutes") or 60))
            return True, f"{m['count']} frames from the {m['camera']} camera in the last {m['minutes']:g} min", m
        if op == "neo_measure":
            ev = self._neo_event(str(args.get("key", "")))
            jid = self.measurer.start(ev, str(args.get("camera") or "zwo"), float(args.get("minutes") or 60))
            return True, f"measuring {ev['des']}…", {"job": jid}
        if op == "neo_measure_status":
            j = self.measurer.status(int(args.get("job") or 0))
            return True, j["progress"], j
        if op == "neo_acquire_plan":
            return self._neo_acquire_plan(args)
        if op == "neo_acquire":
            ev = self._neo_event(str(args.get("key", "")))
            jid = self.acquirer.start(ev)
            return True, f"acquiring {ev['des']}…", {"job": jid}
        if op == "neo_acquire_status":
            j = self.acquirer.status(int(args.get("job") or 0))
            return True, j["progress"], j
        if op == "neo_acquire_abort":
            return True, self.acquirer.abort(int(args.get("job") or 0)), None
        if op == "ident_start":
            return self._ident_start(args)
        if op == "ident_status":
            return self._ident_status(int(args.get("job") or 0))
        if op == "ident_abort":
            ev = self._ident_abort.get(int(args.get("job") or 0))
            if ev:
                ev.set()
            return True, "aborting", None
        if op == "ident_list":
            return True, "", self._ident_list()
        if op == "ident_get":
            name = Path(str(args.get("name", ""))).name  # no paths
            p = self.ident_dir / name
            if not name.endswith(".json") or not p.is_file():
                return False, f"no result '{name}'", None
            return True, name, json.loads(p.read_text())
        if op == "ident_design":
            return self._ident_design(args)
        if op == "sim_servo":
            return self._sim_servo(args)
        if op == "drive_filters":
            return self._drive_filters(args)
        if op == "drive_restore":
            return self._drive_restore(args)
        if op == "neo_synth":
            if self.settings.backend != "sim":
                return False, "synthetic frames are for the simulator only", None
            ev = self._neo_event(str(args.get("key", "")))
            r = self.measurer.synth(ev, str(args.get("camera") or "zwo"), int(args.get("n") or 12),
                                    float(args.get("exp_s") or 10), float(args.get("cadence_s") or 15),
                                    stretch=not args.get("cadence_s"))
            r = {**r, "paths": [str(x) for x in r["paths"]]}  # JSON for the browser
            return True, (f"wrote {r['files']} synthetic frames of {ev['des']} (V {r['mag']:.1f}, {r['stars']} Gaia stars, "
                          f"every {r['cadence_s']:.0f} s over {r['span_min']:g} min) to {r['dir']}"), r
        return False, f"unknown op '{op}'", None

    # -- system identification (ident.py) ----------------------------------------------------
    def _ident_start(self, args: dict):
        axis = str(args.get("axis", ""))
        info = next((a for a in self.settings.axes_info if a.get("name") == axis), None)
        if info is None:
            return False, f"no axis '{axis}'", None
        try:
            scale = ident.axis_scale(info, info)
            spec = ident.IdentSpec(
                axis,
                amplitude_arcsec=min(max(float(args.get("amplitude_arcsec", 60)), 0.05), 3600.0),
                f_lo_hz=max(float(args.get("f_lo_hz", 1.0)), 0.1),
                f_hi_hz=float(args.get("f_hi_hz", 450.0)),
                period_s=min(max(float(args.get("period_s", 1.0)), 0.1), 60.0),
                periods=int(min(max(int(args.get("periods", 8)), 1), 200)),
                corner_hz=max(float(args.get("corner_hz", 30.0)), 0.0),
                move_deg_s=float(args.get("move_deg_s") or 0.0),
                move_acc_deg_s2=min(max(float(args.get("move_acc_deg_s2") or 2.0), 0.1), 20.0),
            )
            if spec.move_deg_s:  # refuse a move that leaves the limits before anything starts
                ident.move_plan(spec, float((self.settings.fieldbus or {}).get("cycle_us") or 1000) * 1e-6,
                                0.0, None)
            notches_off = bool(args.get("notches_off"))
            gain_scale = min(max(float(args.get("gain_scale", 0.5)), 0.05), 1.0)
        except (TypeError, ValueError) as e:
            return False, str(e), None
        if notches_off:
            if not info.get("memory") or not info.get("service_sdo"):
                return False, f"{axis}: its drive descriptor has no drive-memory map: the notches cannot be switched off", None
            if not info["memory"].get("verified"):
                return False, (f"{axis}: the drive-memory map is not verified for this firmware (memory.verified: false); "
                               "see hardware/commissioning.md, 'Drive memory map'"), None
            if drivemem.pending(axis):
                return False, f"{axis}: an earlier change of its filters was not restored: restore it first", None
        with self._ident_lock:
            if any(j.state == "running" for j in self._ident_jobs.values()):
                return False, "an identification is already running", None
            jid = self._ident_next
            self._ident_next += 1
            job = ident.Job(jid, spec)
            self._ident_jobs[jid] = job
            abort = self._ident_abort[jid] = threading.Event()
        dt = float((self.settings.fieldbus or {}).get("cycle_us") or 1000) * 1e-6

        def say(msg, pct=None):
            job.progress = msg
            if pct is not None:
                job.percent = int(pct)

        def hold():
            self._target(mpb.TargetCommand(stop=mpb.Stop(keep_enabled=True)))

        def measure():
            if not notches_off:
                return ident.run(self.client, spec, scale, dt, say=say, hold=hold, abort=abort, limits=info.get("limits"))
            hold()
            time.sleep(1.0)
            with drivemem.NotchesOff(self.client, axis, info["memory"], gain_scale, say=lambda m: say(m)) as changes:
                res = ident.run(self.client, spec, scale, dt, say=say, hold=hold, abort=abort, limits=info.get("limits"))
                hold()
                time.sleep(0.5)
            res["drive_changes"] = changes
            res["warnings"] = list(res.get("warnings") or []) + [
                f"measured with {len(changes['bypassed'])} notch(es) bypassed and the gains x{gain_scale:g}; "
                "both restored"]
            return res

        def work():
            try:
                res = measure()
                res["time_utc"] = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
                res["system"] = self.settings.name
                self.ident_dir.mkdir(parents=True, exist_ok=True)
                name = f"{axis}_{time.strftime('%Y%m%d_%H%M%S', time.gmtime())}.json"
                (self.ident_dir / name).write_text(json.dumps(res))
                job.file = name
                job.result = res
                job.state, job.percent = "done", 100
                job.progress = (f"{axis}: J {res['inertia']} {res['inertia_units']}, {len(res['resonances'])} resonance(s)"
                                + (f"; {'; '.join(res['warnings'])}" if res["warnings"] else ""))
            except Exception as e:  # noqa: BLE001 - reported to the GUI
                job.state = "error"
                job.progress = str(e)
                try:
                    self.client.stop_excitation(axis)
                except Exception:  # noqa: BLE001
                    pass

        threading.Thread(target=work, daemon=True, name=f"ident-{jid}").start()
        return True, f"identifying {axis}…", {"job": jid}

    def _ident_status(self, jid: int):
        job = self._ident_jobs.get(jid)
        if job is None:
            return False, f"no identification job {jid}", None
        d = {"id": job.id, "state": job.state, "progress": job.progress, "percent": job.percent, "file": job.file,
             "started": job.started, "spec": job.spec.__dict__}
        if job.state == "done":
            d["result"] = job.result
        return True, job.progress, d

    def _ident_design(self, args: dict):
        """Controller design from saved measurements of one axis (tuning.py). The current
        controller is the simulator's (sim backend) or args.current; quantisation and the
        torque-noise limit come from the system file."""
        names = [Path(str(n)).name for n in (args.get("names") or []) if str(n).endswith(".json")]
        results = []
        for n in names:
            p = self.ident_dir / n
            if not p.is_file():
                return False, f"no result '{n}'", None
            results.append(json.loads(p.read_text()))
        if not results:
            return False, "choose a measurement", None
        axis = results[0]["axis"]
        info = next((a for a in self.settings.axes_info if a.get("name") == axis), {}) or {}
        sim = info.get("sim") or {}
        fs = float(results[0].get("fs_hz") or 1000.0)
        current = args.get("current") or None
        if current is None and info.get("simulated") and sim.get("servo"):
            current = {**sim["servo"], "filters": sim.get("filters") or []}
        cpr = float(info.get("counts_per_rev") or 0)
        mcpr = float(info.get("motor_counts_per_rev") or sim.get("motor_counts_per_rev") or 0)
        quant = {"load": 2 * math.pi / cpr if cpr else None, "motor": 2 * math.pi / mcpr if mcpr else None}
        noise_max = args.get("noise_max")
        if noise_max is None and (sim.get("servo") or {}).get("torque_limit"):
            noise_max = 0.02 * float(sim["servo"]["torque_limit"])
        try:
            out = tuning.run(results, fs, current, pm=float(args.get("pm", 45)), gm=float(args.get("gm", 8)),
                             ms_db=float(args.get("ms_db", 6)), delay_samples=float(args.get("delay_samples", 1.0)),
                             quant=quant, noise_max=None if noise_max is None else float(noise_max))
        except ValueError as e:
            return False, str(e), None
        out["sources"] = names
        out["time_utc"] = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
        out["simulator"] = bool(info.get("simulated"))
        self.ident_dir.mkdir(parents=True, exist_ok=True)
        name = f"design_{axis}_{time.strftime('%Y%m%d_%H%M%S', time.gmtime())}.json"
        (self.ident_dir / name).write_text(json.dumps(out, default=float))
        out["file"] = name
        return True, f"{axis}: {out['proposed']['message']}", json.loads(json.dumps(out, default=float))

    def _drive_filters(self, args: dict):
        """The drive's BiQuads and loop gains as its memory holds them (read only), and whether
        a change is waiting to be restored."""
        axis = str(args.get("axis", ""))
        info = next((a for a in self.settings.axes_info if a.get("name") == axis), None)
        if info is None:
            return False, f"no axis '{axis}'", None
        mem = info.get("memory")
        if not mem or not info.get("service_sdo"):
            return False, f"{axis}: its drive descriptor has no drive-memory map", None
        try:
            m = drivemem.DriveMemory(self.client, axis, mem)
            snap = m.snapshot()
        except Exception as e:  # noqa: BLE001 - reported to the GUI
            return False, f"{axis}: {e}", None
        d = drivemem.describe(snap, m.map)
        d.update(axis=axis, verified=m.map.verified, firmware=m.map.firmware, problems=drivemem.problems(snap, m.map),
                 pending_restore=drivemem.pending(axis) is not None)
        kinds = ", ".join(f"{f['type']} {f.get('freq_hz', '')}".strip() for f in d["filters"]) or "none"
        msg = f"{axis}: {d['count']} current-reference filter(s): {kinds}"
        if d["speed_filters"]:
            sk = ", ".join(f"{f['type']} {f.get('freq_hz', '')}".strip() for f in d["speed_filters"])
            msg += f"; {d['speed_count']} on the speed reference: {sk}"
        return True, msg, d

    def _drive_restore(self, args: dict):
        axis = str(args.get("axis", ""))
        info = next((a for a in self.settings.axes_info if a.get("name") == axis), None)
        if info is None or not info.get("memory"):
            return False, f"{axis}: no drive-memory map", None
        try:
            return True, drivemem.restore_pending(self.client, axis, info["memory"]), None
        except Exception as e:  # noqa: BLE001
            return False, f"{axis}: restore failed: {e}", None

    def _sim_servo(self, args: dict):
        axis = str(args.get("axis", ""))
        info = next((a for a in self.settings.axes_info if a.get("name") == axis), {}) or {}
        if not info.get("simulated"):
            return False, "only the simulator takes servo settings from here", None
        ok, msg = tuning.apply_to_sim(self.client, axis, args.get("controller") or {}, float(args.get("inertia") or 0),
                                      float(args.get("fs_hz") or 1000.0))
        return ok, f"{axis}: {msg}", None

    def _ident_list(self) -> list[dict]:
        out = []
        if self.ident_dir.is_dir():
            files = [q for q in self.ident_dir.glob("*.json") if not q.name.startswith("design_")]  # measurements only
            for p in sorted(files, key=lambda q: q.stat().st_mtime, reverse=True)[:50]:
                try:
                    r = json.loads(p.read_text())
                except (OSError, ValueError):
                    continue
                out.append({"name": p.name, "axis": r.get("axis"), "time_utc": r.get("time_utc"), "inertia": r.get("inertia"),
                            "resonances": [d["freq_hz"] for d in r.get("resonances", [])], "spec": r.get("spec")})
        return out

    # -- near-Earth objects (neo.py) ---------------------------------------------------------
    def _make_acquirer(self):
        def track(ev, duration_s):
            return self._neo_track({"key": ev["key"], "duration_s": duration_s})

        def offsets(d_az_arcsec, d_el_arcsec):
            return self._target(mpb.TargetCommand(add_offsets=mpb.Offsets(az_arcsec=d_az_arcsec, el_arcsec=d_el_arcsec)))

        return acquire.Acquirer(self.settings, self.neo, self.measurer, camera=self._camera_cmd,
                                camera_status=lambda cid: self._cameras.get(cid), service_status=lambda: self._latest_status,
                                track=track, offsets=offsets)

    def _neo_acquire_plan(self, args: dict):
        """The Acquire plan for an event (its ephemeris must be in: neo_detail first)."""
        ev = self._neo_event(str(args.get("key", "")))
        job = self.neo.ephemeris(ev)
        if job.state != "ok":
            return False, f"{ev['des']}: no ephemeris yet ({job.state})", None
        now = time.time_ns()
        sky = neo.sky_summary(self.settings.site, job.ephem, now, self.settings.tracking.horizon_min_el_deg)
        p = self.acquirer.plan(ev, sky, job.ephem, now)
        msg = (f"{p['frames']} x {p['exp_s']:g} s = {p['duration_s'] / 60:.1f} min, expected S/N {p['snr']}"
               + (f"; {'; '.join(p['warnings'])}" if p["warnings"] else ""))
        return True, msg, p

    def _active_satellites(self):
        """Active satellites for the identification check (CelesTrak, cached 6 h)."""
        sats, _note = self.tles.group("active")
        return sats

    def _neo_updated(self) -> None:
        """Feed thread: push the alert list to every GUI when it changes."""
        try:
            al = self.neo.alerts()
        except Exception:  # noqa: BLE001
            log.exception("NEO alerts failed")
            return
        for a in al:
            if a["priority"] == "impact":
                try:
                    a.update(self._impact_visibility(a))
                except Exception as e:  # noqa: BLE001 - unknown visibility: still alert
                    log.warning("impact visibility %s: %s", a["des"], e)
        if al != self._neo_alerts:
            self._neo_alerts = al
            if self.loop:
                self.loop.call_soon_threadsafe(self._broadcast, self._neo_alert_msg())
        self._notify()

    def _impact_visibility(self, a: dict) -> dict:
        """Can the telescope see it? An Earth impactor: above the mask with the Sun at -6 deg or
        lower at some time before the impact (Scout's median sampled orbit). A lunar impact: the
        Moon above the mask with the Sun at -6 deg or lower at the impact time. Sentry objects
        (years ahead): unknown. {"visible": bool | None, "visibility": text}."""
        site = self.settings.site
        mask = self.settings.tracking.horizon_min_el_deg
        if site is None:
            return {"visible": None, "visibility": "no site: visibility unknown"}
        from . import skyframe

        now = time.time_ns()
        ev = next((e for e in self.neo.events() if e["key"] == a["event"]), {})
        im = self.neo.impacts.get(ev.get("des", ""))
        moon = ev.get("kind") == "lunar impact" or (im is not None and im["moon"] >= self.settings.neo.impact_prob)
        if moon:
            t = (im or {}).get("moon_t_ns") or ev.get("time_ns")
            if not t:
                return {"visible": None, "visibility": "impact time unknown"}
            _maz, mel, _ = skyframe.body_topocentric("moon", np.array([t], dtype=np.int64), site)
            _saz, sel, _ = skyframe.body_topocentric("sun", np.array([t], dtype=np.int64), site)
            el, sun = math.degrees(float(mel[0])), math.degrees(float(sel[0]))
            vis = el >= mask and sun <= -6
            return {"visible": vis, "visibility": f"Moon at el {el:.0f} deg, Sun {sun:.0f} deg at the impact time"
                    + (": impact flash may be visible" if vis else ": not observable from here")}
        if im is None or not len(im["t_ns"]):
            return {"visible": None, "visibility": "visibility unknown (no sampled path)"}
        from .targets import EphemTarget

        t_imp = im.get("earth_t_ns") or int(im["t_ns"][-1])
        t = np.arange(max(now, int(im["t_ns"][0])), min(t_imp, int(im["t_ns"][-1])), 120 * NS, dtype=np.int64)
        if not len(t):
            return {"visible": False, "visibility": "impact time passed"}
        tgt = EphemTarget(site, im["t_ns"], im["xyz_km"], a["des"])
        _az, el = tgt.observed(t)
        _saz, sel, _ = skyframe.body_topocentric("sun", t, site)
        ok = (np.degrees(el) >= mask) & (np.degrees(sel) <= -6)
        if not ok.any():
            return {"visible": False, "visibility": "not above the mask in the dark before the impact"}
        k = int(np.argmax(np.where(ok, el, -9)))
        win = t[ok]
        return {"visible": True, "best_ns": int(t[k]),
                "visibility": f"visible {time.strftime('%H:%M', time.gmtime(win[0] / NS))}-{time.strftime('%H:%M', time.gmtime(win[-1] / NS))} UTC,"
                              f" highest el {math.degrees(float(el[k])):.0f} deg"}

    def _notify(self) -> None:
        """ntfy: NEO alerts at notify.neo_level or above that are not known to be invisible from
        here, transient alerts, conjunctions if configured."""
        cfg = self.settings.notify
        lvl = neo.RANK.get(cfg.neo_level, neo.RANK["impact"])
        out = [a for a in self._neo_alerts if neo.RANK.get(a["priority"], 0) >= lvl and a.get("visible") is not False]
        if cfg.transients:
            out += self._transient_alerts
        if cfg.conjunctions:
            out += self._conj_alerts
        self.notifier.send(out)

    def _neo_alert_msg(self) -> dict:
        """The alert banner's list: NEO, transient and SOCRATES conjunction alerts, highest
        priority first."""
        al = sorted(self._neo_alerts + self._transient_alerts + self._conj_alerts,
                    key=lambda a: -neo.RANK.get(a.get("priority"), neo.RANK["high"]))
        return {"type": "neo_alerts", "level": self.settings.neo.alert_level, "alerts": al}

    # -- transients (transients.py) ------------------------------------------------------------
    def transient_alerts_now(self, now_ns: int | None = None) -> list[dict]:
        now = now_ns or time.time_ns()
        night = self._tonight_night(now)
        mask = self.settings.tracking.horizon_min_el_deg
        cfg = self.settings.transients
        return (transients.supernova_alerts(self.transients.supernovae, cfg, night, mask, now)
                + self.transients.gw_alerts(night, mask, now))

    def _transient_loop(self) -> None:
        """Background: GraceDB every gw_poll_min, the supernova list every sn_poll_min."""
        cfg = self.settings.transients
        while not self._conj_stop.is_set():
            now = time.time_ns()
            try:
                self.transients.refresh_gw(now)
            except Exception as e:  # noqa: BLE001 - offline: keep what we have
                log.warning("GraceDB: %s", e)
            if time.time() - self.transients.sn_t > cfg.sn_poll_min * 60:
                try:
                    self.transients.refresh_supernovae()
                except Exception as e:  # noqa: BLE001
                    log.warning("supernova list: %s", e)
                    self.transients.sn_t = time.time() - cfg.sn_poll_min * 60 + 600  # retry in 10 min
            try:
                al = self.transient_alerts_now(now)
            except Exception:  # noqa: BLE001
                log.exception("transient alerts failed")
                al = self._transient_alerts
            if al != self._transient_alerts:
                self._transient_alerts = al
                if self.loop:
                    self.loop.call_soon_threadsafe(self._broadcast, self._neo_alert_msg())
            self._notify()
            self._conj_stop.wait(max(60.0, cfg.gw_poll_min * 60))

    # -- SOCRATES conjunction alerts -------------------------------------------------------------
    def conj_alerts_now(self, now_ns: int | None = None) -> list[dict]:
        """Screen SOCRATES (loaded, downloaded again when older than a run) for alerts."""
        cfg = self.settings.socrates
        if self.settings.site is None:
            return []
        now = now_ns or time.time_ns()
        conj = self.socrates.load()
        try:
            self.satcat.load()
        except Exception as e:  # noqa: BLE001 - magnitudes are optional
            log.info("satcat for conjunction alerts: %s", e)
        rows = socrates.screen(conj, self._active_tles(), self.settings.site, now, now + int(cfg.alert_hours * 3600 * NS),
                               cfg.alert_max_range_m / 1000, self.settings.tracking.horizon_min_el_deg)
        for r in rows:
            phase = r.pop("phase_rad")
            mags = [self._mag_at(r[f"cat{k}"], r["obs_range_km"], phase, r["el_deg"])[0] for k in ("1", "2")] if r["sunlit"] else []
            known = [m for m in mags if m is not None]
            r["mag"] = min(known) if known else None
        return socrates.alerts(rows, cfg.alert_max_range_m, cfg.alert_sun_max_deg, COORBIT_KM_S)

    def _conj_alert_loop(self) -> None:
        """Background: every check_min, reload SOCRATES and update the conjunction alerts."""
        cfg = self.settings.socrates
        while not self._conj_stop.is_set():
            try:
                al = self.conj_alerts_now()
                note = self.socrates.note
            except Exception as e:  # noqa: BLE001 - offline: keep the last alerts, try again later
                log.warning("SOCRATES alerts: %s", e)
                al, note = self._conj_alerts, f"SOCRATES check failed: {e}"
            self._conj_note = note
            if al != self._conj_alerts:
                self._conj_alerts = al
                if self.loop:
                    self.loop.call_soon_threadsafe(self._broadcast, self._neo_alert_msg())
                self._notify()
            self._conj_stop.wait(max(60.0, cfg.check_min * 60))

    def _neo_event(self, key: str) -> dict:
        ev = next((e for e in self.neo.events() if e["key"] == key), None)
        if ev is None:
            raise ValueError(f"no NEO event '{key}' (gone from the feeds?)")
        return ev

    # -- tonight: is it worth observing? (neosky.py) ---------------------------------------------
    def _neo_camera(self):
        """The C8 camera's pixel (arcsec) and whether it is colour, for the limiting magnitude."""
        try:
            p = self.acquirer.profile("zwo")
            return p.arcsec_per_px, bool(p.color)
        except Exception:  # noqa: BLE001 - no ZWO profile: a C8 at f/6.3 with 3.76 um pixels
            return 0.57, False

    def _neo_field_arcmin(self) -> float | None:
        """The short side of the C8 camera's field (arcmin), or None without a sensor size."""
        try:
            p = self.acquirer.profile("zwo")
        except Exception:  # noqa: BLE001
            return None
        if not p.sensor_px:
            return None
        return min(p.sensor_px) * p.arcsec_per_px / 60

    def _tonight_night(self, now: int):
        bucket = now // (600 * NS)
        if self._night is None or self._night[0] != bucket:
            self._night = (bucket, neosky.Night(self.settings.site, now))
        return self._night[1]

    def _limit_table(self, rate: float):
        pix, color = self._neo_camera()
        rb = round(math.log10(max(rate, 0.1)) * 10)  # ~25 % rate bins share a table
        key = (rb, round(pix, 3), color, self.settings.acquire.sky_mag_arcsec2)
        if key not in self._limit_tables:
            self._limit_tables[key] = neosky.limit_table(10 ** (rb / 10), pix, color, self.settings.acquire)
        return self._limit_tables[key]

    def _tonight(self, ev: dict, now: int, eph=None) -> dict | None:
        """Tonight's assessment of an event: from its ephemeris when there is one, else from the
        feeds' rough position (NEOCP/Scout); None when neither is known."""
        site = self.settings.site
        if site is None:
            return None
        night = self._tonight_night(now)
        mask = self.settings.tracking.horizon_min_el_deg
        pix, color = self._neo_camera()
        if not night.dark:
            return neosky.assess(night, [], [], None, 1.0, pix, color, self.settings.acquire, mask)
        if eph is not None:
            from .targets import EphemTarget

            tgt = EphemTarget(site, eph.t_ns, eph.xyz_km, ev["des"])
            t = np.clip(night.t, tgt.t0_ns, tgt.t1_ns)
            az, el = tgt.observed(t)
            el = np.where((night.t >= tgt.t0_ns) & (night.t <= tgt.t1_ns), el, -1.0)  # outside the table: unknown
            h, _src = neo.event_h(ev)
            vmag = neo.vmag_hg_path(h, tgt.geocentric_km(t), t, site) if h is not None else ev.get("vmag")
            u = astro.azel_to_enu(az, el)
            step_min = max(float(np.diff(night.t).mean()) / NS / 60, 1e-6) if len(t) > 1 else 10.0
            rate_sky = np.degrees(np.arccos(np.clip(np.sum(u[1:] * u[:-1], axis=-1), -1, 1))) * 3600 / step_min if len(t) > 1 else [30.0]
            rate = float(ev.get("rate_arcsec_min") or np.median(rate_sky))
        elif ev.get("ra_deg") is not None and ev.get("dec_deg") is not None:
            az, el = night.azel_icrs(math.radians(ev["ra_deg"]), math.radians(ev["dec_deg"]))
            vmag = ev.get("vmag")
            rate = float(ev.get("rate_arcsec_min") or 30.0)
        else:
            return None
        out = neosky.assess(night, az, el, vmag, rate, pix, color, self.settings.acquire, mask, table=self._limit_table(rate))
        # Position uncertainty at the best moment: the ephemeris's (Scout, per time), else the feed's.
        unc = ev.get("unc_arcmin")
        if eph is not None and eph.unc_arcmin is not None and out.get("best_ns"):
            unc = float(np.interp(out["best_ns"], eph.t_ns.astype(float), eph.unc_arcmin))
        neosky.apply_uncertainty(out, unc, self._neo_field_arcmin())
        out["rate_arcsec_min"] = round(rate, 1)
        out["from"] = "ephemeris" if eph is not None else "the feeds' position"
        return out

    # -- exoplanet transits (transits.py) ---------------------------------------------------------
    def _transit_tonight(self):
        """(Tonight, rows) for now: recomputed every 10 min or when the lists change."""
        now = time.time_ns()
        key = (now // (600 * NS), self.transit_feeds.version)
        with self._transit_lock:
            if self._transit_plan is None or self._transit_plan[:2] != key:
                tn = transits.Tonight(self.settings.site, now, self.settings.transits)
                pix, _color = self._neo_camera()
                rows = transits.plan_transits(self.transit_feeds.targets(), tn, self.settings.acquire, pix,
                                              self.settings.tracking.horizon_min_el_deg)
                order = {v: i for i, v in enumerate(transits.VERDICTS)}
                rows.sort(key=lambda r: (order.get(r["verdict"], 99), -r["rank"], -(r.get("snr") or 0)))
                self._transit_plan = (*key, tn, rows)
            return self._transit_plan[2], self._transit_plan[3]

    def _transit_camera(self):
        """The C8 camera's pixel (arcsec) and sensor (px)."""
        pix, _color = self._neo_camera()
        try:
            sensor = tuple(self.acquirer.profile("zwo").sensor_px or transitrun.SENSOR_DEFAULT)
        except Exception:  # noqa: BLE001
            sensor = transitrun.SENSOR_DEFAULT
        return pix, sensor

    def _transit_track(self, row: dict, until_ns: int):
        end = max(until_ns, time.time_ns() + 60 * NS)
        cmd = mpb.TargetCommand()
        cmd.track_radec.ra_deg, cmd.track_radec.dec_deg = row["ra_deg"], row["dec_deg"]
        cmd.track_radec.name = row["name"]
        cmd.track_radec.duration_s = (end - time.time_ns()) / NS
        return self._target(cmd)

    def _make_transit_runner(self):
        def offsets(d_az_arcsec, d_el_arcsec):
            return self._target(mpb.TargetCommand(add_offsets=mpb.Offsets(az_arcsec=d_az_arcsec, el_arcsec=d_el_arcsec)))

        hooks = {"camera": self._camera_cmd, "camera_status": lambda cid: self._cameras.get(cid),
                 "service_status": lambda: self._latest_status, "track": self._transit_track, "offsets": offsets,
                 "focuser": lambda a: self._focuser_cmd({"id": "c8", **a}), "focuser_status": lambda: self._optics.get("focuser/c8"),
                 "wheel": lambda a: self._filterwheel_cmd({"id": "c8", **a}), "wheel_status": lambda: self._optics.get("filterwheel/c8")}
        return transitrun.TransitRunner(self.settings, self.transit_fields, hooks, self.measurer.camera_dir("zwo"),
                                        sim=self.settings.backend == "sim")

    def _transit_op(self, op: str, args: dict):
        """transit_list | transit_detail {key} | transit_track {key} | transit_refresh | transit_field {key}
        | transit_plan {key} | transit_start {key} | transit_run {id?} | transit_abort {id?}."""
        if op == "transit_run":
            st = self.transit_runner.status(args.get("id"))
            return True, st["progress"] if st else "no transit observed yet", st
        if op == "transit_abort":
            try:
                return True, self.transit_runner.abort(args.get("id")), None
            except ValueError as e:
                return False, str(e), None
        if op == "transit_refresh":
            threading.Thread(target=self.transit_feeds.refresh, daemon=True, name="transit-refresh").start()
            return True, "refreshing the transit lists (ExoFOP, ExoClock, NASA)…", None
        if self.settings.site is None:
            return False, "no site position yet (GNSS or the system file)", None
        tn, rows = self._transit_tonight()
        feeds = self.transit_feeds.feed_status()
        if op == "transit_list":
            n = collections.Counter(r["verdict"] for r in rows)
            bad = [k for k, v in feeds.items() if not v.get("ok")]
            if not tn.dark:
                msg = "no dark sky ahead (Sun below " + f"{self.settings.transits.sun_max_deg:g}°)"
            else:
                msg = (f"{len(rows)} transits tonight: {n['good']} good, {n['marginal']} marginal, {n['too shallow']} too shallow"
                       + (f", {n['aperture']} need a larger telescope" if n["aperture"] else ""))
            if not any(v.get("ok") for v in feeds.values()):
                msg += "; no target lists yet (fetching)"
            elif bad:
                msg += f"; lists failing: {', '.join(bad)}"
            night = {"dark": tn.dark, "start_ns": getattr(tn, "dark_start", None), "end_ns": getattr(tn, "dark_end", None),
                     "moon_illum": round(float(np.mean(tn.night.moon_illum)), 2) if tn.dark else None}
            return True, msg, {"transits": rows[:800], "feeds": feeds, "night": night,
                               "targets": len(self.transit_feeds.targets()), "settings": dataclasses.asdict(self.settings.transits)}
        row = next((r for r in rows if r["key"] == str(args.get("key", ""))), None)
        if row is None:
            return False, "that transit is no longer in tonight's list", None
        if op == "transit_detail":
            pix, _color = self._neo_camera()
            return True, row["name"], {"transit": row, "curves": transits.detail(row, tn, self.settings.acquire, pix)}
        if op == "transit_track":
            return self._transit_track(row, row["end_ns"])
        pix, sensor = self._transit_camera()
        if op == "transit_field":
            try:
                field = self.transit_fields.get(row, pix, sensor)
            except Exception as e:  # noqa: BLE001 - the catalogue query
                return False, f"the field: {e}"[:300], None
            ch = field.chart()
            return True, ch["message"], ch
        if op in ("transit_plan", "transit_start"):
            pl = transitrun.plan(row, self.settings.transits, time.time_ns(), pix, sensor, self.measurer.camera_dir("zwo"),
                                 cam_max_s=transitrun.camera_max_exposure_s(self._cameras.get("zwo")))
            if op == "transit_plan":
                return True, "; ".join(pl["warnings"]) or "ready", pl
            if not pl["ok"]:
                return False, "not as planned: " + "; ".join(pl["warnings"]), pl
            try:
                jid = self.transit_runner.start(row, pl, pix, sensor)
            except RuntimeError as e:
                return False, str(e), None
            return True, f"observing {row['name']} (job {jid})", {"id": jid}
        return False, f"unknown op {op}", None

    def _neo_list(self, args: dict):
        """Events at min_priority or above (low | medium | high | critical), highest first, with
        the altitude now where a rough position is known (NEOCP/Scout), and the feeds' state."""
        lvl = neo.RANK.get(str(args.get("min_priority") or "low"), 0)
        rows = [e for e in self.neo.events() if e["rank"] >= lvl]
        site = self.settings.site
        if site is not None:
            now = time.time_ns()
            pos = [e for e in rows if e.get("ra_deg") is not None and e.get("dec_deg") is not None]
            if pos:
                az, el = astro.observed_from_icrs(np.int64(now), site, np.radians([e["ra_deg"] for e in pos]),
                                                  np.radians([e["dec_deg"] for e in pos]))
                for e, a, h in zip(pos, np.atleast_1d(az), np.atleast_1d(el)):
                    e["az_now_deg"], e["el_now_deg"] = round(math.degrees(a), 1), round(math.degrees(h), 1)
            # Tonight: from a fetched ephemeris (close approaches about now are fetched here), or
            # the feeds' rough position; cached for 10 min per event.
            bucket = now // (600 * NS)
            for e in rows:
                job = None
                if e.get("kind") == "close approach" and e.get("current"):
                    job = self.neo.ephemeris(e, now)
                elif e["key"] in getattr(self.neo, "_jobs", {}):
                    job = self.neo.ephemeris(e, now)
                eph = job.ephem if job is not None and job.state == "ok" else None
                ck = (e["key"], eph is not None, e.get("vmag"))
                hit = self._tonight_cache.get(ck)
                if hit is None or hit[0] != bucket:
                    try:
                        hit = (bucket, self._tonight(e, now, eph))
                    except Exception as ex:  # noqa: BLE001 - one bad row must not break the list
                        log.warning("tonight %s: %s", e["des"], ex)
                        hit = (bucket, None)
                    self._tonight_cache[ck] = hit
                if hit[1] is not None:
                    e["tonight"] = hit[1]
                elif job is not None and job.state == "pending":
                    e["tonight"] = {"verdict": "pending", "note": "fetching its ephemeris"}
        feeds = self.neo.feed_status()
        bad = [k for k, v in feeds.items() if not v.get("ok")]
        n = {k: sum(1 for e in rows if e["priority"] == k) for k in neo.LEVELS}
        nobs = sum(1 for e in rows if (e.get("tonight") or {}).get("verdict") in ("good", "marginal"))
        msg = (f"{len(rows)} events: {n['critical']} critical, {n['high']} high, {n['medium']} medium, {n['low']} low"
               f"; {nobs} observable tonight" + (f"; feeds failing: {', '.join(bad)}" if bad else ""))
        return True, msg, {"events": rows[:400], "feeds": feeds, "alerts": self._neo_alerts,
                           "alert_level": self.settings.neo.alert_level}

    def _neo_detail(self, args: dict):
        """The event with its ephemeris as seen from the site: fetched in the background (Scout
        takes up to a few minutes), so the reply may say pending; ask again."""
        ev = self._neo_event(str(args.get("key", "")))
        job = self.neo.ephemeris(ev)
        out = {"event": ev, "state": job.state, "ephem_note": job.message}
        if job.state == "ok" and self.settings.site is not None:
            now = time.time_ns()
            eph = job.ephem
            h, h_src = neo.event_h(ev)
            sky = out["sky"] = neo.sky_summary(self.settings.site, eph, now, self.settings.tracking.horizon_min_el_deg, h=h)
            sky["h_used"], sky["h_source"] = h, h_src
            # Per path point: the sky there with the Moon, and the faintest V measurable.
            pix, color = self._neo_camera()
            pts = sky["path"]
            if pts:
                lim = neosky.path_limits(self.settings.site, [p["t_ns"] for p in pts], np.radians([p["az_deg"] for p in pts]),
                                         np.radians([p["el_deg"] for p in pts]), max(sky["rate_stars_arcsec_min"], 0.1),
                                         pix, color, self.settings.acquire)
                for i, p in enumerate(pts):
                    p.update(sky_mag=round(float(lim["sky_mag"][i]), 1), limit=round(float(lim["limit"][i]), 1),
                             moon_sep_deg=round(float(lim["moon_sep_deg"][i])), moon_el_deg=round(float(lim["moon_el_deg"][i])),
                             moon_illum=round(float(lim["moon_illum"][i]), 2), elong_deg=round(float(lim["elong_deg"][i])))
            try:
                out["tonight"] = self._tonight(ev, now, eph)
            except Exception as ex:  # noqa: BLE001
                log.warning("tonight %s: %s", ev["des"], ex)
            out["ephem_source"] = eph.source
            out["fetched_ns"] = eph.fetched_ns
            if eph.unc_arcmin is not None:
                out["unc_arcmin_now"] = float(np.interp(now, eph.t_ns.astype(float), eph.unc_arcmin))
                out["impact_fraction"] = eph.impact_fraction
        msg = {"pending": f"fetching the ephemeris for {ev['des']}…", "ok": f"{ev['des']}: {job.message}",
               "error": f"{ev['des']}: {job.message}"}[job.state]
        return job.state != "error", msg, out

    def _neo_track(self, args: dict):
        """Track the event from its ephemeris (mount-svc applies the parallax: EphemTarget)."""
        ev = self._neo_event(str(args.get("key", "")))
        job = self.neo.ephemeris(ev)
        if job.state != "ok":
            return False, f"{ev['des']}: no ephemeris yet ({job.state}{': ' + job.message if job.message else ''})", None
        eph, now = job.ephem, time.time_ns()
        keep = (eph.t_ns >= now - 30 * 60 * NS) & (eph.t_ns <= now + 9 * 3600 * NS)
        idx = np.flatnonzero(keep)
        if len(idx) < 4:
            return False, f"{ev['des']}: the ephemeris does not cover now (fetch again)", None
        lo, hi = max(0, idx[0] - 1), min(len(eph.t_ns), idx[-1] + 2)
        e = mpb.Ephemeris(name=ev["des"], duration_s=float(args.get("duration_s") or 0))
        e.t_ns.extend(int(t) for t in eph.t_ns[lo:hi])
        e.x_km.extend(float(v) for v in eph.xyz_km[lo:hi, 0])
        e.y_km.extend(float(v) for v in eph.xyz_km[lo:hi, 1])
        e.z_km.extend(float(v) for v in eph.xyz_km[lo:hi, 2])
        return self._target(mpb.TargetCommand(track_ephem=e))

    def _pointing(self, args: dict):
        """Pointing model runs and camera boresights in mount-svc (svc/pointing): op start
        {mode, points, settle_s, flipped} | abort | apply | discard | status | boresight_measure
        {avg_s} | boresight_apply | boresight_discard | boresight_aim {aim: model | widefield |
        c8} | boresight_clear; the reply's data is the status (with .boresight)."""
        what = str(args.get("op") or "status")
        req = mpb.PointingRequest()
        if what == "start":
            req.start.mode = str(args.get("mode") or "site")
            req.start.points = int(args.get("points") or 0)
            req.start.settle_s = float(args.get("settle_s") or 0)
            req.start.flipped = bool(args.get("flipped", False))
        elif what in ("abort", "apply", "discard", "status", "boresight_apply", "boresight_discard", "boresight_clear"):
            setattr(req, what, True)
        elif what == "boresight_measure":
            req.boresight_measure.avg_s = float(args.get("avg_s") or 0)
        elif what == "boresight_aim":
            req.boresight_aim = str(args.get("aim") or "")
        else:
            return False, f"unknown pointing op '{what}'", None
        out = self.client.query("svc/pointing", req.SerializeToString(), timeout=10)
        if out is None:
            return False, "no reply from mount-svc (is 'mount-svc serve' running?)", None
        r = mpb.PointingReply()
        r.ParseFromString(out)
        return r.ok, r.message, _msg_to_dict(r.status)

    def _passes(self, args: dict):
        """Upcoming passes, sorted by AOS.

        Watch list (default): the named objects, each pass planned by mount-svc.
        all=True: every object in the group. Passes are found here (cheap) and planned only on
        request (op pass_plan), because planning takes ~0.25 s per pass on the Pi. Groups with
        more than ALL_MAX objects are refused.
        min_max_el_deg: keep passes that culminate at least this high.
        start_ns: search from this time instead of now (tests; planning ahead).
        max_mag: keep passes predicted brighter than this (unknown magnitudes are dropped).
        min_size_arcsec: keep passes whose largest angular size (largest dimension over the
            closest range) is at least this (unknown sizes are dropped).
        lighting: "any" (default), "sunlit" (the satellite is sunlit for part of the pass) or
            "dark_sky" (sunlit, with the Sun below -6 deg at the site at culmination).
        Each row gets sunlit_frac (0..1) and sun_el_deg (at culmination).
        """
        group = args.get("group", "stations")
        hours = float(args.get("hours", 12))
        min_max_el = float(args.get("min_max_el_deg", 0))
        sats, note = self.tles.group(group)
        rows, missing, bad = [], [], 0
        if args.get("all"):
            if len(sats) > ALL_MAX:
                return False, (f"'{group}' has {len(sats)} objects, too many to search them all "
                               f"(limit {ALL_MAX}); list names in Watch instead"), None
            if self.settings.site is None:
                return False, "no site location", None
            mask = self.settings.tracking.horizon_min_el_deg * DEG
            t0 = int(args.get("start_ns") or 0) or time.time_ns()
            for name, (l1, l2) in sats.items():
                try:
                    sat = SatelliteTarget(self.settings.site, l1, l2, name=name)
                    found = planner.find_passes(sat, t0, t0 + int(hours * 3600 * NS), mask)
                except (ValueError, SgpError):
                    bad += 1  # decayed or a bad element set
                    continue
                for p in found:
                    if math.degrees(p.max_el) < min_max_el:
                        continue
                    rows.append({
                        "name": name, "line1": l1, "line2": l2, "planned": False,
                        "rise_ns": str(p.rise_ns), "culmination_ns": str(p.culmination_ns), "set_ns": str(p.set_ns),
                        "max_el_deg": math.degrees(p.max_el), "culmination_az_deg": math.degrees(p.culmination_az),
                        "chosen": {}, "plans": [],
                    })
        else:
            chosen, notes = _match_names(sats, args.get("names") or [])
            missing = notes["missing"]
            if notes["capped"]:
                return False, (f"'{notes['capped']}' matches {notes['count']} objects in '{group}'; use a more specific "
                               f"name or a catalog number (or Objects: all in group)"), {"passes": [], "names": sorted(sats)}
            for name in chosen:
                tle = sats[name]
                rep = self._svc_passes(name, tle, int(args.get("start_ns") or 0), hours)
                if rep is None:
                    return False, "no reply from mount-svc: is 'mount-svc serve' running?", None
                for p in rep.passes:
                    if p.max_el_deg < min_max_el:
                        continue
                    d = _msg_to_dict(p)
                    d.update(name=name, line1=tle[0], line2=tle[1], planned=True)
                    rows.append(d)
        lighting = args.get("lighting", "any")
        if lighting not in ("any", "sunlit", "dark_sky"):
            return False, f"unknown lighting filter '{lighting}'", None
        rows = [r for r in rows if self._add_lighting(r) and _lit_enough(r, lighting)]
        max_mag = args.get("max_mag")
        no_mag = 0
        if max_mag not in (None, "", "any"):
            no_mag = sum(r["peak_mag"] is None for r in rows)
            rows = [r for r in rows if r["peak_mag"] is not None and r["peak_mag"] <= float(max_mag)]
        min_size = args.get("min_size_arcsec")
        no_size = 0
        if min_size not in (None, "", "any", 0):
            no_size = sum(r["ang_size_arcsec"] is None for r in rows)
            rows = [r for r in rows if r["ang_size_arcsec"] is not None and r["ang_size_arcsec"] >= float(min_size)]
        rows = _merge_docked(rows)
        rows.sort(key=lambda r: int(r["rise_ns"]))
        shown = rows[:PASS_ROWS_MAX]
        what = f"{len(sats)} objects in '{group}'" if args.get("all") else (
            f"watching {', '.join(chosen)}" if chosen else "no watched objects")
        msg = f"{len(rows)} passes in {hours:g} h ({what}"
        msg += f", max el ≥ {min_max_el:g}°" if min_max_el > 0 else ""
        msg += {"any": ")", "sunlit": ", sunlit)", "dark_sky": ", sunlit in a dark sky)"}[lighting]
        if len(rows) > len(shown):
            msg += f"; showing the first {len(shown)}"
        msg += f"; TLEs {note}"
        if max_mag not in (None, "", "any"):
            msg += f"; brighter than mag {float(max_mag):g}" + (f" ({no_mag} without a magnitude hidden)" if no_mag else "")
        if min_size not in (None, "", "any", 0):
            msg += f"; at least {float(min_size):g}\" across" + (f" ({no_size} without a size hidden)" if no_size else "")
        msg += f"; {self.satcat.note}"
        if bad:
            msg += f"; {bad} element sets failed (decayed?)"
        if missing:
            msg += f"; nothing in '{group}' matches: {', '.join(missing)}"
        return True, msg, {"passes": shown, "names": sorted(sats)}

    def _add_lighting(self, row: dict) -> bool:
        """Adds what the passes table shows about seeing the satellite (always returns True):

        sunlit_frac     fraction of the pass with the satellite in sunlight (10 s steps)
        sun_el_deg      the Sun's elevation at the site at culmination
        peak_mag        brightest predicted visual magnitude while sunlit (None: unknown or
                        in shadow), and peak_mag_ns when; mag_estimated if from the RCS
        std_mag         the catalogue's intrinsic magnitude (quicksat.mag standard)
        size_m          dimensions (m); size_estimated if from the RCS
        ang_size_arcsec largest dimension over the closest range; min_range_km
        """
        keys = ("sunlit_frac", "sun_el_deg", "peak_mag", "peak_mag_ns", "mag_estimated", "std_mag", "size_m",
                "size_estimated", "ang_size_arcsec", "min_range_km")
        for k in keys:
            row.setdefault(k, None)
        if self.settings.site is None:
            return True
        site = self.settings.site
        rise, set_, culm = int(row["rise_ns"]), int(row["set_ns"]), int(row["culmination_ns"])
        sun_az, sun_el = astro.sun_observed(np.int64(culm), site)
        row["sun_el_deg"] = round(float(np.degrees(sun_el)), 1)
        try:
            sat = SatelliteTarget(site, row["line1"], row["line2"])
            t = np.linspace(rise, set_, max(2, (set_ - rise) // (10 * NS) + 1)).astype(np.int64)
            lit = sat.sunlit(t)
            enu = sat.geometric_enu_km(t)
        except (ValueError, SgpError):
            return True
        row["sunlit_frac"] = round(float(np.mean(lit)), 3)
        rng = np.linalg.norm(enu, axis=-1)
        row["min_range_km"] = round(float(rng.min()), 1)
        try:
            self.satcat.load()
            info = self.satcat.get(row["line1"][2:7])
        except Exception:  # noqa: BLE001 - brightness is a nicety; never fail the pass list
            log.exception("satellite catalogue")
            info = None
        if info is None:
            return True
        if info.size_m:
            row["size_m"], row["size_estimated"] = list(info.size_m), info.size_estimated
            row["ang_size_arcsec"] = round(math.degrees(info.max_size_m / 1000 / rng.min()) * 3600, 1)
        row["std_mag"], row["mag_estimated"] = info.std_mag, info.mag_estimated
        if info.std_mag is not None and lit.any():
            u = enu / rng[:, None]
            sun = astro.azel_to_enu(np.float64(sun_az), np.float64(sun_el))
            phase = np.arccos(np.clip(-(u @ sun), -1, 1))  # Sun-satellite-observer angle
            el = np.arcsin(np.clip(u[:, 2], -1, 1))
            mag = np.where(lit, satcat.predicted_mag(info.std_mag, rng, phase, el), np.inf)
            k = int(np.argmin(mag))
            row["peak_mag"], row["peak_mag_ns"] = round(float(mag[k]), 1), str(int(t[k]))
        return True

    # -- ADS-B aircraft --------------------------------------------------------------------------
    def _aircraft(self, args: dict):
        """Aircraft from the local ADS-B receiver within max_range_km (horizontal) of the site,
        extrapolated to now, with their closest approach over the next 15 min of straight
        flight. show: "up" (above the horizon mask now), "soon" (now or within 15 min) or "all".
        selected: an ICAO address; adds its trail and predicted path for the map and sky."""
        site = self.settings.site
        if site is None:
            return False, "no site location", None
        max_range = float(args.get("max_range_km", 100))
        show = args.get("show", "soon")
        mask = self.settings.tracking.horizon_min_el_deg
        now = time.time_ns()
        rows, sel_detail = [], None
        selected = str(args.get("selected") or "").lower()
        for icao, a in self.adsb.aircraft().items():
            tgt = adsb.AircraftTarget(site, a)
            enu = tgt.enu_m(np.array([now, now + NS], dtype=np.int64))
            horiz_km = float(np.hypot(enu[0, 0], enu[0, 1])) / 1000
            if horiz_km > max_range and icao != selected:
                continue
            rng = np.linalg.norm(enu, axis=-1)
            u = enu / rng[:, None]
            az, el = astro.enu_to_azel(enu[0])
            ca = adsb.closest_approach(tgt, now)
            el_deg, max_el = math.degrees(el), math.degrees(ca["max_el_rad"])
            if icao != selected and ((show == "up" and el_deg < mask) or (show == "soon" and max_el < mask)):
                continue
            lon, lat, _h = tgt.lonlat(np.int64(now))
            rows.append({
                "icao": icao, "label": a.label, "flight": a.flight, "reg": a.reg, "type": a.type, "squawk": a.squawk,
                "category": a.category, "alt_m": round(a.alt_m), "alt_source": a.alt_source, "gs_m_s": round(a.gs_m_s, 1),
                "track_deg": a.track_deg, "vrate_m_s": round(a.vrate_m_s, 1), "age_s": round((now - a.t_pos_ns) / NS, 1),
                "lon": round(float(lon[0]), 5), "lat": round(float(lat[0]), 5), "range_km": round(float(rng[0]) / 1000, 2),
                "horiz_km": round(horiz_km, 2), "az_deg": round(math.degrees(az), 2), "el_deg": round(el_deg, 2),
                "rate_deg_s": round(math.degrees(math.acos(min(1.0, float(u[0] @ u[1])))), 3),
                "cpa_in_s": round((ca["t_ns"] - now) / NS), "cpa_km": round(ca["range_m"] / 1000, 2),
                "cpa_el_deg": round(math.degrees(ca["el_rad"]), 1), "max_el_deg": round(max_el, 1),
                "max_rate_deg_s": round(math.degrees(ca["max_rate_rad_s"]), 3),
            })
            if icao == selected:
                t = np.arange(now, now + 600 * NS + 1, 5 * NS, dtype=np.int64)
                plon, plat, _ = tgt.lonlat(t)
                paz, pel = tgt.observed(t)
                sel_detail = {
                    "icao": icao,
                    "trail": [[round(lo, 5), round(la, 5)] for _t, la, lo, _alt in a.trail],
                    "path": [[round(float(x), 5), round(float(y), 5)] for x, y in zip(plon, plat)],
                    "sky": [[round(math.degrees(x), 2), round(math.degrees(y), 2), 1] for x, y in zip(paz, pel)],
                }
        rows.sort(key=lambda r: r["range_km"])
        what = {"up": "above the horizon mask", "soon": "up now or within 15 min", "all": "any elevation"}.get(show, show)
        msg = f"{len(rows)} aircraft within {max_range:g} km, {what}; {self.adsb.note}"
        return self.adsb.ok, msg, {"aircraft": rows, "site": [site.longitude_deg, site.latitude_deg],
                                   "selected": sel_detail, "mask_deg": mask}

    # -- SOCRATES conjunctions ------------------------------------------------------------------
    def _active_tles(self) -> dict[str, tuple[str, str, str]]:
        sats, _note = self.tles.group("active")
        return {satcat.norad_key(l1[2:7]): (name, l1, l2) for name, (l1, l2) in sats.items()}

    def _mag_at(self, cat: str, range_km: float, phase_rad: float, el_deg: float):
        info = self.satcat.get(cat)
        if info is None or info.std_mag is None:
            return None, False
        m = satcat.predicted_mag(info.std_mag, range_km, phase_rad, math.radians(el_deg))
        return round(float(m), 1), info.mag_estimated

    def _conjunctions(self, args: dict):
        """SOCRATES conjunctions in the next `hours` within `max_range_km`, with the event above
        the horizon mask at the site. lighting: any | sunlit | dark_sky (as for passes, at TCA).
        max_mag: keep events where either object is predicted at least this bright. Pairs moving
        slower than COORBIT_KM_S relative to each other (formation flyers, docked or co-located
        satellites) are left out unless coorbiting is true."""
        if self.settings.site is None:
            return False, "no site location", None
        hours = float(args.get("hours", 48))
        max_range = float(args.get("max_range_km", 1))
        lighting = args.get("lighting", "any")
        if lighting not in ("any", "sunlit", "dark_sky"):
            return False, f"unknown lighting filter '{lighting}'", None
        conj = self.socrates.load()
        self.satcat.load()
        now = int(args.get("start_ns") or 0) or time.time_ns()
        rows = socrates.screen(conj, self._active_tles(), self.settings.site, now, now + int(hours * 3600 * NS), max_range,
                               self.settings.tracking.horizon_min_el_deg)
        n_vis = len(rows)
        if not args.get("coorbiting"):
            rows = [r for r in rows if r["speed_km_s"] >= COORBIT_KM_S]
        n_co = n_vis - len(rows)
        if lighting != "any":
            rows = [r for r in rows if r["sunlit"] and (lighting == "sunlit" or r["sun_el_deg"] < -6)]
        for r in rows:
            phase = r.pop("phase_rad")
            for k in ("1", "2"):
                m, est = self._mag_at(r["cat" + k], r["obs_range_km"], phase, r["el_deg"]) if r["sunlit"] else (None, False)
                r["mag" + k], r["mag_estimated" + k] = m, est
            known = [m for m in (r["mag1"], r["mag2"]) if m is not None]
            r["mag"] = min(known) if known else None
            # Seen from the site the two are at most range / observer range apart at TCA.
            r["sep_max_arcsec"] = round(r["range_km"] / r["obs_range_km"] * 206264.8, 1)
        max_mag = args.get("max_mag")
        if max_mag not in (None, "", "any"):
            rows = [r for r in rows if r["mag"] is not None and r["mag"] <= float(max_mag)]
        rows.sort(key=lambda r: int(r["tca_ns"]))
        shown = rows[:PASS_ROWS_MAX]
        msg = f"{len(rows)} conjunctions within {max_range:g} km in {hours:g} h visible from the site"
        if n_co and not args.get("coorbiting"):
            msg += f" ({n_co} co-orbiting pairs hidden)"
        if len(rows) > len(shown):
            msg += f"; showing the first {len(shown)}"
        msg += f"; {self.socrates.note}; {self.satcat.note}"
        return True, msg, {"conjunctions": shown}

    def _conjunction_detail(self, args: dict):
        """Both objects' sky paths through the primary's pass, the closest approach as seen from
        the site, and the pass to track (the primary: the object with an element set)."""
        site = self.settings.site
        cat1, cat2, prim = str(args["cat1"]), str(args["cat2"]), str(args["primary"])
        tca = int(args["tca_ns"])
        try:
            pair = self.socrates.pair(cat1, cat2)
        except OSError as e:
            pair = {}
            log.warning("SOCRATES data.php: %s", e)
        active = self._active_tles()
        sec = cat2 if prim == cat1 else cat1
        p_tle = active.get(prim) or pair.get(prim)
        s_tle = pair.get(sec) or active.get(sec)
        if p_tle is None:
            return False, f"no element set for {prim}", None
        mask = self.settings.tracking.horizon_min_el_deg * DEG
        sat = SatelliteTarget(site, p_tle[1], p_tle[2], name=p_tle[0])
        found = planner.find_passes(sat, tca - 40 * 60 * NS, tca + 40 * 60 * NS, mask)
        p = next((q for q in found if q.rise_ns <= tca <= q.set_ns), None)
        if p is None:
            return False, f"{p_tle[0]} is below the horizon mask at TCA with the current elements", None
        row = {"name": p_tle[0], "line1": p_tle[1], "line2": p_tle[2], "planned": False, "chosen": {}, "plans": [],
               "rise_ns": str(p.rise_ns), "culmination_ns": str(p.culmination_ns), "set_ns": str(p.set_ns),
               "max_el_deg": math.degrees(p.max_el), "culmination_az_deg": math.degrees(p.culmination_az)}
        self._add_lighting(row)
        ok, _m, prev = self._pass_preview(row)
        if not ok:
            return False, _m, None
        az, el = sat.observed(np.int64(tca))
        lon, lat, _alt = self._subsat(sat, np.array([tca], dtype=np.int64))
        prev["ground"]["mark"] = [round(float(lon[0]), 2), round(float(lat[0]), 2)]
        out = {"pass": row, **prev, "tca_azel": [round(math.degrees(az), 2), round(math.degrees(el), 2)],
               "secondary": {"cat": sec, "name": s_tle[0] if s_tle else "", "has_elements": s_tle is not None},
               "sky2": None, "min_sep_arcsec": None, "min_sep_ns": None}
        if s_tle is not None:
            sat2 = SatelliteTarget(site, s_tle[1], s_tle[2], name=s_tle[0])
            ts = np.unique(np.concatenate([np.arange(p.rise_ns, p.set_ns, 5 * NS, dtype=np.int64), [p.set_ns]]))
            az2, el2 = sat2.observed(ts)
            lit2 = sat2.sunlit(ts)
            out["sky2"] = [[round(math.degrees(a), 2), round(math.degrees(e), 2), int(bool(s_))] for a, e, s_ in zip(az2, el2, lit2)]
            # Smallest angle between the two as seen from the site, within 2 min of TCA.
            tt = np.arange(tca - 120 * NS, tca + 120 * NS, NS // 10, dtype=np.int64)
            u1 = sat.geometric_enu_km(tt)
            u2 = sat2.geometric_enu_km(tt)
            u1 /= np.linalg.norm(u1, axis=-1, keepdims=True)
            u2 /= np.linalg.norm(u2, axis=-1, keepdims=True)
            sep = np.degrees(np.arccos(np.clip(np.sum(u1 * u2, axis=-1), -1, 1))) * 3600
            k = int(np.argmin(sep))
            out["min_sep_arcsec"], out["min_sep_ns"] = round(float(sep[k]), 1), str(int(tt[k]))
        plan_ok, _pm, plan = self._pass_plan(row)
        if plan_ok:
            row.update({k: plan["pass"][k] for k in ("chosen", "plans", "planned") if k in plan["pass"]})
        sep_txt = f", {out['min_sep_arcsec']:.0f}\" apart at best" if out["min_sep_arcsec"] is not None else ""
        return True, f"{p_tle[0]} × {out['secondary']['name'] or sec}{sep_txt}", out

    def _svc_passes(self, name: str, tle: tuple[str, str], start_ns: int, hours: float):
        req = mpb.PassesRequest(tle=mpb.Tle(name=name, line1=tle[0], line2=tle[1]), hours=hours, start_ns=start_ns)
        out = self.client.query("svc/passes", req.SerializeToString(), timeout=60)
        if out is None:
            return None
        rep = mpb.PassesReply()
        rep.ParseFromString(out)
        return rep

    def _pass_plan(self, args: dict):
        """mount-svc's plans for one pass (rows from an all-in-group search are unplanned)."""
        rise, set_ = int(args["rise_ns"]), int(args["set_ns"])
        start = rise - 120 * NS
        rep = self._svc_passes(str(args.get("name", "")), (str(args["line1"]), str(args["line2"])), start,
                               (set_ - start) / 3600 / NS + 0.05)
        if rep is None:
            return False, "no reply from mount-svc: is 'mount-svc serve' running?", None
        if not rep.ok or not rep.passes:
            return False, rep.message or "pass not found", None
        p = min(rep.passes, key=lambda q: abs(q.rise_ns - rise))
        d = _msg_to_dict(p)
        d.update(name=args.get("name", ""), line1=args["line1"], line2=args["line2"], planned=True)
        self._add_lighting(d)
        # chosen is a message field: left out of the dict when mount-svc found no plan for the pass.
        d.setdefault("chosen", {})
        mode = d["chosen"].get("mode") or "no plan fits"
        return True, f"planned {d['name']}: {mode}", {"pass": d}

    # -- lifecycle ------------------------------------------------------------------------------
    async def _telemetry_pump(self) -> None:
        while True:
            await asyncio.sleep(0.1)  # 10 Hz to browsers
            if self._latest_tel is not None and self.clients:
                try:
                    self._broadcast(self._telemetry_msg(self._latest_tel), "telemetry")
                except Exception:  # noqa: BLE001
                    log.exception("telemetry conversion failed")

    async def _index(self, _request):
        return web.FileResponse(self.static_dir / "index.html")

    async def _coast_local(self, _request):
        """GET /coast-local.json: the high-resolution coastline around the site that
        tools/coast_local.py builds (kept out of the repository: it gives away the site). 204
        until it exists (not 404, which browsers log as an error), and the GUI then keeps the
        1:110m world map."""
        p = gnss.cache_path().parent / "coast-local.json"
        if not p.is_file():
            return web.Response(status=204)
        return web.FileResponse(p, headers={"Content-Type": "application/json"})

    def _fits_roots(self) -> list[Path]:
        st = self.settings
        return [Path(d).expanduser().resolve() for d in {st.dslr.data_dir, st.zwo.data_dir, st.widefield.data_dir}]

    async def _fits(self, request: web.Request) -> web.StreamResponse:
        """GET /fits?path=<a capture's path on the Pi>[&bin=2|4]: a saved FITS frame for the
        browser's FITS viewer (js9.html), from the cameras' data directories only; bin sums
        b x b pixels (mean, so the counts stay in the camera's units) for slow links."""
        raw = request.query.get("path", "")
        try:
            p = Path(raw).expanduser().resolve(strict=True)
        except (OSError, RuntimeError):
            raise web.HTTPNotFound(text="no such file") from None
        if p.suffix.lower() not in (".fits", ".fit", ".fts") or not any(p.is_relative_to(r) for r in self._fits_roots()):
            raise web.HTTPForbidden(text="only FITS files in the cameras' data directories")
        try:
            b = int(request.query.get("bin", "1"))
        except ValueError:
            b = 1
        lum = request.query.get("view") == "lum"
        headers = {"Content-Disposition": f'inline; filename="{p.name}"'}
        if b <= 1 and not lum:
            return web.FileResponse(p, headers={**headers, "Content-Type": "application/fits"})
        b = min(max(b, 1), 8)
        data, body = await asyncio.get_running_loop().run_in_executor(None, _binned_fits, p, b, lum)
        tag = ("_lum" if lum else "") + (f"_bin{b}" if b > 1 else "")
        return web.Response(body=body, content_type="application/fits",
                            headers={"Content-Disposition": f'inline; filename="{p.stem}{tag}{p.suffix}"'})

    def make_app(self) -> web.Application:
        app = web.Application()

        async def no_stale_files(_request, response):
            # Browsers otherwise cache the GUI's modules heuristically and can mix old and new
            # versions after an update (an import fails and the page stays blank). no-cache
            # still allows cheap revalidation (ETag / 304).
            response.headers.setdefault("Cache-Control", "no-cache")

        app.on_response_prepare.append(no_stale_files)
        app.router.add_get("/", self._index)
        app.router.add_get("/ws", self._ws)
        app.router.add_get("/fits", self._fits)
        app.router.add_get("/coast-local.json", self._coast_local)
        app.router.add_static("/", self.static_dir, show_index=False)
        return app

    async def start(self) -> None:
        self.loop = asyncio.get_running_loop()
        self.client = MountClient(self.settings.zenoh)
        s = self.client.session
        self._subs = [
            s.declare_subscriber(self.client.key("mount/telemetry"), lambda smp: self._on_zenoh("telemetry", smp.payload.to_bytes())),
            s.declare_subscriber(self.client.key("svc/status"), lambda smp: self._on_zenoh("status", smp.payload.to_bytes())),
            s.declare_subscriber(self.client.key("camera/*/status"), lambda smp: self._on_zenoh("camstatus", smp.payload.to_bytes())),
            s.declare_subscriber(self.client.key("camera/*/frame"), lambda smp: self._on_zenoh("camframe", smp.payload.to_bytes())),
            s.declare_subscriber(self.client.key("camera/*/centroid"), lambda smp: self._on_zenoh("centroid", smp.payload.to_bytes())),
            s.declare_subscriber(self.client.key("camera/*/spectrum"), lambda smp: self._on_zenoh("spectrum", smp.payload.to_bytes())),
            s.declare_subscriber(self.client.key("focuser/*/status"), lambda smp: self._on_zenoh("focuser", smp.payload.to_bytes())),
            s.declare_subscriber(self.client.key("filterwheel/*/status"), lambda smp: self._on_zenoh("filterwheel", smp.payload.to_bytes())),
        ]
        self._pump = asyncio.ensure_future(self._telemetry_pump())
        if self.settings.neo.enabled:
            self.neo.on_update = self._neo_updated
            self._neo_updated()  # alerts from the disk cache right away
            self.neo.start()
        if self.settings.transits.enabled:
            self.transit_feeds.start()
        if self.settings.socrates.alert and self.settings.site is not None:
            threading.Thread(target=self._conj_alert_loop, daemon=True, name="socrates-alerts").start()
        if self.settings.transients.enabled and self.settings.site is not None:
            threading.Thread(target=self._transient_loop, daemon=True, name="transient-alerts").start()
        log.info("push notifications: %s", self.notifier.note)
        self._runner = web.AppRunner(self.make_app())
        await self._runner.setup()
        site = web.TCPSite(self._runner, self.host, self.port)
        await site.start()
        log.info("GUI on http://%s:%d", self.host, self.port)

    async def stop(self) -> None:
        self._pump.cancel()
        self.neo.stop()
        self._conj_stop.set()
        self._pool.shutdown(wait=False, cancel_futures=True)
        for ws, c in list(self.clients.items()):
            c.close()
            await ws.close()
        if self._runner:
            await self._runner.cleanup()
        for sub in self._subs:
            try:
                sub.undeclare()
            except Exception:  # noqa: BLE001
                pass
        if self.client:
            self.client.close()

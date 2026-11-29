# SPDX-License-Identifier: GPL-3.0-or-later
"""Measure & report jobs for the gateway (NEOs screen): find the frames a camera took of the
selected object, measure them (astrometry.py), run the identification checks (identify.py),
and write the ADES report to <data_dir>/reports/ for the observer to check and submit.

Nothing is submitted: sending observations under an MPC code is the observer's step.
"""
from __future__ import annotations

import base64
import itertools
import json
import logging
import math
import threading
import time
from pathlib import Path

import numpy as np

from . import astrometry as am, identify
from .config import SystemSettings
from .targets import EphemTarget

log = logging.getLogger(__name__)
NS = 1_000_000_000
EXTS = (".fits", ".fit", ".fts", ".ser")


def _sexa(deg: float, hours: bool) -> str:
    v = (deg % 360) / 15 if hours else deg
    s = "-" if v < 0 else ("+" if not hours else "")
    v = abs(v)
    a, b = int(v), int((v % 1) * 60)
    c = ((v * 60) % 1) * 60
    return f"{s}{a:02d} {b:02d} {c:0{6 if hours else 5}.{3 if hours else 2}f}"


class Measurer:
    def __init__(self, settings: SystemSettings, feeds, tles=None, fetch=None, data_root: Path | None = None):
        """feeds: neo.NeoFeeds (events and ephemerides); tles() -> {name: (l1, l2)} of active
        satellites (or None); fetch: the HTTP getter (tests replace it)."""
        self.s = settings
        self.feeds = feeds
        self.tles = tles
        self.fetch = fetch
        self.data_root = Path(data_root).expanduser() if data_root else None
        self._jobs: dict[int, dict] = {}
        self._ids = itertools.count(1)
        self._lock = threading.Lock()

    # where the frames are
    def camera_dir(self, camera: str) -> Path:
        if self.data_root:
            return self.data_root / camera
        d = {"zwo": self.s.zwo.data_dir, "dslr": self.s.dslr.data_dir, "widefield": self.s.widefield.data_dir}.get(camera)
        if d is None:
            raise ValueError(f"unknown camera '{camera}'")
        return Path(d).expanduser() / camera

    def reports_dir(self) -> Path:
        base = self.data_root or Path(self.s.zwo.data_dir).expanduser()
        return base / "reports"

    def focal_mm(self, camera: str) -> float:
        if camera == "widefield":
            return float(self.s.widefield.focal_mm)
        im = self.s.imaging
        cands = [p for p in im.profiles.values() if p.camera_service == camera]
        if not cands:
            raise ValueError(f"no imaging profile for the {camera} camera (system file imaging:)")
        dflt = im.profiles.get(im.default)
        return float((dflt if dflt in cands else cands[0]).focal_mm)

    def find_frames(self, camera: str, minutes: float, now_ns: int | None = None) -> list[Path]:
        now = (now_ns or time.time_ns()) / NS
        root = self.camera_dir(camera)
        if not root.exists():
            return []
        out = [p for p in root.rglob("*") if p.suffix.lower() in EXTS and p.is_file() and p.stat().st_mtime >= now - minutes * 60]
        return sorted(out, key=lambda p: p.stat().st_mtime)

    def frames_summary(self, camera: str, minutes: float) -> dict:
        files = self.find_frames(camera, minutes)
        return {"camera": camera, "minutes": minutes, "files": [p.name for p in files[-200:]], "count": len(files),
                "dir": str(self.camera_dir(camera))}

    # jobs
    def start(self, ev: dict, camera: str, minutes: float) -> int:
        jid = next(self._ids)
        job = {"id": jid, "state": "running", "progress": "starting", "percent": 0, "event": ev["key"], "des": ev["des"],
               "started": time.time()}
        with self._lock:
            self._jobs[jid] = job
        threading.Thread(target=self._run, args=(job, ev, camera, minutes), daemon=True, name=f"measure-{jid}").start()
        return jid

    def status(self, jid: int) -> dict:
        with self._lock:
            j = self._jobs.get(int(jid))
            if j is None:
                raise ValueError(f"no measurement job {jid}")
            return dict(j)

    def _run(self, job: dict, ev: dict, camera: str, minutes: float) -> None:
        def say(m, frac=None):
            job["progress"] = m
            if frac is not None:
                job["percent"] = max(job["percent"], int(round(100 * min(1.0, frac))))
        try:
            job["result"] = self.measure(ev, camera, minutes, say)
            job["state"], job["percent"] = "done", 100
            job["progress"] = job["result"]["verdict"] if job["result"].get("ok") else job["result"]["message"]
        except Exception as e:  # noqa: BLE001
            log.exception("measurement failed")
            job["state"], job["progress"] = "error", f"{type(e).__name__}: {e}"[:300]

    def _ephem(self, ev: dict, say) -> EphemTarget:
        say("fetching the ephemeris")
        t0 = time.time()
        jobe = self.feeds.ephemeris(ev)
        while jobe.state == "pending" and time.time() - t0 < 300:
            time.sleep(0.5)
            jobe = self.feeds.ephemeris(ev)
        if jobe.state != "ok":
            raise RuntimeError(f"no ephemeris: {jobe.message}")
        return EphemTarget(self.s.site, jobe.ephem.t_ns, jobe.ephem.xyz_km, ev["des"])

    def _predict(self, eph: EphemTarget):
        site = self.s.site
        return lambda t: am.topo_radec(site, np.atleast_1d(t), eph.geocentric_km(np.atleast_1d(t)))[:2]

    def _gaia(self):
        cache = Path(self.feeds.dir) / "gaia"
        holder = {}

        def gaia_for(ra, dec, rad):
            st = am.gaia_cone(math.degrees(ra), math.degrees(dec), math.degrees(rad), self.s.reporting.gaia_g_max,
                              fetch=self.fetch, cache_dir=cache)
            holder["stars"] = st
            return st
        return gaia_for, holder

    def measure(self, ev: dict, camera: str, minutes: float, say=lambda m, f=None: None, files=None) -> dict:
        """say(text, fraction 0..1): progress. Shares: loading and the ephemeris 6 %, the
        measurement 74 % (astrometry.measure), the checks 20 % (JPL's known-object search is
        the slow one, up to a minute or two)."""
        return self._measure(ev, camera, minutes, say, files)

    def pixel_um(self, camera: str) -> float:
        if camera == "widefield":
            return float(self.s.widefield.pixel_um)
        cands = [p for p in self.s.imaging.profiles.values() if p.camera_service == camera]
        return float(cands[0].pixel_um) if cands else 3.75

    def _measure(self, ev: dict, camera: str, minutes: float, say, files=None) -> dict:
        rep = self.s.reporting
        if self.s.site is None:
            raise RuntimeError("no site position")
        files = [Path(f) for f in files] if files else self.find_frames(camera, minutes)
        if not files:
            raise RuntimeError(f"no frames from the {camera} camera in the last {minutes:g} min ({self.camera_dir(camera)})")
        say(f"loading {len(files)} files", 0.01)
        frames = am.load_frames(files, self.focal_mm(camera), latency_ms=rep.latency_ms, default_pixel_um=self.pixel_um(camera))
        eph = self._ephem(ev, lambda m: say(m, 0.03))
        predict = self._predict(eph)
        unc = 60 * float(ev["unc_arcmin"]) if ev.get("unc_arcmin") else (3.0 if ev.get("ephem") == "horizons" else 60.0)
        gaia_for, holder = self._gaia()
        res = am.measure(frames, predict, gaia_for, unc_arcsec=unc, pointing_err_arcsec=rep.pointing_err_arcsec,
                         progress=lambda m, f=0.0: say(m, 0.06 + 0.74 * f))
        out = {"ok": res.ok, "message": res.message, "frames": res.frames, "camera": camera,
               "fwhm_arcsec": res.fwhm_arcsec, "ref": res.ref}
        if not res.ok:
            return out
        year = 2000.0 + (res.points[len(res.points) // 2].t_ns / NS - 946728000) / (365.25 * 86400)
        hits = am.gaia_conflicts(res.points, holder.get("stars"), year)
        say("checking known asteroids (JPL sb_ident, up to a minute or two)", 0.80)
        known, known_err = None, ""
        try:
            known = identify.known_objects(res.points, self.fetch or _default_fetch())
        except Exception as e:  # noqa: BLE001
            known_err = f"{type(e).__name__}: {e}"[:150]
        say("checking satellites", 0.93)
        sats, sat_err = None, ""
        try:
            tl = self.tles() if self.tles else None
            if tl is None:
                sat_err = "no satellite elements"
            else:
                sats = identify.satellites_near(res.points, self.s.site, tl)
        except Exception as e:  # noqa: BLE001
            sat_err = f"{type(e).__name__}: {e}"[:150]
        say("checking the orbit" + (" against Scout's sampled orbits" if ev.get("ephem") == "scout" else ""), 0.95)
        orbit, orbit_err = None, ""
        try:
            if ev.get("ephem") == "scout":
                orbit = identify.scout_orbit_fit(ev["des"], res.points, self.s.site, self.fetch or _default_fetch())
            else:
                orbit = identify.ephem_fit(res.points, predict)
        except Exception as e:  # noqa: BLE001
            orbit_err = f"{type(e).__name__}: {e}"[:150]
        checks, verdict = identify.evaluate(res, ev, unc_arcsec=unc, gaia_hits=hits, known=known, known_err=known_err,
                                            sats=sats, sat_err=sat_err, orbit=orbit, orbit_err=orbit_err)
        ades = am.ades_psv(res.points, ev, rep)
        stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime(res.points[0].t_ns / NS))
        d = self.reports_dir()
        d.mkdir(parents=True, exist_ok=True)
        base = d / f"{ev['des'].replace(' ', '_')}_{stamp}"
        base.with_suffix(".psv").write_text(ades)
        pts = [{"t_ns": p.t_ns, "utc": time.strftime("%Y-%m-%d %H:%M:%S", time.gmtime(p.t_ns / NS)) + f".{p.t_ns % NS // 10**7:02d}",
                "ra_deg": math.degrees(p.ra), "dec_deg": math.degrees(p.dec), "ra": _sexa(math.degrees(p.ra), True),
                "dec": _sexa(math.degrees(p.dec), False), "sig_arcsec": p.sig_ra_arcsec, "snr": p.snr, "mag": p.mag,
                "n_frames": p.n_frames, **res.predicted[i]} for i, p in enumerate(res.points)]
        out.update({"points": pts, "detection": res.detection, "checks": checks, "verdict": verdict, "ades": ades,
                    "report_file": str(base.with_suffix(".psv")), "zp_mag": res.zp_mag,
                    "known": (known or [])[:10], "satellites": (sats or [])[:10], "orbit": orbit,
                    "stamp_jpeg": base64.b64encode(res.stamp_jpeg).decode("ascii") if res.stamp_jpeg else "",
                    "mpc_code_set": bool(rep.mpc_code)})
        base.with_suffix(".json").write_text(json.dumps({k: v for k, v in out.items() if k != "stamp_jpeg"}, indent=1, default=str))
        return out

    # simulator: a synthetic series of the selected object
    def synth(self, ev: dict, camera: str = "zwo", n: int = 12, exp_s: float = 10.0, cadence_s: float = 15.0,
              say=lambda m: None, start_ns: int | None = None, subdir: str | None = None, stretch: bool = False) -> dict:
        """Frames as the camera on the C8 would take them tracking the object now: real Gaia
        stars around its predicted position, the object at its magnitude (V from the feeds,
        else 18), written where the camera saves frames. For trying Measure & report.
        stretch: space the frames out (up to 2 min apart) so a slow object moves far enough
        against the stars for the measurement (acquire.min_motion_fwhm seeing discs, x1.5)."""
        eph = self._ephem(ev, say)
        predict = self._predict(eph)
        now = start_ns or time.time_ns()
        if stretch and n > 1:
            ra2, dec2 = predict(np.array([now, now + 60 * NS]))
            e, nn = am.sky_offset_arcsec(ra2[0], dec2[0], ra2[1], dec2[1])
            rate_s = max(math.hypot(float(e), float(nn)) / 60, 1e-6)
            need_s = 1.5 * self.s.acquire.min_motion_fwhm * self.s.acquire.seeing_arcsec / rate_s
            # At most 18 min: the series ends now (taken just before), within the ephemeris (from now - 20 min).
            cadence_s = max(cadence_s, exp_s + 1, min(need_s / (n - 1), 120.0, 18 * 60 / (n - 1)))
            if start_ns is None:
                now -= int(((n - 1) * cadence_s + exp_s) * NS)
        ra, dec = predict(np.array([now + int(n * cadence_s / 2 * NS)]))
        prof = [p for p in self.s.imaging.profiles.values() if p.camera_service == camera]
        if not prof:
            raise RuntimeError(f"no imaging profile for the {camera} camera")
        p = prof[0]
        h, w = (p.sensor_px[1], p.sensor_px[0]) if p.sensor_px else (976, 1304)
        diag = math.hypot(w, h) * p.pixel_um * 1e-3 / p.focal_mm
        say("fetching Gaia stars for the field")
        gaia_for, _ = self._gaia()
        stars = gaia_for(float(ra[0]), float(dec[0]), diag / 2 + 0.1 * math.pi / 180)
        say(f"rendering {n} frames")
        mag = float(ev.get("vmag") or 18.0)
        files = am.synth_series(self.s.site, eph.geocentric_km, stars, now, n=n, exp_s=exp_s, cadence_s=cadence_s,
                                size=(h, w), pixel_um=p.pixel_um, focal_mm=p.focal_mm, obj_g=mag, track="object",
                                point_err_arcsec=30.0, seed=int(now % 1000))
        d = self.camera_dir(camera) / (subdir or time.strftime("%Y%m%d", time.gmtime(now / NS)))
        d.mkdir(parents=True, exist_ok=True)
        tag = ev["des"].replace(" ", "_")
        paths = []
        for name, data in files:
            p = d / f"synth_{tag}_{time.strftime('%H%M%S', time.gmtime(now / NS))}_{name.split('_')[-1]}"
            p.write_bytes(data)
            paths.append(p)
        return {"files": len(files), "dir": str(d), "mag": mag, "stars": len(stars), "paths": paths,
                "cadence_s": cadence_s, "span_min": round((n - 1) * cadence_s / 60, 1)}


def _default_fetch():
    from .neo import _http

    return _http

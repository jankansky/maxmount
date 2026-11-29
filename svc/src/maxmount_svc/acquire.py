# SPDX-License-Identifier: GPL-3.0-or-later
"""Acquire (NEOs screen): plan a series of the selected object for the ZWO camera on the C8,
take it, and measure it.

Plan (plan_series):
  exposure  tracking the object, the stars trail at rate x exposure: at most
            acquire.star_trail_max_arcsec (the measurement re-centroids trailed stars; longer
            trails cost plate-solution accuracy), within min_exp_s..max_exp_s.
  frames    enough for the combined S/N target (acquire.target_snr) under a simple model:
            signal 10^(-0.4 (V - zp_mag)) e-/s; sky from sky_mag_arcsec2 over an aperture of
            radius 1.5 x seeing; read noise per (binned) pixel; and at least min_motion_fwhm
            seeing discs of motion over the series (the static-sky subtraction needs it);
            capped by max_frames and max_series_min.
  checks    the object stays above the horizon mask for the series; brightness and S/N.

Run (Acquirer):
  1. track the object (track_ephem, the series plus a margin);
  2. set the camera: RAW16, bin 1, full sensor, the gain and the planned exposure; video on;
  3. settle; optionally centre: plate-solve one frame against Gaia, and if the object is more
     than center_tolerance_arcsec off the centre, add az/el offsets to put it there;
  4. record the series as SER (duration = frames x exposure);
  5. measure it (neomeasure.Measurer): the checked tracklet and the ADES report.
  In the simulator the camera's frames show no real sky, so step 5 measures a synthetic
  series with the same exposures and times instead (and says so).
Nothing is submitted. Abort stops the recording; the mount keeps tracking.
"""
from __future__ import annotations

import itertools
import logging
import math
import threading
import time
from pathlib import Path

import numpy as np

from . import astrometry as am, astro, skyframe
from .config import AcquireSettings, Site

log = logging.getLogger(__name__)
NS = 1_000_000_000
AU_KM = 149_597_870.7


def vmag_hg(h: float, g_km: np.ndarray, t_ns: int, site: Site, slope: float = 0.15) -> float:
    """V from H (the H-G system) and the geometry: heliocentric and topocentric distances and
    the phase angle at time t (g_km: astrometric geocentric position)."""
    sun = skyframe.geocentric("sun", np.int64(t_ns))                     # au
    obj = np.asarray(g_km, float) / AU_KM
    obs = am.observer_gcrs_km(site, [t_ns])[0] / AU_KM
    r_vec = obj - sun                                                    # sun -> object
    d_vec = obj - obs                                                    # observer -> object
    r, d = float(np.linalg.norm(r_vec)), float(np.linalg.norm(d_vec))
    alpha = math.acos(max(-1.0, min(1.0, float(r_vec @ d_vec) / (r * d))))
    phi1 = math.exp(-3.33 * math.tan(alpha / 2) ** 0.63)
    phi2 = math.exp(-1.87 * math.tan(alpha / 2) ** 1.22)
    return h + 5 * math.log10(r * d) - 2.5 * math.log10((1 - slope) * phi1 + slope * phi2)


def snr_model(v: float, exp_s: float, n: int, pix_arcsec: float, cfg: AcquireSettings, pixels_per_bin: int = 1) -> float:
    """Combined S/N of n exposures (shifted and stacked along the motion)."""
    sig = 10 ** (-0.4 * (v - cfg.zp_mag)) * exp_s
    sky_px = 10 ** (-0.4 * (cfg.sky_mag_arcsec2 - cfg.zp_mag)) * pix_arcsec ** 2 * exp_s
    npix = math.pi * (1.5 * cfg.seeing_arcsec / pix_arcsec) ** 2
    rn2 = pixels_per_bin * cfg.read_noise_e ** 2
    s, nse = n * sig, math.sqrt(n * sig + n * npix * (sky_px + rn2))
    return s / nse if nse > 0 else 0.0


def plan_series(v: float, rate_arcsec_min: float, pix_arcsec: float, cfg: AcquireSettings, color: bool = True,
                up_until_s: float | None = None) -> dict:
    """Exposure, frame count and length for an object of magnitude v moving rate_arcsec_min
    (against the stars). pix_arcsec: the camera's pixel; colour sensors are measured in 2x2
    superpixels. up_until_s: how long the object stays above the horizon mask from now."""
    eff_pix = pix_arcsec * (2 if color else 1)
    ppb = 4 if color else 1
    rate_s = max(rate_arcsec_min, 1e-6) / 60
    t_trail = cfg.star_trail_max_arcsec / rate_s
    exp = min(cfg.max_exp_s, max(cfg.min_exp_s, t_trail))
    exp = math.floor(exp * 2) / 2 if exp >= 1 else round(exp, 2)  # 0.5 s steps
    warn = []
    # Frames for the S/N target (closed form for n: snr^2 = n s^2 / (s + npix (sky + rn^2))).
    one = snr_model(v, exp, 1, eff_pix, cfg, ppb)
    n_snr = math.ceil((cfg.target_snr / max(one, 1e-9)) ** 2)
    n_motion = math.ceil(cfg.min_motion_fwhm * cfg.seeing_arcsec / rate_s / exp)
    n = max(cfg.min_frames, n_snr, n_motion)
    cap = min(cfg.max_frames, int(cfg.max_series_min * 60 / exp))
    if up_until_s is not None:
        cap = min(cap, int(max(0.0, up_until_s - 60) / exp))
    if n > cap:
        why = ("the object sets" if up_until_s is not None and cap < min(cfg.max_frames, int(cfg.max_series_min * 60 / exp))
               else f"{cfg.max_frames} frames / {cfg.max_series_min:g} min")
        if n_snr > cap:
            warn.append(f"too faint for the S/N target within {why}: expect S/N {snr_model(v, exp, max(cap, 1), eff_pix, cfg, ppb):.1f}")
        if n_motion > cap:
            warn.append(f"moves too slowly to separate from the stars within {why} "
                        f"({rate_arcsec_min * cap * exp / 60:.1f}\" < {cfg.min_motion_fwhm * cfg.seeing_arcsec:.0f}\")")
        n = max(cap, 0)
    snr = snr_model(v, exp, max(n, 1), eff_pix, cfg, ppb)
    if n < cfg.min_frames:
        warn.append("not enough time above the horizon for a series")
    return {"exp_s": exp, "frames": int(n), "duration_s": round(n * exp, 1), "snr": round(snr, 1), "snr_frame": round(one, 2),
            "v": round(v, 2), "rate_arcsec_min": round(rate_arcsec_min, 2), "star_trail_arcsec": round(rate_s * exp, 1),
            "motion_arcsec": round(rate_s * exp * n, 1), "pix_arcsec": round(eff_pix, 3), "gain": cfg.gain,
            "warnings": warn, "ok": n >= cfg.min_frames and snr >= 6.5}


class Acquirer:
    """Runs acquisition jobs for the gateway. hooks: target(cmd) -> (ok, msg, data);
    camera(args) -> (ok, msg, data); camera_status(id) -> dict | None; service_status() ->
    ServiceStatus | None; track(ev, duration_s) -> (ok, msg, data)."""

    def __init__(self, settings, feeds, measurer, *, camera, camera_status, service_status, track, offsets):
        self.s = settings
        self.feeds = feeds
        self.measurer = measurer
        self.camera, self.camera_status, self.service_status = camera, camera_status, service_status
        self.track, self.offsets = track, offsets
        self._jobs: dict[int, dict] = {}
        self._ids = itertools.count(1)
        self._lock = threading.Lock()
        self._active: dict | None = None

    # planning
    def profile(self, camera: str = "zwo"):
        prof = [p for p in self.s.imaging.profiles.values() if p.camera_service == camera]
        if not prof:
            raise RuntimeError(f"no imaging profile for the {camera} camera (system file imaging:)")
        dflt = self.s.imaging.profiles.get(self.s.imaging.default)
        return dflt if dflt in prof else prof[0]

    def plan(self, ev: dict, sky: dict, eph, now_ns: int | None = None) -> dict:
        """The plan for an event, from its ephemeris (eph: neo.Ephem) and the sky summary."""
        cfg = self.s.acquire
        now = now_ns or time.time_ns()
        prof = self.profile("zwo")
        v = ev.get("vmag")
        v_src = "the feed"
        if v is None and ev.get("h") is not None:
            from .targets import EphemTarget

            g = EphemTarget(self.s.site, eph.t_ns, eph.xyz_km).geocentric_km(np.array([now]))[0]
            v, v_src = vmag_hg(float(ev["h"]), g, now, self.s.site), "H and the geometry"
        if v is None:
            v, v_src = 18.0, "a guess (no magnitude known)"
        up_until = None
        el_now = sky["el_deg"]
        mask = self.s.tracking.horizon_min_el_deg
        if el_now >= mask:
            cur = next((u for u in sky["up"] if u["rise_ns"] <= now + 60 * NS <= u["set_ns"]), None)
            up_until = (cur["set_ns"] - now) / NS if cur else 0.0
        p = plan_series(float(v), float(sky["rate_stars_arcsec_min"]), prof.arcsec_per_px, cfg, color=prof.color,
                        up_until_s=up_until)
        p.update({"v_source": v_src, "camera": "zwo", "profile": prof.name, "el_deg": round(el_now, 1),
                  "up_for_min": None if up_until is None else round(up_until / 60, 1)})
        if el_now < mask:
            nxt = next((u for u in sky["up"] if u["rise_ns"] > now), None)
            p["ok"] = False
            p["warnings"].insert(0, f"below the {mask:.0f} deg horizon mask now"
                                 + (f"; rises {time.strftime('%H:%M', time.gmtime(nxt['rise_ns'] / NS))} UTC" if nxt else ""))
        return p

    # jobs
    def start(self, ev: dict) -> int:
        with self._lock:
            if self._active and self._active["state"] == "running":
                raise RuntimeError(f"an acquisition of {self._active['des']} is running")
            jid = next(self._ids)
            job = {"id": jid, "state": "running", "step": "starting", "progress": "starting", "percent": 0,
                   "des": ev["des"], "event": ev["key"], "started": time.time(), "log": [], "abort": False}
            self._jobs[jid] = job
            self._active = job
        threading.Thread(target=self._run, args=(job, ev), daemon=True, name=f"acquire-{jid}").start()
        return jid

    def status(self, jid: int) -> dict:
        with self._lock:
            j = self._jobs.get(int(jid))
            if j is None:
                raise ValueError(f"no acquisition job {jid}")
            return {k: v for k, v in j.items() if k != "abort"}

    def abort(self, jid: int) -> str:
        with self._lock:
            j = self._jobs.get(int(jid))
            if j is None:
                raise ValueError(f"no acquisition job {jid}")
            j["abort"] = True
        if j.get("step") == "recording":
            self.camera({"camera_id": "zwo", "record": {"on": False}})
        return "aborting"

    def _say(self, job, step, text, frac=None):
        job["step"], job["progress"] = step, text
        if frac is not None:
            job["percent"] = max(job["percent"], int(round(100 * min(1.0, frac))))
        job["log"].append(f"{time.strftime('%H:%M:%S', time.gmtime())} {text}")
        job["log"] = job["log"][-40:]

    def _check_abort(self, job):
        if job["abort"]:
            raise _Aborted()

    def _cam(self, args):
        ok, msg, _ = self.camera({"camera_id": "zwo", **args})
        if not ok:
            raise RuntimeError(f"camera: {msg}")
        return msg

    def _run(self, job, ev):
        try:
            job["result"] = self._acquire(job, ev)
            job["state"], job["percent"] = "done", 100
            r = job["result"].get("measure") or {}
            job["progress"] = r.get("verdict") or r.get("message") or "done"
        except _Aborted:
            job["state"], job["progress"] = "aborted", "aborted (the mount keeps tracking)"
        except Exception as e:  # noqa: BLE001
            log.exception("acquisition failed")
            job["state"], job["progress"] = "error", f"{type(e).__name__}: {e}"[:300]

    def _acquire(self, job, ev) -> dict:
        from . import neo

        cfg = self.s.acquire
        say = lambda step, text, f=None: self._say(job, step, text, f)  # noqa: E731
        sim = self.s.backend == "sim"
        # 1. Ephemeris and plan.
        say("plan", "fetching the ephemeris", 0.01)
        eph_job = self.feeds.ephemeris(ev)
        t0 = time.time()
        while eph_job.state == "pending" and time.time() - t0 < 300:
            self._check_abort(job)
            time.sleep(0.5)
            eph_job = self.feeds.ephemeris(ev)
        if eph_job.state != "ok":
            raise RuntimeError(f"no ephemeris: {eph_job.message}")
        now = time.time_ns()
        sky = neo.sky_summary(self.s.site, eph_job.ephem, now, self.s.tracking.horizon_min_el_deg)
        plan = self.plan(ev, sky, eph_job.ephem, now)
        job["plan"] = plan
        if not plan["ok"]:
            raise RuntimeError("not observable as planned: " + "; ".join(plan["warnings"]))
        say("plan", f"plan: {plan['frames']} x {plan['exp_s']:g} s ({plan['duration_s'] / 60:.1f} min), expected S/N {plan['snr']}", 0.03)
        # 2. Track.
        self._check_abort(job)
        margin = cfg.slew_timeout_s + cfg.settle_s + 120
        ok, msg, _ = self.track(ev, plan["duration_s"] + margin)
        if not ok:
            raise RuntimeError(f"track: {msg}")
        say("slew", f"slewing: {msg}", 0.05)
        t0 = time.time()
        while True:
            self._check_abort(job)
            st = self.service_status()
            if st is not None and st.target_name == ev["des"] and st.state == 4:  # SERVICE_STATE_TRACKING
                break
            if time.time() - t0 > cfg.slew_timeout_s:
                raise RuntimeError(f"not tracking after {cfg.slew_timeout_s:g} s ({st.message if st else 'no status'})")
            time.sleep(0.5)
        say("camera", "tracking; setting up the camera", 0.12)
        # 3. Camera.
        cam = self.camera_status("zwo")
        if not cam:
            raise RuntimeError("the ZWO camera service is not running ('mount-svc zwo')")
        if cam.get("recording"):
            raise RuntimeError("the ZWO camera is recording")
        for name, value in (("image_type", "RAW16"), ("bin", "1"), ("roi", "full"), ("gain", f"{plan['gain']:g}"),
                            ("exposure_ms", f"{plan['exp_s'] * 1000:g}")):
            self._cam({"set": {"name": name, "value": value}})
        self._cam({"liveview": True})
        say("settle", f"settling {cfg.settle_s:g} s", 0.14)
        self._sleep(job, cfg.settle_s + 2 * plan["exp_s"])
        # 4. Centre on the object.
        centre_note = "not attempted (acquire.center off)"
        if cfg.center:
            say("centre", "centring: one frame, plate-solved against Gaia", 0.16)
            try:
                centre_note = self._centre(job, ev, eph_job.ephem, plan)
            except _Aborted:
                raise
            except Exception as e:  # noqa: BLE001
                centre_note = f"skipped: {e}"
            say("centre", f"centring {centre_note}", 0.2)
        job["centre"] = centre_note
        # 5. Record.
        self._check_abort(job)
        dur = plan["duration_s"]
        msg = self._cam({"record": {"on": True, "duration_s": dur, "max_frames": plan["frames"]}})
        t_rec = time.time_ns()
        say("recording", msg, 0.22)
        path = None
        t0 = time.time()
        seen_recording = False
        while True:
            cs = self.camera_status("zwo") or {}
            if cs.get("recording"):
                seen_recording = True
            n = int(cs.get("record_frames") or 0)
            el = time.time() - t0
            say("recording", f"recording: {n} of {plan['frames']} frames, {el:.0f} of {dur:.0f} s", 0.22 + 0.48 * min(1.0, el / max(dur, 1)))
            if job["abort"]:
                self._cam({"record": {"on": False}})
                raise _Aborted()
            if seen_recording and not cs.get("recording") and not cs.get("record_stopping"):
                path = cs.get("record_file")
                break
            if el > dur + 120:
                self._cam({"record": {"on": False}})
                raise RuntimeError("the recording did not finish")
            time.sleep(1.0)
        job["record_file"] = path
        say("measure", f"recorded {path}", 0.70)
        # 6. Measure.
        if sim:
            say("measure", "simulator: measuring a synthetic series with the same exposures and times "
                "(the simulated camera shows no real sky)", 0.71)
            syn = self.measurer.synth(ev, "zwo", n=plan["frames"], exp_s=plan["exp_s"], cadence_s=plan["exp_s"],
                                      start_ns=t_rec, subdir="acquire-sim")
            files = syn["paths"]
        else:
            if not path:
                raise RuntimeError("no recording file")
            files = [Path(path)]
        res = self.measurer.measure(ev, "zwo", 0, lambda m, f=None: say("measure", m, None if f is None else 0.71 + 0.29 * f),
                                    files=files)
        return {"plan": plan, "record_file": path, "centre": centre_note, "simulated_frames": sim, "measure": res}

    def _sleep(self, job, s):
        t0 = time.time()
        while time.time() - t0 < s:
            self._check_abort(job)
            time.sleep(0.25)

    def _centre(self, job, ev, eph, plan) -> str:
        """Capture one frame (saved as FITS), solve it, and offset the mount so the object's
        predicted position is at the centre."""
        cfg = self.s.acquire
        cam_dir = self.measurer.camera_dir("zwo")
        before = set(cam_dir.rglob("*.fits")) if cam_dir.exists() else set()
        self._cam({"capture": {"bulb_s": 0}, "timeout_s": 3 * plan["exp_s"] + 30})
        t0 = time.time()
        new = []
        while time.time() - t0 < plan["exp_s"] * 3 + 20:
            self._check_abort(job)
            new = sorted(set(cam_dir.rglob("*.fits")) - before, key=lambda p: p.stat().st_mtime) if cam_dir.exists() else []
            if new:
                break
            time.sleep(0.5)
        if not new:
            raise RuntimeError("no frame captured")
        prof = self.profile("zwo")
        f = am.load_frames([new[-1]], prof.focal_mm, latency_ms=self.s.reporting.latency_ms, default_pixel_um=prof.pixel_um)[0]
        from .targets import EphemTarget

        target = EphemTarget(self.s.site, eph.t_ns, eph.xyz_km)
        ra, dec, _ = am.topo_radec(self.s.site, [f.t_mid_ns], target.geocentric_km(np.array([f.t_mid_ns])))
        gaia_for, _holder = self.measurer._gaia()
        h, w = f.img.shape
        diag = math.hypot(w, h) * f.scale_rad_px
        stars = gaia_for(float(ra[0]), float(dec[0]), diag / 2 + self.s.reporting.pointing_err_arcsec * am.ARCSEC)
        year = 2000.0 + (f.t_mid_ns / NS - 946728000) / (365.25 * 86400)
        from . import platesolve

        sol = None
        dets = am.detect(f.img)
        for rad in (120, 400, self.s.reporting.pointing_err_arcsec):
            sol = platesolve.solve(f.img, float(ra[0]), float(dec[0]), f.scale_rad_px, search_radius=rad * am.ARCSEC,
                                   scale_tol=0.06, year=year, stars=stars, fit_distortion=False, detections=dets)
            if sol.ok:
                break
        if not sol or not sol.ok:
            raise RuntimeError(f"no plate solution ({sol.message if sol else 'not solved'})")
        e, n = am.sky_offset_arcsec(sol.ra, sol.dec, ra[0], dec[0])  # object relative to the frame centre
        off = math.hypot(float(e), float(n))
        if off <= cfg.center_tolerance_arcsec:
            return f"not needed: the object is {off:.0f}\" from the centre"
        # The same offset in az/el: where the object is minus where the camera points.
        az_c, el_c = astro.observed_from_icrs(np.int64(f.t_mid_ns), self.s.site, sol.ra, sol.dec)
        az_o, el_o = astro.observed_from_icrs(np.int64(f.t_mid_ns), self.s.site, float(ra[0]), float(dec[0]))
        d_az = ((float(az_o) - float(az_c) + math.pi) % (2 * math.pi) - math.pi) / am.ARCSEC
        d_el = (float(el_o) - float(el_c)) / am.ARCSEC
        ok, msg, _ = self.offsets(d_az, d_el)
        if not ok:
            raise RuntimeError(f"offsets: {msg}")
        self._sleep(job, self.s.acquire.settle_s)
        return f"moved {off:.0f}\" (az {d_az:+.0f}\", el {d_el:+.0f}\")"


class _Aborted(Exception):
    pass

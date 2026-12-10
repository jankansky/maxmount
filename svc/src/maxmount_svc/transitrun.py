# SPDX-License-Identifier: GPL-3.0-or-later
"""Observe a transit (Transits screen, Observe): the plan, and a job that carries it out.

Plan (plan): from tonight's row (transits.py) and the settings (transits:):
  - slew lead_min before the window (ingress - baseline - sigma), stop at its end;
  - RAW16, bin 1, the full sensor, gain transits.gain, the row's exposure (the target's peak
    at half the full well), the cooled camera at cooler_c;
  - the filter (wheel slot by name), the focus defocus_steps out from best focus (after an
    autofocus if autofocus_first);
  - frames and disk space.

Run (TransitRunner, one at a time):
  1. wait until the slew time (abortable);
  2. track the host (sidereal, until the window ends);
  3. camera, filter, cooler, focus; automatic refocus off (it would undo the defocus):
     the job follows the tube's temperature itself with the focuser's learned slope;
  4. frames back to back until the window ends. A worker measures each one as it lands
     (transitphot.py): headers for AstroImageJ added (OBJECT, OBJCTRA/DEC, FILTER, FOCPOS,
     AIRMASS, SITELAT/LONG/ELEV, ...) and the frame moved into the series directory
     <zwo data>/transits/<UTC date>_<name>/; plate solution, photometry, light curve; the
     first frame centres the target, later ones guide (mount offsets) when it drifts;
  5. the focus back to where it was, automatic refocus as it was; the light curve as CSV and
     the summary as JSON beside the frames.

The site is written into the frames' headers (AIJ needs it for BJD_TDB); the frames stay on
the Pi until the observer copies them.

Simulator (backend sim): the camera shows no real sky, so the window is replayed at sim_speed
with synthetic frames of the real field (transitphot.SynthSky), the transit injected on the
target; the steps that need hardware are tried and skipped when it is not there.
"""
from __future__ import annotations

import itertools
import json
import logging
import math
import queue
import shutil
import threading
import time
from pathlib import Path

import numpy as np

from . import astro, astrometry as am, neosky, transitfield, transitphot as tp, transits

log = logging.getLogger(__name__)
NS = 1_000_000_000
ARCSEC = math.pi / 180 / 3600
SENSOR_DEFAULT = (3008, 3008)


def camera_max_exposure_s(cam: dict | None) -> float | None:
    """The camera's longest exposure from its status (exposure_ms's max), if it reports one."""
    for st in (cam or {}).get("settings", []) or []:
        if st.get("name") == "exposure_ms" and st.get("max"):
            return float(st["max"]) / 1000
    return None


def plan(row: dict, cfg, now_ns: int, pix_arcsec: float, sensor_px, data_dir: Path | None = None,
         cam_max_s: float | None = None) -> dict:
    """What observing this transit takes (see the module docstring)."""
    warn = []
    exp_s = float(row.get("exp_s") or cfg.max_exp_s)
    if cam_max_s and exp_s > cam_max_s:
        warn.append(f"exposure {exp_s:g} s cut to the camera's longest, {cam_max_s:g} s")
        exp_s = float(cam_max_s)
    cadence = exp_s + cfg.overhead_s
    start, end = int(row["start_ns"]), int(row["end_ns"])
    slew = start - int(cfg.lead_min * 60 * NS)
    first = max(start, now_ns + int(cfg.lead_min * 60 * NS))
    ok = end > now_ns + 15 * 60 * NS
    if not ok:
        warn.append("the window ends within 15 minutes")
    elif now_ns > slew:
        warn.append("late: " + ("the window has begun" if now_ns > start else "less than the lead time left")
                    + (", after ingress: part of the transit is lost" if first > row["ingress_ns"] else ""))
    frames = max(0, int((end - first) / NS // cadence))
    w, h = sensor_px
    gb = frames * w * h * 2 / 1e9
    free = None
    if data_dir is not None:
        try:
            d = Path(data_dir).expanduser()
            while not d.exists() and d != d.parent:
                d = d.parent
            free = shutil.disk_usage(d).free / 1e9
        except OSError:
            free = None
    if free is not None and gb > 0.9 * free:
        ok = False
        warn.append(f"not enough disk: {gb:.1f} GB needed, {free:.1f} GB free")
    if row.get("verdict") not in ("good", "marginal"):
        warn.append(f"rated {row.get('verdict')}")
    warn += [f for f in row.get("flags", []) if "zenith" in f or "ephemeris" in f]
    return {"ok": ok, "warnings": warn, "slew_ns": max(slew, now_ns), "first_ns": first, "end_ns": end,
            "exp_s": exp_s, "cadence_s": round(cadence, 1), "frames": frames, "gain": cfg.gain, "filter": cfg.filter,
            "defocus_steps": cfg.defocus_steps, "autofocus_first": cfg.autofocus_first,
            "cooler_c": None if not math.isfinite(cfg.cooler_c) else cfg.cooler_c,
            "data_gb": round(gb, 1), "free_gb": None if free is None else round(free, 1),
            "pixel_arcsec": pix_arcsec, "sensor_px": list(sensor_px)}


class _Aborted(Exception):
    pass


class TransitRunner:
    """Observing jobs for the gateway. hooks (each returns (ok, message, data) unless noted):
    camera(args); camera_status(id) -> dict | None; service_status() -> ServiceStatus | None;
    track(row, until_ns); offsets(d_az_arcsec, d_el_arcsec); focuser(args); focuser_status()
    -> dict | None; wheel(args); wheel_status() -> dict | None."""

    def __init__(self, settings, fields: transitfield.FieldCache, hooks: dict, camera_dir: Path, sim: bool):
        self.s, self.cfg = settings, settings.transits
        self.fields, self.h, self.camera_dir, self.sim = fields, hooks, Path(camera_dir), sim
        self._jobs: dict[int, dict] = {}
        self._ids = itertools.count(1)
        self._lock = threading.Lock()
        self._active: dict | None = None

    # -- jobs ----------------------------------------------------------------------------------
    def start(self, row: dict, pl: dict, pix_arcsec: float, sensor_px) -> int:
        with self._lock:
            if self._active and self._active["state"] in ("waiting", "running"):
                raise RuntimeError(f"already observing {self._active['name']}")
            jid = next(self._ids)
            job = {"id": jid, "state": "waiting", "step": "starting", "progress": "starting", "name": row["name"], "key": row["key"],
                   "row": row, "plan": pl, "started": time.time(), "log": [], "abort": False, "frames": 0, "lc": None,
                   "notes": [], "dir": None, "simulated": self.sim}
            self._jobs[jid] = job
            self._active = job
        threading.Thread(target=self._run, args=(job, pix_arcsec, tuple(sensor_px)), daemon=True, name=f"transit-{jid}").start()
        return jid

    def status(self, jid: int | None = None) -> dict | None:
        with self._lock:
            j = self._jobs.get(int(jid)) if jid else self._active
            if j is None:
                return None
            return {k: v for k, v in j.items() if k not in ("abort", "row") and not k.startswith("_")} | {"transit": {
                k: j["row"].get(k) for k in ("key", "name", "mid_ns", "ingress_ns", "egress_ns", "start_ns", "end_ns", "depth_ppt")}}

    def abort(self, jid: int | None = None) -> str:
        with self._lock:
            j = self._jobs.get(int(jid)) if jid else self._active
            if j is None:
                raise ValueError("no transit job")
            j["abort"] = True
        return "stopping after the current frame (the mount keeps tracking)"

    def _say(self, job, step, text):
        job["step"], job["progress"] = step, text
        job["log"].append(f"{time.strftime('%H:%M:%S', time.gmtime())} {text}")
        job["log"] = job["log"][-60:]

    def _note(self, job, text):
        job["notes"].append(text)
        self._say(job, job["step"], text)

    def _check(self, job):
        if job["abort"]:
            raise _Aborted()

    def _sleep_until(self, job, t_ns):
        while time.time_ns() < t_ns:
            self._check(job)
            time.sleep(min(1.0, max(0.05, (t_ns - time.time_ns()) / NS)))

    def _run(self, job, pix, sensor):
        restore = []
        try:
            self._observe(job, pix, sensor, restore)
            job["state"] = "done"
            job["progress"] = f"done: {job['frames']} frames" + (f" in {job['dir']}" if job["dir"] else "")
        except _Aborted:
            job["state"], job["progress"] = "aborted", f"stopped after {job['frames']} frames (the mount keeps tracking)"
        except Exception as e:  # noqa: BLE001
            log.exception("transit run failed")
            job["state"], job["progress"] = "error", f"{type(e).__name__}: {e}"[:300]
        finally:
            for what, fn in reversed(restore):
                try:
                    fn()
                    job["log"].append(f"{time.strftime('%H:%M:%S', time.gmtime())} restored: {what}")
                except Exception as e:  # noqa: BLE001
                    job["log"].append(f"could not restore {what}: {e}")

    # -- the run -------------------------------------------------------------------------------
    def _observe(self, job, pix, sensor, restore):
        cfg, row, pl, h = self.cfg, job["row"], job["plan"], self.h
        say = lambda step, text: self._say(job, step, text)  # noqa: E731
        # The field first: the comparisons and neighbours, and the stars for the plate solutions.
        say("field", "the field: Gaia DR3 around the target")
        field = self.fields.get(row, pix, sensor)
        chart = field.chart()
        comps = [c["i"] for c in field.comparisons()]
        nbs = [n for n in field.neighbours() if n["status"] == "to check"]
        if field.target is None:
            raise RuntimeError("the host star is not identified in Gaia: no photometry possible")
        if len(comps) < 2:
            raise RuntimeError(f"only {len(comps)} comparison stars in the field")
        idx = [field.target] + comps + [n["i"] for n in nbs]
        roles = ["target"] + ["comp"] * len(comps) + ["neighbour"] * len(nbs)
        names = [row["name"]] + [f"C{k + 1}" for k in range(len(comps))] + [f"N{k + 1}" for k in range(len(nbs))]
        needed = {len(comps) + 1 + k: transitfield.needed_depth(row["depth_ppt"], n["dg"]) for k, n in enumerate(nbs)}
        job["stars"] = {"names": names, "roles": roles, "message": chart["message"]}
        lc = tp.LightCurve(names, roles, row, needed, cfg.full_well_e / 65536, cfg.read_noise_e)
        ra_r, dec_r = np.radians(field.ra[idx]), np.radians(field.dec[idx])
        tracker = tp.Tracker(field.gaia_stars(), pix * ARCSEC, cfg.defocus_fwhm_arcsec / pix, field.year)
        series = self.camera_dir / "transits" / f"{time.strftime('%Y%m%d', time.gmtime(row['mid_ns'] / NS))}_{transitfield._safe(row['name'])}"
        series.mkdir(parents=True, exist_ok=True)
        job["dir"] = str(series)
        (series / "plan.json").write_text(json.dumps({"transit": {k: v for k, v in row.items() if k != "links"}, "plan": pl,
                                                       "field": chart, "stars": names}, indent=1, default=str))
        # 1. Wait.
        if self.sim:
            self._note(job, "simulator: no waiting; the window is replayed with synthetic frames")
        elif time.time_ns() < pl["slew_ns"]:
            say("waiting", f"waiting: slewing at {time.strftime('%H:%M', time.gmtime(pl['slew_ns'] / NS))} UTC")
            self._sleep_until(job, pl["slew_ns"])
        job["state"] = "running"
        # 2. Track.
        say("slew", f"slewing to {row['name']}")
        ok, msg, _ = h["track"](row, pl["end_ns"])
        if not ok:
            if not self.sim:
                raise RuntimeError(f"track: {msg}")
            self._note(job, f"simulator: track: {msg} (continuing)")
        else:
            t0 = time.time()
            while True:
                self._check(job)
                st = h["service_status"]()
                if st is not None and st.target_name == row["name"] and st.state == 4:  # SERVICE_STATE_TRACKING
                    break
                if time.time() - t0 > self.s.acquire.slew_timeout_s:
                    if self.sim:
                        self._note(job, "simulator: not tracking yet (continuing)")
                        break
                    raise RuntimeError(f"not tracking after {self.s.acquire.slew_timeout_s:g} s ({st.message if st else 'no status'})")
                time.sleep(0.5)
        # 3. Camera, filter, focus.
        say("setup", "camera: RAW16, bin 1, full sensor, " + f"gain {pl['gain']:g}, {pl['exp_s']:g} s")
        self._camera_setup(job, pl, restore)
        self._filter(job, pl)
        focus = self._focus_setup(job, pl, restore)
        # 4. Frames.
        frames_q: queue.Queue = queue.Queue()
        worker = threading.Thread(target=self._measure_loop, daemon=True, name=f"transit-measure-{job['id']}",
                                  args=(job, frames_q, tracker, lc, ra_r, dec_r, roles, series, focus, pix))
        worker.start()
        try:
            if self.sim:
                self._synth_frames(job, field, row, pl, pix, sensor, frames_q, tracker)
            else:
                self._capture_frames(job, pl, frames_q, focus)
        finally:
            frames_q.put(None)
            worker.join(timeout=120)
            (series / "lightcurve.csv").write_text(lc.csv())
            job["lc"] = lc.summary()
            (series / "summary.json").write_text(json.dumps({"lc": job["lc"], "notes": job["notes"], "frames": job["frames"]},
                                                          indent=1, default=float))

    def _cam(self, args):
        ok, msg, _ = self.h["camera"]({"camera_id": "zwo", **args})
        if not ok:
            raise RuntimeError(f"camera: {msg}")
        return msg

    def _camera_setup(self, job, pl, restore):
        cam = self.h["camera_status"]("zwo")
        if not cam:
            if self.sim:
                self._note(job, "simulator: no ZWO camera service (skipped)")
                return
            raise RuntimeError("the ZWO camera service is not running ('mount-svc zwo')")
        if cam.get("recording"):
            raise RuntimeError("the ZWO camera is recording")
        self._cam({"liveview": False})
        self._cam({"save_to": "pi"})
        for name, value in (("image_type", "RAW16"), ("bin", "1"), ("roi", "full"), ("gain", f"{pl['gain']:g}"),
                            ("exposure_ms", f"{pl['exp_s'] * 1000:g}")):
            self._cam({"set": {"name": name, "value": value}})
        if pl["cooler_c"] is not None and any(s.get("name") == "cooler" for s in cam.get("settings", [])):
            try:
                self._cam({"set": {"name": "target_temp_c", "value": f"{pl['cooler_c']:g}"}})
                self._cam({"set": {"name": "cooler", "value": "on"}})
            except RuntimeError as e:
                self._note(job, f"cooler: {e}")

    def _filter(self, job, pl):
        if not pl["filter"]:
            return
        w = self.h["wheel_status"]()
        if not w:
            self._note(job, f"no filter wheel: {pl['filter']} not set (FILTER says what the wheel reports, or none)")
            return
        ok, msg, _ = self.h["wheel"]({"slot_name": pl["filter"]})
        if not ok:
            self._note(job, f"filter {pl['filter']}: {msg}")
            return
        t0 = time.time()
        while time.time() - t0 < 30:
            w = self.h["wheel_status"]() or {}
            if not w.get("moving") and w.get("position", -1) >= 0:
                break
            time.sleep(0.3)

    def _focuser_wait(self, job, timeout=180):
        t0 = time.time()
        time.sleep(0.5)
        while time.time() - t0 < timeout:
            self._check(job)
            f = self.h["focuser_status"]() or {}
            if not f.get("moving") and f.get("state") not in ("moving", "focusing"):
                return f
            time.sleep(0.5)
        raise RuntimeError("the focuser did not finish")

    def _focus_setup(self, job, pl, restore) -> dict:
        """Autofocus (if asked), defocus, automatic refocus off. Returns the focus state the
        frames follow: the reference temperature and the learned slope."""
        f = self.h["focuser_status"]()
        if not f:
            self._note(job, "no focuser: the focus stays as it is")
            return {}
        state = {"slope": float(f.get("temp_slope_steps_per_c") or 0.0), "t_ref": f.get("temperature_c"), "moved": 0}
        if f.get("auto_refocus"):
            self.h["focuser"]({"auto_refocus": False})
            restore.append(("automatic refocus", lambda: self.h["focuser"]({"auto_refocus": True})))
        if pl["autofocus_first"]:
            self._say(job, "focus", "autofocus")
            ok, msg, _ = self.h["focuser"]({"autofocus": {"mode": "stars"}})
            if ok:
                self._focuser_wait(job, timeout=900)
            else:
                self._note(job, f"autofocus: {msg}")
        if pl["defocus_steps"]:
            self._say(job, "focus", f"defocus: {pl['defocus_steps']:+d} steps")
            ok, msg, _ = self.h["focuser"]({"move_by": int(pl["defocus_steps"])})
            if not ok:
                raise RuntimeError(f"focuser: {msg}")
            self._focuser_wait(job)
            steps = int(pl["defocus_steps"])
            restore.append(("the focus", lambda: self.h["focuser"]({"move_by": -steps - state["moved"]})))
        f = self.h["focuser_status"]() or {}
        state["t_ref"] = f.get("temperature_c")
        return state

    def _temperature_focus(self, job, focus):
        """Between frames: follow the tube's temperature with the learned slope."""
        if not focus or not focus.get("slope") or focus.get("t_ref") is None:
            return
        f = self.h["focuser_status"]() or {}
        t = f.get("temperature_c")
        if t is None or not math.isfinite(t) or not math.isfinite(focus["t_ref"]):
            return
        dt = t - focus["t_ref"]
        if abs(dt) < self.cfg.focus_temp_c:
            return
        steps = int(round(focus["slope"] * dt))
        if steps:
            ok, msg, _ = self.h["focuser"]({"move_by": steps})
            if ok:
                focus["moved"] += steps
                focus["t_ref"] = t
                self._note(job, f"focus {steps:+d} steps for {dt:+.1f} °C")
                self._focuser_wait(job)

    # -- frames ----------------------------------------------------------------------------------
    def _capture_frames(self, job, pl, q, focus):
        """Frames back to back until the window ends; each file to the measuring worker."""
        exp = pl["exp_s"]
        seen = set(self._frame_files())
        while time.time_ns() + int(exp * NS) < pl["end_ns"]:
            self._check(job)
            self._temperature_focus(job, focus)
            self._say(job, "observing", f"frame {job['frames'] + 1}: exposing {exp:g} s")
            self._cam({"capture": {"bulb_s": 0}, "timeout_s": exp * 2 + 30})
            t0 = time.time()
            new = []
            while time.time() - t0 < exp * 2 + 30:
                self._check(job)
                new = sorted(set(self._frame_files()) - seen, key=lambda p: p.stat().st_mtime)
                if new:
                    break
                time.sleep(0.25)
            if not new:
                self._note(job, "no frame arrived: trying again")
                continue
            for p in new:
                seen.add(p)
                q.put(p)

    def _frame_files(self):
        days = {time.strftime("%Y%m%d", time.gmtime(time.time() + d)) for d in (-43200, 0, 43200)}
        out = []
        for d in days:
            p = self.camera_dir / d
            if p.exists():
                out += list(p.glob("*.fits"))
        return out

    def _synth_frames(self, job, field, row, pl, pix, sensor, q, tracker):
        """Simulator: the window replayed with synthetic frames, sim_speed times faster."""
        sky = tp.SynthSky(field, row, self.s.site, self.cfg, self.s.acquire, pix, sensor)
        job["_synth"] = sky
        tmp = self.camera_dir / "transits" / ".synth"
        tmp.mkdir(parents=True, exist_ok=True)
        t = int(row["start_ns"])
        cad = pl["cadence_s"]
        k = 0
        while t + int(pl["exp_s"] * NS) < row["end_ns"]:
            self._check(job)
            t_wall = time.time()
            img, hdr = sky.frame(t, pl["exp_s"])
            stem = time.strftime("%Y%m%dT%H%M%S", time.gmtime(t / NS))
            p = tmp / f"{stem}_RAW16_{sensor[0]}x{sensor[1]}_{pl['exp_s'] * 1000:g}ms.fits"
            from .zwo import fits_bytes
            p.write_bytes(fits_bytes(img, hdr))
            q.put(p)
            while q.qsize() > 2:  # keep pace with the measuring
                time.sleep(0.05)
            k += 1
            t += int(cad * NS)
            self._say(job, "observing", f"simulator: frame {k} at {time.strftime('%H:%M', time.gmtime(t / NS))} UTC (replayed {self.cfg.sim_speed:g}x)")
            time.sleep(max(0.0, cad / self.cfg.sim_speed - (time.time() - t_wall)))

    def _measure_loop(self, job, q, tracker, lc, ra_r, dec_r, roles, series, focus, pix):
        row, cfg, site = job["row"], self.cfg, self.s.site
        centred = False
        while True:
            p = q.get()
            if p is None:
                return
            try:
                data = p.read_bytes()
                img, hdr = am.read_fits(data)
                if img.ndim == 3:
                    img = img.sum(axis=0)
                t_start = am._parse_date_obs(str(hdr["DATE-OBS"]))
                exp = float(hdr.get("EXPTIME", 0) or 0)
                t_mid = t_start + int(exp / 2 * NS)
                az, el = astro.observed_from_icrs(np.int64(t_mid), site, ra_r[0], dec_r[0])
                X = float(neosky.airmass(np.array([float(el)]))[0])
                bjd = float(transits.utc_ns_to_bjd(t_mid, math.degrees(ra_r[0]), math.degrees(dec_r[0]))[0])
                sol = tracker.solve(img, t_mid, float(ra_r[0]), float(dec_r[0]))
                cards = self._cards(row, hdr, ra_r[0], dec_r[0], az, el, X, bjd, sol)
                dest = series / p.name
                dest.write_bytes(tp.fits_add_cards(data, cards))
                p.unlink(missing_ok=True)
                side = p.with_suffix(".json")
                if not side.exists():
                    side = p.parent / (p.name.split("_")[0] + ".json")
                if side.exists():
                    side.replace(series / side.name)
                job["frames"] += 1
                if sol is None:
                    self._note(job, f"{p.name}: no plate solution ({tracker.note}): not measured")
                    continue
                m = tp.measure_frame(img, sol, ra_r, dec_r, roles, cfg.defocus_fwhm_arcsec / pix, cfg.saturation_adu)
                # Where the target is relative to the frame centre: centre it, then guide.
                e, n = am.sky_offset_arcsec(sol.ra, sol.dec, ra_r[0], dec_r[0])
                off = math.hypot(float(e), float(n))
                if not centred:
                    centred = True
                    if off > cfg.center_tol_arcsec:
                        self._guide(job, tracker, float(e), float(n), 1.0, t_mid, ra_r[0], dec_r[0])
                        self._note(job, f"centring: the target was {off:.0f}″ off; that frame is left out")
                        continue
                elif off > cfg.guide_tol_arcsec:
                    self._guide(job, tracker, float(e), float(n), cfg.guide_gain, t_mid, ra_r[0], dec_r[0])
                lc.add(t_mid, bjd, X, m, m["fwhm_px"] * pix)
                job["last"] = {"t_ns": t_mid, "fwhm_arcsec": round(m["fwhm_px"] * pix, 2), "airmass": round(X, 3),
                               "offset_arcsec": round(off, 1), "solve": tracker.note, "saturated": bool(m["sat"][0]),
                               "roll_deg": round(math.degrees(tracker._angle(sol.cd)), 1)}
                if job["frames"] % 3 == 0 or q.qsize() == 0:
                    job["lc"] = lc.summary()
            except Exception as ex:  # noqa: BLE001 - one bad frame must not end the night
                log.exception("transit frame %s", p)
                self._note(job, f"{p.name}: {type(ex).__name__}: {ex}"[:200])

    def _guide(self, job, tracker, e, n, gain, t_ns, ra, dec):
        """Move the pointing by gain x the target's offset from the centre (east, north arcsec)."""
        d_e, d_n = gain * e, gain * n
        sky = job.get("_synth")
        if sky is not None:
            sky.guide(-d_e, -d_n)
            tracker.nudge(d_e, d_n)
            return
        # The same sky offset in az/el: where the target is minus where the camera points.
        site = self.s.site
        c_ra = ra - d_e * ARCSEC / math.cos(dec)
        c_dec = dec - d_n * ARCSEC
        az_c, el_c = astro.observed_from_icrs(np.int64(t_ns), site, c_ra, c_dec)
        az_o, el_o = astro.observed_from_icrs(np.int64(t_ns), site, ra, dec)
        d_az = ((float(az_o) - float(az_c) + math.pi) % (2 * math.pi) - math.pi) / ARCSEC
        d_el = (float(el_o) - float(el_c)) / ARCSEC
        ok, msg, _ = self.h["offsets"](d_az, d_el)
        if ok:
            tracker.nudge(d_e, d_n)
        else:
            self._note(job, f"guide: {msg}")

    def _cards(self, row, hdr, ra, dec, az, el, X, bjd, sol):
        site, cfg = self.s.site, self.cfg
        f = self.h["focuser_status"]() or {}
        w = self.h["wheel_status"]() or {}
        slot = next((s.get("name") for s in w.get("slots", []) if s.get("index") == w.get("position")), None)
        ra_d, dec_d = math.degrees(ra), math.degrees(dec)
        cards = [("OBJECT", row["name"], "target"), ("RA", round(ra_d, 6), "target, ICRS deg"), ("DEC", round(dec_d, 6), "target, ICRS deg"),
                 ("OBJCTRA", tp.sexagesimal(ra_d, True), "target RA"), ("OBJCTDEC", tp.sexagesimal(dec_d, False), "target Dec"),
                 ("EQUINOX", 2000.0, ""), ("TELESCOP", "C8 (maxmount)", ""),
                 ("FILTER", slot or "unknown", "filter wheel slot"),
                 ("AIRMASS", round(X, 4), "at mid-exposure"), ("OBJCTALT", round(math.degrees(float(el)), 3), "deg, mid-exposure"),
                 ("OBJCTAZ", round(math.degrees(float(az)) % 360, 3), "deg"),
                 ("BJD_TDB", round(bjd, 6), "mid-exposure (maxmount quick-look)"),
                 ("SITELAT", round(site.latitude_deg, 6), "deg"), ("SITELONG", round(site.longitude_deg, 6), "deg east"),
                 ("SITEELEV", round(site.height_m, 1), "m"), ("TRANSIT", row["key"], "maxmount transit key")]
        if f:
            cards.append(("FOCPOS", int(f.get("position") or 0), "focuser steps"))
            t = f.get("temperature_c")
            if t is not None and math.isfinite(t):
                cards.append(("FOCTEMP", round(t, 1), "focuser temperature C"))
        if sol is not None:
            cards.append(("MMSOLVED", True, f"quick-look solution {sol.rms_arcsec:.2f} arcsec rms"))
        return cards

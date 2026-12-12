# SPDX-License-Identifier: GPL-3.0-or-later
"""Is the measured object the one we were after? The checks behind Measure & report:

  detected        the stack along the motion shows it (S/N), at the predicted rate and direction
  straight line   the positions fit uniform motion within their uncertainties
  near prediction the first position is within the prediction's uncertainty
  not a star      no Gaia DR3 source within 2" of any position
  known objects   JPL's small-body identification (sb_ident, geocentric: the site is not sent)
                  lists the minor planets in the field: the target itself (known objects) is
                  an identification; another known object there is a misidentification
  not a satellite no active satellite (CelesTrak, SGP4 here) within 60" of any position
  orbit           known objects: O-C against the Horizons ephemeris; NEOCP objects: against
                  each of Scout's sampled orbits (the measured positions must fit at least one)

Each check gives pass / warn / fail with a sentence; the verdict is "consistent" only with no
fail and at most one warn.
"""
from __future__ import annotations

import json
import math
import time

import numpy as np

from . import astro, astrometry as am, skyframe
from .config import Site

NS = 1_000_000_000
ARCSEC = math.pi / 180 / 3600
AU_KM = 149_597_870.7
SB_IDENT_URL = "https://ssd-api.jpl.nasa.gov/sb_ident.api"


def _hms(deg: float) -> str:
    h = (deg % 360) / 15
    hh, mm = int(h), int((h % 1) * 60)
    ss = ((h * 60) % 1) * 60
    return f"{hh:02d}-{mm:02d}-{ss:05.2f}"


def _dms(deg: float) -> str:
    s = "-" if deg < 0 else ""
    d = abs(deg)
    dd, mm = int(d), int((d % 1) * 60)
    ss = ((d * 60) % 1) * 60
    return f"{s}{dd:02d}-{mm:02d}-{ss:05.2f}"


def known_objects(points: list[am.Point], fetch, half_width_deg: float = 0.05) -> list[dict]:
    """Known minor planets near the tracklet's middle position (JPL sb_ident, geocentric):
    [{name, sep_arcsec (from the measured middle position), v}]."""
    p = points[len(points) // 2]
    ra, dec = math.degrees(p.ra), math.degrees(p.dec)
    params = {"sb-kind": "a", "mpc-code": "500", "obs-time": time.strftime("%Y-%m-%d_%H:%M:%S", time.gmtime(p.t_ns / NS)),
              "fov-ra-center": _hms(ra), "fov-dec-center": _dms(dec), "fov-ra-hwidth": f"{half_width_deg:.3f}",
              "fov-dec-hwidth": f"{half_width_deg:.3f}", "two-pass": "true", "suppress-first-pass": "true"}
    doc = json.loads(fetch(SB_IDENT_URL, params, 180))
    rows = doc.get("data_second_pass") or doc.get("data_first_pass") or []
    fields = doc.get("fields_second") or doc.get("fields_first") or []
    out = []
    for r in rows:
        d = dict(zip(fields, r))
        name = d.get("Object name") or r[0]
        try:
            dra = float(d.get("Dist. from center RA (\")") or r[3])
            ddec = float(d.get("Dist. from center Dec (\")") or r[4])
        except (TypeError, ValueError):
            continue
        v = d.get("Visual magnitude (V)")
        out.append({"name": name, "sep_arcsec": round(math.hypot(dra, ddec), 1), "v": v})
    out.sort(key=lambda o: o["sep_arcsec"])
    return out


def satellites_near(points: list[am.Point], site: Site, tles: dict, radius_arcsec: float = 60.0) -> list[dict]:
    """Active satellites (name -> (line1, line2)) within radius of any measured position."""
    if not tles:
        return []
    from sgp4.api import Satrec, SatrecArray

    names = list(tles)
    sats = []
    keep = []
    for n in names:
        try:
            sats.append(Satrec.twoline2rv(tles[n][0], tles[n][1]))
            keep.append(n)
        except Exception:  # noqa: BLE001 - a malformed element set
            continue
    arr = SatrecArray(sats)
    t = np.array([p.t_ns for p in points], dtype=np.int64)
    jd1, jd2 = astro.utc_jd(t)
    err, r, _v = arr.sgp4(np.asarray(jd1, float), np.asarray(jd2, float))  # (nsat, nt, 3) TEME km
    site_km = astro.site_itrs_km(site)
    enu_b = astro.enu_basis(site)
    out = []
    for j, p in enumerate(points):
        pef = astro.teme_to_pef(r[:, j, :], np.full(len(sats), t[j]), site.dut1_s)
        enu = (pef - site_km) @ enu_b.T
        R = skyframe.frame_matrix(int(t[j]), site)  # enu = R @ icrs (good to ~20": plenty here)
        icrs = enu @ R
        icrs /= np.linalg.norm(icrs, axis=1, keepdims=True)
        u = np.array([math.cos(p.dec) * math.cos(p.ra), math.cos(p.dec) * math.sin(p.ra), math.sin(p.dec)])
        sep = np.degrees(np.arccos(np.clip(icrs @ u, -1, 1))) * 3600
        ok = (err[:, j] == 0) & (enu[:, 2] > 0)
        for k in np.flatnonzero(ok & (sep < radius_arcsec)):
            out.append({"name": keep[k], "t_ns": int(t[j]), "sep_arcsec": round(float(sep[k]), 1)})
    return out


def scout_orbit_fit(des: str, points: list[am.Point], site: Site, fetch) -> dict:
    """O-C of the tracklet against every one of Scout's sampled orbits: the best rms, and how
    many orbits fit within 3 sigma."""
    from .neo import SCOUT_URL

    t = np.array([p.t_ns for p in points], dtype=np.int64)
    t0, t1 = int(t.min()) - 120 * NS, int(t.max()) + 120 * NS
    span_min = max(2, int(math.ceil((t1 - t0) / NS / 60)))
    step = max(1, span_min // 40)
    fmt = lambda x: time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(x / NS))  # noqa: E731
    doc = json.loads(fetch(SCOUT_URL, {"tdes": des, "eph-start": fmt(t0), "eph-stop": fmt(t1), "eph-step": f"{step}m",
                                       "obs-code": "500", "ranges": "true", "orbits": "true", "n-orbits": "1000"}, 240))
    if doc.get("error") or not doc.get("eph"):
        raise RuntimeError(f"Scout: {doc.get('error') or 'no ephemeris'}")
    fields = doc["data-fields"]
    ix = {k: fields.index(k) for k in ("ra", "dec", "re")}
    # The sampled orbit's index: Scout lists it among data-fields ("idx"); older replies had it
    # as an extra column after them (as neo.py reads it).
    i_orb = fields.index("idx") if "idx" in fields else len(fields)
    times, tabs = [], []
    for e in doc["eph"]:
        import calendar

        times.append(int(calendar.timegm(time.strptime(e["time"], "%Y-%m-%d %H:%M:%S")) * NS))
        tabs.append({int(r[i_orb]): (float(r[ix["ra"]]), float(r[ix["dec"]]), float(r[ix["re"]])) for r in e["data"]})
    common = set(tabs[0])
    for tb in tabs[1:]:
        common &= set(tb)
    ts = np.array(times, dtype=np.int64)
    sig = np.array([p.sig_ra_arcsec for p in points])
    rms_all = []
    for k in sorted(common):
        g = []
        for tb in tabs:
            ra, dec, re_au = tb[k]
            ra, dec = math.radians(ra), math.radians(dec)
            g.append(np.array([math.cos(dec) * math.cos(ra), math.cos(dec) * math.sin(ra), math.sin(dec)]) * re_au * AU_KM)
        g = np.array(g)
        gi = np.stack([np.interp(t.astype(float), ts.astype(float), g[:, c]) for c in range(3)], axis=1)
        ra_p, dec_p, _ = am.topo_radec(site, t, gi)
        e, n = am.sky_offset_arcsec(ra_p, dec_p, np.array([p.ra for p in points]), np.array([p.dec for p in points]))
        rms_all.append((float(np.sqrt(np.mean(e ** 2 + n ** 2))), k))
    if not rms_all:
        raise RuntimeError("Scout: no sampled orbits")
    rms_all.sort()
    lim = 3 * float(np.median(sig)) + 1.0
    return {"best_rms_arcsec": round(rms_all[0][0], 2), "best_orbit": rms_all[0][1], "orbits": len(rms_all),
            "fitting": sum(1 for r, _ in rms_all if r < lim), "limit_arcsec": round(lim, 2)}


def ephem_fit(points: list[am.Point], predict) -> dict:
    """O-C against the ephemeris (known objects: Horizons)."""
    t = np.array([p.t_ns for p in points], dtype=np.int64)
    ra_p, dec_p = predict(t)
    e, n = am.sky_offset_arcsec(ra_p, dec_p, np.array([p.ra for p in points]), np.array([p.dec for p in points]))
    return {"rms_arcsec": round(float(np.sqrt(np.mean(e ** 2 + n ** 2))), 2), "mean_east_arcsec": round(float(e.mean()), 2),
            "mean_north_arcsec": round(float(n.mean()), 2)}


def evaluate(res: am.Result, ev: dict, *, unc_arcsec: float, gaia_hits: list, known: list | None, known_err: str,
             sats: list | None, sat_err: str, orbit: dict | None, orbit_err: str) -> tuple[list[dict], str]:
    """The checks and the verdict."""
    c = []

    def add(name, status, detail):
        c.append({"check": name, "status": status, "detail": detail})

    d = res.detection
    add("Detected", "pass" if d["snr"] >= 7 else "warn",
        f"stack S/N {d['snr']:.1f} along the motion; {len(res.points)} positions measured")
    rate_ok = abs(d["rate_ratio"] - 1) <= 0.1 and abs(d["pa_offset_deg"]) <= 6
    add("Motion as predicted", "pass" if rate_ok else "warn",
        f"{d['rate_arcsec_min']:.1f}\"/min ({100 * (d['rate_ratio'] - 1):+.0f} % of the prediction), direction {d['pa_offset_deg']:+.0f} deg")
    mf = am.motion_fit(res.points)
    lin = mf["chi2_per_point"] <= 4 and mf["max_arcsec"] <= max(1.0, 4 * max(p.sig_ra_arcsec for p in res.points))
    add("Straight line", "pass" if lin else "fail",
        f"residuals rms {mf['rms_arcsec']:.2f}\", largest {mf['max_arcsec']:.2f}\", chi2/point {mf['chi2_per_point']:.1f}")
    off = d["offset_arcsec"]
    add("Near the prediction", "pass" if off <= 3 * unc_arcsec + 2 else "warn",
        f"{off:.0f}\" from the predicted position (1-sigma uncertainty {unc_arcsec:.0f}\")")
    add("Not a star or galaxy", "fail" if gaia_hits else "pass",
        "no Gaia DR3 source within 2\" of any position" if not gaia_hits else
        f"{len(gaia_hits)} positions within 2\" of a Gaia source (G {min(h['g'] for h in gaia_hits):.1f})")
    target = ev["des"].replace(" ", "").lower()
    if known is None:
        add("Known asteroids", "warn", f"not checked: {known_err}")
    else:
        near = [k for k in known if k["sep_arcsec"] <= 20]
        me = [k for k in near if target in k["name"].replace(" ", "").lower()]
        others = [k for k in near if k not in me]
        if ev.get("kind") != "unconfirmed NEO" and me:
            add("Known asteroids", "pass", f"identified: {me[0]['name']} is {me[0]['sep_arcsec']:.0f}\" away (geocentric listing)")
        elif others:
            add("Known asteroids", "fail", "matches a different known object: " + ", ".join(f"{k['name']} ({k['sep_arcsec']:.0f}\")" for k in others[:3]))
        else:
            add("Known asteroids", "pass", f"no other known minor planet within 20\" ({len(known)} in the field)")
    if sats is None:
        add("Not a satellite", "warn", f"not checked: {sat_err}")
    else:
        add("Not a satellite", "fail" if sats else "pass",
            "no active satellite within 60\"" if not sats else "near " + ", ".join(sorted({s['name'] for s in sats}))[:120])
    if orbit is None:
        add("Fits the orbit", "warn", f"not checked: {orbit_err}")
    elif "best_rms_arcsec" in orbit:
        ok = orbit["fitting"] > 0
        add("Fits the orbit", "pass" if ok else "fail",
            f"{orbit['fitting']} of Scout's {orbit['orbits']} sampled orbits fit within {orbit['limit_arcsec']:.1f}\" (best {orbit['best_rms_arcsec']:.1f}\" rms)")
    else:
        lim = 3 * float(np.median([p.sig_ra_arcsec for p in res.points])) + 2.0
        add("Fits the orbit", "pass" if orbit["rms_arcsec"] <= lim else "warn",
            f"O-C against the ephemeris: {orbit['rms_arcsec']:.1f}\" rms (mean {orbit['mean_east_arcsec']:+.1f}\" E, {orbit['mean_north_arcsec']:+.1f}\" N)")
    fails = [x for x in c if x["status"] == "fail"]
    warns = [x for x in c if x["status"] == "warn"]
    if fails:
        verdict = "do not report: " + "; ".join(x["check"].lower() for x in fails)
    elif len(warns) > 1:
        verdict = "check by hand before reporting: " + "; ".join(x["check"].lower() for x in warns)
    else:
        verdict = "consistent: ready to check and submit"
    return c, verdict

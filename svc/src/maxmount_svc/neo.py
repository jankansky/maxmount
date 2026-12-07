# SPDX-License-Identifier: GPL-3.0-or-later
"""Near-Earth object alerts for the gateway: what is coming close or might hit, prioritised,
with ephemerides to track it.

Sources (all public, polled by the gateway every neo.poll_s):

  MPC NEOCP   minorplanetcenter.net NEO Confirmation Page: new, unconfirmed NEO candidates
              (temporary designation, digest2 NEO score, rough RA/Dec, V, arc).
  JPL Scout   ssd-api.jpl.nasa.gov/scout.api: hazard assessment of the NEOCP objects from
              sampled orbits: impact rating 0-4, close-approach distance (lunar distances),
              rate of motion, plane-of-sky uncertainty (arcmin).
  JPL CAD     ssd-api.jpl.nasa.gov/cad.api: close approaches of known objects in the next
              neo.cad_days, within neo.near_ld lunar distances (wider: 0.05 au).
  JPL Sentry  ssd-api.jpl.nasa.gov/sentry.api: known objects with impact solutions in the next
              100 years (impact probability, Palermo and Torino scales).

Priority (NeoSettings thresholds):
  impact    a certain or likely impact on the Earth or the Moon: at least impact_prob of Scout's
            sampled orbits hit (checked here for objects rated >= 1 or passing within
            impact_check_ld: Scout's own flag for the Earth, straight segments between the
            table's times against ERFA's Moon for the Moon); Sentry impact probability >= 0.99 or
            Torino >= 8; a JPL lunar close approach (CAD, body Moon) nominally inside the Moon
  critical  Scout impact rating >= 2; Sentry Torino >= 1; at least moon_possible_prob of the
            orbits hit the Moon; a lunar approach whose 3-sigma minimum is inside the Moon
  high      Scout impact rating 1; a close approach within close_ld (Scout or CAD); Sentry
            Palermo >= sentry_ps_high
  medium    a close approach within near_ld; Scout "possibly geocentric" score >= 50
  low       everything else listed (other NEOCP objects, more distant approaches, Sentry list)

An alert goes up for events at neo.alert_level or above that are current: on the NEOCP now, a
close approach at most alert_days ahead, or a Sentry object at Torino >= 1. A higher priority
later alerts again.

Ephemerides are geocentric (JPL Horizons vectors for known objects; Scout sampled orbits with
ranges for NEOCP objects): the same for everyone, so the site never leaves the Pi. mount-svc
applies the parallax (targets.EphemTarget), which is up to a degree or more for close objects.
"""
from __future__ import annotations

import json
import logging
import math
import os
import re
import threading
import time
import urllib.parse
import urllib.request
from dataclasses import dataclass, field
from pathlib import Path

import erfa
import numpy as np

from .config import NeoSettings, Site

log = logging.getLogger(__name__)

NS = 1_000_000_000
LD_KM = 384_400.0
AU_KM = 149_597_870.7
AU_LD = AU_KM / LD_KM
UA = {"User-Agent": "maxmount"}  # generic client name: nothing about the user or the site

NEOCP_URL = "https://www.minorplanetcenter.net/iau/NEO/neocp.txt"
SCOUT_URL = "https://ssd-api.jpl.nasa.gov/scout.api"
CAD_URL = "https://ssd-api.jpl.nasa.gov/cad.api"
SENTRY_URL = "https://ssd-api.jpl.nasa.gov/sentry.api"
R_MOON_KM = 1737.4
R_EARTH_KM = 6378.137
HORIZONS_URL = "https://ssd.jpl.nasa.gov/api/horizons.api"

LEVELS = ("low", "medium", "high", "critical", "impact")
RANK = {k: i for i, k in enumerate(LEVELS)}
SCOUT_RATING = {0: "negligible", 1: "small", 2: "modest", 3: "moderate", 4: "elevated"}


def _http(url: str, params: dict | None = None, timeout: float = 60.0) -> str:
    if params:
        url = f"{url}?{urllib.parse.urlencode(params)}"
    req = urllib.request.Request(url, headers=UA)
    with urllib.request.urlopen(req, timeout=timeout) as r:  # noqa: S310 - fixed https URLs
        return r.read().decode("utf-8", "replace")


def _f(v, default=None):
    try:
        return float(v)
    except (TypeError, ValueError):
        return default


def _cad_time_ns(cd: str) -> int:
    """CAD's close-approach date ('2026-Dec-04 00:35', TDB) as UTC ns (TDB - UTC ~ 69 s)."""
    t = time.strptime(cd, "%Y-%b-%d %H:%M")
    return int((_timegm(t) - 69.184) * NS)


def _timegm(t) -> float:
    import calendar

    return float(calendar.timegm(t))


# -- parsing -----------------------------------------------------------------------------------
_NEOCP = re.compile(
    r"^(?P<des>\S+)\s+(?P<score>\d+)\s+(?P<y>\d{4})\s+(?P<m>\d\d)\s+(?P<d>[\d.]+)\s+(?P<ra>[\d.]+)\s+"
    r"(?P<dec>[+-][\d.]+)\s+(?P<v>[\d.]+)\s+(?P<note>.*?)\s+(?P<nobs>\d+)\s+(?P<arc>[\d.]+)\s+(?P<h>[\d.]+)\s+(?P<nseen>[\d.]+)\s*$")


def parse_neocp(text: str) -> list[dict]:
    """neocp.txt rows: designation, digest2 NEO score, discovery date, RA (h), Dec, V, note,
    observations, arc (days), H, days since last seen."""
    out = []
    for ln in text.splitlines():
        m = _NEOCP.match(ln.strip())
        if not m:
            continue
        out.append({
            "des": m["des"], "neo_score": int(m["score"]), "ra_deg": float(m["ra"]) * 15.0, "dec_deg": float(m["dec"]),
            "vmag": float(m["v"]), "note": m["note"].strip(), "n_obs": int(m["nobs"]), "arc_days": float(m["arc"]),
            "h": float(m["h"]), "not_seen_days": float(m["nseen"]),
            "discovered": f"{m['y']}-{m['m']}-{float(m['d']):04.1f}",
        })
    return out


def _hm_deg(s) -> float | None:
    try:
        h, m = str(s).split(":")
        return (int(h) + int(m) / 60.0) * 15.0
    except ValueError:
        return None


def parse_scout(doc: dict) -> list[dict]:
    out = []
    for r in doc.get("data") or []:
        out.append({
            "des": r.get("objectName"), "rating": int(r.get("rating") or 0), "neo_score": _f(r.get("neoScore"), 0),
            "pha_score": _f(r.get("phaScore"), 0), "geo_score": _f(r.get("geocentricScore"), 0),
            "ieo_score": _f(r.get("ieoScore"), 0), "ca_ld": _f(r.get("caDist")), "v_inf_km_s": _f(r.get("vInf")),
            "h": _f(r.get("H")), "vmag": _f(r.get("Vmag")), "rate_arcsec_min": _f(r.get("rate")),
            "unc_arcmin": _f(r.get("unc")), "unc_1d_arcmin": _f(r.get("uncP1")), "ra_deg": _hm_deg(r.get("ra")),
            "dec_deg": _f(r.get("dec")), "elong_deg": _f(r.get("elong")), "n_obs": int(_f(r.get("nObs"), 0)),
            "arc_days": _f(r.get("arc")), "moid_au": _f(r.get("moid")), "updated": r.get("lastRun"),
        })
    return out


def parse_cad(doc: dict) -> list[dict]:
    fields = doc.get("fields") or []
    out = []
    for row in doc.get("data") or []:
        r = dict(zip(fields, row))
        try:
            t = _cad_time_ns(r["cd"])
        except (KeyError, ValueError):
            continue
        out.append({
            "des": r.get("des"), "time_ns": t, "dist_ld": _f(r.get("dist"), 0) * AU_LD,
            "dist_min_ld": _f(r.get("dist_min"), 0) * AU_LD, "dist_max_ld": _f(r.get("dist_max"), 0) * AU_LD,
            "v_rel_km_s": _f(r.get("v_rel")), "h": _f(r.get("h")), "t_sigma": r.get("t_sigma_f"),
        })
    return out


def parse_sentry(doc: dict) -> list[dict]:
    out = []
    for r in doc.get("data") or []:
        out.append({
            "des": r.get("des"), "ip": _f(r.get("ip"), 0), "ps_max": _f(r.get("ps_max"), -99), "ps_cum": _f(r.get("ps_cum"), -99),
            "ts_max": int(_f(r.get("ts_max"), 0) or 0), "range": r.get("range"), "n_imp": int(_f(r.get("n_imp"), 0)),
            "h": _f(r.get("h")), "diameter_km": _f(r.get("diameter")), "v_inf_km_s": _f(r.get("v_inf")),
            "last_obs": r.get("last_obs"),
        })
    return out


# -- events and priorities ---------------------------------------------------------------------
def _diameter_m(h: float | None) -> str:
    """Rough size from H (albedo 0.05-0.25)."""
    if h is None:
        return ""
    lo, hi = 1329e3 / math.sqrt(0.25) * 10 ** (-h / 5), 1329e3 / math.sqrt(0.05) * 10 ** (-h / 5)
    return f"{lo:.0f}-{hi:.0f} m" if hi < 2000 else f"{lo / 1000:.1f}-{hi / 1000:.1f} km"


def events(cfg: NeoSettings, neocp: list[dict], scout: list[dict], cad: list[dict], sentry: list[dict], now_ns: int,
           cad_moon: list[dict] | None = None, impacts: dict | None = None) -> list[dict]:
    """One row per object and kind, with priority, reasons and the numbers to judge it by.
    impacts: des -> scout_impacts() result for the NEOCP objects checked against Earth and Moon."""
    impacts = impacts or {}
    rows = []
    sc = {r["des"]: r for r in scout}
    seen = set()
    for n in neocp + [r for r in scout if r["des"] not in {x["des"] for x in neocp}]:
        des = n["des"]
        if des in seen:
            continue
        seen.add(des)
        s = sc.get(des)
        e = {"key": f"neocp:{des}", "des": des, "kind": "unconfirmed NEO", "source": "MPC NEOCP" + (" + JPL Scout" if s else ""),
             "ephem": "scout" if s else None, "current": True, "time_ns": None, "reasons": []}
        for k in ("neo_score", "vmag", "h", "ra_deg", "dec_deg", "n_obs", "arc_days", "not_seen_days", "note"):
            if n.get(k) is not None:
                e[k] = n[k]
        if s:
            for k in ("rating", "ca_ld", "rate_arcsec_min", "unc_arcmin", "unc_1d_arcmin", "geo_score", "pha_score",
                      "v_inf_km_s", "moid_au", "updated", "vmag", "h", "ra_deg", "dec_deg", "elong_deg"):
                if s.get(k) is not None:
                    e[k] = s[k]
        level = "low"
        rating = e.get("rating", 0)
        if rating >= 2:
            level = "critical"
            e["reasons"].append(f"Scout impact rating {rating} ({SCOUT_RATING.get(rating, '?')})")
        elif rating == 1:
            level = "high"
            e["reasons"].append("Scout impact rating 1 (small)")
        ca = e.get("ca_ld")
        if ca is not None and ca <= cfg.close_ld:
            level = max(level, "high", key=RANK.get)
            e["reasons"].append(f"may pass within {ca:.2f} LD")
        elif ca is not None and ca <= cfg.near_ld:
            level = max(level, "medium", key=RANK.get)
            e["reasons"].append(f"may pass within {ca:.1f} LD")
        if e.get("geo_score", 0) >= 50:
            level = max(level, "medium", key=RANK.get)
            e["reasons"].append(f"{e['geo_score']:.0f}% geocentric orbits (artificial?)")
        im = impacts.get(des)
        if im:
            e["impact"] = {k: im[k] for k in ("earth", "moon", "earth_t_ns", "moon_t_ns", "n_orbits")}
            for body, frac, t in (("Earth", im["earth"], im["earth_t_ns"]), ("Moon", im["moon"], im["moon_t_ns"])):
                when = f" around {time.strftime('%Y-%m-%d %H:%M', time.gmtime(t / NS))} UTC" if t else ""
                if frac >= cfg.impact_prob:
                    level = "impact"
                    e["reasons"].insert(0, f"{body} IMPACT: {frac * 100:.0f}% of {im['n_orbits']} Scout orbits hit{when}")
                    e["time_ns"] = e["time_ns"] or t
                elif frac > 0 and (body == "Earth" or frac >= cfg.moon_possible_prob):
                    level = max(level, "critical", key=RANK.get)
                    e["reasons"].append(f"possible {body} impact: {frac * 100:.0f}% of the Scout orbits{when}")
        if not e["reasons"]:
            e["reasons"].append(f"NEO score {e.get('neo_score', 0):.0f}")
        e["priority"] = level
        rows.append(e)
    for c in cad:
        if c["time_ns"] < now_ns - 6 * 3600 * NS:
            continue
        d = c["dist_ld"]
        days = (c["time_ns"] - now_ns) / 86400 / NS
        level = "high" if d <= cfg.close_ld else "medium" if d <= cfg.near_ld else "low"
        e = {"key": f"cad:{c['des']}:{c['time_ns'] // (3600 * NS)}", "des": c["des"], "kind": "close approach",
             "source": "JPL CAD", "ephem": "horizons", "time_ns": c["time_ns"], "ca_ld": d,
             "ca_min_ld": c["dist_min_ld"], "ca_max_ld": c["dist_max_ld"], "v_rel_km_s": c["v_rel_km_s"], "h": c["h"],
             "t_sigma": c["t_sigma"], "current": -0.25 <= days <= cfg.alert_days, "priority": level,
             "reasons": [f"passes {d:.2f} LD from Earth" + (f" (±{(c['dist_max_ld'] - c['dist_min_ld']) / 2:.2f})" if c["dist_max_ld"] - c["dist_min_ld"] > 0.01 * d else "")]}
        rows.append(e)
    for c in cad_moon or []:
        if c["time_ns"] < now_ns - 6 * 3600 * NS:
            continue
        d_km, dmin_km = c["dist_ld"] * LD_KM, c["dist_min_ld"] * LD_KM
        if dmin_km > R_MOON_KM:
            continue
        level = "impact" if d_km <= R_MOON_KM else "critical"
        rows.append({"key": f"cadmoon:{c['des']}:{c['time_ns'] // (3600 * NS)}", "des": c["des"], "kind": "lunar impact",
                     "source": "JPL CAD (Moon)", "ephem": "horizons", "time_ns": c["time_ns"], "moon_dist_km": d_km,
                     "moon_dist_min_km": dmin_km, "v_rel_km_s": c["v_rel_km_s"], "h": c["h"], "t_sigma": c["t_sigma"],
                     "current": (c["time_ns"] - now_ns) / 86400 / NS <= cfg.alert_days, "priority": level,
                     "reasons": [("Moon IMPACT: nominal path" if level == "impact" else "possible Moon impact: 3-sigma path")
                                 + f" {(d_km if level == 'impact' else dmin_km):.0f} km from the Moon's centre (radius {R_MOON_KM:.0f} km)"]})
    for s in sentry:
        if s["ps_max"] < cfg.sentry_ps_min and s["ts_max"] < 1:
            continue
        level = ("impact" if s["ip"] >= 0.99 or s["ts_max"] >= 8 else "critical" if s["ts_max"] >= 1
                 else "high" if s["ps_max"] >= cfg.sentry_ps_high else "low")
        rows.append({
            "key": f"sentry:{s['des']}", "des": s["des"], "kind": "impact risk", "source": "JPL Sentry", "ephem": "horizons",
            "time_ns": None, "ip": s["ip"], "ps_max": s["ps_max"], "ts_max": s["ts_max"], "impact_years": s["range"],
            "n_imp": s["n_imp"], "h": s["h"], "diameter_km": s["diameter_km"], "v_inf_km_s": s["v_inf_km_s"],
            "last_obs": s["last_obs"], "current": s["ts_max"] >= 1 or level == "impact", "priority": level,
            "reasons": [f"impact probability {s['ip']:.1e} in {s['range']}" + (f", Torino {s['ts_max']}" if s["ts_max"] else "")
                        + f", Palermo {s['ps_max']:.2f}"]})
    for e in rows:
        if e.get("h") is not None:
            e["size"] = _diameter_m(e["h"])
        e["rank"] = RANK[e["priority"]]
    rows.sort(key=lambda e: (-e["rank"], e["time_ns"] if e["time_ns"] is not None else now_ns + 10**18 * (e["kind"] == "impact risk"),
                             e.get("ca_ld") or 1e9))
    return rows


def alerts(cfg: NeoSettings, rows: list[dict]) -> list[dict]:
    lvl = RANK.get(cfg.alert_level, RANK["high"])
    return [{"key": f"{e['key']}@{e['priority']}", "event": e["key"], "des": e["des"], "priority": e["priority"],
             "kind": e["kind"], "time_ns": e["time_ns"], "reasons": e["reasons"]}
            for e in rows if e["rank"] >= lvl and e["current"]]


# -- ephemerides -------------------------------------------------------------------------------
def _jd_tdb_to_utc_ns(jd: np.ndarray) -> np.ndarray:
    """JD (TDB ~ TT, < 2 ms apart) to UTC ns."""
    a1, a2 = erfa.tttai(np.floor(jd), jd - np.floor(jd))
    u1, u2 = erfa.taiutc(a1, a2)
    return np.round(((u1 - 2440587.5) + u2) * 86400.0 * NS).astype(np.int64)


def horizons_vectors(des: str, t0_ns: int, t1_ns: int, step_min: int, fetch=_http) -> tuple[np.ndarray, np.ndarray, str]:
    """Astrometric geocentric positions (km, ICRF) of a known object from JPL Horizons."""
    cmd = f"{des};" if des.strip().isdigit() else f"DES={des};"
    fmt = lambda t: time.strftime("%Y-%m-%d %H:%M", time.gmtime(t / NS))  # noqa: E731
    params = {"format": "json", "COMMAND": f"'{cmd}'", "EPHEM_TYPE": "VECTORS", "CENTER": "'500@399'",
              "START_TIME": f"'{fmt(t0_ns)}'", "STOP_TIME": f"'{fmt(t1_ns)}'", "STEP_SIZE": f"'{step_min}m'",
              "VEC_TABLE": "1", "VEC_CORR": "'LT'", "REF_SYSTEM": "ICRF", "REF_PLANE": "FRAME", "OUT_UNITS": "'KM-S'",
              "CSV_FORMAT": "YES", "OBJ_DATA": "NO"}
    doc = json.loads(fetch(HORIZONS_URL, params, 60))
    res = doc.get("result", "")
    if doc.get("error") or "$$SOE" not in res:
        why = doc.get("error") or res.strip().splitlines()[-1:] or ["no data"]
        raise RuntimeError(f"Horizons: {why if isinstance(why, str) else why[0]}")
    body = res.split("$$SOE")[1].split("$$EOE")[0]
    jd, xyz = [], []
    for ln in body.strip().splitlines():
        p = [x.strip() for x in ln.split(",")]
        if len(p) >= 5:
            jd.append(float(p[0]))
            xyz.append([float(p[2]), float(p[3]), float(p[4])])
    if len(jd) < 4:
        raise RuntimeError("Horizons: too few ephemeris rows")
    return _jd_tdb_to_utc_ns(np.array(jd)), np.array(xyz), "JPL Horizons (astrometric, geocentric)"


def scout_vectors(des: str, t0_ns: int, t1_ns: int, step_min: int, n_orbits: int = 100, fetch=_http):
    """Astrometric geocentric positions (km) of a NEOCP object from JPL Scout's sampled orbits:
    the one sampled orbit nearest the median sky position at the start, followed through the
    whole table (a smooth path; any one orbit is as likely as another). Also per time: the
    1-sigma plane-of-sky uncertainty (arcmin), and the fraction of sampled orbits that hit."""
    fmt = lambda t: time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(t / NS))  # noqa: E731
    params = {"tdes": des, "eph-start": fmt(t0_ns), "eph-stop": fmt(t1_ns), "eph-step": f"{step_min}m",
              "obs-code": "500", "ranges": "true", "orbits": "true", "n-orbits": str(n_orbits)}
    doc = json.loads(fetch(SCOUT_URL, params, 240))
    if doc.get("error") or not doc.get("eph"):
        raise RuntimeError(f"Scout: {doc.get('error') or doc.get('message') or 'no ephemeris (object gone from the NEOCP?)'}")
    fields = doc.get("data-fields") or []
    ix = {k: fields.index(k) for k in ("ra", "dec", "re", "imp") if k in fields}
    if len(ix) < 4:
        raise RuntimeError(f"Scout: unexpected ephemeris fields {fields}")
    # The sampled orbit's index: the "idx" field (Scout lists it among data-fields), or an
    # unnamed column after them (older responses). Not the row's place in the list: Scout's
    # order of the orbits changes between times (it did at 00:00 UTC), and following "the 49th
    # row" jumped between unrelated orbits (the range from 1.2 million km to 0.19 and back).
    i_orb = fields.index("idx") if "idx" in fields else len(fields)
    tabs = []
    for e in doc["eph"]:
        t = int(_timegm(time.strptime(e["time"], "%Y-%m-%d %H:%M:%S")) * NS)
        rows = {}
        for r in e["data"]:
            k = int(r[i_orb]) if len(r) > i_orb else len(rows)
            rows[k] = (float(r[ix["ra"]]), float(r[ix["dec"]]), float(r[ix["re"]]), int(r[ix["imp"]]))
        med = e.get("median") or {}
        tabs.append((t, rows, (_f(med.get("ra")), _f(med.get("dec"))), _f(e.get("sigma-pos"))))
    t0, rows0, (mra, mdec), _ = tabs[0]

    def sep(a):
        ra, dec = a[0], a[1]
        return math.acos(min(1.0, math.sin(math.radians(dec)) * math.sin(math.radians(mdec))
                             + math.cos(math.radians(dec)) * math.cos(math.radians(mdec)) * math.cos(math.radians(ra - mra))))

    pick = min(rows0, key=lambda k: sep(rows0[k])) if mra is not None else next(iter(rows0))
    ts, xyz, unc, imp = [], [], [], []
    for t, rows, _m, sig in tabs:
        if pick not in rows:
            continue
        ra, dec, re_au, _ = rows[pick]
        ca, cd = math.cos(math.radians(ra)), math.cos(math.radians(dec))
        u = np.array([cd * ca, cd * math.sin(math.radians(ra)), math.sin(math.radians(dec))])
        ts.append(t)
        xyz.append(u * re_au * AU_KM)
        unc.append(sig)
        imp.append(sum(r[3] for r in rows.values()) / max(1, len(rows)))
    if len(ts) < 4:
        raise RuntimeError("Scout: too few ephemeris rows")
    note = f"JPL Scout sampled orbit {pick} of {len(rows0)} (nearest the median)"
    return np.array(ts, dtype=np.int64), np.array(xyz), note, np.array(unc, dtype=float), max(imp)


def scout_impacts(des: str, t0_ns: int, t1_ns: int, n_orbits: int = 100, fetch=_http) -> dict:
    """Of JPL Scout's sampled orbits for a NEOCP object between t0 and t1: the fraction that hit
    the Earth (Scout's impact flag, or a path through the Earth's radius) and the fraction that
    pass within the Moon's radius of its centre (straight segments between the table's times,
    relative to ERFA's Moon), with the median impact times; and the path of the orbit nearest
    the median sky position (t_ns, xyz_km), for visibility."""
    from .skyframe import geocentric

    step = max(5, math.ceil((t1_ns - t0_ns) / NS / 60 / 450))  # Scout: at most 500 records
    fmt = lambda t: time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(t / NS))  # noqa: E731
    params = {"tdes": des, "eph-start": fmt(t0_ns), "eph-stop": fmt(t1_ns), "eph-step": f"{step}m",
              "obs-code": "500", "ranges": "true", "orbits": "true", "n-orbits": str(n_orbits)}
    doc = json.loads(fetch(SCOUT_URL, params, 300))
    if doc.get("error") or not doc.get("eph"):
        raise RuntimeError(f"Scout: {doc.get('error') or doc.get('message') or 'no ephemeris'}")
    fields = doc.get("data-fields") or []
    ix = {k: fields.index(k) for k in ("ra", "dec", "re", "imp") if k in fields}
    if len(ix) < 4:
        raise RuntimeError(f"Scout: unexpected ephemeris fields {fields}")
    i_orb = fields.index("idx") if "idx" in fields else len(fields)
    times, tabs, meds = [], [], []
    for e in doc["eph"]:
        times.append(int(_timegm(time.strptime(e["time"], "%Y-%m-%d %H:%M:%S")) * NS))
        rows = {}
        for r in e["data"]:
            k = int(r[i_orb]) if len(r) > i_orb else len(rows)
            rows[k] = (float(r[ix["ra"]]), float(r[ix["dec"]]), float(r[ix["re"]]), int(r[ix["imp"]]))
        tabs.append(rows)
        med = e.get("median") or {}
        meds.append((_f(med.get("ra")), _f(med.get("dec"))))
    orbits = sorted(tabs[0])
    n_t, n_o = len(times), len(orbits)
    if n_t < 2 or not n_o:
        raise RuntimeError("Scout: too few ephemeris rows")
    pos = np.full((n_o, n_t, 3), np.nan)
    flag = np.zeros((n_o, n_t), dtype=bool)
    for j, rows in enumerate(tabs):
        for i, k in enumerate(orbits):
            if k in rows:
                ra, dec, re_au, imp = rows[k]
                ca, cd = math.cos(math.radians(ra)), math.cos(math.radians(dec))
                pos[i, j] = np.array([cd * ca, cd * math.sin(math.radians(ra)), math.sin(math.radians(dec))]) * re_au * AU_KM
                flag[i, j] = bool(imp)
    t = np.array(times, dtype=np.int64)

    def first_hit(rel, radius):
        """Per orbit: the time its path first comes within radius of the origin, or None."""
        d0, v = rel[:, :-1], rel[:, 1:] - rel[:, :-1]
        vv = np.maximum(np.sum(v * v, axis=-1), 1e-9)
        s = np.clip(-np.sum(d0 * v, axis=-1) / vv, 0.0, 1.0)
        dmin = np.linalg.norm(d0 + s[..., None] * v, axis=-1)
        hit = np.nan_to_num(dmin, nan=np.inf) <= radius
        out = []
        for i in range(rel.shape[0]):
            js = np.nonzero(hit[i])[0]
            out.append(None if not len(js) else int(t[js[0]] + s[i, js[0]] * (t[js[0] + 1] - t[js[0]])))
        return out

    moon = geocentric("moon", t) * AU_KM
    t_moon = first_hit(pos - moon[None], R_MOON_KM)
    t_earth = first_hit(pos, R_EARTH_KM)
    for i in range(n_o):
        if flag[i].any() and t_earth[i] is None:
            t_earth[i] = int(t[int(np.argmax(flag[i]))])
    # An orbit that hits the Moon first does not go on to hit the Earth, and the other way round.
    e_hit = [te for te, tm in zip(t_earth, t_moon) if te is not None and (tm is None or te < tm)]
    m_hit = [tm for te, tm in zip(t_earth, t_moon) if tm is not None and (te is None or tm < te)]
    mra, mdec = meds[0]
    if mra is not None:
        def sep(k):
            ra, dec = tabs[0][k][0], tabs[0][k][1]
            return -(math.sin(math.radians(dec)) * math.sin(math.radians(mdec))
                     + math.cos(math.radians(dec)) * math.cos(math.radians(mdec)) * math.cos(math.radians(ra - mra)))
        pick = orbits.index(min(orbits, key=sep))
    else:
        pick = 0
    ok = ~np.isnan(pos[pick, :, 0])
    return {"earth": len(e_hit) / n_o, "moon": len(m_hit) / n_o, "n_orbits": n_o,
            "earth_t_ns": int(np.median(e_hit)) if e_hit else None, "moon_t_ns": int(np.median(m_hit)) if m_hit else None,
            "t_ns": t[ok], "xyz_km": pos[pick][ok]}


@dataclass
class Ephem:
    t_ns: np.ndarray
    xyz_km: np.ndarray
    source: str
    fetched_ns: int
    unc_arcmin: np.ndarray | None = None
    impact_fraction: float | None = None


@dataclass
class _Job:
    state: str = "pending"   # pending | ok | error
    message: str = ""
    ephem: Ephem | None = None
    started: float = field(default_factory=time.time)


class NeoFeeds:
    """The four feeds, refreshed in a background thread (start()) and cached on disk for
    restarts and offline use; ephemerides fetched on request in background threads.
    fetch(url, params, timeout) -> text can be replaced (tests)."""

    def __init__(self, cfg: NeoSettings, cache_dir: Path | None = None, fetch=None, on_update=None):
        self.cfg = cfg
        self.fetch = fetch or _http
        self.on_update = on_update
        base = Path(os.environ.get("XDG_CACHE_HOME") or Path.home() / ".cache")
        self.dir = Path(cache_dir) if cache_dir else base / "maxmount" / "neo"
        self.data: dict[str, list[dict]] = {"neocp": [], "scout": [], "cad": [], "cad_moon": [], "sentry": []}
        self.impacts: dict[str, dict] = {}  # des -> scout_impacts(), for Scout's lastRun in "updated"
        self.status: dict[str, dict] = {}
        self._lock = threading.Lock()
        self._jobs: dict[str, _Job] = {}
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._load_cache()

    # feeds
    def _sources(self):
        cad = {"dist-max": f"{max(self.cfg.near_ld / AU_LD, 0.05):.4f}", "date-min": "now",
               "date-max": f"+{int(self.cfg.cad_days)}", "sort": "date", "diameter": "false"}
        cad_moon = {"body": "Moon", "dist-max": "0.0005", "date-min": "now", "date-max": f"+{int(self.cfg.cad_days)}",
                    "sort": "date", "diameter": "false"}  # within ~75,000 km of the Moon
        return {
            "neocp": (NEOCP_URL, None, parse_neocp, False),
            "scout": (SCOUT_URL, None, parse_scout, True),
            "cad": (CAD_URL, cad, parse_cad, True),
            "cad_moon": (CAD_URL, cad_moon, parse_cad, True),
            "sentry": (SENTRY_URL, None, parse_sentry, True),
        }

    def _load_cache(self):
        for name, (_u, _p, parse, is_json) in self._sources().items():
            path = self.dir / f"{name}.{'json' if is_json else 'txt'}"
            if path.exists():
                try:
                    text = path.read_text()
                    self.data[name] = parse(json.loads(text) if is_json else text)
                    self.status[name] = {"ok": True, "t": path.stat().st_mtime, "note": "cached", "n": len(self.data[name])}
                except (ValueError, OSError) as e:
                    log.warning("NEO cache %s unreadable: %s", path, e)

    def refresh(self) -> None:
        for name, (url, params, parse, is_json) in self._sources().items():
            try:
                text = self.fetch(url, params, 90)
                rows = parse(json.loads(text) if is_json else text)
                self.dir.mkdir(parents=True, exist_ok=True)
                (self.dir / f"{name}.{'json' if is_json else 'txt'}").write_text(text)
                with self._lock:
                    self.data[name] = rows
                    self.status[name] = {"ok": True, "t": time.time(), "note": "downloaded", "n": len(rows)}
            except Exception as e:  # noqa: BLE001 - one failed feed must not stop the others
                log.warning("NEO feed %s failed: %s", name, e)
                with self._lock:
                    old = self.status.get(name, {})
                    self.status[name] = {**old, "ok": False, "error": f"{type(e).__name__}: {e}"[:200]}
        self._check_impacts()
        if self.on_update:
            self.on_update()

    def _check_impacts(self, now_ns: int | None = None) -> None:
        """Scout objects rated >= 1 or passing within impact_check_ld: their sampled orbits
        against the Earth and the Moon over the next 3 days, again whenever Scout reruns."""
        now = now_ns or time.time_ns()
        with self._lock:
            scout = list(self.data["scout"])
        live = set()
        for r in scout:
            if not (r["rating"] >= 1 or (r.get("ca_ld") is not None and r["ca_ld"] <= self.cfg.impact_check_ld)):
                continue
            live.add(r["des"])
            old = self.impacts.get(r["des"])
            if old and old.get("updated") == r.get("updated"):
                continue
            try:
                im = scout_impacts(r["des"], now - 10 * 60 * NS, now + 3 * 86400 * NS, fetch=self.fetch)
                im["updated"] = r.get("updated")
                with self._lock:
                    self.impacts[r["des"]] = im
                log.info("Scout orbits of %s: Earth %.2f, Moon %.2f", r["des"], im["earth"], im["moon"])
            except Exception as e:  # noqa: BLE001 - keep the previous result, try again next poll
                log.warning("Scout impact check %s: %s", r["des"], e)
        with self._lock:
            for des in list(self.impacts):
                if des not in live:
                    del self.impacts[des]

    def start(self) -> None:
        def loop():
            while not self._stop.is_set():
                self.refresh()
                self._stop.wait(max(60.0, self.cfg.poll_s))
        self._thread = threading.Thread(target=loop, daemon=True, name="neo-feeds")
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()

    def events(self, now_ns: int | None = None) -> list[dict]:
        with self._lock:
            d = {k: list(v) for k, v in self.data.items()}
            imp = dict(self.impacts)
        return events(self.cfg, d["neocp"], d["scout"], d["cad"], d["sentry"], now_ns or time.time_ns(), d["cad_moon"], imp)

    def alerts(self) -> list[dict]:
        return alerts(self.cfg, self.events())

    def feed_status(self) -> dict:
        with self._lock:
            return {k: dict(v) for k, v in self.status.items()}

    # ephemerides
    def ephemeris(self, ev: dict, now_ns: int | None = None) -> _Job:
        """The event's ephemeris job (started if needed; fresh for 30 min). Spans now - 20 min
        to now + 24 h (close approaches: at least to 6 h after closest approach), finer steps
        for closer objects."""
        now = now_ns or time.time_ns()
        key = ev["key"]
        with self._lock:
            job = self._jobs.get(key)
            if job and (job.state == "pending" or (job.state == "ok" and now - job.ephem.fetched_ns < 1800 * NS)
                        or (job.state == "error" and time.time() - job.started < 120)):
                return job
            job = self._jobs[key] = _Job()
        ca = ev.get("ca_ld")
        step = 1 if ca is not None and ca < 0.5 else 5 if ca is not None and ca < 5 else 10
        t0 = now - 20 * 60 * NS
        t1 = now + 24 * 3600 * NS
        if ev.get("time_ns"):
            t1 = max(t1, min(int(ev["time_ns"]) + 6 * 3600 * NS, now + 3 * 86400 * NS))
        n_max = 1400 if ev.get("ephem") == "horizons" else 450  # Scout: at most 500 records
        step = max(step, math.ceil((t1 - t0) / NS / 60 / n_max))

        def run():
            try:
                if ev.get("ephem") == "scout":
                    t, xyz, note, unc, imp = scout_vectors(ev["des"], t0, t1, max(step, 5), fetch=self.fetch)
                    eph = Ephem(t, xyz, note, time.time_ns(), unc, imp)
                elif ev.get("ephem") == "horizons":
                    t, xyz, note = horizons_vectors(ev["des"], t0, t1, step, fetch=self.fetch)
                    eph = Ephem(t, xyz, note, time.time_ns())
                else:
                    raise RuntimeError("no ephemeris source for this object")
                job.ephem, job.state, job.message = eph, "ok", note
            except Exception as e:  # noqa: BLE001
                log.warning("NEO ephemeris %s failed: %s", ev["des"], e)
                job.state, job.message = "error", f"{type(e).__name__}: {e}"[:300]

        threading.Thread(target=run, daemon=True, name=f"neo-eph-{ev['des']}").start()
        return job


ALBEDO_TYPICAL = 0.14  # a NEO's geometric albedo when only its diameter is known


def event_h(ev: dict) -> tuple[float | None, str]:
    """The absolute magnitude H to estimate brightness from: the feeds' H, or one from the
    diameter at a typical albedo (H = 5 log10(1329 km / (D sqrt(p)))), or None."""
    if ev.get("h") is not None:
        return float(ev["h"]), "H"
    d = ev.get("diameter_km")
    if d:
        return 5 * math.log10(1329.0 / (float(d) * math.sqrt(ALBEDO_TYPICAL))), f"diameter at albedo {ALBEDO_TYPICAL:g}"
    return None, ""


def vmag_hg_path(h: float, g_km: np.ndarray, t_ns: np.ndarray, site: Site, slope: float = 0.15) -> np.ndarray:
    """V along a path from H (the H-G system, G = 0.15) and the geometry at each time:
    heliocentric and topocentric distances and the phase angle (g_km: N x 3 astrometric
    geocentric positions). As acquire.vmag_hg, for many times at once."""
    from . import astrometry as am, skyframe

    t = np.asarray(t_ns, dtype=np.int64)
    sun = skyframe.geocentric("sun", t)                                  # au
    obj = np.asarray(g_km, float) / AU_KM
    obs = am.observer_gcrs_km(site, t) / AU_KM
    rv, dv = obj - sun, obj - obs
    r, d = np.linalg.norm(rv, axis=-1), np.linalg.norm(dv, axis=-1)
    alpha = np.arccos(np.clip(np.sum(rv * dv, axis=-1) / (r * d), -1.0, 1.0))
    phi1 = np.exp(-3.33 * np.tan(alpha / 2) ** 0.63)
    phi2 = np.exp(-1.87 * np.tan(alpha / 2) ** 1.22)
    return h + 5 * np.log10(r * d) - 2.5 * np.log10((1 - slope) * phi1 + slope * phi2)


def sky_summary(site: Site, eph: Ephem, now_ns: int, mask_deg: float, h: float | None = None) -> dict:
    """What the site sees: az/el, range, rate now; the path (every 5 min, with the Sun's
    elevation at each point: dark, twilight or daylight, the range and, given H, the
    estimated V) and the intervals above the horizon mask within the table, each with its
    astronomically dark part (Sun below -18 deg)."""
    from . import planner
    from .targets import EphemTarget

    tgt = EphemTarget(site, eph.t_ns, eph.xyz_km, "neo")
    t_now = int(np.clip(now_ns, tgt.t0_ns, tgt.t1_ns))
    az, el = tgt.observed(np.int64(t_now))
    az2, el2 = tgt.observed(np.int64(t_now + 60 * NS))
    rate = math.degrees(math.acos(max(-1.0, min(1.0, math.sin(el) * math.sin(el2) + math.cos(el) * math.cos(el2) * math.cos(az2 - az))))) * 3600 / 60
    ts = np.arange(max(tgt.t0_ns, now_ns - 600 * NS), tgt.t1_ns, 300 * NS, dtype=np.int64)
    paz, pel = tgt.observed(ts)
    # Every sample, below the horizon too: the GUI draws only the parts above it (no line across
    # the gap between setting and rising again).
    # The Sun, interpolated from 10-min samples (cheap on the Pi; the Sun moves 2.5 deg in 10 min).
    from .skyframe import BodyTarget
    from .targets import Sampled

    sun = Sampled(BodyTarget(site, "sun"), int(min(ts[0], now_ns)) - 600 * NS, int(tgt.t1_ns) + 600 * NS, step_s=600)
    _sa, sun_el = sun.observed(ts)
    from . import skyframe as _skyf

    g_path = tgt.geocentric_km(ts)
    prng = _skyf.topocentric(g_path / AU_KM, ts, site)[2] * AU_KM  # from the site, km
    vm = vmag_hg_path(h, g_path, ts, site) if h is not None else [None] * len(ts)
    path = [{"t_ns": int(t), "az_deg": round(math.degrees(a), 3), "el_deg": round(math.degrees(e), 3),
             "sun_el_deg": round(math.degrees(s), 1), "range_km": round(float(r), 1),
             **({"vmag": round(float(v), 1)} if v is not None else {})}
            for t, a, e, s, r, v in zip(ts, paz, pel, sun_el, prng, vm)]
    t_start = max(tgt.t0_ns, now_ns)
    up = planner.find_passes(tgt, t_start, tgt.t1_ns, math.radians(mask_deg), step_s=60) if tgt.t1_ns > t_start + 60 * NS else []

    def dark_parts(rise_ns: int, set_ns: int) -> list[list[int]]:
        """[start, end] spans within [rise, set] with the Sun below -18 deg (1-min steps)."""
        tt = np.arange(int(rise_ns), int(set_ns) + 1, 60 * NS, dtype=np.int64)
        if len(tt) == 0:
            return []
        dark = sun.observed(tt)[1] < math.radians(-18)
        out, start = [], None
        for t, d in zip(tt, dark):
            if d and start is None:
                start = int(t)
            elif not d and start is not None:
                out.append([start, int(t)])
                start = None
        if start is not None:
            out.append([start, int(tt[-1])])
        return out

    def sun_at(t_ns: int) -> float:
        return round(math.degrees(float(sun.observed(np.int64(t_ns))[1])), 1)
    rng = tgt.range_km(np.int64(t_now))
    # Motion against the stars (what trails in an exposure while tracking at the sidereal
    # rate; the mount itself moves at rate_arcsec_s): directions through each time's frame.
    from . import astro as _astro, skyframe as _sf
    v1 = _sf.frame_matrix(t_now, site).T @ _astro.azel_to_enu(az, el)
    v2 = _sf.frame_matrix(t_now + 60 * NS, site).T @ _astro.azel_to_enu(az2, el2)
    rate_stars = math.degrees(math.acos(max(-1.0, min(1.0, float(v1 @ v2))))) * 3600  # "/min
    # Brightest it gets while up, and when it is closest to the site within the table.
    t_all = np.arange(tgt.t0_ns, tgt.t1_ns, 60 * NS, dtype=np.int64)
    from . import skyframe
    d_all = skyframe.topocentric(tgt.geocentric_km(t_all) / AU_KM, t_all, site)[2] * AU_KM
    k = int(np.argmin(d_all))
    return {
        "az_deg": math.degrees(az), "el_deg": math.degrees(el), "range_km": rng, "rate_arcsec_s": rate, "rate_stars_arcsec_min": rate_stars,
        "parallax_deg": math.degrees(math.asin(min(1.0, 6378.0 / max(rng, 6378.0)))),
        "path": path, "closest_ns": int(t_all[k]), "closest_km": float(d_all[k]),
        "up": [{"rise_ns": p.rise_ns, "set_ns": p.set_ns, "max_el_deg": math.degrees(p.max_el),
                "dark": dark_parts(p.rise_ns, p.set_ns), "sun_el_rise_deg": sun_at(p.rise_ns),
                "sun_el_set_deg": sun_at(p.set_ns)} for p in up],
        "span": [int(tgt.t0_ns), int(tgt.t1_ns)],
    }

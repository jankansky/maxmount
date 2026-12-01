# SPDX-License-Identifier: GPL-3.0-or-later
"""Object names as AAVSO's Variable Star Index (VSX) knows them: AVSpec checks OBJNAME against
VSX, so spectra are named with VSX's name ("alf Lyr", not "Vega").

The VSX web API sits behind a browser challenge, so the lookup uses VizieR's copy of VSX
(B/vsx/vsx), refreshed regularly; an object added to VSX in the last weeks (a new nova) may
not be in it yet, and then the name given is kept and the reduction warns.

resolve(name, ra, dec): the VSX entry whose name is the one given; else the one nearest the
target's position within radius_arcsec (which turns "Vega" into "alf Lyr", or a mount
target "RA 239.87 Dec +25.92" into "T CrB"). Only the object's name or its sky position is
sent, never the site. Results are cached (~/.cache/maxmount/vsx.json).
"""
from __future__ import annotations

import json
import logging
import os
import urllib.parse
import urllib.request
from pathlib import Path

log = logging.getLogger(__name__)
UA = {"User-Agent": "maxmount"}
MIRRORS = ("https://vizier.cfa.harvard.edu", "https://vizier.cds.unistra.fr", "https://vizier.nao.ac.jp")
COLS = "OID,Name,RAJ2000,DEJ2000,Type"


def _cache_path() -> Path:
    return Path(os.environ.get("XDG_CACHE_HOME") or Path.home() / ".cache") / "maxmount" / "vsx.json"


def _cache_get(key: str):
    try:
        return json.loads(_cache_path().read_text()).get(key)
    except (OSError, ValueError):
        return None


def _cache_put(key: str, val) -> None:
    p = _cache_path()
    try:
        d = json.loads(p.read_text()) if p.exists() else {}
    except (OSError, ValueError):
        d = {}
    d[key] = val
    try:
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(d))
    except OSError:
        pass


def parse_tsv(text: str) -> list[dict]:
    """VizieR asu-tsv rows (comments, the header, the units and the dashes skipped)."""
    lines = [ln for ln in text.splitlines() if ln.strip() and not ln.startswith("#")]
    if len(lines) < 3:
        return []
    head = [h.strip() for h in lines[0].split("\t")]
    out = []
    for ln in lines[3:]:
        vals = [v.strip() for v in ln.split("\t")]
        if len(vals) != len(head):
            continue
        r = dict(zip(head, vals))
        try:
            out.append({"name": r["Name"], "oid": int(r["OID"]), "ra_deg": float(r["RAJ2000"]), "dec_deg": float(r["DEJ2000"]),
                        "type": r.get("Type", ""), "sep_arcsec": float(r["_r"]) if r.get("_r") else None})
        except (KeyError, ValueError):
            continue
    return out


def _query(params: dict, timeout: float) -> list[dict] | None:
    """None when no mirror answered (offline)."""
    q = urllib.parse.urlencode({"-source": "B/vsx/vsx", "-out": COLS, "-out.max": 5, **params})
    for m in MIRRORS:
        try:
            req = urllib.request.Request(f"{m}/viz-bin/asu-tsv?{q}", headers=UA)
            with urllib.request.urlopen(req, timeout=timeout) as r:  # noqa: S310 - fixed https URLs
                return parse_tsv(r.read().decode("utf-8", "replace"))
        except Exception as e:  # noqa: BLE001 - try the next mirror
            log.debug("VSX via %s: %s", m, e)
    return None


def resolve(name: str = "", ra_deg: float | None = None, dec_deg: float | None = None, radius_arcsec: float = 30.0,
            timeout: float = 5.0) -> dict:
    """{"status": "found", "name", "oid", "ra_deg", "dec_deg", "type", "by": "name" | "position",
    "sep_arcsec"} | {"status": "not found"} | {"status": "offline"}."""
    name = (name or "").strip()
    pos = ra_deg is not None and dec_deg is not None
    key = f"{name}|{round(ra_deg, 4) if pos else ''}|{round(dec_deg, 4) if pos else ''}|{radius_arcsec:g}"
    hit = _cache_get(key)
    if hit and hit.get("status") == "found":
        return hit
    offline = False
    if name:
        rows = _query({"Name": name}, timeout)
        if rows is None:
            offline = True
        elif rows:
            r = next((x for x in rows if x["name"].lower() == name.lower()), rows[0])
            res = {"status": "found", **r, "by": "name"}
            _cache_put(key, res)
            return res
    if pos and not offline:
        rows = _query({"-c": f"{ra_deg:.6f} {dec_deg:+.6f}", "-c.rs": radius_arcsec, "-out.add": "_r", "-sort": "_r"}, timeout)
        if rows is None:
            offline = True
        elif rows:
            res = {"status": "found", **rows[0], "by": "position"}
            _cache_put(key, res)
            return res
    return {"status": "offline" if offline else "not found"}


def resolve_target(name: str, svc=None, timeout: float = 5.0) -> dict:
    """The VSX entry for an integration's target: by name; else by the position of the mount's
    target (svc: its ServiceStatus, when it is tracking that target); else by the catalogue
    position of a named star (Vega -> alf Lyr)."""
    import math

    ra = dec = None
    if svc is not None and svc.target_name and (not name or name == svc.target_name) and (svc.site_lat_deg or svc.site_lon_deg):
        try:
            from .config import Site
            from .widefield import icrs_of

            r, d = icrs_of(Site(svc.site_lat_deg, svc.site_lon_deg, svc.site_height_m), int(svc.t_ns),
                           math.radians(svc.target_az_deg), math.radians(svc.target_el_deg))
            ra, dec = math.degrees(r), math.degrees(d)
        except Exception:  # noqa: BLE001
            ra = dec = None
    if ra is None and name:
        try:
            from . import skycat

            hit = next((h for h in skycat.find(name, limit=3)), None)
            if hit:
                ra, dec = float(hit["ra_deg"]), float(hit["dec_deg"])
        except Exception:  # noqa: BLE001
            pass
    return resolve(name, ra, dec, timeout=timeout)

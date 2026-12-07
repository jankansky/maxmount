# SPDX-License-Identifier: GPL-3.0-or-later
"""Transient alerts for the gateway: very bright supernovae, and neutron-star mergers from the
gravitational-wave detectors, when they are up in tonight's dark hours at the site.

Sources (public, polled by the gateway; only global lists are fetched, the site never leaves
the Pi):

  Bright supernovae   David Bishop's "Latest Supernovae" active list (rochesterastronomy.org),
                      a table meant for programs: name, host, RA/Dec, latest magnitude and date,
                      type. Supernovae (not novae, CVs or other transients) at sn_max_mag or
                      brighter, observed within sn_recent_days.
  GW mergers          GraceDB public superevents (gracedb.ligo.org): the latest alert notice of
                      each recent significant CBC event (the GCN JSON, sky map included).
                      Alerts for a neutron star merger (BNS + NSBH probability at least
                      gw_min_ns_prob) nearer than gw_max_dist_mpc, with at least gw_min_visible
                      of the sky map's probability above the mask at some moment of tonight's
                      dark hours. A retraction withdraws it.

The kilonova estimate (AT 2017gfo peaked near M = -16 in r and faded by about a magnitude a
day) tells how deep a search would need to go; a C8 field (~0.4 deg) only covers a small part
of a typical sky map, so the alert says how large the 90 % area is.
"""
from __future__ import annotations

import base64
import calendar
import html
import json
import logging
import math
import re
import time

import numpy as np

from .config import TransientSettings

log = logging.getLogger(__name__)

NS = 1_000_000_000
SN_URL = "https://www.rochesterastronomy.org/snimages/snactive.html"
GRACEDB = "https://gracedb.ligo.org/api"
KILONOVA_M = -16.0  # AT 2017gfo's peak absolute magnitude (r), roughly

# Rochester types that are supernovae (Ia, Ia-91T, II, IIP, IIn, Ib, Ic, Ic-BL, Ibn, SLSN-I ...).
_SN_TYPE = re.compile(r"^(SN\s*)?(I{1,2}[abcnPLb\-0-9T/ ]*|SLSN.*|Ia.*|Ib.*|Ic.*|II.*)$", re.I)


# -- bright supernovae -----------------------------------------------------------------------
def _sexa(s: str, hours: bool) -> float | None:
    try:
        sign = -1.0 if s.strip().startswith("-") else 1.0
        a, b, c = (abs(float(x)) for x in s.strip().lstrip("+-").split(":"))
        v = sign * (a + b / 60 + c / 3600)
        return v * 15.0 if hours else v
    except ValueError:
        return None


def _date_ns(s: str) -> int | None:
    try:
        return int(calendar.timegm(time.strptime(s.strip()[:10], "%Y/%m/%d"))) * NS
    except ValueError:
        return None


def parse_supernovae(text: str) -> list[dict]:
    """The active list's rows: name, host, ra_deg, dec_deg, mag, last_ns, type, z, max_mag."""
    out = []
    for row in re.findall(r"<tr><td.*?</tr>", text, re.S):
        c = [html.unescape(re.sub(r"<[^>]+>", "", x)).strip() for x in re.findall(r"<td[^>]*>(.*?)</td>", row, re.S)]
        if len(c) < 10:
            continue
        try:
            mag = float(c[5].rstrip("*").strip())
        except ValueError:
            continue
        ra, dec = _sexa(c[2], True), _sexa(c[3], False)
        if ra is None or dec is None:
            continue
        try:
            max_mag = float(c[9].rstrip("*").strip())
        except ValueError:
            max_mag = None
        out.append({"name": c[0], "host": c[1], "ra_deg": ra, "dec_deg": dec, "mag": mag, "stale": c[5].endswith("*"),
                    "last_ns": _date_ns(c[6]), "type": c[7], "z": c[8], "max_mag": max_mag})
    return out


def is_supernova(typ: str) -> bool:
    return bool(_SN_TYPE.match(typ.strip())) and not typ.strip().lower().startswith(("lbv", "ilrt"))


def supernova_alerts(rows: list[dict], cfg: TransientSettings, night, mask_deg: float, now_ns: int) -> list[dict]:
    """Supernovae at cfg.sn_max_mag or brighter, observed recently, up in tonight's dark hours."""
    out = []
    for r in rows:
        if r["stale"] or r["mag"] > cfg.sn_max_mag or not is_supernova(r["type"]):
            continue
        if r["last_ns"] is None or now_ns - r["last_ns"] > cfg.sn_recent_days * 86400 * NS:
            continue
        vis = visible_icrs(night, r["ra_deg"], r["dec_deg"], mask_deg)
        if vis is None:
            continue
        name = r["name"] if r["name"].upper().startswith(("SN", "AT")) else f"SN {r['name']}"
        out.append({
            "key": f"sn:{r['name']}@high", "event": f"sn:{r['name']}", "des": name, "priority": "high",
            "kind": "bright supernova", "time_ns": vis["best_ns"], "ra_deg": r["ra_deg"], "dec_deg": r["dec_deg"],
            "url": "https://www.rochesterastronomy.org/supernova.html#" + re.sub(r"^(SN|AT)\s*", "", r["name"]),
            "reasons": [f"type {r['type']}, mag {r['mag']:.1f} ({time.strftime('%Y-%m-%d', time.gmtime(r['last_ns'] / NS))})"
                        + (f" in {r['host']}" if r["host"] and r["host"] != "none" else ""),
                        f"RA {r['ra_deg'] / 15:.4f} h, Dec {r['dec_deg']:+.3f}",
                        f"best tonight at el {vis['el_deg']:.0f} deg"]})
    return out


def visible_icrs(night, ra_deg: float, dec_deg: float, mask_deg: float) -> dict | None:
    """Tonight's best moment (highest) for a fixed RA/Dec above the mask, or None."""
    if not night.dark:
        return None
    _az, el = night.azel_icrs(math.radians(ra_deg), math.radians(dec_deg))
    k = int(np.argmax(el))
    if el[k] < math.radians(mask_deg):
        return None
    return {"best_ns": int(night.t[k]), "el_deg": math.degrees(float(el[k]))}


# -- HEALPix (NESTED) and multi-order sky maps ------------------------------------------------
_JRLL = np.array([2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4])
_JPLL = np.array([1, 3, 5, 7, 0, 2, 4, 6, 1, 3, 5, 7])


def _compress_bits(v: np.ndarray) -> np.ndarray:
    """The even bits of v packed together (de-interleave)."""
    v = v & 0x5555555555555555
    v = (v | (v >> 1)) & 0x3333333333333333
    v = (v | (v >> 2)) & 0x0F0F0F0F0F0F0F0F
    v = (v | (v >> 4)) & 0x00FF00FF00FF00FF
    v = (v | (v >> 8)) & 0x0000FFFF0000FFFF
    v = (v | (v >> 16)) & 0x00000000FFFFFFFF
    return v


def nest2ang(nside, ipix):
    """HEALPix NESTED pixel centres -> (theta, phi) rad (colatitude, longitude), vectorised;
    nside may be an array (multi-order maps). The HEALPix C++ pix2loc algorithm."""
    nside = np.asarray(nside, dtype=np.int64)
    ipix = np.asarray(ipix, dtype=np.int64)
    npface = nside * nside
    face = ipix // npface
    pf = ipix % npface
    ix, iy = _compress_bits(pf), _compress_bits(pf >> 1)
    jr = _JRLL[face] * nside - ix - iy - 1
    north, south = jr < nside, jr > 3 * nside
    nr = np.where(north, jr, np.where(south, 4 * nside - jr, nside))
    fact2 = 1.0 / (3.0 * npface)
    z = np.where(north, 1 - nr * nr * fact2, np.where(south, nr * nr * fact2 - 1, (2 * nside - jr) * 2.0 / (3.0 * nside)))
    tmp = _JPLL[face] * nr + ix - iy
    tmp = np.where(tmp < 0, tmp + 8 * nr, tmp)
    phi = (math.pi / 4) * tmp / nr
    return np.arccos(np.clip(z, -1, 1)), phi


def uniq_to_nested(uniq):
    """Multi-order UNIQ -> (nside, ipix)."""
    uniq = np.asarray(uniq, dtype=np.int64)
    order = (np.floor(np.log2(uniq / 4.0)) // 2).astype(np.int64)
    nside = np.left_shift(np.int64(1), order)
    return nside, uniq - 4 * nside * nside


_FITS_FMT = {"K": ">i8", "J": ">i4", "I": ">i2", "D": ">f8", "E": ">f4", "B": "u1"}


def _fits_header(buf: bytes, pos: int) -> tuple[dict, int]:
    h = {}
    while True:
        block = buf[pos:pos + 2880]
        if len(block) < 2880:
            raise ValueError("FITS: truncated header")
        pos += 2880
        for i in range(0, 2880, 80):
            card = block[i:i + 80].decode("ascii", "replace")
            key = card[:8].strip()
            if key == "END":
                return h, pos
            if card[8:10] == "= ":
                v = card[10:].split("/")[0].strip() if not card[10:].strip().startswith("'") else card[10:].strip()
                if v.startswith("'"):
                    v = v[1:v.find("'", 1)].strip()
                else:
                    try:
                        v = int(v)
                    except ValueError:
                        try:
                            v = float(v)
                        except ValueError:
                            v = {"T": True, "F": False}.get(v, v)
                h[key] = v


def read_multiorder(buf: bytes) -> tuple[dict, dict]:
    """A multi-order sky map FITS (BINTABLE: UNIQ, PROBDENSITY, DISTMU ...) -> (header, columns)."""
    if buf[:2] == b"\x1f\x8b":
        import gzip

        buf = gzip.decompress(buf)
    prim, pos = _fits_header(buf, 0)
    n0 = 0
    if prim.get("NAXIS", 0):
        n0 = abs(prim.get("BITPIX", 8)) // 8
        for i in range(1, prim["NAXIS"] + 1):
            n0 *= prim[f"NAXIS{i}"]
    pos += -(-n0 // 2880) * 2880
    h, pos = _fits_header(buf, pos)
    if h.get("XTENSION") != "BINTABLE":
        raise ValueError("FITS: no binary table")
    names, fmts = [], []
    for i in range(1, h["TFIELDS"] + 1):
        f = str(h[f"TFORM{i}"]).strip()
        m = re.match(r"(\d*)([A-Z])", f)
        rep, code = int(m[1] or 1), m[2]
        if code not in _FITS_FMT:
            raise ValueError(f"FITS: column format {f}")
        names.append(str(h.get(f"TTYPE{i}", f"COL{i}")).strip())
        fmts.append((_FITS_FMT[code], rep) if rep > 1 else _FITS_FMT[code])
    dt = np.dtype(list(zip(names, fmts)))
    if dt.itemsize != h["NAXIS1"]:
        raise ValueError("FITS: row size mismatch")
    data = np.frombuffer(buf, dtype=dt, count=h["NAXIS2"], offset=pos)
    return h, {n: data[n].astype(data[n].dtype.newbyteorder("=")) for n in names}


def skymap_summary(buf: bytes, night, mask_deg: float) -> dict:
    """Distance, 90 % area and tonight's visibility of a multi-order sky map: the largest
    probability above the mask at any dark sample, its time, and the probability-weighted
    centre of the visible part."""
    h, col = read_multiorder(buf)
    nside, ipix = uniq_to_nested(col["UNIQ"])
    area = 4 * math.pi / (12 * nside.astype(float) ** 2)  # sr
    prob = col["PROBDENSITY"] * area
    prob = prob / max(prob.sum(), 1e-300)
    order = np.argsort(-col["PROBDENSITY"])
    cum = np.cumsum(prob[order])
    area90 = float(np.sum(area[order][: int(np.searchsorted(cum, 0.9)) + 1])) * (180 / math.pi) ** 2
    out = {"dist_mpc": _f(h.get("DISTMEAN")), "dist_sd_mpc": _f(h.get("DISTSTD")), "area90_deg2": area90,
           "visible_prob": 0.0, "best_ns": None}
    if not night.dark:
        return out
    theta, phi = nest2ang(nside, ipix)
    keep = prob > 1e-6 * prob.max()  # the bulk of the map; drops ~all pixels by number
    th, ph, p = theta[keep], phi[keep], prob[keep]
    u = np.stack([np.sin(th) * np.cos(ph), np.sin(th) * np.sin(ph), np.cos(th)], axis=-1)  # ICRS
    up = np.einsum("nij,kj->nki", night._R, u)[..., 2]  # sin(el), geometric
    vis = (up >= math.sin(math.radians(mask_deg))) @ p
    k = int(np.argmax(vis))
    out["visible_prob"] = float(vis[k])
    out["best_ns"] = int(night.t[k])
    if vis[k] > 0:
        w = p * (up[k] >= math.sin(math.radians(mask_deg)))
        c = (u * w[:, None]).sum(axis=0)
        c /= max(np.linalg.norm(c), 1e-12)
        out["ra_deg"] = math.degrees(math.atan2(c[1], c[0])) % 360
        out["dec_deg"] = math.degrees(math.asin(max(-1.0, min(1.0, c[2]))))
    return out


def _f(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def kilonova_mag(dist_mpc: float, days: float = 0.5) -> float:
    """Rough apparent magnitude of an AT 2017gfo-like kilonova (fading ~1 mag/day after ~0.5 d)."""
    return KILONOVA_M + 5 * math.log10(max(dist_mpc, 1e-3) * 1e5) + max(0.0, days - 0.5)


# -- gravitational-wave alerts -----------------------------------------------------------------
_NOTICE_RANK = {"preliminary": 0, "initial": 1, "update": 2, "retraction": 3}


def latest_notice(files: dict) -> str | None:
    """The newest GCN JSON notice among a superevent's files: S...-<type>.json (versions ,n)."""
    best = None
    for name in files:
        m = re.match(r"^S\w+-(preliminary|initial|update|retraction)\.json(,(\d+))?$", name)
        if m:
            k = (_NOTICE_RANK[m[1]], int(m[3]) if m[3] else 10**6)  # the bare name is the newest version
            if best is None or k > best[0]:
                best = (k, name)
    return best[1] if best else None


def parse_notice(doc: dict) -> dict:
    ev = doc.get("event") or {}
    cls = ev.get("classification") or {}
    prop = ev.get("properties") or {}
    return {"id": doc.get("superevent_id"), "type": str(doc.get("alert_type", "")).lower(),
            "t_ns": _iso_ns(ev.get("time")), "significant": bool(ev.get("significant")), "far": _f(ev.get("far")),
            "group": ev.get("group"), "p_bns": _f(cls.get("BNS")) or 0.0, "p_nsbh": _f(cls.get("NSBH")) or 0.0,
            "p_bbh": _f(cls.get("BBH")) or 0.0, "p_terr": _f(cls.get("Terrestrial")) or 0.0,
            "has_ns": _f(prop.get("HasNS")), "has_remnant": _f(prop.get("HasRemnant")),
            "url": (doc.get("urls") or {}).get("gracedb"), "skymap": ev.get("skymap")}


def _iso_ns(s) -> int | None:
    if not s:
        return None
    m = re.match(r"(\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d)(\.\d+)?", str(s))
    if not m:
        return None
    return int(calendar.timegm(time.strptime(m[1], "%Y-%m-%dT%H:%M:%S"))) * NS + int(float(m[2] or 0) * 1e9)


def gw_alert(n: dict, sky: dict, cfg: TransientSettings, now_ns: int) -> dict | None:
    """An alert for a parsed notice and its sky-map summary, or None."""
    if n["type"] == "retraction" or not n["significant"] or n["group"] != "CBC":
        return None
    p_ns = n["p_bns"] + n["p_nsbh"]
    d = sky.get("dist_mpc")
    if p_ns < cfg.gw_min_ns_prob or d is None or d > cfg.gw_max_dist_mpc or sky["visible_prob"] < cfg.gw_min_visible:
        return None
    days = (now_ns - n["t_ns"]) / 86400 / NS if n["t_ns"] else 0.0
    kind = "BNS" if n["p_bns"] >= n["p_nsbh"] else "NSBH"
    reasons = [f"{kind} merger: P(BNS) {n['p_bns']:.2f}, P(NSBH) {n['p_nsbh']:.2f}"
               + (f", HasRemnant {n['has_remnant']:.2f}" if n["has_remnant"] is not None else ""),
               f"{d:.0f} ± {sky.get('dist_sd_mpc') or 0:.0f} Mpc, 90 % area {sky['area90_deg2']:.0f} deg2",
               f"{sky['visible_prob'] * 100:.0f} % of the map up tonight; kilonova ~{kilonova_mag(d, max(days, 0.5)):.1f} mag now"]
    if sky.get("ra_deg") is not None:
        reasons.append(f"visible part centred RA {sky['ra_deg'] / 15:.2f} h, Dec {sky['dec_deg']:+.1f}")
    return {"key": f"gw:{n['id']}@high", "event": f"gw:{n['id']}", "des": n["id"], "priority": "high",
            "kind": "neutron star merger", "time_ns": sky.get("best_ns"), "merger_ns": n["t_ns"], "url": n["url"],
            "ra_deg": sky.get("ra_deg"), "dec_deg": sky.get("dec_deg"), "reasons": reasons}


class TransientFeeds:
    """Polls the supernova list and GraceDB (fetch(url, params, timeout) -> bytes | str, as
    neo._http; replaceable in tests). Keeps the parsed supernovae and each superevent's latest
    notice (fetched once per notice file)."""

    def __init__(self, cfg: TransientSettings, fetch):
        self.cfg = cfg
        self.fetch = fetch
        self.supernovae: list[dict] = []
        self.sn_t = 0.0
        self.notices: dict[str, tuple[str, dict, bytes | None]] = {}  # superevent -> (file, notice, skymap bytes)
        self.note = ""

    def refresh_supernovae(self) -> None:
        text = self.fetch(SN_URL, None, 120)
        text = text.decode("latin-1") if isinstance(text, bytes) else text
        self.supernovae = parse_supernovae(text)
        self.sn_t = time.time()

    def refresh_gw(self, now_ns: int) -> None:
        q = {"query": "category: Production", "count": "50", "format": "json"}
        doc = json.loads(self.fetch(f"{GRACEDB}/superevents/", q, 60))
        recent = {}
        for s in doc.get("superevents") or []:
            t0 = _f(s.get("t_0"))
            if t0 is None:
                continue
            t_ns = int((t0 + 315964800 - 18) * NS)  # GPS -> UTC (18 leap seconds since 1980)
            if now_ns - t_ns > self.cfg.gw_days * 86400 * NS:
                continue
            ped = s.get("preferred_event_data") or {}
            far = _f(s.get("far"))
            if ped.get("group") != "CBC" or far is None or far > self.cfg.gw_max_far_hz or "RETRACTED" in (s.get("labels") or []):
                if "RETRACTED" in (s.get("labels") or []):
                    self.notices.pop(s["superevent_id"], None)
                continue
            recent[s["superevent_id"]] = s
        for sid in list(self.notices):
            if sid not in recent:
                del self.notices[sid]
        for sid in recent:
            files = json.loads(self.fetch(f"{GRACEDB}/superevents/{sid}/files/", None, 60))
            name = latest_notice(files)
            if name is None or (sid in self.notices and self.notices[sid][0] == name):
                continue
            nd = json.loads(self.fetch(f"{GRACEDB}/superevents/{sid}/files/{name}", None, 120))
            n = parse_notice(nd)
            sky = base64.b64decode(n.pop("skymap")) if n.get("skymap") else None
            self.notices[sid] = (name, n, sky)

    def gw_alerts(self, night, mask_deg: float, now_ns: int) -> list[dict]:
        out = []
        for _sid, (_name, n, sky) in sorted(self.notices.items()):
            if sky is None:
                continue
            try:
                s = skymap_summary(sky, night, mask_deg)
            except Exception as e:  # noqa: BLE001 - one bad map must not stop the rest
                log.warning("GW sky map %s: %s", n.get("id"), e)
                continue
            a = gw_alert(n, s, self.cfg, now_ns)
            if a:
                out.append(a)
        return out

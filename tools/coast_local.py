#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""A high-resolution coastline around the site for the GUI's aircraft map.

The GUI's world map uses Natural Earth 1:110m land (gui/vendor/ne_110m_land.json), rounded to
0.1 deg: about 10 km, far too coarse at aircraft scales (5-400 km). This builds the 1:10m land
(and minor islands), clipped to a box around the site, into ~/.cache/maxmount/coast-local.json;
the gateway serves it at /coast-local.json and the aircraft map draws it when present.

Run once on the Pi (and again if the site moves far):

    svc/.venv/bin/python tools/coast_local.py --system config/systems/<system>/system.yaml

It downloads the Natural Earth GeoJSON once (about 11 MB, public domain) into
~/.cache/maxmount/naturalearth/. The output stays out of git: it would give away the site.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
URL = "https://raw.githubusercontent.com/nvkelso/natural-earth-vector/master/geojson/{}.geojson"
LAYERS = ("ne_10m_land", "ne_10m_minor_islands")


def cache_dir() -> Path:
    return Path(os.environ.get("XDG_CACHE_HOME") or Path.home() / ".cache") / "maxmount"


def fetch(name: str) -> dict:
    d = cache_dir() / "naturalearth"
    d.mkdir(parents=True, exist_ok=True)
    p = d / f"{name}.geojson"
    if not p.exists():
        print(f"downloading {name} …")
        tmp = p.with_suffix(".part")
        with urllib.request.urlopen(URL.format(name), timeout=120) as r, open(tmp, "wb") as f:
            while chunk := r.read(1 << 20):
                f.write(chunk)
        tmp.rename(p)
    return json.loads(p.read_text())


def clip(ring: list, box: tuple[float, float, float, float]) -> list:
    """Sutherland-Hodgman: a closed ring clipped to the box (lon0, lat0, lon1, lat1)."""
    lon0, lat0, lon1, lat1 = box
    edges = (
        (lambda p: p[0] >= lon0, lambda a, b: (lon0, a[1] + (b[1] - a[1]) * (lon0 - a[0]) / (b[0] - a[0]))),
        (lambda p: p[0] <= lon1, lambda a, b: (lon1, a[1] + (b[1] - a[1]) * (lon1 - a[0]) / (b[0] - a[0]))),
        (lambda p: p[1] >= lat0, lambda a, b: (a[0] + (b[0] - a[0]) * (lat0 - a[1]) / (b[1] - a[1]), lat0)),
        (lambda p: p[1] <= lat1, lambda a, b: (a[0] + (b[0] - a[0]) * (lat1 - a[1]) / (b[1] - a[1]), lat1)),
    )
    pts = [tuple(p[:2]) for p in ring]
    for inside, cut in edges:
        if not pts:
            break
        out = []
        prev = pts[-1]
        for cur in pts:
            if inside(cur):
                if not inside(prev):
                    out.append(cut(prev, cur))
                out.append(cur)
            elif inside(prev):
                out.append(cut(prev, cur))
            prev = cur
        pts = out
    return pts


def rings_of(doc: dict):
    """(outer, holes) for every polygon in a FeatureCollection."""
    for f in doc["features"]:
        g = f["geometry"]
        polys = [g["coordinates"]] if g["type"] == "Polygon" else g["coordinates"] if g["type"] == "MultiPolygon" else []
        for poly in polys:
            yield poly[0], poly[1:]


def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--system", required=True, help="system file (its site, or the cached GNSS fix)")
    ap.add_argument("--half-lat", type=float, default=4.5, help="box half-height, deg (default 4.5: 500 km)")
    ap.add_argument("--out", default=str(cache_dir() / "coast-local.json"))
    a = ap.parse_args(argv)
    sys.path.insert(0, str(ROOT / "svc" / "src"))
    from maxmount_svc.config import load_system
    site = load_system(a.system).site
    import math
    lat, lon = site.latitude_deg, site.longitude_deg
    half_lon = min(60.0, 2 * a.half_lat / max(0.2, math.cos(math.radians(lat))))  # the map is 2:1 plate carree
    box = (lon - half_lon, lat - a.half_lat, lon + half_lon, lat + a.half_lat)
    out = {"source": "Natural Earth 1:10m land and minor islands (public domain), https://www.naturalearthdata.com",
           "box": [round(v, 4) for v in box], "rings": [], "holes": []}
    npts = 0
    for name in LAYERS:
        for outer, holes in rings_of(fetch(name)):
            for key, ring in [("rings", outer)] + [("holes", h) for h in holes]:
                xs = [p[0] for p in ring]
                ys = [p[1] for p in ring]
                if max(xs) < box[0] or min(xs) > box[2] or max(ys) < box[1] or min(ys) > box[3]:
                    continue
                c = clip(ring, box)
                pts = []
                for x, y in c:
                    q = [round(x, 4), round(y, 4)]  # ~10 m
                    if not pts or q != pts[-1]:
                        pts.append(q)
                if len(pts) >= 3:
                    out[key].append(pts)
                    npts += len(pts)
    p = Path(a.out)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(out, separators=(",", ":")))
    print(f"wrote {p}: {len(out['rings'])} land rings, {len(out['holes'])} lakes, {npts} points, "
          f"{p.stat().st_size / 1e3:.0f} kB (box {2 * a.half_lat:g} deg tall around the site)")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))

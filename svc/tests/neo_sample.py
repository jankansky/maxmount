# SPDX-License-Identifier: GPL-3.0-or-later
"""Canned NEO feeds for tests (no network): an MPC NEOCP page, a JPL Scout list, CAD and
Sentry replies, and Horizons / Scout ephemerides of a synthetic object that is at AZ/EL above
the site now, 0.01 au away and moving."""
import calendar
import json
import math
import tempfile
import time
import urllib.parse

import numpy as np

from maxmount_svc import astro, neo, skyframe

AZ, EL, DIST_AU = 120.0, 50.0, 0.01
NOW = time.time_ns()

NEOCP = """\
TST0001 100 2026 11 29.2   3.0498 +32.7487 19.4 Updated Nov. 29.21 UT            6   0.03 24.2  0.026
TST0002  80 2026 11 28.6   1.6708  +2.9155 21.0 Added Nov. 29.14 UT              4   0.11 21.5  0.516
"""


def scout_list():
    row = lambda des, rating, ca, geo=0: {  # noqa: E731
        "objectName": des, "rating": rating, "caDist": ca, "neoScore": 100, "phaScore": 0, "geocentricScore": geo,
        "ieoScore": 0, "neo1kmScore": 0, "tisserandScore": 0, "vInf": "10.1", "H": "26.0", "Vmag": "19.4", "rate": "40.2",
        "unc": "12.0", "uncP1": "120", "ra": "03:03", "dec": "+33", "elong": "120", "nObs": 6, "arc": "0.03",
        "moid": "0.001", "rmsN": "0.3", "tEphem": "2026-11-29 05:15", "lastRun": "2026-11-29 05:10"}
    return {"signature": {"version": "1.3"}, "count": 2, "data": [row("TST0001", 2, "0.50"), row("TST0002", 0, "30.0")]}


def cad():
    t = time.gmtime(NOW / 1e9 + 2 * 86400)
    cd = time.strftime("%Y-%b-%d %H:%M", t)
    return {"signature": {"version": "1.5"}, "count": 2,
            "fields": ["des", "orbit_id", "jd", "cd", "dist", "dist_min", "dist_max", "v_rel", "v_inf", "t_sigma_f", "h"],
            "data": [["2099 ZZ", "3", "0", cd, "0.002", "0.0019", "0.0021", "8.1", "8.0", "00:01", "27.0"],
                     ["2099 ZY", "3", "0", cd, "0.04", "0.04", "0.04", "8.1", "8.0", "00:01", "22.0"]]}


def sentry():
    return {"signature": {"version": "2.0"}, "count": 1, "data": [
        {"des": "2099 ZX", "ip": "1e-5", "ps_max": "-5.0", "ps_cum": "-5.0", "ts_max": "0", "range": "2080-2090",
         "n_imp": 3, "h": "24", "diameter": "0.05", "v_inf": "10", "last_obs": "2026-01-01", "fullname": "(2099 ZX)",
         "id": "x", "last_obs_jd": "0"}]}


class Synthetic:
    """Geocentric astrometric position (km) of an object at AZ/EL from the site at NOW, moving."""

    def __init__(self, site, now):
        self.now = now
        R = skyframe.frame_matrix(now, site)
        u = R.T @ astro.azel_to_enu(math.radians(AZ), math.radians(EL))
        obs = R.T @ skyframe._observer_enu_au(site)
        self.p0 = (obs + u * DIST_AU) * neo.AU_KM
        perp = np.cross(u, [0, 0, 1.0])
        self.v = perp / np.linalg.norm(perp) * 5.0  # km/s across the line of sight: ~100"/min
        self.u = u

    def at(self, t_ns):
        dt = (np.asarray(t_ns, dtype=float) - self.now) / 1e9
        return self.p0 + np.multiply.outer(dt, self.v)


def _times(start, stop, step_min):
    t0 = calendar.timegm(time.strptime(start, "%Y-%m-%d %H:%M")) * 10**9
    t1 = calendar.timegm(time.strptime(stop, "%Y-%m-%d %H:%M")) * 10**9
    return np.arange(t0, t1 + 1, step_min * 60 * 10**9, dtype=np.int64)


SB_FIELDS = ["Object name", "Astrometric RA (hh:mm:ss)", "Astrometric Dec (dd mm'ss\")", "Dist. from center RA (\")",
             "Dist. from center Dec (\")", "Dist. from center Norm (\")", "Visual magnitude (V)"]


def vizier_tsv(ra_deg, dec_deg, radius_deg, seed=0):
    """A Gaia-like star field (counts rising towards faint: N(<G) ~ 10^(0.35 G)), G 10-19,
    1.5 stars per square arcminute (high galactic latitude), in VizieR's asu-tsv layout. The
    sky is fixed: stars are drawn per 0.05 deg cell (seeded by the cell), so overlapping
    queries see the same stars, as with the real catalogue."""
    cell = 0.05
    cosd = math.cos(math.radians(dec_deg))
    rows = []
    for j in range(int(math.floor((dec_deg - radius_deg) / cell)), int(math.floor((dec_deg + radius_deg) / cell)) + 1):
        for i in range(int(math.floor((ra_deg - radius_deg / cosd) / cell)), int(math.floor((ra_deg + radius_deg / cosd) / cell)) + 1):
            rng = np.random.default_rng([seed, i % 7200, j + 3600])
            n = rng.poisson(1.5 * (cell * 60) ** 2 * math.cos(math.radians((j + 0.5) * cell)))
            ra = (i + rng.uniform(0, 1, n)) * cell
            dec = (j + rng.uniform(0, 1, n)) * cell
            g = 19 + np.log10(rng.uniform(10 ** (-0.35 * 9), 1, n)) / 0.35
            keep = np.hypot((ra - ra_deg) * cosd, dec - dec_deg) <= radius_deg
            rows += [f"{a % 360:.9f}\t{d:+.9f}\t{m:.4f}\t0.0\t0.0" for a, d, m in zip(ra[keep], dec[keep], g[keep])]
    return ("#\n# VizieR (synthetic)\nRA_ICRS\tDE_ICRS\tGmag\tpmRA\tpmDE\ndeg\tdeg\tmag\tmas/yr\tmas/yr\n"
            "---\t---\t---\t---\t---\n" + "\n".join(rows) + "\n")


def make_fetch(site, calls=None, now=None, known_rows=()):
    """The object is at AZ/EL at `now` (default: when this is called; fetch.now).
    known_rows: what sb_ident lists (default nothing)."""
    syn = Synthetic(site, now or time.time_ns())
    known_rows = list(known_rows)

    def fetch(url, params, timeout):
        if calls is not None:
            calls.append((url, dict(params or {})))
        p = params or {}
        if url == neo.NEOCP_URL:
            return NEOCP
        if url == neo.SCOUT_URL and "tdes" not in p:
            return json.dumps(scout_list())
        if url == neo.CAD_URL and p.get("body") == "Moon":
            return json.dumps({**cad(), "count": 0, "data": []})
        if url == neo.CAD_URL:
            return json.dumps(cad())
        if url == neo.SENTRY_URL:
            return json.dumps(sentry())
        if url == neo.HORIZONS_URL:
            ts = _times(p["START_TIME"].strip("'"), p["STOP_TIME"].strip("'"), int(p["STEP_SIZE"].strip("'m")))
            xyz = syn.at(ts)
            jd = (ts / 1e9 + 69.184) / 86400.0 + 2440587.5  # UTC -> TDB (~TT)
            lines = [f"{j:.9f}, A.D. x, {x:.6E}, {y:.6E}, {z:.6E}," for j, (x, y, z) in zip(jd, xyz)]
            return json.dumps({"result": "header\n$$SOE\n" + "\n".join(lines) + "\n$$EOE\n"})
        if url == neo.SCOUT_URL:
            t0 = calendar.timegm(time.strptime(p["eph-start"], "%Y-%m-%dT%H:%M:%S")) * 10**9
            t1 = calendar.timegm(time.strptime(p["eph-stop"], "%Y-%m-%dT%H:%M:%S")) * 10**9
            step = int(p["eph-step"].rstrip("m"))
            eph = []
            for n, t in enumerate(range(t0, t1 + 1, step * 60 * 10**9)):
                g = syn.at(t)
                rows = []
                # Three sampled orbits (idx 0-2; 1 is the median, at the true distance; the others
                # nearer and farther). As Scout does, the order of the rows changes between times.
                for k, (dra, fr) in enumerate(((-0.01, 0.8), (0.0, 1.0), (0.01, 1.25))):
                    r = np.linalg.norm(g)
                    ra = math.degrees(math.atan2(g[1], g[0])) % 360 + dra
                    dec = math.degrees(math.asin(g[2] / r))
                    rows.append([f"{ra:.7f}", f"{dec:.7f}", "40", "90", "19.4", "120", "90", 1, 0, 0, int(k == 2),
                                 f"{r * fr / neo.AU_KM:.6g}", "1.0", k])
                med = rows[1]
                rows = rows[n % 3:] + rows[:n % 3]
                eph.append({"time": time.strftime("%Y-%m-%d %H:%M:%S", time.gmtime(t / 1e9)), "sigma-pos": "12",
                            "median": {"ra": med[0], "dec": med[1]}, "data": rows})
            return json.dumps({"signature": {"version": "1.3"}, "eph": eph,
                               "data-fields": ["ra", "dec", "rate", "pa", "vmag", "elong", "moon", "neo", "pha", "geo", "imp", "re", "rs",
                                               "idx"]})
        if url.endswith("/viz-bin/asu-tsv"):
            ra, dec = (float(v) for v in p["-c"].split())
            return vizier_tsv(ra, dec, float(p["-c.rm"]) / 60)
        if url.endswith("sb_ident.api"):
            return json.dumps({"signature": {"version": "1.1"}, "fields_second": SB_FIELDS, "data_second_pass": known_rows})
        raise AssertionError(f"unexpected fetch {url} {urllib.parse.urlencode(p)}")

    fetch.now = syn.now
    return fetch


def fake_feeds(settings, calls=None):
    """NeoFeeds with the canned fetch, a throwaway cache, already refreshed."""
    f = neo.NeoFeeds(settings.neo, cache_dir=tempfile.mkdtemp(prefix="neo-"), fetch=make_fetch(settings.site, calls))
    f.refresh()
    f.sample_now = f.fetch.now
    return f

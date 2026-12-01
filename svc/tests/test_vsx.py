# SPDX-License-Identifier: GPL-3.0-or-later
"""VSX names (vsx.py), with VizieR's answers faked: by name, by position (Vega -> alf Lyr),
not found, offline; and a mount target's position turned into its VSX name."""
import math

from maxmount_svc import vsx
from maxmount_svc.proto import mpb

TSV = """#
#   VizieR Astronomical Server
OID\tName\tRAJ2000\tDEJ2000\tType
 \t \tdeg\tdeg\t
--------\t------------------------------\t---------\t---------\t------
   10602\tT CrB                         \t239.87567\t 25.92017\tNR+ELL
"""
TSV_R = """_r\tOID\tName\tRAJ2000\tDEJ2000\tType
arcsec\t \t \tdeg\tdeg\t
-----\t--------\t------\t---------\t---------\t-----
 0.12\t   18630\talf Lyr                       \t279.23474\t 38.78369\tCST
"""


def test_parse():
    r = vsx.parse_tsv(TSV)
    assert r == [{"name": "T CrB", "oid": 10602, "ra_deg": 239.87567, "dec_deg": 25.92017, "type": "NR+ELL", "sep_arcsec": None}]
    assert vsx.parse_tsv(TSV_R)[0]["sep_arcsec"] == 0.12


def test_resolve_by_name_position_and_offline(monkeypatch, tmp_path):
    monkeypatch.setenv("XDG_CACHE_HOME", str(tmp_path))
    calls = []

    def fake(params, timeout):
        calls.append(params)
        if params.get("Name") == "T CrB":
            return vsx.parse_tsv(TSV)
        if "-c" in params:
            return vsx.parse_tsv(TSV_R)
        return []
    monkeypatch.setattr(vsx, "_query", fake)
    r = vsx.resolve("T CrB")
    assert r["status"] == "found" and r["name"] == "T CrB" and r["by"] == "name"
    r = vsx.resolve("Vega", 279.2347, 38.7837)
    assert r["name"] == "alf Lyr" and r["by"] == "position" and calls[-1]["-c.rs"] == 30.0
    assert vsx.resolve("Nothing")["status"] == "not found"
    n = len(calls)
    assert vsx.resolve("Vega", 279.2347, 38.7837)["name"] == "alf Lyr" and len(calls) == n  # cached
    monkeypatch.setattr(vsx, "_query", lambda p, t: None)
    assert vsx.resolve("Other")["status"] == "offline"


def test_resolve_target(monkeypatch, tmp_path):
    """A named star without a mount: its catalogue position; the mount's target: its position."""
    monkeypatch.setenv("XDG_CACHE_HOME", str(tmp_path))
    seen = []

    def fake(params, timeout):
        seen.append(params)
        return vsx.parse_tsv(TSV_R) if "-c" in params else []
    monkeypatch.setattr(vsx, "_query", fake)
    r = vsx.resolve_target("Vega")
    ra, dec = (float(x) for x in seen[-1]["-c"].split())
    assert r["name"] == "alf Lyr" and abs(ra - 279.23) < 0.05 and abs(dec - 38.78) < 0.05
    st = mpb.ServiceStatus(target_name="RA 239.8757 Dec +25.9202", target_az_deg=60.0, target_el_deg=50.0, t_ns=1_800_000_000 * 10**9,
                           site_lat_deg=40.0, site_lon_deg=-105.0, site_height_m=1600.0)
    vsx.resolve_target("", st)
    ra, dec = (float(x) for x in seen[-1]["-c"].split())
    assert 0 <= ra < 360 and -90 <= dec <= 90 and not math.isnan(ra)

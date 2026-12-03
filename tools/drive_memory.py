#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Reads one axis's BiQuad filters and loop gains from its drive memory through a running
mount-rt (read only), for verifying a drive descriptor's memory map (hardware/commissioning.md).
Works with a bench system that has only some of the axes, since it needs only the system file's
zenoh section and the axis's drive descriptor.

    svc/.venv/bin/python tools/drive_memory.py config/systems/bench-az/system.yaml az
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "svc" / "src"))

from maxmount_svc import drivemem  # noqa: E402
from maxmount_svc.config import ZenohSettings  # noqa: E402
from maxmount_svc.mount import MountClient  # noqa: E402


def main(argv: list[str]) -> int:
    if len(argv) != 3:
        print(__doc__)
        return 2
    sys_doc = yaml.safe_load(Path(argv[1]).read_text())
    axis = argv[2]
    entry = next((a for a in sys_doc.get("axes", []) if a.get("name") == axis), None)
    if entry is None:
        print(f"no axis '{axis}' in {argv[1]}", file=sys.stderr)
        return 1
    desc = yaml.safe_load((ROOT / "config" / "drives" / f"{entry['drive']}.yaml").read_text())
    mem = desc.get("memory")
    if not mem:
        print(f"{entry['drive']}: no memory map", file=sys.stderr)
        return 1
    z = sys_doc.get("zenoh") or {}
    zs = ZenohSettings(site=z.get("site", "default"), mode=z.get("mode", "peer"), connect=list(z.get("connect") or []),
                       listen=list(z.get("listen") or []), multicast_scouting=bool(z.get("multicast_scouting", True)))
    with MountClient(zs) as client:
        m = drivemem.DriveMemory(client, axis, mem)
        snap = m.snapshot()
    d = drivemem.describe(snap, m.map)
    print(f"{axis}: {entry['drive']}, memory map {m.map.firmware} (verified: {m.map.verified})")
    for chain, fs in (("speed reference", d["speed_filters"]), ("current reference", d["filters"])):
        print(f"  {chain}: {len(fs)} filter(s)")
        for f in fs:
            fq = f"{f['freq_hz']} Hz, Q {f['q']}" if "freq_hz" in f else json.dumps(f["coeffs"])
            print(f"    BQ{f['k']}: {f['type']}, {fq}, {'stable' if f['stable'] else 'NOT STABLE'}")
    print("  gains: " + ", ".join(f"{k} {v} (0x{v & 0xFFFF:04X})" for k, v in d["gains"].items()))
    for p in drivemem.problems(snap, m.map):
        print(f"  problem: {p}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))

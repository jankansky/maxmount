#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Logs an axis's raw sin/cos encoder signals and position from its drive's memory through a
running mount-rt (read only), for checking the signal levels while the axis is turned by hand
(hardware/commissioning.md). Plot the result with tools/sincos_plot.py.

    svc/.venv/bin/python tools/sincos_log.py config/systems/bench-az/system.yaml az 240 out.csv

Each row: APOS (32-bit, 0x0228), the raw ADCs AD3 (sin, 0x023F) and AD6 (cos, 0x0242), APOS
again, with the times before and after; about 55 rows/s. The addresses are the BX-CAT F515K
table's (also right on F6CBI); the ADCs are 12-bit, stored shifted left by 4. With the power
stage off the firmware's corrected sin/cos variables read 0, so only the raw ADCs show the
signal.

Only one program may use the drive-memory register (0x2064) at a time: the lock in drivemem
is per process. Stop this logger before running any other drive-memory tool.
"""
from __future__ import annotations

import sys
import time
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "svc" / "src"))

from maxmount_svc import drivemem  # noqa: E402
from maxmount_svc.config import ZenohSettings  # noqa: E402
from maxmount_svc.mount import MountClient  # noqa: E402

APOS, AD_SIN, AD_COS = 0x0228, 0x023F, 0x0242


def s32(v: int) -> int:
    return v - (1 << 32) if v >= 1 << 31 else v


def main(argv: list[str]) -> int:
    if len(argv) != 5:
        print(__doc__)
        return 2
    sys_doc = yaml.safe_load(Path(argv[1]).read_text())
    axis, dur, out = argv[2], float(argv[3]), Path(argv[4])
    entry = next((a for a in sys_doc.get("axes", []) if a.get("name") == axis), None)
    if entry is None:
        print(f"no axis '{axis}' in {argv[1]}", file=sys.stderr)
        return 1
    desc = yaml.safe_load((ROOT / "config" / "drives" / f"{entry['drive']}.yaml").read_text())
    z = sys_doc.get("zenoh") or {}
    zs = ZenohSettings(site=z.get("site", "default"), mode=z.get("mode", "peer"), connect=list(z.get("connect") or []),
                       listen=list(z.get("listen") or []), multicast_scouting=bool(z.get("multicast_scouting", True)))
    with MountClient(zs) as client, out.open("w") as f:
        m = drivemem.DriveMemory(client, axis, desc["memory"])
        f.write("t0,apos0,ad3,ad6,t1,apos1\n")
        t_start, n = time.time(), 0
        while time.time() - t_start < dur:
            ta = time.time() - t_start
            p0 = s32(m.read(APOS, True))
            a, b = m.read(AD_SIN), m.read(AD_COS)
            tb = time.time() - t_start
            p1 = s32(m.read(APOS, True))
            f.write(f"{ta:.4f},{p0},{a},{b},{tb:.4f},{p1}\n")
            n += 1
            if n % 200 == 0:
                f.flush()
    print(f"{n} rows, {n / dur:.1f} per s, in {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))

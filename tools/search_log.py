#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Logs what a Technosoft drive applies during its a/b motor-start search, through a running
mount-rt (read only), to see the current the search really uses and the angles it pulls the
rotor to (hardware/commissioning.md, a/b start).

    svc/.venv/bin/python tools/search_log.py config/systems/bench-az/system.yaml az out.csv [MAX_SECONDS]

Start it with the axis disabled and unphased (after a drive power cycle), then enable the axis.
About 10 times a second it reads from drive memory the measured phase currents IA / IB, the dq
currents and their references, the applied voltages, the search's test angle and reference,
THETA and APOS (F515K addresses, also right on F6CBI), and from mount-rt's telemetry the drive
state, 0x60FD (Hall bits) and 0x6077. It stops 1 s after the drive reaches Operation Enabled, or
after MAX_SECONDS (default 120), and prints a once-a-second summary. Currents: iPOS4808, 20 A
peak, 1 A = 1638 internal units.

Only one program may use the drive-memory register (0x2064) at a time. mount-rt's Hall sector
check (axes[].commutation.hall) reads it once at the end of each search: run this with that
check off, or expect the two to interleave there.
"""
from __future__ import annotations

import math
import sys
import time
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "svc" / "src"))

from maxmount_svc import drivemem  # noqa: E402
from maxmount_svc.config import ZenohSettings  # noqa: E402
from maxmount_svc.mount import MountClient  # noqa: E402
from maxmount_svc.proto import mpb  # noqa: E402

IU_PER_A = 1638.0
APOS = 0x0228
VARS = {"IA": 0x0239, "IB": 0x023A, "ID": 0x0234, "IQ": 0x0230, "IDREF": 0x0233, "IQREF": 0x022F,
        "UDREF": 0x0235, "UQREF": 0x0232, "THTST": 0x0282, "REFTST": 0x0281, "THETA": 0x0224}


def s16(v: int) -> int:
    return v - 65536 if v >= 32768 else v


def s32(v: int) -> int:
    return v - (1 << 32) if v >= 1 << 31 else v


def deg(v: int) -> float:
    """A 16-bit electrical angle (65536 per turn) in degrees, 0..360."""
    return (v % 65536) / 65536 * 360


def main(argv: list[str]) -> int:
    if len(argv) not in (4, 5):
        print(__doc__)
        return 2
    sys_doc = yaml.safe_load(Path(argv[1]).read_text())
    axis, out = argv[2], Path(argv[3])
    max_s = float(argv[4]) if len(argv) == 5 else 120.0
    entry = next((a for a in sys_doc.get("axes", []) if a.get("name") == axis), None)
    if entry is None:
        print(f"no axis '{axis}' in {argv[1]}", file=sys.stderr)
        return 1
    desc = yaml.safe_load((ROOT / "config" / "drives" / f"{entry['drive']}.yaml").read_text())
    z = sys_doc.get("zenoh") or {}
    zs = ZenohSettings(site=z.get("site", "default"), mode=z.get("mode", "peer"), connect=list(z.get("connect") or []),
                       listen=list(z.get("listen") or []), multicast_scouting=bool(z.get("multicast_scouting", True)))
    rows = []
    with MountClient(zs) as client, out.open("w") as f:
        m = drivemem.DriveMemory(client, axis, desc["memory"])
        f.write("t,state,di,torque,apos," + ",".join(VARS) + ",i_mag_A\n")
        t0 = time.time()
        enabled_at = None
        while time.time() - t0 < max_s:
            a = client.axis(axis)
            st = mpb.DriveState.Name(a.state).replace("DRIVE_STATE_", "")
            w = {k: s16(m.read(addr)) for k, addr in VARS.items()}
            apos = s32(m.read(APOS, True))
            ia, ib = w["IA"], w["IB"]
            i_mag = math.hypot(ia, (ia + 2 * ib) / math.sqrt(3)) / IU_PER_A  # Clarke: |I|, A peak
            t = time.time() - t0
            rows.append((t, st, a.digital_inputs, a.torque_actual, apos, w, i_mag))
            f.write(f"{t:.3f},{st},{a.digital_inputs},{a.torque_actual},{apos},"
                    + ",".join(str(w[k]) for k in VARS) + f",{i_mag:.3f}\n")
            f.flush()
            if st == "OPERATION_ENABLED" and enabled_at is None:
                enabled_at = t
            if enabled_at is not None and t - enabled_at > 1.0:
                break
    if not rows:
        print("no samples")
        return 1
    print(f"{len(rows)} samples in {out} ({len(rows) / max(rows[-1][0], 1e-9):.1f} per s)")
    print("    t  state               |I| A   IQ A   ID A  IQREF  IDREF  UQREF  UDREF  THTST deg  REFTST  "
          "THETA deg      APOS  halls")
    last = -1
    for t, st, di, _tq, apos, w, i_mag in rows:
        if int(t) == last:
            continue
        last = int(t)
        halls = f"{(di >> 27) & 1}{(di >> 26) & 1}{(di >> 24) & 1}"
        print(f"{t:5.1f}  {st:18s} {i_mag:5.2f}  {w['IQ'] / IU_PER_A:5.2f}  {w['ID'] / IU_PER_A:5.2f}  "
              f"{w['IQREF']:6d} {w['IDREF']:6d} {w['UQREF']:6d} {w['UDREF']:6d}  {deg(w['THTST']):9.1f}  "
              f"{w['REFTST']:6d}  {deg(w['THETA']):9.1f}  {apos:8d}  {halls}")
    peak = max(rows, key=lambda r: r[6])
    print(f"peak |I| {peak[6]:.2f} A at t = {peak[0]:.1f} s (the setup's MAX_CURRENT: 3.80 A, 6224 units)")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))

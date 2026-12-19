#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Runs a Technosoft drive's data logger through a running mount-rt (service SDO: EtherCAT or
CAN), so a record can be taken while the axis moves under mount-rt. The layout and procedure
are in svc/src/maxmount_svc/drivelog.py; hardware/commissioning.md, "The drive's data logger".

    svc/.venv/bin/python tools/drive_logger.py config/systems/bench-el-can/system.yaml el out \\
        --vars ATIME APOS IQREF --points 3000 --yes                 # set up, start, wait, stop, read
    ... --setup-only --yes     # write the header (axis disabled), then
    ... --start-only --yes     # start, wait, stop and read later, e.g. once a move has begun

The header is written only with the axis disabled (mount-rt refuses data writes while it is
enabled); LOG_PTR (start and stop) may be written at any time. Output: out.json and out.npz.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "svc" / "src"))

from maxmount_svc import drivelog as dl  # noqa: E402
from maxmount_svc import drivemem  # noqa: E402
from maxmount_svc.config import ZenohSettings  # noqa: E402
from maxmount_svc.mount import MountClient  # noqa: E402


def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("system")
    ap.add_argument("axis")
    ap.add_argument("out", help="output base path (.json and .npz are added)")
    ap.add_argument("--vars", nargs="+", default=["ATIME", "APOS"])
    ap.add_argument("--points", type=int, default=1000)
    ap.add_argument("--skip", type=int, default=1)
    ap.add_argument("--source", choices=dl.SOURCES, default="position")
    ap.add_argument("--buffer", type=lambda s: int(s, 0), default=dl.DEFAULT_BUFFER)
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--setup-only", action="store_true")
    mode.add_argument("--start-only", action="store_true", help="the header is already in place")
    mode.add_argument("--stop", action="store_true", help="only stop a running logger")
    ap.add_argument("--yes", action="store_true", help="write the drive's RAM (otherwise reads only)")
    a = ap.parse_args(argv)

    doc = yaml.safe_load(Path(a.system).read_text())
    entry = next((x for x in doc["axes"] if x["name"] == a.axis), None)
    if entry is None:
        raise SystemExit(f"no axis {a.axis!r} in {a.system}")
    desc = yaml.safe_load((ROOT / "config" / "drives" / f"{entry['drive']}.yaml").read_text())
    z = doc.get("zenoh") or {}
    zs = ZenohSettings(site=z.get("site", "default"), mode=z.get("mode", "peer"), connect=list(z.get("connect") or []),
                       listen=list(z.get("listen") or []), multicast_scouting=bool(z.get("multicast_scouting", True)))
    p = dl.plan([dl.var(v) for v in a.vars], a.points, a.skip, a.source, a.buffer)
    with MountClient(zs) as client:
        m = drivemem.RawMemory(client, a.axis)  # the logger needs no memory map
        lg = dl.DriveLogger(m, p)
        ptr = m.read(dl.LOG_PTR)
        print(f"{a.axis}: LOG_PTR 0x{ptr:04X}; plan {p.points} points x {p.nwords} words at "
              f"0x{p.buffer:04X}-0x{p.end - 1:04X}, {p.seconds():.3f} s at {p.rate_hz / 1000:g} kHz")
        if not a.yes:
            print("reads only (no --yes): nothing written")
            return 0
        if a.stop:
            lg.stop()
            return 0
        if not a.start_only:
            lg.setup()
            print("header written and read back")
            if a.setup_only:
                return 0
        elif [m.read(p.buffer + i) for i in range(len(p.header))] != p.header:
            raise SystemExit("--start-only: the header in the drive is not this plan's (run --setup-only with it)")
        t0 = time.time()
        d = lg.run()
    n = d.pop("points")
    print(f"{n} points in {time.time() - t0:.1f} s (logging and reading back)")
    if "ATIME" in d and n > 1:
        steps = {b - c for b, c in zip(d["ATIME"][1:], d["ATIME"])}
        span = d["ATIME"][-1] - d["ATIME"][0]
        print(f"ATIME steps {sorted(steps)}, {span} ms over {len(d['ATIME'])} points "
              f"(expected about {p.seconds() * 1000:.1f} ms)")
    base = Path(a.out)
    base.with_suffix(".json").write_text(json.dumps(
        {"time": time.strftime("%Y-%m-%dT%H:%M:%S"), "system": a.system, "axis": a.axis, "points": n,
         "skip": p.skip, "source": p.source, "buffer": p.buffer, "header": p.header, "vars": p.vars,
         "started_at": lg.started_at, "countdown": lg.log}, indent=1))
    import numpy as np
    np.savez_compressed(base.with_suffix(".npz"), **{k: np.asarray(v) for k, v in d.items()})
    print(f"saved {base.with_suffix('.json')} and .npz")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))

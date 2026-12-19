#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Runs a Technosoft iPOS drive's own data logger (the TML logger behind EasyMotion's Logger
view) over RS-232: sets up a record of up to a few thousand samples of chosen drive variables,
taken by the drive at its position-loop rate (1 kHz) or current-loop rate (10 kHz), then reads
it back.
Timing is exact (the drive samples), unlike anything read over CAN or RS-232 while moving.

    # reads only: identity, PVT buffer, LOG_PTR, and the plan
    tools/tml_logger.py /dev/ttyUSB0 out.json --vars ATIME APOS IQREF --points 500
    # set up and run it (RAM writes: the header at --buffer and LOG_PTR), then read it back
    tools/tml_logger.py /dev/ttyUSB0 out.json --vars ATIME APOS IQREF --points 500 --yes
    # stop a running logger (LOG_PTR = 0)
    tools/tml_logger.py /dev/ttyUSB0 out.json --stop --yes

Not yet run on a drive. The procedure is decoded from EasyMotion Studio II
(ESM_Model LoggerHelper: StartLoggerRecord, EndRecord, ReadLoggerPoint), the TML help
(STARTLOG / STOPLOG binary codes) and the F510-F515 variable tables: hardware/commissioning.md,
"The drive's data logger". The tool refuses other firmware.

The logger's layout and procedure are in svc/src/maxmount_svc/drivelog.py, shared with the
path through mount-rt (EtherCAT or CAN). Writes: 9004 [address, value] sets one RAM word, as
tools/tml_eeprom_write.py does for gains.
The axis may be enabled or not: the logger only reads variables. Nothing goes to EEPROM; a
power cycle clears it all.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "svc" / "src"))
import tml_eeprom_write as w  # noqa: E402
import tml_serial_read as t  # noqa: E402
from maxmount_svc import drivelog as dl  # noqa: E402  (pure Python: no svc dependencies)


class SerialMemory(w.Writer):
    """drivelog's memory interface over RS-232: B004/B005 reads, 9004 writes."""

    def read(self, addr: int, b32: bool = False) -> int:
        if not b32:
            return self.ram16_or_die(addr)
        r = self._read(t.OP_READ_RAM32, addr)
        if not r or len(r) != 2:
            raise IOError(f"cannot read RAM 0x{addr:04X}")
        return r[0] | r[1] << 16

    def write(self, addr: int, value: int, b32: bool = False) -> None:
        self.ack(w.OP_SET16, [addr, value & 0xFFFF])
        if b32:
            self.ack(w.OP_SET16, [addr + 1, (value >> 16) & 0xFFFF])


def var_arg(s: str):
    try:
        return dl.var(s)
    except ValueError as e:
        raise argparse.ArgumentTypeError(str(e)) from None


def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("port")
    ap.add_argument("out", help="JSON output (keep in hardware/vendor/ or the scratch area)")
    ap.add_argument("--vars", nargs="+", type=var_arg, default=[dl.var("ATIME")])
    ap.add_argument("--points", type=int, default=200)
    ap.add_argument("--skip", type=int, default=1, help="a sample every SKIP loop periods (1..)")
    ap.add_argument("--source", choices=dl.SOURCES, default="position")
    ap.add_argument("--buffer", type=lambda s: int(s, 0), default=dl.DEFAULT_BUFFER)
    ap.add_argument("--fast", action="store_true", help="switch RS-232 to 115200 first (SCIBR, RAM only)")
    ap.add_argument("--stop", action="store_true", help="only stop a running logger")
    ap.add_argument("--yes", action="store_true", help="write the drive's RAM (otherwise reads only)")
    a = ap.parse_args(argv)

    log: list = []
    port, d0 = w.connect(a.port, log, fast=a.fast)
    m = SerialMemory(port)
    m.axis, m.host = d0.axis, d0.host
    rec: dict = {"time": time.strftime("%Y-%m-%dT%H:%M:%S")}
    try:
        fw = m.version() or ""
        rec["firmware"] = fw
        if not any(f in fw for f in ("510", "511", "514", "515")):
            raise SystemExit(f"firmware {fw!r}: the addresses here are F510-F515's; refusing")
        ptr, pvt_b, pvt_n = m.read(dl.LOG_PTR), m.read(dl.PVTBUFBEGIN), m.read(dl.PVTBUFLEN)
        rec.update(log_ptr_before=ptr, pvt_begin=pvt_b, pvt_len=pvt_n, camstart=m.read(dl.CAMSTART))
        print(f"LOG_PTR 0x{ptr:04X}; PVT buffer 0x{pvt_b:04X} x {pvt_n} points; CAMSTART 0x{rec['camstart']:04X}")
        if a.stop:
            if a.yes:
                m.write(dl.LOG_PTR, 0)
                print(f"LOG_PTR now 0x{m.read(dl.LOG_PTR):04X}")
            return 0

        p = dl.plan(a.vars, a.points, a.skip, a.source, a.buffer)
        print(f"plan: {p.points} points x {p.nwords} words at 0x{p.buffer:04X}-0x{p.end - 1:04X}, "
              f"source {p.source} ({a.source} loop), skip {p.skip}, {p.seconds():.3f} s at {p.rate_hz / 1000:g} kHz")
        print("header", " ".join(f"{x:04X}" for x in p.header))
        rec.update(buffer=p.buffer, points=p.points, skip=p.skip, source=p.source, header=p.header,
                   vars=[list(v) for v in p.vars])
        why = dl.problems(p, pvt_b, pvt_n, ptr)
        if why:
            raise SystemExit("refusing: " + "; ".join(why))
        if not a.yes:
            print("reads only (no --yes): nothing written")
            return 0

        lg = dl.DriveLogger(m, p)
        lg.setup()
        lg.start()
        try:
            rec["log_ptr_running"] = m.read(dl.LOG_PTR)
            left = lg.wait()
            rec["log_ptr_after"] = m.read(dl.LOG_PTR)
            if left:
                print(f"timed out with {left} points to go: stopping", file=sys.stderr)
        finally:
            lg.stop()  # as EasyMotion's EndRecord: always, finished or not
        rec["countdown"] = [[round(tt - lg.started_at, 3), n] for tt, n in lg.log]
        data = lg.read()
        rec.update(done=data.pop("points"), data=data)
        print(f"{rec['done']} points read; LOG_PTR 0x{rec['log_ptr_running']:04X} while running, "
              f"0x{rec['log_ptr_after']:04X} at the end")
        if "ATIME" in data and rec["done"] > 1:
            dt = [b - c for b, c in zip(data["ATIME"][1:], data["ATIME"])]
            print(f"ATIME steps: min {min(dt)} max {max(dt)}, {sum(dt)} ms over {len(dt) + 1} points "
                  f"(expected about {p.seconds() * 1000:.1f} ms)")
        return 0
    finally:
        rec["traffic"] = log[-400:]
        with open(a.out, "w") as f:
            json.dump(rec, f, indent=1)
        port.close()


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))

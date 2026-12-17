#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Reads a Technosoft iPOS drive's identity, EEPROM setup table and (optionally) its whole
EEPROM over the RS-232 port, using only the read requests EasyMotion Studio II itself sends
(decoded from a captured session). It never writes, starts, stops or resets anything; the one
exception is --fast, which raises the RS-232 speed with SCIBR (RAM only: the drive is back at its
setup table's rate, 9600 unless set otherwise, after the next power-up).

    tools/tml_serial_read.py /dev/ttyUSB0 out.json            # identity + setup table
    tools/tml_serial_read.py /dev/ttyUSB0 out.json --fast     # the same, switching to 115200 first
    tools/tml_serial_read.py /dev/ttyUSB0 out.json --full     # also EEPROM 0x4000-0x7FFF
    tools/tml_serial_read.py /dev/ttyUSB0 out.json --range 0x7000 0x7FFF

Wiring: J8 on the BX-CAT (1 TX, 2 GND, 3 RX, 4 GND) through a true RS-232 adapter, drive
logic powered, motor power optional. Stop EasyMotion first: only one program can use the port.
Keep the output in hardware/vendor/ (git-ignored): it holds the drive's serial number.

Protocol (Technosoft binary over RS-232):
  frame   = [n][dest axis 2B][opcode 2B][data (n-4) B][sum of the previous bytes mod 256]
  axis    = id << 4; the host sends from the drive's axis | 1, as EasyMotion does
  ack     = the drive answers every frame with 'O' (0x4F), then any reply frame
  reads   = B004/B005 RAM 16/32-bit, B008/B009 EEPROM 16/32-bit, data [sender][address];
            replies B404/B405, data [drive axis][address][word(s), address first]
  version = DA01, data [sender]; reply DA01 with the firmware ID in ASCII
  probe   = B000 to axis 0 with data [0001][0000]; the reply's first word is the drive's axis
  SCIBR   = 0820, data [code]: code 0-4 = 9600, 19200, 38400, 56000, 115200 baud (TML manual).
            The power-up rate comes from the setup table (9600 if none); the drive does not
            detect the host's rate, so the host scans for it.
"""
from __future__ import annotations

import argparse
import datetime
import json
import os
import select
import sys
import termios
import time
import tty

# Scan order: the two rates drives are found at first. 56000 (SCIBR code 3) has no termios speed.
BAUDS = [115200, 9600, 38400, 19200]
SCIBR_CODES = {9600: 0, 19200: 1, 38400: 2, 115200: 4}
OP_SCIBR = 0x0820
ACK = 0x4F
SYNC_REPLY = 0x0D
ID_BLOCK = (0x7FBF, 0x7FFD)  # product ID + firmware ID (ASCII, one char per word), serial no
SETUP_PTR = 0x7FFF  # EEPROM word holding the setup table's start
# RAM words EasyMotion reads while identifying a drive (status and serial-number words).
RAM_WORDS = (0x08FC, 0xAF0E, 0xAF0F)

OP_READ_RAM16, OP_READ_RAM32 = 0xB004, 0xB005
OP_READ_EE16, OP_READ_EE32 = 0xB008, 0xB009
OP_PROBE, OP_VERSION = 0xB000, 0xDA01
READ_OPS = {OP_READ_RAM16, OP_READ_RAM32, OP_READ_EE16, OP_READ_EE32, OP_PROBE, OP_VERSION}


def frame(axis: int, op: int, words: list[int]) -> bytes:
    body = axis.to_bytes(2, "big") + op.to_bytes(2, "big") + b"".join(w.to_bytes(2, "big") for w in words)
    msg = bytes([len(body)]) + body
    return msg + bytes([sum(msg) & 0xFF])


class Port:
    def __init__(self, path: str, log: list):
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(self.fd)
        self.log = log
        self.baud = 0

    def set_baud(self, baud: int) -> None:
        a = termios.tcgetattr(self.fd)
        speed = getattr(termios, f"B{baud}")
        a[4] = a[5] = speed
        a[2] = (a[2] & ~(termios.PARENB | termios.CSIZE)) | termios.CS8 | termios.CSTOPB | termios.CLOCAL | termios.CREAD
        a[2] &= ~getattr(termios, "CRTSCTS", 0)
        termios.tcsetattr(self.fd, termios.TCSANOW, a)
        self.baud = baud
        time.sleep(0.02)
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    def write(self, b: bytes) -> None:
        self.log.append(("TX", b.hex()))
        os.write(self.fd, b)
        termios.tcdrain(self.fd)

    def read(self, n: int, timeout: float) -> bytes:
        out = b""
        end = time.monotonic() + timeout
        while len(out) < n:
            left = end - time.monotonic()
            if left <= 0:
                break
            r, _, _ = select.select([self.fd], [], [], left)
            if r:
                out += os.read(self.fd, n - len(out))
        if out:
            self.log.append(("RX", out.hex()))
        return out

    def close(self) -> None:
        os.close(self.fd)


class Drive:
    def __init__(self, port: Port, timeout: float = 0.3):
        self.p = port
        self.timeout = timeout
        self.axis = 0
        self.host = 0x0001

    def sync(self, bauds: list[int]) -> int | None:
        """Finds the drive's baud rate the way EasyMotion does: send sync bytes until the drive
        answers 0x0D."""
        for baud in bauds:
            self.p.set_baud(baud)
            for _ in range(16):
                for b in (b"\x0d", b"\xff"):
                    self.p.write(b)
                    if SYNC_REPLY in self.p.read(1, 0.05):
                        self.p.read(16, 0.05)  # drain a second echo
                        return baud
        return None

    def set_baud(self, baud: int) -> bool:
        """Switches the drive's and the port's RS-232 speed with SCIBR (RAM only, lost at
        power-off) and checks the link at the new rate. If the drive does not answer there,
        goes back to the old rate. Needs probe() first (the axis)."""
        old = self.p.baud
        if baud == old:
            return True
        self.p.write(frame(self.axis, OP_SCIBR, [SCIBR_CODES[baud]]))
        self.p.read(1, self.timeout)  # the ack, if the drive sends it before switching
        time.sleep(0.05)
        if self.sync([baud]) == baud and self.probe() is not None:
            return True
        if self.sync([old]) != old or self.probe() is None:  # the drive did not switch: back to the old rate
            raise IOError(f"lost the drive after SCIBR: no answer at {baud} or {old} baud")
        return False

    def request(self, axis: int, op: int, words: list[int], reply: bool = True, tries: int = 3) -> bytes | None:
        assert op in READ_OPS, "this tool only sends read requests"
        for _ in range(tries):
            self.p.write(frame(axis, op, words))
            if self.p.read(1, self.timeout) != bytes([ACK]):
                continue
            if not reply:
                return b""
            n = self.p.read(1, self.timeout)
            if not n:
                continue
            rest = self.p.read(n[0] + 1, self.timeout)
            msg = n + rest
            if len(rest) == n[0] + 1 and sum(msg[:-1]) & 0xFF == msg[-1]:
                return msg
            time.sleep(0.05)
            self.p.read(64, 0.05)  # resync after a bad frame
        return None

    def probe(self) -> int | None:
        r = self.request(0x0000, OP_PROBE, [0x0001, 0x0000])
        if r is None or r[3:5] != b"\xb4\x04":
            return None
        self.axis = int.from_bytes(r[5:7], "big")
        self.host = self.axis | 1
        return self.axis

    def version(self) -> str | None:
        r = self.request(self.axis, OP_VERSION, [self.host])
        return None if r is None else r[5:-1].decode("ascii", "replace")

    def _read(self, op: int, addr: int) -> list[int] | None:
        r = self.request(self.axis, op, [self.host, addr])
        if r is None or int.from_bytes(r[7:9], "big") != addr:
            return None
        return [int.from_bytes(r[i : i + 2], "big") for i in range(9, len(r) - 1, 2)]

    def ram16(self, addr: int) -> int | None:
        w = self._read(OP_READ_RAM16, addr)
        return w[0] if w else None

    def ee16(self, addr: int) -> int | None:
        w = self._read(OP_READ_EE16, addr)
        return w[0] if w else None

    def ee_range(self, lo: int, hi: int, progress: bool = False) -> dict[int, int | None]:
        """EEPROM words lo..hi inclusive, two per request (the last one alone if needed)."""
        out: dict[int, int | None] = {}
        a = lo
        while a <= hi:
            if a < hi:
                w = self._read(OP_READ_EE32, a)
                out[a], out[a + 1] = (w[0], w[1]) if w and len(w) == 2 else (None, None)
                a += 2
            else:
                out[a] = self.ee16(a)
                a += 1
            if progress and (a - lo) % 256 < 2:
                print(f"\r  0x{a:04X} / 0x{hi:04X}", end="", file=sys.stderr, flush=True)
        if progress:
            print(file=sys.stderr)
        return out


def ascii_words(ws: list[int | None]) -> str:
    return "".join(chr(w) if w is not None and 32 <= w < 127 else "." for w in ws)


def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("out", help="JSON file to write")
    ap.add_argument("--baud", type=int, choices=sorted(SCIBR_CODES), help="skip the baud scan")
    ap.add_argument("--fast", action="store_true", help="switch the link to 115200 first (SCIBR, RAM only)")
    ap.add_argument("--full", action="store_true", help="also read EEPROM 0x4000-0x7FFF")
    ap.add_argument("--range", nargs=2, metavar=("LO", "HI"), type=lambda s: int(s, 0), help="also read these EEPROM words")
    a = ap.parse_args(argv[1:])

    log: list = []
    port = Port(a.port, log)
    d = Drive(port)
    res: dict = {"port": a.port, "time": datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds")}
    try:
        baud = d.sync([a.baud] if a.baud else BAUDS)
        if baud is None:
            print("no sync reply from the drive at any baud rate: check wiring, adapter and power", file=sys.stderr)
            return 1
        res["baud"] = baud
        print(f"synced at {baud} baud")
        axis = d.probe()
        if axis is None:
            print("synced, but the drive did not answer the axis probe", file=sys.stderr)
            return 1
        res["axis_field"] = f"0x{axis:04X}"
        print(f"axis id {axis >> 4} (0x{axis:04X})")
        if a.fast and baud != 115200:
            ok = d.set_baud(115200)
            res["baud"] = port.baud
            print("switched to 115200 baud until the next power-up" if ok else f"115200 failed: staying at {port.baud} baud")
        res["firmware"] = d.version()
        print(f"firmware {res['firmware']}")
        res["ram"] = {f"0x{x:04X}": d.ram16(x) for x in RAM_WORDS}

        ident = d.ee_range(*ID_BLOCK)
        res["id_block"] = {f"0x{k:04X}": v for k, v in ident.items()}
        ids = ascii_words([ident[k] for k in range(0x7FBF, 0x7FCF)])
        res["id_ascii"] = ids
        print(f"ID block: {ids!r}")

        ptr = d.ee16(SETUP_PTR)
        res["setup_ptr"] = None if ptr is None else f"0x{ptr:04X}"
        print(f"setup table pointer: {res['setup_ptr']}")
        if ptr and 0x4000 <= ptr < ID_BLOCK[0]:
            table = d.ee_range(ptr, ID_BLOCK[0] - 1, progress=True)
            res["setup_table"] = {f"0x{k:04X}": v for k, v in table.items()}
            bad = sum(v is None for v in table.values())
            print(f"setup table: {len(table)} words from 0x{ptr:04X}" + (f", {bad} unread" if bad else ""))
        else:
            print("no setup table pointer in range: skipping the table")

        lo_hi = (0x4000, 0x7FFF) if a.full else tuple(a.range) if a.range else None
        if lo_hi:
            ee = d.ee_range(*lo_hi, progress=True)
            res["eeprom"] = {f"0x{k:04X}": v for k, v in ee.items()}
            print(f"EEPROM 0x{lo_hi[0]:04X}-0x{lo_hi[1]:04X}: {sum(v is not None for v in ee.values())} words read")
    finally:
        res["traffic"] = log
        port.close()
        with open(a.out, "w") as f:
            json.dump(res, f, indent=1)
        print(f"wrote {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))

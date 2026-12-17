#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Writes a Technosoft iPOS drive's EEPROM over RS-232, with the same requests EasyMotion
Studio II sends (decoded from a captured session), and verifies every word by reading it back.
Back up the drive first (tools/tml_serial_read.py --full): every command here needs a backup
and refuses to write anything that is not checked against it.

    # 1. check the write path on one unused EEPROM word (written, read back, restored)
    tools/tml_eeprom_write.py /dev/ttyUSB0 pointer-test backup.json
    # 2. write a setup table (default: the backup's own, a round trip), optionally with 16-bit
    #    entries changed (RAM address = value; the checksum is recomputed), then power-cycle
    tools/tml_eeprom_write.py /dev/ttyUSB0 write-setup backup.json [--table new.json] [--set 0x02C5=17] --yes
    # 3. after the power cycle: compare the drive with that table and check the RAM values
    tools/tml_eeprom_write.py /dev/ttyUSB0 verify backup.json [--table new.json] [--set 0x02C5=17]

Setup table (F514/F515 format, checked on two drives): at the address in EEPROM word 0x7FFF,
  [0x649C][?][n16][n32][ngui] then n16 words of (address, value), n32 words of
  (address, low, high), ngui words of EasyMotion-side data, then a checksum word equal to the
  16-bit sum of all words before it.
Writes: 9004 <ptr var> <addr> sets the EEPROM pointer (RAM 0x032B, as EasyMotion does), then
  9029 <ptr var> <lo> <hi> writes two words and 9028 <ptr var> <w> one, each advancing it.
  Before writing, EasyMotion sends 0001, 0410, 0002, 9500, 9600 (stops the TML program and
  turns the axis off); so does this tool.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import tml_serial_read as t  # noqa: E402

PTR_VAR = 0x032B
SETUP_PTR = 0x7FFF
MAGIC = 0x649C
OP_SET16 = 0x9004
OP_EE_WRITE16, OP_EE_WRITE32 = 0x9028, 0x9029
PREPARE = (0x0001, 0x0410, 0x0002, 0x9500, 0x9600)  # what EasyMotion sends before an EEPROM write
# The firmware rewrites EEPROM 0x7FBB-0x7FBE at boot (a table running into it lost its last
# three words, checksum included, at the next power cycle), so a setup table must end below it.
TABLE_LIMIT = 0x7FBB
TEST_WORD = 0x7000  # unused (0xFFFF) on the drives read so far; checked against the backup


def table_words(words: dict[int, int], start: int) -> list[int]:
    """The setup table at `start` (header through checksum), checked."""
    h = [words[start + i] for i in range(5)]
    if h[0] != MAGIC:
        raise ValueError(f"no setup table at 0x{start:04X} (0x{h[0]:04X})")
    n = 5 + h[2] + h[3] + h[4]
    tab = [words[start + i] for i in range(n + 1)]
    if sum(tab[:-1]) & 0xFFFF != tab[-1]:
        raise ValueError(f"setup table at 0x{start:04X}: checksum 0x{tab[-1]:04X}, sum 0x{sum(tab[:-1]) & 0xFFFF:04X}")
    return tab


def set_entries(tab: list[int], edits: list[str]) -> list[int]:
    """Changes 16-bit setup entries ("0x02C5=17": RAM address = value) and the checksum."""
    tab = list(tab)
    n16 = tab[2]
    for e in edits:
        addr, value = (int(x, 0) for x in e.split("="))
        if not 0 <= value <= 0xFFFF and not -0x8000 <= value < 0:
            raise SystemExit(f"{e}: not a 16-bit value")
        hits = [i for i in range(5, 5 + n16, 2) if tab[i] == addr]
        if len(hits) != 1:
            raise SystemExit(f"{e}: RAM 0x{addr:04X} is not a 16-bit entry of this setup")
        print(f"  RAM 0x{addr:04X}: {tab[hits[0] + 1]} -> {value & 0xFFFF}")
        tab[hits[0] + 1] = value & 0xFFFF
    tab[-1] = sum(tab[:-1]) & 0xFFFF
    return tab


def load_words(path: str) -> dict[int, int]:
    doc = json.loads(Path(path).read_text())
    out = {}
    for key in ("eeprom", "setup_table", "id_block"):
        for k, v in (doc.get(key) or {}).items():
            if v is not None:
                out[int(k, 16)] = v
    return out


class Writer(t.Drive):
    def ack(self, op: int, words: list[int]) -> None:
        for _ in range(3):
            self.p.write(t.frame(self.axis, op, words))
            if self.p.read(1, self.timeout) == bytes([t.ACK]):
                return
            time.sleep(0.05)
            self.p.read(64, 0.05)
        raise IOError(f"no ack for 0x{op:04X} {[hex(w) for w in words]}")

    def ram16_or_die(self, addr: int) -> int:
        v = self.ram16(addr)
        if v is None:
            raise IOError(f"cannot read RAM 0x{addr:04X}")
        return v

    def prepare(self) -> None:
        for op in PREPARE:
            self.ack(op, [])

    def set_pointer(self, addr: int) -> None:
        self.ack(OP_SET16, [PTR_VAR, addr])
        if self.ram16_or_die(PTR_VAR) != addr:
            raise IOError(f"EEPROM pointer 0x{PTR_VAR:04X} did not take 0x{addr:04X}")

    def write_words(self, start: int, words: list[int], progress: bool = True) -> None:
        self.set_pointer(start)
        a, i = start, 0
        while i < len(words):
            if i + 1 < len(words):
                self.ack(OP_EE_WRITE32, [PTR_VAR, words[i], words[i + 1]])
                a, i = a + 2, i + 2
            else:
                self.ack(OP_EE_WRITE16, [PTR_VAR, words[i]])
                a, i = a + 1, i + 1
            ptr = self.ram16_or_die(PTR_VAR)
            if ptr != a:
                raise IOError(f"EEPROM pointer is 0x{ptr:04X} after writing up to 0x{a - 1:04X}")
            if progress and i % 64 < 2:
                print(f"\r  0x{a:04X} / 0x{start + len(words):04X}", end="", file=sys.stderr, flush=True)
        if progress:
            print(file=sys.stderr)

    def compare(self, start: int, words: list[int]) -> list[int]:
        got = self.ee_range(start, start + len(words) - 1)
        return [start + i for i, w in enumerate(words) if got.get(start + i) != w]


def connect(port_path: str, log: list, fast: bool = False) -> tuple[t.Port, Writer]:
    port = t.Port(port_path, log)
    d = Writer(port)
    baud = d.sync(t.BAUDS)
    if baud is not None and d.probe() is not None and fast and baud != 115200:
        baud = 115200 if d.set_baud(115200) else port.baud
    if baud is None or d.probe() is None:
        port.close()
        raise IOError("no answer from the drive")
    print(f"drive at {baud} baud, axis {d.axis >> 4}, firmware {d.version()}")
    return port, d


def check_identity(d: Writer, backup: dict[int, int]) -> None:
    ident = d.ee_range(0x7FE5, 0x7FE7)  # serial number
    if any(ident[a] != backup.get(a) for a in ident):
        raise SystemExit("this drive's serial number does not match the backup: refusing")


def cmd_pointer_test(d: Writer, backup: dict[int, int]) -> int:
    if backup.get(TEST_WORD) != 0xFFFF or d.ee16(TEST_WORD) != 0xFFFF:
        raise SystemExit(f"0x{TEST_WORD:04X} is not unused on this drive: pick another test word")
    before = d.ram16_or_die(PTR_VAR)
    print(f"RAM 0x{PTR_VAR:04X} = 0x{before:04X} before; writing 0x5A5A to EEPROM 0x{TEST_WORD:04X}")
    d.prepare()
    d.write_words(TEST_WORD, [0x5A5A], progress=False)
    got = d.ee16(TEST_WORD)
    print(f"EEPROM 0x{TEST_WORD:04X} reads 0x{got:04X}; pointer advanced to 0x{d.ram16_or_die(PTR_VAR):04X}")
    d.write_words(TEST_WORD, [0xFFFF], progress=False)
    restored = d.ee16(TEST_WORD)
    print(f"restored: 0x{TEST_WORD:04X} reads 0x{restored:04X}")
    ok = got == 0x5A5A and restored == 0xFFFF
    print("write path OK" if ok else "write path NOT as expected: run tml_serial_read.py --full and compare with the backup")
    return 0 if ok else 1


def cmd_write_setup(d: Writer, backup: dict[int, int], table_path: str | None, edits: list[str], yes: bool) -> int:
    start = backup[SETUP_PTR]
    tab = table_words(backup, start)
    if table_path:
        new = load_words(table_path)
        nstart = new.get(SETUP_PTR, start)
        if nstart != start:
            raise SystemExit("moving the setup table is not supported")
        tab = table_words(new, start)
    if edits:
        tab = set_entries(tab, edits)
    live_ptr = d.ee16(SETUP_PTR)
    if live_ptr != start:
        raise SystemExit(f"drive's setup pointer is 0x{live_ptr:04X}, the backup's 0x{start:04X}: refusing")
    end = start + len(tab) - 1
    if end >= TABLE_LIMIT:
        raise SystemExit(f"table would end at 0x{end:04X}: the firmware rewrites 0x{TABLE_LIMIT:04X} and up at boot")
    diff = d.compare(start, tab)
    print(f"setup table 0x{start:04X}-0x{end:04X} ({len(tab)} words); {len(diff)} differ from the drive now")
    if not yes:
        print("dry run: add --yes to write")
        return 0
    d.prepare()
    d.write_words(start, tab)
    bad = d.compare(start, tab)
    if bad:
        print(f"{len(bad)} words did not verify: {[hex(a) for a in bad[:10]]}", file=sys.stderr)
        return 1
    print("written and verified; power-cycle the drive, then run 'verify'")
    return 0


def cmd_verify(d: Writer, backup: dict[int, int], table_path: str | None, edits: list[str]) -> int:
    start = backup[SETUP_PTR]
    tab = table_words(load_words(table_path) if table_path else backup, start)
    if edits:
        tab = set_entries(tab, edits)
    bad = d.compare(start, tab)
    ptr = d.ee16(SETUP_PTR)
    print(f"setup pointer 0x{ptr:04X}; table {'matches' if not bad else f'differs in {len(bad)} words'}")
    # every 16-bit entry should be in RAM after the boot (a few the firmware updates itself)
    wrong = []
    for i in range(5, 5 + tab[2], 2):
        v = d.ram16(tab[i])
        if v != tab[i + 1]:
            wrong.append(f"0x{tab[i]:04X}: setup {tab[i + 1]}, RAM {v}")
    print(f"16-bit entries in RAM: {tab[2] // 2 - len(wrong)} of {tab[2] // 2} match the table")
    for w in wrong:
        print(f"  {w}")
    mer = d.ram16(0x08FC)
    print(f"MER (error register) 0x{mer:04X}" + ("" if not mer else ": bit 2 = invalid setup data" if mer & 4 else ""))
    return 0 if not bad and ptr == start and not mer else 1


def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("command", choices=["pointer-test", "write-setup", "verify"])
    ap.add_argument("backup", help="JSON from tml_serial_read.py --full")
    ap.add_argument("--table", help="JSON with the setup table to write (default: the backup's)")
    ap.add_argument("--set", action="append", default=[], metavar="RAMADDR=VALUE",
                    help="change a 16-bit setup entry (repeatable)")
    ap.add_argument("--yes", action="store_true", help="really write")
    ap.add_argument("--fast", action="store_true", help="switch the link to 115200 first (SCIBR, RAM only)")
    a = ap.parse_args(argv[1:])
    backup = load_words(a.backup)
    if SETUP_PTR not in backup:
        raise SystemExit("backup has no EEPROM 0x7FFF: use a --full backup")
    log: list = []
    port, d = connect(a.port, log, a.fast)
    try:
        check_identity(d, backup)
        if a.command == "pointer-test":
            return cmd_pointer_test(d, backup)
        if a.command == "write-setup":
            return cmd_write_setup(d, backup, a.table, a.set, a.yes)
        return cmd_verify(d, backup, a.table, a.set)
    finally:
        port.close()
        Path(a.backup).with_suffix(f".{a.command}.log.json").write_text(json.dumps(log))


if __name__ == "__main__":
    sys.exit(main(sys.argv))

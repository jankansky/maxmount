#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Builds a changed Technosoft iPOS setup table (offline: no drive needed), for
tools/tml_eeprom_write.py write-setup --table. Changes or adds 16-bit entries (RAM address =
value) and 32-bit entries (address = value, or a float32 given as 0x........ bits), keeps
everything else, and recomputes the checksum. The result is checked against the firmware's
boot-time rewrite limit (tml_eeprom_write.TABLE_LIMIT).

    tools/setup_table_edit.py base.json out.json --set16 0x0267=20405 --set32 0xBF00=0xBFD05ACD ...
    tools/setup_table_edit.py base.json --show            # list the entries

Table format (tml_eeprom_write.py): at the address in EEPROM word 0x7FFF,
  [0x649C][?][n16][n32][ngui], n16 words of (address, value), n32 words of (address, low,
  high), ngui words of EasyMotion-side data, then a checksum (16-bit sum of all words before).
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import tml_eeprom_write as w  # noqa: E402


def parse(tab: list[int]) -> tuple[list[int], dict[int, int], dict[int, int], list[int]]:
    """(header, 16-bit entries, 32-bit entries, gui words) of a checked table."""
    head = tab[:5]
    n16, n32, ngui = head[2], head[3], head[4]
    if n16 % 2 or n32 % 3:
        raise ValueError(f"odd section sizes n16 {n16}, n32 {n32}")
    e16: dict[int, int] = {}
    for i in range(5, 5 + n16, 2):
        e16[tab[i]] = tab[i + 1]
    e32: dict[int, int] = {}
    for i in range(5 + n16, 5 + n16 + n32, 3):
        e32[tab[i]] = tab[i + 1] | tab[i + 2] << 16
    gui = tab[5 + n16 + n32:5 + n16 + n32 + ngui]
    if len(e16) * 2 != n16 or len(e32) * 3 != n32:
        raise ValueError("duplicate addresses in the table")
    return head, e16, e32, gui


def build(head: list[int], e16: dict[int, int], e32: dict[int, int], gui: list[int]) -> list[int]:
    """Entries kept in their original order; new ones appended to their section."""
    tab = [head[0], head[1], 2 * len(e16), 3 * len(e32), len(gui)]
    for a, v in e16.items():
        tab += [a, v & 0xFFFF]
    for a, v in e32.items():
        tab += [a, v & 0xFFFF, (v >> 16) & 0xFFFF]
    tab += gui
    tab.append(sum(tab) & 0xFFFF)
    return tab


def edit(tab: list[int], set16: dict[int, int], set32: dict[int, int]) -> tuple[list[int], list[str]]:
    head, e16, e32, gui = parse(tab)
    log = []
    for a, v in set16.items():
        if not -0x8000 <= v <= 0xFFFF:
            raise ValueError(f"0x{a:04X}={v}: not a 16-bit value")
        old = e16.get(a)
        log.append(f"16-bit 0x{a:04X}: {'(new)' if old is None else old} -> {v & 0xFFFF}")
        e16[a] = v & 0xFFFF
    for a, v in set32.items():
        if not 0 <= v <= 0xFFFFFFFF:
            raise ValueError(f"0x{a:04X}={v}: not a 32-bit value")
        old = e32.get(a)
        log.append(f"32-bit 0x{a:04X}: {'(new)' if old is None else f'0x{old:08X}'} -> 0x{v:08X}")
        e32[a] = v
    return build(head, e16, e32, gui), log


def _pairs(items: list[str]) -> dict[int, int]:
    out = {}
    for s in items or []:
        a, v = s.split("=")
        out[int(a, 0)] = int(v, 0)
    return out


def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("base", help="backup or setup-table JSON (tml_serial_read / this tool)")
    ap.add_argument("out", nargs="?", help="where to write the new table JSON")
    ap.add_argument("--set16", action="append", default=[], metavar="ADDR=VALUE")
    ap.add_argument("--set32", action="append", default=[], metavar="ADDR=VALUE")
    ap.add_argument("--show", action="store_true")
    a = ap.parse_args(argv)
    words = w.load_words(a.base)
    start = words[w.SETUP_PTR] if w.SETUP_PTR in words else int(json.loads(Path(a.base).read_text())["setup_ptr"], 0)
    tab = w.table_words(words, start)
    if a.show:
        head, e16, e32, gui = parse(tab)
        print(f"table 0x{start:04X}-0x{start + len(tab) - 1:04X}: {len(e16)} 16-bit, {len(e32)} 32-bit entries, {len(gui)} gui words")
        for k, v in e16.items():
            print(f"  0x{k:04X} = {v} (0x{v:04X})")
        for k, v in e32.items():
            print(f"  0x{k:04X} = 0x{v:08X}")
        return 0
    if not a.out:
        ap.error("out is required unless --show")
    new, log = edit(tab, _pairs(a.set16), _pairs(a.set32))
    end = start + len(new) - 1
    if end >= w.TABLE_LIMIT:
        raise SystemExit(f"the table would end at 0x{end:04X}: the firmware rewrites 0x{w.TABLE_LIMIT:04X} and up at boot")
    w.table_words({start + i: x for i, x in enumerate(new)}, start)  # re-check
    print("\n".join(log))
    doc = {"setup_ptr": f"0x{start:04X}", "source": {"base": a.base, "edits": log},
           "eeprom": {f"0x{start + i:04X}": x for i, x in enumerate(new)} | {f"0x{w.SETUP_PTR:04X}": start}}
    Path(a.out).write_text(json.dumps(doc, indent=1))
    print(f"table 0x{start:04X}-0x{end:04X} ({len(new)} words, was {len(tab)}), checksum 0x{new[-1]:04X} -> {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))

#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Builds an EEPROM setup table for a second-hand iPOS4808 BX-CAT (firmware F6CBI, setup format
F515E) from an archived EasyMotion Studio CAN setup (iPOS4808 MY-CAN, F514I), without
EasyMotion: the table is the drive's own (its variable list, header and EasyMotion-side words)
with values chosen entry by entry, and a review file listing every entry and where its value
came from. Writing it is a separate step (tools/tml_eeprom_write.py --table).

    python3 hardware/easymotion/build_bxcat_setup.py BACKUP.json OLD_SETUP_DIR OUT.json

BACKUP.json: tools/tml_serial_read.py --full of the drive. OLD_SETUP_DIR: one of
hardware/easymotion/can-f514i/*. OUT.md is written beside OUT.json.

Value of each entry, in order:
  1. RULES below (registers, feedback, brake, motion-profile defaults ...), with the reason;
  2. the drive's own value for its hardware, calibration and firmware-specific entries (OEM);
  3. the old CAN setup's, when it has the address with a raw (hex) value: the same motor,
     load and loop timing (the F515K factory timing is the CAN setup's);
  4. the F515K factory value (hardware/easymotion/bx-cat-f515k/Parameters.xml);
  5. the drive's own.
EXTRA entries are appended to the 16-bit section. EasyMotion's own (GUI) words are left out: the
firmware does not need them (a drive booted cleanly from its own table without them), and the
table must end below 0x7FBB.
"""
from __future__ import annotations

import json
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
VARS = HERE.parent / "vendor" / "technosoft" / "F515K" / "FirmwareVars.xml"
FACTORY = HERE / "bx-cat-f515k" / "Parameters.xml"
ID_BLOCK = 0x7FBB  # the table must end below: the firmware rewrites 0x7FBB-0x7FBE at boot
SETUP_PTR = 0x7FFF

# The drive's own value: hardware scaling, calibration, I/O, units, and the firmware's own
# variables (the nine not in F515K among them).
OEM = {
    0x0253: "dead time: power stage", 0x0299: "temperature limit: power stage",
    0x029A: "over-voltage limit: power stage", 0x029B: "under-voltage limit: power stage",
    0x025D: "analog input scaling", 0x025C: "analog input scaling", 0x0249: "analog input calibration",
    0x086F: "analog input level", 0x0876: "analog input level", 0x090C: "input levels",
    0x090A: "input inversion", 0x090B: "output inversion", 0x095C: "speed estimator",
    0x0953: "speed estimator", 0x0999: "reference input calibration", 0x099A: "reference input calibration",
    0x0857: "UPGRADE: this firmware's 0x3FBB; F515K and the CAN setups also set bit 14, documented as reserved",
    0x0120: "not in F515K: this firmware's",
    # CoE unit display indices (pos/spd/acc notation and dimension, time), named in the F514 setups
    **{a: "CoE unit notation/dimension index (named in the F514 setups)" for a in (0x0380, 0x0381, 0x0396,
                                                                                0x0397, 0x0398, 0x0399, 0x039A, 0x039B)}, 0x09E9: "special I/O map", 0x09B6: "current scale",
    0x0948: "EtherCAT synchronization", 0x0823: "limit-switch inputs", 0x0802: "stepper only",
    0x084A: "stepper only", 0x088A: "software limits off", 0x088C: "software limits off",
    0x0928: "firmware table address", 0x0913: "firmware table address",
0x02FB: "flag the firmware updates",
    **{a: "CoE factor group: positions in counts (1/1), as mount-rt uses them" for a in range(0x0386, 0x0396, 2)},
    **{a: "I/O configuration: the drive's is the F515K factory one" for a in range(0x09CA, 0x09DA, 2)},
}

# address: (value, reason)
RULES = {
    # Register bits: EasyMotion manual, TML registers (technosoftmotion.com/ESM-um-html/tml_*.htm)
    0x0300: (0xA102, "SCR (CAN): brushless AC (PMSM), drive temperature sensor on, speed from position "
                     "difference, sin/cos position sensor. The drive's 0xC138 is a stepper with a quadrature encoder"),
    0x0912: (0x0700, "ACR (CAN): position, speed and torque control on; no analogue/digital external reference; "
                     "no automatic start after power on; ENABLE input does not run AXISON"),
    0x0201: (0x0102, "ASR (CAN): not in the register manual. CHECK"),
    0x0302: (0x6086, "OSR (CAN = F515K factory): PWM with dead-time, Vdc compensation and third harmonic; PMSM start "
                     "a/b voltage mode (moves the motor at the first enable); current offset detection with PWM. Bit 9 "
                     "BKCMD ('brake command', effect undocumented) clear, as in the CAN setup, whose brake used BRAKECFG"),
    0x0303: (0x00BB, "PCR (CAN = F515K factory): drive i2t, under/over-voltage, drive over-temperature, motor i2t and "
                     "over-current protections on; motor temperature (no sensor) off. The drive's 0x00B8 had motor i2t and over-current off"),
    0x0304: (0x001F, "ICR: TML interrupts for enable input, short-circuit, software protection, control and communication "
                     "errors (BX factory and the drive; the CAN setup lacked communication error). Only TML programs use them"),
    # a/b initial positioning (OSR) from the CAN setup, in drive units (1638.4 per A, as IMAXPROT 18673 = 11.4 A)
    0x089B: (0x1850, "MAX_CURRENT 3.80 A (CAN): a/b initial-positioning current"),
    0x0888: (0x0001, "REF_INC 0.61 A/s (CAN): a/b current ramp"),
    0x0896: (3500, "TIME_LIMIT 3500 ms (CAN): a/b initial positioning"),
    0x08A4: (5, "START_POS (CAN): a/b initial positioning"),
    0x0808: (2, "FINAL_POS (CAN): a/b initial positioning"),
    0x0801: (11840, "ENCRES: encoder lines (No_encoder_lines 11840; MECRESL 47360 = 4 x 11840). CHECK"),
    0x084C: (11840, "ENCRESLONG: as ENCRES. CHECK"),
    # Holding brake as the CAN setup had it: EasyMotion's MotorBrake_output 0 (OUT0), polarity
    # 0, giving BRAKECFG 0x1601 (the factory 0x1600 is the same with the brake off). BRAKECFG's
    # bits are not documented; this is the value EasyMotion wrote for exactly this choice.
    0x0286: (0x1601, "BRAKECFG (CAN): brake on, output OUT0, polarity 0"),
    # The delays: EasyMotion shows them in ms (MotorBrake_applytime / _releasetime) and the CAN
    # setup had 0; 0 lets the power stage switch off before the brake has engaged. Units are
    # not documented: CHECK on the drive (time 0x2102 against the statusword).
    0x09F9: (100, "BRAKEAPPLYDELAY 100 (ms?): keep holding torque until the brake has engaged. CHECK units"),
    0x09FA: (100, "BRAKERELEASEDELAY 100 (ms?): wait for the brake to open before motion. CHECK units"),
    0x0246: (0x0005, "AD2OFF: F515K factory (the drive's 0x7FF8 is the previous owner's)"),
    0x02A2: (0x00010000, "CACC: F515K factory (TML profiles only; mount-rt uses CSP)"),
    0x02A0: (0x00640000, "CSPD: F515K factory (TML profiles only; the CAN setup had the maximum)"),
    0x07F0: (0x08001000, "QUAL_ACT: F515K factory = CAN"),
    0x07F2: (0x122AFFFF, "QUAL_AQ1: F515K factory (input qualification of the BX-CAT)"),
    0x07F4: (0x000230B3, "QUAL_AQ2: F515K factory = CAN"),
}

# Appended to the 16-bit section (F514 setups carry them, the F515E format does not): the
# sin/cos interpolation and the input calibration at its factory value (the CAN setup's was the
# old drive's own; run the calibration on this drive).
EXTRA = [
    (0x08CC, 8, "SINCOS_FRACT from the CAN setup (interpolation). Not in the F515E format: CHECK it takes effect"),
    (0xAF12, 0x7FF0, "SINOFFSET: F515K factory; calibrate on this drive"),
    (0xAF13, 0x7FF0, "COSOFFSET: F515K factory; calibrate on this drive"),
    (0xAF14, 0xFFFF, "SINGAIN: F515K factory; calibrate on this drive"),
    (0xAF15, 0xFFFF, "COSGAIN: F515K factory; calibrate on this drive"),
    (0xAF16, 0x0000, "SINEPS: F515K factory"),
    (0xAF17, 0x7FFF, "COSEPS: F515K factory"),
]


def names() -> dict[int, str]:
    out: dict[int, list[str]] = {}
    for m in re.finditer(r'name="([^"]+)" Type="\w+" Address="0x([0-9A-Fa-f]+)"', VARS.read_text()):
        out.setdefault(int(m.group(2), 16), []).append(m.group(1))
    return {a: "/".join(n) for a, n in out.items()}


def factory() -> dict[int, int]:
    out = {}
    for m in re.finditer(r'Address="0x([0-9A-Fa-f]+)" Value="[^"]*" HexValue="0x([0-9A-Fa-f]+)"', FACTORY.read_text()):
        out.setdefault(int(m.group(1), 16), int(m.group(2), 16))
    return out


def old_setup(d: Path) -> dict[int, tuple[str, int]]:
    out = {}
    for line in (d / "parameters.cfg").read_text(encoding="latin-1").splitlines():
        f = line.split("\t")
        if len(f) < 3:
            continue
        rest = "\t".join(f[2:])
        a = re.search(r"@0x([0-9A-Fa-f]+)", rest)
        v = re.search(r"=[^\t(]+\((0x[0-9A-Fa-f]+)\)", rest)
        if a and v:
            out.setdefault(int(a.group(1), 16), (f[1], int(v.group(1), 16)))
    return out


def main(argv: list[str]) -> int:
    if len(argv) != 4:
        print(__doc__)
        return 2
    doc = json.loads(Path(argv[1]).read_text())
    e = {int(k, 16): v for k, v in doc["eeprom"].items()}
    start = e[SETUP_PTR]
    h = [e[start + i] for i in range(5)]
    n16, n32, ngui = h[2], h[3], h[4]
    gui: list[int] = []  # EasyMotion's GUI words are dropped (see above)
    ngui = 0
    nm, fac, can = names(), factory(), old_setup(Path(argv[2]))

    rows = []  # (addr, bits, oem, new, source, note)

    def choose(a: int, oem: int, bits: int) -> tuple[int, str, str]:
        if a in RULES:
            return RULES[a][0], "rule", RULES[a][1]
        if a in OEM:
            return oem, "drive", OEM[a]
        if a in can:
            return can[a][1], "CAN", can[a][0]
        if a in fac:
            return fac[a], "factory", ""
        return oem, "drive", "no other source"

    w16, w32 = [], []
    for i in range(start + 5, start + 5 + n16, 2):
        a, oem = e[i], e[i + 1]
        v, src, note = choose(a, oem, 16)
        rows.append((a, 16, oem, v, src, note))
        w16 += [a, v & 0xFFFF]
    for i in range(start + 5 + n16, start + 5 + n16 + n32, 3):
        a, oem = e[i], e[i + 1] | e[i + 2] << 16
        v, src, note = choose(a, oem, 32)
        rows.append((a, 32, oem, v, src, note))
        w32 += [a, v & 0xFFFF, (v >> 16) & 0xFFFF]
    extra_rows = []
    room = ID_BLOCK - start - (5 + len(w16) + len(w32) + ngui + 1)
    for a, v, note in EXTRA:
        if room < 2:
            extra_rows.append((a, 16, None, v, "not added", "no room left below the ID block"))
            continue
        w16 += [a, v]
        room -= 2
        extra_rows.append((a, 16, None, v, "added", note))

    body = [MAGIC := h[0], h[1], len(w16), len(w32), ngui] + w16 + w32 + gui
    table = body + [sum(body) & 0xFFFF]
    end = start + len(table) - 1
    assert end < ID_BLOCK, "table runs into the region the firmware rewrites at boot"
    out = {"setup_ptr": f"0x{start:04X}", "source": {"backup": argv[1], "old_setup": argv[2]},
           "eeprom": {f"0x{start + i:04X}": w for i, w in enumerate(table)}}
    out["eeprom"][f"0x{SETUP_PTR:04X}"] = start
    Path(argv[3]).write_text(json.dumps(out, indent=1))

    changed = sum(1 for r in rows if r[2] != r[3])
    md = [f"# BX-CAT setup table from `{Path(argv[2]).name}`: review before writing", "",
          f"Built by `hardware/easymotion/build_bxcat_setup.py` on the drive's own table "
          f"(0x{start:04X}-0x{end:04X}, {len(table)} words; magic 0x{MAGIC:04X}, "
          f"{len(w16) // 2} 16-bit and {len(w32) // 3} 32-bit entries; EasyMotion's GUI words left out). "
          f"{changed} of {len(rows)} entries change; {sum(1 for r in extra_rows if r[4] == 'added')} added.", "",
          "Entries marked CHECK are judgement calls a reviewer (or EasyMotion) should confirm.", "",
          "| RAM | Name | Bits | Drive now | New | Source | Note |", "|---|---|---|---|---|---|---|"]
    for a, bits, oem, v, src, note in rows + extra_rows:
        w = 8 if bits == 32 else 4
        o = "—" if oem is None else f"0x{oem:0{w}X}"
        mark = "" if oem == v else " **"
        md.append(f"| 0x{a:04X} | {nm.get(a, '?')} | {bits} | {o} | 0x{v:0{w}X}{mark} | {src} | {note} |")
    Path(argv[3]).with_suffix(".md").write_text("\n".join(md) + "\n")
    print(f"wrote {argv[3]} ({len(table)} words, {changed} entries changed) and its .md")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))

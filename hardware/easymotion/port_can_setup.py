#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Carries an archived EasyMotion Studio (CAN, iPOS4808 MY-CAN, firmware F514I) setup over to
an EasyMotion Studio II project (.e2pf) of the iPOS4808 BX-CAT (firmware F515K), as a starting
point to finish in EasyMotion's Drive Setup.

    python3 hardware/easymotion/port_can_setup.py TEMPLATE.e2pf OLD_SETUP_DIR OUT.e2pf

TEMPLATE is an EasyMotion Studio II project of a BX-CAT drive with its factory setup (for
example hardware/vendor/technosoft/maxmount_az_bx_cat.e2pf); OLD_SETUP_DIR one of
hardware/easymotion/can-f514i/*. Every variable of the old parameters.cfg that the new
Parameters.xml also has is copied by name, with its unit converted where the two files label
it differently (deg -> rot, deg/s -> rpm, rad -> rot, kg -> g). Kept at the factory value:
configuration registers and I/O and table settings of the firmware, calibrations of the old
drive's own inputs (ADC and sin/cos offsets), Hall sensors and initial positioning, brake,
reference source, CoE factor group, CAN, and test and auto-tuning settings. OUT.md beside OUT
lists what was copied, converted and kept, and what to do in EasyMotion before downloading.

Only the Value / HexValue attributes of existing items change; everything else in the project
is the template's, byte for byte. Standard library only.
"""
from __future__ import annotations

import math
import re
import sys
import zipfile
from decimal import Decimal
from pathlib import Path

PARAMS = "Untitled application/Parameters.xml"
SETUP = "Untitled application/Setup.xml"

UNIT = {("deg", "rot"): 1 / 360, ("deg/s", "rpm"): 1 / 6, ("rad", "rot"): 1 / (2 * math.pi),
        ("kg", "g"): 1000.0, ("bits", ""): 1.0, ("", "bits"): 1.0}

# (pattern, reason): kept at the factory value of the BX-CAT.
KEEP = [
    (r"^(ACR|ASR|SCR|ICR|OSR|PCR|MCR|CCR|DER|DER2|SRL|SRH|MER)$",
     "configuration/status register: EasyMotion rebuilds it from the setup"),
    (r"^(QUAL_\w+|InputCFG\w*|CopenTableAdr|SpecialIOs_position|CBR_table|CADIN|DIG_\w+)$",
     "firmware I/O or table setting of the F514I"),
    (r"^(AD\dOFF|SINOFFSET\w*|COSOFFSET\w*|SINGAIN\w*|COSGAIN\w*|SC_User_\w+)$",
     "calibration of the old drive's inputs: run the detection test on the BX-CAT"),
    (r"(?i)hall|^(START_POS|FINAL_POS\w*|StartCurrent|TestStartCurrent|time_AB|LHResolution\w*)$",
     "Hall sensors / initial positioning: set up on the BX-CAT"),
    (r"(?i)brake", "brake: set up on the BX-CAT"),
    (r"^(ExternalReference|isAnalogueReference|DigitalReferenceConnector|AnalogueReference\w*)$",
     "reference source: the BX-CAT takes its references over EtherCAT"),
    (r"^(FG_\w+|SLSyncOffset)$", "CoE factor group / sync: EtherCAT-specific"),
    (r"(?i)can_|^(COPEN\w*|GUARD\w*|LIFETIME)$", "CAN"),
    (r"^(Auto_\w+|AT_\w+|Test\w+|SC_TestSpeed|useAutoTuning|REFTST|RINCTST|Ki_C_scl_\w+|Kp_C_scl_\w+|CrtTuneSet)$",
     "test / auto-tuning setting"),
    (r"^(DSP_freq|ADCRange|ADCResolution|AnalogueInputsRange|PWMPER|DBT|CLPER|SLPER|DRIVE_\w+|Ts_C_min|Ts_S_min)$",
     "drive hardware or loop timing"),
]


def keep_reason(name: str) -> str | None:
    for pat, why in KEEP:
        if re.search(pat, name):
            return why
    return None


def read_old(path: Path) -> dict:
    out = {}
    for line in path.read_text(encoding="latin-1").splitlines():
        f = line.split("\t")
        if len(f) < 3:
            continue
        rest = "\t".join(f[2:])
        u = re.search(r"(?:^|\t)\[([^\]]*)\]", rest)
        v = re.search(r"=([^\t(]+)(?:\((0x[0-9A-Fa-f]+)\))?", rest)
        if v:
            out[f[1]] = {"type": f[0], "unit": u.group(1) if u else "", "value": v.group(1).strip(), "hex": v.group(2)}
    return out


ITEM = re.compile(r'<item name="([^"]+)"([^>]*?)/>')


def attrs(s: str) -> dict:
    return dict(re.findall(r'(\w+)="([^"]*)"', s))


def plain(x: float) -> str:
    if x == int(x) and abs(x) < 1e15:
        return str(int(x))
    s = format(Decimal(repr(x)), "f")
    return s.rstrip("0").rstrip(".") if "." in s else s


INT16 = ("INT", "UINT")
INT32 = ("LONG", "ULONG")
FIX = ("FIXED", "UFIXED")


def convert(name: str, o: dict, n: dict):
    """-> (Value, HexValue or None, note) or raises ValueError(reason)."""
    try:
        x = float(o["value"])
    except ValueError:
        raise ValueError(f"old value '{o['value']}' is not a number")
    note = ""
    ou, nu = o["unit"], n.get("Unit", "")
    if ou != nu:
        k = UNIT.get((ou, nu))
        if k is None:
            raise ValueError(f"unit [{ou}] -> [{nu}] unknown")
        x *= k
        if k != 1.0:
            note = f"{o['value']} {ou} -> {plain(round(x, 10))} {nu}"
    if o["type"] != n.get("Type") and not ({o["type"], n.get("Type")} <= set(INT16 + INT32) or n.get("Type") in ("FLOAT", "DOUBLE")):
        raise ValueError(f"type {o['type']} -> {n.get('Type')}")
    # The items' Min/Max follow the factory motor and setup (EasyMotion recomputes them), so a
    # value outside them is copied and flagged rather than refused.
    for lim, ok in (("Min", lambda m: x >= m - 1e-12 * max(1, abs(m))), ("Max", lambda m: x <= m + 1e-12 * max(1, abs(m)))):
        if lim in n and not ok(float(n[lim])):
            note = (note + "; " if note else "") + f"outside the factory {lim} {n[lim]}"
    t = n.get("Type")
    hexv = None
    if "HexValue" in n:
        if t in FIX:
            if o["hex"] and not ou != nu:
                hexv = "0x%08X" % int(o["hex"], 16)
            else:
                hexv = "0x%08X" % (round(x * 65536) & 0xFFFFFFFF)
        else:
            w = 4 if t in INT16 else 8
            mask = 0xFFFF if w == 4 else 0xFFFFFFFF
            if o["hex"] and ou == nu:  # the old drive's raw word (same power stage, same scaling)
                raw = int(o["hex"], 16)
            elif x == int(x) and not nu:
                raw = int(x)
            else:  # a value in physical units: the factory item gives the drive's scaling
                fv, fh = float(n.get("Value", "0")), int(n["HexValue"], 16)
                if w == 4 and fh & 0x8000 and t == "INT":
                    fh -= 0x10000
                if fv == 0:
                    raise ValueError(f"{plain(x)} {nu}: no factory value to scale by")
                raw = round(x * fh / fv)
            hexv = "0x%0*X" % (w, raw & mask)
    if t in FIX:
        value = o["value"] if ou == nu else plain(round(x, 5))
        value = plain(float(value))
    elif t in INT16 + INT32 and "HexValue" in n and not nu and x == int(x):
        value = str(int(x))
    else:
        value = plain(round(x, 12) if abs(x) > 1e-6 else x)
    return value, hexv, note


def same(a: str, b: str) -> bool:
    try:
        x, y = float(a), float(b)
    except ValueError:
        return a == b
    return abs(x - y) <= 1e-9 * max(1.0, abs(x), abs(y))


def port(template: Path, old_dir: Path, out: Path) -> dict:
    old = read_old(old_dir / "parameters.cfg")
    with zipfile.ZipFile(template) as z:
        files = {i: z.read(i) for i in z.namelist()}
        infos = {i.filename: i for i in z.infolist()}
    xml = files[PARAMS].decode("utf-8")
    sec_of, cur = {}, ""
    for line in xml.splitlines():
        m = re.match(r"\s*<(\w+)>\s*$", line)
        if m:
            cur = m.group(1)
        m = ITEM.search(line)
        if m:
            sec_of[m.group(1)] = cur
    rep = {"copied": [], "converted": [], "kept": [], "failed": [], "limits": [], "only_old": sorted(set(old) - set(sec_of))}

    def sub(m: re.Match) -> str:
        name, body = m.group(1), m.group(2)
        if name not in old:
            return m.group(0)
        n, o = attrs(body), old[name]
        why = keep_reason(name)
        if why:
            if not same(o["value"], n.get("Value", "")):
                rep["kept"].append((sec_of[name], name, o["value"], o["unit"], n.get("Value", ""), why))
            return m.group(0)
        try:
            value, hexv, note = convert(name, o, n)
        except ValueError as e:
            rep["failed"].append((sec_of[name], name, o["value"], o["unit"], n.get("Value", ""), str(e)))
            return m.group(0)
        if same(value, n.get("Value", "")) and (hexv is None or hexv == n.get("HexValue")):
            return m.group(0)
        body2 = re.sub(r'Value="[^"]*"', f'Value="{value}"', body, count=1)
        if hexv is not None:
            body2 = re.sub(r'HexValue="[^"]*"', f'HexValue="{hexv}"', body2, count=1)
        (rep["converted"] if note else rep["copied"]).append((sec_of[name], name, n.get("Value", ""), value, note))
        if "outside" in note:
            rep["limits"].append((sec_of[name], name, value, n.get("Unit", ""), n.get("Min", ""), n.get("Max", "")))
        return f'<item name="{name}"{body2}/>'

    files[PARAMS] = ITEM.sub(sub, xml).encode("utf-8")
    # A motor from EasyMotion's database would reload its data over the copied one: the old
    # setups describe the motors by hand, as user-defined ones.
    s = files[SETUP].decode("utf-8")
    s = re.sub(r"<MotorName>[^<]*</MotorName>", "<MotorName />", s)
    s = re.sub(r"<DatabaseName>[^<]*</DatabaseName>", "<DatabaseName />", s)
    files[SETUP] = s.encode("utf-8")
    out.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
        for name, data in files.items():
            zi = zipfile.ZipInfo(name, date_time=infos[name].date_time)
            zi.compress_type = zipfile.ZIP_DEFLATED
            z.writestr(zi, data)
    return rep


SETUP_KEYS = ("Description", "MotorType", "MotorPosition", "LoadPosition", "MotorSpeed", "isPositionFeedbackOnMotor",
              "isPositionFeedbackOnLoad", "PMSMStartwithHalls", "ReferenceName", "isLSP", "isLSN", "BrakeOutputs")


def report(rep: dict, old_dir: Path, out: Path) -> str:
    L = [f"# {out.name}: review before downloading", "",
         f"Made by `hardware/easymotion/port_can_setup.py` from `{old_dir.name}` (EasyMotion Studio, "
         "iPOS4808 MY-CAN, F514I) on the factory project of an iPOS4808 BX-CAT (F515K).", "",
         "## In EasyMotion Studio II", "",
         "1. Open the project and the **Drive Setup**. Check the motor and sensor pages against the old",
         "   setup: motor data, sensor types, encoder lines and the feedback connector of each sensor.",
         "2. Set up what was not carried over (the *Kept at factory* list below): Hall sensors and",
         "   initial positioning, brake, limit-switch inputs, and the reference source (EtherCAT).",
         "3. Run the detection tests the BX-CAT needs for its own inputs (sin/cos gain and offset, encoder",
         "   direction, motor phase connections), then check the current and speed/position tuning.",
         "4. Close the Drive Setup with **OK**, so that EasyMotion rebuilds the configuration registers",
         "   and every derived value from it, then **download the setup**. Do not download the file as",
         "   it comes: its registers are the factory ones.", ""]
    sel = {}
    cfg = old_dir / "setup.cfg"
    if cfg.exists():
        for line in cfg.read_text(encoding="latin-1").splitlines():
            k, _, v = line.partition("=")
            k, v = k.strip(), v.strip()
            if k in SETUP_KEYS:
                sel[k] = v
    L += ["## The old Drive Setup's selections (setup.cfg)", "",
          "Not in Parameters.xml: set these in the Drive Setup. The BX-CAT's feedback connectors are",
          "not the MY-CAN's (P091.027 BX-CAT manual), so check which one each sensor is wired to.", "",
          "| Setting | Old value |", "|---|---|"]
    L += [f"| {k} | {sel.get(k) or '—'} |" for k in SETUP_KEYS]
    L += [""]
    L += [f"## Outside the factory Min/Max ({len(rep['limits'])})", "",
          "Copied anyway (the limits follow the factory motor). Check that EasyMotion shows these values.", "",
          "| Section | Variable | Value | Factory Min | Factory Max |", "|---|---|---|---|---|"]
    L += [f"| {s} | `{n}` | {v} {u} | {lo} | {hi} |" for s, n, v, u, lo, hi in rep["limits"]]
    L += ["", f"## Converted or flagged ({len(rep['converted'])})", "", "| Section | Variable | Old → new |", "|---|---|---|"]
    L += [f"| {s} | `{n}` | {note} |" for s, n, _, _, note in rep["converted"]]
    L += ["", f"## Kept at factory ({len(rep['kept'])})", "", "| Section | Variable | Old value | Factory | Why |", "|---|---|---|---|---|"]
    L += [f"| {s} | `{n}` | {v} {u} | {f} | {why} |" for s, n, v, u, f, why in sorted(rep["kept"], key=lambda r: (r[5], r[1]))]
    L += ["", f"## Not copied, check by hand ({len(rep['failed'])})", "", "| Section | Variable | Old value | Factory | Why |", "|---|---|---|---|---|"]
    L += [f"| {s} | `{n}` | {v} {u} | {f} | {why} |" for s, n, v, u, f, why in rep["failed"]]
    L += ["", f"## Copied ({len(rep['copied'])})", "", "| Section | Variable | Factory | Now |", "|---|---|---|---|"]
    L += [f"| {s} | `{n}` | {f} | {v} |" for s, n, f, v, _ in sorted(rep["copied"])]
    L += ["", f"## Only in the old setup ({len(rep['only_old'])}, no BX-CAT variable)", "",
          ", ".join(f"`{x}`" for x in rep["only_old"]), ""]
    return "\n".join(L)


def main(argv: list[str]) -> int:
    if len(argv) != 4:
        print(__doc__)
        return 2
    template, old_dir, out = Path(argv[1]), Path(argv[2]), Path(argv[3])
    rep = port(template, old_dir, out)
    md = out.with_suffix(".md")
    md.write_text(report(rep, old_dir, out))
    print(f"{out}: {len(rep['copied'])} copied, {len(rep['converted'])} converted, {len(rep['kept'])} kept at factory, "
          f"{len(rep['failed'])} to check by hand; {md}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))

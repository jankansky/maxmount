# SPDX-License-Identifier: GPL-3.0-or-later
"""The camera sections of a system file: every key of cameras.zwo and cameras.widefield that the
repo's system files use loads with its type (bench-az's ZWO widefield beside the main ZWO)."""
from pathlib import Path

import yaml

from maxmount_svc.config import load_system

REPO = Path(__file__).resolve().parents[2]


def test_zwo_and_widefield_sections_load(tmp_path):
    doc = yaml.safe_load((REPO / "config/systems/sim-altaz/system.yaml").read_text())
    bench = yaml.safe_load((REPO / "config/systems/bench-az/system.yaml").read_text())["cameras"]
    doc.setdefault("cameras", {})
    doc["cameras"]["zwo"] = dict(doc["cameras"].get("zwo") or {}, camera=bench["zwo"]["camera"])
    doc["cameras"]["widefield"] = bench["widefield"]
    d = tmp_path / "config/systems/x"
    d.mkdir(parents=True)
    src = REPO / "config/systems/sim-altaz"
    for f in src.iterdir():  # the files the system file refers to (pointing model, ...)
        if f.is_file() and f.name != "system.yaml":
            (d / f.name).write_bytes(f.read_bytes())
    (d / "system.yaml").write_text(yaml.safe_dump(doc))
    s = load_system(d / "system.yaml")
    assert s.zwo.camera == "" and isinstance(s.zwo.camera, str)
    w = s.widefield
    assert (w.backend, w.camera, w.width, w.height, w.pixel_um, w.usb_bandwidth) == ("zwo", "ASI462MC", 1936, 1096, 2.9, 40)

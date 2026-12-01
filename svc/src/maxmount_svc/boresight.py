# SPDX-License-Identifier: GPL-3.0-or-later
"""Camera boresights: where each camera's centre points relative to the pointing model.

The pointing model (pointing.py) is fitted from widefield plate solves, so it says where the
widefield camera points, as of the run that made it. Two offsets complete the picture:

    model -> widefield   the model's zero point today: what has moved since the run (a
                         quick re-zero after setting up, a knock, mirror shift)
    widefield -> C8      the C8 camera's centre relative to the widefield's: fixed to the
                         tube, so it survives new pointing runs

Both are measured at once (BoresightCal, run by mount-svc's svc/pointing): with the mount
tracking a star that the C8 camera's ROI tracking has locked, the C8 centroid is averaged and
a widefield frame is plate-solved.

An offset o is where the camera's centre points relative to the reference, (cross-elevation,
elevation) in arcsec as on the normal side of the zenith. Fixed to the tube, it acts like the
collimation and elevation-index terms of the model: pointing a camera's centre at a target
adds CA -= o_x and IE -= o_e (dA = CA / cos E, dE = IE on mechanical angles), which keeps it
right over the whole sky and on the flipped side, where the tube is upside down.

The aim says where new targets land: on the model's direction (no offsets), the widefield's
centre, or the C8's centre (both offsets). Kept per system in the state directory
(<name>-boresight.json). The model -> widefield offset belongs to the model version it was
measured against; applying a new pointing run makes it stale (ignored), the C8 offset stays.
"""
from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from . import pointfit
from .pointing import PointingModel

ARCSEC = math.pi / (180 * 3600)
AIMS = ("model", "widefield", "c8")


def path(settings) -> Path:
    return pointfit.state_dir() / f"{settings.name}-boresight.json"


def model_version(settings) -> str:
    """Identifies the active pointing model: its version, or the file's time for a hand-written
    one, or "none"."""
    p = pointfit.model_path(settings)
    if not p.exists():
        return "none"
    v = pointfit.read_info(p).get("version")
    return str(v) if v else f"mtime {p.stat().st_mtime:.0f}"


def shifted(model: PointingModel, o: tuple[float, float]) -> PointingModel:
    """The model that points a camera whose centre is offset by o (arcsec) at the target."""
    if not (o[0] or o[1]):
        return model
    c = dict(model.coefficients)
    c["CA"] = c.get("CA", 0.0) - o[0]
    c["IE"] = c.get("IE", 0.0) - o[1]
    return PointingModel(c)


@dataclass
class Boresights:
    aim: str = "model"
    widefield: tuple[float, float] | None = None   # model -> widefield
    widefield_version: str = ""                    # the model version it belongs to
    widefield_date: str = ""
    c8: tuple[float, float] | None = None          # widefield -> C8
    c8_date: str = ""
    last: dict = field(default_factory=dict)       # the measurement that set them

    @classmethod
    def load(cls, settings) -> Boresights:
        try:
            d = json.loads(path(settings).read_text())
        except (OSError, ValueError):
            return cls()

        def pair(v):
            try:
                return (float(v["xel_arcsec"]), float(v["el_arcsec"])) if v else None
            except (KeyError, TypeError, ValueError):
                return None
        wf, c8 = d.get("widefield") or {}, d.get("c8") or {}
        aim = d.get("aim") if d.get("aim") in AIMS else "model"
        return cls(aim, pair(wf), str(wf.get("model_version", "")), str(wf.get("date", "")),
                   pair(c8), str(c8.get("date", "")), d.get("last") or {})

    def save(self, settings) -> None:
        def pair(o, **kw):
            return {"xel_arcsec": round(o[0], 2), "el_arcsec": round(o[1], 2), **kw} if o else None
        doc = {"aim": self.aim,
               "widefield": pair(self.widefield, model_version=self.widefield_version, date=self.widefield_date),
               "c8": pair(self.c8, date=self.c8_date), "last": self.last}
        p = path(settings)
        p.parent.mkdir(parents=True, exist_ok=True)
        tmp = p.with_suffix(".tmp")
        tmp.write_text(json.dumps(doc, indent=1))
        tmp.replace(p)

    def widefield_valid(self, version: str) -> tuple[float, float] | None:
        """model -> widefield, if it was measured against this model version."""
        return self.widefield if self.widefield is not None and self.widefield_version == version else None

    def offset(self, version: str, aim: str | None = None) -> tuple[float, float]:
        """Where the aimed-at camera's centre points relative to the model (arcsec)."""
        aim = aim or self.aim
        if aim == "model":
            return (0.0, 0.0)
        wf = self.widefield_valid(version) or (0.0, 0.0)
        if aim == "widefield":
            return wf
        c8 = self.c8 or (0.0, 0.0)
        return (wf[0] + c8[0], wf[1] + c8[1])


# -- one measurement ------------------------------------------------------------------------------
def c8_offset(m: np.ndarray, p_px, e_mech: float, axis_offsets_rad, aim_offset) -> tuple[float, float]:
    """The C8 centre's offset from the model (arcsec), from a star's mean centroid p_px
    (unbinned px from the sensor's centre) through the camera geometry m (px -> axis frame,
    rad), with the mount tracking the star: on the model shifted by aim_offset (arcsec) plus
    the axis offsets (mechanical d_az, d_el, rad) at elevation axis angle e_mech.

    The star sits at q = m p from the C8 centre in the axis frame, so the axes would have to
    move by q to centre it; the tube-frame correction from the model to the C8 is then
    -aim + offsets + q, and the C8's offset is minus that."""
    q = np.asarray(m, float) @ np.asarray(p_px, float) / ARCSEC
    off = (axis_offsets_rad[0] * math.cos(e_mech) / ARCSEC, axis_offsets_rad[1] / ARCSEC)
    return (aim_offset[0] - off[0] - float(q[0]), aim_offset[1] - off[1] - float(q[1]))


def widefield_offset(err_xel: float, err_el: float, flipped: bool, zero) -> tuple[float, float]:
    """The widefield centre's offset from the model (arcsec), from a plate solve's pointing
    error (solved minus believed, on the sky) made while the widefield service's believed
    direction already included zero (model -> widefield, arcsec, or None). Past the zenith
    the tube is upside down: a tube-frame offset shows on the sky with both signs reversed."""
    s = -1.0 if flipped else 1.0
    z = zero or (0.0, 0.0)
    return (z[0] + s * err_xel, z[1] + s * err_el)


def stamp() -> str:
    return time.strftime("%Y-%m-%d %H:%M:%S UTC", time.gmtime())

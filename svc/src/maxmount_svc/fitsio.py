# SPDX-License-Identifier: GPL-3.0-or-later
"""FITS writing for spectra and frame cubes: 16-bit unsigned (BZERO 32768) or 32-bit float
data of any dimension (NAXIS1 is the last array axis), with commented cards, COMMENT and
HISTORY. Reading: astrometry.read_fits."""
from __future__ import annotations

from pathlib import Path

import numpy as np


def _card(k: str, v, c: str = "") -> str:
    if k in ("COMMENT", "HISTORY"):
        return f"{k:<8}{str(v)[:72]}".ljust(80)
    if isinstance(v, (bool, np.bool_)):
        val = f"{'T' if v else 'F':>20}"
    elif isinstance(v, (int, np.integer)):
        val = f"{int(v):>20}"
    elif isinstance(v, (float, np.floating)):
        val = f"{float(v):>20.12G}" if np.isfinite(v) else "'NaN'".rjust(20)
    else:
        val = "'" + str(v).replace("'", "''")[:68].ljust(8) + "'"
    s = f"{k[:8]:<8}= {val}" + (f" / {c}" if c else "")
    return s[:80].ljust(80)


def fits_bytes(data: np.ndarray, cards: list) -> bytes:
    """cards: [(key, value) or (key, value, comment)]; COMMENT/HISTORY: (key, text)."""
    data = np.asarray(data)
    if data.dtype == np.uint16:
        bitpix, raw, extra = 16, (data.astype(np.int32) - 32768).astype(">i2"), [("BZERO", 32768), ("BSCALE", 1)]
    else:
        bitpix, raw, extra = -32, data.astype(">f4"), []
    head = [("SIMPLE", True, "conforms to FITS"), ("BITPIX", bitpix), ("NAXIS", data.ndim)]
    head += [(f"NAXIS{i + 1}", int(n)) for i, n in enumerate(reversed(data.shape))]
    head += extra
    text = "".join(_card(*c) for c in head + list(cards)) + "END".ljust(80)
    text += " " * (-len(text) % 2880)
    body = raw.tobytes()
    return text.encode("ascii", "replace") + body + b"\0" * (-len(body) % 2880)


def write(path: str | Path, data: np.ndarray, cards: list) -> Path:
    p = Path(path)
    tmp = p.with_suffix(p.suffix + ".tmp")
    tmp.write_bytes(fits_bytes(data, cards))
    tmp.replace(p)
    return p


def read(path: str | Path) -> tuple[np.ndarray, dict]:
    from .astrometry import read_fits

    return read_fits(Path(path).read_bytes())

# SPDX-License-Identifier: GPL-3.0-or-later
"""Calibration shared by the camera backends: master darks (darks.py), the dark model
(darkmodel.py) and flats (flats.py), chosen for a frame's settings and applied to it.

A backend mixes in Calibrated and provides:
  sensor (w, h), bin, bayer ("" for mono), v["dark"] / v["flat"] ("on" / "off"),
  _temperature, full_scale(), exposure_s(), dark_lib, flat_lib, and the hooks
  cal_format()   the frame format as darks are keyed ("RAW16", "MONO16", ...);
  cal_gain_db()  the gain in dB (the C8 camera's SDK counts 0.1 dB);
  offset         the black level (None for a camera without one);
  dark_key()     the master dark's key for the current settings (darks.dark_key).

Which dark: a master for exactly these settings; else a full-frame master of the same
exposure, gain, format and bin, cropped to where the frame is (the C8 camera's ROI moves while
it tracks); else the dark model's prediction for the settings and the sensor's temperature.
Frames are given with their ROI's origin in binned pixels when it is not centred (origin);
without one the ROI is centred (darkmodel.roi_origin), as the widefield camera reads it.

Which flat: the newest in the flat library under flat_key() ("" for the widefield camera;
the filter for the C8 camera).
"""
from __future__ import annotations

import logging
import math

import numpy as np

from . import darkmodel, darks, flats

log = logging.getLogger(__name__)


class Calibrated:
    dark_lib: darks.DarkLibrary | None = None
    flat_lib: flats.FlatLibrary | None = None
    bayer = ""

    # -- hooks (the backend's) ----------------------------------------------------------------
    def cal_format(self) -> str:
        return self.v["format"]

    def cal_gain_db(self) -> float:
        return float(self.v["gain"])

    def flat_key(self) -> str:
        return ""

    # -- geometry -------------------------------------------------------------------------------
    def cal_roi(self, shape, origin=None):
        """The frame's ROI as darkmodel.transform wants it: (x0, y0, w, h) in binned pixels, or
        None for the whole binned sensor."""
        h, w = shape[:2]
        b = self.bin
        if origin is None:
            if (w, h) == (self.sensor[0] // b, self.sensor[1] // b):
                return None
            return (*darkmodel.roi_origin(self.sensor, b, w, h), w, h)
        return int(origin[0]), int(origin[1]), w, h

    def _fill_step(self) -> int:
        return 2 if self.bayer and self.bin == 1 else 1  # a mosaic's same-colour neighbours

    # -- darks ----------------------------------------------------------------------------------
    def dark_model(self) -> darkmodel.DarkModel | None:
        """The fitted dark model for this offset, or None (re-read when its file changes)."""
        if self.dark_lib is None:
            return None
        p = darkmodel.model_path(self.dark_lib.dir, self.offset)
        cached = getattr(self, "_model", (0.0, None))
        try:
            mt = p.stat().st_mtime
        except OSError:
            self._model = (0.0, None)
            return None
        if mt != cached[0]:
            try:
                m = darkmodel.DarkModel.read(p)
            except Exception as e:  # noqa: BLE001 - unreadable: no model
                log.warning("dark model %s: %s", p, e)
                m = None
            if m is not None and m.a.shape != self.sensor[::-1]:
                m = None
            self._model, self._model_cache = (mt, m), None
        return self._model[1]

    def _master(self, shape=None, origin=None):
        """The master dark for this frame: (dark, median, header) or None. One for exactly these
        settings (ROI centred), or a full-frame one cropped to the frame."""
        if self.dark_lib is None:
            return None
        shape = shape if shape is not None else self.frame_size()[::-1]
        roi = self.cal_roi(shape, origin)
        centred = origin is None or roi is None or roi[:2] == darkmodel.roi_origin(self.sensor, self.bin, roi[2], roi[3])
        if centred:
            m = self.dark_lib.get(self.dark_key())
            if m is not None and m[0].shape == tuple(shape[:2]):
                return m
        if roi is None:
            return None
        m = self.dark_lib.get(self.full_dark_key())
        if m is None:
            return None
        x, y, w, h = roi
        d = m[0][y:y + h, x:x + w]
        if d.shape != (h, w):
            return None
        return d, float(np.median(d)), m[2]

    def full_dark_key(self) -> str:
        """The key of a full-frame master with the current exposure, gain, format and bin."""
        k = self.dark_key()
        roi = str(self.v.get("roi", "full"))
        return k.replace(f"_{roi}_", "_full_", 1) if roi != "full" else k

    def _modelled(self, shape, origin=None):
        """The dark model's dark for this frame at the sensor's temperature: (dark, median, T)
        or None. Kept while the settings hold and the temperature moves less than 0.5 C."""
        m = self.dark_model()
        if m is None:
            return None
        temp = self._temperature if math.isfinite(self._temperature) else m.t0
        roi = self.cal_roi(shape, origin)
        fmt, gain, exp_s = self.cal_format(), self.cal_gain_db(), self.exposure_s()
        key = (fmt, self.bin, roi, exp_s, gain, tuple(shape[:2]))
        c = getattr(self, "_model_cache", None)
        if c is not None and c[0] == key and abs(c[3] - temp) < 0.5:
            return c[1], c[2], c[3]
        dark = m.predict(fmt, self.bin, roi, exp_s, gain, temp)
        if dark.shape != tuple(shape[:2]):
            return None
        med = float(np.median(dark))
        self._model_cache = (key, dark, med, temp)
        return dark, med, temp

    def _bad(self, shape, origin=None) -> np.ndarray | None:
        """The dark model's unstable pixels (telegraph hot pixels, ones that fill at once: no
        dark fits them) in this frame, or None."""
        m = self.dark_model()
        if m is None or m.bad is None:
            return None
        roi = self.cal_roi(shape, origin)
        key = (id(m), self.bin, roi, tuple(shape[:2]))
        c = getattr(self, "_bad_cache", None)
        if c is None or c[0] != key:
            b = m.bad_pixels(self.bin, roi)
            self._bad_cache = c = (key, b if b is not None and b.shape == tuple(shape[:2]) else None)
        return c[1]

    def _dark(self, shape, origin=None):
        """The dark for this frame, master first: (dark, median) or None."""
        m = self._master(shape, origin)
        if m is not None and m[0].shape == tuple(shape[:2]):
            return m[0], m[1]
        md = self._modelled(shape, origin)
        return (md[0], md[1]) if md is not None else None

    # -- flats ----------------------------------------------------------------------------------
    def flat(self):
        """The newest flat for flat_key(): (flat, header, path) or None."""
        if self.flat_lib is None:
            return None
        got = self.flat_lib.latest(self.flat_key())
        if got is None or got[0].shape != self.sensor[::-1]:
            return None
        return got

    def _flat_for(self, shape, origin=None) -> np.ndarray | None:
        """The flat binned and cropped to this frame (cached)."""
        got = self.flat()
        if got is None:
            return None
        flat, _hdr, p = got
        roi = self.cal_roi(shape, origin)
        key = (p, id(flat), self.bin, roi, tuple(shape[:2]))
        c = getattr(self, "_flat_cache", None)
        if c is None or c[0] != key:
            h, w = shape[:2]
            self._flat_cache = c = (key, flats.for_frame(flat, self.sensor, self.bin, w, h, None if roi is None else roi[:2]))
        return c[1]

    # -- applying them --------------------------------------------------------------------------
    def calibrate(self, frame: np.ndarray, origin=None) -> np.ndarray:
        """The frame with its dark subtracted (Dark on; the sky level kept: darks.subtract),
        the unstable pixels filled from their same-colour neighbours, then divided by the
        flat (Flat on; only with the dark subtracted: a flat divides the light, not the dark).
        Same dtype."""
        if self.v.get("dark") != "on" or frame.ndim != 2:
            return frame
        d = self._dark(frame.shape, origin)
        if d is None:
            return frame
        out = darks.subtract(frame, d[0], d[1], self.full_scale())
        bad = self._bad(frame.shape, origin)
        if bad is not None:
            out = darks.fill_bad(out, bad, self._fill_step())
        if self.v.get("flat") == "on":
            f = self._flat_for(frame.shape, origin)
            if f is not None:
                out = flats.apply(out, f, d[1], self.full_scale())
        return out

    def signal(self, raw: np.ndarray, origin=None, flat: bool | None = None) -> np.ndarray | None:
        """The light in a raw frame (float32): (frame - dark) / flat, unstable pixels filled;
        the flat only with Flat on (flat=False: never, as for taking flats). None without a
        dark (master or model)."""
        d = self._dark(raw.shape, origin)
        if d is None:
            return None
        out = raw.astype(np.float32) - d[0]
        bad = self._bad(raw.shape, origin)
        if bad is not None:
            out = darks.fill_bad(out, bad, self._fill_step())
        use = self.v.get("flat") == "on" if flat is None else flat
        if use and (f := self._flat_for(raw.shape, origin)) is not None:
            out /= np.maximum(f, np.float32(0.05))
        return out

    def cal_note(self) -> str:
        """The dark's line, then the flat's ("\nFlat: ..."), for the GUI."""
        on = self.v.get("dark") == "on"
        verb = "subtracting" if on else "not subtracting (off)"
        m = self._master()
        if m is not None:
            hdr = m[2]
            when = str(hdr.get("DATE-OBS", ""))[:16].replace("T", " ")
            dark = (f"{verb} a master dark of {hdr.get('NCOMBINE', '?')} frames, {when} UTC"
                    + darks.temp_text(self._temperature, hdr.get("CCD-TEMP")))
        elif (model := self.dark_model()) is not None:
            lo, hi = model.temp_range
            t = self._temperature
            outside = math.isfinite(t) and not lo - 3 <= t <= hi + 3
            dark = (f"{verb} the dark model's dark ({model.n_masters} masters, {lo:.0f}–{hi:.0f} °C"
                    + (f"; sensor {t:.1f} °C, outside them)" if outside else ")"))
        else:
            dark = f"no master dark for these settings ({self.dark_key()}) and no dark model"
        got = self.flat()
        key = self.flat_key()
        if got is None:
            flat = f"none{' for ' + key if key else ''} yet"
        else:
            _f, hdr, p = got
            flat = (("dividing by" if self.v.get("flat") == "on" and on else
                     "not dividing (flat off)" if self.v.get("flat") != "on" else "not dividing (needs the dark on)")
                    + f" {p.name}, {hdr.get('NCOMBINE', '?')} frames, {flats.age_text(hdr)}")
            fp, now = hdr.get("FOCUSPOS"), getattr(self, "focus_position", None)
            if fp is not None and now is not None and abs(int(now) - int(fp)) > getattr(self, "FLAT_FOCUS_TOL", 300):
                flat += f"; taken at focuser {int(fp)}, now {int(now)}: its dust donuts no longer match"
        return dark + "\nFlat: " + flat

    def calib_headers(self) -> dict:
        """FITS cards naming the dark and flat a saved (raw) frame goes with."""
        out = {}
        if self.dark_lib is not None:
            key = next((k for k in (self.dark_key(), self.full_dark_key()) if self.dark_lib.get(k) is not None), None)
            if key is not None:
                out["DARKFILE"] = self.dark_lib.path(key).name
            elif self.dark_model() is not None:
                out["DARKFILE"] = darkmodel.model_path(self.dark_lib.dir, self.offset).name
        if (fl := self.flat()) is not None:
            out["FLATFILE"] = fl[2].name
        return out

# SPDX-License-Identifier: GPL-3.0-or-later
"""The ZWO widefield backend (widefield.ZwoWidefieldBackend) and ZWO camera selection
(zwo.pick_camera), on a fake `zwoasi` with an ASI462MC and an ASI533MM Pro connected."""
import sys
import time
import types
from dataclasses import replace

import numpy as np
import pytest

from maxmount_svc import darks, widefield, zwo
from maxmount_svc.camera import CameraError
from maxmount_svc.config import WidefieldSettings

CAMS = {
    "ZWO ASI533MM Pro": dict(MaxWidth=3008, MaxHeight=3008, PixelSize=3.76, IsColorCam=False, BayerPattern=0, SupportedBins=[1, 2, 0]),
    "ZWO ASI462MC": dict(MaxWidth=1936, MaxHeight=1096, PixelSize=2.9, IsColorCam=True, BayerPattern=0, SupportedBins=[1, 2, 0]),
}


def fake_asi(names):
    m = types.ModuleType("zwoasi")

    class ZWO_Error(Exception):
        pass

    m.ZWO_Error = ZWO_Error
    m.ASI_GAIN, m.ASI_EXPOSURE, m.ASI_OFFSET, m.ASI_BANDWIDTHOVERLOAD, m.ASI_TEMPERATURE = 0, 1, 5, 6, 8
    m.ASI_IMG_RAW8, m.ASI_IMG_RAW16 = 0, 2
    m.init = lambda lib: None
    m.list_cameras = lambda: list(names)
    m.opened = []

    class Camera:
        def __init__(self, i):
            self.name = names[i]
            self.ctl = {0: 0, 1: 0, 5: 0, 6: 0, 8: 253}
            self.roi = None
            self.video = False
            m.opened.append(self)

        def get_camera_property(self):
            return dict(CAMS[self.name], Name=self.name)

        def get_controls(self):
            return {"Gain": dict(MinValue=0, MaxValue=600, DefaultValue=0),
                    "Exposure": dict(MinValue=32, MaxValue=2_000_000_000, DefaultValue=10000),
                    "Offset": dict(MinValue=0, MaxValue=80, DefaultValue=12),
                    "BandWidth": dict(MinValue=40, MaxValue=100, DefaultValue=50)}

        def set_control_value(self, k, v, auto=False):
            self.ctl[k] = v

        def get_control_value(self, k):
            return [self.ctl[k], False]

        def set_roi(self, start_x, start_y, width, height, bins, image_type):
            self.roi = (start_x, start_y, width, height, bins, image_type)

        def _img(self, buffer_):
            _x, _y, w, h, _b, it = self.roi
            dt = np.uint16 if it == m.ASI_IMG_RAW16 else np.uint8
            a = np.frombuffer(buffer_, dt).reshape(h, w)
            a.setflags(write=True)
            a[:] = (np.arange(w * h).reshape(h, w) % 200 + 100).astype(dt)
            return a

        def start_video_capture(self):
            self.video = True

        def stop_video_capture(self):
            self.video = False

        def capture_video_frame(self, buffer_=None, timeout=None):
            assert self.video
            time.sleep(0.005)
            return self._img(buffer_)

        def capture(self, buffer_=None):
            return self._img(buffer_)

        def get_dropped_frames(self):
            return 0

        def close(self):
            pass

    m.Camera = Camera
    return m


@pytest.fixture
def asi(monkeypatch):
    m = fake_asi(list(CAMS))
    monkeypatch.setitem(sys.modules, "zwoasi", m)
    return m


def test_pick_camera():
    names = ["ZWO ASI533MM Pro", "ZWO ASI462MC"]
    assert zwo.pick_camera(names, "asi462") == 1 and zwo.pick_camera(names, "533MM") == 0
    assert zwo.pick_camera(names, exclude="ASI533MM") == 1  # the one the other service does not use
    assert zwo.pick_camera(["ZWO ASI533MM Pro"]) == 0
    with pytest.raises(CameraError, match="several ZWO cameras"):
        zwo.pick_camera(names)
    with pytest.raises(CameraError, match="no ZWO camera 'ASI174'"):
        zwo.pick_camera(names, "ASI174")
    with pytest.raises(CameraError, match="connected: none"):
        zwo.pick_camera([])


def test_asi462mc_as_the_widefield(asi, tmp_path):
    cfg = replace(WidefieldSettings(), backend="zwo", camera="", width=1936, height=1096, pixel_um=2.9, gain=25.0, exposure_ms=500.0)
    cam = widefield.ZwoWidefieldBackend(cfg, "/x/libASICamera2.so", exclude="ASI533MM")
    assert cam.open() == "ZWO ASI462MC"
    dev = asi.opened[-1]
    assert cam.bayer == "RGGB" and cam.formats == ["RAW16", "RAW8"] and cam.v["format"] == "RAW16"
    assert dev.ctl[asi.ASI_GAIN] == 250 and dev.ctl[asi.ASI_EXPOSURE] == 500_000  # dB -> 0.1 dB; ms -> us
    assert dev.ctl[asi.ASI_BANDWIDTHOVERLOAD] == 40 and dev.ctl[asi.ASI_OFFSET] == 12
    assert cam.limits["gain"] == (0.0, 60.0, 0.1) and cam._temperature == pytest.approx(25.3)
    assert dev.roi == (0, 0, 1936, 1096, 1, asi.ASI_IMG_RAW16) and cam.bins == [1, 2]
    # A single frame with live view off; then live view, frames copied out of the SDK's buffer.
    f, t_mid, exp = cam.frame_after(time.time_ns() - 10**9)
    assert f.shape == (1096, 1936) and f.dtype == np.uint16 and exp == 0.5 and t_mid < time.time_ns()
    cam.set("exposure_ms", "20")
    assert dev.ctl[asi.ASI_EXPOSURE] == 20_000
    cam.set_liveview(True)
    rgb, full = cam.preview_array()
    assert rgb.ndim == 3 and full == 65535.0 and dev.video
    f1, _t, _e = cam.frame_after(time.time_ns())
    assert f1.base is not cam._buf
    # Geometry: binned 2 and a centred ROI, with the SDK's alignment; 8-bit mosaic.
    cam.set("bin", "2")
    assert dev.roi[:5] == (0, 0, 968, 548, 2) and dev.video
    assert cam.rois() == ["full"]  # 1280 x 720 does not fit at bin 2 (968 x 548)
    with pytest.raises(CameraError):
        cam.set("roi", "1280x720")
    cam.set("bin", "1")
    cam.set("roi", "1280x720")
    assert dev.roi[:4] == (328, 188, 1280, 720)
    cam.set("format", "RAW8")
    assert dev.roi[5] == asi.ASI_IMG_RAW8 and cam.full_scale() == 255.0
    f8, _t, _e = cam.frame_after(time.time_ns())
    assert f8.dtype == np.uint8 and f8.shape == (720, 1280)
    # Darks work as with the GigE cameras.
    cam.dark_lib = darks.DarkLibrary(tmp_path)
    cam.set("take_darks", "3")
    cam._dark_job.finished.wait(10)
    assert "master dark saved" in cam.dark_status()[1]
    shot = cam.capture(0, None, False)
    assert b"BAYERPAT= 'RGGB" in shot.files[0][1][:2880]
    cam.close()
    assert not dev.video


def test_mono_zwo_and_selection_by_name(asi):
    cfg = replace(WidefieldSettings(), backend="zwo", camera="533MM", width=3008, height=3008, pixel_um=3.76)
    cam = widefield.ZwoWidefieldBackend(cfg, "/x/lib.so")
    assert cam.open() == "ZWO ASI533MM Pro" and cam.bayer == "" and cam.v["format"] == "MONO16"
    cfg2 = replace(cfg, camera="")
    with pytest.raises(CameraError, match="several ZWO cameras"):
        widefield.ZwoWidefieldBackend(cfg2, "/x/lib.so").open()

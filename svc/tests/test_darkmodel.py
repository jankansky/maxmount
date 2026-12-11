# SPDX-License-Identifier: GPL-3.0-or-later
"""The dark model (darkmodel.py): recovering a known synthetic sensor from a sweep of masters."""
import dataclasses
import math

import numpy as np
import pytest

from maxmount_svc import darkmodel, darks, fitsio

H, W = 96, 128
T0, TD = 22.0, 6.5
K_TRUE = {0: 1.0, 5: 1.70, 10: 3.05, 20: 9.6, 30: 30.0}  # not quite 10^(g/20)


def sensor(seed=3):
    rng = np.random.default_rng(seed)
    a = (800 + 12 * rng.standard_normal((H, W)) + 20 * rng.standard_normal(W)[None]).astype(np.float32)  # bias, column offsets
    s = (3 * rng.standard_normal((H, W))).astype(np.float32)
    D = np.full((H, W), 2.0, np.float32)  # RAW16 units per s at 0 dB, T0
    D[:, -8:] += np.linspace(0, 40, 8)[None]  # amplifier glow at the right edge
    hot = rng.choice(H * W, 60, replace=False)
    D.ravel()[hot] = rng.uniform(100, 3000, 60)
    return a, s, D


def master(truth, g, t, T, n, rng, kk=None):
    a, s, D = truth
    k = (kk or K_TRUE)[g]
    mean = a + k * s + k * t * 2 ** ((T - T0) / TD) * D
    noise = 40 * math.sqrt(k) / math.sqrt(n)  # read noise (fewer e- at high gain), averaged over n frames
    return np.clip(mean + noise * rng.standard_normal(mean.shape), 0, 65535).astype(np.float32)


def write_sweep(tmp_path, truth, temps, offset=50, gains=(0, 5, 10, 20, 30), exps=(0.000032, 1, 4, 10, 30), seed=0):
    rng = np.random.default_rng(seed)
    i = 0
    for night, Tn in enumerate(temps):
        d = tmp_path / f"sweeps/2026120{night + 1}"
        d.mkdir(parents=True, exist_ok=True)
        for g in gains:
            for t in exps:
                T = Tn + 0.1 * (i % 7)
                i += 1
                n = 20 if t < 0.01 else 8
                key = darks.dark_key("RAW16", 1, "full", t * 1000, g) + f"_o{offset}"
                fitsio.write(d / f"dark_{key}.fits", master(truth, g, t, T, n, rng), [("CCD-TEMP", T), ("NCOMBINE", n), ("OFFSET", offset)])
    return tmp_path / "sweeps"


def test_recovers_a_known_sensor(tmp_path):
    truth = sensor()
    d = write_sweep(tmp_path, truth, temps=(18.0, 26.0))
    ms = darkmodel.scan(d)
    assert len(ms) == 50 and all(m.offset == 50 for m in ms)
    model = darkmodel.fit(ms, offset=50)
    assert model.td_fitted and model.td == pytest.approx(TD, abs=0.5)
    for g, k in K_TRUE.items():
        assert model.kgain(g) / model.kgain(0) == pytest.approx(k, rel=0.02)
    # a setting no master has: 7 s at 15 dB and 30 C
    a, s, D = truth
    k15 = math.exp(np.interp(15, [10, 20], np.log([K_TRUE[10], K_TRUE[20]])))
    want = a + k15 * s + k15 * 7 * 2 ** ((30 - T0) / TD) * D
    got = model.full_frame(7, 15, 30)
    hot = (D > 50) & (want < 60000)  # what a 16-bit camera can read (predictions stop at 65535)
    assert np.median(np.abs(got - want)[D <= 50]) < 8         # well under one frame's read noise (~40 x k)
    assert np.median(np.abs(got - want)[hot] / (want - a - k15 * s)[hot]) < 0.03
    assert "left-out masters" in model.report


def test_round_trip_and_settings(tmp_path):
    truth = sensor()
    model = darkmodel.fit(darkmodel.scan(write_sweep(tmp_path, truth, temps=(20.0,))), offset=50, validate_model=False)
    assert not model.td_fitted and model.td == darkmodel.DOUBLING_C
    p = model.save(darkmodel.model_path(tmp_path, 50))
    m2 = darkmodel.DarkModel.read(p)
    assert m2.offset == 50 and m2.bin_mode == model.bin_mode and np.array_equal(m2.D, model.D)
    full = model.full_frame(10, 10, 20)
    b2 = m2.predict("RAW16", 2, None, 10, 10, 20)
    assert b2.shape == (H // 2, W // 2) and b2[0, 0] == pytest.approx(full[:2, :2].sum(), rel=1e-5)
    x0, y0 = darkmodel.roi_origin((W, H), 1, 64, 32)
    roi = m2.predict("RAW8", 1, (x0, y0, 64, 32), 10, 10, 20)
    assert roi.shape == (32, 64) and roi[0, 0] == pytest.approx(full[y0, x0] / 256)


def test_bin_mode_from_a_binned_master(tmp_path):
    truth = sensor()
    d = write_sweep(tmp_path, truth, temps=(20.0,))
    full = darkmodel.fit(darkmodel.scan(d), offset=50, validate_model=False).full_frame(10, 10, 20.0)
    mean = full.reshape(H // 2, 2, W // 2, 2).mean(axis=(1, 3))
    fitsio.write(d / "20261201" / ("dark_" + darks.dark_key("RAW16", 2, "full", 10000, 10) + "_o50.fits"), mean,
                 [("CCD-TEMP", 20.0), ("NCOMBINE", 8)])
    assert darkmodel.fit(darkmodel.scan(d), offset=50, validate_model=False).bin_mode == "mean"


def test_refuses_a_clipped_bias_and_other_offsets(tmp_path):
    a, s, D = sensor()
    d = write_sweep(tmp_path, (a - 800 + 8, s, D), temps=(20.0,))  # bias at ~8: the noise clips at 0
    with pytest.raises(ValueError, match="clips at zero"):
        darkmodel.fit(darkmodel.scan(d), offset=50)
    with pytest.raises(ValueError, match="offset 60"):
        darkmodel.fit(darkmodel.scan(d), offset=60)


def test_erratic_hot_pixels_and_the_exposure_step(tmp_path):
    """As the ASI224MC: real exposures sit a step above the bias frames, and a few of the
    strongest hot pixels are erratic (3x at 5 dB). The gain curve follows the many steady ones;
    the step is fitted."""
    a, s, D = sensor()
    D.ravel()[np.argsort(D.ravel())[-90:-20]] = np.linspace(200, 900, 70)  # more steady hot pixels
    erratic = np.argsort(D.ravel())[-6:]
    step = 8.0  # RAW16 (0.5 counts in 12 bits)
    rng = np.random.default_rng(5)
    d = tmp_path / "sweeps/20261210"
    d.mkdir(parents=True)
    for g in K_TRUE:
        for t in (0.000032, 1, 4, 10, 30):
            n = 20 if t < 0.01 else 8
            m = master((a, s, D), g, t, T0, n, rng) + (step if t > 0.01 else 0)
            if g == 5:
                m.ravel()[erratic] = np.minimum(m.ravel()[erratic] + 2 * K_TRUE[g] * t * D.ravel()[erratic], 60000)
            key = darks.dark_key("RAW16", 1, "full", t * 1000, g) + "_o50"
            fitsio.write(d / f"dark_{key}.fits", m.astype(np.float32), [("CCD-TEMP", T0), ("NCOMBINE", n), ("OFFSET", 50)])
    model = darkmodel.fit(darkmodel.scan(tmp_path / "sweeps"), offset=50)
    for g, k in K_TRUE.items():
        assert model.kgain(g) == pytest.approx(k, rel=0.02), g
    assert model.e is not None and np.median(model.e) == pytest.approx(step, abs=1.0)
    pred = model.full_frame(7, 10, T0)
    steady = np.ones(D.size, bool)
    steady[erratic] = False
    want = (a + K_TRUE[10] * s + K_TRUE[10] * 7 * D + step).ravel()
    assert np.median(np.abs(pred.ravel() - want)[steady]) < 15


def test_dark_signal_that_does_not_cool(tmp_path):
    """Part of the dark signal (glow, readout) stays when the sensor cools, as on the
    ASI224MC: with sweeps at 26, 18 and 10 C the model separates it (G) from the thermal part,
    finds Td, and predicts a colder night (4 C) for which a purely thermal model is far off."""
    a, s, D = sensor()
    G = np.full((H, W), 3.0, np.float32)  # RAW16 / s at 0 dB, every pixel
    G[:12, -12:] += 25.0                   # a glowing corner
    rng = np.random.default_rng(9)
    for night, Tn in enumerate((26.0, 18.0, 10.0)):
        d = tmp_path / f"sweeps/2026121{night}"
        d.mkdir(parents=True)
        for g in K_TRUE:
            for t in (0.000032, 1, 4, 10, 30):
                T = Tn + 0.2 * (t > 1)
                n = 20 if t < 0.01 else 8
                m = master((a, s, D), g, t, T, n, rng) + K_TRUE[g] * t * G
                key = darks.dark_key("RAW16", 1, "full", t * 1000, g) + "_o50"
                fitsio.write(d / f"dark_{key}.fits", m.astype(np.float32), [("CCD-TEMP", T), ("NCOMBINE", n), ("OFFSET", 50)])
    model = darkmodel.fit(darkmodel.scan(tmp_path / "sweeps"), offset=50)
    assert model.G is not None and model.td_fitted and model.td == pytest.approx(TD, abs=0.5)
    assert "not thermal" in model.describe()
    T, g, t = 4.0, 20, 30
    want = a + K_TRUE[g] * s + K_TRUE[g] * t * (2 ** ((T - T0) / TD) * D + G)
    pred = model.full_frame(t, g, T)
    sig = want - (a + K_TRUE[g] * s)
    assert np.median(np.abs(pred - want) / sig) < 0.05
    corner = np.zeros((H, W), bool)
    corner[:12, -12:] = True
    assert np.median(np.abs(pred - want)[corner] / sig[corner]) < 0.05
    # two temperatures leave Td open: no G then
    two = [m for m in darkmodel.scan(tmp_path / "sweeps") if m.temp > 15]
    assert darkmodel.fit(two, offset=50, validate_model=False).G is None



def test_level_offsets_by_gain(tmp_path):
    """The ASI224MC's levels miss a + k s + step by gain, alike in every session (+0.4 counts at
    5 dB, -0.37 for 10 dB biases but +0.1 for its exposures): per-gain offsets take them."""
    truth = sensor()
    boff = {0: 0.0, 5: 0.0, 10: 6.0, 20: -30.0, 30: 0.0}     # bias frames, RAW16
    eoff = {0: 0.0, 5: 8.0, 10: -6.0, 20: -30.0, 30: 10.0}   # exposed frames
    rng = np.random.default_rng(0)
    d = tmp_path / "sweeps"
    i = 0
    for night, Tn in enumerate((18.0, 26.0)):
        dd = d / f"2026120{night + 1}"
        dd.mkdir(parents=True)
        for g in K_TRUE:
            for t in (0.000032, 1, 4, 10, 30):
                T = Tn + 0.1 * (i % 7)
                i += 1
                n = 20 if t < 0.01 else 8
                f = master(truth, g, t, T, n, rng) + (eoff[g] if t > 0.01 else boff[g])
                key = darks.dark_key("RAW16", 1, "full", t * 1000, g) + "_o50"
                fitsio.write(dd / f"dark_{key}.fits", f.astype(np.float32), [("CCD-TEMP", T), ("NCOMBINE", n), ("OFFSET", 50)])
    model = darkmodel.fit(darkmodel.scan(d), offset=50, validate_model=False)
    a, s, D = truth
    cold = D <= 50

    def miss(m, g, t):
        want = a + K_TRUE[g] * s + K_TRUE[g] * t * D + (eoff[g] if t > 0.01 else boff[g])
        return abs(float(np.median((m.full_frame(t, g, T0) - want)[cold])))
    for g in K_TRUE:
        assert miss(model, g, 0.000032) < 2.0 and miss(model, g, 10) < 2.0, g
    plain = dataclasses.replace(model, b=None, be=None)
    assert max(miss(plain, g, t) for g in K_TRUE for t in (0.000032, 10)) > 5.0
    back = darkmodel.DarkModel.read(model.save(tmp_path / "m.npz"))
    assert back.be is not None and len(back.b) == 5 and "level by gain" in back.describe()


def test_sub_second_mode_glow(tmp_path):
    """Under 1 s ZWO cameras read out in another mode, with a glow at the bottom that rises over
    ~0.1 s and then slowly (the ASI224MC: ~7 counts at 999 ms, 20 dB; none at 1000 ms), and per
    k twice as strong from some gain on (the ASI224MC: between 6 and 7 dB; here from 10 dB)."""
    truth = sensor()
    a, s, D = truth
    P = np.zeros((H, W), np.float32)
    P[-12:] = np.linspace(0, 60, 12)[:, None]   # RAW16 at 0 dB, the bottom rows
    Q = 0.5 * P                                 # per s
    tau = 0.08
    rng = np.random.default_rng(0)
    d = tmp_path / "sweeps"
    i = 0
    for night, Tn in enumerate((18.0, 26.0)):
        dd = d / f"2026120{night + 1}"
        dd.mkdir(parents=True)
        for g in K_TRUE:
            for t in (0.000032, 0.01, 0.03, 0.1, 0.3, 0.999, 1, 4, 10, 30):
                T = Tn + 0.1 * (i % 7)
                i += 1
                n = 20 if t < 0.01 else 8
                f = master(truth, g, t, T, n, rng)
                if t < 1:
                    f = f + K_TRUE[g] * (1 + (g >= 10)) * (P * (1 - math.exp(-t / tau)) + Q * t)
                key = darks.dark_key("RAW16", 1, "full", t * 1000, g) + "_o50"
                fitsio.write(dd / f"dark_{key}.fits", f.astype(np.float32), [("CCD-TEMP", T), ("NCOMBINE", n), ("OFFSET", 50)])
    model = darkmodel.fit(darkmodel.scan(d), offset=50, validate_model=False)
    assert model.P is not None and 0.04 < model.tau < 0.16
    assert len(model.P) == 2 and model.regime(5) == 0 and model.regime(7) == 0 and model.regime(10) == 1 and model.regime(30) == 1
    bottom = np.zeros((H, W), bool)
    bottom[-6:] = True
    for g in (5, 20):
        for t in (0.05, 0.5, 0.999, 1.0, 2.0):  # 50 and 500 ms: no master
            k = K_TRUE[g]
            glow = k * (1 + (g >= 10)) * (P * (1 - math.exp(-t / tau)) + Q * t) if t < 1 else 0
            want = a + k * s + k * t * 2 ** ((22 - T0) / TD) * D + glow
            miss = model.full_frame(t, g, 22) - want
            assert abs(float(np.median(miss[bottom & (D <= 50)]))) < 0.03 * k * 120 + 3, (g, t)
    back = darkmodel.DarkModel.read(model.save(tmp_path / "m.npz"))
    assert back.long_s == darkmodel.LONG_MODE_S and back.tau == model.tau and "changing at 10 dB" in back.describe()
    assert np.array_equal(back.full_frame(0.5, 20, 22), model.full_frame(0.5, 20, 22))


def test_fit_progress(tmp_path):
    """The fit reports its stages as it goes and its time at the end."""
    d = write_sweep(tmp_path, sensor(), temps=(18.0, 26.0))
    seen = []
    model = darkmodel.fit(darkmodel.scan(d), offset=50, progress=darkmodel.FitProgress(seen.append))
    stages = [x.split(": ", 1)[1].split(" (")[0] for x in seen]
    assert stages[0] == "reading the masters" and "full fit" in stages and stages[-1] == "leave-one-out check"
    assert all(x.startswith("fitting the dark model: ") and "min so far" in x for x in seen)
    assert "fitted in" in model.report

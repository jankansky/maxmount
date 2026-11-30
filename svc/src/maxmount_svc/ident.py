# SPDX-License-Identifier: GPL-3.0-or-later
"""System identification of a mount axis: frequency responses measured with a periodic
multisine, the axis's inertia and mechanical modes, loop margins, and notch filters in the
form the Technosoft drive stores them.

Measurement (mount-rt Excite): the drive's own loops hold the axis while mount-rt adds a
multisine to its position command. Each tone is a harmonic of one period, so the steady
periods are averaged at the excited frequencies, and every response is taken relative to the
excitation. That works with the loop closed: noise and disturbances that are not correlated
with the excitation average out.

From the averaged spectra of excitation r, load position y, motor position m and torque u:
  plant (load)   G_load  = Y / U   torque -> load-encoder angle
  plant (motor)  G_motor = M / U   torque -> motor-encoder angle (the speed loop's feedback)
  closed loop    T       = Y / R   commanded -> actual position (feedback and feedforward)
The drive's velocity and acceleration feedforward act on the command too, so T does not give
the feedback loop gain; margins come from the measured plant and a model of the controller.
For a rigid body G = -1 / (J w^2), so |G| w^2 is flat at 1/J; resonances show as peaks above
that line and antiresonances as dips. Notches are RBJ biquads at the drive's slow-loop rate,
the same coefficients EasyMotion writes (hardware/README.md).
"""
from __future__ import annotations

import math
import struct
import threading
import time
from dataclasses import dataclass, field

import numpy as np

ARCSEC = math.pi / 180 / 3600
EXCITING = 1 << 5  # axis telemetry flags bit5


@dataclass
class IdentSpec:
    axis: str
    amplitude_arcsec: float = 60.0  # approximate peak of the excitation
    f_lo_hz: float = 1.0
    f_hi_hz: float = 450.0
    period_s: float = 1.0           # frequency resolution = 1 / period
    periods: int = 8                # steady periods averaged (plus one in, one out)
    # Amplitude flat below the corner, ~1/f^2 above: keeps the acceleration (and the torque a
    # drive with acceleration feedforward asks for) from growing as f^2 into saturation.
    corner_hz: float = 30.0


@dataclass
class AxisScale:
    counts_per_rad: float           # load encoder
    motor_counts_per_rad: float     # motor encoder, per load radian (0 = no motor encoder)
    torque_nm_per_unit: float | None  # torque_actual -> N m (None: drive units)


def axis_scale(axis_info: dict, raw_doc: dict | None = None) -> AxisScale:
    """Scaling from the system file's axis entry: counts_per_rev, motor_counts_per_rev
    (top level, else sim.motor_counts_per_rev) and torque_nm_per_unit (else sim.servo
    rated_torque / 1000, the simulator's per-mille units)."""
    a = raw_doc or {}
    sim = a.get("sim") or {}
    cpr = float(axis_info.get("counts_per_rev") or a.get("counts_per_rev") or 0)
    if cpr <= 0:
        raise ValueError(f"axis {axis_info.get('name')}: counts_per_rev is not set (not commissioned)")
    mcpr = float(a.get("motor_counts_per_rev") or sim.get("motor_counts_per_rev") or 0)
    tq = a.get("torque_nm_per_unit")
    if tq is None and (sim.get("servo") or {}).get("rated_torque"):
        tq = float(sim["servo"]["rated_torque"]) / 1000.0
    return AxisScale(cpr / (2 * math.pi), mcpr / (2 * math.pi), None if tq is None else float(tq))


# -- recording -------------------------------------------------------------------------------
class RawRecorder:
    """Collects one axis's every-cycle telemetry from MountClient.raw_subscriber."""

    def __init__(self, axis: str):
        self.axis = axis
        self._lock = threading.Lock()
        self._rows: list[tuple] = []

    def __call__(self, batch) -> None:
        rows = []
        for s in batch.samples:
            for a in s.axes:
                if a.axis == self.axis:
                    rows.append((s.cycle, s.t_ns, a.flags, a.excitation_rad, a.cmd_position_rad, a.act_position_rad,
                                 a.motor_position_counts, a.torque_actual, a.velocity_actual))
                    break
        with self._lock:
            self._rows.extend(rows)

    def exciting_seen(self) -> bool:
        with self._lock:
            return any(r[2] & EXCITING for r in self._rows[-200:])

    def count(self) -> int:
        with self._lock:
            return len(self._rows)

    def arrays(self) -> dict[str, np.ndarray]:
        with self._lock:
            rows = sorted(set(self._rows))
        if not rows:
            return {}
        a = np.array(rows, dtype=float)
        names = ("cycle", "t_ns", "flags", "exc", "cmd", "act", "motor", "torque", "vel")
        out = {n: a[:, i] for i, n in enumerate(names)}
        out["flags"] = out["flags"].astype(int)
        out["motor"] = np.array([r[6] for r in rows], dtype=np.int64)
        return out


# -- analysis --------------------------------------------------------------------------------
def _unwrap32(c: np.ndarray) -> np.ndarray:
    """Raw 32-bit drive counts -> continuous int64."""
    d = np.diff(c.astype(np.int64))
    d = (d + 2**31) % 2**32 - 2**31
    return np.concatenate([[int(c[0])], int(c[0]) + np.cumsum(d)])


def _finite(x) -> list:
    """JSON-safe: inf / nan (unusable points) -> 9.99."""
    return np.where(np.isfinite(x), x, 9.99).round(5).tolist()


def _db(x):
    return 20 * np.log10(np.maximum(np.abs(x), 1e-300))


def _deg(x):
    return np.degrees(np.unwrap(np.angle(x)))


def biquad_notch(f_hz: float, q: float, fs_hz: float) -> dict:
    """RBJ notch; a1, a2, b0, b1, b2 with a0 = 1 (the iPOS BiQuad layout)."""
    w = 2 * math.pi * f_hz / fs_hz
    al = math.sin(w) / (2 * q)
    a0 = 1 + al
    return {"a1": -2 * math.cos(w) / a0, "a2": (1 - al) / a0, "b0": 1 / a0, "b1": -2 * math.cos(w) / a0, "b2": 1 / a0}


def float_hex(x: float) -> str:
    """IEEE-754 single as the drive stores it (parameters.cfg shows these as 0x... values)."""
    return "0x" + struct.pack(">f", x).hex().upper()


def biquad_response(c: dict, f_hz: np.ndarray, fs_hz: float) -> np.ndarray:
    z = np.exp(1j * 2 * np.pi * f_hz / fs_hz)
    return (c["b0"] + c["b1"] / z + c["b2"] / z**2) / (1 + c["a1"] / z + c["a2"] / z**2)


def _features(f: np.ndarray, n: np.ndarray, rel: np.ndarray, kind: str, min_db: float = 8.0,
              good_rel: float = 0.12) -> list[dict]:
    """Resonances (kind='res': peaks) or antiresonances ('anti': dips) of n(f) in dB.

    The local trend is a straight line in dB vs log f, fitted to the well-measured points
    (rel < good_rel) within +-1/2 octave, leaving out +-1/12 octave around the candidate, so a
    slope (e.g. above a resonance) is not a feature. A peak must itself be well measured; the
    bottom of a dip rarely is (the axis hardly moves there), so a dip is taken from the
    3-point median of all points and needs well-measured shoulders instead. Frequency by
    parabolic interpolation, Q from the -3 dB width; broad humps (Q < 1) and spikes narrower
    than three bins are rejected."""
    good = rel < good_rel
    if kind == "res":  # peaks: among well-measured points only (a drive notch zeroes its own bin)
        f, s = f[good], n[good]
        good = np.ones(len(f), bool)
    else:
        s = -np.array([np.median(n[max(0, i - 1):i + 2]) for i in range(len(n))])
    out = []
    f_lo, f_hi = (float(f.min()) * 1.03, float(f.max()) / 1.03) if len(f) else (0.0, 0.0)
    for i in range(1, len(f) - 1):
        if not (s[i] >= s[i - 1] and s[i] > s[i + 1]):
            continue
        if not f_lo <= f[i] <= f_hi:
            continue  # the band edges, where the excitation ends, are not trusted
        oct_ = np.abs(np.log2(f / f[i]))
        band = (oct_ < 0.5) & (oct_ > 1 / 12) & good
        if band.sum() < 5:
            continue
        if kind == "anti" and (band.sum() < 0.3 * ((oct_ < 0.5) & (oct_ > 1 / 12)).sum()
                               or (band & (f < f[i])).sum() < 3 or (band & (f > f[i])).sum() < 3):
            continue  # a dip needs well-measured shoulders on both sides
        c1, c0 = np.polyfit(np.log(f[band]), s[band], 1)
        prom = s[i] - (c0 + c1 * math.log(f[i]))
        if prom < min_db:
            continue
        # parabolic interpolation in log f
        x = np.log(f[i - 1:i + 2])
        y = s[i - 1:i + 2]
        den = (x[0] - x[1]) * (x[0] - x[2]) * (x[1] - x[2])
        a = (x[2] * (y[1] - y[0]) + x[1] * (y[0] - y[2]) + x[0] * (y[2] - y[1])) / den if den else 0.0
        b = (x[2] ** 2 * (y[0] - y[1]) + x[1] ** 2 * (y[2] - y[0]) + x[0] ** 2 * (y[1] - y[2])) / den if den else 0.0
        fp = float(math.exp(-b / (2 * a))) if a < 0 and f[i - 1] <= math.exp(-b / (2 * a)) <= f[i + 1] else float(f[i])
        lo = i
        while lo > 0 and s[lo] > s[i] - 3:
            lo -= 1
        hi = i
        while hi < len(f) - 1 and s[hi] > s[i] - 3:
            hi += 1
        width = float(f[hi] - f[lo])
        if hi - lo < 3:
            continue  # one or two bins wide: a spike (an excitation or quantization artefact), not a mode
        q = fp / width if width > 0 else 50.0
        if q < 1.0:
            continue
        q = min(q, 50.0)
        out.append({"freq_hz": round(fp, 2), "prominence_db": round(float(prom), 1), "q": round(q, 2),
                    "zeta": round(1 / (2 * q), 4)})
    out.sort(key=lambda d: -d["prominence_db"])
    kept: list[dict] = []
    for d in out:
        if all(abs(math.log2(d["freq_hz"] / k["freq_hz"])) > 1 / 8 for k in kept):
            kept.append(d)
    return sorted(kept, key=lambda d: d["freq_hz"])


def _margins(f: np.ndarray, L: np.ndarray) -> dict:
    mag = np.abs(L)
    ph = np.degrees(np.unwrap(np.angle(L)))
    out = {"crossover_hz": None, "phase_margin_deg": None, "gain_margin_db": None, "phase_crossover_hz": None}
    idx = np.where((mag[:-1] >= 1) & (mag[1:] < 1))[0]
    if len(idx):
        i = idx[0]
        t = (0 - math.log(mag[i])) / (math.log(mag[i + 1]) - math.log(mag[i]))
        fc = math.exp(math.log(f[i]) + t * (math.log(f[i + 1]) - math.log(f[i])))
        pc = ph[i] + t * (ph[i + 1] - ph[i])
        out["crossover_hz"] = round(fc, 2)
        out["phase_margin_deg"] = round(float((pc + 360) % 360 - 180), 1)
    # phase crossover: wrapped phase passes -180
    wr = (ph + 180) % 360 - 180
    jdx = np.where(np.abs(np.diff(wr)) > 300)[0]
    for j in jdx:
        if f[j] > (out["crossover_hz"] or 0):
            out["phase_crossover_hz"] = round(float(f[j]), 2)
            out["gain_margin_db"] = round(float(-_db(mag[j])), 1)
            break
    return out


def _tracking(f: np.ndarray, T: np.ndarray) -> dict:
    """Closed-loop bandwidth (first -3 dB crossing of |T|) and peaking."""
    mag = _db(T)
    below = np.flatnonzero(mag < -3)
    bw = float(f[below[0]]) if len(below) else None
    i = int(np.argmax(mag))
    return {"bandwidth_hz": None if bw is None else round(bw, 2), "peak_db": round(float(mag[i]), 2),
            "peak_hz": round(float(f[i]), 2)}


def analyse(rec: dict[str, np.ndarray], spec: IdentSpec, scale: AxisScale, dt: float) -> dict:
    """Frequency responses and features from a recording (RawRecorder.arrays())."""
    n = int(round(spec.period_s / dt))
    ex = np.flatnonzero(rec["flags"] & EXCITING)
    if len(ex) < n * (spec.periods + 2) * 0.98:
        raise ValueError(f"excitation recorded for {len(ex)} cycles, expected {n * (spec.periods + 2)}")
    start = int(ex[0])
    cyc = rec["cycle"]
    total = n * (spec.periods + 2)
    if start + total > len(cyc) or cyc[start + total - 1] - cyc[start] != total - 1:
        missing = int(cyc[min(start + total, len(cyc)) - 1] - cyc[start] + 1 - min(total, len(cyc) - start))
        raise ValueError(f"telemetry has gaps during the excitation ({missing} cycles missing): "
                         "check zenoh.publish_raw and the network")
    seg = slice(start + n, start + n * (spec.periods + 1))  # steady periods only
    r = rec["exc"][seg]
    y = rec["act"][seg]
    m_all = _unwrap32(rec["motor"]) / scale.motor_counts_per_rad if scale.motor_counts_per_rad else None
    u = rec["torque"][seg] * (scale.torque_nm_per_unit or 1.0)
    P = spec.periods

    def spectra(x):
        X = np.fft.rfft(x.reshape(P, n), axis=1) / n
        return X  # (P, n/2+1)

    R, Y, U = spectra(r), spectra(y - y.mean()), spectra(u - u.mean())
    Ra = R.mean(0)
    # Excited bins. The excitation is exact (no noise), so even strongly shaped tones stand
    # far above the numerical floor of the others.
    k = np.flatnonzero(np.abs(Ra) > 1e-7 * np.abs(Ra).max())
    k = k[k > 0]
    f = k / (n * dt)
    Ya, Ua = Y.mean(0)[k], U.mean(0)[k]
    Rk = Ra[k]
    out: dict = {"axis": spec.axis, "dt": dt, "fs_hz": 1 / dt, "spec": spec.__dict__, "freq_hz": f.tolist(),
                 "torque_units": "N m" if scale.torque_nm_per_unit else "drive units"}

    def frf(num, den, Num_p, Den_p):
        H = num / den
        # per-period ratios -> relative scatter (a quality measure per frequency)
        Hp = Num_p[:, k] / np.where(np.abs(Den_p[:, k]) > 0, Den_p[:, k], np.nan)
        rel = np.nanstd(np.abs(Hp), axis=0) / np.maximum(np.abs(H), 1e-300) / math.sqrt(P)
        return H, rel

    T, T_rel = frf(Ya, Rk, Y, R)
    G, G_rel = frf(Ya, Ua, Y, U)
    # Torque dropouts: a drive notch removes the torque at its own frequency, which makes
    # Y / U meaningless there (and consistently so, so the scatter does not show it). Bins
    # whose torque is far below its neighbours' are marked unusable.
    au = np.abs(Ua)
    loc = np.array([np.median(au[np.abs(np.log2(f / fi)) < 1 / 6]) for fi in f])
    dropout = au < 0.2 * loc
    G_rel = np.where(dropout, np.inf, G_rel)
    out["torque_dropouts_hz"] = [round(float(x), 1) for x in f[dropout]]

    # Encoder resolution floor. Without noise to dither it, an encoder's quantization error
    # repeats exactly every period, so period-to-period scatter cannot reveal it. Its RMS is
    # q / sqrt(12) for a count of q rad, spread over the n bins of a period: a bin is usable
    # only where the averaged motion is well above that.
    # An encoder whose reading has noise of a few tenths of a count or more is dithered: its
    # quantization error is random and averages out like any noise, and the floor does not
    # apply. The noise is measured as the scatter about the period average, in counts.
    def dithered(x, counts_per_rad):
        resid = x.reshape(P, n) - x.reshape(P, n).mean(0)
        return float(np.std(resid) * counts_per_rad) >= 0.3

    def floor(counts_per_rad):
        return 5.0 * (1.0 / counts_per_rad / math.sqrt(12)) / math.sqrt(n)

    out["dithered"] = {"load": dithered(y, scale.counts_per_rad)}
    if not out["dithered"]["load"]:
        G_rel = np.where(np.abs(Ya) < floor(scale.counts_per_rad), np.inf, G_rel)
    out["closed_loop"] = {"mag_db": _db(T).tolist(), "phase_deg": _deg(T).tolist(), "rel_err": _finite(T_rel)}
    out["plant_load"] = {"mag_db": _db(G).tolist(), "phase_deg": _deg(G).tolist(), "rel_err": _finite(G_rel)}
    feedback = G
    if m_all is not None:
        mm = m_all[seg]
        M = spectra(mm - mm.mean())
        Ma = M.mean(0)[k]
        Gm, Gm_rel = frf(Ma, Ua, M, U)
        out["dithered"]["motor"] = dithered(mm, scale.motor_counts_per_rad)
        below = np.zeros(len(k), bool) if out["dithered"]["motor"] else np.abs(Ma) < floor(scale.motor_counts_per_rad)
        Gm_rel = np.where(dropout | below, np.inf, Gm_rel)
        out["plant_motor"] = {"mag_db": _db(Gm).tolist(), "phase_deg": _deg(Gm).tolist(), "rel_err": _finite(Gm_rel)}
        feedback = Gm
    out["tracking"] = _tracking(f, T)

    # Inertia: |G| w^2 is 1/J where the axis moves as a rigid body; take the median over the
    # lowest decade that is measured well.
    w2 = (2 * np.pi * f) ** 2
    acc = np.abs(G) * w2
    good = G_rel < 0.2
    low = good & (f <= f[0] * 10) if (good & (f <= f[0] * 10)).sum() >= 5 else good
    jinv = float(np.median(acc[low])) if low.any() else float("nan")
    out["inertia"] = round(1 / jinv, 5) if jinv > 0 else None
    out["inertia_units"] = "kg m^2" if scale.torque_nm_per_unit else "drive units"
    # Modes on the normalised accelerance |G| w^2 J (0 dB for a rigid body), from each encoder,
    # using only well-measured points. A coarse encoder (e.g. a motor encoder behind a 5:1
    # reduction) resolves little at high frequency; the finer one then carries the modes.
    jj = out["inertia"] or 1.0
    per_encoder = {"load": (G, G_rel)}
    if "plant_motor" in out:
        per_encoder["motor"] = (feedback, Gm_rel)
    modes = {}
    for name, (H, rel) in per_encoder.items():
        acc_db = _db(np.abs(H) * w2 * jj)
        modes[name] = {"resonances": _features(f, acc_db, rel, "res"),
                       "antiresonances": _features(f, acc_db, rel, "anti", 12.0),
                       "accelerance_db": acc_db.tolist(), "good_fraction": round(float((rel < 0.12).mean()), 3)}
    out["modes"] = modes

    def merged(key):
        allf = [dict(d, encoder=name) for name, m in modes.items() for d in m[key]]
        allf.sort(key=lambda d: -d["prominence_db"])
        kept: list[dict] = []
        for d in allf:
            if all(abs(math.log2(d["freq_hz"] / k["freq_hz"])) > 1 / 8 for k in kept):
                kept.append(d)
        return sorted(kept, key=lambda d: d["freq_hz"])

    res = merged("resonances")
    out["resonances"] = res
    out["antiresonances"] = merged("antiresonances")
    # Notch suggestions for resonances below 0.45 fs.
    fs = 1 / dt
    notches = []
    for d in res:
        if d["freq_hz"] < 0.45 * fs:
            qn = round(min(max(d["q"] / 2, 0.7), 5.0), 2)  # wider than the mode: tolerant of drift
            c = biquad_notch(d["freq_hz"], qn, fs)
            notches.append({"freq_hz": d["freq_hz"], "q": qn, "coeffs": {kk: round(v, 6) for kk, v in c.items()},
                            "ipos_hex": {kk.upper(): float_hex(v) for kk, v in c.items()}})
    out["notches"] = notches
    # Saturation: a torque that sits at its extreme for a while (flat tops) means the drive
    # was clipping, which spreads distortion over every frequency: lower the amplitude.
    ut = rec["torque"][seg]
    peak = float(np.max(np.abs(ut)))
    sat = float(np.mean(np.abs(ut) >= 0.995 * peak)) if peak > 0 else 0.0
    out["torque_peak"] = round(peak * (scale.torque_nm_per_unit or 1.0), 4)
    out["saturated_fraction"] = round(sat, 4)
    out["warnings"] = []
    if sat > 0.005:
        out["warnings"].append(f"torque at its peak for {100 * sat:.1f}% of the time: the drive was probably limiting; "
                               "lower the amplitude or the corner frequency")
    out["samples"] = int(len(r))
    out["periods"] = P
    out["mean_rel_err"] = round(float(np.median(G_rel)), 4)
    return out


# -- running ---------------------------------------------------------------------------------
@dataclass
class Job:
    id: int
    spec: IdentSpec
    state: str = "running"
    progress: str = "starting"
    percent: int = 0
    result: dict | None = None
    file: str = ""
    started: float = field(default_factory=time.time)


def run(client, spec: IdentSpec, scale: AxisScale, dt: float, say=lambda msg, pct=None: None,
        hold=None, abort: threading.Event | None = None) -> dict:
    """Excite one enabled axis through mount-rt and analyse it. hold(): stop any trajectory
    first (mount-svc 'hold'). Raises on any problem (the axis is left as it was)."""
    t = client.telemetry(timeout=3.0, fresh=True)
    ax = next((a for a in t.axes if a.axis == spec.axis), None)
    if ax is None:
        raise ValueError(f"no axis '{spec.axis}' in mount-rt telemetry")
    from .proto import mpb

    if ax.state != mpb.DRIVE_STATE_OPERATION_ENABLED:
        raise ValueError(f"{spec.axis} is not enabled: enable it first")
    if hold:
        say("holding the mount", 2)
        hold()
        time.sleep(1.0)
    n = int(round(spec.period_s / dt))
    total_s = n * (spec.periods + 2) * dt
    rec = RawRecorder(spec.axis)
    sub = client.raw_subscriber(rec)
    try:
        time.sleep(0.5)
        if rec.count() == 0:
            raise RuntimeError("no raw telemetry from mount-rt (zenoh.publish_raw must be true)")
        ok, msg = client.excite(spec.axis, spec.amplitude_arcsec * ARCSEC, spec.f_lo_hz, spec.f_hi_hz, n, spec.periods,
                                spec.corner_hz)
        if not ok:
            raise RuntimeError(f"mount-rt refused the excitation: {msg}")
        t0 = time.time()
        while time.time() - t0 < total_s + 2.0:
            if abort is not None and abort.is_set():
                client.stop_excitation(spec.axis)
                raise RuntimeError("aborted")
            el = time.time() - t0
            say(f"exciting {spec.axis}: {el:.0f} of {total_s:.0f} s", 5 + int(85 * min(1.0, el / total_s)))
            if el > 1.0 and not rec.exciting_seen() and el < total_s:
                tt = client.telemetry(timeout=1.0)
                a2 = next((a for a in tt.axes if a.axis == spec.axis), None)
                if a2 is None or not (a2.flags & EXCITING):
                    raise RuntimeError(f"{spec.axis}: excitation stopped (axis disabled, stopping or tripped?)")
            if el > total_s and not rec.exciting_seen():
                break
            time.sleep(0.25)
        time.sleep(0.3)
    finally:
        try:
            sub.undeclare()
        except Exception:  # noqa: BLE001
            pass
    say("analysing", 92)
    return analyse(rec.arrays(), spec, scale, dt)

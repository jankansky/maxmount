# SPDX-License-Identifier: GPL-3.0-or-later
"""Controller design for a mount axis from its measured frequency response (ident.py).

1. Plant model. A rigid inertia plus the identified modes and a small delay, fitted to the
   well-measured points of the torque -> position responses (both encoders share the inertia,
   mode frequencies and damping; each has its own mode participations):
       G(w) = e^(-jw tau) / J * ( -1/w^2 + sum_i p_i / (w_i^2 - w^2 + 2j zeta_i w_i w) )
   Linear least squares in 1/J and p_i/J for given (tau, w_i, zeta_i), searched over those.
   Where the motor encoder is too coarse to give its participations, a motor-side
   antiresonance below a mode gives them (single-mode: p = (w_r / w_a)^2 - 1).

2. Controller model: the drive's slow loop (as the iPOS and mount-rt's simulator run it), in z
   at the loop rate, with one sample from position to torque (the torque in a telemetry
   sample was computed from the previous sample's positions):
       v_ref  = (kp_pos + ki_pos I) (r - y_load) + speed_ff D r   D = (1 - 1/z) fs   (velocity)
       torque = F [ kv (1 + ki_speed I) (v_ref - D y_fb) + accel_ff J D^2 r ]
   y_fb is the motor encoder (dual loop) or the load encoder (speed_feedback = 'load': a PID on
   the load position, for a small motor behind a reduction). speed_ff: the speed feedforward
   (the iPOS KFFS; 0 in every setup archived so far, so the position error alone makes the
   cruise speed: a lag of speed / kp_pos).
                                                       I = 1 / ((1 - 1/z) fs)
   F: the BiQuad filters on the torque reference. Broken at the plant input:
       L = z^-d F kv (1 + ki I) (D G_fb + kp G_load)
       S = 1 / (1 + L)                      sensitivity (Ms = its peak)
       T = G_load z^-d F (kv (1 + ki I)(kp + speed_ff D) + accel_ff J D^2) / (1 + L)   command -> position
       Gd = G_load / (1 + L)                torque disturbance -> position (e.g. wind)

   The iPOS's other structure, a PID on the load position with no speed loop (EasyMotion's
   PositionControlType 0, as the el CAN drive runs), is structure 'pid':
       torque = F [ C e + accel_ff J D^2 r ]    e = r - y_load
       C = kp + ki I + kd Hd D                  Hd = 1 / (1 - a/z)  (the KDFP filter, a = KDFP / 32767)
       L = z^-d F C G_load,   T = G_load z^-d F (C + accel_ff J D^2) / (1 + L)
   As EasyMotion Studio II models it (AS_Autotuning.p_dpid: numerator Kp+Ki+Kd,
   -(1+a)Kp - a Ki - 2Kd, a Kp + Kd over (1 - 1/z)(1 - a/z)): the filter is not normalised, so
   the derivative's low-frequency gain is kd / (1 - a). That the derivative acts on the error
   (so on the reference too) is assumed. Its autotuning places the poles of J s^2 + C at
   (s + w)(s^2 + 2 zeta w s + w^2): kd = (2 zeta + 1) w J, kp = (2 zeta + 1) w^2 J, ki = w^3 J.

3. Design (for each speed feedback the axis has): speed-loop bandwidth f_v sets kv = J 2 pi f_v, ki = 2 pi f_v / 5 and
   kp_pos = 2 pi f_v / 4 (position loop a quarter of the speed loop); acceleration feedforward
   = J. Modes the loop would reach (|L| above -12 dB at the mode without filters) get notches;
   a low-pass is added where it helps the gain margin. The largest f_v meeting the phase
   margin, gain margin and peak sensitivity targets wins.

The model check: the current controller's predicted command -> position response is compared
with the measured one; a large difference means the model (or the delay) is wrong and the
design should not be trusted.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field

import numpy as np

from . import ident

GOOD_REL = 0.12


# -- filters ---------------------------------------------------------------------------------
def biquad(flt: dict, fs: float) -> dict:
    """A filter spec {type: notch|lowpass|coeffs, freq_hz, q, coeffs} -> b0 b1 b2 a1 a2."""
    t = flt.get("type", "notch")
    if t == "coeffs":
        return dict(flt["coeffs"])
    f, q = float(flt["freq_hz"]), float(flt.get("q", 0.707))
    w = 2 * math.pi * f / fs
    al = math.sin(w) / (2 * q)
    c = math.cos(w)
    a0 = 1 + al
    if t == "notch":
        return ident.biquad_notch(f, q, fs)
    if t == "lowpass":
        return {"b0": (1 - c) / 2 / a0, "b1": (1 - c) / a0, "b2": (1 - c) / 2 / a0, "a1": -2 * c / a0, "a2": (1 - al) / a0}
    raise ValueError(f"unknown filter type {t!r}")


def _filters_resp(filters: list[dict], f: np.ndarray, fs: float) -> np.ndarray:
    out = np.ones(len(f), complex)
    for flt in filters:
        out *= ident.biquad_response(biquad(flt, fs), f, fs)
    return out


# -- plant model -----------------------------------------------------------------------------
@dataclass
class Plant:
    inertia: float
    tau_s: float
    modes: list[dict]            # freq_hz, zeta, load, motor
    has_motor: bool
    fit_db: dict = field(default_factory=dict)  # rms model error (dB) per encoder
    notes: list[str] = field(default_factory=list)

    def resp(self, f: np.ndarray, which: str = "load") -> np.ndarray:
        w = 2 * np.pi * np.asarray(f, float)
        h = -1 / w**2 + 0j
        for m in self.modes:
            wi = 2 * math.pi * m["freq_hz"]
            p = m["load" if which == "load" or not self.has_motor else "motor"]
            h = h + p / (wi**2 - w**2 + 2j * m["zeta"] * wi * w)
        return h * np.exp(-1j * w * self.tau_s) / self.inertia


def two_mass_plant(motor_inertia: float, load_inertia: float, stiffness: float, zeta: float = 0.03,
                   tau_s: float = 0.0) -> Plant:
    """A motor and a load joined by a spring (a belt), both at the load side (kg m^2, N m/rad),
    torque on the motor, in this module's modal form: the rigid mode plus one mode at
    w_r = sqrt(k (1/Jm + 1/Jl)) with load participation -1 and motor participation Jl/Jm."""
    jt = motor_inertia + load_inertia
    fr = math.sqrt(stiffness * jt / (motor_inertia * load_inertia)) / (2 * math.pi)
    return Plant(inertia=jt, tau_s=tau_s, has_motor=True,
                 modes=[{"freq_hz": fr, "zeta": zeta, "load": -1.0, "motor": load_inertia / motor_inertia}])


def _complex(d: dict) -> np.ndarray:
    return 10 ** (np.asarray(d["mag_db"]) / 20) * np.exp(1j * np.radians(np.asarray(d["phase_deg"])))


def _merge(results: list[dict], key: str):
    """Measured response `key` over several measurements: per frequency the best-measured."""
    best: dict[float, tuple[complex, float]] = {}
    for r in results:
        if key not in r:
            continue
        H = _complex(r[key])
        rel = np.asarray(r[key]["rel_err"], float)
        for fi, h, e in zip(r["freq_hz"], H, rel):
            if fi not in best or e < best[fi][1]:
                best[fi] = (h, e)
    if not best:
        return np.array([]), np.array([], complex), np.array([])
    f = np.array(sorted(best))
    return f, np.array([best[x][0] for x in f]), np.array([best[x][1] for x in f])


def fit_plant(results: list[dict]) -> Plant:
    """Fits the model to one or more measurements of the same axis (e.g. a shaped full-band
    pass and a flat high-band pass)."""
    if not results:
        raise ValueError("no measurement")
    axes = {r["axis"] for r in results}
    if len(axes) != 1:
        raise ValueError(f"measurements of different axes: {sorted(axes)}")
    fl, Hl, el = _merge(results, "plant_load")
    fm, Hm, em = _merge(results, "plant_motor")
    gl = el < GOOD_REL
    gm = em < GOOD_REL if len(em) else np.zeros(0, bool)
    if gl.sum() < 10:
        raise ValueError("too few well-measured points to fit a model")
    has_motor = len(fm) > 0
    use_motor = has_motor and gm.sum() >= 15
    # Mode candidates: every resonance found, strongest first, deduplicated.
    cands = sorted((d for r in results for d in r.get("resonances", [])), key=lambda d: -d["prominence_db"])
    modes: list[dict] = []
    for d in cands:
        if all(abs(math.log2(d["freq_hz"] / m["freq_hz"])) > 1 / 8 for m in modes):
            modes.append({"freq_hz": float(d["freq_hz"]), "zeta": float(min(max(d["zeta"], 0.003), 0.3))})
    modes.sort(key=lambda m: m["freq_hz"])
    n = len(modes)
    # Fit where the model is needed: the loop's range (crossovers <= fs/8) with margin, and any
    # identified mode. Higher up, unmodelled dynamics (e.g. a belt resonance above the band
    # bending the response near Nyquist) would otherwise be absorbed into the inertia.
    fs_est = 1.0 / float(results[0].get("dt") or 1e-3)
    f_fit = max(fs_est / 4, 1.25 * max((m["freq_hz"] for m in modes), default=0.0))
    gl = gl & (fl <= f_fit)
    if len(gm):
        gm = gm & (fm <= f_fit)
    use_motor = has_motor and gm.sum() >= 15
    wl = 2 * np.pi * fl[gl]
    Hlg = Hl[gl]
    if use_motor:
        wm = 2 * np.pi * fm[gm]
        Hmg = Hm[gm]

    def solve(tau, fz):
        """Least squares for (1/J, load p_i/J, motor p_i/J); returns (residual, x)."""
        def phi(w):
            cols = [-1 / w**2 + 0j]
            for f_i, z_i in fz:
                wi = 2 * math.pi * f_i
                cols.append(1 / (wi**2 - w**2 + 2j * z_i * wi * w))
            return np.array(cols).T

        rows, rhs = [], []
        Pl = phi(wl)
        A = np.zeros((len(wl), 1 + n + (n if use_motor else 0)), complex)
        A[:, 0] = Pl[:, 0]
        A[:, 1:1 + n] = Pl[:, 1:]
        # Relative error, and equal weight per octave (bins are linear in f, so the many
        # high-frequency bins would otherwise outvote the few that fix the inertia).
        wgt = 1 / np.abs(Hlg) / np.sqrt(wl)
        rows.append(A * wgt[:, None])
        rhs.append(Hlg * np.exp(1j * wl * tau) * wgt)
        if use_motor:
            Pm = phi(wm)
            B = np.zeros((len(wm), A.shape[1]), complex)
            B[:, 0] = Pm[:, 0]
            B[:, 1 + n:] = Pm[:, 1:]
            wg2 = 1 / np.abs(Hmg) / np.sqrt(wm)
            rows.append(B * wg2[:, None])
            rhs.append(Hmg * np.exp(1j * wm * tau) * wg2)
        M = np.vstack(rows)
        y = np.concatenate(rhs)
        Mr = np.vstack([M.real, M.imag])
        yr = np.concatenate([y.real, y.imag])
        x, *_ = np.linalg.lstsq(Mr, yr, rcond=None)
        return float(np.linalg.norm(Mr @ x - yr)), x

    fz = [(m["freq_hz"], m["zeta"]) for m in modes]
    # The delay can be negative: a telemetry sample's torque acted during that cycle and its
    # position is from the end of it (a ZOH plant read half a sample later than usual).
    taus = np.linspace(-1.5e-3, 1.5e-3, 31)
    best_tau = min(taus, key=lambda t: solve(t, fz)[0])
    # Coordinate search over each mode's frequency and damping.
    for _ in range(2):
        for i in range(n):
            f0, z0 = fz[i]
            trials = [(f0 * s, z0) for s in np.linspace(0.97, 1.03, 13)] + [(f0, z0 * s) for s in np.geomspace(0.5, 2, 9)]
            fz[i] = min(trials, key=lambda t: solve(best_tau, fz[:i] + [t] + fz[i + 1:])[0])
        best_tau = min(np.linspace(best_tau - 2e-4, best_tau + 2e-4, 9), key=lambda t: solve(t, fz)[0])
    _, x = solve(best_tau, fz)
    # A collocated encoder (torque and sensor at the same place: an axis with one encoder, or
    # the motor encoder) sees every mode with a positive participation. A fitted mode that
    # comes out non-positive there is an artefact (e.g. next to a notch's torque dropout):
    # drop it and fit again.
    dropped: list[float] = []
    for _ in range(len(fz)):
        coll = x[1 + n:1 + 2 * n] if use_motor else (x[1:1 + n] if not has_motor else None)
        if coll is None or n == 0:
            break
        bad = [i for i in range(n) if coll[i] / x[0] <= 0.02]
        if not bad:
            break
        dropped += [round(fz[i][0], 1) for i in bad]
        fz = [m for i, m in enumerate(fz) if i not in bad]
        n = len(fz)  # solve() reads n when called
        best_tau = min(np.linspace(best_tau - 3e-4, best_tau + 3e-4, 13), key=lambda t: solve(t, fz)[0])
        _, x = solve(best_tau, fz)
    c0 = float(x[0])
    notes = [f"{f} Hz left out: not a physical mode for a collocated encoder (non-positive participation)"
             for f in dropped]
    if c0 <= 0:
        raise ValueError("the fit gives a negative inertia: the measurement does not show a rigid-body range")
    J = 1 / c0
    out_modes = []
    for i, (f_i, z_i) in enumerate(fz):
        pl = float(x[1 + i]) / c0
        pm = float(x[1 + n + i]) / c0 if use_motor else pl
        out_modes.append({"freq_hz": round(f_i, 2), "zeta": round(z_i, 4), "load": round(pl, 4), "motor": round(pm, 4)})
    if has_motor and not use_motor:
        # Motor participations from motor-side antiresonances (single-mode approximation).
        anti = sorted({round(d["freq_hz"], 2) for r in results for d in r.get("antiresonances", []) if d.get("encoder") == "motor"})
        for m in out_modes:
            below = [a for a in anti if a < m["freq_hz"]]
            if below:
                m["motor"] = round((m["freq_hz"] / below[-1]) ** 2 - 1, 3)
                notes.append(f"{m['freq_hz']} Hz: motor-side participation from the {below[-1]} Hz antiresonance "
                             "(the motor encoder is too coarse to measure it directly)")
            else:
                notes.append(f"{m['freq_hz']} Hz: motor-side participation unknown (taken as the load side's)")
    plant = Plant(round(J, 5), round(float(best_tau), 6), out_modes, has_motor, notes=notes)
    plant.fit_db["load"] = round(float(np.sqrt(np.mean(ident._db(plant.resp(fl[gl], "load") / Hlg) ** 2))), 2)
    if use_motor:
        plant.fit_db["motor"] = round(float(np.sqrt(np.mean(ident._db(plant.resp(fm[gm], "motor") / Hmg) ** 2))), 2)
    return plant


# -- the drive's gain registers ----------------------------------------------------------------
# The iPOS's gains in its internal units (hardware/commissioning.md, "The drive's gains in
# physical units", from EasyMotion Studio II): each register pair holds g = K 2^SFT / 32767;
#   speed PI     Iref = g_KPS e_v + sum g_KIS e_v        (current units; e_v counts per sample)
#   position PI  v_ref = g_KPP e_p + sum g_KIP e_p + reference increment   (e_p in counts)
#   feedforward  + g_KFFA x reference acceleration (counts per sample^2)
@dataclass
class DriveScale:
    kif: float        # current units per A (65520 / (2 Imax))
    kt: float         # N m per A
    counts_per_rad: float  # position units per rad of the speed loop's encoder (Kpf2)
    ts: float = 1e-3  # slow-loop sample time

    @property
    def kvf2(self) -> float:  # speed units (counts per sample) per rad/s
        return self.counts_per_rad * self.ts

    def full_ff(self, inertia: float) -> float:
        """g_KFFA for a feedforward of the whole inertia."""
        return inertia * self.kif / (self.kt * self.counts_per_rad * self.ts**2)


def unpack(k: int, sft: int) -> float:
    return k * 2.0**sft / 32767.0


def pack(g: float, max_sft: int = 14) -> tuple[int, int]:
    """g -> (mantissa, shift) as EasyMotion writes it: shift ceil(log2 g) for g > 1, else 0."""
    if not (g >= 0) or not math.isfinite(g):
        raise ValueError(f"gain {g} cannot be written")
    sft = max(0, math.ceil(math.log2(g))) if g > 1 else 0
    if sft > max_sft:
        raise ValueError(f"gain {g:g} needs a shift of {sft} (max {max_sft})")
    return min(32767, round(32767 * g / 2**sft)), sft


def controller_from_drive(regs: dict, ds: DriveScale, inertia: float, filters: list[dict] | None = None,
                          delay_samples: float = 2.2) -> "Controller":
    """The drive's registers (KPP SFTKPP KIP SFTKIP KPS SFTKPS KIS SFTKIS, optionally KFFA with
    SFTAFFW + SFTKFF and KFFS with SFTSFFW + SFTKFF; absent = 0, as in the drive) as an SI
    controller. The speed feedforward's gain is in counts per sample per counts per sample: 1 =
    the commanded speed. That SFTKFF shifts KFFS as well as KFFA is assumed (it is 0 here)."""
    g = {n: unpack(int(regs[n]), int(regs.get("SFT" + n, 0))) for n in ("KPP", "KIP", "KPS", "KIS")}
    gff = unpack(int(regs.get("KFFA", 0)), int(regs.get("SFTAFFW", 0)) + int(regs.get("SFTKFF", 0)))
    gfs = unpack(int(regs.get("KFFS", 0)), int(regs.get("SFTSFFW", 0)) + int(regs.get("SFTKFF", 0)))
    kv = g["KPS"] * ds.kvf2 / ds.kif * ds.kt
    return Controller(kp_pos=g["KPP"] / ds.ts, kv=kv, ki_speed=g["KIS"] / (g["KPS"] * ds.ts) if g["KPS"] else 0.0,
                      accel_ff=gff / ds.full_ff(inertia), filters=list(filters or []), delay_samples=delay_samples,
                      ki_pos=g["KIP"] / ds.ts**2, speed_ff=gfs)


def pid_from_drive(regs: dict, ds: DriveScale, inertia: float, filters: list[dict] | None = None,
                   delay_samples: float = 2.2) -> "Controller":
    """The iPOS position PID (KPP KIP KDP with their SFT shifts, KDFP; KFFA with SFTAFFW +
    SFTKFF; absent = 0) as an SI 'pid' controller. ds.counts_per_rad and ds.kt are at the load
    here: the load encoder, and the motor's torque constant times the gear ratio.
        current = g_KPP e + g_KIP sum(e) + g_KDP filtered (e_k - e_(k-1))   (e in counts)"""
    g = {n: unpack(int(regs.get(n, 0)), int(regs.get("SFT" + n, 0))) for n in ("KPP", "KIP", "KDP")}
    gff = unpack(int(regs.get("KFFA", 0)), int(regs.get("SFTAFFW", 0)) + int(regs.get("SFTKFF", 0)))
    per_rad = ds.counts_per_rad * ds.kt / ds.kif  # N m per rad for a gain of 1 count -> 1 current unit
    return Controller(kp_pos=0.0, kv=0.0, ki_speed=0.0, accel_ff=gff / ds.full_ff(inertia),
                      filters=list(filters or []), delay_samples=delay_samples, speed_feedback="load",
                      speed_ff=0.0, structure="pid", kp=g["KPP"] * per_rad, ki=g["KIP"] * per_rad / ds.ts,
                      kd=g["KDP"] * per_rad * ds.ts, d_pole=int(regs.get("KDFP", 0)) / 32767.0)


def controller_to_drive(c: "Controller", ds: DriveScale, inertia: float) -> dict:
    """An SI controller as the drive's register values."""
    gps = c.kv / ds.kt * ds.kif / ds.kvf2
    g = {"KPP": c.kp_pos * ds.ts, "KIP": c.ki_pos * ds.ts**2, "KPS": gps, "KIS": c.ki_speed * gps * ds.ts}
    out: dict = {}
    for n, v in g.items():
        out[n], out["SFT" + n] = pack(v)
    k, sft = pack(c.accel_ff * ds.full_ff(inertia), 22)
    out["KFFA"], out["SFTAFFW"], out["SFTKFF"] = k, min(sft, 11), max(0, sft - 11)
    k, sft = pack(c.speed_ff)
    sft -= out["SFTKFF"]  # the shared shift (assumed to apply to KFFS too)
    if sft < 0:
        k, sft = round(k / 2.0**-sft), 0
    out["KFFS"], out["SFTSFFW"] = k, sft
    out["scaled"] = {n: round(v, 6) for n, v in g.items()} | {"KFFA": round(c.accel_ff * ds.full_ff(inertia), 4),
                                                               "KFFS": round(c.speed_ff, 6)}
    return out


# -- controller and loop ---------------------------------------------------------------------
@dataclass
class Controller:
    kp_pos: float          # 1/s
    kv: float              # torque per rad/s (N m s / rad, or drive units)
    ki_speed: float        # 1/s
    accel_ff: float = 1.0  # x inertia
    filters: list[dict] = field(default_factory=list)
    delay_samples: float = 1.0
    # Which encoder the speed loop differentiates: the motor's (dual loop) or the load's (in
    # effect a PID on the load position, the only option with a large inertia ratio).
    speed_feedback: str = "motor"
    ki_pos: float = 0.0    # 1/s^2: the position loop's integral (the iPOS KIP), usually tiny
    speed_ff: float = 1.0  # the commanded speed fed to the speed loop (iPOS KFFS: 1 = all of it)
    # structure 'pid' (no speed loop): torque = kp e + ki sum + kd filtered de/dt, in N m/rad,
    # N m/(rad s), N m s/rad; d_pole is the derivative filter's pole (iPOS KDFP / 32767).
    structure: str = "cascade"
    kp: float = 0.0
    ki: float = 0.0
    kd: float = 0.0
    d_pole: float = 0.0

    @classmethod
    def from_dict(cls, d: dict) -> "Controller":
        return cls(float(d.get("kp_pos", 0)), float(d.get("kv", 0)), float(d.get("ki_speed", 0)),
                   float(d.get("accel_ff", 1.0)), list(d.get("filters") or []), float(d.get("delay_samples", 1.0)),
                   str(d.get("speed_feedback") or "motor"), float(d.get("ki_pos", 0.0)),
                   float(d.get("speed_ff", 1.0)), str(d.get("structure") or "cascade"),
                   float(d.get("kp", 0.0)), float(d.get("ki", 0.0)), float(d.get("kd", 0.0)),
                   float(d.get("d_pole", 0.0)))

    def pid(self, zi: np.ndarray, fs: float) -> np.ndarray:
        """The 'pid' structure's C(z) at z^-1 = zi."""
        D = (1 - zi) * fs
        I = 1 / ((1 - zi) * fs)
        Hd = 1 / (1 - self.d_pole * zi)
        return self.kp + self.ki * I + self.kd * Hd * D


def loop(pl: Plant, c: Controller, f: np.ndarray, fs: float, Gl=None, Gm=None) -> dict[str, np.ndarray]:
    """Loop transfer functions at frequencies f (model plant unless Gl / Gm are given)."""
    f = np.asarray(f, float)
    Gl = pl.resp(f, "load") if Gl is None else Gl
    Gm = (pl.resp(f, "motor") if pl.has_motor else Gl) if Gm is None else Gm
    zi = np.exp(-2j * np.pi * f / fs)
    D = (1 - zi) * fs
    I = 1 / ((1 - zi) * fs)
    Cv = c.kv * (1 + c.ki_speed * I)
    Cp = c.kp_pos + c.ki_pos * I
    F = _filters_resp(c.filters, f, fs) * zi**c.delay_samples
    if c.structure == "pid":
        C = c.pid(zi, fs)
        L = F * C * Gl
        S = 1 / (1 + L)
        return {"L": L, "S": S, "T": Gl * F * (C + c.accel_ff * pl.inertia * D**2) * S, "Gd": Gl * S}
    Gv = Gl if c.speed_feedback == "load" else Gm
    L = F * Cv * (D * Gv + Cp * Gl)
    S = 1 / (1 + L)
    T = Gl * F * (Cv * (Cp + c.speed_ff * D) + c.accel_ff * pl.inertia * D**2) * S
    return {"L": L, "S": S, "T": T, "Gd": Gl * S}


def margins(f: np.ndarray, L: np.ndarray) -> dict:
    """Phase margin at each gain crossover (worst), gain margin at each crossing of the
    negative real axis where |L| < 1 (worst), and the peak sensitivity Ms."""
    mag = np.abs(L)
    ang = np.degrees(np.angle(L))
    pm = []
    for i in np.flatnonzero((mag[:-1] >= 1) != (mag[1:] >= 1)):
        t = -math.log(mag[i]) / (math.log(mag[i + 1]) - math.log(mag[i]))
        a = ang[i] + t * (((ang[i + 1] - ang[i]) + 180) % 360 - 180)
        fc = f[i] * (f[i + 1] / f[i]) ** t
        pm.append((float(fc), float(180 + a)))  # angle in (-180, 180]
    gm, unstable_cross = [], []
    for i in np.flatnonzero((np.sign(L.imag[:-1]) != np.sign(L.imag[1:])) & (L.real[:-1] < 0)):
        t = abs(L.imag[i]) / (abs(L.imag[i]) + abs(L.imag[i + 1]) + 1e-300)
        m = mag[i] + t * (mag[i + 1] - mag[i])
        fp = f[i] * (f[i + 1] / f[i]) ** t
        if m < 1:
            gm.append((float(fp), float(-20 * math.log10(m))))
        else:
            unstable_cross.append(float(fp))
    S = 1 / (1 + L)
    ms = float(20 * np.log10(np.max(np.abs(S))))
    out = {"crossover_hz": None, "phase_margin_deg": None, "gain_margin_db": None, "gain_margin_hz": None,
           "ms_db": round(ms, 2)}
    if pm:
        fc, p = min(pm, key=lambda x: x[1])
        out["crossover_hz"], out["phase_margin_deg"] = round(pm[0][0], 2), round(p, 1)
    if gm:
        fg, g = min(gm, key=lambda x: x[1])
        out["gain_margin_db"], out["gain_margin_hz"] = round(g, 1), round(fg, 1)
    return out


def torque_noise_rms(pl: Plant, c: Controller, fs: float, q_motor: float | None, q_load: float | None) -> float:
    """RMS torque from encoder quantization (white, q^2/12 per reading) fed through the closed
    loop: the speed loop differentiates the motor encoder, so a coarse one makes torque noise
    in proportion to kv x fs x q. Uniform grid to Nyquist."""
    f = np.linspace(0.5, 0.5 * fs, 1000)
    zi = np.exp(-2j * np.pi * f / fs)
    D = (1 - zi) * fs
    I = 1 / ((1 - zi) * fs)
    Cv = c.kv * (1 + c.ki_speed * I)
    F = _filters_resp(c.filters, f, fs) * zi**c.delay_samples
    S = loop(pl, c, f, fs)["S"]
    psd = 0.0
    if c.structure == "pid":
        if q_load:
            psd = psd + np.abs(S * F * c.pid(zi, fs)) ** 2 * (q_load**2 / 12)
    elif c.speed_feedback == "load":
        if q_load:
            psd = psd + np.abs(S * F * Cv * (D + c.kp_pos)) ** 2 * (q_load**2 / 12)
    else:
        if q_motor:
            psd = psd + np.abs(S * F * Cv * D) ** 2 * (q_motor**2 / 12)
        if q_load:
            psd = psd + np.abs(S * F * Cv * c.kp_pos) ** 2 * (q_load**2 / 12)
    if np.isscalar(psd):
        return 0.0
    return float(np.sqrt(np.mean(psd)))


def _bandwidth(f, T) -> float | None:
    m = 20 * np.log10(np.maximum(np.abs(T), 1e-300))
    below = np.flatnonzero(m < -3)
    return round(float(f[below[0]]), 2) if len(below) else None


def evaluate(pl: Plant, c: Controller, fs: float, f: np.ndarray | None = None, quant: dict | None = None) -> dict:
    f = np.geomspace(0.5, 0.499 * fs, 500) if f is None else f
    r = loop(pl, c, f, fs)
    m = margins(f, r["L"])
    q = quant or {}
    m["torque_noise_rms"] = round(torque_noise_rms(pl, c, fs, q.get("motor"), q.get("load")), 5)
    m["bandwidth_hz"] = _bandwidth(f, r["T"])
    m["stiffness_db_1hz"] = round(float(20 * np.log10(abs(np.interp(1.0, f, np.abs(r["Gd"]))))), 1)
    return {"margins": m, "freq_hz": f.tolist(),
            "L_db": ident._db(r["L"]).round(2).tolist(), "L_phase_deg": np.degrees(np.angle(r["L"])).round(1).tolist(),
            "S_db": ident._db(r["S"]).round(2).tolist(), "T_db": ident._db(r["T"]).round(2).tolist(),
            "Gd_db": ident._db(r["Gd"]).round(2).tolist()}


def meets(m: dict, pm: float, gm: float, ms_db: float, fc_max: float, noise_max: float | None) -> bool:
    return (m["phase_margin_deg"] is not None and m["phase_margin_deg"] >= pm
            and (m["gain_margin_db"] is None or m["gain_margin_db"] >= gm) and m["ms_db"] <= ms_db
            and m["crossover_hz"] is not None and m["crossover_hz"] <= fc_max
            and (noise_max is None or m.get("torque_noise_rms", 0.0) <= noise_max))


def hidden_notches(results: list[dict], pl: Plant, current: dict | None) -> list[dict]:
    """Existing notches with no identified mode near them. A notch removes the torque at its
    frequency, so a mode under it cannot be measured (a 'torque dropout'); dropping the notch
    could expose it. Kept as they are (the current controller's filter if known, else Q 1)."""
    drops = sorted({float(x) for r in results for x in r.get("torque_dropouts_hz", [])})
    groups: list[list[float]] = []
    for x in drops:
        if groups and x - groups[-1][-1] <= 2.5:
            groups[-1].append(x)
        else:
            groups.append([x])
    cur_notches = [f for f in (current or {}).get("filters", []) if f.get("type") == "notch"]
    out = []
    for g in groups:
        fc = float(np.mean(g))
        if any(abs(m["freq_hz"] / fc - 1) < 0.03 for m in pl.modes):
            continue
        match = min(cur_notches, key=lambda f: abs(float(f["freq_hz"]) - fc), default=None)
        if match is not None and abs(float(match["freq_hz"]) / fc - 1) < 0.03:
            out.append({"type": "notch", "freq_hz": float(match["freq_hz"]), "q": float(match.get("q", 1.0)), "kept": True})
        else:
            out.append({"type": "notch", "freq_hz": round(fc, 1), "q": 1.0, "kept": True})
    return out


def design(pl: Plant, fs: float, pm: float = 45.0, gm: float = 8.0, ms_db: float = 6.0, f_max: float | None = None,
           delay_samples: float = 1.0, quant: dict | None = None, noise_max: float | None = None,
           keep: list[dict] | None = None) -> dict:
    """Highest speed-loop bandwidth meeting the targets (see the module docstring): phase
    margin, gain margin, peak sensitivity, a loop crossover at most fs/8 (the model and a
    1 kHz loop are not to be trusted beyond), and torque noise from encoder quantization."""
    f = np.geomspace(0.5, 0.499 * fs, 500)
    fc_max = fs / 8
    q = quant or {}
    f_top = min(f_max or fs / 8, fs / 8)
    best = None
    feedbacks = ["motor", "load"] if pl.has_motor else ["motor"]
    for fb, fv in ((fb, fv) for fb in feedbacks for fv in np.geomspace(1.0, f_top, 40)):
        w = 2 * math.pi * fv
        base = dict(kp_pos=w / 4, kv=pl.inertia * w, ki_speed=w / 5, accel_ff=1.0, delay_samples=delay_samples,
                    speed_feedback=fb)
        L0 = loop(pl, Controller(**base), np.array([m["freq_hz"] for m in pl.modes] or [1.0]), fs)["L"]
        notches = [{"type": "notch", "freq_hz": m["freq_hz"], "q": round(min(max(1 / (2 * m["zeta"]) / 2, 0.7), 5.0), 2)}
                   for m, l0 in zip(pl.modes, np.abs(L0)) if pl.modes and l0 > 10 ** (-12 / 20) and m["freq_hz"] < 0.45 * fs]
        options = [None] + [k * fv for k in (8, 5, 3) if k * fv < 0.45 * fs]
        found = None
        for lp in options:
            flt = notches + list(keep or []) + ([{"type": "lowpass", "freq_hz": round(lp, 1), "q": 0.707}] if lp else [])
            c = Controller(filters=flt, **base)
            m = margins(f, loop(pl, c, f, fs)["L"])
            m["torque_noise_rms"] = torque_noise_rms(pl, c, fs, q.get("motor"), q.get("load"))
            if meets(m, pm, gm, ms_db, fc_max, noise_max) and (found is None or m["ms_db"] < found[1]["ms_db"]):
                found = (c, m)
        if found and (best is None or fv > best[0]):
            best = (fv, *found)
    if best is None:
        return {"ok": False, "message": f"no speed-loop bandwidth from 1 to {f_top:.0f} Hz meets PM {pm} deg, "
                                         f"GM {gm} dB, Ms {ms_db} dB, crossover <= {fc_max:.0f} Hz"
                                         + (f", torque noise <= {noise_max:g}" if noise_max else "") + " with this plant"}
    fv, c, _m = best
    ev = evaluate(pl, c, fs, f, quant)
    return {"ok": True, "speed_bandwidth_hz": round(fv, 2), "controller": _ctl_dict(c, fs), **ev,
            "message": f"speed loop {fv:.1f} Hz on the {c.speed_feedback} encoder, position loop {c.kp_pos / 2 / math.pi:.1f} Hz: "
                       f"PM {ev['margins']['phase_margin_deg']} deg, GM {ev['margins']['gain_margin_db']} dB, "
                       f"Ms {ev['margins']['ms_db']} dB"}


def _ctl_dict(c: Controller, fs: float) -> dict:
    d = asdict(c)
    d["kp_pos"], d["kv"], d["ki_speed"] = round(c.kp_pos, 4), round(c.kv, 5), round(c.ki_speed, 4)
    out = []
    for flt in c.filters:
        co = biquad(flt, fs)
        out.append({**flt, "coeffs": {k: round(v, 8) for k, v in co.items()},
                    "ipos_hex": {k.upper(): ident.float_hex(v) for k, v in co.items()}})
    d["filters"] = out
    return d


def model_check(pl: Plant, current: Controller, results: list[dict], fs: float) -> dict:
    """The current controller's predicted command -> position response against the measured one:
    the rms difference in dB over the well-measured points up to fs/8 where the response matters
    (above -20 dB; deep in the roll-off a dB difference says little), and the curves."""
    r = next((x for x in results if "closed_loop" in x), None)
    if r is None:
        return {}
    f = np.asarray(r["freq_hz"], float)
    meas = _complex(r["closed_loop"])
    good = np.asarray(r["closed_loop"]["rel_err"]) < GOOD_REL
    pred = loop(pl, current, f, fs)["T"]
    # Up to fs/8, the range the design relies on (crossovers are capped there).
    d = ident._db(pred / meas)[good & (f <= fs / 8) & (ident._db(meas) > -20)]
    return {"rms_db": round(float(np.sqrt(np.mean(d**2))), 2) if len(d) else None, "freq_hz": f.tolist(),
            "measured_db": ident._db(meas).round(2).tolist(), "predicted_db": ident._db(pred).round(2).tolist()}


def run(results: list[dict], fs: float, current: dict | None, pm: float = 45, gm: float = 8, ms_db: float = 6,
        f_max: float | None = None, delay_samples: float = 1.0, quant: dict | None = None,
        noise_max: float | None = None) -> dict:
    """Fit, check against the current controller (if known), design, compare. quant: encoder
    resolution in rad per count {motor, load}; noise_max: allowed rms torque noise. A
    measurement taken with the drive's notches bypassed (its 'drive_changes', drivemem.py) is
    checked against the controller that ran then: the current one without those notches and
    with the gains scaled."""
    pl = fit_plant(results)
    out: dict = {"axis": results[0]["axis"], "fs_hz": fs, "plant": asdict(pl), "quant": quant or {},
                 "targets": {"phase_margin_deg": pm, "gain_margin_db": gm, "ms_db": ms_db, "crossover_max_hz": fs / 8,
                             "torque_noise_max": noise_max}}
    if current:
        cur = Controller.from_dict({**current, "delay_samples": delay_samples})
        out["current"] = {"controller": _ctl_dict(cur, fs), **evaluate(pl, cur, fs, quant=quant)}
        ran = measured_with(current, next((r for r in results if "closed_loop" in r), {}))
        out["model_check"] = model_check(pl, Controller.from_dict({**ran, "delay_samples": delay_samples}), results, fs)
        if ran is not current:
            out["model_check"]["controller"] = "the current one with its notches bypassed and the gains scaled"

    keep = hidden_notches(results, pl, current)
    out["kept_notches"] = keep
    out["proposed"] = design(pl, fs, pm, gm, ms_db, f_max, delay_samples, quant, noise_max, keep)
    return out


def measured_with(current: dict, result: dict) -> dict:
    """The controller a measurement ran with: `current`, unless the measurement bypassed notches
    and scaled the gains (drivemem.NotchesOff): then without the notches near the bypassed
    frequencies (2 %) and with kp_pos and kv scaled (the PI corners stay: KIS and KIP scale too)."""
    ch = (result or {}).get("drive_changes")
    if not ch:
        return current
    off = [float(b["freq_hz"]) for b in ch.get("bypassed", []) if b.get("freq_hz")]
    keep = [f for f in current.get("filters") or []
            if not (f.get("type") == "notch" and any(abs(float(f["freq_hz"]) / x - 1) < 0.02 for x in off))]
    k = float(ch.get("gain_scale", 1.0))
    return {**current, "filters": keep, "kp_pos": float(current.get("kp_pos", 0)) * k, "kv": float(current.get("kv", 0)) * k}


def apply_to_sim(client, axis: str, controller: dict, inertia: float, fs: float) -> tuple[bool, str]:
    """Loads a controller (a design's 'controller' dict) into mount-rt's simulated drive."""
    c = Controller.from_dict(controller)
    return client.sim_servo(axis, c.kp_pos, c.kv, c.ki_speed, c.accel_ff * inertia, [biquad(f, fs) for f in c.filters],
                            speed_on_load=c.speed_feedback == "load")


def verify(pl: Plant, controller: dict, result: dict, fs: float) -> dict:
    """A measurement taken with `controller` in place, against the model's prediction."""
    return model_check(pl, Controller.from_dict(controller), [result], fs)

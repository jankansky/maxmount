#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""The first bench session for el on CAN (iPOS4808 MY-CAN-STO, mount-rt's CANopen PVT backend),
one step at a time, each recorded and checked. The checklist with the go-aheads is in
hardware/commissioning.md ("First bench session: el on CAN"). Run on the Pi, from the repository,
with the svc venv (zenoh, numpy):

    svc/.venv/bin/python tools/bench_el_can.py preflight            # reads only
    svc/.venv/bin/python tools/bench_el_can.py rehearse [--setup-vcan]   # no real drive: vcan0 + canopen-node-sim
    svc/.venv/bin/python tools/bench_el_can.py monitor --yes        # drive RAM settings, never enabled
    svc/.venv/bin/python tools/bench_el_can.py moves --yes          # enables el: small moves and tracking
    svc/.venv/bin/python tools/bench_el_can.py sweep --yes [--speeds 180 60]   # full-range current sweeps
    svc/.venv/bin/python tools/bench_el_can.py logger --yes         # the drive's data logger, el disabled

`moves` and `sweep` need mount-rt running with the bench-el-can system and nothing else sending
trajectories (`SYS=config/systems/bench-el-can/system.yaml tools/mm start rt`; not `serve`).
Results go to --out (default ~/.local/state/maxmount/bench/<step>-<time>.json and .npz).

Range: bench-el-can limits el to ±10°. For more, look at the mount, then
`bench_el_can.py range LO HI` writes a session system file with el limited to LO..HI
(config/systems/bench-el-can-session, git-ignored): start mount-rt with it and pass
`--system` to moves and sweep. The range must keep the readhead off the encoder tape's blank.

Safety (el has no brake and is not balanced): every motion stays 0.5° inside the system's el
limits, at ≤ its speed and acceleration limits; the script stops with a quick stop
(0x605A = 6: ramp, then hold powered) on a following-error trip, a drive fault, or a drive
following error over --abort-arcsec; it disables el only at rest. The E-stop stays at hand.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import shutil
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from array import array
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
SYS_CAN = ROOT / "config/systems/bench-el-can/system.yaml"
SYS_VCAN = ROOT / "config/systems/bench-el-vcan/system.yaml"
AXIS = "el"
IQ_PER_A = 1638.0         # 0x6077 on the iPOS4808 is motor current in drive units (not per mille of rated):
                          # 2026-12-19 sweep imbalance -0.69 A against -0.71 A measured over RS-232
MARGIN_DEG = 0.5         # every commanded position stays this far inside the system's el limits
SESSION_DIR = ROOT / "config/systems/bench-el-can-session"   # `range` writes it (git-ignored)
MECHANICAL = (-45.0, 180.0)  # el's mechanical range (maxmount-reference)
ARCSEC = 1 / 3600
NS = 1_000_000_000
STEP_NS = 50_000_000     # trajectory points every 50 ms, as mount-svc sends them
AHEAD_S = 2.0            # points sent this far ahead


def state_dir() -> Path:
    return Path(os.environ.get("XDG_STATE_HOME") or Path.home() / ".local/state") / "maxmount" / "bench"


def out_path(a, step: str) -> Path:
    if a.out:
        return Path(a.out)
    d = state_dir()
    d.mkdir(parents=True, exist_ok=True)
    return d / f"{step}-{time.strftime('%Y%m%dT%H%M%S')}"


def save(base: Path, summary: dict, arrays: dict | None = None) -> None:
    base.with_suffix(".json").write_text(json.dumps(summary, indent=1, default=float))
    if arrays:
        import numpy as np
        np.savez_compressed(base.with_suffix(".npz"), **{k: np.asarray(v) for k, v in arrays.items()})
    print(f"saved {base.with_suffix('.json')}" + (" (+ .npz)" if arrays else ""))


def load_system(path: Path, axis: str = AXIS) -> tuple[dict, dict]:
    doc = yaml.safe_load(path.read_text())
    el = next(a for a in doc["axes"] if a["name"] == axis)
    return doc, el


def find_bin(name: str) -> Path | None:
    for d in sorted(ROOT.glob("build*")):
        p = d / "rt" / name
        if p.is_file() and os.access(p, os.X_OK):
            return p
    return None


def run(cmd: list[str], **kw) -> subprocess.CompletedProcess:
    try:
        return subprocess.run(cmd, capture_output=True, text=True, **kw)
    except FileNotFoundError as e:  # not on this machine (ip, getcap, pgrep: the Pi has them)
        return subprocess.CompletedProcess(cmd, 127, "", str(e))


def mount_rt_running() -> list[str]:
    r = run(["pgrep", "-af", "mount-rt .*--serve"])
    return [l for l in r.stdout.splitlines() if l.strip()]


# ---- preflight -----------------------------------------------------------------------------

def link_info(iface: str) -> dict | None:
    r = run(["ip", "-details", "-statistics", "-json", "link", "show", iface])
    if r.returncode:
        return None
    return json.loads(r.stdout)[0]


def listen(iface: str, seconds: float) -> dict[int, int]:
    """Counts frames by identifier, receiving only (a raw CAN socket sends nothing)."""
    s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    s.bind((iface,))
    s.settimeout(0.1)
    counts: dict[int, int] = {}
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        try:
            fr = s.recv(16)
        except socket.timeout:
            continue
        cid = struct.unpack("=I", fr[:4])[0] & 0x7FF
        counts[cid] = counts.get(cid, 0) + 1
    s.close()
    return counts


def cmd_preflight(a) -> int:
    system = Path(a.system)
    doc, el = load_system(system)
    fb = doc["fieldbus"]
    # el's CAN interface: fieldbus.canopen.interface on a mixed system (EtherCAT on
    # fieldbus.interface), else fieldbus.interface itself.
    iface = (fb.get("canopen") or {}).get("interface") or fb.get("interface", "can0")
    checks: list[tuple[str, bool, str]] = []
    if fb.get("backend") == "soem":
        ec = fb.get("interface", "eth0")
        li = link_info(ec)
        carrier = li is not None and "LOWER_UP" in li.get("flags", [])
        checks.append((f"EtherCAT {ec} link (az)", carrier, "" if carrier else "no carrier: check the cable and the az drive's power"))

    li = link_info(iface)
    if li is None:
        checks.append((f"{iface} exists", False, f"sudo ip link set {iface} type can bitrate 1000000 && "
                                                  f"sudo ip link set {iface} txqueuelen 100 up"))
    else:
        info = (li.get("linkinfo") or {}).get("info_data") or {}
        up = "UP" in li.get("flags", [])
        rate = (info.get("bittiming") or {}).get("bitrate")
        st = info.get("state", "?")
        txq = li.get("txqlen", 0)
        stats = li.get("stats64", {})
        checks += [
            (f"{iface} up", up, ""),
            ("bitrate 1 Mbit/s", rate == 1_000_000, f"bitrate {rate}"),
            ("controller ERROR-ACTIVE", st == "ERROR-ACTIVE", f"state {st}"),
            ("txqueuelen >= 100", txq >= 100, f"txqueuelen {txq}"),
            ("no rx/tx errors", not (stats.get("rx", {}).get("errors") or stats.get("tx", {}).get("errors")),
             f"rx errors {stats.get('rx', {}).get('errors')}, tx errors {stats.get('tx', {}).get('errors')}"),
        ]
        if up:
            counts = listen(iface, 2.0)
            node = el.get("node", 2)
            seen = {f"0x{k:03X}": v for k, v in sorted(counts.items())}
            checks.append(("bus traffic (2 s, listen only)", True, json.dumps(seen) if seen else "silent"))
            if 0x700 + node in counts or 0x80 + node in counts:
                checks.append((f"node {node} heard", True, "boot-up/heartbeat or EMCY seen"))
    running = mount_rt_running()
    checks.append(("no mount-rt running", not running, "; ".join(running)))
    rt, sim = find_bin("mount-rt"), find_bin("canopen-node-sim")
    checks.append(("mount-rt built", rt is not None, str(rt)))
    checks.append(("canopen-node-sim built (rehearsal)", sim is not None, str(sim)))
    if rt is not None:
        getcap = shutil.which("getcap") or "/usr/sbin/getcap"  # often not on a user's PATH
        caps = run([getcap, str(rt)]).stdout.strip()
        checks.append(("mount-rt capabilities (SCHED_FIFO)", "cap_sys_nice" in caps, caps or "none"))
    checks.append(("RS-232 /dev/ttyUSB0 (logger, gains)", Path("/dev/ttyUSB0").exists(), ""))
    lim = el["limits"]
    checks.append(("el limits", MECHANICAL[0] <= lim["min_deg"] < lim["max_deg"] <= MECHANICAL[1]
                   and lim["max_vel_deg_s"] <= 2, f"{lim}"))
    el_text = system.read_text().split("- name: el", 1)[-1]
    checks.append(("el direction verified", "VERIFY" not in el_text.split("invert:")[1].split("\n")[0],
                   "invert: still marked VERIFY: check that el increases upward in `moves`"))
    ok = True
    for name, good, note in checks:
        print(f"  [{'ok' if good else '!!'}] {name}" + (f": {note}" if note else ""))
        ok &= good or name.startswith("el direction")
    save(out_path(a, "preflight"), {"checks": checks})
    return 0 if ok else 1


# ---- motion: trajectories and recording ----------------------------------------------------

class Recorder:
    """el's every-cycle telemetry (mount/telemetry/raw), decimated, in compact arrays."""

    FIELDS = ("t", "cmd", "act", "fe", "torque", "state", "flags", "buffered")

    def __init__(self, client, decimate: int = 1, axis: str = AXIS):
        self.axis = axis
        self.d = {k: array("d") for k in self.FIELDS}
        self.decimate, self.n, self.tripped = decimate, 0, False
        self.last = None
        self.lock = threading.Lock()
        self.sub = client.raw_subscriber(self.on)

    def on(self, batch) -> None:
        with self.lock:
            for s in batch.samples:
                self.tripped |= s.tripped
                for ax in s.axes:
                    if ax.axis != self.axis:
                        continue
                    self.last = (s.t_ns, ax)
                    self.n += 1
                    if self.n % self.decimate:
                        continue
                    d = self.d
                    d["t"].append(s.t_ns * 1e-9)
                    d["cmd"].append(ax.cmd_position_rad)
                    d["act"].append(ax.act_position_rad)
                    d["fe"].append(ax.following_error_counts)
                    d["torque"].append(ax.torque_actual)
                    d["state"].append(ax.state)
                    d["flags"].append(ax.flags)
                    d["buffered"].append(ax.buffered_points)

    def close(self) -> None:
        self.sub.undeclare()

    def arrays(self) -> dict:
        with self.lock:
            return {k: array("d", v) for k, v in self.d.items()}


def trapezoid(p0: float, p1: float, v: float, acc: float):
    """Position and velocity at time t (s) of a move p0 -> p1 (deg) at speed v, accel acc."""
    dist = abs(p1 - p0)
    sgn = 1.0 if p1 >= p0 else -1.0
    ta = v / acc
    if dist < v * ta:  # triangular
        ta = math.sqrt(dist / acc)
        v = acc * ta
    tc = (dist - v * ta) / v if v > 0 else 0.0
    T = 2 * ta + tc

    def at(t: float) -> tuple[float, float]:
        if t <= 0:
            return p0, 0.0
        if t >= T:
            return p1, 0.0
        if t < ta:
            return p0 + sgn * 0.5 * acc * t * t, sgn * acc * t
        if t < ta + tc:
            return p0 + sgn * (0.5 * acc * ta * ta + v * (t - ta)), sgn * v
        r = T - t
        return p1 - sgn * 0.5 * acc * r * r, sgn * acc * r

    return T, at, (ta, ta + tc)


class Session:
    def __init__(self, a, system: Path, axis: str = AXIS):
        self.name = axis
        sys.path.insert(0, str(ROOT / "svc" / "src"))
        from maxmount_svc.config import ZenohSettings
        from maxmount_svc.mount import MountClient
        from maxmount_svc.proto import mpb
        self.mpb = mpb
        doc, self.el = load_system(system, axis)
        z = doc.get("zenoh") or {}
        zs = ZenohSettings(site=z.get("site", "default"), mode=z.get("mode", "peer"),
                           connect=list(z.get("connect") or []), listen=list(z.get("listen") or []),
                           multicast_scouting=bool(z.get("multicast_scouting", True)))
        self.c = MountClient(zs)
        self.cpr = float(self.el["counts_per_rev"])
        lim = self.el["limits"]
        self.vmax, self.amax = float(lim["max_vel_deg_s"]), float(lim["max_acc_deg_s2"])
        self.lo, self.hi = float(lim["min_deg"]) + MARGIN_DEG, float(lim["max_deg"]) - MARGIN_DEG
        self.abort_counts = a.abort_arcsec * ARCSEC / 360 * self.cpr
        self.plan_acc = 0.5  # deg/s^2: moves and sweeps; slew raises it
        self.rec: Recorder | None = None
        self.segments: list[dict] = []
        self.aborted = ""

    def close(self) -> None:
        if self.rec:
            self.rec.close()
        self.c.close()

    def axis(self):
        return self.c.axis(self.name, timeout=3.0)

    def pos_deg(self) -> float:
        return math.degrees(self.axis().act_position_rad)

    def state(self) -> str:
        return self.mpb.DriveState.Name(self.axis().state).replace("DRIVE_STATE_", "")

    def check(self) -> str:
        """'' while all is well, else why to stop."""
        r = self.rec
        if r is None or r.last is None:
            return ""
        if r.tripped:
            return "mount-rt following-error trip"
        _, ax = r.last
        if ax.state in (self.mpb.DRIVE_STATE_FAULT, self.mpb.DRIVE_STATE_FAULT_REACTION_ACTIVE):
            return f"drive fault (0x603F 0x{ax.error_code:04X})"
        fe = ax.following_error_counts or (ax.cmd_position_rad - ax.act_position_rad) / (2 * math.pi) * self.cpr
        if abs(fe) > self.abort_counts:
            return f"following error {fe / self.cpr * 360 * 3600:.0f}\""
        return ""

    def abort(self, why: str) -> None:
        self.aborted = why
        print(f"ABORT: {why}: quick stop ({self.name} holds powered)", file=sys.stderr)
        self.c.quick_stop()

    def enable(self) -> None:
        """Enable and wait for OperationEnabled. At the first enable after the drive powers up its
        a/b phasing search moves el (up to 9 deg at the load; 2026-12-19: +3.5 then -2.4 deg), so
        where el ends up is checked against the window again."""
        before = self.pos_deg()
        ok, msg = self.c.enable(self.name)
        if not ok:
            raise SystemExit(f"enable refused: {msg}")
        end = time.monotonic() + 5
        while self.state() != "OPERATION_ENABLED":
            if time.monotonic() > end:
                raise SystemExit(f"{self.name} not enabled after 5 s: {self.state()}")
            time.sleep(0.1)
        after = self.pos_deg()
        if abs(after - before) > 0.05:
            print(f"{self.name} moved {after - before:+.3f} deg while enabling (phasing search): now at {after:+.4f}")
        if not self.lo - 0.01 <= after <= self.hi + 0.01:  # an axis parked at the window's edge is inside
            self.abort(f"{self.name} at {after:+.3f} deg after enabling, outside {self.lo:+.2f}..{self.hi:+.2f}")
            raise SystemExit(self.aborted)

    def disable(self) -> None:
        self.c.disable(self.name)

    def run_plan(self, plan: list[tuple], label: str = "") -> None:
        """plan: [("move", to_deg, speed_deg_s, name) | ("dwell", seconds, name)], from where el
        stands. Streams points ahead, checks every 50 ms, records each segment's span."""
        p = self.pos_deg()
        t0 = time.time_ns() + int(0.5 * NS)
        pieces, t = [], t0  # (t_start_ns, T_s, at, name, cruise, speed)
        for step in plan:
            if step[0] == "move":
                _, to, v, name = step
                if not self.lo <= to <= self.hi:
                    raise SystemExit(f"{name}: {to:+.3f} deg is outside {self.lo:+.2f}..{self.hi:+.2f} deg")
                v = min(v, self.vmax)
                T, at, cr = trapezoid(p, to, v, min(self.amax, self.plan_acc))
                pieces.append((t, T, at, name, cr, v))
                t += int(T * NS)
                p = to
            else:
                _, secs, name = step
                hold = p
                pieces.append((t, secs, (lambda tt, h=hold: (h, 0.0)), name, (0, 0), 0.0))
                t += int(secs * NS)
        t_end = t
        self.c.clear_trajectory(self.name)
        sent = t0
        while True:
            now = time.time_ns()
            horizon = min(t_end, now + int(AHEAD_S * NS))
            if sent <= horizon:
                pts = []
                while sent <= horizon:
                    for ts, T, at, *_ in pieces:
                        if ts <= sent <= ts + int(T * NS):
                            pos, vel = at((sent - ts) / NS)
                            break
                    else:
                        pos, vel = p, 0.0
                    pts.append((sent, math.radians(pos), math.radians(vel)))
                    sent += STEP_NS
                self.c.send_points({self.name: pts})
            why = self.check()
            if why:
                self.abort(why)
                break
            if now > t_end + int(1.5 * NS):
                break
            time.sleep(0.05)
        for ts, T, at, name, cr, v in pieces:
            self.segments.append({"name": (label + " " + name).strip(), "t0": ts / NS, "t1": ts / NS + T,
                                  "cruise": [ts / NS + cr[0], ts / NS + cr[1]], "speed_deg_s": v})

    def analyze(self, arr: dict) -> list[dict]:
        import numpy as np
        t = np.asarray(arr["t"])
        fe = np.asarray(arr["fe"]) / self.cpr * 360 * 3600
        self.fe_source = "drive 0x60F4"
        if not fe.any():  # not mapped (simulated drive): mount-rt's command minus actual
            fe = np.degrees(np.asarray(arr["cmd"]) - np.asarray(arr["act"])) * 3600
            self.fe_source = "command - actual (no 0x60F4; includes the streaming delay)"
        out = []
        for s in self.segments:
            row = {"name": s["name"], "speed_arcsec_s": s["speed_deg_s"] * 3600}
            c0, c1 = s["cruise"]
            k = (t > c0 + 0.5) & (t < c1)
            if s["speed_deg_s"] > 0 and k.sum() > 50:
                row.update(cruise_rms=float(np.sqrt(np.mean(fe[k] ** 2))), cruise_mean=float(fe[k].mean()),
                           cruise_peak=float(fe[k][np.argmax(np.abs(fe[k]))]))
            k = (t >= s["t0"]) & (t <= s["t1"] + 1.0)
            if k.any():
                row["peak"] = float(fe[k][np.argmax(np.abs(fe[k]))])
                if s["speed_deg_s"] > 0:  # settling after the move: last time |fe| > 1"
                    post = k & (t > s["t1"])
                    bad = np.where(post & (np.abs(fe) > 1.0))[0]
                    row["settle_1arcsec_s"] = float(t[bad[-1]] - s["t1"]) if len(bad) else 0.0
            out.append(row)
        return out


def need_yes(a, what: str) -> None:
    if not a.yes:
        raise SystemExit(f"{what}\nNot done without --yes (the go-ahead).")


def motion_preamble(a, system: Path) -> Session:
    if not mount_rt_running():
        raise SystemExit(f"mount-rt is not running: SYS={system} tools/mm start rt")
    s = Session(a, system)
    st, p = s.state(), s.pos_deg()
    print(f"el: {st}, at {p:+.4f} deg; commands stay within {s.lo:+.2f}..{s.hi:+.2f} deg ({system})")
    if not s.lo <= p <= s.hi:
        s.close()
        raise SystemExit(f"el at {p:+.3f} deg is outside {s.lo:+.2f}..{s.hi:+.2f} deg: check the zero and the range")
    if "FAULT" in st:
        s.close()
        raise SystemExit("el in fault: look at it, then FaultReset (mount-ctl) and start again")
    return s


def moves_plan(p0: float, lo: float, hi: float) -> list[tuple]:
    """Small moves, then constant-rate segments, about p0 (2 deg at most, within lo..hi)."""
    up = 1.0 if p0 + 2.0 <= hi else -1.0  # the larger segments go away from the nearer limit
    if p0 + 2.0 * up < lo:
        raise SystemExit(f"the moves need 2 deg of room on one side of {p0:+.2f} deg within {lo:+.2f}..{hi:+.2f}")
    plan = [("dwell", 5.0, "hold")]
    for d, v in ((0.1, 0.05), (0.5, 0.25)):
        plan += [("move", p0 + up * d, v, f"+{d} deg"), ("dwell", 3.0, "settle"),
                 ("move", p0, v, f"-{d} deg"), ("dwell", 3.0, "settle")]
    for rate, d in ((15, 0.083), (60, 0.25), (180, 0.5), (900, 2.0)):
        v = rate / 3600
        plan += [("move", p0 + up * d, v, f'{rate}"/s out'), ("dwell", 2.0, "settle"),
                 ("move", p0, v, f'{rate}"/s back'), ("dwell", 2.0, "settle")]
    return plan


def do_moves(a, system: Path, sim: bool = False) -> dict:
    s = motion_preamble(a, system)
    try:
        s.rec = Recorder(s.c, decimate=1)
        s.enable()
        time.sleep(0.5)
        p0 = s.pos_deg()  # after enabling: a phasing search may have moved el
        s.run_plan(moves_plan(p0, s.lo, s.hi))
        if not s.aborted:
            time.sleep(1.0)
            s.disable()
        arr = s.rec.arrays()
        rows = s.analyze(arr)
        p1 = s.pos_deg()
        print(f"following error from {s.fe_source}")
    finally:
        s.close()
    print(f'{"segment":20s} {"rms":>7s} {"mean":>7s} {"peak":>7s} {"settle":>7s}')
    for r in rows:
        if r.get("speed_arcsec_s"):
            print(f'{r["name"]:20s} {r.get("cruise_rms", float("nan")):6.2f}" {r.get("cruise_mean", float("nan")):+6.2f}" '
                  f'{r.get("peak", float("nan")):+6.1f}" {r.get("settle_1arcsec_s", float("nan")):6.2f}s')
    summary = {"system": str(system), "sim": sim, "start_deg": p0, "end_deg": p1,
               "aborted": s.aborted, "following_error": s.fe_source, "segments": rows,
               "segment_times": s.segments}
    # Direction check: the first move goes up by 0.1 deg in the axis frame; on the bench the
    # operator confirms el went UP (system.yaml invert is still marked VERIFY).
    print(f"end at {p1:+.4f} deg (start {p0:+.4f}); {'ABORTED: ' + s.aborted if s.aborted else 'completed'}")
    if not sim:
        print("Direction: did el go UP on the first +0.1 deg move? If not, set invert: true (bench-el-can).")
    save(out_path(a, "moves-sim" if sim else "moves"), summary, arr)
    return summary


def cmd_moves(a) -> int:
    need_yes(a, "moves: enables el (8 Hz gains must be in the drive) and moves it up to 2 deg from where it "
                "stands at up to 900\"/s, 0.5 deg inside the system's el limits. E-stop at hand.")
    return 1 if do_moves(a, Path(a.system))["aborted"] else 0


def sweep_analysis(arr: dict, segs: list[dict]) -> dict:
    """Torque against position for each constant-speed pass: per direction the mean (friction
    and imbalance), the pattern left after removing trends over 0.6 deg, and how well the up
    and down patterns agree (a drag that varies with position flips sign with direction)."""
    import numpy as np
    pats = sweep_patterns(arr, segs)
    out: dict = {"passes": {}, "up_vs_down": {}}
    for name, (g, y, mean) in pats.items():
        out["passes"][name] = {"from_deg": float(g[0]), "to_deg": float(g[-1]), "torque_mean": mean,
                               "torque_pattern_rms": float(y.std())}
    for name in pats:
        if name.endswith(" up") and name[:-3] + " down" in pats:
            (gu, yu, mu), (gd, yd, md) = pats[name], pats[name[:-3] + " down"]
            k = np.arange(max(gu[0], gd[0]), min(gu[-1], gd[-1]), 0.002)
            a_, b_ = np.interp(k, gu, yu), np.interp(k, gd, yd)
            out["up_vs_down"][name[:-3]] = {"corr_same_sign": float(np.corrcoef(a_, b_)[0, 1]),
                                            "corr_flipped": float(np.corrcoef(a_, -b_)[0, 1]),
                                            "friction": (mu - md) / 2, "imbalance": (mu + md) / 2}
    return out


def do_sweep(a, system: Path, sim: bool = False) -> dict:
    s = motion_preamble(a, system)
    lo = s.lo if a.sweep_from is None else a.sweep_from
    hi = s.hi if a.sweep_to is None else a.sweep_to
    if not s.lo <= lo < hi <= s.hi:
        s.close()
        raise SystemExit(f"sweep {lo:+.2f}..{hi:+.2f} deg is not inside {s.lo:+.2f}..{s.hi:+.2f} deg")
    try:
        p0 = s.pos_deg()
        s.rec = Recorder(s.c, decimate=a.decimate)
        s.enable()
        time.sleep(0.5)
        for rate in a.speeds:
            v = rate / 3600
            s.run_plan([("move", lo, 0.5, "to start"), ("dwell", 2.0, "settle"),
                        ("move", hi, v, "up"), ("dwell", 2.0, "settle"),
                        ("move", lo, v, "down"), ("dwell", 2.0, "settle")], label=f'{rate:g}"/s')
            if s.aborted:
                break
        if not s.aborted:
            s.run_plan([("move", p0, 0.5, "return"), ("dwell", 1.0, "settle")])
            time.sleep(1.0)
            s.disable()
        arr = s.rec.arrays()
    finally:
        s.close()
    an = sweep_analysis(arr, s.segments)
    for name, r in an["passes"].items():
        print(f'{name:16s} {r["from_deg"]:+.2f}..{r["to_deg"]:+.2f} deg  current mean {r["torque_mean"] / IQ_PER_A:+.3f} A  '
              f'pattern rms {r["torque_pattern_rms"] / IQ_PER_A:.3f} A')
    for name, r in an["up_vs_down"].items():
        print(f'{name:10s} up vs down: corr {r["corr_same_sign"]:+.2f} (same sign), {r["corr_flipped"]:+.2f} '
              f'(flipped); friction {r["friction"] / IQ_PER_A:+.3f} A, imbalance {r["imbalance"] / IQ_PER_A:+.3f} A')
    summary = {"system": str(system), "sim": sim, "from_deg": lo, "to_deg": hi, "speeds": a.speeds,
               "aborted": s.aborted, "segments": s.segments, "analysis": an}
    if a.compare and not sim:
        summary["compare"] = compare_sweeps(arr, s.segments, Path(a.compare))
    save(out_path(a, "sweep-sim" if sim else "sweep"), summary, arr)
    return summary


def compare_sweeps(arr: dict, segs: list[dict], other: Path) -> dict:
    """Correlates this sweep's torque patterns with an earlier one's (repeatability across
    sessions): the condition for a position-indexed torque table."""
    import numpy as np
    prev = json.loads(other.with_suffix(".json").read_text())
    pa = dict(np.load(other.with_suffix(".npz")))
    now, before = sweep_patterns(arr, segs), sweep_patterns(pa, prev["segments"])
    out = {}
    for name in now:
        if name in before:
            (g1, y1, _), (g2, y2, _) = now[name], before[name]
            lo, hi = max(g1[0], g2[0]), min(g1[-1], g2[-1])
            if hi - lo < 1:
                continue
            k = np.arange(lo, hi, 0.002)
            a_, b_ = np.interp(k, g1, y1), np.interp(k, g2, y2)
            out[name] = {"corr": float(np.corrcoef(a_, b_)[0, 1]), "rms": float(a_.std()),
                         "rms_after_table": float((a_ - b_).std())}
            print(f'{name:16s} vs {other.name}: corr {out[name]["corr"]:+.2f}, pattern rms {a_.std() / IQ_PER_A:.3f} -> '
                  f'{(a_ - b_).std() / IQ_PER_A:.3f} A with the earlier one as a table')
    return out


def sweep_patterns(arr: dict, segs: list[dict]) -> dict:
    import numpy as np
    t, pos, tq = (np.asarray(arr[k]) for k in ("t", "act", "torque"))
    pos = np.degrees(pos)
    out = {}
    for s in segs:
        if not s["speed_deg_s"] or not (s["name"].endswith(" up") or s["name"].endswith(" down")):
            continue
        k = (t > s["cruise"][0] + 0.5) & (t < s["cruise"][1] - 0.2)
        if k.sum() < 100:
            continue
        o = np.argsort(pos[k])
        p, q = pos[k][o], tq[k][o]
        g = np.arange(math.ceil(p[0] * 500) / 500, p[-1], 0.002)
        y = np.interp(g, p, q)
        tr = np.convolve(np.pad(y, 150, mode="edge"), np.ones(301) / 301, mode="valid")
        out[s["name"]] = (g, y - tr, float(q.mean()))
    return out


def cmd_sweep(a) -> int:
    _, el = load_system(Path(a.system))
    lo = a.sweep_from if a.sweep_from is not None else el["limits"]["min_deg"] + MARGIN_DEG
    hi = a.sweep_to if a.sweep_to is not None else el["limits"]["max_deg"] - MARGIN_DEG
    dur = sum(2 * (hi - lo) / (r / 3600) for r in a.speeds) / 60
    need_yes(a, f"sweep: enables el and sweeps {lo:+.1f}..{hi:+.1f} deg both ways at "
                f"{', '.join(f'{r:g}' for r in a.speeds)}\"/s (about {dur:.0f} min), recording motor current. "
                "E-stop at hand.")
    return 1 if do_sweep(a, Path(a.system))["aborted"] else 0


# ---- range: this session's el limits -------------------------------------------------------

def cmd_range(a) -> int:
    """bench-el-can with el's limits set to LO..HI for this session (config/systems/
    bench-el-can-session, git-ignored); mount-rt is then started with it. The range is the
    operator's, set after looking at the mount: it must keep the readhead off the encoder
    tape's blank and clear of anything el could hit."""
    lo, hi = a.lo, a.hi
    if not (MECHANICAL[0] <= lo < hi <= MECHANICAL[1]) or hi - lo < 2 * MARGIN_DEG + 2.5:
        raise SystemExit(f"range {lo:+.2f}..{hi:+.2f}: must lie in el's mechanical {MECHANICAL[0]:+.0f}..{MECHANICAL[1]:+.0f} deg "
                         f"and span at least {2 * MARGIN_DEG + 2.5:.1f} deg")
    text = SYS_CAN.read_text()
    m = re.search(r"(  - name: el\n(?:    .*\n|\s*#.*\n)*?    limits:\n)      min_deg: (\S+)\n      max_deg: (\S+)\n", text)
    if not m:
        raise SystemExit("cannot find el's limits in bench-el-can/system.yaml")
    head = (f"# SESSION FILE written by tools/bench_el_can.py range {lo:g} {hi:g} on "
            f"{time.strftime('%Y-%m-%d %H:%M')}: bench-el-can with el limited to {lo:+g}..{hi:+g} deg.\n"
            "# Not committed (.gitignore); run `range` again for each session.\n")
    body = text[: m.start()] + m.group(1) + f"      min_deg: {lo:g}\n      max_deg: {hi:g}\n" + text[m.end():]
    body = body.replace("system: bench-el-can\n", "system: bench-el-can-session\n", 1)
    SESSION_DIR.mkdir(exist_ok=True)
    out = SESSION_DIR / "system.yaml"
    out.write_text(head + body)
    doc, el = load_system(out)
    assert (el["limits"]["min_deg"], el["limits"]["max_deg"]) == (lo, hi)
    rel = out.relative_to(ROOT)
    print(f"wrote {rel}: el {lo:+g}..{hi:+g} deg (commands stay within {lo + MARGIN_DEG:+g}..{hi - MARGIN_DEG:+g})")
    print(f"  SYS={rel} tools/mm start rt")
    print(f"  svc/.venv/bin/python tools/bench_el_can.py moves --system {rel} --yes")
    print(f"  svc/.venv/bin/python tools/bench_el_can.py sweep --system {rel} --yes   # the whole range; --from/--to for part")
    print("el has no brake and is not balanced: the imbalance torque changes with el (measured only near horizontal).")
    return 0


# ---- slew: one axis to an angle ------------------------------------------------------------

def cmd_slew(a) -> int:
    """One axis (default el) from where it stands to --to, at --speed (deg/s, capped by the
    system's limits), recording following error and current; it stays enabled and holding
    unless --disable. Commands stay 0.5 deg inside the system's limits for that axis."""
    need_yes(a, f"slew: enables {a.axis} and moves it to {a.to:+g} deg at up to {a.speed:g} deg/s. E-stop at hand.")
    if not mount_rt_running():
        raise SystemExit(f"mount-rt is not running: SYS={a.system} tools/mm start rt")
    s = Session(a, Path(a.system), a.axis)
    s.plan_acc = a.acc
    try:
        st, p0 = s.state(), s.pos_deg()
        if "FAULT" in st:
            raise SystemExit(f"{a.axis} in fault: look at it, then FaultReset and start again")
        if not s.lo <= a.to <= s.hi:
            raise SystemExit(f"{a.to:+g} deg is outside {s.lo:+.2f}..{s.hi:+.2f} deg ({a.system})")
        print(f"{a.axis}: {st}, at {p0:+.4f} deg -> {a.to:+.4f} deg; limits {s.lo:+.2f}..{s.hi:+.2f} deg")
        s.rec = Recorder(s.c, decimate=5, axis=a.axis)
        s.enable()
        time.sleep(0.5)
        s.run_plan([("move", a.to, a.speed, "slew"), ("dwell", 2.0, "settle")])
        time.sleep(0.5)
        if a.disable and not s.aborted:
            s.disable()
        arr = s.rec.arrays()
        p1 = s.pos_deg()
    finally:
        s.close()
    import numpy as np
    t = np.asarray(arr["t"])
    fe = np.asarray(arr["fe"]) / s.cpr * 360 * 3600
    if not fe.any():  # no 0x60F4 (simulated drive): command - actual, including the streaming delay
        fe = np.degrees(np.asarray(arr["cmd"]) - np.asarray(arr["act"])) * 3600
    iq = np.asarray(arr["torque"]) / IQ_PER_A
    seg = s.segments[0]
    k = (t >= seg["t0"]) & (t <= seg["t1"])
    c0, c1 = seg["cruise"]
    kc = (t > c0 + 0.5) & (t < c1)
    res = {"system": a.system, "axis": a.axis, "from_deg": p0, "to_deg": a.to, "end_deg": p1,
           "speed_deg_s": seg["speed_deg_s"], "aborted": s.aborted,
           "fe_peak_arcsec": float(np.abs(fe[k]).max()) if k.any() else None,
           "fe_cruise_rms_arcsec": float(np.sqrt(np.mean(fe[kc] ** 2))) if kc.sum() > 10 else None,
           "current_peak_a": float(np.abs(iq[k]).max()) if k.any() else None,
           "current_cruise_mean_a": float(iq[kc].mean()) if kc.sum() > 10 else None}
    nan = lambda v: float("nan") if v is None else v
    print(f"{a.axis}: {p0:+.3f} -> {p1:+.4f} deg at {seg['speed_deg_s']:g} deg/s; "
          f"following error peak {nan(res['fe_peak_arcsec']):.0f}\" "
          f"(cruise rms {nan(res['fe_cruise_rms_arcsec']):.1f}\"); "
          f"current peak {nan(res['current_peak_a']):.2f} A, cruise mean {nan(res['current_cruise_mean_a']):+.2f} A; "
          f"{'ABORTED: ' + s.aborted if s.aborted else ('disabled' if a.disable else 'holding, enabled')}")
    save(out_path(a, f"slew-{a.axis}"), res, arr)
    return 1 if s.aborted else 0


# ---- zero: el's manual reference -----------------------------------------------------------

def cmd_zero(a) -> int:
    """Latches el's current position as --deg (default 0): level el with a bubble level first.
    el has no reference mark, so this lasts until mount-rt or the drive restarts (mount-rt's
    SetPosition; the GUI's Drives panel has the same button)."""
    need_yes(a, f"zero: el's current position becomes {a.deg:+g} deg (mount-rt only; nothing is written to the drive). "
                "el must be disabled and level.")
    if not mount_rt_running():
        raise SystemExit(f"mount-rt is not running: SYS={a.system} tools/mm start rt")
    s = Session(a, Path(a.system))
    try:
        before, st = s.pos_deg(), s.state()
        ok, msg = s.c.set_position(AXIS, math.radians(a.deg))
        if not ok:
            raise SystemExit(f"refused: {msg}")
        time.sleep(0.3)
        after = s.pos_deg()
        print(f"el ({st}) read {before:+.4f} deg, now {after:+.4f} deg (offset {after - before:+.4f})")
        save(out_path(a, "zero"), {"system": a.system, "deg": a.deg, "before_deg": before, "after_deg": after})
        if not (s.lo <= after <= s.hi):
            print(f"warning: el is outside {s.lo:+.2f}..{s.hi:+.2f} deg in the new frame: moves and sweep will refuse")
    finally:
        s.close()
    return 0


# ---- monitor, logger -----------------------------------------------------------------------

def cmd_monitor(a) -> int:
    need_yes(a, "monitor: mount-rt brings el's drive to NMT operational and writes its start-up table to drive "
                "RAM (PDO mapping, mode 7 PVT, 0x2073/0x2074, 0x605A = 6, 0x6007 = 1, life guarding). It never "
                "enables. A drive power cycle undoes all of it.")
    if mount_rt_running():
        raise SystemExit("mount-rt is already running: stop it first (tools/mm stop rt)")
    rt = find_bin("mount-rt")
    if rt is None:
        raise SystemExit("mount-rt not built")
    r = run([str(rt), "--system", str(a.system), "--monitor", "--duration", str(a.duration)], timeout=a.duration + 30)
    text = r.stdout + r.stderr
    print(text[-4000:])
    alarms = [l for l in text.splitlines() if l.startswith("!!") or re.search(r"restarted|no frame for|fail|abort", l, re.I)]
    summary = {"returncode": r.returncode, "alarms": alarms, "output": text[-20000:]}
    save(out_path(a, "monitor"), summary)
    bad = r.returncode != 0 or bool(alarms)
    print("monitor:", "\n  ".join(["alarms:", *alarms]) if alarms else "clean", f"(exit {r.returncode})")
    return 1 if bad else 0


def cmd_logger(a) -> int:
    need_yes(a, "logger: the two approved drive-logger tests over RS-232 (RAM writes 0xC100-0xC17C and LOG_PTR; "
                "el disabled, no motion).")
    d = out_path(a, "logger")
    rc = 0
    for tag, extra in (("position", []), ("current", ["--source", "current"])):
        cmd = [sys.executable, "-I", str(ROOT / "tools/tml_logger.py"), a.port, f"{d}-{tag}.json", "--fast",
               "--vars", "ATIME", "APOS", "--points", "200", "--yes", *extra]
        print("$", " ".join(cmd))
        rc |= subprocess.call(cmd)
    return rc


# ---- rehearsal on vcan0 --------------------------------------------------------------------

def cmd_rehearse(a) -> int:
    """The whole sequence against canopen-node-sim on vcan0: no real drive."""
    if link_info("vcan0") is None:
        if not a.setup_vcan:
            raise SystemExit("no vcan0: run with --setup-vcan (sudo: modprobe vcan, ip link add vcan0 type vcan, up)")
        for c in (["modprobe", "vcan"], ["ip", "link", "add", "vcan0", "type", "vcan"], ["ip", "link", "set", "vcan0", "up"]):
            r = run(["sudo", "-n", *c])
            if r.returncode:
                raise SystemExit(f"sudo {' '.join(c)}: {r.stderr.strip()}")
    if mount_rt_running():
        raise SystemExit("mount-rt is already running: stop it first (tools/mm stop rt)")
    results: dict = {}
    tests = find_bin("maxmount_rt_tests")
    if tests:
        r = run([str(tests), "--gtest_filter=SocketCan.*"], env={**os.environ, "MAXMOUNT_TEST_CAN": "vcan0"})
        results["socketcan_tests"] = {"returncode": r.returncode, "tail": r.stdout[-1500:]}
        print(r.stdout[-800:])
    sim_bin = find_bin("canopen-node-sim")
    if sim_bin is None:
        raise SystemExit("canopen-node-sim not built (Linux build)")
    _, el = load_system(SYS_VCAN)
    zero = round(-float(el.get("offset_deg", 0)) / 360 * float(el["counts_per_rev"]))
    state_dir().mkdir(parents=True, exist_ok=True)
    sim_log = open(state_dir() / "canopen-node-sim.log", "w")
    node = subprocess.Popen([str(sim_bin), "--interface", "vcan0", "--node", str(el.get("node", 2)),
                             "--position", str(zero), "--ppm", "50"], stdout=sim_log, stderr=subprocess.STDOUT)
    env = {**os.environ, "SYS": str(SYS_VCAN)}
    rc = 1
    try:
        time.sleep(1.0)
        if node.poll() is not None:
            raise SystemExit(f"canopen-node-sim exited ({node.returncode}): see {sim_log.name}")
        r = run([str(ROOT / "tools/mm"), "start", "rt"], env=env)
        print(r.stdout + r.stderr)
        time.sleep(4.0)
        a.yes = True
        results["moves"] = do_moves(a, SYS_VCAN, sim=True)
        a.speeds, a.sweep_from, a.sweep_to = [900.0], -2.0, 2.0
        results["sweep"] = do_sweep(a, SYS_VCAN, sim=True)
        results["restart"] = rehearse_restart(a, node)
        ok = (not results["moves"]["aborted"] and not results["sweep"]["aborted"] and results["restart"]["latched"] and results["restart"]["recovered"]
              and results.get("socketcan_tests", {}).get("returncode", 0) == 0)
        rc = 0 if ok else 1
    finally:
        run([str(ROOT / "tools/mm"), "stop", "rt"], env=env)
        node.send_signal(signal.SIGINT)
        try:
            node.wait(5)
        except subprocess.TimeoutExpired:
            node.kill()
    save(out_path(a, "rehearse"), results)
    print("rehearsal:", "PASS" if rc == 0 else "FAIL", f"(simulated drive log: {sim_log.name})")
    return rc


def rehearse_restart(a, node: subprocess.Popen) -> dict:
    """A simulated drive power cycle while enabled: mount-rt must fault the axis ("drive
    restarted", 0xFF02), and after a FaultReset leave it disabled until a new Enable."""
    s = Session(a, SYS_VCAN)
    try:
        s.enable()
        time.sleep(1.0)
        node.send_signal(signal.SIGUSR1)
        end, st = time.monotonic() + 3, ""
        while time.monotonic() < end:
            st = s.state()
            if st == "FAULT":
                break
            time.sleep(0.05)
        code = s.axis().error_code
        s.c.fault_reset()
        end, after = time.monotonic() + 5, ""
        while time.monotonic() < end:  # mount-rt re-runs the set-up, then the reset can clear
            after = s.state()
            if after != "FAULT":
                break
            s.c.fault_reset()
            time.sleep(0.5)
        time.sleep(1.0)
        after = s.state()  # settled: must not have re-enabled by itself
    finally:
        s.close()
    r = {"state_after_power_cycle": st, "error_code": code, "state_after_reset": after,
         "latched": st == "FAULT", "recovered": after == "SWITCH_ON_DISABLED"}
    print(f"power cycle while enabled: {st}, 0x{code:04X}; after FaultReset: {after}")
    return r


# ---- main ----------------------------------------------------------------------------------

def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="step", required=True)
    rp = sub.add_parser("range", help="this session's el limits (after checking the mount by eye)")
    rp.add_argument("lo", type=float, help="lowest el, deg")
    rp.add_argument("hi", type=float, help="highest el, deg")
    zp = sub.add_parser("zero", help="latch el's current position (level it with a bubble level first)")
    zp.add_argument("--deg", type=float, default=0.0, help="what el reads now, deg (default 0: level)")
    zp.add_argument("--yes", action="store_true")
    zp.add_argument("--system", default=str(SYS_CAN))
    zp.add_argument("--abort-arcsec", type=float, default=120.0)
    zp.add_argument("--out")
    sp = sub.add_parser("slew", help="one axis to an angle (stays enabled unless --disable)")
    sp.add_argument("--axis", default=AXIS)
    sp.add_argument("--to", type=float, required=True, help="target, deg (the axis frame)")
    sp.add_argument("--speed", type=float, default=2.0, help="deg/s (capped by the system's limit)")
    sp.add_argument("--acc", type=float, default=2.0, help="deg/s^2 (capped by the system's limit)")
    sp.add_argument("--disable", action="store_true", help="disable at the end (default: hold)")
    sp.add_argument("--yes", action="store_true")
    sp.add_argument("--system", default=str(SYS_CAN))
    sp.add_argument("--abort-arcsec", type=float, default=120.0)
    sp.add_argument("--out")
    for name in ("preflight", "rehearse", "monitor", "moves", "sweep", "logger"):
        p = sub.add_parser(name)
        p.add_argument("--out", help="output base path (no suffix)")
        p.add_argument("--yes", action="store_true", help="the go-ahead for this step")
        p.add_argument("--abort-arcsec", type=float, default=120.0, help="quick stop above this following error")
        p.add_argument("--speeds", type=float, nargs="+", default=[180.0], help="sweep speeds, arcsec/s")
        p.add_argument("--from", dest="sweep_from", type=float, help="sweep: from this el (default: the range's low end)")
        p.add_argument("--to", dest="sweep_to", type=float, help="sweep: to this el (default: the range's high end)")
        p.add_argument("--decimate", type=int, default=5, help="sweep: keep every Nth cycle (5: 200 Hz)")
        p.add_argument("--compare", help="sweep: an earlier sweep's output base, to test repeatability")
        p.add_argument("--duration", type=float, default=20.0, help="monitor: seconds")
        p.add_argument("--port", default="/dev/ttyUSB0", help="logger: RS-232 port")
        p.add_argument("--setup-vcan", action="store_true", help="rehearse: create vcan0 with sudo -n")
        p.add_argument("--system", default=str(SYS_CAN),
                       help="moves/sweep: the running mount-rt's system file (after `range`: its session file)")
    a = ap.parse_args(argv)
    return {"range": cmd_range, "zero": cmd_zero, "slew": cmd_slew, "preflight": cmd_preflight, "rehearse": cmd_rehearse, "monitor": cmd_monitor, "moves": cmd_moves,
            "sweep": cmd_sweep, "logger": cmd_logger}[a.step](a)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))

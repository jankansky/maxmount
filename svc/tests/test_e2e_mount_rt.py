# SPDX-License-Identifier: GPL-3.0-or-later
"""End to end: mount-svc plans and streams a trajectory to a real `mount-rt --serve` running the
simulated mount, over Zenoh on loopback TCP. Skipped unless a mount-rt built with
-DMAXMOUNT_WITH_ZENOH=ON is found (MAXMOUNT_RT, or build*/rt/mount-rt in the repo)."""
import contextlib
import os
import random
import shutil
import subprocess
import time
from pathlib import Path

import numpy as np
import pytest
import yaml

from maxmount_svc import kinematics, planner, tracker
from maxmount_svc.config import load_system
from maxmount_svc.mount import MountClient
from maxmount_svc.proto import mpb

from .conftest import DEG, NS, GreatCircleTarget

REPO = Path(__file__).resolve().parents[2]


def _mount_rt():
    candidates = [os.environ.get("MAXMOUNT_RT")] + sorted(str(p) for p in REPO.glob("build*/rt/mount-rt"))
    for c in candidates:
        if c and Path(c).is_file() and _has_zenoh(c):
            return c
    return None


def _has_zenoh(binary):
    # A build without Zenoh refuses --serve immediately.
    p = subprocess.run([binary, "--serve", "--period-us", "abc"], capture_output=True, text=True, timeout=10)
    return "MAXMOUNT_WITH_ZENOH" not in (p.stdout + p.stderr)


@contextlib.contextmanager
def serve_system(tmp_path, patch=None):
    """mount-rt --serve on the sim-altaz system (patch(doc) may change it first), and a client."""
    binary = _mount_rt()
    if not binary:
        pytest.skip("no mount-rt built with Zenoh")
    shutil.copytree(REPO / "config" / "drives", tmp_path / "drives")
    sys_dir = tmp_path / "systems" / "e2e"
    sys_dir.mkdir(parents=True)
    doc = yaml.safe_load((REPO / "config/systems/sim-altaz/system.yaml").read_text())
    # The tests run at the wall-clock time, so at some hours the real Sun would sit in their way:
    # mount-rt's Sun keep-out is off here unless a test turns it on (test_sun_keepout_*).
    doc["sun_keepout"] = {"enabled": False}
    if patch:
        patch(doc)
    port = random.randint(20000, 40000)
    doc["zenoh"] = {"site": f"e2e{os.getpid()}", "listen": [f"tcp/127.0.0.1:{port}"], "multicast_scouting": False}
    (sys_dir / "system.yaml").write_text(yaml.safe_dump(doc))
    proc = subprocess.Popen(
        [binary, "--system", str(sys_dir / "system.yaml"), "--serve", "--rt-prio", "0"],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
    )
    settings = load_system(sys_dir / "system.yaml")
    settings.socrates.alert = False  # no SOCRATES download behind a test's back (test_socrates screens canned data)
    settings.transients.enabled = False  # nor GraceDB / the supernova list (test_transients uses canned data)
    settings.notify.enabled = False      # and never a push notification
    settings.zenoh.listen = []
    settings.zenoh.connect = [f"tcp/127.0.0.1:{port}"]
    try:
        with MountClient(settings.zenoh) as client:
            client.telemetry(timeout=10.0)
            yield client, settings
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=15)
        except subprocess.TimeoutExpired:
            proc.kill()


@pytest.fixture
def served(tmp_path):
    with serve_system(tmp_path) as s:
        yield s


def test_slew_and_track_a_moving_target(served):
    client, settings = served
    t0 = time.time_ns() + 1 * NS
    target = GreatCircleTarget(t0, a0=60 * DEG, d=30 * DEG, rate=2.0 * DEG, start=20 * DEG)
    near = client.axis("az").cmd_position_rad
    plan = planner.plan_mode("normal", target, t0, t0 + 25 * NS, settings.az, settings.el, settings.tracking, near_az=near)
    assert plan.feasible, plan.problems

    before = client.telemetry(fresh=True).loop
    stats = tracker.track(client, plan, settings.tracking, disable_after=False)
    after = client.telemetry(fresh=True).loop
    assert stats["samples"] > 50
    # Where mount-rt's limiter is not intervening, its command matches the plan (Hermite
    # interpolation of 20 Hz points).
    assert np.degrees(stats["max_cmd_plan_rad"]) * 3600 < 10
    # Missed cycles make the limiter catch up (and say so). How often depends on the host: none
    # on the PREEMPT_RT Pi, some on a desktop OS, constantly in a Docker Desktop VM. Only judge
    # the limiter's share when the loop kept time.
    missed = (after.overruns - before.overruns) / max(1, after.cycles - before.cycles)
    if missed < 0.01:
        assert stats["limited_samples"] < 0.5 * stats["samples"], f"missed {missed:.1%} of cycles"
    assert np.degrees(stats["max_cmd_act_rad"]) < 0.05

    # The plan ends with the target moving at 2 deg/s: when the points run out mount-rt
    # decelerates at the axis limit and holds (starved), a little past the last point.
    tel = client.telemetry(fresh=True)
    axes = {a.axis: a for a in tel.axes}
    assert axes["az"].flags & 2
    a_end, _ = plan.mech(plan.end_ns)
    v_end = (plan.mech(plan.end_ns)[0] - plan.mech(plan.end_ns - NS // 10)[0])[0] * 10
    max_overshoot = v_end**2 / (2 * settings.az.max_acc)  # stopping at the axis acceleration
    # Where exactly it stops depends on when the last points ran out (host timing); the safety
    # property is that the stop is bounded. If the loop was missing cycles, the axis may still
    # have been catching up (moving faster than the target) when the points ran out, so the
    # bound only holds when it kept time. The C++ limiter tests cover the stop itself.
    if missed < 0.01:
        assert abs(axes["az"].act_position_rad - a_end[0]) <= max_overshoot + 0.02 * DEG

    ok, msg = client.disable()
    assert ok, msg
    deadline = time.monotonic() + 5
    while client.telemetry(fresh=True).enabled and time.monotonic() < deadline:
        pass
    assert not client.telemetry(fresh=True).enabled


def test_sun_keepout_holds_a_slew_into_the_sun_at_the_edge(tmp_path):
    """mount-rt computes the Sun itself (checked against ERFA here) and cuts off a trajectory
    aimed at it, holding az/el just outside tracking.sun_min_sep_deg."""
    from maxmount_svc import astro

    def keepout_on(doc):
        doc["sun_keepout"] = {"enabled": True}

    with serve_system(tmp_path, keepout_on) as (client, settings):
        k = client.telemetry(fresh=True).sun_keepout
        assert k.state == 3 and k.has_sun  # active, site from the system file
        sun_az, sun_el = astro.sun_observed(np.int64(time.time_ns()), settings.site)
        sep = astro.separation(k.sun_az_rad, k.sun_el_rad, sun_az, sun_el)
        assert np.degrees(sep) < 0.05  # refraction models differ a little near the horizon
        radius = np.radians(settings.tracking.sun_min_sep_deg)
        assert k.radius_rad == pytest.approx(radius)

        a_sun = (float(sun_az) + np.pi) % (2 * np.pi) - np.pi  # the az within +-180 of the start (0)
        e_sun = float(sun_el)
        if e_sun < np.radians(-44):
            pytest.skip("the Sun is below the el axis' range now")
        if astro.separation(0.0, 0.0, sun_az, sun_el) < radius + np.radians(5):
            pytest.skip("the mount's start pose is next to the Sun now")
        for axis in ("az", "el"):
            ok, msg = client.enable(axis)
            assert ok, msg
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            if all(a.state == mpb.DRIVE_STATE_OPERATION_ENABLED for a in client.telemetry(fresh=True).axes):
                break
        # A straight slew in axis space from (0, 0) to the Sun's pose over 15 s, then holding.
        t0 = time.time_ns() + NS // 2
        pts = {"az": [], "el": []}
        T = 15.0
        for i in range(0, 361):
            s = i * 0.05
            u = min(s, T) / T
            f = 0.5 * (1 - np.cos(np.pi * u))
            fd = 0.5 * np.pi / T * np.sin(np.pi * u) if s < T else 0.0
            tn = t0 + int(s * NS)
            pts["az"].append((tn, a_sun * f, a_sun * fd))
            pts["el"].append((tn, e_sun * f, e_sun * fd))
        client.send_points(pts)
        time.sleep(T + 3)
        tel = client.telemetry(fresh=True)
        k = tel.sun_keepout
        assert k.stop_reason == 1, k  # trajectory cut off
        axes = {a.axis: a for a in tel.axes}
        assert all(a.state == mpb.DRIVE_STATE_OPERATION_ENABLED for a in axes.values())  # held, not disabled
        assert axes["az"].buffered_points == 0
        sep_cmd = astro.separation(*kinematics.from_mech(axes["az"].cmd_position_rad, axes["el"].cmd_position_rad),
                                   sun_az, sun_el)
        assert radius <= sep_cmd < radius + np.radians(3)
        ok, msg = client.fault_reset()
        assert ok, msg
        deadline = time.monotonic() + 2
        while client.telemetry(fresh=True).sun_keepout.stop_reason and time.monotonic() < deadline:
            pass
        assert client.telemetry(fresh=True).sun_keepout.stop_reason == 0
        client.disable()


def test_unknown_axis_is_rejected(served):
    client, _ = served
    ok, msg = client.enable("dec")
    assert not ok and "unknown axis" in msg
    st = client.telemetry().axes[0].state
    assert st != mpb.DRIVE_STATE_OPERATION_ENABLED

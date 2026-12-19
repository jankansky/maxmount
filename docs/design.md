# maxmount — Observatory Control System Design

## Overview and goals

maxmount is an open-source (GPLv3) observatory control system: a Raspberry Pi acts as EtherCAT
master for a high-rate alt-az mount, with the primary goal of tracking LEO satellites. LinuxCNC
is replaced by a dedicated C++ real-time controller.

- **Satellite tracking:** LEO passes at up to ~1.1°/s with arcsecond-class pointing, including overhead passes.
- **Astronomical tracking:** sidereal and non-sidereal targets, with autofocus and long-exposure support.
- **Automation:** fully unattended remote operation, with a web GUI for monitoring and manual control.
- **Portability:** set up on a tripod pier at a new site and re-model in minutes.
- **Generic platform:** any CiA 402 EtherCAT drive and any supported mount geometry, by configuration. The hardware below is the reference setup.

## Reference hardware

Custom alt-az mount on an iOptron tri-pier, with elevation travel from −45° through zenith to +180°.

| Subsystem | Hardware | Notes |
| --- | --- | --- |
| Azimuth axis | Aerotech ADRT-150-115 direct-drive stage (ES17474) | Sin/cos encoder + Hall sensors; no gearing |
| Elevation axis | Teknic Hudson M-2321P-LN-16D → Bell-Everman ServoBelt reduction | Dual-loop: motor encoder for velocity, load encoder for position |
| Elevation load encoder | Renishaw RGH41 tape readhead + REE2000 interpolator | About 10 nm per count; check max count rate vs. drive input |
| Drives | 2× Technosoft iPOS4808 BX-CAT | CiA 402 over EtherCAT, CSP mode |
| Computer | Raspberry Pi 4B with PREEMPT_RT kernel | One core isolated for the RT loop |
| Telescope | Celestron C8, primary mirror to be locked, Starizona SCT Corrector IV (0.63× reducer/coma corrector) | External motorized focuser |
| Widefield camera | Allied Vision Prosilica GS1380 (ICX285 CCD, mono, global shutter, 1360 × 1024, 6.45 µm) + 35 mm lens: 14.3° × 10.8°, 38″/px | Through-axis Ethernet; acquisition and plate solving |
| Narrow-field camera | ZWO USB3 behind the C8: ASI224MC now (colour, 3.75 µm, 1304 × 976); a 2.9 µm mono sensor planned | Through-axis USB; fast region-of-interest tracking |
| Stills camera | Nikon D500 (APS-C, 4.22 µm, 5568 × 3712, not astro-modified) | Deep-sky and satellite stills; gphoto2 control; no ROI streaming |
| GNSS | u-blox M8 USB receiver (1546:01a8) | Location and backup time; add a PPS-capable module for timing |

## System architecture

The Pi 4 runs everything needed to move the mount and track a target; the laptop is a browser
client over WiFi, so losing it never affects a pass in progress.

```
                         Laptop (browser GUI)
                                 │ WiFi
┌─────────────────────── Raspberry Pi 4 · PREEMPT_RT ───────────────────────┐
│  gui-gateway      mount-svc            camera-svc          supervisor     │
│  web GUI, REST,   targets, SGP4, ERFA, capture, centroid,  safety, weather,│
│  WebSocket        model, pass planner  plate solve, focus  scheduler      │
│ ───────────── Zenoh router · pub/sub + queries · Protobuf ─────────────── │
│                                  │ trajectory ↓ / telemetry ↑             │
│   isolated core ─►  mount-rt · C++ · 1 kHz                chrony + gpsd   │
│                     SOEM CiA 402 CSP, Hermite interp,     GPS-disciplined │
│                     limits, watchdog, encoder history     system clock    │
└──────────┬───────────────────┬──────────────┬──────────────────┬──────────┘
   eth0 · EtherCAT        USB-Ethernet       USB3            PPS (GPIO), USB
           │                   │              │                  │
  iPOS Az ── iPOS El       GigE camera     ZWO camera        GNSS + PPS
  (ADRT)    (Teknic+tape)  (widefield)     (behind C8)
```

Non-RT services share cores 0–2 and talk over Zenoh; `mount-rt` owns the isolated core and
exchanges data with Zenoh only through a lock-free ring and a bridge thread. Each Ethernet port
has one job: `eth0` is EtherCAT only, the USB-Ethernet adapter serves the GigE camera, and WiFi
serves the laptop (the Pi acts as an access point in the field).

## Real-time mount controller

`mount-rt` runs CiA 402 Cyclic Synchronous Position (CSP, mode 8) at 1 kHz with distributed
clocks, using SOEM as the EtherCAT master. CSP was chosen over the drive's buffered PVT mode for
low correction latency (~1–2 ms vs. 60 ms+) and direct alignment of motion to UTC.

- **Process model:** one `SCHED_FIFO` thread on an isolated core; memory locked; no allocation, I/O or Zenoh calls in the loop.
- **Trajectory input:** time-tagged (t, position, velocity) points at 20–50 Hz from `mount-svc`, buffered about 0.5–2 s ahead.
- **Interpolation:** cubic Hermite per 1 ms cycle, giving the same smoothness as drive-side PVT. Velocity feedforward via 0x60B1 and torque feedforward via 0x60B2 where the drive supports them.
- **Limits:** soft position limits with a braking envelope, azimuth cable-wrap accounting, velocity and acceleration clamps per axis.
- **Sun keep-out:** no command takes the telescope within `tracking.sun_min_sep_deg` of the Sun, whatever moves the axes (see [Sun keep-out in mount-rt](#sun-keep-out-in-mount-rt)).
- **Fault handling:** CiA 402 state machine per drive; faults are never reset automatically; quick stop on fault, trajectory starvation or lost heartbeat.
- **Telemetry:** a lock-free ring carries per-cycle commanded and actual positions to a bridge thread, which publishes on Zenoh. A timestamped encoder history lets camera frames be matched to true pointing.
- **Backends:** a `Fieldbus` interface with a SOEM CSP backend and a simulated backend for development and CI. A CANopen backend with drive-side PVT is designed for the MY-CAN-STO drives (see below).
- **Acceptance test:** 1 kHz with cameras, WiFi and services loaded; worst-case cycle jitter well under 1 ms and zero lost frames over several hours.

### System identification

`mount-rt` can add a periodic multisine to one enabled axis's command (`MountCommand.excite`).
It is RT-safe: up to 512 tones rotated as phasors, about 3 µs per cycle on a Pi 4, and only while
exciting.
- **Signal:** each tone is a harmonic of the period, with Schroeder phases. There is one fade-in
  and one fade-out period around the steady ones. An optional 1/f² shaping above a corner keeps
  the acceleration flat.
- **Data:** the raw telemetry carries the excitation, the motor encoder (Technosoft 0x2088 in
  dual loop), velocity and torque.
- **Analysis:** `mount-svc` (`ident.py`) averages the steady periods and computes:
  - the plant for each encoder (torque → position) and the closed loop;
  - the inertia, from |G|·ω² where the axis moves as a rigid body;
  - resonances and antiresonances, from the well-measured points only;
  - notch suggestions as iPOS BiQuads.
- **Quality gates:** scatter between periods, torque dropouts (the drive's own notches), an
  undithered encoder's resolution floor, and torque saturation.
- **Simulator:** each axis can have a `sim:` plant in `system.yaml` (rigid inertia plus modes,
  or a two-mass belt) behind a model of the iPOS servo, with filters and feedforward. The whole
  chain is tested end to end without hardware.

**Controller design** (`tuning.py`):
- **Plant model:** a rigid inertia plus the identified modes and a delay, fitted to one or two
  measurements on the well-measured points.
  - Both encoders share the modes; each has its own participations.
  - A collocated encoder's non-positive modes are dropped.
  - Motor-side participations come from antiresonances when the motor encoder is too coarse.
- **Controller model:** the drive's slow loop, in z at the loop rate: position P, speed PI on
  the backward-difference motor velocity, velocity and acceleration feedforward, BiQuads, and one
  sample from position to torque.
- **Analysis:** margins and the peak sensitivity with the loop broken at the torque, plus the
  closed loop and the torque disturbance → position response.
- **Model check:** the current controller's predicted closed loop is compared with the measured
  one.
- **Automatic design:** the highest speed-loop bandwidth (kv = J·ω, ki = ω/5, kp = ω/4,
  acceleration feedforward = J) that meets:
  - phase margin, gain margin and peak sensitivity;
  - a crossover of at most fs/8;
  - a limit on the torque noise from encoder quantization (which is what limits a coarse motor
    encoder).
- **Filters in the design:** notches where the loop reaches a mode, an optional low-pass, and
  existing notches kept where a torque dropout shows no mode (one may hide under them).
- **Measuring under the notches** (`drivemem.py`): a notch removes the torque at its own
  frequency, so a mode that moved under one (after a payload change) cannot be measured, and a
  kept notch cannot be re-centred. The **notches off** measurement reads the drive's BiQuads and
  gains from its data memory through `MountCommand.sdo` (Technosoft 0x2064/0x2065/0x2066). It
  checks that they decode as stable filters and positive gains, then:
  - sets the notches to pass-through and scales KPP/KIP/KPS/KIS (0.5) with the axis disabled;
  - measures;
  - writes every word back and reads it back.

  mount-rt allows only the objects the drive descriptor lists under `service_sdo`. The address
  register is limited to data memory, and writes are allowed only while the axis is disabled.
  The memory map (`memory:` in the descriptor) must be marked verified for the firmware. The
  simulated drive emulates these objects. The model check uses the controller that actually ran
  during the measurement.
- **In the simulator:** a design can be loaded into the simulated drive (`MountCommand.sim_servo`)
  and measured again. In the tests the measurement matches the prediction to about 0.15 dB (el)
  and 1.5 dB (az).

Next steps:
- verify the BX-CAT drive memory map (`hardware/commissioning.md`, "Drive memory map");
- convert load-side gains to iPOS units;
- write a design's gains and filters to drive RAM to test, then to EEPROM (the RAM path exists
  now, for the notches-off measurement).

### CANopen backend with drive-side PVT (design sketch, 2026-12-18)

The iPOS4808 MY-CAN-STO drives (el now, az after its swap from the BX-CAT) have no CSP:
firmware F514K offers profile position, profile velocity, homing and interpolated position
(0x6502 = 0x001F0065). `mount-rt` therefore gets a second motion path in which the drive
interpolates, and `mount-rt` streams points ahead of time instead of a set-point every cycle.
**The EtherCAT path stays:** the SOEM CSP backend and the BX-CAT descriptors remain supported and
tested, `fieldbus.backend` (`soem`, `canopen`, `sim`) selects the bus per system, and the
`Controller` drives cyclic and point-streamed axes side by side, so a mixed mount (one axis on
each bus) is possible. Built and tested in simulation (2026-12-18, see *Implemented* below);
not yet run on el. The objects are from Technosoft's iPOS CoE manual (P091.064,
chapter 8), which the CANopen firmware shares; the items marked *check* are verified on el
before code depends on them.

**Drive side (Technosoft interpolated position, mode 7, sub-mode PVT):**
- **Mode:** 0x6060 = 7, 0x60C0 = −1 (PVT, cubic). Legacy PT/PVT needs 0x208E bit 8 = 0; el
  reads 0x0100, so the start-up set clears it (a RAM write).
- **Point format (0x60C1 sub 1 + 2, 64 bits, one RxPDO):** position 24-bit, velocity 24-bit
  fixed 16.8 in counts per slow-loop sample, segment time 9-bit in samples (≤ 511 ms), a 7-bit
  integrity counter. The drive interpolates a cubic per segment on its 1 ms slow loop.
- **Relative positioning (controlword bit 6 = 1):** each point carries the displacement from the
  previous one. A 24-bit absolute position covers only ±8.4 M counts (el ±118°, az ±249°), less
  than either axis's travel — *check* how the firmware extends it; relative avoids the question.
  The host computes every displacement as the difference of integer absolute targets, so
  rounding never accumulates. A lost point is detected, not silently absorbed, by the drive's
  integrity check plus the host comparing the drive's counter (0x2072 bits 0–6) and demand
  position (0x6062) with its own.
- **Integrity counter rule (TML help, PVTP / SETPVT / PVTSTS):** a point is accepted only if its
  counter **equals** the drive's internal counter, which starts at 0 after power-up, is
  incremented on every accepted point, can be set with 0x2074 bit 13 + bits 0–6, and is reported
  in 0x2072 bits 0–6. So the next point carries the value 0x2072 reports, not that value + 1. The host also compares the
  drive's demand position (0x6062) with its own running target.
- **Buffer:** length 0x2073 (default 7; write-only, so the maximum needs a write test), low threshold in 0x2074 bits 8–11.
  0x2072 reports empty / low / full / integrity error and the current counter, and every change
  of it sends an emergency message (code 0xFF01, 0x2072 in bytes 3–4).
- **Starvation is safe by design:** if the buffer empties with a non-zero last velocity, the
  drive quick-stops by itself (0x2072 bit 11); a last point with velocity 0 holds position.

**Host side (`mount-rt`):**
- **Interface change:** see *Integration with the Controller* below (2026-12-18). It
  supersedes the first sketch, in which a `PvtStreamer` read the `TrajectoryBuffer` itself: the
  `Controller` keeps producing one limited command per cycle, sampled a per-axis lead ahead,
  and the CAN backend turns that stream into PVT points.
- **Fixed grid in drive time:** segments of T = 10 or 20 ms (whole samples), so the drive's
  timeline is regular. The k-th point ends at drive time t₀ + kT; the clock model (below) maps
  that to UTC, the Hermite spline is sampled there (position and velocity), the limiter clamps
  it, and the result is converted to counts and 16.8 counts/sample.
- **Lead:** points are sent so that the drive always holds about L = 60–100 ms (3–6 points at
  20 ms, with the low threshold near 2). A new stream from `mount-svc` (a jog, a camera-loop
  correction) reaches the axis after L + T, about 0.1 s — fine for a ~1 Hz camera loop.
- **Loop rate:** no 1 kHz requirement. A 100–200 Hz `SCHED_FIFO` loop handles points, feedback
  and supervision; one isolated core is no longer needed.
- **Stops:** a planned stop is a stream that decelerates to a zero-velocity final point. An
  abort is a CiA 402 quick stop (0x6085 decelerates, 0x605A = 6: the axis stays powered and
  holding); a fault is the drive's own.
- **Identification** stays outside the point stream: multisine excitation through PVT is band-
  limited by T. On CAN it uses the drive's data logger (decoded, `hardware/commissioning.md`; not yet run) or 1 kHz TPDO streaming,
  driven by the Python tools.

**Integration with the Controller (mixed EtherCAT + CAN; design, 2026-12-18).** Reviewed
against `rt/src/core/controller.cpp`. Goal: az on EtherCAT (CSP, 1 kHz) and el on CAN (PVT) in
one `mount-rt`, all-CAN and all-EtherCAT as special cases, and the simulator beside either.

*How the Controller works today.* One `cycle()` per bus period: `receive()`; drain commands;
per axis: unwrap the position, the following-error trip, the CiA 402 state machine
(`cia402::Master`, controlword every cycle), force-off after 2 s of unwanted torque, commutation
checks, brake state, then one command source — hold (glued to the actual position), brake hold,
homing, stopping (limiter decelerates, then disable), or the trajectory sampled at
`t_now + command_lead` and passed through the `MotionLimiter`; excitation added; outputs
(controlword, mode 8, target, velocity offset, probe bits); telemetry; `send()`.

*The key choice: a per-axis command lead.* A CAN axis is sampled `lead = L + T` ahead
(≈ 100 ms: 60–100 ms of drive buffer plus one 20 ms segment) instead of 1 ms. Everything that
produces the command — limiter, trajectory, stopping, holding — then works unchanged: its
output is still "where the axis should be at time τ = t_now + lead". The backend keeps the last
few (τ, pos, vel) samples per streaming axis and, whenever the next grid point's time (drive
time t₀ + kT, mapped to the Pi's clock by the clock model) is covered, evaluates the cubic
Hermite between the bracketing samples and sends that point. Points therefore leave about L
before they execute, with no separate streamer reading the `TrajectoryBuffer`, and one code
path serves both kinds of axis. In an all-CAN system the loop can run at 100–200 Hz with the
same code (the samples are then 5–10 ms apart; the Hermite through them is still exact for the
limiter's piecewise-polynomial output to well under a count).

*Changes in the Controller (small):*
- `AxisConfig.command_lead_ns` (per axis; default from `realtime.command_lead_us`), and the
  backend reports the lead it needs (`Fieldbus::command_lead_ns(drive)`), which wins.
- **A per-axis command delay line** (ring of recent commands, each tagged with the time it is
  due, found by time and interpolated across missed cycles, so overruns do not shift it): the
  following-error trip compares the actual position with the command *due now*, not the one
  for t + lead (otherwise v × 100 ms ≈ 0.2° at 2 °/s would trip it); telemetry `cmd_pos`
  /`cmd_vel` also report the command due now, so `mount-svc`, the GUI's error display and
  `tracker.py` keep their meaning. The lead command is added to telemetry as `cmd_lead_pos`.
- **Stopping waits for the stream to drain:** "at rest → disable" becomes "limiter at rest and
  `lead` elapsed since" (the drive is still executing buffered points until then).
- **Outputs carry the time:** `Cia402Outputs` gains `target_time` (ns, the τ the target is for)
  and `target_velocity` (counts/s, not drive units); cyclic backends ignore both. The
  `Controller` keeps writing mode 8; a streaming backend maps it to mode 7 / −1 itself and adds
  controlword bit 6 (relative) and bit 4 (start interpolation, set by the backend only once
  the first points are buffered, cleared when the axis leaves Operation Enabled).
- **Per-drive input freshness:** `Cia402Inputs.rx_time` (ns of the newest frame). CAN inputs
  arrive every 2–10 ms, so a CAN axis's checks must not assume a new sample every cycle; a
  stale CAN axis (> 3 TPDO periods) is treated like a lost EtherCAT frame.
- **Capabilities per drive** (`Fieldbus::caps(drive)`): `streaming`, `touch_probe`,
  `excitation_max_hz`, `brake`. The `Controller` refuses what an axis cannot do instead of
  doing it badly.

*What each feature does on a streaming (CAN) axis:*
| Feature | On a CAN/PVT axis |
|---|---|
| Trajectory, limiter, jog, slew | unchanged (sampled at t + lead) |
| Disable (decelerate, then off) | limiter decelerates in command time; disable once drained (≈ lead later) |
| Quick stop | immediate and drive-side (controlword), not delayed by the lead; 0x605A = 6 holds powered; the backend then clears the buffer and re-anchors before the next enable. As on every axis, the Controller turns the power stage off after 2 s of held torque (decided 2026-12-18: el is to be balanced, and nothing is in reach if it is not quite) |
| Following-error trip | against the delayed command; the drive's own following-error protection stays primary |
| Fault, fault reset | unchanged (statusword/controlword via PDO); emergencies decoded into `error_code` |
| Force-off after 2 s | unchanged |
| Homing | refused at first (`NotConfigured`): el has no reference mark; az homes on EtherCAT. Later possible with the touch probe (latched drive-side, exact) at slow speeds |
| Excitation (identification) | refused at first. Not a PVT limit as such: each point carries its own segment time (1–511 samples), so the backend could switch to 1–2 ms points while exciting (≈ 50–125 Hz usable, 7–13 % bus load, a deeper buffer against USB stalls). The harder part is the response at 1 kHz with exact timing: TPDOs carry Pi-side (USB-jittered) timestamps, so the drive's data logger is the clean source (decoded from EasyMotion II; `tools/tml_logger.py` over RS-232, `tools/drive_logger.py` through mount-rt, which may start it while the axis moves; first drive test pending). Until then identification on CAN stays with the Python tools |
| Brake | unchanged logic; el has none |
| Commutation checks | search watch unchanged. The runaway check differences positions twice over 10 ms windows; with USB-jittered CAN timestamps that is noise (1 ms at 1 °/s ≈ 20 °/s² of false acceleration). Later: torque and velocity (0x6077, 0x606C) in one TPDO with the drive clock, over 30–50 ms windows (slower, ≈ 50–100 ms). Off for now (el: not configured) |
| Probe watch | off on CAN axes |
| Telemetry | as today, plus `buffered` = drive buffer points, PVT status (0x2072), clock offset and its uncertainty |

*The bus side:*
- **`MultiFieldbus`** generalises `HybridFieldbus`: N member buses (soem, canopen, sim), each
  axis mapped to (bus, drive). `receive()` / `send()` call every member; freshness is per
  drive; `cycle_correction_ns()` comes from the one bus with distributed clocks (EtherCAT if
  present); `stats()` aggregates, with per-bus counters in telemetry (EtherCAT lost frames and
  working counter; CAN rx overruns, tx retries, emergencies, guard misses). SDOs route per drive.
  `HybridFieldbus` becomes the two-member case.
- **`CanopenFieldbus` (SocketCAN):** an RT socket filtered to the PDO, emergency, guard and NMT
  ids, used non-blocking from `receive()` (drain everything queued, never wait) and `send()`
  (controlword RPDO on change and at 10 Hz; due PVT points; guard RTR every 50 ms; ENOBUFS →
  retry next cycle, counted); a second socket for SDOs from the non-RT thread (start-up table,
  fault diagnosis, buffer clear and counter set on re-anchor, queued from RT and executed
  there). `start()`: NMT pre-operational, the start-up SDO table (PDO maps, mode 7, buffer,
  0x605A = 6, 0x6007, guarding), NMT operational. `supervise()`: guard state, drive
  power-cycle detection (a boot-up message or the RAM settings gone → re-run the table, and
  the gains too, see below).
- **Loop timing in a mixed system:** one 1 kHz loop, phase-locked to EtherCAT's DC as today;
  the CAN work per cycle is a few non-blocking syscalls (µs). The acceptance test gains a CAN
  axis: jitter and lost frames must stay as specified.
- **Relative anchoring:** at interpolation start the backend reads the demand position
  (0x6062, in a TPDO) and sends deltas from it; it tracks the absolute position it has sent,
  so rounding never accumulates, and checks it against 0x6062 continuously.
- **Clock coherence between axes:** az is timed by DC (locked to the Pi's clock), el by its
  drive crystal through the clock model. At 2 °/s 1 ms of skew is 7″, so the clock model must
  hold el's segment times to ≲ 0.2 ms of the Pi's clock; its uncertainty is gated like the Pi's
  own clock error.

*Configuration:* buses become a list; axes name their bus.
```yaml
fieldbus:
  - {name: ecat, backend: soem, interface: eth0, cycle_us: 1000}
  - {name: can, backend: canopen, interface: can0, bitrate: 1000000, segment_ms: 20, buffer_ms: 80}
axes:
  - {name: az, bus: ecat, drive: technosoft_ipos4808_bx_cat, bus_position: 0, ...}
  - {name: el, bus: can, drive: technosoft_ipos4808_my_can_sto, node: 2, ...}
```
The old single-map form stays valid (one bus). A CANopen drive descriptor
(`config/drives/technosoft_ipos4808_my_can_sto.yaml`) holds the PDO maps, the start-up table and
the PVT parameters; the loader refuses an EtherCAT descriptor on a CAN bus and vice versa.

*Gains on CAN drives:* mount-rt does not write gains. el's 8 Hz set must be stored in the
drive's EEPROM (RS-232 tool) before el is run by `mount-rt`; `start()` checks a configured
signature (e.g. KPP/KIP/KDP read by SDO through the drive-memory objects if the MY-CAN-STO
supports them, else 0x6081-style sentinels) and refuses to enable an axis whose gains differ.

*Simulator:* `SimFieldbus` gains streaming drives: a PVT buffer with the integrity counter,
low/empty flags and starvation quick stop, a drive clock with configurable ppm offset and
1 ms tick, and the cubic interpolation feeding the existing plant model. A `sim-altaz` variant
with el streaming tests the whole path on the Mac.

*Implemented (2026-12-18), the backend-independent half:* `canopen::` codec (`pvt.hpp`: the
8-byte point, 0x2072/0x2074 bits, EMCY parse), `LinearClock` (lower-envelope fit of drive
time against host time: offset from the earliest arrivals less the latency floor, the rate
only once 5 s of span are in, until then the prior rate and the last 100 observations) and
`PvtStreamer` (Hermite points on the 20 ms grid from the Controller's time-tagged commands,
sent mid-segment: depth D = 4, low threshold D − 1, so the low emergency arrives at every
segment boundary and is that boundary's time stamp; lead (D + ½) × 20 ms = 90 ms). It fails —
and the backend quick-stops, powers off and reports a latched Fault, error 0xFF01 — on an
integrity error, an overflow, or an empty buffer while running. `sim::SimPvtDrive` and
`SimStreamingFieldbus` simulate the drive side (counter rule, flags and emergencies as
measured on el, ppm clock, 0.15–2 ms random latency each way). In `system.yaml`, an axis's
`sim.streaming: {clock_ppm, latency_ms: [min, max]}` selects it (commented out in sim-altaz).
Results: with a 50 ppm drive clock and 0.3 rad / 6 s cosine moves, el's timing lag matches
cyclic az's within 0.04 ms over 12 s; without the boundary events it drifts to 1 ms. A
300 ms host stall ends in the quick stop and latched fault, cleared by a fault reset. The
`mount-rt --jog el` on the Mac (no real-time scheduling, ~50 overruns) follows to 40″ against
9″ cyclic, the difference the simulator's own cycle-stepped plant under overruns.
*Bench checks still open:* that the low flag clears when the buffer is refilled above the
threshold (else one emergency only), and the boundary-to-emergency offset
(`PvtStreamParams::event_offset_ns`, 0 in the simulator), measured against 0x6062 + 0x1013.

*Implemented (2026-12-18), the CANopen backend:* `canopen::CanopenFieldbus` over a
`CanPort` (`open_socketcan`: raw socket, kernel receive time stamps converted to
CLOCK_MONOTONIC, never blocking; an in-memory port for tests).
- **Start (non-RT, SDO):** refuse a drive that is already enabled; check the descriptor's
  `expect` values (the stored gains, once known); NMT pre-operational; RPDO1 = controlword,
  RPDO4 = the point (0x500 + node), RPDO2/3 off; TPDO1 = 0x6041 + 0x2072 (1 ms inhibit, 100 ms
  timer), TPDO2 = 0x6064 + 0x60F4 (5 ms / 20 ms), TPDO3 = 0x6062 + 0x1013 (10 / 50), TPDO4 =
  0x606C + 0x6077 (10 / 50); 0x208E bit 8 off, mode 7, PVT, buffer 15, clear, counter 0, low
  threshold, 0x605A = 6, 0x6007 = 1, the descriptor's `startup_sdo`, life guarding 100 ms × 3;
  NMT operational.
- **Real time:** `receive()` drains the socket (TPDOs, emergencies, guard replies, SDO replies);
  `send()` streams points, sends the controlword (bit 6 always, bit 4 once preloaded; on change
  and at 10 Hz) and a guard request every 50 ms. At each Operation Enabled the buffer is cleared,
  the low threshold set, and the counter and demand position read (SDO from the RT thread,
  non-blocking), then the stream is anchored there. Frames refused by a full transmit queue are
  kept in order and retried next cycle.
- **SDO:** one non-blocking channel per node, moved along by the RT thread; `read_sdo`,
  `write_sdo` and `supervise()` post to it from other threads.
- **Faults mount-rt holds (Fault in the inputs until a fault reset):** 0xFF01 the stream failed
  (quick stop for 1 s, then the power stage off), 0xFF02 the drive restarted (boot-up seen;
  `supervise()` re-runs the set-up), 0xFF03 nothing heard for 300 ms (bus or adapter lost).
  The drive's own emergencies give `error_code`.
- **Configuration:** `fieldbus.backend: canopen` (all CAN), or `fieldbus.canopen: {interface}`
  beside EtherCAT; per axis `bus: canopen`, `node`; descriptor `profile: canopen_pvt`
  (`config/drives/technosoft_ipos4808_my_can_sto.yaml`). Systems `bench-el-can` (el on CAN, az
  simulated) and `bench-mixed` (az on EtherCAT, el on CAN). Mixed systems run one loop; the
  EtherCAT bus is first in the `MultiFieldbus` and times it.
- **Tested** against `sim::VirtualCanBus` + `VirtualCanopenNode` (el's object dictionary, NMT,
  PDOs as mapped, life guarding, emergencies, PVT through `SimPvtDrive`): with a 50 ppm drive
  clock and 0.15–1 ms latency, a 3 °/s cosine move tracks to 1.2″ peak and 0.04 ms timing; also
  drain and re-anchor, a 2-frame transmit queue, a stalled host (quick stop and latched fault),
  life guarding, a lost bus, a drive restart re-set-up by `supervise()` on another thread, and
  service SDO while running. Built and tested on Linux arm64 (Docker); SocketCAN itself is
  untried until the Pi (Docker Desktop's kernel has no CAN).
- **Telemetry's actual position is a TPDO,** up to ~6 ms old (5 ms inhibit + USB): the error
  display and the following-error trip see v × 6 ms more than the axis has (22″ at 1 °/s).
  The trip limit allows it; a drive-time stamp in that TPDO would let the backend correct it.
- **Not yet:** gains signature (`expect` is empty until the 8 Hz set is stored in EEPROM:
  until then load it into RAM before starting mount-rt, and after any drive power cycle),
  per-system quick-stop deceleration and software limits, CAN counters in telemetry.

*First version (scope):* trajectory/jog/slew, disable, quick stop, fault and reset, life
guarding, telemetry, mixed buses, the simulator. Not yet: homing, excitation and runaway
checks on streaming axes.

**Time: the drive clock model.** The drive counts segments on its own crystal (ppm-level, up to
ms over a pass, 3.6″ per ms at 1 °/s), and CAN has no distributed clocks. `mount-rt` fits drive
time against the PPS-disciplined system clock continuously (offset and rate, a Kalman or
windowed regression):
- **Primary: the drive's clock itself.** 0x1013 (high-resolution timestamp) is a free-running
  counter in µs with 1 ms steps (the slow loop), wrapping every 71.6 min. Read by SDO at 20 Hz
  for 60 s on el (2026-12-18), with the request/reply midpoint as host time: rate −3.7 ppm
  against the GNSS/NTP-disciplined Pi clock, residual 0.29 ms rms — exactly the 1 ms
  quantization (1/√12 ms), so USB jitter (0.57 ms round trip) is negligible and the asynchronous
  reads dither the step away: offset to about 10 µs and rate to about 0.5 ppm per minute.
  It maps into a TPDO (checked), so the clock arrives without polling. *Check* that its ticks
  are the ones that time the PVT segments.
- **Secondary events:** the 0xFF01 emergencies. With the buffer kept near its low threshold, the
  low flag toggles at known segment boundaries, so each emergency marks a known drive time.
  *Check* that the drive sends it at the boundary, not later in its background loop.
- **Secondary:** the demand position (0x6062) in a TPDO, inverted through the known cubic
  segments while the axis moves.
- **Timestamps:** SocketCAN receive time, or the adapter's hardware timestamp where the gs_usb
  firmware offers it (`ethtool -T can0`). USB jitter (0.2–1 ms) averages out over minutes to a
  rate of about 1 ppm and an offset of tens of µs; a fixed latency is calibrated once on the sky.
- **Gate:** like the clock gate in Timekeeping, a satellite pass needs the model's uncertainty
  below a limit (about 0.1 ms).

**Bus set-up (SDO at start, all RAM, redone after every drive power-up):**

| Object | Setting |
|---|---|
| 0x1017 | producer heartbeat 100 ms (the Pi watches the drive) |
| 0x100C, 0x100D | node guarding / life guarding, 100 ms × 3: the drive watches the Pi (el has no heartbeat consumer, 0x1016); loss → 0x6007 = 1 (fault) — verified on el; 0x6007 = 3 (quick stop, holding with option 6) to be tested |
| 0x6085, 0x605A | quick-stop deceleration (per axis), **option 6** (ramp, then stay powered in quick stop active; verified on el) — option 2 powers off |
| 0x6065, 0x6066 | following-error window (0.5° during commissioning) and time |
| 0x607D sub 1/2 | software limits for the session (el's tape blank, az's cable wrap) |
| current limit | lowered for first tests through the drive's RAM (SATP/SATS) by the Python tools |
| 0x208E | bit 8 = 0 |
| 0x6060, 0x60C0 | 7, −1 |
| 0x2073, 0x2074 | buffer length (15 verified); then clear, set counter, low threshold as separate writes, integrity check on (bit 14 = 0) |
| RPDO1 | 0x6040 controlword |
| RPDO2 | 0x60C1 sub 1 + sub 2: the point |
| TPDO1 | 0x6041 statusword, 0x2072 PVT status — on change |
| TPDO2 | 0x6064 position, 0x60F4 following error — event timer 10–20 ms |
| TPDO3 | 0x6062 demand position, 0x6077 torque actual (el has no 0x6078) — event timer 20 ms |
| TPDO4 | 0x1013 drive time (mappable; rate set by the inhibit time, e.g. 200–500 × 100 µs) |
| 0x1800–0x1803 sub 3 | inhibit time down from el's 30 ms (300 × 100 µs) |

Bus load for two axes: 50 points/s, about 150 TPDOs/s and heartbeats per axis — about 7% at
1 Mbit/s, leaving room for SDO service traffic.

**Configuration:** `fieldbus: {backend: canopen, interface: can0, bitrate: 1000000, host_node: 127}`
with per-axis `node`, `pvt: {segment_ms: 20, lead_ms: 80, buffer: 7, low: 2}` and the clock-model
limits. The drive descriptor gains a CANopen variant (no CSP objects, PDO maps as above).

**Testing without hardware:** the simulated fieldbus gets a PVT drive: a segment buffer with the
cubic interpolation, a drive clock with an offset and a ppm error, emergencies with injected USB
jitter, integrity checks, and starvation behaviour. The same tests run against el on the bench:
a recorded sidereal track and a satellite-like profile, compared with the commanded UTC
trajectory through the clock model.

**el survey (2026-12-18, read-only SDO):** 4 RPDOs and 4 TPDOs (default maps: controlword with
mode / 0x607A / 0x60FF; statusword with mode / position / velocity; TPDO3 and 4 disabled);
0x60C2 = 1 ms; 0x6065/0x6066 and 0x607D exist (software limits at the full range, i.e. off);
0x6007 = 1, 0x605A = 2, 0x605E = 2; no 0x1016, 0x1012, 0x1015, 0x6078, 0x6079 or 0x607F.

**el write checks (2026-12-18, axis disabled, RAM, all restored and read back):**
- 0x208E bit 8 clears; 0x6060 = 7 and 0x60C0 = −1 are accepted.
- 0x2073 accepts every length tried up to 1000 without an abort, so the drive does not validate
  it; the real capacity needs a fill test (points load only in Operation Enabled).
- **0x1013 maps into a TPDO** (TPDO4 = 0x1013, 32 bits). With transmission type 255 the drive
  sends it on every change, i.e. every 1 ms, and the event timer does not slow it: the inhibit
  time (0x1803 sub 3, accepted at 0 and 10 × 100 µs) sets the rate. Over 3 s, 3001 frames
  arrived at 0.6–1.1 ms spacing, and host minus drive time stayed within a 1.03 ms band
  (receive jitter plus the 1 ms step). So a drive-timed 1 kHz stream is possible (also for
  identification); for the clock model, an inhibit of 20–50 ms gives 20–50 Hz.

**el fill tests (2026-12-18, enabled in mode 7 with interpolation inactive — controlword bit 4
never set — zero-motion points, three runs, all restored):**
- **Loading by SDO works:** 0x60C1 sub 1 then sub 2 loads one point; no RPDO is needed at low
  rates. The axis held (±0.15″) with points buffered.
- **Capacity equals the length set:** 7 → full (0x2072 bit 13) at the 7th point, 15 → at the
  15th; points sent while full are refused, each with an 0xFF01 emergency. Lengths above 15 were
  not tried (the drive accepts any 0x2073 value, and a length beyond its RAM could overwrite
  other data while enabled).
- **0x2072 bits 0–6 are the drive's integrity counter,** incremented on every accepted point
  (they kept counting across a length change: 0x8007 after re-sizing, then 8, 9, …).
- **The integrity errors were the test scripts' mistake.** They sent the reported counter + 1;
  the rule is "equal". The only fill that worked fits a further detail: the SDO write to
  0x60C1 **sub 1** appears to be what loads a point, using whatever sub 2 then holds. So the
  first point went in with the stale sub 2 (counter 0, matching the drive), and each later one
  carried the previous point's counter, again matching. Every later failure fits the same
  explanation (stale sub 2 ≠ the drive's counter). **Confirmed (2026-12-18, fourth run):** with
  the check on and the counter set to 0 (0x2074 = 0x2000), SDO points written sub 2 then sub 1
  with counter = the drive's counter were accepted (0 → 0x0001, … 3 → 0x0004); a deliberately
  wrong counter (5 with the drive at 4) was refused (0x1004, one 0xFF01 emergency) and the
  correct one then accepted, clearing the error (0x0005); a clear (0x2074 = 0x8000) emptied the
  buffer and kept the counter (0x8005); and four points sent as one RPDO each (0x60C1 sub 1 + 2
  in RPDO4) were accepted in turn (5 → 0x0006 … 8 → 0x0009). The axis held within 0.25″.
- **0x2074 operations go in separate writes** (clear, then threshold); a combined write acted on
  the clear only.
- **The low flag (bit 14) never set** with a threshold of 2 and 1–2 points buffered while
  inactive. That is as documented: low is evaluated as points are taken for execution ("set by
  default when the last PVT point is read and starts to be executed"), and the status message
  is sent only when empty, low, full, integrity error or "PT point received" (bit 10) goes 0 → 1,
  not on empty → not empty. To be seen in the first PVT motion test; the design does not depend
  on it.
- **Also from the help:** PVT positions are limited to 24 bits in either mode ("values outside
  this range are truncated causing unpredictable results"), which confirms relative mode; the
  segment time is 1–511; at least one point must be buffered before interpolation starts; each
  buffer entry is 9 words (PVTBUFBEGIN / PVTBUFLEN set the RAM area, default 7 points = 63
  words), so the capacity is a RAM-layout question, not just 0x2073. On el (serial RAM read,
  F514K addresses): PVTBUFBEGIN 0xC000, PVTBUFLEN 7, CAMSTART 0xCE00, LOG_PTR 0, so the
  length-15 test used 0xC000–0xC086, inside the free area before the cam tables, where only
  an (unused) logger buffer would live; up to about 390 points would fit before 0xCE00.
  PVTSTS read 0x8016 afterwards: empty, counter 22 (7 + 15 accepted points). PVTSENDOFF reads 1,
  yet the 0xFF01 emergencies arrived, so it governs the TML messages to MASTERID, not CANopen.

**el life-guarding test (2026-12-18):** 0x100C = 100 ms, 0x100D = 3, axis enabled and holding
in profile position. The Pi sent guard requests (RTR on 0x702) every 50 ms for 3 s: 59 replies,
0x7F / 0xFF (pre-operational, toggle bit alternating) — guarding works without NMT start, and no
fault. When the requests stopped, the drive faulted **306 ms** after the last one (statusword
0x4238, MER 0x0011) and sent emergencies 0x8130 (life guard error), 0x1000 and 0x7500
(communication); the power stage turned off and el (balanced dummy) moved 0.2″. A fault reset
cleared it (MER 0) and the guarding objects were restored to 0. So a dead Pi, USB adapter or
bus stops the axis within about 0.3 s — and, with no brake, leaves it free: balance matters.

**el PVT motion test (2026-12-18, third run):** a host-streamed relative trajectory of 300
points at 20 ms (+0.3° and back, S-curve 0.5 s to 0.2 °/s, 1 s cruise, 1 s dwells), RPDO4
carrying each point with counter = the drive's counter, about 8 points kept ahead, 15-point
buffer. Results:
- All 300 points accepted, no integrity error; the low emergency came only as the buffer
  drained at the end.
- **The drive clock times the segments:** the demand position (0x6062, TPDO with 0x1013) fits
  the planned Hermite trajectory to 1.2 counts rms with a segment length of 20.0005 ms of
  0x1013 time. Points can be scheduled in drive-clock time, as designed.
- **Relative positioning works:** the demand returned to exactly 0 counts; the axis held within
  0 … −51 counts (≤ 2.5″) in the final dwell.
- Following error (8 Hz gains): peaks +14″ / −16″ at the starts of the legs (model with friction
  +17″ / −31″), 4–5″ rms while cruising at 720″/s, about 1″ rms in the dwells.
- Host-side rules learned from two failed runs: **never block on receive** (a "drain until a
  2 ms gap" loop starved the drive for 0.7 s with PDOs arriving every ~1.4 ms; Python sockets
  with a timeout raise `TimeoutError`, not `BlockingIOError`, even with `MSG_DONTWAIT`); size
  the transmit queue (`txqueuelen` 10 overflowed, ENOBUFS; 100 used) and retry briefly on
  ENOBUFS; parse 0xFF01 emergencies with 0x2072 in bytes 3–4 (little-endian). The starved run
  confirmed the drive's own safeguard: buffer empty with a non-zero last velocity → quick stop
  (0x2072 bit 11), low and empty emergencies on time.

**Quick stop and balance (2026-12-18):**
- With 0x605A = 2 a quick stop while holding in PVT mode powers the drive off within 29 ms
  (statusword 0x4250); the following error then freezes. After the PVT run's (spurious) quick
  stop, el slid **0.21°** unpowered toward increasing counts and stopped; in a repeat at rest it
  crept 60 counts.
- **With 0x605A = 6 the drive stays in quick stop active (0xC617), closed loop** (following error
  −1 count after 2.5 s), and controlword 0x0F returns it to operation enabled. The backend uses
  option 6 so host aborts end in a powered hold; faults, STO and (unless 0x6007 = 3 proves out)
  communication loss still release the axis.
- **el imbalance sweep** (profile position at 0.25 °/s over ±1.5° near horizontal, motor
  current IQ over RS-232): holding torque ≈ **0.34 N·m** at the load (−0.71 A motor), moving
  friction ≈ **0.38 N·m** (0.79 A), both nearly constant over the 3°. The imbalance is about 90 %
  of the friction, so stationary el is held by stiction but a settling axis can slide when
  released — the 0.21° event. **el should be rebalanced** (≈ 1 kg at 3.5 cm), and again with
  the C8; with good balance a released axis stays put.

**Order of work:**
1. Remaining *checks* on el: communication loss with 0x6007 = 3 and 0x605A = 6 (powered hold),
   and a repeat imbalance sweep after rebalancing.
2. *(done)* Controller changes (per-axis lead, delay line, drain-before-disable, time-tagged
   outputs, capabilities) and `MultiFieldbus`, with tests; nothing changes for existing systems.
3. *(done)* The simulated PVT drive, the grid/Hermite point generator and the clock model, with
   tests; a `sim-altaz` option with el streaming.
4. *(done, untried on hardware)* The SocketCAN backend: start-up table, PDOs, emergencies,
   guarding, re-anchoring.
5. Bench runs: az on EtherCAT and el on CAN, as wired; then the acceptance test.

## Targets and tracking

The elevation axis reaching +180° does **not** remove the alt-az zenith keyhole. Every sky
direction can be reached as `(az, el)` or `(az + 180°, 180° − el)`, and the two coincide only at
the zenith. A pass that misses the zenith therefore has two exact tracking solutions with
identical azimuth rates. What the extra range adds is an "over-the-top" mode: azimuth is held
on the vertical great circle that best fits the pass and elevation sweeps through the zenith.
This trades the impossible azimuth rate of a near-zenith pass for a pointing error equal to the
pass's distance from that circle. (An earlier version of this document claimed the keyhole was
removed; the planner's tests check the corrected statement.)

- **Target providers:** sidereal (catalog RA/Dec with proper motion), satellites from TLE/OMM via SGP4 (CelesTrak, Space-Track), ephemeris tables (OEM/CPF), and fixed alt-az positions.
- **Astrometry:** ERFA for time scales, precession-nutation, aberration and refraction from measured pressure and temperature.
- **Pass planner:** plans each pass three ways: exact on the normal branch, exact on the flipped branch (which can suit the cable wrap or elevation limits better), and over-the-top with a bounded pointing error. It checks velocity, acceleration, cable wrap, horizon mask and Sun separation. It prefers an exact plan, falls back to over-the-top within a configured error tolerance, and otherwise rejects the pass.
- **TLE error correction:** live along-track time offset and cross-track offset, adjustable from the GUI or by the camera loop.
- **Closed-loop optical tracking:**
    1. The widefield GigE camera detects the satellite and measures its offset from prediction.
    2. `mount-svc` updates the time and cross-track offsets, which brings the target into the C8 field.
    3. The ZWO camera tracks a small region of interest at 50–200 fps and holds the target centered.
       Done: the ROI follows the target across the sensor (`roitrack.py`: block-sum detection, gated lock, alpha-beta filter, ROI moves that allow for the camera's pipeline latency), each frame's offset from the sensor centre is published on `camera/zwo/centroid`, and `mount-svc` closes the loop (`closedloop.py`): about once a second the averaged offset becomes a time and cross-track correction (satellites) or an az/el axis offset (other targets), solved with the plan's own derivatives, limited to about 20 px of image motion per step. The camera's orientation and scale relative to the axes are calibrated from two small axis moves. Tested against a simulated camera that draws the target where it really is relative to the mount's pointing. Not yet: the real ASI224MC; feed-forward of the mount's corrections to the ROI tracker, which would allow larger steps.
- **Hand control:** jog and offset commands from the GUI apply on top of any target.

## Timekeeping

The system clock must be accurate to about 10 µs, because a LEO target near zenith moves about
4″ per millisecond.

- **Source:** a GNSS module with PPS wired to a Pi GPIO pin (`pps-gpio`), disciplined by chrony through gpsd. The USB u-blox M8 gives position and a backup clock only, since USB carries no PPS.
- **Gate:** `mount-svc` reads chrony's error estimate and refuses to start a satellite pass when the clock is not trustworthy.
- **EtherCAT clocks:** the distributed-clock reference is tied to the PPS-disciplined system clock, so each commanded position happens at a known UTC time.
- **Camera timestamps:** best is a hardware trigger from a GPIO at known times; next is camera PTP; last is host receive time minus a calibrated latency.
- **Pairing:** each frame's mid-exposure time is matched to the `mount-rt` encoder history.

## Automated pointing model

Setting up at a new site takes about 5 minutes: home the axes, plate-solve 6–12 points, and refit
only the site terms.

1. **Plan points:** spread over the sky within the horizon mask, on both sides of zenith, away from the Moon, ordered to minimize slews and cable wrap. Presets: site refit (6–12 points) and full model (30–60 points).
2. **Measure:** slew, settle, expose the widefield camera, and plate-solve it. The built-in hinted solver works in observed az/el against the bundled catalogue; ASTAP is optional. The C8's offset is measured separately (camera boresights, below).
3. **Record:** commanded and encoder axis angles, mid-exposure UTC, solved RA/Dec, side of zenith, temperature, pressure and focuser position.
4. **Reduce:** ERFA converts each solved position to apparent topocentric az/el, including refraction.
5. **Fit:** weighted least squares over a term library, with robust outlier rejection and significance tests to drop unsupported terms.
6. **Validate and apply:** residual RMS, residual sky map and term uncertainties shown in the GUI; the model is versioned and applied (inverse) on every pointing.
7. **Keep learning:** every plate solve in normal operation is logged as a candidate point.
8. **Camera boresights** (`boresight.py`). One measurement on a star gives the offsets between
   the model, the widefield and the C8. The C8 camera's centroid of the star is averaged while
   a widefield frame is plate-solved. The offsets are fixed to the tube, so they are applied as
   CA and IE corrections, which hold over the whole sky and past the zenith.
   - **Aim:** new targets land on the model's direction, the widefield's centre or the C8's.
   - **Model-to-widefield:** belongs to one model version; a new pointing run replaces it.
   - **Widefield-to-C8:** kept across runs.

| Term group | Examples | Kept across sites? |
| --- | --- | --- |
| Axis zero points | IA, IE | No, refit per site |
| Azimuth axis tilt | AN, AW | No, refit per site (an inclinometer can seed them) |
| Optical/mechanical | CA, NPAE, TF (tube flexure) | Yes |
| Encoder and bearing errors | Harmonic terms in az and el | Yes |
| Flip-side terms | Offsets for elevation > 90° | Yes |
| Camera boresights | Model-to-widefield (zero point), widefield-to-C8 | Zero point: per session; C8: yes |

## Cameras and focus

- **Widefield (GigE, Aravis):** 1–10 fps, plate solving for the pointing model, satellite acquisition. Own USB-Ethernet port, static IP, jumbo frames if supported, raised socket receive buffer.
  - **Colour cameras** (Bayer only, such as the bench's Imaging Source 5 MP, 2592 × 1944): solving and the preview use a full-resolution luminance (the four 2 × 2 cells around each pixel averaged, so the colour pattern cancels and stars stay round); captures keep the raw mosaic with BAYERPAT. Auto exposure, gain and white balance are switched off.
  - **Bin and ROI** (cameras that can bin): 1, 2 or 4, and centred ROIs of 1920 × 1080 and 1280 × 720 (offsets even, so the Bayer phase is kept); solving scales the pixel size by the binning. The camera free-runs at the fastest rate the exposure allows.
  - **Video recording:** SER, every frame with its time, the raw mosaic for a colour camera (BAYER_GRBG), with a JSON sidecar, as for the ZWO. Measured with the bench camera over GigE (jumbo packets) to the Pi's SD card, 4 s each with nothing dropped: 2 × 2 binned 1296 × 972 at 36 fps (46 MB/s), 1920 × 1080 at 33 fps (68 MB/s); full frame reaches 15 fps (8-bit) or 10 fps (16-bit). Long recordings at these rates need a fast disk (a USB 3 SSD); the 512 MB RAM pool bridges a few seconds of a slow card.
  - **Rolling shutter** (this camera): rows are exposed one after another, so a fast satellite is sheared slightly and a detection's time depends on its row; a per-row time correction is still to do.
- **Narrow field (ZWO SDK):** region-of-interest capture at 50–200 fps during tracking; full frame for imaging and autofocus.
- **The C8 carries one camera at a time:** the ZWO (tracking, lucky imaging) or the Nikon D500 (stills, over USB through libgphoto2). The widefield GigE camera has its own lens, like a finder scope, and stays mounted. The active imaging profile names the camera on the C8, so the GUI shows that camera's panel next to the widefield one.
- **Live view:** compressed preview (JPEG or H.264) to the GUI over WiFi, never raw frames.
- **Preview display** (every camera panel; `camera.frame_from_array`, `gui/lib/preview.js`):
  - **Scale, on the Pi:** zscale (IRAF/DS9/JS9: the background and faint stars, the default), asinh (0.5–99.9th percentile), minmax, or linear over the camera's full range. The 8-bit JPEG is made from the chosen black and white levels, which the panel shows with the frame's own range. A frame with no range (three values or fewer, such as an 8-bit dark) is shown mid-grey, not black.
  - **Colour map, contrast and bias, in the browser:** grey, red, heat, cool, viridis or rainbow, and invert, applied to the JPEG with DS9's contrast/bias formula. Drag on the image with the right button (or shift + drag) as in DS9: sideways for the bias, up and down for the contrast. Remembered per camera in the browser.
- **ZWO cooler** (cooled cameras such as the ASI533MM Pro; needs the camera's 12 V supply): a cooler bar in the C8 panel turns the cooler on and off and sets the target, shows the sensor temperature, the cooler's power and whether it is at the target, and switches the anti-dew heater. On connecting, the service takes over whatever the camera is already doing. The real camera starts in RAW16.
- **Inspecting captures (JS9):** **Inspect** opens the last FITS capture in a new tab (`gui/js9.html`) with JS9 (SAO, MIT licence; `gui/vendor/js9`, 3.9, about 4 MB, no helper). It gives pixel values, scales, colour maps, regions, radial profiles and WCS. The gateway serves the file (`/fits?path=…`, only FITS in the cameras' data directories), binned 2×2 or 4×4 on request; frames wider than 2400 px open binned 2×2 (a full 3008 × 3008 RAW16 frame is 18 MB over WiFi).
- **Locked primary:** no commercial mirror-lock kit for the standard C8 was found; options are a DIY clamp or an EdgeHD 8. Until then, flip-side pointing terms and the camera loop absorb mirror shift.
- **Corrector:** Starizona SCT Corrector IV, 0.63×, 27 mm image circle. Retailers list a C8 at 1450 mm f/7.1 or f/6.8, and one user measured about 1260 mm; the actual focal length depends on the spacing and will come from plate solving. Back focus is 90.3 mm from the camera-side thread base, held to ±2 mm for large sensors. That budget must hold the rotator, filter wheel or off-axis guider, and the camera's own back focus. At 1260–1450 mm, 3.76 µm pixels sample 0.62–0.53″.
- **Focuser:** with the corrector at f/6.3–7.1 the critical focus zone is about 110–135 µm (270 µm at f/10), so any external focuser with 5–10 µm steps suffices; load capacity, low tilt and a temperature sensor matter more. Candidates: Starlight Feather Touch with MicroTouch motor, MoonLite CSL, PrimaLuce Esatto, or a crayford driven by a CiA 402 stepper drive on EtherCAT. **Now:** a ZWO EAF on the C8's own focus knob (it moves the primary mirror; `focuser.py`).
  - **Mirror backlash:** every move finishes in one direction, overshooting first when coming from the other side.
  - **Image shift:** focusing jumps the image by tens of arcseconds; the camera loop re-centres, and nothing refocuses during a satellite pass or a recording.
  - **Flop and temperature:** handled by refocus triggers.
  - **Later:** a focuser outside the C8 plus a mirror lock.
- **Autofocus** (`mount-svc optics`, built): a V-curve, fitted as metric² = a (x − best)² + c.
  - **What it measures:** the stars' half-flux radius; with a grating in the beam, the spectrum's width across the dispersion at a chosen wavelength.
  - **Filter changes:** per-slot focus offsets are applied when the wheel moves, with no new run.
  - **Automatic refocus** (switch): on a temperature change, elapsed time, an elevation change or a side change.
  - **Temperature compensation:** between runs, using the steps/°C learned from past runs.
  - **Simulation:** the C8 simulator lands within 50 steps (25 µm) of the true focus through 140 steps of backlash.
- **Collimation check** (end of a stars autofocus run; on by default, `af_collimation`, a GUI checkbox per run):
  - **Where:** best focus ± the steps that give donuts of `collim_radius_px` (20 px). The V-curve's slope sets the distance: far from focus the half-flux radius grows by √a px per step, and a ring with a 36 % obstruction has a half-flux radius of 0.7 of its outer radius. `collim_frames` (4) frames are averaged at each side.
  - **Measured per star** (`focusmetric.donuts`): the outer disc and the secondary's shadow, from half the ring's level, with sub-pixel centres; the shadow's offset from the disc's centre, the obstruction ratio, the ellipticity.
  - **Collimation** (`focusmetric.collimation`): a decentred secondary adds coma, which moves the shadow off centre the same way on both sides of focus. The corrector's field coma grows radially with distance from the axis. A fit of offset = c + k × field position per side, with outliers clipped, separates the two: c is the collimation. The two sides must agree. A rough guide: under 3 % of the radius is collimated, 3–7 % is slightly off, and over 7 % needs the secondary adjusted.
  - **Sensor tilt and µm per step:** the donuts' radii against the steps between the sides give the focal-plane µm per focuser step (disc diameter = defocus / f-ratio), and each star's own best focus. A linear trend of best focus across the field is the tilt, with a radial term for field curvature. It is reported in µm across the sensor width, pointing to where stars focus at larger steps.
  - **Direction on the sensor:** the offset is reported in sensor coordinates (x right, y down), which turn with the camera, not the sky. A screw's effect is learned once: turn it a little and see which way the offset moves.
  - **Use the full frame:** the field coma and the tilt need stars spread across the sensor. A small ROI gives the collimation, but the field coma and tilt only loosely.
  - **Output:** the GUI shows both sides as sensor maps, with each hole's offset drawn 4× and the numbers; each run is appended to `<system>-collimation.jsonl` in the state directory, so drift can be followed.
  - **Simulation:** the simulator draws the donuts with a set miscollimation, field coma and tilt (`sim_collim_x/y`, `sim_field_coma`, `sim_tilt_x/y_um`). The check finds a 9 % offset to within 1 % and 6°, a 200 µm tilt to within 40 µm, and 0.5 µm/step to within 15 %.
- **Rotator:** needed early; see [Field rotator](#field-rotator).

### Filters

**Optical train for the ASI533MM Pro.** No off-axis guider until there is a derotator: without
one, field rotation limits sub-exposures to seconds, and the main camera's frames serve as the
guider.

The Corrector IV wants 90.3 mm from its camera-side thread to the sensor with no glass in the
path. A filter pushes focus back by about a third of its thickness (t (n − 1)/n: 0.7 mm for 2 mm
of glass), so with the 1.25″ filters the target is about 91.0 mm. The wheel (20 mm) and the
camera (6.5 mm) take 26.5 mm, leaving **64.5 mm of M42 spacers** (63.8 mm with no glass). From
the M42 spacers to hand (30, 30, 20, 15, 12, 10, 7, 5 and 3 mm) and steel shims (0.1–1 mm):
30 + 30 + 3 + shims 1.0 + 0.5 = 64.5 mm. The same parts give both wheel positions; moving one
30 mm spacer from in front of the wheel to behind it changes the SA200's distance to the sensor
(below):

| Arrangement, scope to camera | Spacers in front of the wheel | Behind it | Grating to sensor | For |
| --- | --- | --- | --- | --- |
| A: wheel against the camera | 30 + 30 + 3 + shims 1.5 | — | ~17 mm | satellites and faint objects (more signal per pixel) |
| B: a spacer behind the wheel | 30 + 3 + shims 1.5 | 30 | ~45 mm | bright-star spectra (finer dispersion) |

- **Fewer joints:** 30 + 20 + 15 = 65 mm needs no shims and is 0.5 mm long, well inside the
  corrector's ±2 mm; the shims are for trimming once the spacing has been measured.
- **Shims at the camera end:** they also set the camera's rotation on the last thread (square
  the sensor to the axes before the final tightening).
- **Measure the stack:** calipers from the corrector's thread shoulder to the camera's front
  face, before trusting the nominal lengths. This assumes M42 on the corrector's camera side and
  on both sides of the wheel; any adapter's length counts.
- **Later:** a rotator and an OAG replace spacers in front of the wheel.

The 1.25″ filters sit about 15–19 mm in front of the sensor in A (the camera's 6.5 mm and part
of the wheel), 45–49 mm in B. The IMX533's light cone at f/6.3 needs about 18–23 mm there,
inside a 1.25″ cell's ~26 mm clear aperture. Each filter gets its own focus offset: a 2 mm
glass moves focus by about 0.7 mm, several times the critical focus zone.

| Slot | Filter | Use |
| --- | --- | --- |
| 1 | Luminance (UV/IR cut) | Default for NEO searches and astrometry: sharp stars, a band close to Gaia G |
| 2 | Sloan r′ | Photometry for MPC reports, satellite brightness; cuts moonlight |
| 3 | SA200 grating | Slitless spectra (see below) |
| 4 | IR-pass 685 nm | Lucky imaging; satellites and the Moon in twilight or moonlight, where the sky, not the photons, limits |
| 5 | Opaque blank | Dark frames without a cap, for unattended calibration |
| 6 | Empty (no glass) | The faintest detections and occultations: adds ~700–1000 nm, where the IMX533 is still sensitive (about 0.1–0.2 mag over luminance); stars soften a little |
| 7 | Sloan g′ | g′−r′ colours of satellites and asteroids |
| 8 | Sloan i′ (optional) | Asteroid colours; otherwise spare |

This is the order in `config/systems/maxmount-reference/system.yaml`.

**Luminance choice.** Any standard UV/IR-cut luminance does the job on the C8: the ZWO 1.25″
UV/IR-cut, the Baader UV/IR-cut L or the Astronomik L-2. Its purpose here is to keep the
near-IR, which focuses slightly differently, out of astrometry frames. Not the Astronomik L-3:
it is the narrowest of Astronomik's luminance filters, made for poorly colour-corrected optics
(achromats, camera lenses), and on the mostly reflective C8 it only costs light. Compare FWHM and
SNR of the same field through slot 1 and slot 6 to decide which is the default.

**Light-pollution filters** (Astronomik CLS and the like) do not help these targets. They block
roughly 520–640 nm, where reflected sunlight from asteroids and satellites and the light of
stars are brightest, and modern LED sky glow is broadband, so the sky drops about as much as
the signal: for faint point sources (SNR ∝ signal/√sky) a CLS lowers SNR to roughly 0.7×, and
even under sodium lighting it only breaks even. Their two-lobed band also matches no catalogue
band. They are for emission nebulae.

**Glass thickness:** Astronomik filters are about 1 mm thick, Baader's about 2 mm; the per-slot
focus offsets take care of the difference.

**Software:**
- **Filter wheel:** built (`filterwheel.py`: ZWO EFW, simulated, or manual for a filter
  screwed in by hand). Per-slot focus offsets are applied by the focuser. A grating slot puts
  the camera in spectrum mode.

### Later: satellite polarimetry

Not planned for now. Sequential polarimetry would need three slots for linear polarizers at
about 0°, 60° and 120°, each stacked with a UV/IR-cut filter, so it would displace the empty
slot, g′ and i′. The simulated system (`config/systems/sim-altaz`) keeps its three polarizer
slots, so the polarizer support stays exercised. The plan, for when it is taken up:

**Why satellite polarimetry.** Reflected sunlight is polarized differently by different
surfaces:
- solar-array glass and cells polarize strongly near the Brewster geometry;
- multilayer insulation and painted surfaces polarize much less.

The degree and angle of polarization against phase angle therefore says what a satellite or
fragment is made of and how it is oriented, independently of its brightness. Few stations
measure it routinely. It complements colour and spectra for SatHub and space-domain-awareness
work.

**Measurement.**
- **Tracking:** the satellite is tracked and held by ROI tracking.
- **Sequence:** the wheel cycles 0° → 60° → 120° → 0°… The flux in each frame comes from
  aperture photometry; each frame is tagged with its polarizer slot and mid-exposure time.
- **Stokes parameters from the three angles:**
  - I = (2/3) Σ Iₖ;
  - Q = (4/3) Σ Iₖ cos 2θₖ;
  - U = (4/3) Σ Iₖ sin 2θₖ.

  The θₖ are each polarizer's *measured* angle on the sky at that frame: the slot's measured
  angle, the sensor's orientation (plate solve or camera geometry), and the field rotation,
  which maxmount knows for every frame.
- **Output:** P = √(Q² + U²)/I and its angle, given relative to the **scattering plane**
  (Sun–object–observer, computed from the satellite's ephemeris), with the phase angle. That is
  the convention for asteroid and satellite polarimetry.
- **Precision:** ~1% in P needs an SNR of ~300 per angle. Satellites of mag 7 or brighter reach
  it in about 0.1 s frames.
- **Limitation:** a wheel cycle takes about 3–5 s (0.5–1 s per slot change), and sequential
  polarimetry assumes the brightness does not change within a cycle. That holds for
  attitude-stabilised satellites (Starlink, GEO) but not for tumbling objects or glints. The
  repeated 0° measurement flags cycles where the brightness changed.

**Calibration.**
- **Polarizer angles and efficiency:** the twilight sky about 90° from the Sun is strongly
  polarized, with an angle set by the Sun's direction. It is a free, bright calibrator for each
  slot's angle and extinction.
- **Instrumental polarization:** unpolarized standard stars (Schmidt, Elston & Lupie 1992, AJ
  104, 1563). It should be small: the straight-through SCT and the on-axis corrector are close
  to symmetric. Polarized standards from the same list check the scale and angle.

**Hardware notes.**
- **Polarizer type:** dichroic film polarizers lose extinction beyond ~750 nm, where the IMX533
  is still sensitive. Stacking each one with a UV/IR-cut filter limits the band to ~400–700 nm,
  where they work. A wire-grid polarizer works across 400–1000 nm without the stack.
- **Slot angles:** threaded cells end at arbitrary rotations; the calibration measures the real
  angles, which need only be roughly 60° apart.
- **Stack thickness:** at most 7 mm per cell.

**Upgrade: dual-beam.** A Savart plate or Wollaston prism in a slot splits the beam into two
orthogonally polarized images in the same frame. Two such slots, at 0° and 45°, give Q and U
from simultaneous ratios, which are immune to glints, tumbling and transparency changes. That is
how professional polarimeters work, and it suits fast, variable satellites. A snapshot
polarization camera (a sensor with on-chip polarizers at four angles) is the other route.

**Software (not built):**
- **Polarimetry sequence:** cycle the polarizer slots while tracking; log per-frame flux, slot
  and time.
- **Reduction:** Stokes parameters, rotation into the scattering plane, consistency flags.
- **Calibration:** the twilight-sky and standard-star routines.

### Slitless spectroscopy (SA200)

With the SA200 selected on the wheel, the C8 camera service works in spectrum mode
(`slitless.py`, `zwo.py`).
- **Tracking:** ROI tracking follows the zero order, using small detection blocks that favour
  it over the long spectra. The ROI is centred between the zero order and the spectrum's red
  end, so a 3008 × 512 strip holds both.
- **Camera loop:** centroids are reported relative to the zero order's home, by default the
  span from the zero order to 950 nm centred on the sensor. The camera loop therefore holds the
  spectrum on the sensor without any other change.
- **Extraction, every frame:**
  - the spectrum is sampled along the dispersion one pixel at a time, from 380 to 950 nm;
  - summed across ±6 px;
  - the sky comes from two bands beside it, with a running median along the dispersion so field
    stars do not dent it;
  - the result is stacked and published about twice a second (`camera/zwo/spectrum`). **Save**
    stacks for N seconds into a CSV.
- **Dispersion direction:** measured on the stacked frames (rays from the zero order, whole
  circle first), because a threaded cell can end at any rotation.
- **Wavelength scale:** from the geometry (lines/mm, grating-to-sensor distance, pixel size).
- **Focus:**
  - λ's first order focuses distance × (1 − cos θ) in front of the zero order's focus: 340 µm at
    650 nm for 40 mm.
  - So the slot's focus offset puts focus on the spectrum, and autofocus in spectrum mode
    minimises the spectrum's width at the chosen wavelength.
  - Focusing the zero order instead blurs the spectrum.
- **In simulation (ASI533MM):**
  - the direction is found to 0.2°;
  - Hα and Hβ land within 1.5 nm;
  - autofocus on the spectrum lands where 650 nm is sharp.

**Grating distance.** The SA200‑F (200 lines/mm, low-profile cell, 5.2 mm above the thread)
sits in a wheel slot, so its distance to the sensor is set by where the spacers are (the train
above). Back focus is the same either way, so the change is a minute's M42 swap:

| Arrangement (train above) | Grating to sensor | nm/px | Zero order to 400 / 700 / 950 nm | Seeing-limited resolution |
| --- | --- | --- | --- | --- |
| B: a 30 mm spacer behind the wheel | ~45 mm | 0.42 | 960 / 1690 / 2320 px | ~2 nm |
| A: wheel against the camera | ~17 mm | 1.1 | 360 / 640 / 875 px | ~5.5 nm |

- **Seeing limit:** a star is about 5 px wide (2.5″ at ~0.53″/px) whatever the distance, so a
  closer grating packs more nanometres into each star image and resolves less. It does not fix
  oversampling: that comes from the plate scale and is handled by binning.
- **Focus-curvature limit:** with focus at 650 nm, the curved first-order focus blurs 400 nm by
  about 4 nm at f/6.3 (distance × Δ(1 − cos θ) ÷ f-ratio, converted to nm). The distance cancels
  out, so this limit is the same in both orders. At ~45 mm, seeing and focus curvature are
  comparable, which gives about 3–4 nm overall; at ~17 mm, seeing dominates, giving about 6 nm.
- **Faint targets:** the sky is already spread evenly, so its level per pixel barely depends on
  the distance, while the target's light spreads over a spectrum proportional to it. When the
  sky limits, SNR per nm scales as about 1/√distance: ~17 mm gains about 1.6× in SNR (about 2.6×
  in exposure time) over ~45 mm.
- **Choice:** ~17 mm for satellites and faint stars (short exposures, broad reflectance
  features); ~45 mm for bright stars (Balmer lines, classification). Both fit the 3008 px
  sensor along the dispersion, with the zero order placed as above.
- **Chosen: A (~17 mm).** The spectroscopy is for NEOs and satellites: faint or fast targets
  whose reflectance features (asteroid slopes and the 0.9–1 µm silicate edge, solar-cell and
  paint colours) are tens of nm wide, so sensitivity matters more than resolution. The short
  spectrum also keeps the zero order and the whole first order in a small ROI.
- **Configuration:** the wavelength scale comes from `grating.distance_mm`, so it must match the
  order in use (the reference and bench systems say 17 mm for A; the simulated system keeps
  40 mm). Measure the actual distance from
  the spacing between known lines (Hα and Hβ in an A star) and set it from that.

The table and limits above are estimates; Paton Hawksley's online calculator gives the
manufacturer's figures for a given distance, pixel size and f-ratio.

### Reportable spectra (ARAS, AAVSO AVSpec)

The live spectrum is a quick look. Reportable spectra come from integrations: every frame kept,
then reduced.

**Recording** (`specrec.py`, Spectrum panel → Integrate, or `SpecIntegrate`):
- **Object and standard star:**
  - every frame's cut-out around the zero order and the spectrum (about 0.4 MB, not the 3 MB
    strip) goes into FITS cubes;
  - `frames.jsonl` gives each frame's time, place on the sensor, zero order and flux;
  - `session.json` gives the target, the grating geometry, the camera settings, the site and
    the mount's position at the start and the end.
- **Length:** until stopped, a set time, or a set number of frames.
- **Darks and flats:** the ROI switches to the full sensor for these, so they cover wherever
  tracking puts the cut-outs, and they are combined into a master frame (the mean without each
  pixel's highest and lowest value).

**Reduction** (`specreduce.py`, Spectra panel → Reduce, or `mount-svc spec-reduce`):
- **Dark:** the matching master dark (exposure, gain, binning, format; within 5 °C; nearest in
  time), subtracted from each cut-out at its place on the sensor.
- **Frame selection:** frames whose zero order fades (cloud) or jumps (tracking) are dropped.
- **Dispersion direction:** measured again on the aligned frames.
- **Rectify and stack:** every frame is resampled around its own zero order (aligned to a
  fraction of a pixel), then combined with per-pixel σ clipping (cosmic rays).
- **Extraction:** a sky-subtracted sum.
- **Wavelengths:** the geometry refined on the lines found (Balmer, the O₂ bands), with the
  residual rms.
- **Instrument response:** the standard's counts divided by a blackbody of its temperature
  (from its B−V), with stellar lines and telluric bands masked, smoothed, and corrected for the
  airmass difference.
- **Output:**
  - a linear wavelength grid in Å, relative flux 1 at 550 nm;
  - named `_object_yyyymmdd_fff_observer.fit`, with the BeSS keywords ARAS and AVSpec read:
    `OBJNAME`, `DATE-OBS`, `MID-HJD`, `EXPTIME`, `BSS_INST`, `BSS_SITE`, `BSS_RA`/`DEC`,
    `BSS_ITRP`;
  - a CSV and `reduction.json`;
  - optionally one spectrum per time bin.
- **Telluric bands** are left in (`BSS_TELL = 'None'`), as AVSpec asks, with no heliocentric
  correction. **Nothing is uploaded.**
- **AVSpec** (its technical guide v1.4): with an AAVSO obscode configured, the reduction also
  writes `_…_avspec.fits`:
  - **OBSERVER** is the obscode, which must match your login (ARAS wants your name there,
    hence the two files);
  - **JD** is the mid-exposure date;
  - **AAV_INST** and **AAV_SITE** are your equipment and site nicknames in the AAVSO profile;
  - ISOT dates (DATE-OBS, DATE-END) and EXPTIME, CUNIT1 = Angstrom.

  - **Names follow VSX** (`vsx.py`): an integration is named by VSX's name. The lookup goes
    by the given name; failing that, by the target's position within 30″, so "Vega" becomes
    "alf Lyr". The lookup uses VizieR's copy of VSX (B/vsx), because the VSX API sits behind a
    browser challenge; only the name or the sky position is sent. If VSX can't be reached at
    the telescope, the reduction looks again, and warns when the name is not in VSX (a very
    new object may not be in VizieR's copy yet).

  Things the reduction cannot check:
  - AVSpec requires **dark-subtracted** spectra, so the reduction warns when no matching dark
    was found;
  - the **first upload must be a standard star**, validated by hand.

**In simulation:**
- 30 frames of an A star: Hα, Hβ, Hγ and the O₂ A band fitted with 0.15 nm rms;
- R ≈ 280;
- with a same-type standard, the response-corrected spectrum follows the star's blackbody to
  within 15 %.

**Limitation:** a field star whose zero order falls on the extraction band stays in the spectrum
(as a spike). Move the field a little (the zero order's home) if one does.

**Suggested calibration sequence** (also in the GUI):

| When | Step |
| --- | --- |
| Before | Cool the camera and let it settle. Fix exposure, gain and format for the night: darks must match. |
| Before | Autofocus on the spectrum (SA200 in) at the wavelength that matters most (Hα for a nova). |
| Before | Darks: 20 frames behind the opaque slot (Darks button), same exposure, gain and temperature. |
| Before | Standard star: Suggest, then Track an A0–A2 dwarf near the object's airmass (ΔX < 0.15); centre its zero order; integrate as standard star for 1–3 min. |
| Object | Track the object; check the zero order is locked at its home; integrate as object for the whole time on it. |
| After | If the object's airmass changed by more than 0.2, or the night is long: the standard again, or a second one at another airmass. |
| After | Darks again if the sensor's temperature drifted by more than 1–2 °C. |
| Reduce | Reduce the object with the standard. Check the lines, the rms and the response, then upload the `.fit` to ARAS or AVSpec yourself. |

### Sampling and imaging profiles

Lucky imaging and deconvolution recover detail down to the diffraction limit only if the
pixels sample it. For the C8 (203 mm), λ/D is 0.56″ at 550 nm (Rayleigh 0.68″), so Nyquist
sampling needs pixels of at most λ/(2D): **0.28″ at 550 nm, 0.35″ at 685 nm** (IR-pass, the
usual lucky-imaging band because seeing is better in the red). Equivalently, the f-ratio should
be about 2p/λ for pixel size p: f/14 visible and f/11 IR for 3.76 µm, f/10.5 visible for 2.9 µm.
A 20 cm aperture is well suited to lucky imaging: at r₀ = 5–10 cm a useful fraction of short
frames is close to diffraction-limited.

| Configuration | Focal length | Pixel scale | Pixel / Nyquist pixel (550 / 685 nm) | Field |
| --- | --- | --- | --- | --- |
| C8 + 0.63× Corrector IV + ASI224MC (3.75 µm) | ~1350 mm, f/6.6 | 0.57″ | 2.05 / 1.65 | 12.5′ × 9.3′ |
| C8 native f/10 + ASI224MC | 2032 mm | 0.38″ | 1.36 / 1.09 | 8.3′ × 6.2′ |
| C8 + 1.5× Barlow (f/15) + ASI224MC | 3048 mm | 0.25″ | 0.91 / 0.73 | 5.5′ × 4.1′ |
| C8 + 0.63× Corrector IV + Nikon D500 (4.22 µm) | ~1350 mm, f/6.6 | 0.65″ | 2.31 / 1.85 | 60′ × 40′ |
| C8 native f/10 + Nikon D500 | 2032 mm | 0.43″ | 1.53 / 1.23 | 40′ × 26′ |
| C8 native f/10 + 2.9 µm mono (ASI585/462 class, not bought) | 2032 mm | 0.29″ | 1.05 / 0.85 | 19′ × 11′ (ASI585) |

Both cameras in hand are colour (Bayer) sensors: green is sampled about 1.4× and red and blue
2× more coarsely than the pixel grid, and debayering interpolates the rest. Beyond about
800 nm the Bayer dyes pass light almost equally, so with an IR-pass filter (the usual
lucky-imaging band anyway) the ASI224MC samples at its full pixel scale, like a mono camera.
The IMX224 is sensitive in the near IR, has low read noise and fast ROI readout, which is why
it is a common planetary camera.

Conclusions:

- **The corrector configuration is for deep sky and acquisition.** 0.57–0.65″ suits
  seeing-limited imaging (a 2″ star spans ~3–3.5 px, fine for long-exposure deconvolution), but
  it is 2× coarser than Nyquist: diffraction-limited detail (about 1.1 m on the ISS at 400 km)
  falls inside one pixel. Drizzling lucky-imaging stacks recovers part of it, since tracking
  jitter dithers the frames. With the D500 it gives a 60′ × 40′ field (the APS-C corners lie
  just outside the corrector's 27 mm image circle and vignette).
- **High-resolution work (planets, ISS and other large LEO targets) uses the native f/10 path
  without the corrector.** Now: the ASI224MC at f/10 with an IR-pass filter is close to
  Nyquist (1.09 at 685 nm), or at f/15 with a 1.5× Barlow in colour. Its sensor is small, so
  the field is only 8′ × 6′ at f/10 (5.5′ × 4′ at f/15): LEO targets, whose predictions are
  often off by arcminutes, have to be acquired by the widefield camera and the camera loop.
  Later: a 2.9 µm mono sensor (ASI585/462 class) is Nyquist-sampled at f/10 with no Barlow, with
  the full f/10 brightness and a 19′ × 11′ field (ASI585), which makes acquisition much easier.
- **The D500 is a stills camera here.** It cannot stream a region of interest at high rate
  through an SDK, so it cannot close the tracking loop; it takes deep-sky frames through the
  corrector and high-resolution satellite and lunar stills (burst) at f/10 while the ZWO or the
  widefield camera holds the target. Not astro-modified: its IR-cut filter suppresses Hα.
- **Costs of longer focal length:** smaller field (acquisition), less light per pixel (short
  lucky-imaging exposures on faint satellites), and a different back-focus stack (the corrector's
  90.3 mm budget does not apply without it).

**Imaging profiles.** Each optical configuration is a named profile in the system file
(`imaging.profiles`: pixel size, focal length, aperture, sensor size, camera), and the operator
picks the active one in the GUI header; the gateway remembers it on the Pi. Pixel counts,
the passes size filter and, later, the camera service's sampling, ROI and processing windows
follow the active profile. Focal lengths are replaced with plate-solved values as they are
measured.

## Camera service

The operations screen is built around the two camera views. The corrections (timing,
perpendicular, nudge) only make sense next to the images, so `camera-svc` provides:

- **Calibrated image geometry** per camera: pixel scale, orientation relative to the mount axes,
  the rotator angle and the boresight pixel. Plate solving measures scale and orientation; a
  short calibration move measures the mapping to az/el. With it the GUI can draw the predicted
  position and path, the narrow-field box inside the widefield view, and the along-track and
  perpendicular directions on each frame.
- **Time-stamped previews:** compressed frames (JPEG or H.264) to the GUI, each carrying its
  mid-exposure UTC. The GUI draws overlays on top, so they stay sharp and switchable.
- **Detections:** widefield blob detection and narrow-field centroids, published with their
  times. The camera loop turns them into along-track and cross-track offsets for `mount-svc`
  (`svc/target` set_offsets).
- **Click to point:** an image position converted to an az/el offset (narrow field: centre
  here; widefield: point the C8 there).
- **Manual and automatic correction share one path.** In Auto the camera loop drives the
  offsets and the buttons add to them; in Manual only the buttons do.

### Automatic exposure and gain (narrow field)

The controller picks exposure first, then gain, because they answer different questions:

1. **Exposure freezes the atmosphere and the motion.** Each frame must be shorter than the
   atmospheric coherence time τ₀ (typically 2–10 ms in visible light). For satellites it must
   also keep residual image motion (tracking jitter rate × exposure) under about half a pixel.
   The frame rate follows from the exposure, capped by the data-rate budget.
2. **Gain sets the signal level.** It puts the target's brightest pixels (e.g. the 99.9th
   percentile within the target mask) at about 70% of full scale for planets. For satellites
   it aims at about 50%, leaving headroom for specular glints. If more than about 0.1% of
   target pixels saturate, it steps down at once.
3. **Noise regime.** With a faint signal, prefer a gain at or above the sensor's
   high-conversion-gain switch, where read noise drops sharply on many ZWO sensors. With a
   bright signal, prefer lower gain for dynamic range.

**Atmospheric inputs measured from the frames:**
- **r₀ (Fried parameter):** from centroid (tip-tilt) jitter, σ² ≈ 0.17 (λ/D)² (D/r₀)^(5/3).
- **τ₀ (coherence time):** from how fast a sharpness metric decorrelates between frames.
- **Transparency:** from the flux trend.

These set the exposure, estimate how many frames will be usable, and are recorded with the data.

**Satellites:** brightness changes by magnitudes during a pass (range, phase angle, glints). A
prediction from range and phase angle (standard magnitude plus a phase function) adjusts
exposure and gain ahead of the change; the measured signal corrects it.

**Constraints:**
- Gain moves in steps for which dark and bias frames exist in the calibration library.
- Changes are rate-limited (about one every 0.5 s, with hysteresis), because a change takes a
  few frames to apply and can drop frames.
- Every frame's exposure and gain go into the recording sidecar. Processing converts frames to
  a common photometric scale (electrons per second, using the camera's measured gain curve)
  before stacking.

**Camera profile:** read noise, e⁻/ADU and full well against gain, and the HCG switch point.
These come from the manufacturer's curves at first and are later measured (photon transfer
curve from flats and bias frames). The GUI shows Off (manual), Signal (gain only) or Signal
and seeing, the current r₀ and τ₀, and a histogram with the target level marked.

### Camera characterisation and calibration library

Both cameras get the same two features, run by `camera-svc` and scheduled like any other task.

**Characterisation (photon transfer curve).** For each gain step:
- **Bias:** pairs of minimum-exposure dark frames. Read noise = σ(pair difference)/√2.
- **Exposure sweep of a stable, uniform source** (flat panel, or a fixed twilight field):
  frame pairs at increasing exposure up to saturation. Differencing each pair removes fixed
  pattern noise.

The variance-versus-mean curve gives:
- the conversion gain K (e⁻/ADU) from its shot-noise slope;
- read noise in electrons;
- full well and the saturation point, where the variance turns over;
- linearity;
- the high-conversion-gain switch, seen as a step in read noise against gain.

Darks at several exposures and sensor temperatures give the dark current and its temperature
dependence (the ZWO planetary cameras are uncooled). The same frames map hot pixels and amp glow.
The result is a versioned camera profile, tied to the serial number, firmware, bit depth, ADC
mode and offset. It replaces the manufacturer's curves that automatic exposure and gain start
with. The GUI plots the photon transfer curve and read noise and K against gain, with grid
lines like every chart.

**Calibration library.** Master bias, dark and flat frames (sigma-clipped medians), indexed by:
camera, gain step, offset, bit depth, ROI and binning, exposure, sensor temperature band, rotator
angle and filter (flats only), and date.
- **Coverage drives the rest.** Automatic exposure and gain only use gain steps the library
  covers, and processing picks matching masters automatically.
- **"Collect missing" automation:**
  - The library computes which frames tonight's plan needs: planned gains, exposures, ROIs and
    the expected temperature.
  - It collects darks and bias when the optics are covered: a motorised cover or flip-flat panel
    (ASCOM/INDI) for unattended runs, otherwise a prompt.
  - Each dark is checked against the expected dark signal, and frames with light leaks are
    rejected.
  - Twilight sky flats are taken automatically near the anti-solar point, with the Sun between
    about −2° and −8°. Exposure is adjusted to a target level, the mount is dithered between
    frames, and the Sun keep-out zone applies.
  - Flats are also taken with a flat panel when there is one.
- **Freshness rules:** masters are re-collected after a temperature change beyond a set band,
  after a camera settings or firmware change, after a set age, and for flats after the optical
  train or rotator is moved.
- **Rotator angle matters for flats.** Dust on the camera side rotates with the camera, while
  vignetting from the telescope stays fixed. Flats are therefore taken at the rotator angles a
  session will use, or modelled as a fixed part and a rotating part.

### C8 + ASI533MM Pro calibration plan

*Plan (2026-12-11).* The widefield camera already had a dark library, a dark model, twilight
flats and Gaia photometry (`darks.py`, `darkmodel.py`, `flats.py`, `wfphot.py`), but they lived
in its service.
- **Built (step one):** `calib.py`, shared by both camera services. It chooses the dark (exact
  master, else a full-frame master cut to the moving ROI, else the dark model) and the
  filter's flat, and applies them.
- **The C8 camera** has Dark and Flat settings, a status line, and `DARKFILE` / `FLATFILE` /
  `FILTER` in saved headers.
- **Built:** the dark sweep through the blank. It waits for the cooler's target, checks for light
  leaks, and the model reports in the camera's own ADC bits.
- **Built:** panel flats per filter (one action), with the focuser position in each flat and a
  warning when the focus has moved since.
- **Not yet:** the flat checks below, the photon transfer ramp, the nightly quick check on a
  schedule, and calibration in transit quick-look.

**Darks at a fixed −10 °C.**
- **Taken through the filter wheel's opaque blank,** so they run unattended with no cap on the C8.
  Check once that the blank is light-tight: blank darks against capped darks on a bright evening.
- **A simpler dark model.** At a fixed set point the temperature terms of the widefield model are
  not needed: per gain, bias + exposure × dark current + glow.
  - Keep a small temperature term anyway. The cooler holds about 30–35 °C below ambient, so −10 °C
    may not hold on warm nights (cooler at 100 %). The status flags it; a −5 °C set point may be
    needed in summer.
- **Two or three gains**, e.g. 0 and 100 (where the IMX533's high-conversion-gain mode starts): a
  sweep of about 15 minutes.
- **The widefield camera's checks, repeated:**
  - the 999 ms against 1000 ms readout-mode test (the IMX533 is said to have no amp glow; one test
    settles whether it has a sub-second mode);
  - Find offset;
  - the hot pixels' history.
- **A nightly check:** a few darks through the blank, to catch bias drift.

**Flats from a panel.** Transits need flats accurate on large scales: without a derotator, the
comparison stars cross hundreds of pixels in a night (see Field rotation, below).
- **The panel:** covers the 203 mm aperture (9″ or larger). LED panels dimmed by PWM band a rolling
  shutter's frames at short exposures: use 1–2 s or longer, dim by DC or ND layers.
- **Panel flats, one action:** for each filter asked for, turn the wheel, set the exposure to about
  40 % of full well, take 30–50 frames, subtract the dark model's dark and combine (as
  `flats.combine`). At ~20k e⁻ a frame, 40 frames give ~0.1 % noise per pixel; a defocused star
  averages over far more pixels.
- **Keyed by filter and focuser position:** defocus for transits changes the dust donuts' shape.
  The camera's rotation stays fixed while there is no rotator.
- **Checks:**
  - the panel's own unevenness: turn it 90° and repeat, then divide one flat by the other;
  - against the sky: twilight flats (the widefield code) divided by panel flats;
  - the one that matters most here, a star flat: dither across a star field and measure one star's
    flux all over the sensor with the Gaia photometry. That gives the flat's large-scale error.
- **Photon transfer and linearity from the same panel:** an exposure ramp gives e⁻/ADU, read
  noise, full well and the non-linearity. Transit depths of 0.5–1 % need the non-linearity known,
  with a correction or a maximum level for the target.

**Use.**
- Transit quick-look (`transitphot.py`) subtracts the dark and divides by the flat.
- Each transit session's directory gets a master dark and flat for its settings, and frames name
  them (`DARKFILE`, `FLATFILE`), for AstroImageJ.

**Open questions:** the panel (which one; PWM or DC dimming); the gains and filters for transits
(r′? L?); defocus and the EAF.

## Recording and frame processing

**Recording.** Narrow-field ROI frames are written losslessly as SER (the format planetary and
satellite imagers use, readable by AutoStakkert!, PIPP, Siril and WinJUPOS), with per-frame UTC
timestamps. A sidecar file holds, per frame: the commanded and actual axis angles (from
`mount/telemetry/raw`), the target's predicted az/el, range and range rate, the active offsets,
exposure, gain, ROI position, rotator angle and focuser position. Widefield frames can be recorded
the same way. Data rate example: a 512×512 ROI at 120 fps is 31 MB/s at 8 bits and 63 MB/s at
16 bits, so recording goes to a USB 3 SSD. Full-frame high-rate capture is limited by the Pi 4's
shared USB 3 bandwidth.

**Replay.** The GUI plays a recording with a time scrubber, synchronised telemetry and
overlays, and can export it as a movie (H.264/H.265 MP4 via ffmpeg, or a lossless TIFF/PNG
sequence). The caption shows UTC, elevation and range.

**Processing** runs offline, on the laptop or a workstation (the Pi 4 is too slow for
deconvolving thousands of frames). It produces one processed frame per time window and can
string them into a movie of the best-resolution frames. There are two modes, which differ in
what limits the window:

| | Planetary | Satellite pass |
| --- | --- | --- |
| What changes during a window | The planet rotates | The satellite's pose relative to the line of sight changes, and its range (image scale) changes |
| Window limit | Equatorial motion π·D/P below about half a resolution element. C8 at 0.55 µm (0.68″): Jupiter (45″, 9.93 h) about 85 s; Mars (25″, 24.6 h) several minutes | Pose rate ω (from the ephemeris and an attitude assumption such as ISS LVLH) moves a feature at radius r by r·ω·t; keep it below about half the resolution on the target, θ·range. ISS at 500 km: 1.6 m resolution, ω ≈ 1°/s near culmination, r = 50 m gives about 0.9 s |
| Extending the window | De-rotation of the planet's disc before stacking | None beyond the window: windows slide along the pass |
| Alignment | Global shift plus many local alignment points | Similarity transform (shift, rotation, scale), seeded by predicted range and field rotation; then local alignment points |
| Frame selection | Best few percent by sharpness (e.g. Laplacian energy) within each window | Same, per window. Fewer frames per window, so a higher frame rate matters |
| Restoration | Stack, then deconvolution (Richardson–Lucy or Wiener with a measured or modelled PSF) or wavelet sharpening | Same, with a PSF from seeing plus diffraction, sized to the stack's measured sharpness |
| Output | Single image, or a rotation movie from sliding windows | Movie of processed windows across the pass, captioned with UTC, elevation, range and phase angle |

The window lengths are computed from the target and the optics and offered as defaults; the
user can override them. Sliding windows overlap so the processed movie runs smoothly. Every
processed frame keeps its time range and the frames it used, so results can be traced back to
the recording. Because the SER files are standard, any stage can also be done in existing tools.

## Transit photometry

Time-series photometry of exoplanet transits with the C8 + ASI533MM: timing known planets
(ExoClock, NASA Exoplanet Watch, ETD) and following up TESS candidates. The TESS Follow-up
Observing Program's seeing-limited photometry group (SG1, membership by application) checks a
candidate's depth on the target and rules out a nearby eclipsing binary within ~2.5′ that TESS's
21″ pixels blend in. The C8's 0.57″/px over a 29′ field suits both.

**What 20 cm can do.** For bright hosts scintillation dominates. Young's formula with Osborn's
correction (×1.5) gives about 2 mmag per 60 s at airmass 1.2 near sea level, and about
0.7–1 mmag in 10-minute bins. So:
- hot Jupiters (5–25 ppt) are clear detections;
- candidates at 3–5 ppt with V ≲ 12–13 are possible with a full transit and good baseline;
- below ~2 ppt the target itself is out of reach, but the nearby-eclipsing-binary check still
  works (it looks at the neighbours, which must be deep to matter).

To be replaced by measured light-curve scatter once real data exist.

**Alt-az specifics:**
- **Field rotation:** without the [rotator](#field-rotator), stars move over different pixels
  through a transit, and flat-field errors become slow trends.
  - **How far:** the target stays put (the mount tracks it), but near the meridian the field turns
    ~16°/h at 45° elevation and ~23°/h at 60°, so a comparison star 10′ out (~1000 px) moves
    ~1000 px over a 3-hour transit. On an equatorial mount with guiding it moves a few pixels.
  - **What it costs (estimate):** with good panel flats, ~0.1–0.3 % of large-scale error is left
    (vignetting, panel gradients, the rest of the dust donuts: ~850 px across at f/6.3 with the
    filter ~20 mm from the sensor). With 3–5 comparison stars that makes a smooth ~0.5–1 ppt trend,
    and after detrending ~0.1–0.3 ppt in the depth: comparable to the 0.2–0.4 ppt depth precision
    for a V 10–11 host. Without flats, trends of several ppt. An equatorial mount pays ~0.05 ppt
    here, but a German equatorial's meridian flip mid-transit usually costs a free jump of 1–3 ppt.
  - **Mitigations:**
    - target at the field centre;
    - comparison stars close to it (motion scales with distance) and spread around it (their flat
      errors partly cancel);
    - panel flats ([C8 calibration plan](#c8--asi533mm-pro-calibration-plan)), checked with a star
      flat;
    - detrending on the rotation angle as well as airmass;
    - stars defocused over many pixels.
  - **To measure:** one night on a field with no transit, tracked through the same rotation: the
    comparison stars' light curves give the real penalty. To do before relying on sub-ppt depths.
- **Zenith:** plans avoid windows that pass within ~5° of the zenith, where rotation is too fast.
- **No over-the-top flip during a window:** a flip turns the field 180° and moves every star to
  new pixels.
- **Guiding:** stars must stay within a few pixels for hours. The camera loop holds the field
  from the C8 frames' centroids or plate solves.

**Transits screen (GUI, like the NEOs screen).** Candidates for tonight, computed on the Pi.
*Built (`transits.py`, `transitfield.py`, `transitphot.py`, `transitrun.py`, `gui/transits.js`):*
- the lists, tonight's windows, coverage, S/N and verdicts;
- the table and the elevation and noise charts (Night);
- the field chart, comparisons and neighbours (Field);
- the plan, the run and the live light curve (Observe); Go to & track.

*Not yet:* calibration frames for the run (darks, flats in the filter and defocus), a general
sequencer (the run is its own job), measuring the defocus (`transits.defocus_steps` is set by
hand once, for `defocus_fwhm_arcsec`).
Only public catalogues are fetched (generic `User-Agent`, nothing about the site); the site
never leaves the system.

Sources, refreshed daily and cached:

| Source | What | Used for |
| --- | --- | --- |
| ExoFOP TOI list (`exofop.ipac.caltech.edu/tess/download_toi.php?output=csv`) | TOI, TIC, dispositions (TESS, TFOPWG), SG1A/SG1B priority (1 highest … 5), epoch (BJD) and period with errors, duration, depth (ppm), TESS mag, RA/Dec, proper motion | Candidates (TFOPWG PC/APC), priority |
| ExoClock planets (`exoclock.space/database/planets_json`) | Priority (alert, high, medium, low), ephemeris with errors (BJD_TDB), depth in R (mmag), duration, V and R mag, **minimum telescope aperture** | Known planets that need timing; the aperture keeps it honest |
| NASA Exoplanet Archive (`pscomppars` via TAP, `tran_flag=1`) | Other transiting planets: ephemeris, duration, depth, V/T mag | Practice targets, anything not on the two lists |

For each target and night:
- **Window:** mid-time from the ephemeris (BJD_TDB to UTC via ERFA, with the light-time
  correction for the target's direction). Its uncertainty is σ(n) = √(σ_T0² + n²σ_P²) at epoch
  n. Ingress and egress come from the duration.
- **Observable:**
  - ingress − baseline to egress + baseline (baseline = max(1 h, duration / 2), plus σ)
    entirely above el 30° (configurable), with the Sun below −12°;
  - no zenith window and no flip, as above;
  - "partial" if only part fits, which is still useful for timing.
- **Expected S/N:** depth over the expected scatter of the in-transit mean. The scatter comes
  from:
  - scintillation at each airmass;
  - photon and sky noise from the host magnitude, the zero point (`acquire.zp_mag`) and the sky
    with moonlight (`neosky`);
  - read noise.

  It uses the NEOs screen's twilight and Moon models (`neosky.py`).
- **Verdict:** good (S/N ≥ 10 and a full window), marginal (5–10, or partial), too shallow, not
  up; the Moon's distance and phase are shown beside it.

The table shows the target, source and priority, host mag, depth, duration, the window in UTC
with its ±σ, elevation at ingress, mid and egress, S/N and verdict. It can be filtered by source,
priority, verdict and the ExoClock aperture limit (8″).

The detail view shows:
- the elevation and airmass curve over the night, with the transit and baseline shaded and the
  timing uncertainty marked;
- the field rotation rate across the window;
- a 29′ field chart with stars for comparison (similar brightness and colour) and the
  neighbours within 2.5′ for the nearby-eclipsing-binary check, from a catalogue query cached
  per target;
- links to the target's ExoFOP or ExoClock page.

**Field (built).** Gaia DR3 from VizieR, cached per target (only the target's position goes out):
- the field to the sensor's half-diagonal, to G = target + 3 (at least 15.5, for the plate
  solutions);
- the neighbours within 2.5′, down to the faintest whose total eclipse could still show as
  the depth: ΔG ≤ 2.5 log₁₀(1/d − 1).

The host is the Gaia star within 10″ whose G best matches its magnitude. Comparisons:
- inside the sensor's inscribed circle less 1′, so they stay on it at any field rotation;
- 30″ or more from the target, G from 0.6 brighter to 2 fainter;
- isolated: nothing within 20″ less than 2.5 mag fainter;
- ranked by ΔG and the BP − RP difference.

A neighbour ΔG fainter needs an eclipse of d (1 + 10^(0.4 ΔG)) to show depth d blended in
TESS's pixels:
- over 100 %: cleared by its brightness alone;
- inside our defocused image: not separable here;
- otherwise: measured through the transit.

The chart draws the sensor, the circle that stays on it, the comparisons, and a zoom of the
2.5′ circle.

**Plan** turns a row into a run (built as its own job, `transitrun.py`; a general
[sequencer](#operations-and-gui) can take it over later):
- **Before:** start in time to slew, centre with a plate solve and settle before
  ingress − baseline.
- **Settings:**
  - defocus to a set star FWHM (EAF offset from best focus);
  - filter r′ (or i′, CBB);
  - exposure so the brightest star used peaks at about half the full well (at least 30 s
    where possible);
  - the camera cooled to a set temperature for the whole sequence.
- **During:**
  - guiding on;
  - refocus to the same defocus offset on temperature change;
  - stop at egress + baseline.
- **Calibration:** the calibration library supplies darks and panel flats in the same filter and
  defocus ([C8 calibration plan](#c8--asi533mm-pro-calibration-plan)).

**Frames and reduction:**
- **Headers:** every frame carries `DATE-OBS` (exposure start, from the PPS-disciplined clock,
  ms), `EXPTIME`, filter, object name, RA/Dec, the site, airmass and the focuser position.
  AstroImageJ computes `BJD_TDB` from these.
- **Reduction stays in AstroImageJ,** the TFOP standard; its output is what ExoClock and ExoFOP
  accept.
- **The site goes out only by the user's action:** the headers have it for AIJ, and it leaves
  the system only when the user submits a result.
- **On the Pi, a quick-look light curve (built, `transitphot.py`):** frame by frame, plotted live
  in the Observe tab. It is enough to see whether the night is working (scatter, trends,
  clouds), not for reporting.
  - **Plate solution:** each frame against the field's Gaia stars, binned so a defocused star
    is ~3 px. Later frames refine the previous solution: the guide moves and the field
    rotation seen so far are applied, a vote between detected and predicted stars finds any
    remaining shift, and the brightest detections must fit. About 0.2 s per frame.
  - **Photometry:** apertures at 1.4 × the frame's FWHM, sky from an annulus. The target is
    divided by the sum of the comparisons and normalised out of transit; a comparison that
    varies against the others is dropped.
  - **Live results:**
    - the depth so far against the expected one;
    - the scatter per frame and per 10 min;
    - each neighbour's eclipse against the depth it would need, cleared when that is
      excluded at 3σ.
  - **Guiding:** the first frame centres the target; later ones correct the pointing (mount
    offsets) when it drifts more than 3″.
  - **Files:** the frames, with the AIJ headers added, go into
    `<zwo data>/transits/<date>_<name>/`, with `lightcurve.csv`, `plan.json` and
    `summary.json`.
  - **On the simulator:** the window is replayed 30× faster with synthetic frames of the real
    field: the stars defocused and turning with the parallactic angle, the pointing
    wandering, scintillation, and the transit injected.

**Filters.** The wheel plan's r′ serves; i′ (less extinction and limb darkening) or a
"clear blue blocking" filter are the usual alternatives for faint hosts. See
[Filters](#filters).

## Field rotator

On an alt-az mount the field turns during an exposure at
ω = ω⊕ · cos(latitude) · cos(az) / cos(el). At 40° latitude: 0 due east or west, 0.0042 °/s
(15°/h) on the meridian at 40° elevation, 0.0064 °/s at 60°, 0.037 °/s at 85°. With a C8 at f/10
and the Nikon D500 (4.22 µm pixels, 14 mm centre to corner), one pixel of smear at the corner
is 0.017°: about 4 s on the meridian at 40° elevation. The ASI224MC's small sensor (3 mm centre
to corner) tolerates 0.07°, about 17 s. Without a rotator, deep-sky sub-exposures near the
meridian are therefore limited to a few seconds. That makes a rotator a requirement for deep-sky imaging, not an option.

Requirements: continuous, smooth motion during the exposure with 0.01–0.02° tracking error; up
to ~0.04 °/s (long exposures within ~5° of the zenith stay impractical); continuous rotation or
enough range to plan around (more than 180° per night, plus 180° when the mount goes over the
top); low backlash; a known zero; ~1 kg load; fits the corrector's 90.3 mm back-focus budget together
with the filter wheel or off-axis guider and the camera. Thickness is therefore a selection
criterion. The pixel-smear numbers above depend only on the sensor, so the corrector does not
change them.

| | A. Third EtherCAT axis (preferred end state) | B. Commercial USB rotator (quickest) |
| --- | --- | --- |
| Hardware | Large-bore bearing with belt or worm, small servo or stepper with encoder, any small CiA 402 EtherCAT drive | Off the shelf (e.g. Pegasus Astro Falcon, Optec Pyxis/Gemini, ZWO CAA); check step size, backlash, load, back focus and Linux driver |
| Software | `mount-rt` already handles up to four axes from drive descriptors; `mount-svc` streams a `rot` trajectory with az and el, sharing timing, limits, following-error trip and telemetry | A `rotator-svc` sends position updates at ~1 Hz through INDI or the vendor protocol |
| Derotation | Synchronised with the mount at 1 kHz on the same clock | Adequate if it moves smoothly in fine steps |

`mount-svc` computes the rotator angle as the parallactic angle, plus 180° on the flipped
(over-the-top) branch, plus the camera's position-angle offset. For satellites the rotator can
instead align the frame with the direction of motion.

## Safety and autonomy

| Layer | Mechanism |
| --- | --- |
| Hardware | E-stop opens the drives' hardware enable inputs (J9 ENA1/ENA2 on the plain BX-CAT, which has no STO) and the az brake supply; hardware limit switches; az holding brake |
| Drive | EtherCAT sync-manager watchdog triggers quick stop on lost communication |
| `mount-rt` | Soft limits, cable wrap, rate clamps, trajectory-starvation stop, heartbeat timeout |
| `mount-rt` | Sun keep-out zone enforced on every motion (slews, tracking, camera-loop corrections, hand offsets, jogs, homing, excitation); required before any daytime imaging (below) |
| `mount-svc` | Horizon mask, sun avoidance as a hard veto on plans, clock-quality gate, pass feasibility checks |
| Safety supervisor | Weather, UPS and heartbeat inputs trigger park (and close, once an enclosure exists); independent of GUI and network |
| Remote access | WireGuard or Tailscale, no open ports; network power switch; full logging |

### Sun keep-out in mount-rt

`mount-svc` vetoes plans that pass within `tracking.sun_min_sep_deg` of the Sun, but it checks
only the target's path, not the slews between targets, and it is one process among several
sending motion. `mount-rt` therefore enforces the same cone itself, on every command it sends,
whatever produced it. Implemented in `rt/src/core/sun_keepout.cpp`, `sun.cpp` and
`Controller::keepout_guard`; tests in `rt/tests/test_sun_keepout.cpp`.

- **The Sun:** computed in `mount-rt` from the site and UTC alone, with no `mount-svc` or
  network. The Astronomical Almanac's low-precision solar formulae and a mean sidereal time
  give its position to about 0.01° (tests compare with ERFA's `epv00` + `atco13` at made-up
  sites: within 0.015°); refraction is a standard-atmosphere term above −1° elevation. It is
  recomputed once a second inside the cycle (about twenty trigonometric calls), so the loop
  neither blocks nor allocates. The Sun moves 0.004° in that second.
- **The site:** `site.latitude_deg` / `longitude_deg` from the system file; with
  `site.source: gpsd`, the position `mount-svc` caches from the GNSS receiver
  (`~/.cache/maxmount/site-gnss.json`, or `sun_keepout.site_file`), at most 30 days old as for
  `mount-svc`. `mount-rt` re-reads that file every 10 s, so a fix that arrives after it starts
  is taken up. Without a site, or without both an `az` and an `el` axis, the keep-out cannot
  check, and `mount-rt` refuses to enable or home az and el (Enable and Home are rejected with
  the reason; telemetry `sun_keepout.state` says which).
- **The pointing direction:** the commanded az and el axis angles through the alt-az kinematics,
  over the top included (past the zenith the sky azimuth is A + 180° and the elevation
  180° − E; the unit vector (cos E sin A, cos E cos A, sin E) covers both branches). In the
  axes' current frame: before homing, that is the configured offset (or the last homing's), so
  the zone is only as right as the frame. The pointing model (arcminutes) is ignored. A
  simulated az or el axis beside a real one (the bench systems) gives the simulator's angle,
  and `mount-rt` says so at start-up.
- **The zone:** a cone of radius `tracking.sun_min_sep_deg` around the Sun's observed
  direction, also when the Sun is below the horizon (the same rule as `mount-svc`; it costs
  only some pointing below the horizon toward the Sun at night).
- **The rule:** every cycle, after every axis has its new command and before any is sent, the
  guard checks the path az and el would take if they began a stop now (one more cycle at their
  speed, then each decelerating at its `max_acc`). It must stay at least the radius + 0.1° from
  the Sun. A quick bound (the direction moves at most |Δaz| + |Δel|) settles almost every cycle;
  near the zone the path is sampled in segments of at most 0.5°, with a bound for the points
  between samples. A new command that fails is replaced by a stop from the previous command,
  whose own stop passed the same check a cycle earlier, so the axes come to rest just outside
  the edge, and no command inside the zone is ever sent. Because the check looks exactly as far
  ahead as a stop needs, the buffered trajectory (about 2 s of points) is in effect checked
  ahead of the axes: a trajectory aimed through the Sun is cut off where a stop at full
  deceleration ends at the edge, not stopped inside. A stop or a hold is never refused.
- **What is cut off, and how it is reported:** a trajectory is cleared and az and el
  decelerate to a hold (still enabled) at the edge; homing is aborted the same way
  (`homing_result` 8, "stopped short of the Sun keep-out zone"); an excitation (system
  identification) must keep its peak twice over from the zone or is refused, and a running one
  is stopped. Telemetry carries the cause and time (`MountTelemetry.sun_keepout.stop_reason`,
  `stop_t_ns`), latched until FaultReset, plus `flags` bit 8 on each axis in the cycles the
  guard acts. New trajectory points are accepted afterwards and checked the same way, so a
  plan into the zone just holds at the edge, and one away from it runs. `mount-svc`'s tracker
  ends a track whose motion the keep-out stopped, and the GUI shows the state, the separation
  and the last stop beside the trip LED.
- **When the Sun comes to the mount:** a mount held still, or tracking something slow, can be
  overtaken by the Sun (15°/h). `mount-rt` does not move on its own: telemetry shows
  `inside` (separation below the radius) and `mount-rt` logs it. From inside (or right at the
  edge) a command is allowed only if neither it nor any sampled point of its stop is closer to
  the Sun than the previous command, so moves away from the Sun always run and nothing goes
  deeper. *Proposed, not implemented:* an automatic escape (a slew straight away from the Sun
  when the separation falls below the radius + a margin while the mount holds), and a warning
  in `mount-svc` when a hold is predicted to be overtaken within the next few minutes. A slew
  planner in `mount-svc` that routes around the zone would also avoid cut-off slews.
- **Switching it off:** `sun_keepout: {enabled: false}` in the system file, for a system with no
  optics or cameras on the mount; `mount-rt` then prints a loud banner at start-up, and the GUI
  shows "SUN KEEP-OUT OFF". It is on in every system in the repository. `mount-rt` without a
  system file (its built-in simulation) runs without it.

## Operations and GUI

**Custom GUI, standard protocols.** Everything that makes this system distinctive has no
existing open-source GUI: fast movers, prediction combined with closed-loop camera tracking, a
1 kHz trajectory mount. Satellite tools such as Gpredict send coarse az/el commands to slow radio
rotators. Deep-sky sequencing is the exception: KStars/Ekos (INDI) and N.I.N.A. (ASCOM) are mature.
So the GUI is custom, and the mount also gets an **ASCOM Alpaca and INDI driver** early. That lets
those tools run deep-sky sequences from day one and sets the bar for the built-in sequencer.

**One engine, many target sources.** Every activity is "predict where to point, then correct
with a camera":

| Source | Prediction | Correction |
| --- | --- | --- |
| Star, galaxy | RA/Dec via ERFA | Pointing model, guiding |
| Satellite | TLE via SGP4 | Along-track time and cross-track offsets from the camera loop |
| Conjunction (CelesTrak SOCRATES) | Both TLEs, time of closest approach | Schedule both objects around that time |
| Aircraft | ADS-B position and velocity (RTL-SDR + readsb), extrapolated over the data latency | Camera loop |
| Bird (e.g. hawk) | None: the widefield camera detects it | Camera loop only (visual servoing) |

A **sequence/campaign engine** on top of `mount-svc` runs astrophotography sequences ("M31,
30 s subs, 2 h, refocus on temperature change") and tracking campaigns ("every pass of X
tonight", "the top SOCRATES conjunctions within reach"). It honours the same horizon, Sun,
clock and limit checks.

**GUI architecture.** A browser app on the laptop, served by `gui-gateway` on the Pi, which
bridges WebSocket to Zenoh. The browser never talks to Zenoh or `mount-rt` directly, so
authentication and a single-controller lock live in one place. Local network first. Remote
access only through a VPN (WireGuard/Tailscale) plus login, never an exposed port. Laptop-only,
so dense, full-featured layouts are fine.

**Panels, in build order:**

1. Status bar, always visible: service state, target, drives, clock error, GPS, Sun distance, connection; STOP and HOLD.
2. Sky view: all-sky az/el with horizon mask, mount, target, planned track, Sun, Moon, upcoming passes, keyhole zone.
3. Target: name search (bright stars, Messier/NGC, planets), RA/Dec, az/el go-to, park.
4. Satellites: TLE groups from CelesTrak, pass table (time, max elevation, plan mode, peak rates, countdown), track a pass.
5. Tracking control: along-track and cross-track adjustments, az/el pad with step sizes, reset.
6. Telemetry: command vs actual, following error, loop latency, bus errors.
7. Drives (commissioning and maintenance): states, decoded faults, reset, limit and home inputs, supervised jog.
8. Cameras: widefield and narrow-field views with overlays, click to point, record, with the corrections bar beneath them.
9. Recordings: replay with telemetry, movie export, planetary and satellite processing jobs.
10. Calibration: camera characterisation (photon transfer curve, read noise and gain plots), calibration library coverage, "collect missing", freshness.
11. Sequences and campaigns; pointing model runs and residuals; rotator.
12. Transits: tonight's exoplanet transits and TESS candidates worth observing, planned into sequences, with a live quick-look light curve ([Transit photometry](#transit-photometry)).

Dark theme by default with a red night mode. Monospace figures for positions and times.
Safety-critical state is never more than a glance away.

**Compute.** Widefield motion detection fits on the Pi 4. Recording high-rate narrow-field
video needs a USB 3 SSD: the Pi's SD card sustains about 34 MB/s, and the ZWO streams up to ~190 MB/s full frame (SER recording buffers bursts in RAM and counts the frames it drops). Machine-learning detection (bird or not) needs an accelerator (Coral,
Hailo) or runs on the laptop. The camera service publishes over Zenoh, so either placement works.

## Genericity and portability

| Layer | Generic part | Reference-specific part |
| --- | --- | --- |
| Fieldbus | `Fieldbus` interface: scan, configure, cyclic exchange, DC sync | SOEM backend; simulated backend; IgH possible later |
| Drive | Vendor-neutral CiA 402 core: state machine, CSP/CSV, faults, homing | Drive descriptor YAML: identity, PDO map, startup SDOs, capabilities, units |
| Vendor quirks | Optional C++ hook plugins | `technosoft_ipos` plugin if needed |
| Axis | Scaling, gearing, limits, cable wrap, homing, rate limits | `system.yaml` axis entries |
| Kinematics | `Kinematics` plugin: sky ↔ axis angles, singular regions | `altaz` with over-the-top support |
| Pointing model | Term library selectable per kinematics | Fitted coefficients per site |
| Targets | `TargetProvider` interface | — |
| Devices | Camera, focuser, weather interfaces as Zenoh services; INDI and ASCOM Alpaca bridges | Aravis and ZWO backends |
| Interfaces | Versioned Protobuf schemas and documented Zenoh key expressions | — |

## Licensing

GPL-3.0-or-later, matching SOEM 2.x. Summary, not legal advice:

| Dependency | License | Fit with GPLv3 |
| --- | --- | --- |
| [SOEM 2.x](https://github.com/OpenEtherCATsociety/SOEM/blob/master/LICENSE.md) | GPLv3 or commercial (RT-Labs) | Compatible |
| IgH EtherCAT master (optional) | GPLv2 kernel module, LGPLv2.1 user library | User library compatible |
| Zenoh | EPL-2.0 or Apache-2.0 | Compatible via Apache-2.0 |
| ERFA | BSD-3-Clause | Compatible (used instead of SOFA) |
| Vallado SGP4 | Freely usable reference code | Compatible |
| ASTAP | External program | Not linked |

## Roadmap

1. **Platform:** PREEMPT_RT kernel, GPS/PPS + chrony, networking. *Gate:* `cyclictest` worst case < 100 µs under load; PPS-locked clock.
2. **Drive bring-up:** EasyMotion Studio setup (az sin/cos + Halls, el dual-loop), tuning, homing, encoder count-rate checks. *Gate:* both axes jog and home reliably.
3. **Real-time controller:** `mount-rt` with SOEM CSP, trajectory buffer, limits, telemetry, simulated backend. *Gate:* multi-hour 1 kHz run with zero lost frames.
4. **Astronomy and pointing:** ERFA, sidereal tracking, automated pointing model. *Gate:* site refit under 10 minutes with arcsecond-class residuals.
5. **Satellites:** SGP4, pass planner with over-the-top mode, open-loop passes. *Gate:* ISS pass kept within the widefield field.
6. **GUI core:** gateway, status bar, sky view, targets, satellites, tracking control, telemetry, drives panel. *Gate:* a pass and a star tracked from the GUI alone.
7. **Field rotator:** rotator axis or service, parallactic-angle derotation. *Gate:* 120 s subframes at 60° elevation with ≤ 1 px corner smear.
8. **Interoperability:** ASCOM Alpaca/INDI mount driver. *Gate:* an Ekos or N.I.N.A. sequence runs end to end.
9. **Closed loop:** camera service with calibrated geometry, widefield acquisition, ZWO ROI tracking, offset corrections. *Gate:* target held in the C8 field for a full pass.
10. **Recording and processing:** SER recording with sidecar telemetry, replay and movie export, camera characterisation and calibration library, automatic exposure and gain, planetary and satellite processing modes. *Gate:* a processed ISS pass movie with windows set from the pose rate, calibrated from the library.
11. **Daytime safety:** Sun keep-out in `mount-rt` for all motion. *Gate:* no motion command, slew or offset can enter the zone. Implemented 2026-12-19 and tested in simulation ([Sun keep-out in mount-rt](#sun-keep-out-in-mount-rt)); still to check on the mount with the C8 capped.
12. **Sequencer and campaigns:** astrophotography sequences, SOCRATES campaigns. *Gate:* a full night without intervention.
13. **Fast movers:** ADS-B source; visual tracking with widefield detection. *Gate:* an aircraft and a bird held in the C8 field.
14. **Observatory:** focuser and autofocus, weather, power, safety supervisor. *Gate:* fault-injection suite passes.
15. **Transit photometry:** Transits screen (ExoFOP TOIs, ExoClock, NASA Exoplanet Archive), transit sequences with defocus and guiding, quick-look light curve. *Gate:* a full hot-Jupiter transit reduced in AstroImageJ and accepted by ExoClock; then the TFOP SG1 application.

## Open items and risks

- [x] iPOS4808 BX-CAT firmware supports CSP (0x6502 bit 7). It has no 0x60B1/0x60B2, so CSP runs without feedforward. Each PDO holds at most 64 bits.
- [ ] Choose the field rotator: third EtherCAT axis or commercial USB rotator.
- [ ] Measure the ASI224MC's frame rate at the planned ROI and bit depth over the through-axis USB, and size the recording SSD. Decide on a 2.9 µm mono sensor (ASI585/ASI462 class), which Nyquist-samples the C8 at native f/10 with a larger field (see [Sampling and imaging profiles](#sampling-and-imaging-profiles)).
- [ ] Nikon D500 control: gphoto2 capture and download, and whether its back focus with a T-ring fits the corrector's 90.3 mm.
- [ ] Measure the ASI224MC's photon transfer curve (read noise, e⁻/ADU, full well against gain, HCG switch point) for automatic exposure and gain (the characterisation feature does this).
- [ ] Light-tight cover: near term, calibration frames are collected with manual steps (the GUI prompts to cap or uncap and checks darks for light leaks); long term, add a motorised cap and a flat panel (or a flip-flat that does both) with ASCOM/INDI drivers for unattended collection.
- [ ] Confirm the iPOS accepts the ADRT sin/cos signal directly; record the encoder line count.
- [ ] Check REE2000 max output frequency and drive encoder input bandwidth against worst-case elevation rate.
- [ ] Measure azimuth cable-wrap travel allowed by the through-axis cables.
- [ ] Obtain a GNSS module with a PPS pin wired to a Pi GPIO.
- [ ] Check whether the ZWO and GS1380 hardware trigger inputs (or PTP) can time exposures from the PPS-disciplined clock.
- [ ] Choose a C8 primary lock approach and an external focuser.
- [ ] Transit photometry: measure the real light-curve scatter on a bright hot Jupiter against the scintillation estimate; decide on an i′ or clear-blue-blocking filter for the wheel.
- [ ] Measure payload inertia and axis torque limits to set pass-planner rate limits.

The biggest technical risk is Pi 4 real-time jitter with cameras and WiFi active; the fallback is
drive-side PVT mode with a slower camera loop.

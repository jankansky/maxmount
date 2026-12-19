# maxmount

An open-source observatory control system for EtherCAT-driven alt-az telescope mounts (a CANopen
backend for CAN drives is designed). It is
built for high-rate tracking of LEO satellites, aircraft and near-Earth objects, as well as stars,
planets and deep-sky targets.

A Raspberry Pi 4 with a PREEMPT_RT kernel is the EtherCAT master and the observatory computer.
A browser GUI runs the whole system over the local network.

> **Status:**
> - **On hardware:** the SOEM EtherCAT backend brings the reference mount's Technosoft iPOS4808
>   BX-CAT drives to OP at 1 kHz with distributed clocks. Both drives are set up from the Pi over
>   RS-232, without EasyMotion Studio. Commissioning
>   ([`hardware/commissioning.md`](hardware/commissioning.md)), with a dummy payload in place of
>   the C8:
>   - **az** (BX-CAT, EtherCAT) is powered and moving: motor start, sin/cos encoder, frequency
>     response at rest and while moving, and a redesigned controller with a plan for the C8.
>   - **el** is back on its original iPOS4808 **MY-CAN-STO**, run over CANopen from the Pi
>     through a USB CAN adapter. Tuned to an 8 Hz position loop, it tracks at sidereal rate to
>     about 0.4″ rms and moves at up to 2 °/s with 11″ rms and 0.3–0.5 s settling. The drive's
>     own PVT interpolation, streamed from the Pi, works on el (integrity counter, timing by the
>     drive clock, node guarding, a quick stop that keeps holding).
>   - mount-rt's **CANopen backend** streams PVT points to el over SocketCAN, alone or next to
>     EtherCAT axes in one mount-rt. On el (2026-12-19) it tracks 0.16–0.2″ rms at 15″/s and
>     0.25″ rms at 180″/s across ±9.5°. The drive's own data logger runs through it while el
>     moves. The EtherCAT backend stays.
>
>   On the bench the ZWO ASI533MM Pro, the ZWO EFW and a colour GigE widefield camera run on the
>   real hardware.
> - **In the simulator:** everything else runs end to end today: a simulated mount with
>   realistic axis dynamics and simulated cameras. All the screenshots below are from it.

## Features

### Real-time mount control (`mount-rt`, C++20)
- **Control loop:** a 1 kHz CiA 402 Cyclic Synchronous Position (CSP) loop on an isolated CPU
  core, with `SCHED_FIFO` priority, locked memory and no allocation in the loop.
- **Trajectories:** time-tagged position/velocity points are interpolated with cubic Hermite
  splines and aligned to UTC.
- **Safety:** soft limits with a braking envelope, velocity and acceleration limits,
  azimuth cable-wrap accounting, and a following-error trip. Drive faults are decoded,
  including the Technosoft Motion Error Register.
- **EtherCAT through SOEM**, configured from drive descriptor files: PDO mapping, startup SDOs
  and diagnostics. Distributed clocks, and a monitor mode that never enables the drives. A drive
  that drops out of OP is brought back.
- **CANopen (designed, not yet built):** a SocketCAN backend for CAN drives such as the iPOS
  MY-CAN-STO. The Pi streams time-tagged PVT points that the drive interpolates itself, timed by
  the drive's clock, so a USB CAN adapter and a 100–200 Hz loop are enough. The backend is
  chosen per system (EtherCAT, CANopen or simulator).
- **Zenoh bridge:** accepts trajectories and commands, and publishes 50 Hz telemetry plus
  every-cycle raw telemetry.
- **Homing:** to a flag (with the touch probe or polled), or, for an axis with only an encoder
  reference mark (the azimuth stage), to the mark nearest a saved position, with a tolerance check.
  Homed positions are kept in the state directory.
- **Holding brake:** released and applied by the drive (Switch On / power stage off), with a
  manual release for encoder work; STOP brings the axes to rest and applies the brakes before
  the power stages turn off. A stop always ends with the power stage off.
- **Motor start checks:** the drive's commutation search (`axes[].commutation`) is checked, and
  inverted axes report speed and torque in the axis's own direction.
- **Uncommissioned axes:** without `counts_per_rev` an axis reads raw counts; it cannot be
  enabled, and the GUI shows no sky position from it.
- **Simulator:** each axis can have a rigid inertia plus mechanical modes, or a two-mass belt
  drive, behind a model of the iPOS servo. The model has position and speed loops, velocity and
  acceleration feedforward, BiQuad filters, a torque limit and encoder noise.
- **System identification:** RT-safe multisine excitation of any enabled axis.

### Targets, planning and tracking (`mount-svc`, Python)
- **Targets:**
  - stars and deep-sky objects;
  - the Sun, Moon and planets, through the ERFA ephemeris;
  - satellites, by SGP4 from CelesTrak groups;
  - aircraft, from a local ADS-B receiver (readsb);
  - near-Earth objects, from JPL Scout and Horizons ephemerides with topocentric parallax;
  - fixed az/el positions.
- **Pass planner:** chooses between the normal, flipped and over-the-top (elevation through the
  zenith) solutions, so near-zenith passes avoid the azimuth keyhole. It checks rates,
  accelerations, the horizon mask and the Sun keep-out.
- **Pointing model:** standard alt-az terms, fitted from automatic pointing runs. The widefield
  camera's frames are plate-solved against the catalogue.
- **Boresights:** one measurement on a star gives the offsets between the pointing model, the
  widefield camera and the C8 camera. New targets then land on the C8's centre (or the
  widefield's) anywhere in the sky.
- **Focus, filters and slitless spectra:** a ZWO EAF on the C8's focus knob (with mirror backlash
  handled) and a ZWO EFW. Autofocus is a V-curve on star size, or on the spectrum when the SA200
  grating is in. Per-filter focus offsets and automatic refocus. With the SA200, the camera
  tracks the zero order and reads out spectra live. Integrations record every frame. With darks
  and a standard star, the reduction gives ARAS / AAVSO AVSpec FITS spectra; you upload them.
- **Collimation check:** at the end of an autofocus run, defocused stars on both sides of focus
  give the secondary's collimation (the shadow's offset, with the corrector's field coma fitted
  out), the sensor tilt and the focal-plane movement per focuser step.
- **Camera closed loop:** ZWO region-of-interest centroids become tracking corrections. For
  satellites they are time and cross-track offsets; for other targets, axis offsets. The camera
  geometry is calibrated automatically.
- **Timekeeping:** GPS-disciplined time (gpsd and chrony, with the measured USB latency
  removed), plus IERS UT1−UTC.

### Cameras
- **ZWO ASI (narrow field):** live view, ROI tracking and SER recording; RAW16 by default; the
  cooler (on/off, target, power) and the anti-dew heater on cooled cameras.
- **GigE Vision widefield finder (Aravis):** live view and plate solving. Mono cameras, or colour
  (Bayer) ones: solving on luminance, a colour preview, raw mosaics saved with `BAYERPAT`. Bin
  and centred ROIs, and SER video: the bench's 5 MP colour camera records 1920 × 1080 at 33 fps
  or 2 × 2 binned at 36 fps with nothing dropped. A ZWO camera over USB (the ASI462MC) works as
  the widefield too (`backend: zwo`), beside the main ZWO camera (each picked by name).
  Solves draw the catalogue stars on the image, and can start from a given az/el for a camera
  off the mount; wide searches go area by area.
- **Nikon D500:** stills over USB (gphoto2).
- **Previews:** scaled on the Pi (zscale by default, asinh, minmax or linear) with the levels
  shown; colour maps, invert, and DS9-style contrast and bias (right-drag or shift-drag) in the
  browser; nearest-neighbour pixels when zoomed. **Inspect** opens a FITS capture in
  [JS9](https://js9.si.edu) (pixel values, scales, regions, radial profiles), binned on request.
- **Simulators** for all three. They render the sky the mount is actually pointing at,
  including its pointing error.

### Near-Earth objects
- **Alerts:** the MPC NEOCP and JPL Scout, CAD and Sentry feeds are polled and prioritized. An
  alert appears on every screen, with a sound and a desktop notification.
- **Impacts:** an "impact" level above critical for a certain or likely hit on the Earth or the
  Moon. It is raised when at least half of Scout's sampled orbits hit (each orbit is checked against
  the Earth and against ERFA's Moon), when Sentry gives a probability of 0.99 or more or Torino 8+,
  or when a JPL lunar close approach passes nominally inside the Moon. Each one says whether the
  site can see it: the object before an Earth impact, or the Moon at the time of a lunar impact.
- **Transients:** very bright supernovae (12.5 mag or brighter, from the Rochester "Latest
  Supernovae" list) and neutron-star mergers from LIGO/Virgo/KAGRA (GraceDB public alerts: BNS
  or NSBH, within 200 Mpc, with at least 10 % of the sky map up in tonight's dark hours). They
  show in the same banner. Settings: `transients:` in the system file.
- **Push notifications (ntfy):** impacts the site can see and transient alerts go to the ntfy
  app on a phone or desktop, so they arrive with no browser open. Put a private topic name in
  `~/.config/maxmount/ntfy-topic` on the Pi (or `MM_NTFY_TOPIC`) and subscribe to it in the
  app. Messages name the object and the alert, never the site. Settings: `notify:`.
- **Tonight:** whether each object can be measured from the site tonight, with the Moon (see the
  NEOs screen below).
- **Acquire (ZWO):** plans the exposure and frame count from an S/N model, tracks the object,
  centres it on a plate-solved frame and records the series.
- **Measure & report:** Gaia DR3 astrometry of the series by shift-and-stack, then eight
  identification checks: known asteroids, satellites, Gaia sources, and the fit to the orbit.
  The result is a report in the MPC's ADES format. Nothing is ever submitted automatically.

### Drive setup without EasyMotion Studio
Technosoft drives can be set up from Linux (the Pi itself) instead of EasyMotion Studio II on
Windows. The setup is a reviewable, version-controlled table built by a script, written over the
drive's RS-232 port and verified against what the drive reads back.
- **RS-232 tools:** a read-only reader (identity, setup table, EEPROM:
  `tools/tml_serial_read.py`) and a setup-table writer with verification and limits
  (`tools/tml_eeprom_write.py`), using Technosoft's binary serial protocol.
- **Setup builder:** `hardware/easymotion/build_bxcat_setup.py` builds an iPOS BX-CAT setup table
  (motor, encoders, start method, brake, protections), here from an archived CAN setup;
  `tools/setup_table_edit.py` builds a changed table (gains, BiQuad filters) offline.
- **Faster link:** `--fast` switches the RS-232 link from 9600 to 115200 baud for the session.
- **Diagnostics:** logging of the drive's motor-start search (`tools/search_log.py`) with a fit
  of inertia and friction to its swings (`tools/search_swing_fit.py`), and sin/cos encoder level
  logging and plots (`tools/sincos_log.py`, `tools/sincos_plot.py`).
- See [`hardware/commissioning.md`](hardware/commissioning.md).

### Drive tuning
- **Frequency response:** measures each axis's plant and closed loop with the drive's own loops
  holding it. It reports the inertia, resonances and antiresonances, and notch suggestions in
  the iPOS BiQuad format. Quality gates reject artefacts.
- **Controller design:** fits a plant model, checks it against the controller in use, and
  designs gains and filters for the highest bandwidth that meets phase margin, gain margin,
  peak sensitivity and torque-noise limits. In the simulator a design can be loaded and
  measured again: the measurement matches the prediction.
- **Measuring while moving:** frequency response can be taken during a slow move, which keeps
  the axis out of its friction band; the simulator models friction too.
- **The iPOS controller as it really is:** the drive's gain registers convert to SI units and
  back, including the position-loop integral and speed feedforward. `tools/plot_ident.py` plots
  a measurement.

## The GUI

A browser app served by the gateway on the Pi (`mount-svc gui`, port 8080). It has Dark and
Red (night-vision) themes. The header on every screen carries:
- a local, UTC and date clock from the Pi's clock (a steady estimate of its offset);
- the status line;
- chips for clock quality, site source, EtherCAT lost frames and Sun elevation;
- the imaging-profile picker;
- the alert banner, for NEO and conjunction alerts.

See [`gui/README.md`](gui/README.md) for every control.

### Track
Follow the current target. The screen shows:
- the live sky dome;
- mount position and target telemetry;
- the widefield finder, with plate solving;
- the ZWO with ROI tracking and recording;
- the centroid strip chart;
- the camera closed loop;
- timing and cross-track nudges for satellites;
- the ground track;
- following error and loop latency.

![Track screen: widefield finder, ZWO ROI tracking with the camera loop closed, centroid chart, ground track](docs/images/track.png)

### Sky chart
- **Projections:** horizon (alt-az) and equatorial, with the matching grid.
- **Objects:** stars, constellations, deep-sky objects, the planets and the Moon (with its
  phase). The horizon mask is shown, and objects below the horizon are drawn on a shaded
  ground.
- **Search and selection:** click to select an object, or search for one; a **Tonight** list
  is filtered by altitude, size, magnitude and type; **Go to & track**.

![Sky chart in horizon mode, Polaris selected, the widefield camera's footprint and the Tonight list](docs/images/skychart.png)

### Passes
- **Upcoming passes:** from a CelesTrak group or a watch list. Filters: lighting (sunlit, dark
  sky), magnitude and angular size. Each pass shows the planned mode and its peak rates.
- **Preview:** a selected pass is drawn on the ground track and the sky dome; hovering over its
  sky path gives the time, position, range, lighting and the sky at the site.
- **Other tabs:** satellite conjunctions (CelesTrak SOCRATES) and live aircraft (ADS-B).
- **Conjunction alerts:** the gateway rechecks SOCRATES every hour (downloading it again only
  after each 8-hourly SOCRATES run) and raises an alert, in the same banner and desktop
  notifications as the NEO alerts, for any conjunction in the next 7 days closer than 20 m that
  the site can see at night (above the mask, sunlit, Sun below −6°). Settings: `socrates:` in the
  system file.

![Passes screen: an ISS pass previewed on the ground track and the sky, with its details](docs/images/passes.png)

### NEOs
- **Events:** NEOCP, Scout, close-approach and Sentry events, prioritized, with the alert
  banner, each event's details and its path across the sky from the site.
- **Tonight:** whether each object is worth observing from the site tonight (`neosky.py`): its
  predicted V at its best moment tonight (Sun below −6°, so the dawn and dusk twilight count too;
  above the horizon mask)
  against the faintest V the C8 + ZWO can measure there. The limit comes from the Acquire
  exposure model at the object's rate, the sky brightness with moonlight (Krisciunas &
  Schaefer 1991) and twilight (Patat et al. 2006, brighter low down and towards the Sun) on top
  of `acquire.sky_mag_arcsec2`, and extinction. Objects best seen in twilight are marked ☀, and
  those within 60° of the Sun, where few surveys look and follow-up counts most, "near Sun". The verdict is good,
  marginal, too faint or not up, and a filter shows only what is observable. The sky-path hover
  gives the range, the estimated V and the limit with the Moon at each point.

![NEOs screen with a (canned) critical alert, the event list and an object's path from the site](docs/images/neos.png)

- **Acquire** and **Measure & report:** from a recorded (or, in the simulator, synthetic)
  series, through the identification checks, to the ADES report.

<img src="docs/images/neo-measure.png" alt="Measure &amp; report: the checks, the stacked detection, the positions and the ADES report" width="420">

### Pointing model
An automatic pointing run: the mount slews to a set of points, and the widefield frames are
plate-solved and fitted. The screen shows the error vectors before and after the fit, the
terms with their uncertainties, and the model history. **Apply** makes the fitted model active.
**Boresights** measures, on one star, where the widefield's and the C8's centres point relative
to the model, and aims new targets at the chosen camera.

![Pointing model: a 12-point run fitted from 569″ to 54″ rms](docs/images/pointing.png)

### Drives
For commissioning and maintenance:
- **Bus:** cycles, overruns, lost frames, and the wake-up latency chart.
- **One card per axis:** the CiA 402 state ladder, decoded statusword, faults with the
  vendor's error register, limit inputs, following error, enable and disable, and a supervised
  jog.

![Drives screen: bus statistics and the two axis cards](docs/images/drives.png)

**Frequency response.** Measured on the simulated azimuth axis (0.544 kg·m² with structural
modes):
- the plant (|G|·ω²·J, 0 dB for a rigid body) and the closed loop;
- the identified inertia, the modes, and the drive's existing notches (seen as torque dropouts).

![Frequency response of the simulated azimuth axis](docs/images/frequency-response.png)

**Controller design** from that measurement: the model check, current against proposed
margins, gains, filters as iPOS BiQuad coefficients, and the loop gain, disturbance-rejection
and model-check plots.

![Controller design: current vs proposed controller](docs/images/controller-design.png)

## Architecture

`mount-rt` owns an isolated CPU core and the EtherCAT bus. It receives time-tagged trajectory
points from `mount-svc`, interpolates them at 1 kHz, enforces the limits, and streams telemetry.

`mount-svc` (astrometry, SGP4, planning, pointing model, camera loop) runs on the other cores,
alongside the camera services and the GUI gateway. They all talk over [Zenoh](https://zenoh.io)
with Protobuf messages ([`schemas/`](schemas/)). The browser talks only to the gateway, over
one WebSocket.

Hardware specifics live in configuration: drive descriptors in [`config/drives/`](config/drives/)
and system files in [`config/systems/`](config/systems/). The same code can drive other CiA 402
EtherCAT drives and mount geometries. See [`docs/design.md`](docs/design.md) for the full
design.

## Repository layout

```
rt/        C++ real-time controller: cia402/, fieldbus/ (SOEM), sim/, trajectory/, axis/, core/, bridge/ (Zenoh), apps/
svc/       Python services: mount-svc (targets, planner, pointing, camera loop, NEOs, identification and tuning), cameras, GUI gateway
gui/       Web frontend (Preact + htm, no build step)
schemas/   Protobuf messages and Zenoh key expressions
config/    Drive descriptors and complete system configurations (sim-altaz, maxmount-reference)
hardware/  Archived drive setups, the BX-CAT setup builder, the commissioning sheet; vendor manuals (not in git)
deploy/    Raspberry Pi setup: RT kernel, EtherCAT link and interrupts, time (gpsd/chrony), networking
tools/     tools/mm (start and stop everything), Technosoft RS-232 and drive-memory tools, Docker cross-build
docs/      Design document and README images
```

## Build and run (simulation)

```sh
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo -DMAXMOUNT_WITH_ZENOH=ON
cmake --build build
ctest --test-dir build --output-on-failure

python3 -m venv svc/.venv
svc/.venv/bin/pip install -e 'svc[dev,dslr,zwo]'
svc/.venv/bin/python -m pytest svc/tests        # includes end-to-end tests against mount-rt
```

`-DMAXMOUNT_WITH_ZENOH=ON` needs Protobuf and fetches zenoh-c. Without it, `mount-rt` runs only
standalone.

Then start the whole simulated system and open `http://localhost:8080`:

```sh
SYS=config/systems/sim-altaz/system.yaml
build/rt/mount-rt --system $SYS --serve &
svc/.venv/bin/mount-svc --system $SYS serve &
svc/.venv/bin/mount-svc --system $SYS zwo --sim &
svc/.venv/bin/mount-svc --system $SYS widefield --sim &
svc/.venv/bin/mount-svc --system $SYS gui
```

On its own, `mount-rt` runs a built-in two-axis simulation through a demonstration trajectory:

```sh
./build/rt/mount-rt --duration 10
./build/rt/mount-rt --system config/systems/sim-altaz/system.yaml --jog el --by -5 --vel 2
./build/rt/mount-rt --help
```

The README screenshots come from an on-demand test, so they can be regenerated:

```sh
MAXMOUNT_README_SHOTS=docs/images TMPDIR=/tmp/maxmount-shots \
  svc/.venv/bin/python -m pytest svc/tests/test_readme_screenshots.py --basetemp=/tmp/maxmount-shots/pt
```

### Running everything on the Pi

`tools/mm` starts, stops and checks all components at once: `mount-rt --serve`, `mount-svc
serve`, `gui`, `adsb-sim`, and `optics` (focuser and filter wheel), `dslr`, `zwo` and `widefield`.
The camera and optics services run with `--sim` unless named in `MM_REAL`; the system file says
which mount axes are real.

```sh
tools/mm start            # everything, in order; prints the GUI address
tools/mm status
tools/mm restart serve    # one or more components by name
tools/mm logs serve       # follow a log (~/.local/state/maxmount/NAME.log)
tools/mm stop             # everything, in reverse order (Ctrl-C to each)
```

- **After logging out:** components keep running.
- **Another system file:** `SYS=... tools/mm start`.
- **Real cameras and optics:** e.g. the bench, with the real az drive, ZWO, EFW and widefield:
  `SYS=config/systems/bench-az/system.yaml MM_REAL="zwo optics widefield" tools/mm restart`.
  Bench systems: `bench-az` and `bench-el` (one real drive, the other axis simulated) and
  `bench-optics` (real ZWO and EFW, everything else simulated).
- **After a reboot:** `start` recreates `/run/readsb` for the ADS-B simulator (needs
  passwordless sudo).
- **After pulling changes to `rt/` or `schemas/`:** rebuild with `cmake --build build`, then
  `tools/mm restart`.
- **On a Mac (simulated):** the same commands. `mount-rt` is the first `build/` or `build-*/`
  configured with Zenoh (`MM_RT_BIN` to choose), unpinned (macOS can't pin threads). The ADS-B
  simulator needs a system file whose `adsb.source` is a writable path (there's no
  `/run/readsb`). Without GNU `stdbuf` (Homebrew's coreutils provides `gstdbuf`) mount-rt's
  log may lag.

### EtherCAT (Linux)

```sh
# Fetches SOEM v2.0.1 (needs CMake >= 3.28). MAXMOUNT_SETCAP re-applies the capabilities
# mount-rt needs after every link, using passwordless sudo.
cmake -S . -B build -G Ninja -DMAXMOUNT_WITH_SOEM=ON -DMAXMOUNT_WITH_ZENOH=ON -DMAXMOUNT_SETCAP=ON
cmake --build build
./build/rt/mount-rt --system config/systems/maxmount-reference/system.yaml --axes az
```

- **Monitor mode is the default** on an EtherCAT system. `mount-rt` brings the bus to OP and
  reports drive state, position, following error and digital inputs, without ever enabling the
  drives.
- **`--axes`** selects the drives present on a test bench.
- **Supervised moves:** once an axis is commissioned and its `counts_per_rev` is set in the
  system file, `--jog AXIS --by DEG` moves that axis alone.
- **Stopping:** Ctrl-C decelerates and disables; press it twice to quick-stop.
- **Interrupts:** on the Pi, `deploy/pi/ethercat-irq@.service` puts the EtherCAT port's
  interrupts on `mount-rt`'s isolated core, above its loop; without it, camera traffic (a GigE
  capture) lost EtherCAT frames. See [`deploy/README.md`](deploy/README.md).

See [`rt/src/fieldbus/soem/README.md`](rt/src/fieldbus/soem/README.md).

### Zenoh bridge

```sh
./build/rt/mount-rt --system config/systems/sim-altaz/system.yaml --serve
./build/rt/mount-ctl --system config/systems/sim-altaz/system.yaml watch     # another terminal
```

`--serve` accepts trajectories and commands from `mount-svc`, the GUI or `mount-ctl`. With a
`zenoh:` section in the system file, every other mode publishes telemetry too. See
[`rt/src/bridge/README.md`](rt/src/bridge/README.md).

### Cross-building for the Pi from macOS

Use the container in [`tools/docker`](tools/docker/linux-build.Dockerfile). It is arm64, like the
Pi 4.

```sh
docker build -t maxmount-linux-build -f tools/docker/linux-build.Dockerfile tools/docker
docker run --rm -v "$PWD":/src:ro maxmount-linux-build bash -c \
  'cmake -S /src -B /tmp/b -G Ninja -DMAXMOUNT_WITH_SOEM=ON -DMAXMOUNT_WITH_ZENOH=ON && cmake --build /tmp/b && ctest --test-dir /tmp/b'
```

## Reference hardware

A custom alt-az mount:
- **Azimuth:** an Aerotech ADRT150-115 direct-drive rotary stage.
- **Elevation:** a Teknic Hudson motor driving a Bell-Everman ServoBelt 5:1 stage, with a
  Renishaw RGH41 tape encoder on the load.
- **Drives:** Technosoft iPOS4808, on a 48 V bus: BX-CAT (EtherCAT) on az; el currently on its
  original MY-CAN-STO (CANopen, through an Innomaker USB2CAN adapter on the Pi).
- **Computer:** a Raspberry Pi 4 with a u-blox GPS.
- **Telescope and cameras:** a Celestron C8 with a Starizona SCT Corrector IV (0.63×); a ZWO
  ASI533MM Pro with a ZWO EFW 8 × 1.25″ (filters and a Star Analyser 200 grating); a GigE widefield
  finder (on the bench, a 5 MP colour Imaging Source camera); and a Nikon D500.

See:
- [`config/systems/maxmount-reference`](config/systems/maxmount-reference) for the system file;
- [`hardware/commissioning.md`](hardware/commissioning.md) for setting up the drives (motor data,
  wiring, Hall-sensor start);
- [`hardware/README.md`](hardware/README.md) for the archived drive setups.

## License

GPL-3.0-or-later. See [LICENSE](LICENSE). The SOEM EtherCAT master (v2.x) is itself licensed
under GPLv3, or commercially by RT-Labs.

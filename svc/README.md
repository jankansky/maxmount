# maxmount services

Python services that run on the Pi's non-real-time cores and talk over Zenoh.

| Service | Responsibility | Status |
| --- | --- | --- |
| `mount-svc` | Targets (sidereal, SGP4, fixed), ERFA astrometry, pointing model, pass planner, trajectory streaming to `mount-rt` | v0: Zenoh service + command line |
| `camera-svc` | ZWO and GigE capture, centroiding, plate solving (ASTAP), autofocus | planned |
| `supervisor` | Safety (sun, weather, clock quality, heartbeats) and the night scheduler | planned |
| `gui-gateway` | Serves the web GUI; WebSocket bridge to Zenoh (`mount-svc gui`) | v0: Track screen |

## Install

```sh
python3 -m venv svc/.venv
svc/.venv/bin/pip install -e 'svc[dev,dslr,zwo]'    # dslr: python-gphoto2 for the D500; zwo: zwoasi
svc/.venv/bin/python -m pytest svc/tests        # the end-to-end test needs mount-rt built with Zenoh
```

Message code is generated from `schemas/maxmount/v1/mount.proto` on first import, using the
protoc bundled with `grpcio-tools`, so it always matches the installed protobuf runtime.

## mount-svc

`mount-rt` must run with `--serve`; both read the same system file.

```sh
SYS=config/systems/sim-altaz/system.yaml
build/rt/mount-rt --system $SYS --serve &                       # simulated mount
svc/.venv/bin/mount-svc --system $SYS passes --tle iss.tle      # passes and plans, no mount needed
svc/.venv/bin/mount-svc --system $SYS track-tle --tle iss.tle   # wait for the next pass and track it
svc/.venv/bin/mount-svc --system $SYS adsb-sim                   # simulated ADS-B traffic at adsb.source (no receiver)
svc/.venv/bin/mount-svc --system $SYS dslr                       # stills camera over USB (Nikon D500); --sim without one
svc/.venv/bin/mount-svc --system $SYS zwo                        # ZWO camera (ASI SDK); --sim: a simulated ASI224MC
svc/.venv/bin/mount-svc --system $SYS widefield                  # widefield finder (GigE via Aravis, or a ZWO), plate solving; --sim without one
svc/.venv/bin/mount-svc --system $SYS track-radec --ra 06:45:08.9 --dec -16:42:58 --minutes 10
svc/.venv/bin/mount-svc --system $SYS goto --az 180 --el 45
```

### As a service

`mount-svc serve` keeps running and takes targets over Zenoh from the GUI, the scheduler or the
camera loop (keys `svc/target`, `svc/passes`, `svc/status`; messages in
`schemas/maxmount/v1/target.proto`). `mount-svc request ...` is a command-line client for it:

```sh
svc/.venv/bin/mount-svc --system $SYS serve &
svc/.venv/bin/mount-svc --system $SYS request radec --ra 06:45:08.9 --dec -16:42:58
svc/.venv/bin/mount-svc --system $SYS request offsets --az 30 --el -15      # arcsec, live
svc/.venv/bin/mount-svc --system $SYS request tle --tle iss.tle             # waits for the pass
svc/.venv/bin/mount-svc --system $SYS request status
svc/.venv/bin/mount-svc --system $SYS request stop                          # --hold keeps enabled
```

The reply to a track or go-to request comes after planning: it carries the chosen plan, or the
reason no plan fits (horizon, Sun, rates, cable wrap, clock). A new target takes over from the
current one without disabling the drives. Offsets take effect within about 0.3 s, because the
buffered future points are re-sent. The along-track and cross-track corrections apply to a
satellite target; the axis offsets apply to any target (hand control, camera loop).

**Camera loop** (`closed_loop` in the system file; TargetCommand `closed_loop`, GUI:
Corrections, Close loop). `mount-svc serve` subscribes to `camera/<closed_loop.camera>/centroid`.
While a target is tracked and the camera reports a lock, it averages the centroids for
`avg_s`, converts the offset from the sensor centre to an angle through the camera geometry,
and corrects:

- satellites: the along-track time offset and the cross-track offset (over the top: time
  and the azimuth axis);
- other targets: the az/el axis offsets.

The correction is `gain` (0.5) of the measured error, at most `max_step_px` (20 px) of image
motion so the ROI tracker keeps the target, then it waits `settle_s` for the axes to follow:
about one update a second. The solve uses the plan's own derivatives (how the commanded axes
change per second of time offset or per arcsecond of cross-track), so signs follow the target
code. The loop opens if the error keeps growing (wrong geometry) or the corrections add up to
`max_total_arcsec` without centring anything (locked on the wrong object). Hand corrections
(`add_offsets`) add to the loop's. Camera geometry: the configured rotation, flip and pixel
scale (the loop camera's imaging profile), or a calibration (TargetCommand `calibrate_camera`,
GUI: Calibrate): with the target locked, the boresight steps in cross-elevation and then in
elevation, and the target's shifts on the sensor give the 2 × 2 mapping, mirror included. It is
saved in `~/.local/state/maxmount/<system>-camera-<camera>.json`.

With `mount-svc zwo --sim`, the simulated target is drawn where it really is while the mount
tracks (`simsky.py`): the mount's axis positions from telemetry against the target with its
own "true" errors (`cameras.zwo.sim_*`: 0.12 s along-track and 25" cross-track for
satellites, a 40", -25" pointing error, a sensor rotated 20 deg), and the stars move with the
pointing. In tests the loop finds those errors and the calibration measures the rotation to
about half a degree.

Each track enables the axes, slews to where the target will be when the slew ends, then
streams time-tagged points (20 Hz, 5 s ahead) that `mount-rt` interpolates at 1 kHz. Ctrl-C,
a drive fault or a following-error trip disables the axes. If `mount-svc` dies, the trajectory
runs out and `mount-rt` decelerates and holds.

### Accuracy notes

- **Geometry:** TEME→Earth-fixed matches Vallado's published example to 2 cm. Satellite
  az/el agree with Skyfield to 0.02″ for the same UT1−UTC, when light time is excluded
  (mount-svc applies it: 2–5″ for the ISS).
- **UT1−UTC:** `site.dut1_s: auto` reads IERS Bulletin A (cached weekly in `~/.cache/maxmount`).
  For LEO satellites 0.1 s of UT1 error is ~20″.
- **Clock:** satellite passes are refused when chrony's error bound exceeds
  `time.max_clock_error_us` (simulated systems are exempt; `--allow-clock-error` overrides).
  Without a PPS source the Pi's NTP clock is good to about a millisecond, which is ~4″
  along-track near the zenith.

### Over the top

The mount's elevation axis runs 0–180°. Every sky direction can then be reached two ways,
`(az, el)` and `(az + 180°, 180° − el)`, which coincide only at the zenith. A pass that does
not go exactly through the zenith therefore has two exact tracking solutions with **identical
azimuth rates**. Going over the top does not remove the alt-az keyhole. What it adds is a third
option: hold azimuth on the vertical great circle that best fits the pass and sweep elevation
through the zenith. The pointing error is then the pass's distance from that circle, largest
near culmination. The planner tries `normal`, `flipped` and `over_the_top`, and picks the first
exact plan within the axis limits (with `tracking.rate_margin`). If none fits, it uses
over-the-top when its error is within `tracking.over_the_top_tolerance_deg`.

### Pointing model

TPOINT-style terms (IA, IE, CA, NPAE, AN, AW, TF, BE; `pointing.py`) are applied to the
mechanical angles: commanded = ideal + corrections. The active model is the file the system
file's `pointing:` entry names, or `~/.local/state/maxmount/<system>-pointing.yaml` if it names
none (`terms: {IA: 12.3, ...}` in arcseconds).

**Plate solving** (`mount-svc widefield`, `widefield.py`, `platesolve.py`). The widefield
camera's Solve command takes the first frame exposed after the request and the encoder angles
at its mid-exposure time (from `mount/telemetry`, kept for five minutes). The hint is where the
mount believes it points: the encoders through the active model. The built-in solver (numpy)
detects stars, matches triangles against the catalogue (`skycat`, HYG to mag 8) within
`search_radius_deg` (default 5°) of the hint, and fits a TAN projection with the lens' radial
distortion (k1, refitted on every solve with 20+ stars and reported as % at the corners;
`distortion_k1` is the starting value). It works in observed az/el, so refraction is in the
catalogue positions instead of bending the field. In simulation a GS1380 frame (1360 × 1024 at
38″/px, 35 mm lens) solves in well under a second to a few arcseconds, from 15° elevation up and
at the pole. With `solver: astap` it runs ASTAP's `astap_cli` instead (installed separately, with
a star database). The result goes into the camera status: RA/Dec, roll, scale, stars matched,
and the pointing error (solved minus believed, on the sky). Every solve is appended to
`<data_dir>/widefield/solves.jsonl` as a candidate pointing point.

Wider searches: one search compares the frame's brightest stars with the brightest catalogue
stars around the hint, which over more than ~5° are too sparse to match a small field; a larger
radius is searched as overlapping 4.5° areas, 6° apart, in rings outward from the hint (about
2–3 s each on the Pi; areas below the horizon skipped). Solve also takes a starting az/el (the
GUI's "from az / el / ±" fields): for a camera not on the mount, or a mount whose position is
unknown. Then no mount telemetry is needed (without it the result has no pointing error), and
the solve is not logged as a pointing point. Each solution carries the catalogue stars (to mag
8) where they fall in the frame, with names or designations; the widefield panel draws them on
the image (Stars) to compare with a chart.

**Transits** (`transits.py`; ops `transit_list`, `transit_detail`, `transit_track`,
`transit_refresh`; GUI: Transits). The gateway downloads three public lists daily into
`~/.cache/maxmount/transits/`, with the generic User-Agent and nothing about the site:
- ExoFOP's TOIs: the candidates, with the TFOP SG1 priority;
- ExoClock's planets: priority and minimum aperture;
- the NASA Exoplanet Archive's transiting planets.

Tonight's transits are worked out on the Pi:
- BJD_TDB to UTC with the light time along the target's direction, and the timing uncertainty at
  that epoch;
- the window (transit plus max(1 h, duration/2) of baseline each side) above
  `transits.min_el_deg` with the Sun below `sun_max_deg`;
- coverage: full, transit or partial;
- S/N of the depth from scintillation, photon, sky (Moon and twilight) and read noise for the C8 +
  ASI533MM, with a red-noise floor.

Verdicts: good, marginal, too shallow, or needs a larger telescope (ExoClock's limit). Windows that
pass near the zenith or have a stale ephemeris are flagged. The settings are under `transits:` in
the system file.

Field (`transitfield.py`; op `transit_field`): Gaia DR3 around the target, cached under
`~/.cache/maxmount/transits/fields/`, with only the target's position sent. It gives the
comparisons (stars that stay on the sensor as the field turns, similar G and colour, isolated) and
the neighbours within 2.5′ that could be an eclipsing binary blended with the target. A neighbour
too faint to make the depth even fully eclipsed is cleared at once.

Observe (`transitrun.py`, `transitphot.py`; ops `transit_plan`, `transit_start`, `transit_run`,
`transit_abort`). The run:
- waits for the window, slews and tracks;
- sets the camera (gain `transits.gain`, the planned exposure within the camera's limit, the
  cooler), the filter and the defocus (`defocus_steps`), and turns automatic refocus off while it
  follows the temperature itself;
- takes frames until the window ends;
- plate-solves, measures and guides each frame, and builds the light curve live.

Frames get headers for AstroImageJ and go to `<zwo data>/transits/<date>_<name>/` with
`lightcurve.csv`. On the simulator the window is replayed with synthetic frames of the real
field.

**Widefield darks** (`darks.py`, `darkmodel.py`). With the lens capped, Take darks makes a
master dark for the current exposure, gain, format, bin, ROI and offset; frames at exactly those
settings have it subtracted (keeping the sky level). For any other settings the dark model gives
the dark. Dark sweep (about 40 minutes) takes full-frame masters over gain (0–30 dB) and
exposure (shortest to 30 s, with 10–999 ms), plus a bin-2 one, into `<data_dir>/widefield/darks/sweeps/<UTC>/`,
then fits every sweep at this offset:

    dark(p; g, t, T) = a(p) + k(g) s(p) + k(g) t (2^((T − T0)/Td(p)) D(p) + G(p)) + [t ≥ 1 s] e(p) + b(g, t)
                       + [t < 1 s] k(g) (P_r(p) (1 − e^(−t/τ)) + Q_r(p) t)

- per pixel: a bias pattern after the amplifier, one before it (scaled by gain), the thermal
  dark signal D (dark current, hot pixels), dark signal that does not cool away G (glow,
  readout: ~40 % of the ASI224MC's typical pixel at 28 °C) and a step e between bias frames
  and exposures of 1 s or more (~0.5 counts at 0 dB);
- under 1 s ZWO cameras read out in another mode, with a glow of its own (P, Q), worst at the
  bottom edge: rising over ~0.1 s (τ, fitted), then slowly. The ASI224MC's bottom rows read
  ~7 counts over the rest at 999 ms and 20 dB, and nothing extra at 1000 ms. The glow's
  pattern changes with gain in steps (regime r, found from each gain's glow): the ASI224MC's
  bottom edge per k doubles between 6 and 7 dB, so the sweep takes its 10–999 ms exposures at
  0, 5, 6, 7, 10, 20 and 30 dB. Needs three or more sub-second exposures; without them, a
  sub-second dark misses that glow;
- k(g), the conversion gain, is the median ratio of the hot pixels' dark slopes (some hot
  pixels are erratic);
- Td, the doubling temperature, comes from temperature series (one setting at three or more
  temperatures, e.g. frames taken while the camera cools), for four classes of pixel by thermal
  strength (ASI224MC: ~5 °C for ordinary pixels to ~7 °C for the hottest); G needs such series
  too. Without them Td is fitted from sweeps spanning 4 °C, or assumed 6 °C;
- pixels that saturate are left out of their fit (also full well below the ADC's top); pixels
  no dark fits (telegraph hot pixels, ones full within a second) are marked unstable and
  filled from their same-colour neighbours after the dark is subtracted;
- b(g, t), the same for every pixel, is each gain's level offset, one for bias frames and one
  for exposures: the ASI224MC's levels miss the rest by gain, alike in every session (+0.4
  counts at 5 dB, −0.37 for 10 dB biases but +0.1 for its exposures). Needs bias frames at three
  or more gains;
- bin, ROI and RAW8 are derived from the full frame.

Sweeps on nights of different temperature add up. The fit leaves each master out in turn and
reports how well the rest predict it. The camera's own temperature reading is used as T.
`cameras.widefield.offset` sets the black level. It must keep the read noise clear of zero at
every gain, or no dark subtracts correctly; the fit refuses sweeps whose bias clips. Find offset
(lens capped, under a minute) takes pairs of shortest-exposure frames at 0 and 30 dB, stepping
the offset up from the lowest (doubling, then bisecting), and stops at the lowest one whose
median bias is 5 sigma of read noise above the floor (the value the lowest offset's frames
pile up at). The camera keeps that offset; put it in the system config before the sweep.

**Widefield flats** (`flats.py`). Twilight flats, lens open, needs the dark model:
- The mount goes 13° from the zenith away from the Sun, the flattest patch of the twilight
  sky, and to a different point on a 0.7° ring around it for every frame. Stars land
  elsewhere every frame, and they also drift during the alt-az hold. Going round the ring
  partly averages out the sky's gradient across the field.
- The run waits up to 2 h for the Sun to be 1–12° down.
- The exposure follows the sky, extrapolated from the frames so far. The brightest colour
  channel aims at 35 % of the range above the dark. Only frames at 15–60 % are kept.
- Each frame, its dark (the model's) subtracted, is divided by each Bayer channel's median
  in the middle. The flat is per channel; colour balance is left to the photometry.
- 20 frames are combined per pixel: the mean after clipping at 3σ about the median. Each
  channel is scaled to a median of 1.
- At dusk it waits while even the shortest exposure is too bright. It stops when the
  longest (15 s) is too dark, or at dawn when the shortest is too bright. It keeps what it
  has if that's 7 frames or more.
- Shift-click Twilight flats takes them where the camera points, without the mount: a light
  panel, or the sky pointed by hand.
- Flats go to `<data_dir>/widefield/flats/flat_<UTC>.fits`, with the frame count, exposures,
  the Sun's elevations, each channel's corners against the centre, and the pixel noise. The
  newest is used. It is binned and cropped to the frame's settings.
- With Flat on and the dark subtracted, previews and solves are (frame − dark) / flat. Saved
  frames stay raw, with FLATFILE naming the flat.
- Vignetting changes with the lens' f-stop and focus, and dust moves: the status shows the
  flat's age. Take new flats after changing either.

**Calibration on the C8's camera** (`calib.py`, shared with the widefield camera). The
`mount-svc zwo` camera has Dark and Flat settings and a Dark / Flat status line too, with
masters and the dark model in `<data_dir>/zwo/darks/` and flats in `<data_dir>/zwo/flats/`,
one set per filter.
- **Which dark:**
  1. a master for exactly these settings;
  2. else a full-frame master with the same exposure, gain, format and bin, cut to where the
     frame is (the ROI moves while it tracks);
  3. else the dark model's prediction.
- **Gain:** darks are keyed and modelled in dB (the SDK's gain is 0.1 dB steps).
- **Which flat:** the newest for the filter in the beam (`flat_<filter>_<UTC>.fits`).
- **Saved frames** stay raw, with `DARKFILE`, `FLATFILE` and `FILTER` in the header.
- **Dark sweep** (C8 panel; shift-click when the C8 is capped and there's no wheel):
  1. the wheel turns to its blank (slot kind `dark`);
  2. the sweep waits up to 15 minutes for the sensor to reach the cooler's target, then
     until it has stayed within 0.5 °C of it for 5 minutes (the cooler overshoots on the way
     down; the cooler must be on);
  3. it takes full-frame RAW16 bin-1 masters at each of `zwo.dark_gains` (SDK units;
     default 0 and 100): bias, 10, 100 and 999 ms, 1, 10, 30 and 60 s;
  4. any master of 10 s or more over 8 ADC counts above its gain's bias is reported as light
     getting in;
  5. the dark model is fitted, reporting in the camera's own ADC counts (the SDK's BitDepth:
     14 for the 533).

  Filter, settings and video come back afterwards. About 20 minutes for two gains. "quick"
  takes the bias and 1 s only, as a nightly check.
- **Panel flats** (C8 panel, after a dark sweep; shift-click: the filter in the beam only):
  1. with a flat panel on the C8, the sensor settles at the cooler's target as for darks;
  2. the wheel turns to each filter slot (kinds `filter` and `empty`), or the filters named
     (`panel_flats` = `L,r'`);
  3. test frames find the exposure for about 40 % of full scale, never under 1 s: a panel
     dimmed by PWM bands a rolling shutter's shorter frames. Too bright at 1 s or too faint
     at 60 s is reported, with what to do;
  4. 40 frames (`PANEL_FLAT_FRAMES`), each minus its dark (master or the dark model) and
     normalised; frames outside 25–60 % of full scale are dropped (the panel drifting);
  5. combined (the mean without each pixel's extremes), normalised to the centre, and saved
     as `flat_<filter>_<UTC>.fits` with the exposure, level, the per-pixel noise of the flat
     and the focuser position (`FOCUSPOS`).

  Full frames, RAW16, bin 1, at the current gain; settings, filter and video come back
  afterwards. The status reports each filter's frames, level, noise and corner level. The
  Flat line warns when the focuser has moved more than 300 steps since the flat: defocus for
  transits changes the dust donuts.
- **Not built yet:** the photon transfer and linearity ramp, and the flat checks (panel turned
  90°, twilight against panel, star flat). See the C8 calibration plan in `docs/design.md`.

**Widefield photometry** (`wfphot.py`; Photometry on). Each solve also calibrates the frame
against Gaia DR3, in G.
- **Gaia stars.** G, BP and RP to G 15 for the field come from VizieR (only the field's
  RA/Dec is sent; cached in `<data_dir>/widefield/gaia/`). They are placed through the plate
  solution.
- **Measuring.** Stars of G 5–13.5 are measured on (frame − dark) / flat, channel by channel
  (R, both greens as G, B). Each channel's pixels in the aperture are summed and scaled to the
  whole aperture (×4 for R and B, ×2 for G). The sky comes from that channel's pixels in an
  annulus.
- **Aperture.** The radius is 2.5 × the stars' FWHM, at least 4 px. The FWHM comes from
  adaptive moments. The radius is generous because, without an IR-cut filter, the lens leaves
  a near-infrared halo; light outside the aperture would be lost differently for each colour.
- **Left out.** Stars touching a saturated pixel (90 % of full scale), and stars with more
  than 10 % of their aperture's light from Gaia neighbours. Fainter neighbours' light is
  allowed for.
- **The fit.** Per channel: m_c − G = Z_c + f_c(BP − RP), where f_c is a cubic about
  BP − RP = 1. It takes account of the stars' spectral types: what each channel's response,
  near infrared included, makes of them.
  - Fitted with 3σ clipping (variables, carbon stars, companions); errors have a 0.02 mag
    floor.
  - The colour terms are shared by the session's last 40 frames at the same gain, within 6 h,
    with a zero point per frame.
  - When the frames span 0.3 airmasses or more, zero point against airmass gives the
    extinction.
- **Logged.** Each frame goes to `photometry.jsonl`: zero points, rms, colour terms, 5σ limit
  and sky brightness (G for BP − RP 1), FWHM and aperture. Its stars go to
  `photometry/<UTC>.npz`.
- **Sources not in Gaia** (satellites): `Calibration.g_of` gives G and BP − RP from a
  source's channel fluxes. It uses the colour that makes the channels agree.
- **New calibration needed** after adding the IR-cut filter: the channels' responses change.
  Take new flats too.

**Pointing runs** (`pointrun.py`, `pointfit.py`; queryable `svc/pointing`, `pointing.proto`;
GUI: Pointing model). A run plans points evenly over the sky between the horizon mask + 5° and
80°, away from the Sun and the Moon. Every fourth point is taken past the zenith in full mode,
so BE can be fitted. Points are ordered by slew time. At each point the mount goes to it,
waits `pointing_run.settle_s`, and asks the widefield service to solve. ERFA reduces each solve
to ideal mechanical angles on the encoders' side. Then a least-squares fit runs, with on-sky
weighting, iterative 3σ outlier rejection, and dropping of terms below 2σ (IA and IE always
stay). Site mode fits IA, IE, AN and AW and keeps the other terms. Apply writes the model, keeps
every version in `~/.local/state/maxmount/<system>-pointing-history/`, and mount-svc uses it
from the next target. The run zeroes the az/el offsets and opens the camera loop first.
Afterwards the mount holds the last point for five minutes, then disables the drives.

In simulation (`widefield --sim`) the stars are drawn where the mount really points: the
encoders through the inverse of `cameras.widefield.sim_model`. A 12-point full run recovers
that model to a few arcseconds, and after Apply a solve shows under 10″ of error
(`tests/test_pointing_run.py`).

**Camera boresights** (`boresight.py`; `svc/pointing` boresight ops; GUI: Pointing model >
Boresights). The fitted model says where the widefield camera pointed during the run. One
measurement on a star gives two more offsets:

- **model → widefield:** the model's zero point today, which picks up anything that has moved
  since the run (a quick re-zero after setting up, a knock, mirror shift);
- **widefield → C8:** the C8 camera's centre relative to the widefield's. It is fixed to the
  tube, so it survives new pointing runs.

With the mount tracking a star that the C8 camera's ROI tracking has locked, mount-svc opens
the camera loop and averages the C8 centroid for 3 s. The centroid goes through the camera
geometry (calibrated, or the system file's) and is combined with the az/el offsets and the aim
in use. Meanwhile the widefield service plate-solves one frame. If ROI tracking is off it is
turned on: it locks on the brightest object in the ROI, so click the star in the C8 view if a
field star is brighter.

Each offset is where a camera's centre points, cross-elevation and elevation as on the normal
side. Because it is fixed to the tube, it acts like the CA and IE terms: pointing a camera's
centre at a target adds CA −= o_x and IE −= o_e. That keeps it right over the whole sky and past
the zenith, where the tube is upside down.

**Apply** does three things:
- stores the offsets in `~/.local/state/maxmount/<system>-boresight.json`;
- sets the **aim** to the C8, so new targets land on its centre;
- zeroes the az/el offsets (the measurement included them) and re-plans the current target.

The aim can also be the model's direction or the widefield's centre. The widefield service's
believed pointing includes model → widefield, so its solves report the error that remains. A
new pointing run makes model → widefield stale (it belongs to a model version) and keeps
widefield → C8.

In simulation, `cameras.zwo.sim_model` gives the C8 its own true pointing: the widefield's plus
CA +100″ and IE −60″ in the sim system. Run a pointing model first; the C8's field is a few
arcminutes. `tests/test_boresight.py` measures both offsets to within 4″ in one go. After
Apply, a target 67° away lands within 6″ of the C8's centre.

### Focuser, filter wheel and slitless spectra

`mount-svc optics` (`focuser.py`, `filterwheel.py`; system file `optics:`) serves the C8's
focuser and filter wheel; add `--sim` for simulated ones. Zenoh keys:
- `focuser/<id>/cmd` and `/status`: move, autofocus, automatic refocus, backlash;
- `filterwheel/<id>/cmd` and `/status`: slot.

**Focuser:** a ZWO EAF on the C8's focus knob (EAF SDK, ctypes).
- **Backlash:** every move finishes outward, overshooting by the backlash first when coming the
  other way. Set the EAF's own backlash compensation to 0.
- **Autofocus:**
  - 9 positions, 100 steps apart, stepped in the approach direction;
  - at each, the camera measures (`camera/<cam>/cmd FocusMeasure`): stars' half-flux radius,
    or the spectrum's width across the dispersion when a grating is in the beam;
  - a V-curve fit; the run shifts if the minimum is outside the measured range;
  - runs are logged to `~/.local/state/maxmount/<system>-focus.jsonl`, from which the
    steps/°C slope is learned.
- **Filter offsets:** when the wheel moves, the slot's focus offset is applied.
- **Automatic refocus** (off by default): on temperature, time, elevation or side changes; only
  while the mount tracks a slow target and the camera is not recording.

**Filter wheel:** ZWO EFW (EFW SDK), `sim`, or `manual`, where the operator says what's in the
beam, e.g. the SA200 screwed in by hand.

**Spectrum mode:** with a slot of kind `grating` in the beam:
- the ZWO camera service tracks the zero order;
- it reports centroids relative to the zero order's home, so the camera loop keeps the spectrum
  on the sensor;
- it publishes stacked spectra on `camera/zwo/spectrum`;
- `SaveSpectrum` writes a CSV to `<data_dir>/zwo/<date>/`.

**Simulation:**
- the ZWO simulator (`cameras.zwo.sim_camera: ASI533MM`) blurs by the simulated defocus
  (`focuser.SimOptics`: mirror slack, cooling tube, mirror-tilt image shift);
- it draws each object's zero order and first-order spectrum (an A star with Balmer lines;
  sunlight for satellites; oxygen bands), each wavelength with its own defocus;
- `tests/test_optics.py`.

**Spectrum integrations and reduction** (`specrec.py`, `specreduce.py`):
- **Recording:** `SpecIntegrate` (`kind` object, standard, dark or flat) records a session in
  `<data_dir>/zwo/spectra/<UTC>_<kind>_<target>/`:
  - object and standard: cut-out cubes, `frames.jsonl`, `session.json`;
  - dark and flat: a full-sensor `master.fits`.
- **Reduction:** `mount-svc --system $SYS spec-reduce <session> [--standard <session>]
  [--dark auto|none|<session>] [--time-bin S]` reduces a session to an ARAS / AVSpec FITS in
  `<session>/reduced/` (see docs/design.md, "Reportable spectra"). The gateway does the same
  through `spec_reduce`. `spec_standards` suggests A0–A2 dwarfs near the target's airmass,
  `spec_darks` takes darks behind the opaque slot and puts the wheel back, and `spec_sessions`
  and `spec_result` list and show sessions.
- **Header values:** the observer, AAVSO code, site name and instrument come from the system
  file's `spectra:` section. `include_site` puts the site's latitude, longitude and height in
  the header, as ARAS asks; set it to false to leave them out.

ROI tracking's detector now sums every other pixel in its blocks (one Bayer colour), not every
fourth or eighth. Compact stars on a full ASI533 frame used to fall between the samples.

## Widefield camera setup (Pi)

The widefield finder is an Allied Vision Prosilica GS1380 (Sony ICX285 CCD, mono, global
shutter, 1360 × 1024, 6.45 µm) with a 35 mm C-mount lens (14.3° × 10.8°, 38″/px), a GigE Vision
camera on the Pi's USB-Ethernet adapter (`eth1`), read through Aravis. It sends Mono12 in 16-bit
words for solving (it has no Mono16) or Mono8:

```sh
sudo apt install gir1.2-aravis-0.8 aravis-tools python3-gi   # Aravis 0.8, its GObject bindings
arv-tool-0.8                                                  # lists cameras: use the id as cameras.widefield.camera
```

PyGObject comes from Debian, so the venv must see system packages. Recreate it with
`python3 -m venv --system-site-packages svc/.venv`, or set `include-system-site-packages = true`
in `svc/.venv/pyvenv.cfg`. Alternatively, `pip install PyGObject` in the venv after
`sudo apt install libgirepository-2.0-dev libcairo2-dev`.

Give `eth1` a static address on the camera's subnet. Use jumbo frames if the adapter supports
them (`ip link set eth1 mtu 9000`, then `cameras.widefield.packet_size: 8192`), and raise the
socket receive buffer (`sysctl -w net.core.rmem_max=33554432`). Full frames are 1360 × 1024 ×
2 bytes, ~2.8 MB; even 20 fps is ~56 MB/s, within a gigabit link. After the first solves, put
the solved focal length (from the reported ″/px) into `focal_mm` and the reported distortion
into `distortion_k1`; `latency_ms` (frame arrival after the end of the exposure) is still to be
measured. The GS1380 also has a trigger input: the design's preferred way to time exposures.

ASTAP (optional, `solver: astap`): install the `astap_cli` command-line build for aarch64 and a
star database (D50, or W08 for very wide fields) from the ASTAP site. It is an external program,
not linked.

## ZWO camera setup (Pi)

`mount-svc zwo` uses ZWO's ASI SDK through the `zwoasi` package. The SDK is a binary library
from ZWO (not redistributed here):

1. Download the "ASI Camera SDK" for Linux from ZWO's developer downloads and copy
   `lib/armv8/libASICamera2.so` to `/usr/local/lib/` (or set `cameras.zwo.sdk_lib`).
2. Install its udev rules so the camera works without root:
   `sudo install -m 644 lib/asi.rules /etc/udev/rules.d/ && sudo udevadm control --reload`,
   then replug the camera.
3. High frame rates need more USB buffer memory than Linux's default 16 MB: add
   `usbcore.usbfs_memory_mb=200` to `/boot/firmware/cmdline.txt` and reboot.

Without a camera, `mount-svc zwo --sim` simulates an ASI224MC.

**SER video.** The record command (GUI: Record SER) writes the video stream to
`<data_dir>/zwo/<date>/<time>_<format>_<w>x<h>_<exposure>.ser` with a JSON sidecar (settings,
mount target at the start, frames, drops, why it stopped). SER files open in AutoStakkert!,
PIPP, Siril, RegiStax and SER Player; each frame's timestamp is the start of its exposure
(arrival on the Pi minus the exposure, so approximate). Raw colour frames are stored as an
RGGB Bayer mosaic, RAW16 as 16-bit little-endian (the 12-bit data shifted up by 4), RGB24 as
RGB. Frames wait in a RAM buffer (`cameras.zwo.record_buffer_mb`, allocated when recording
starts) for the disk; when it is full, frames are dropped and counted rather than slowing the
camera. Recording stops when free space falls below `cameras.zwo.record_min_free_mb`.
`maxmount_svc.ser.read_ser()` reads the files back in Python. A `.csv` next to each SER logs
every frame's ROI position and, when ROI tracking, where the target was.

**ROI tracking** (the roi_track command; GUI: Track ROI). The ROI follows the target across
the sensor: each frame is searched for the target (the brightest extended object, or the one
nearest a picked point, then only near where it is expected), an alpha-beta filter estimates
its position and speed, and the ROI's start position is moved (its size stays, so recording
continues) to keep the target centred. A ZWO camera keeps delivering a few frames read at the
old position after a move; `cameras.zwo.roi_latency_frames` (default 2, to be measured on the
real camera) says how many, so each frame is measured and logged with the position it was
really read at. Each measurement is published on `camera/zwo/centroid` with the target's
offset from the sensor centre, which the camera loop below uses. With no mount tracking, the
simulator's target drifts up to ~350 px from the centre, so without ROI tracking it leaves a
small ROI.

Disk speed limits long recordings. The Pi's SD card sustains about 34 MB/s
(`dd ... conv=fdatasync`, 2026-11-26), about 110 fps of 640 × 480 RAW8 or 26 fps full frame.
Linux's write cache and the RAM buffer absorb faster bursts: on the Pi, 20 s at 150 fps of
640 × 480 and 10 s at 60 fps full frame (76 MB/s) recorded with no drops, the latter taking
18 s more to finish writing (the GUI shows "Finishing…"). For long fast recordings, record to
a USB 3 SSD (set `cameras.zwo.data_dir`).

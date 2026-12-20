# maxmount web GUI

A browser app served by the GUI gateway (`mount-svc gui`) on the Pi. It talks only to the
gateway, over one WebSocket. The gateway bridges to Zenoh, so the browser never reaches
`mount-rt` or `mount-svc` directly.

```sh
SYS=config/systems/sim-altaz/system.yaml           # or your system file
build/rt/mount-rt --system $SYS --serve &           # real-time controller
svc/.venv/bin/mount-svc --system $SYS serve &       # targets and tracking
svc/.venv/bin/mount-svc --system $SYS gui           # http://<pi>:8080
```

**Local network only for now:** there is no login yet. Bind it to the observatory network
(`--host`), and use a VPN (WireGuard/Tailscale) for remote access.

The header is shared by every screen and stays at the top of the window when scrolling:
- a clock: local time (this browser's time zone), UTC and the UTC date, from the Pi's clock
  (GPS-disciplined) via the telemetry, or this computer's clock until telemetry arrives;
- status line with the latest event or reply;
- chips for clock error (from chrony), site source, EtherCAT lost frames and Sun elevation;
- **Imaging** profile picker: the active narrow-field configuration from `imaging.profiles`
  in the system file (e.g. deep sky with the corrector, high-res at native f/10), with its
  pixel scale (green when it samples the diffraction limit at 550 nm; hover for focal length,
  f-ratio, field and sampling). The gateway remembers the choice on the Pi and every open
  GUI follows it;
- **Dark / Red** theme switch, remembered by the browser.

Screens: **Passes** (`#passes`) to choose a satellite pass, **Track** (the default) to follow
it, **Sky chart** (`#sky`) to choose stars, deep-sky objects and planets, **Drives** (`#drives`),
**Pointing model** (`#pointing`).

## The Passes screen (`#passes`)

- **Ground track** (left, large) and **Sky** (right), sized to the window. With a pass
  selected, the map zooms to it: thick line above the horizon mask (AOS to LOS), thin 15 min
  either side, the visibility circle at culmination, and the site. The sky dome shows the path
  from AOS to LOS, solid where the satellite is sunlit and dotted in shadow. With nothing
  selected they show the live target. The map shades daylight, civil, nautical and
  astronomical twilight and night, and marks the subsolar point: at the pass's highest point
  for a preview, otherwise now.
- **Upcoming passes** from a CelesTrak group, with each plan's mode and peak rate, and **Track**.
  - **Objects** is either the watch list or **all in group** (every object, up to 400;
    passes are planned when you select one).
  - **Watch** takes names, parts of names (`ISS`, `noaa 19`) or catalog numbers (`25544`),
    comma separated; **Add** picks names from the group. Docked modules with the same passes
    (ISS, CSS) are merged into one row (`+1`).
  - **Lighting:** *sunlit* keeps passes where the satellite is in sunlight for part of the
    pass; *sunlit, dark sky* also needs the Sun below −6° at culmination. The **Sunlit** column
    gives the sunlit share of each pass (☀: the sky is still bright); hover for the Sun's
    elevation.
  - **Mag** and **Size:** brightest predicted visual magnitude while sunlit, and the largest
    angular size (largest dimension over the closest range). From Mike McCants'
    `quicksat.mag` (downloaded monthly by the gateway) plus `config/satellites.yaml`; values
    marked ≈ are estimated from the radar cross-section; see `svc/src/maxmount_svc/satcat.py`
    for the model. Many recent objects (CSS, Starlink) have no data until added to
    `config/satellites.yaml`. The **Mag** filter hides passes fainter than the limit, and
    passes without a magnitude. Flares and tumbling are not predicted.
  - **Size** keeps passes whose largest angular size (largest dimension over the closest
    range) is at least 5, 10, 20 or 40″, labelled in pixels of the active imaging profile.
    Passes without a size are hidden.
  - **Max el ≥** hides low passes. Changing a selector searches again; after editing Watch,
    press Enter or **Refresh**. An empty list says why.
  - Click a pass (or select it and press Enter) to preview it; click it again or press
    **Clear** to go back to the live target.
  - **Track** names the pass by its rise time, so the right pass is tracked even after
    earlier ones in the list have gone by. Once accepted, **Open the Track screen →** appears.
  - **Track** is refused while chrony's clock error bound is above `time.max_clock_error_us`
    (10 µs needs GPS PPS). A warning above the table then shows the bound and what it means
    along the track, with a **Track anyway** box that sends `allow_clock_error`.
- **Conjunctions (SOCRATES)** tab: CelesTrak SOCRATES Plus close approaches (active
  satellites against the whole catalogue, 7 days ahead, within 5 km) that the site can see:
  the event above the horizon mask at the time of closest approach (TCA).
  - **Next**, **Miss distance ≤**, **Lighting** (at TCA) and **Mag** (either object) filter
    the list. Co-orbiting pairs (relative speed < 0.1 km/s: formation flyers, docked or
    co-located satellites) are hidden unless ticked.
  - **Sep ≤** is the most the two can appear apart at TCA (miss distance over range).
  - Click one to fetch both objects' element sets from SOCRATES: the map and sky show the
    tracked object's pass, the other object's path (thin) and the TCA (✕); the details card
    gives the smallest separation as seen from the site and when, brightness, the maximum
    collision probability and the age of the elements.
  - **Track** follows the object with an element set in the CelesTrak `active` group
    (usually the active payload) through the pass that contains TCA.
  - The gateway downloads the SOCRATES CSV (~20 MB) at most once per SOCRATES run (8 h).
- **Aircraft (ADS-B)** tab: aircraft from a local 1090 MHz receiver (readsb or dump1090
  `aircraft.json`, `adsb.source` in the system file; nothing comes from the internet),
  refreshed every 2 s.
  - **Within** (horizontal range) and **Show** (above the mask now, up now or within 15 min,
    any elevation) filter the list. Columns: altitude (* = pressure altitude), range,
    elevation/azimuth and angular rate now, the closest approach and highest elevation on its
    current straight-line track, and the position's age.
  - The map (centred on the site, with 10–100 km rings) and sky show every aircraft; clicking
    one adds its trail and the next 10 minutes if it flies straight, and a details card.
  - **Track** asks `mount-svc` to follow it (`track_aircraft`): planned along the current
    extrapolation, then updated with every new position; the mount holds if positions stop
    for longer than `adsb.max_age_s`.
  - Without a receiver, `mount-svc --system … adsb-sim` writes simulated traffic to
    `adsb.source`.
- **Pass details:** AOS, culmination and LOS times and directions, duration, lighting, the
  chosen plan and its peak rates, or why no plan fits.

## The Track screen

- **Left column:**
  - sky dome (top left; north up, east left; horizon mask, keyhole, planned track, target,
    mount, Sun; with an aircraft as the target, the aircraft up now and the tracked one's next
    10 minutes if it flies straight);
  - mount position (az/el, RA/Dec and LST computed by the gateway, UTC);
  - drive and trip indicators;
  - **STOP:** quick stop sent straight to `mount-rt`, then the target is cleared;
  - **Hold** and **Park**;
  - target card and the **Choose target…** dialog (RA/Dec or az/el).
- **Centre:**
  - widefield finder panel (`mount-svc widefield`, a GigE camera with its own lens): live view,
    exposure, gain, format, Capture frame (FITS on the Pi), and **Solve**. Solve plate-solves
    the next frame and shows where it points (RA/Dec, az/el), the mount's pointing error there
    (solved minus where the mount believed it pointed), roll, pixel scale, and stars matched.
    The head shows the field of view;
  - C8 camera panel: the camera on the C8, which the active imaging profile names
    (`camera_service`), so switching the header's Imaging profile switches the panel:
  - Camera images (D500, ZWO, widefield): click to zoom 3× on the point clicked (to focus);
    while zoomed, drag (mouse, touchpad click-drag, touch) or two-finger scroll pans, and a
    click without a drag zooms back out. While ZWO ROI tracking runs, a click picks the target
    instead.
  - D500 (`dslr`, served by `mount-svc dslr`): live view, ISO, shutter speed or a bulb time, image
    quality, where to save (camera card, Pi, or both), auto-stretch, Capture (Abort during a
    bulb exposure), and the last capture with its histogram, median, 99th percentile,
    saturated fraction and file names. In the red theme camera images are shown in red only;
  - ZWO (`zwo`, served by `mount-svc zwo`): video with the camera's frame rate, dropped
    frames and sensor temperature; exposure, gain and offset (type a value, Enter), format
    (RAW8, RAW16, RGB24), binning, a centred ROI, USB bandwidth, auto-stretch; Capture frame
    saves the next frame at full bit depth as FITS on the Pi; Record SER records the video
    stream to a SER file on the Pi for a set time or number of frames (0 = until Stop),
    showing elapsed time, frames, size, the RAM buffer's fill, frames dropped because the disk
    fell behind, and free disk space (format, bin and ROI are fixed while recording); Track
    ROI moves the ROI across the sensor to keep the target centred (it locks onto the
    brightest object; while tracking, click the image to pick another), with a circle on the
    target, a cross at the ROI centre, a small sensor map showing where the ROI is, and the
    target's offset, SNR and speed; Center ROI puts the ROI back in the middle;
    histogram and statistics as for the D500;
  - corrections bar: along-track timing, perpendicular, az/el nudge, all applied live through
    `mount-svc` offsets (the steps add to the current offsets, so they work alongside the
    camera loop); Open loop / Close loop switches the camera loop (needs Track ROI in the ZWO
    panel), with an OPEN / CLOSING / CLOSED indicator, the separation it measures, its state
    and what it corrects; Calibrate measures the camera's orientation and scale (two small
    az/el moves while the target is locked), Reset forgets it;
  - centroid stripchart: the camera's ROI-tracking centroid relative to the boresight (the
    sensor centre) over the last minute, cross-elevation and elevation in arcseconds through
    the loop's camera geometry, open or closed loop (the gateway forwards
    `camera/*/centroid` at up to 10 Hz).
  - focus & filters (`optics.js`, below the cameras, from `mount-svc optics`):
    - the wheel's slots (title: kind and focus offset);
    - focuser position and temperature, ±20/100/500-step moves;
    - Autofocus (on the stars, or on the spectrum at a wavelength when the SA200 is in);
    - Auto refocus;
    - the last run's V-curve (points, fit, best) with its summary and the learned steps/°C;
  - spectrum (while a grating is in the beam):
    - the stacked slitless spectrum, relative or in ADU, with Balmer, Na D and O₂ lines marked;
    - frames, S/N, measured dispersion direction and the width across it;
    - Save 10 s (CSV on the Pi; a quick look). The gateway forwards spectra at up to 2 Hz;
    - Integrate (object or standard star, for a set time or until stopped): records every
      frame for reduction, the head showing the running total.
  - spectra & calibration (when the wheel has a grating):
    - the suggested calibration sequence;
    - Darks (the wheel to the opaque slot and back);
    - Suggest standard (A0–A2 dwarfs near the target's airmass, each with Track);
    - the recorded sessions, each with Reduce (with the standard chosen, optionally in time
      bins);
    - the reduced spectrum with its frames, resolution, lines and rms, dark and response, and
      the FITS / CSV names.
- **Right column:**
  - ground track (top right): for a satellite, its track with the visibility circle and night
    side; for an aircraft, a map around the site with its trail and next 10 minutes (from the
    gateway's `aircraft` request every 2 s while the Track screen is open);
  - target telemetry (rates, range, range rate, altitude, TLE age);
  - strip charts with grid lines: following error, and loop wake-up latency.

## The Sky chart screen (`#sky`)

A planetarium view for choosing astrophotography targets (`skychart.js`).

- **Chart:** stereographic projection; drag to pan, wheel or pinch to zoom (0.5°–200° field,
  about the pointer), double-click to zoom in, arrow keys and +/− when the chart has focus,
  Escape clears the selection. **Horizon** (zenith up, the default; grid of altitude and
  azimuth) or **Equatorial** (north up, east left; grid of RA and Dec). Toggles:
  constellations, deep sky, labels, ground (a tint below the horizon, objects still visible; the horizon-mask band and
  its dashed line), the grid, star colours (B−V).
  Stars are shown to mag 5 at the widest field and to mag 8 zoomed in; deep-sky objects use
  type symbols (galaxies as ellipses at their size and position angle, open clusters dashed,
  globulars crossed, nebulae as squares, planetary nebulae ringed). The Sun, the Moon (with
  its phase) and the planets come from the gateway. Overlays: the mount (ring), the active
  imaging profile's field around it (aligned with altitude/azimuth: there is no rotator), the
  widefield finder's field when `hello.widefield.fov_deg` is present, the target (diamond).
- **Find:** stars by name or Bayer/Flamsteed designation (Vega, α Lyr, HIP 91262), deep-sky
  objects by Messier/NGC/IC number or common name (M 31, NGC 7000, Orion Nebula), planets.
- **Selected:** type, constellation, magnitude, size, RA/Dec (J2000; for planets and the
  Moon, topocentric now), altitude/azimuth now, rise/set above the horizon mask and the
  highest point in the next 24 h, and how much of the imaging field it fills (or how many
  frames a mosaic needs). **Go to & track** sends stars and deep-sky objects as RA/Dec (with
  proper motion) and planets and the Moon as `track_body`, which mount-svc follows from the
  ERFA ephemeris.
- **Tonight:** deep-sky objects and planets above an altitude for at least half an hour in
  the coming dark period (Sun below −12°), filtered by type, magnitude and size relative to
  the imaging field; sorted by highest altitude, size, brightness or best time. Click a row to
  select it on the chart.

Gateway requests: `sky_frame` (once a second while the screen is open: the ICRS → east/
north/up rotation, refraction constants and the solar system), `sky_search`, `sky_object`,
`sky_tonight` (`svc/src/maxmount_svc/skyops.py`, astronomy in `skyframe.py`). The rotation is
fitted to ERFA's full transformation and is good to ~20″ (annual aberration is not a
rotation); tracking always uses the full ERFA path. Catalogue data: `gui/vendor/sky`
(`tools/build_skydata.py`; HYG, OpenNGC and d3-celestial, licences in
`gui/vendor/sky/LICENSES.md`).

## The NEOs screen (`#neo`)

Near-Earth objects worth imaging, highest priority first, from four public feeds polled by the
gateway every `neo.poll_s` (10 min):

- **MPC NEO Confirmation Page**: new, unconfirmed NEO candidates.
- **JPL Scout**: the hazard assessment of those candidates from sampled orbits (impact rating
  0–4, possible close-approach distance, rate, position uncertainty).
- **JPL CAD**: close approaches of known objects in the next 30 days.
- **JPL Sentry**: known objects with possible impacts in the next century.

Priorities: **critical**: Scout impact rating 2 or more, Sentry Torino 1 or more; **high**:
Scout rating 1, a close approach within `close_ld` (1 LD), Sentry Palermo −3 or more;
**medium**: within `near_ld` (10 LD), or mostly geocentric Scout orbits (likely artificial);
**low**: the rest. All thresholds are in the system file's `neo:` section.

- **Alert**: an event at `neo.alert_level` (default high) or above that is current (on the
  NEOCP now, a close approach within `alert_days`, or Torino ≥ 1) puts a banner on every
  screen with a short sound. **Show** opens it here; **Acknowledge** dismisses it in this
  browser (a higher priority later alerts again). **Desktop notifications** need the page
  over https or on localhost; the banner and sound work everywhere.
- **Table**: priority, object, kind, when (closest approach, "on NEOCP now", or Sentry's
  impact years), distance in lunar distances, V, rate against the stars, 1σ uncertainty,
  altitude now (NEOCP objects), and why it is listed. *Show* picks the lowest priority listed.
- **Selected**: fetches the ephemeris in the background (JPL Horizons for known objects, a
  few seconds; JPL Scout for NEOCP objects, up to a couple of minutes) and shows it from the
  site: az/el now, range and parallax, motion against the stars and the mount's rate, the
  closest approach to the site, the times above the horizon mask, the uncertainty against
  the widefield finder's field, and for Scout the share of sampled orbits that hit the Earth.
  The sky dome draws the path. **Go to & track** tracks it (`track_ephem`): mount-svc
  interpolates the geocentric ephemeris and applies the parallax, up to a degree or more for
  objects within a few Earth radii.
- **Privacy**: only the global lists and designation lookups go out; ephemerides are
  geocentric and the site's position never leaves the Pi.
- A NEOCP object's ephemeris follows one of Scout's sampled orbits (the one nearest the median
  position); with a large uncertainty, image a mosaic or use the widefield finder.

### Acquire (ZWO)

Plans and takes a series of the selected object with the ZWO on the C8, then measures it
(gateway `acquire.py`).

- **Plan** (shown as soon as the ephemeris is in, refreshed each minute): the exposure keeps
  the star trails within `acquire.star_trail_max_arcsec` (12″) while the mount tracks the
  object, between 0.5 and 30 s; the frame count reaches the combined S/N target (15) under a
  simple model (zero point `zp_mag`, sky `sky_mag_arcsec2`, seeing, read noise) and makes the
  object move at least four seeing discs over the series; at most 150 frames or 30 min, and
  only while it stays above the horizon mask. V comes from the feed, else from H and the
  geometry. Warnings say when it is too faint, too slow or sets too soon.
- **Start acquisition** (after a confirmation): track the object; set the ZWO to RAW16, bin 1,
  full sensor, the planned gain and exposure; settle; take one frame, plate-solve it against
  Gaia and, if the object is more than 45″ off the centre, add az/el offsets to centre it;
  record the series as SER; measure it as below. A progress bar, the current step and a log
  show where it is; **Abort** stops the recording (the mount keeps tracking).
- In the simulator the camera's frames show no real sky, so the measurement uses a synthetic
  series with the recording's exposures and times (the result says so).
- Calibrate the model on the sky: compare the expected S/N with what Measure reports and
  adjust `acquire.zp_mag` and `sky_mag_arcsec2`.

### Measure & report

Below the selected object: turn a series of frames into a checked tracklet and an ADES report
for the Minor Planet Center (gateway `neomeasure.py`, `astrometry.py`, `identify.py`).

1. **Frames**: take 8–20 frames while tracking the object (camera **Capture**, FITS) or record
   a series (**Record SER**). Pick the camera and the time window; **Find frames** lists what
   is on the Pi. In the simulator, **Synthesize a series** writes frames with the real Gaia
   stars around the object and the object at its magnitude, to try the step.
2. **Measure**: every frame is plate-solved against Gaia DR3 (VizieR, cached; trailed stars are
   re-centroided along their trail), reprojected onto one grid, and the median (the static
   sky) is subtracted. The residuals are stacked along trial motions around the predicted
   rate and direction; the strongest peak within 3σ of the prediction is the object. The
   series is then measured in up to five groups: UTC mid-time, RA/Dec (topocentric
   astrometric ICRS, Gaia-based), 1σ uncertainties and a G magnitude.
3. **Checks** (✔ / ⚠ / ✖): detected, motion as predicted, straight line, near the
   prediction, not a Gaia source, known asteroids (JPL `sb_ident`, geocentric), not an active
   satellite (CelesTrak), and the orbit: O−C against Horizons for known objects, or against
   each of Scout's sampled orbits for NEOCP objects. The verdict is *consistent* only with no
   ✖ and at most one ⚠.
4. **Report**: the ADES PSV text (Gaia3 catalogue, G band), downloadable and saved in
   `<data_dir>/reports/` with a JSON record of the measurement. Fill in the `reporting:`
   section of the system file (MPC code, names); validate the file with the MPC's ADES
   tools and submit it yourself.

Timing: mid-exposure = FITS `DATE-OBS` + half the exposure (SER: frame time stamp − half the
exposure) − `reporting.latency_ms`. Measure the camera's latency before reporting fast
movers. Rolling-shutter row timing is not corrected yet (under 0.1″ below ~100″/min).

## The Pointing model screen (`#pointing`)

A pointing run in mount-svc (svc/README.md, "Pointing model"), through the gateway's
`pointing` op, polled once a second while the screen is open:

- **Pointing run:** model (Site refit: IA, IE, AN and AW; Full model: every term), number of
  points (10 or 40 by default), Both sides (full model: some points past the zenith), Start
  run / Abort, and Apply / Discard once a fit is ready. The widefield camera service must be
  running.
- **Pointing errors:** a sky plot (north up, east left) of the points: pending (ring), in
  progress, solved, failed (red), outlier (orange); squares are past the zenith. Arrows show
  where the camera really pointed relative to where the mount believed, before the fit (the
  model in use during the run) or after it, with a scale bar.
- **Model:** each term's active value, this run's value and its 1σ (or "kept" in a site
  refit), RMS before → after, fit notes (terms dropped as not significant or not constrained,
  outliers), the active model's version and file, and the history of applied models.
- **Points:** az/el, side, state, stars matched, error before and residual after, and why a
  point failed.
- **Boresights:** where new targets land (Model / Widefield / C8) and Measure. Measure needs the
  mount tracking a star that is in the C8 camera's field. It averages the C8 centroid while a
  widefield frame is plate-solved. Apply / Discard handle the result.
  - **Table:** model → widefield, widefield → C8 and model → C8, active and measured, with the
    date of each. Model → widefield is marked stale after a new pointing run.
  - **Measurement details:** the target, az/el, side, centroid count and scatter, and whether
    the C8 geometry was calibrated.

## The Drives screen (`#drives`)

For commissioning and maintenance.

- **Bus panel:**
  - EtherCAT backend, interface and cycle;
  - loop cycles, overruns, lost frames, working-counter errors;
  - inputs-fresh, any-enabled, trip and fault indicators;
  - wake-up latency chart;
  - **STOP**, **Fault reset** (all drives, also clears a following-error trip) and **Disable all**.
- **One card per axis in the system file:**
  - CiA 402 state ladder, decoded statusword (0x6041);
  - position in the axis frame (raw counts until `counts_per_rev` is set) against the soft limits;
  - controller flags, limit and home inputs (0x60FD);
  - following-error chart;
  - **Fault:** the error code (0x603F, read by SDO when the drive faults) and the drive's vendor
    error register, decoded bit by bit (Technosoft MER, object 0x2000; the descriptor's
    `diagnostics.error_register`). The last fault stays shown after a reset;
  - configuration from the system file;
  - **Enable / Disable** (straight to `mount-rt`);
  - **Jog:** relative step or absolute **Move to**, at a chosen speed, in the axis frame, through
    `mount-svc` (it owns the trajectory stream). The axis is enabled if needed and holds
    afterwards. Refused while a target is active, outside the soft limits, or while the previous
    jog is moving. On hardware, motion must be armed first (a checkbox that clears on a fault
    or trip).
- **Frequency response** (system identification; the axis must be enabled):
  - **How it measures:** the mount holds while `mount-rt` adds a periodic multisine to one
    axis's position command; the drive's own loops stay in charge. Responses are averaged over
    whole periods and taken relative to the excitation, so they are valid with the loop closed.
  - **Presets:**
    - *Full band (shaped)*: 1–450 Hz, amplitude flat below the corner and falling as 1/f² above
      it, so the drive's acceleration feedforward does not ask for more torque than it has. Gives
      the inertia and the low modes.
    - *High band (flat)*: 100–450 Hz at about 1.5″, for structural modes.
    - *High band, notches off*: 100–480 Hz at 0.75″, with the drive's notches bypassed and its
      gains scaled ×0.5 for the measurement, then restored. This shows the modes the notches
      hide (to re-centre them after a payload change). **Notches off** works with any preset.
      It needs the drive descriptor's memory map to be verified (`hardware/commissioning.md`).
  - **Read drive filters:** the BiQuads (type, frequency, Q) and the gains KPP/KIP/KPS/KIS as the
    drive's memory holds them, read only. After an interrupted notches-off measurement it offers
    **Restore filters**.
  - **Plant plot:** torque → position for each encoder, as |G|·ω²·J, which is 0 dB for a rigid
    body. Peaks are resonances; dips are antiresonances. Poorly measured points are drawn faint:
    those that scatter between periods, those where the drive's torque drops out (its own notch
    filters, listed as *torque dropouts*), and those below an undithered encoder's resolution.
  - **Closed-loop plot:** commanded → actual position, with its −3 dB bandwidth and peaking.
    It includes the drive's feedforward, so it is not the feedback loop gain.
  - **Results:** the inertia, a table of modes, and suggested notches as BiQuad coefficients in
    the iPOS layout (A1, A2, B0, B1, B2 as the drive stores them). Nothing is written to the
    drive except, with *notches off*, for the length of the measurement.
  - **Warnings:** a torque that sits at its peak means the drive was limiting; lower the
    amplitude or the corner.
  - **Storage:** each result is saved in `~/.local/state/maxmount/ident/` and can be reloaded
    from **Earlier**.
  - **Controller design** (from the result shown, plus optionally a second measurement, e.g. a
    high-band pass), with targets for phase margin, gain margin and peak sensitivity:
    - the fitted plant model: inertia, delay, modes with their participations, and fit error;
    - a model check: the predicted closed loop with the current controller against the measured
      one; above 2 dB rms, treat the design with care;
    - current against proposed: crossover, margins, peak sensitivity, bandwidth, the torque
      disturbance response at 1 Hz, and the torque noise from encoder quantization;
    - gains in load-side units, and filters as iPOS BiQuads;
    - plots: loop gain, disturbance response, and the model check.

    In the simulator, **Try in simulator** loads the design into the simulated drive; measure
    again to compare with the prediction. Nothing is written to a real drive.
- **Event log:** state changes, faults and trips seen by this browser.

## Implementation

Dropdowns use `Select` (`lib/ui.js`), which builds its options once: the GUI re-renders about
ten times a second, and rebuilding the options each time closed or reset an open dropdown.


- **No build step:** plain ES modules plus [Preact](https://preactjs.com) and
  [htm](https://github.com/developit/htm). The pinned standalone bundle,
  `vendor/preact-htm-standalone.module.js` from htm 3.1.1, is kept in the repo with its licenses
  (htm: Apache-2.0, Preact: MIT). It works offline in the field.
- **htm does not know HTML void elements:** write `<input ... />`, `<br />`. An unclosed
  `<input>` swallows the following elements, and leftover closing tags appear as stray text.
- **Coastlines:** Natural Earth 1:110m land (public domain), `vendor/ne_110m_land.json`.
  The aircraft map draws Natural Earth 1:10m land and minor islands around the site instead,
  when the Pi has it: `svc/.venv/bin/python tools/coast_local.py --system <system.yaml>` builds
  `~/.cache/maxmount/coast-local.json` (a box about 1000 km across; not in git, since it gives
  away the site) and the gateway serves it at `/coast-local.json` (204 until it exists).
- **FITS viewer:** JS9 3.9 (SAO, MIT licence, `vendor/js9/LICENSE-js9.txt`): only the runtime
  files (`js9support`, `js9`, `js9plugins` minified, `astroemw` WebAssembly, the worker, CSS,
  toolbar images, dialog params, fonts), about 4 MB. Used by `js9.html` alone, so its globals stay
  out of the main GUI.
- **Theming:** all colours are CSS variables (`styles.css`), and the canvas drawings read them,
  so the Dark/Red switch covers charts and maps too.
- **Smoke test:** `svc/tests/test_gui_smoke.py` drives the whole simulated stack in headless
  Chromium (Track screen, and a jog on the Drives screen) and fails on any JavaScript error. It needs `pip install playwright` and
  `playwright install chromium`; otherwise it is skipped.

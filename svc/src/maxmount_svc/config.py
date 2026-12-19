# SPDX-License-Identifier: GPL-3.0-or-later
"""mount-svc settings from the shared system file (config/systems/<name>/system.yaml).

mount-svc reads the sections it needs: site, tracking, axes (names and limits), zenoh and
time. mount-rt reads site and tracking.sun_min_sep_deg only for its Sun keep-out (sun_keepout).
"""
from __future__ import annotations

import math
from dataclasses import MISSING, dataclass, field
from pathlib import Path

import yaml

DEG = math.pi / 180.0


@dataclass
class Site:
    latitude_deg: float
    longitude_deg: float  # east positive
    height_m: float = 0.0
    pressure_hpa: float = 1013.25  # 0 disables refraction
    temperature_c: float = 10.0
    humidity: float = 0.5  # 0..1
    wavelength_um: float = 0.55
    dut1_s: float = 0.0  # UT1 - UTC; "auto" in the system file reads IERS Bulletin A
    dut1_source: str = "system file"
    position_source: str = "system file"


@dataclass
class AxisLimits:
    min_rad: float
    max_rad: float
    max_vel: float  # rad/s
    max_acc: float  # rad/s^2


@dataclass
class Tracking:
    horizon_min_el_deg: float = 10.0
    sun_min_sep_deg: float = 30.0
    slew_vel_deg_s: float = 5.0
    slew_acc_deg_s2: float = 5.0
    rate_margin: float = 0.9  # plans may use this fraction of the axis velocity/acceleration
    over_the_top_tolerance_deg: float = 1.0  # max pointing error accepted in over-the-top mode
    point_rate_hz: float = 20.0
    lookahead_s: float = 5.0


@dataclass
class ZenohSettings:
    site: str = "default"
    mode: str = "peer"
    connect: list[str] = field(default_factory=list)
    listen: list[str] = field(default_factory=list)
    multicast_scouting: bool = True


@dataclass
class DslrSettings:
    backend: str = "gphoto2"          # gphoto2 | sim
    data_dir: str = "~/maxmount-data"  # captures go to <data_dir>/dslr/<date>/
    liveview_fps: float = 8.0
    save_to: str = "card"             # card | pi | both (the GUI can change it)


@dataclass
class ZwoSettings:
    backend: str = "sdk"              # sdk | sim
    camera: str = ""                  # which ZWO camera (part of its name, e.g. "ASI533MM"); "" = the only one (not the widefield's)
    sdk_lib: str = "/usr/local/lib/libASICamera2.so"  # ZWO's ASI SDK library (from ZWO's developer page)
    data_dir: str = "~/maxmount-data"  # frames go to <data_dir>/zwo/<date>/
    liveview_fps: float = 8.0         # preview frames to the GUI (the camera streams faster)
    record_buffer_mb: float = 512.0   # SER recording: frames queued in RAM while the card catches up
    record_min_free_mb: float = 2048.0  # SER recording stops when the disk has less free space than this
    roi_latency_frames: float = 2.0   # ROI tracking: frames still read at the old position after a move
    dark_gains: list = field(default_factory=lambda: [0, 100])  # dark sweeps: SDK gains (0.1 dB; the IMX533's HCG starts at 100)
    # Simulator only: the "true" errors the camera loop has to find (the sim draws the target
    # where it really is relative to where the mount points) and how the sensor really sits.
    sim_time_error_s: float = 0.12        # satellites: along-track (TLE) error
    sim_cross_track_arcsec: float = 25.0  # satellites: cross-track error
    sim_az_error_arcsec: float = 40.0     # every target: pointing error (on the sky)
    sim_el_error_arcsec: float = -25.0
    sim_rotation_deg: float = 20.0        # sensor +x from +azimuth (see closedloop.CameraGeometry)
    sim_flip: float = 0.0                 # 1 = mirrored
    sim_arcsec_per_px: float = 0.38       # ASI224MC (3.75 um) at 2032 mm
    # The C8's true pointing (terms as in pointing.py, arcsec): the encoder angles through this
    # model give where its centre really points, e.g. the widefield's sim_model plus the C8's
    # own offset in CA and IE (boresight.py measures it). Then sim_az/el_error are not used.
    # None: the centre is the raw encoder direction plus sim_az/el_error.
    sim_model: dict | None = None
    sim_camera: str = "ASI224MC"          # the simulated camera: ASI224MC (colour) | ASI533MM (mono, 3008 x 3008)
    sim_f_ratio: float = 6.3              # the simulated optics: defocus blur = focal-plane offset / f-ratio


@dataclass
class FocuserSettings:
    """The C8's focuser (`mount-svc optics`, focuser.py; system file optics.focuser): a ZWO EAF
    on the C8's own focus knob (it moves the primary mirror) or a simulator."""
    backend: str = "eaf"              # eaf | sim | none
    sdk_lib: str = "/usr/local/lib/libEAFFocuser.so"  # ZWO's EAF SDK library
    camera: str = "zwo"               # the camera autofocus measures with
    backlash: int = 120               # steps the knob turns before the mirror follows a reversal (measure it)
    approach: str = "out"             # out (+steps) | in: every move finishes in this direction
    af_points: int = 9                # autofocus: positions measured
    af_step: int = 100                # steps between them
    af_frames: int = 2                # frames per position (median)
    af_settle_s: float = 0.3
    # Automatic refocus (off until switched on): only while the mount tracks, not during a
    # satellite pass and not while the camera records.
    auto: bool = False
    refocus_temp_c: float = 1.5
    refocus_minutes: float = 60.0
    refocus_el_deg: float = 25.0      # an elevation change since the last run (mirror flop)
    temp_compensation: bool = True    # between runs, move by the learned steps/degC
    # Collimation check at the end of a stars autofocus run: defocused star donuts on both
    # sides of focus (focusmetric.collimation). The focuser steps come from the V-curve.
    af_collimation: bool = True
    collim_radius_px: float = 20.0    # donut radius aimed for (sensor px)
    collim_frames: int = 4            # frames averaged at each side
    # Simulator: a C8 focus knob with the mirror's backlash, the focus point moving with
    # temperature, and the image shifting as the mirror moves.
    sim_best: int = 30000             # best focus at sim_temp0_c with slot 0
    sim_temp0_c: float = 10.0
    sim_temp_slope: float = -60.0     # best-focus steps per degC
    sim_um_per_step: float = 0.5      # focal-plane movement per step
    sim_backlash: int = 140
    sim_speed: float = 2000.0         # steps/s
    sim_max_step: int = 60000
    sim_temp_rate_c_h: float = -1.0   # the night cools
    # The simulated optics' collimation: the secondary's shadow off centre by this fraction of
    # a donut's radius, plus the corrector's field coma (per half sensor width, radial), a
    # sensor tilt (focal-plane offset at the right and bottom edges, um) and the obstruction.
    sim_collim_x: float = 0.0
    sim_collim_y: float = 0.0
    sim_field_coma: float = 0.03
    sim_tilt_x_um: float = 0.0
    sim_tilt_y_um: float = 0.0
    sim_obstruction: float = 0.36


@dataclass
class FilterWheelSettings:
    """The filter wheel (`mount-svc optics`, filterwheel.py; system file optics.filter_wheel).
    slots: [{name, kind: filter|grating|polarizer|dark|empty, focus_offset (steps), grating:
    {lines_per_mm, distance_mm, angle_deg, wl_min_nm, wl_max_nm, focus_nm, home_px: [x, y]},
    polarizer_deg}]."""
    backend: str = "efw"              # efw | sim | manual (no motor: the operator says which filter is in)
    sdk_lib: str = "/usr/local/lib/libEFWFilter.so"  # ZWO's EFW SDK library
    camera: str = "zwo"               # the camera behind the wheel
    slots: list = field(default_factory=list)
    sim_s_per_slot: float = 0.4


@dataclass
class SpectraSettings:
    """Reduced spectra for ARAS and AAVSO AVSpec (specreduce.py; system file spectra:). The
    FITS files carry these; nothing is uploaded: check a spectrum, then submit it yourself."""
    observer: str = ""              # name, as the database knows you
    obscode: str = ""               # AAVSO observer code: with it an AVSpec file is written too (OBSERVER = obscode)
    avspec_equipment: str = ""      # AVSpec: the equipment package's nickname in your AAVSO profile (AAV_INST)
    site_name: str = ""             # BSS_SITE (and AVSpec's site: use the site nickname in your AAVSO profile)
    instrument: str = ""            # BSS_INST; empty: built from the grating, telescope and camera
    telescope: str = "C8 + Corrector IV"  # TELESCOP, and the start of BSS_INST
    include_site: bool = True       # BSS_LAT / BSS_LONG / BSS_ELEV in the FITS header (ARAS and BeSS ask for them)
    vsx_lookup: bool = True         # name integrations and OBJNAME as VSX does (VizieR's copy; only the name or position is sent)
    normalize_nm: float = 550.0     # relative flux 1 here
    clip_sigma: float = 5.0         # cosmic rays: per-pixel clipping across the frames
    min_zero_flux: float = 0.5      # frames whose zero order is fainter than this x the median are dropped (cloud)
    max_jump_px: float = 3.0        # ... or that moved this far from their neighbours
    half_width_px: float = 6.0      # extraction across the spectrum, each side


@dataclass
class OpticsSettings:
    focuser: FocuserSettings = field(default_factory=FocuserSettings)
    filter_wheel: FilterWheelSettings = field(default_factory=FilterWheelSettings)
    id: str = "c8"                    # focuser/<id>, filterwheel/<id>


def _optics(d: dict) -> OpticsSettings:
    d = d or {}
    fo = _typed(FocuserSettings, d.get("focuser") or {}, "optics.focuser")
    fw = d.get("filter_wheel") or {}
    slots = fw.get("slots") or []
    if not isinstance(slots, list):
        raise ConfigError("optics.filter_wheel.slots must be a list")
    for i, sl in enumerate(slots):
        if not isinstance(sl, dict) or not sl.get("name"):
            raise ConfigError(f"optics.filter_wheel.slots[{i}]: needs a name")
        kind = sl.get("kind", "filter")
        if kind not in ("filter", "grating", "polarizer", "dark", "empty"):
            raise ConfigError(f"optics.filter_wheel.slots[{i}].kind: '{kind}'")
        if kind == "grating" and not (sl.get("grating") or {}).get("lines_per_mm"):
            raise ConfigError(f"optics.filter_wheel.slots[{i}]: a grating needs grating.lines_per_mm and distance_mm")
    fws = _typed(FilterWheelSettings, {k: v for k, v in fw.items() if k != "slots"}, "optics.filter_wheel")
    fws.slots = [dict(sl) for sl in slots]
    return OpticsSettings(fo, fws, str(d.get("id") or "c8"))


def _default_sim_model() -> dict:
    # The simulated mount's "true" pointing errors as the widefield sees them (arcsec, terms as
    # in pointing.py): a pointing run should find these.
    return {"IA": 420.0, "IE": -300.0, "CA": 150.0, "NPAE": 40.0, "AN": 90.0, "AW": -60.0, "TF": 30.0}


@dataclass
class WidefieldSettings:
    """The widefield (finder) GigE camera, `mount-svc widefield` (system file cameras.widefield).
    Defaults: Allied Vision Prosilica GS1380 (Sony ICX285 CCD, mono, global shutter, 1360 x 1024,
    6.45 um) behind a 35 mm lens: 14.3 x 10.8 deg, 38"/px."""
    backend: str = "aravis"           # aravis (GigE) | zwo (USB, the ASI SDK of cameras.zwo.sdk_lib) | sim
    camera: str = ""                  # aravis: device id or address (arv-tool-0.8 lists them), "" = the first found;
                                      # zwo: part of the camera's name (e.g. "ASI462MC"), "" = the only one (not cameras.zwo's)
    data_dir: str = "~/maxmount-data"  # frames go to <data_dir>/widefield/<date>/, solves to .../widefield/solves.jsonl
    liveview_fps: float = 2.0
    pixel_um: float = 6.45
    width: int = 1360
    height: int = 1024
    focal_mm: float = 35.0            # nominal; the solver accepts +-12 %; replace with the solved value
    distortion_k1: float = 0.0        # the lens' radial distortion at the corners (0.01 = 1 %); solves refit it
    latency_ms: float = 0.0           # frame arrival after the end of the exposure (readout + transfer); measure
    exposure_ms: float = 500.0
    gain: float = 10.0                # dB
    packet_size: int = 0              # GigE packet size (0: negotiate; 8192+ with jumbo frames)
    solver: str = "builtin"           # builtin | astap
    astap_path: str = "astap_cli"
    search_radius_deg: float = 5.0    # how far from the mount's position a solve looks
    record_buffer_mb: float = 512.0   # SER recording: frames queued in RAM while the disk catches up
    record_min_free_mb: float = 2048.0  # recording stops when the disk has less free space than this
    # Simulator only: how the camera really sits and the mount's true pointing errors.
    sim_rotation_deg: float = 12.0    # sensor +x from +azimuth towards +elevation
    sim_flip: bool = False
    sim_model: dict = field(default_factory=_default_sim_model)
    sim_cloudy: bool = False          # no stars (solves fail)
    sim_hot_pixels: bool = False      # simulator: hot pixels in sky frames too (darks always have them)
    sim_vignetting: float = 0.0       # simulator: light lost at the corners (0.3: corners at 70 %), and 1 % pixel response
    sim_twilight: bool = False        # simulator: the sky as bright as twilight makes it (Sun above -18 deg)
    legacy_gvsp: bool = False         # read the stream here (gvsp.py): old firmware Aravis rejects (GS1380 1.42); also switched on by itself
    legacy_stream_rate: float = 115e6  # ... the camera's stream rate then, bytes/s (the GS1380's throttle corrupts frames: keep it at full)
    sim_distortion_k1: float = 0.0    # the simulated lens' radial distortion (platesolve's convention)
    usb_bandwidth: int = 40           # zwo: the camera's share of USB 3 (%, the SDK's BandWidth), leaving room for the main camera
    offset: int = -1                  # zwo: the black level (the SDK's Offset), -1 = the camera's default; high enough that
                                      # the read noise never clips at zero, or no dark is right (darkmodel.py)

    @property
    def arcsec_per_px(self) -> float:
        return RAD_AS * self.pixel_um / (self.focal_mm * 1000)

    @property
    def fov_deg(self) -> tuple[float, float]:
        f = self.focal_mm * 1000
        return (2 * math.degrees(math.atan(self.width * self.pixel_um / 2 / f)),
                2 * math.degrees(math.atan(self.height * self.pixel_um / 2 / f)))


@dataclass
class PointingRunSettings:
    """Pointing model runs in mount-svc (system file `pointing_run:`)."""
    camera: str = "widefield"
    settle_s: float = 2.0             # after the mount reaches a point, before the exposure
    min_el_deg: float = 0.0           # 0: the horizon mask + 5 deg
    max_el_deg: float = 80.0          # the zenith keyhole stays out
    solve_timeout_s: float = 60.0
    sun_min_sep_deg: float = 0.0      # 0: tracking.sun_min_sep_deg
    moon_min_sep_deg: float = 15.0


@dataclass
class ClosedLoopSettings:
    """mount-svc's camera loop (system file `closed_loop:`): centroids from camera/<camera>/
    centroid become tracking corrections. The geometry here is the starting guess; a
    calibration in the GUI measures and remembers the real one."""
    camera: str = "zwo"
    rotation_deg: float = 0.0     # sensor +x from the +azimuth direction, towards +elevation
    flip: bool = False
    arcsec_per_px: float = 0.0    # 0 = from the imaging profile used by this camera
    gain: float = 0.5
    settle_s: float = 0.6
    avg_s: float = 0.25
    min_snr: float = 8.0
    max_step_arcsec: float = 120.0
    max_total_arcsec: float = 600.0
    max_step_px: float = 20.0
    calibrate_step_arcsec: float = 0.0  # 0 = max_step_px on the sensor


@dataclass
class AdsbSettings:
    # readsb/dump1090 aircraft.json: a path, or an http(s) URL on the local network
    # (e.g. tar1090's http://host/tar1090/data/aircraft.json).
    source: str = "/run/readsb/aircraft.json"
    max_age_s: float = 10.0     # hold the mount if a tracked aircraft's position is older
    max_track_s: float = 600.0  # longest aircraft track before re-planning is needed


@dataclass
class SocratesSettings:
    """CelesTrak SOCRATES conjunction alerts (gateway, socrates.py; system file socrates:).
    Every check_min the gateway reloads SOCRATES (downloaded again only once it is older than
    a SOCRATES run, 8 h: the ~20 MB file, at most three times a day) and alerts on
    conjunctions within alert_hours that pass within alert_max_range_m, with the event above
    the horizon mask, sunlit, and the Sun at alert_sun_max_deg or lower at the site (visible at
    night). Co-orbiting pairs (formation flyers, docked) are left out."""
    alert: bool = True
    alert_max_range_m: float = 20.0
    alert_hours: float = 168.0          # SOCRATES looks 7 days ahead
    alert_sun_max_deg: float = -6.0     # civil twilight and darker
    check_min: float = 60.0


@dataclass
class TransientSettings:
    """Transient alerts (gateway, transients.py; system file transients:): very bright
    supernovae (the Rochester active list, every sn_poll_min) and neutron-star mergers from
    GraceDB (every gw_poll_min), when up in tonight's dark hours above the horizon mask."""
    enabled: bool = True
    sn_poll_min: float = 180.0
    sn_max_mag: float = 12.5          # supernovae at this magnitude or brighter
    sn_recent_days: float = 10.0      # ... last reported within this many days
    gw_poll_min: float = 2.0
    gw_days: float = 3.0              # mergers this recent
    gw_max_far_hz: float = 3.9e-7     # significant: false-alarm rate at most once a month
    gw_min_ns_prob: float = 0.5       # P(BNS) + P(NSBH)
    gw_max_dist_mpc: float = 200.0    # a kilonova at 200 Mpc peaks near 20.5 mag
    gw_min_visible: float = 0.1       # sky-map probability above the mask at the best dark moment


@dataclass
class NotifySettings:
    """Push notifications through ntfy (gateway, notify.py; system file notify:). The topic is
    a secret and stays out of the system file: the MM_NTFY_TOPIC environment variable or the
    file topic_file (one line). Sent: NEO alerts at neo_level or above that are visible from the
    site, transient alerts, and (if conjunctions) SOCRATES conjunction alerts. The message holds
    the object, the alert's reasons and times, never the site."""
    enabled: bool = True
    server: str = "https://ntfy.sh"
    topic_file: str = "~/.config/maxmount/ntfy-topic"
    token_file: str = "~/.config/maxmount/ntfy-token"   # optional: access token (self-hosted, reserved topics)
    neo_level: str = "impact"         # impact | critical | high
    transients: bool = True
    conjunctions: bool = False


@dataclass
class NeoSettings:
    """Near-Earth object alerts (gateway, neo.py): the MPC NEO Confirmation Page, JPL Scout
    (hazard assessment of NEOCP objects), JPL close approaches (CAD) and JPL Sentry (impact
    monitoring), polled every poll_s. Only global lists and designation queries go out: the
    site never leaves the Pi (ephemerides are geocentric; parallax is applied locally)."""
    enabled: bool = True
    poll_s: float = 600.0
    alert_level: str = "high"      # GUI alert for events at this priority or above: impact | critical | high | medium
    close_ld: float = 1.0          # a close approach within this (lunar distances) is high priority
    near_ld: float = 10.0          # ... within this, medium
    cad_days: float = 30.0         # close approaches listed this far ahead
    alert_days: float = 7.0        # close approaches alert when at most this far ahead
    sentry_ps_min: float = -6.0    # Sentry objects listed from this Palermo scale value up
    sentry_ps_high: float = -3.0   # ... high priority from this value up (Torino >= 1: critical)
    impact_prob: float = 0.5       # "impact": this fraction of Scout's sampled orbits hit the Earth or
                                   # the Moon, a Sentry impact probability >= 0.99 or Torino >= 8, or a
                                   # JPL lunar close approach nominally inside the Moon
    moon_possible_prob: float = 0.01  # ... "critical" (possible lunar impact) from this fraction up
    impact_check_ld: float = 1.5   # Scout objects passing within this (or rated >= 1) get their
                                   # sampled orbits checked against the Earth and the Moon


@dataclass
class TransitSettings:
    """Exoplanet transits (Transits screen, transits.py): candidates and known planets from
    ExoFOP (TESS TOIs), ExoClock and the NASA Exoplanet Archive, refreshed every poll_s; tonight's
    transits from the site with an S/N estimate for the C8 + ASI533MM (zp from acquire). Only
    the public lists are fetched: the site never leaves the Pi."""
    enabled: bool = True
    poll_s: float = 86400.0
    min_el_deg: float = 30.0           # the whole window above this
    sun_max_deg: float = -12.0         # ... with the Sun below this
    baseline_min_h: float = 1.0        # out-of-transit time on each side: max(this, duration / 2)
    mag_max: float = 14.0              # fainter hosts are not listed
    aperture_in: float = 8.0           # against ExoClock's minimum aperture per planet
    aperture_cm: float = 20.3          # scintillation (Young 1967, with Osborn et al. 2015's x1.5)
    filter_loss_mag: float = 0.75      # the photometric filter (r') against acquire.zp_mag's unfiltered zero point
    defocus_fwhm_arcsec: float = 6.0   # star size when defocused for photometry
    full_well_e: float = 50000.0       # ASI533MM; the brightest star used peaks at half of it
    min_exp_s: float = 10.0
    max_exp_s: float = 120.0
    overhead_s: float = 2.0            # readout and saving per frame
    comparison_factor: float = 1.2     # the comparison ensemble's noise added to the target's
    red_noise_ppt: float = 0.4         # systematics floor on a transit depth (ground-based, alt-az)
    zenith_max_deg: float = 85.0       # windows reaching higher are flagged: field rotation too fast
    read_noise_e: float = 3.5          # ASI533MM at gain 0
    # Field (transitfield.py): Gaia DR3 around the target, comparisons and neighbours.
    field_g_extra: float = 3.0         # field stars to the target's G + this ...
    solve_g_min: float = 15.5          # ... and at least to this (enough stars for the plate solutions)
    comparisons: int = 8
    comp_dg_min: float = -0.6          # comparison G - target G: not much brighter (the target peaks at half the full well)
    comp_dg_max: float = 2.0
    comp_edge_arcsec: float = 60.0     # comparisons stay this far inside the sensor's inscribed circle (field rotation)
    comp_isolation_arcsec: float = 20.0
    neb_radius_arcmin: float = 2.5     # TFOP SG1's nearby-eclipsing-binary search radius
    # Observing a transit (transitrun.py).
    gain: float = 0.0                  # ZWO gain (0.1 dB units): 0 for the full well
    filter: str = "r'"                 # wheel slot name; "" leaves the wheel as it is
    defocus_steps: int = 0             # focuser steps out from best focus (0: stay focused); measure once for defocus_fwhm_arcsec
    autofocus_first: bool = False      # autofocus before defocusing
    focus_temp_c: float = 1.0          # move the focus by the learned slope when the tube has changed this much
    cooler_c: float = -5.0             # cooled camera's set point for the whole series (NaN: leave the cooler)
    lead_min: float = 10.0             # slew, set up and centre this long before the window starts
    center_tol_arcsec: float = 30.0    # the first frame centres the target if further off
    guide_tol_arcsec: float = 3.0      # correct the pointing between frames when the target drifts more
    guide_gain: float = 0.7
    saturation_adu: float = 60000.0    # RAW16 counts: a star peaking above is flagged
    sim_speed: float = 30.0            # simulator: the window replayed this many times faster, with synthetic frames


@dataclass
class ReportingSettings:
    """Measure & report (NEOs screen): the ADES header for MPC reports, and the timing of the
    frames. Nothing is sent anywhere; the reports are files on the Pi to check and submit."""
    mpc_code: str = ""           # observatory code from the MPC ("XXX" in reports until assigned)
    submitter: str = ""          # name, e.g. "J. Doe"
    institution: str = ""
    observers: str = ""          # names, separated by ;
    measurers: str = ""
    aperture_m: float = 0.203
    design: str = "Schmidt-Cassegrain"
    detector: str = "CMO"        # ADES detector/mode code: CMO (CMOS), CCD
    mode: str = "CMO"
    f_ratio: float = 6.3
    comment: str = ""
    latency_ms: float = 0.0      # camera time stamp minus the true exposure end (measure it)
    gaia_g_max: float = 19.0     # Gaia stars down to this G for the plate solutions
    pointing_err_arcsec: float = 600.0  # how far a frame's centre may be from the prediction


@dataclass
class AcquireSettings:
    """Acquire (NEOs screen): plan and take a series of the selected object with the ZWO on
    the C8, then measure it. The exposure model: an object of magnitude zp_mag gives 1 e-/s
    on the C8 + camera (sum over the PSF; colour sensors: summed 2x2); sky in mag/arcsec^2."""
    seeing_arcsec: float = 3.0
    sky_mag_arcsec2: float = 20.0      # suburban; 21.5 at a dark site
    zp_mag: float = 21.3               # C8 f/6.3 + ASI533MM Pro (mono) ~21.3; a colour camera ~20.5
    read_noise_e: float = 0.8
    gain: float = 200.0                # ZWO gain (0.1 dB units): low read noise
    target_snr: float = 15.0           # combined over the series (five positions at S/N 4-6)
    min_exp_s: float = 0.5
    max_exp_s: float = 30.0
    star_trail_max_arcsec: float = 12.0  # tracking the object: the stars trail at most this much
    min_frames: int = 8
    max_frames: int = 150              # what the Pi holds comfortably for the measurement
    min_motion_fwhm: float = 4.0       # the object moves at least this many seeing discs
    max_series_min: float = 30.0
    settle_s: float = 8.0
    slew_timeout_s: float = 240.0
    center: bool = True                # plate-solve a first frame and centre the object
    center_tolerance_arcsec: float = 45.0


RAD_AS = 206264.806


@dataclass
class ImagingProfile:
    """One narrow-field optical configuration (telescope, reducer or Barlow, camera)."""
    key: str
    name: str
    pixel_um: float
    focal_mm: float
    aperture_mm: float = 203.2
    sensor_px: tuple[int, int] | None = None
    camera: str = ""
    note: str = ""
    color: bool = False  # Bayer sensor: each colour is sampled more coarsely than the pixel grid
    camera_service: str = ""  # the camera service of the camera on the C8: dslr (D500) or zwo

    @property
    def arcsec_per_px(self) -> float:
        return RAD_AS * self.pixel_um / (self.focal_mm * 1000)

    @property
    def f_ratio(self) -> float:
        return self.focal_mm / self.aperture_mm

    def nyquist_px_arcsec(self, wavelength_nm: float) -> float:
        """The largest pixel that samples the diffraction limit: lambda / (2 D)."""
        return RAD_AS * wavelength_nm * 1e-9 / (2 * self.aperture_mm * 1e-3)

    def summary(self) -> dict:
        d = {
            "key": self.key, "name": self.name, "camera": self.camera, "note": self.note, "color": self.color,
            "camera_service": self.camera_service,
            "pixel_um": self.pixel_um, "focal_mm": self.focal_mm, "aperture_mm": self.aperture_mm,
            "f_ratio": round(self.f_ratio, 2), "arcsec_per_px": round(self.arcsec_per_px, 4),
            "diffraction_arcsec": round(RAD_AS * 550e-9 / (self.aperture_mm * 1e-3), 3),  # lambda/D at 550 nm
            # Pixel scale over the Nyquist pixel: <= 1 samples the diffraction limit.
            "sampling_550": round(self.arcsec_per_px / self.nyquist_px_arcsec(550), 2),
            "sampling_685": round(self.arcsec_per_px / self.nyquist_px_arcsec(685), 2),
        }
        if self.sensor_px:
            d["fov_arcmin"] = [round(n * self.arcsec_per_px / 60, 1) for n in self.sensor_px]
        return d


@dataclass
class ImagingSettings:
    """Narrow-field imaging profiles (system file `imaging:`); the operator picks the active
    one in the GUI (remembered by the gateway, see gateway.ImagingState)."""
    profiles: dict[str, ImagingProfile] = field(default_factory=lambda: {
        "default": ImagingProfile("default", "C8 + 0.63x corrector + 3.76 um camera", 3.76, 1350.0, sensor_px=(3008, 3008))})
    default: str = "default"


def _imaging(doc: dict) -> ImagingSettings:
    im = doc.get("imaging") or {}
    if not im:
        return ImagingSettings()
    if "narrow_pixel_um" in im:  # the earlier single-camera form
        p = ImagingProfile("default", "narrow field", float(im["narrow_pixel_um"]), float(im.get("narrow_focal_mm", 1350)))
        return ImagingSettings({"default": p}, "default")
    profiles = {}
    for key, v in (im.get("profiles") or {}).items():
        try:
            profiles[str(key)] = ImagingProfile(
                key=str(key), name=str(v.get("name", key)), pixel_um=float(v["pixel_um"]), focal_mm=float(v["focal_mm"]),
                aperture_mm=float(v.get("aperture_mm", 203.2)),
                sensor_px=tuple(int(x) for x in v["sensor_px"]) if v.get("sensor_px") else None,
                camera=str(v.get("camera", "")), note=str(v.get("note", "")), color=bool(v.get("color", False)),
                camera_service=str(v.get("camera_service", "")))
        except (KeyError, TypeError, ValueError) as e:
            raise ConfigError(f"imaging profile '{key}': {e}") from None
    if not profiles:
        raise ConfigError("imaging: no profiles")
    default = str(im.get("default") or next(iter(profiles)))
    if default not in profiles:
        raise ConfigError(f"imaging.default '{default}' is not a profile")
    return ImagingSettings(profiles, default)


@dataclass
class SystemSettings:
    name: str
    backend: str
    site: Site | None
    tracking: Tracking
    az: AxisLimits
    el: AxisLimits
    zenoh: ZenohSettings
    max_clock_error_us: float = 10.0
    pointing_file: Path | None = None
    # Every axis of the system file, for display (Drives screen): name, drive, bus position,
    # scaling, limits in degrees and the drive descriptor's vendor/model/error register.
    axes_info: list[dict] = field(default_factory=list)
    fieldbus: dict = field(default_factory=dict)
    adsb: AdsbSettings = field(default_factory=AdsbSettings)
    neo: NeoSettings = field(default_factory=NeoSettings)
    socrates: SocratesSettings = field(default_factory=SocratesSettings)
    transients: TransientSettings = field(default_factory=TransientSettings)
    transits: TransitSettings = field(default_factory=TransitSettings)
    notify: NotifySettings = field(default_factory=NotifySettings)
    reporting: ReportingSettings = field(default_factory=ReportingSettings)
    acquire: AcquireSettings = field(default_factory=AcquireSettings)
    imaging: ImagingSettings = field(default_factory=ImagingSettings)
    dslr: DslrSettings = field(default_factory=DslrSettings)
    zwo: ZwoSettings = field(default_factory=ZwoSettings)
    closed_loop: ClosedLoopSettings = field(default_factory=ClosedLoopSettings)
    widefield: WidefieldSettings = field(default_factory=WidefieldSettings)
    pointing_run: PointingRunSettings = field(default_factory=PointingRunSettings)
    optics: OpticsSettings = field(default_factory=OpticsSettings)
    spectra: SpectraSettings = field(default_factory=SpectraSettings)

    def loop_arcsec_per_px(self) -> float:
        """The camera loop's starting pixel scale: configured, or the imaging profile of the
        loop's camera (the default profile first), else a C8 at f/10 with 3.75 um pixels."""
        if self.closed_loop.arcsec_per_px > 0:
            return self.closed_loop.arcsec_per_px
        im = self.imaging
        cands = [im.profiles[im.default]] + list(im.profiles.values())
        for p in cands:
            if p.camera_service == self.closed_loop.camera:
                return p.arcsec_per_px
        return 0.38


class ConfigError(RuntimeError):
    pass


def _limits(axis: dict, name: str) -> AxisLimits:
    lim = axis.get("limits") or {}
    try:
        return AxisLimits(
            float(lim["min_deg"]) * DEG,
            float(lim["max_deg"]) * DEG,
            float(lim["max_vel_deg_s"]) * DEG,
            float(lim["max_acc_deg_s2"]) * DEG,
        )
    except (KeyError, TypeError, ValueError) as e:
        raise ConfigError(f"axis '{name}': incomplete limits ({e})") from None


def _axes_info(doc: dict, drives_dir: Path) -> list[dict]:
    backend = str((doc.get("fieldbus") or {}).get("backend", "sim"))
    out = []
    for a in doc.get("axes") or []:
        lim = a.get("limits") or {}
        info = {
            "name": a.get("name"),
            "drive": a.get("drive", ""),
            "bus_position": a.get("bus_position"),
            # On a simulated drive: the sim backend, or axes[].simulated on a bench system.
            "simulated": backend == "sim" or bool(a.get("simulated")),
            "mechanics": a.get("mechanics", ""),
            "counts_per_rev": a.get("counts_per_rev"),
            "commissioned": a.get("counts_per_rev") is not None,
            "invert": bool(a.get("invert", False)),
            "offset_deg": float(a.get("offset_deg") or 0.0),
            "limits": {k: (None if v is None else float(v)) for k, v in lim.items()},
            # System identification scaling (ident.axis_scale): motor encoder counts per load
            # revolution and torque_actual -> N m; the simulator's sim section supplies both.
            "motor_counts_per_rev": a.get("motor_counts_per_rev"),
            "torque_nm_per_unit": a.get("torque_nm_per_unit"),
            "sim": a.get("sim"),
            # Homing to a flag (mount-rt, axes[].homing): the GUI offers Home when set.
            "homing": a.get("homing") if isinstance(a.get("homing"), dict) else None,
            # Holding brake (mount-rt axes[].brake): the GUI offers Release / Engage when set.
            "brake": a.get("brake") if isinstance(a.get("brake"), dict) else None,
            "vendor": "", "model": "", "error_register": None, "memory": None, "service_sdo": False,
        }
        try:
            d = yaml.safe_load((drives_dir / f"{info['drive']}.yaml").read_text()) or {}
            info["vendor"], info["model"] = str(d.get("vendor", "")), str(d.get("model", ""))
            # Drive-memory map for service access (drivemem.py), with its verified flag.
            info["memory"] = d.get("memory") if isinstance(d.get("memory"), dict) else None
            info["service_sdo"] = bool(d.get("service_sdo"))
            er = (d.get("diagnostics") or {}).get("error_register")
            if er:
                info["error_register"] = {"name": er.get("name", ""), "decode": er.get("decode", ""),
                                          "index": er.get("index")}
        except (OSError, yaml.YAMLError, AttributeError):
            pass
        out.append(info)
    return out


def _closed_loop(d: dict) -> ClosedLoopSettings:
    try:
        return ClosedLoopSettings(**{k: (str(v) if k == "camera" else bool(v) if k == "flip" else float(v))
                                     for k, v in d.items() if k in ClosedLoopSettings.__dataclass_fields__})
    except (TypeError, ValueError) as e:
        raise ConfigError(f"closed_loop: {e}") from None


def _typed(cls, d: dict, section: str):
    """A settings dataclass from a mapping: known keys only, each converted to its default's type."""
    out = {}
    for k, v in (d or {}).items():
        f = cls.__dataclass_fields__.get(k)
        if f is None:
            continue
        default = None if f.default is MISSING else f.default
        try:
            if isinstance(default, bool):
                out[k] = bool(v)
            elif isinstance(default, int):
                out[k] = int(v)
            elif isinstance(default, float):
                out[k] = float(v)
            elif isinstance(default, str):
                out[k] = str(v)
            elif k == "sim_model":
                out[k] = {str(t): float(c) for t, c in (v or {}).items()}
            else:
                out[k] = v
        except (TypeError, ValueError, AttributeError) as e:
            raise ConfigError(f"{section}.{k}: {e}") from None
    return cls(**out)


def load_system(path: str | Path) -> SystemSettings:
    path = Path(path)
    try:
        doc = yaml.safe_load(path.read_text())
    except OSError as e:
        raise ConfigError(f"cannot read {path}: {e}") from None
    if not isinstance(doc, dict):
        raise ConfigError(f"{path}: top level must be a mapping")

    axes = {a.get("name"): a for a in doc.get("axes") or []}
    for needed in ("az", "el"):
        if needed not in axes:
            raise ConfigError(f"{path}: mount-svc needs axes named 'az' and 'el'")

    site = None
    s = dict(doc.get("site") or {})
    if str(s.get("source", "")).strip().lower() == "gpsd":
        from . import gnss

        try:
            fix, how = gnss.site_fix(str(s.get("gpsd_host", "localhost")), int(s.get("gpsd_port", 2947)))
        except gnss.GnssError as e:
            raise ConfigError(f"site position: {e}") from None
        s.update(latitude_deg=fix.latitude_deg, longitude_deg=fix.longitude_deg, height_m=fix.height_m)
        position_source = how
    else:
        position_source = "system file"
    if s.get("latitude_deg") is not None and s.get("longitude_deg") is not None:
        auto_dut1 = str(s.get("dut1_s", "")).strip().lower() == "auto"
        if auto_dut1:
            s.pop("dut1_s")
        site = Site(**{k: float(v) for k, v in s.items() if k in Site.__dataclass_fields__ and v is not None})
        if auto_dut1:
            import time

            from . import iers

            site.dut1_s, source = iers.dut1_at(time.time_ns())
            site.dut1_source = source
        site.position_source = position_source

    t = doc.get("tracking") or {}
    tracking = Tracking(**{k: float(v) for k, v in t.items() if k in Tracking.__dataclass_fields__})

    z = doc.get("zenoh") or {}
    zenoh = ZenohSettings(
        site=str(z.get("site", "default")),
        mode=str(z.get("mode", "peer")),
        connect=list(z.get("connect") or []),
        listen=list(z.get("listen") or []),
        multicast_scouting=bool(z.get("multicast_scouting", True)),
    )

    pointing = doc.get("pointing")
    pointing_file = (path.parent / pointing).resolve() if pointing else None

    return SystemSettings(
        name=str(doc.get("system", path.parent.name)),
        backend=str((doc.get("fieldbus") or {}).get("backend", "sim")),
        site=site,
        tracking=tracking,
        az=_limits(axes["az"], "az"),
        el=_limits(axes["el"], "el"),
        zenoh=zenoh,
        max_clock_error_us=float((doc.get("time") or {}).get("max_clock_error_us", 10.0)),
        pointing_file=pointing_file,
        axes_info=_axes_info(doc, path.resolve().parent.parent.parent / "drives"),
        fieldbus=dict(doc.get("fieldbus") or {}),
        imaging=_imaging(doc),
        dslr=DslrSettings(**{k: (float(v) if k == "liveview_fps" else str(v))
                             for k, v in ((doc.get("cameras") or {}).get("dslr") or {}).items() if k in DslrSettings.__dataclass_fields__}),
        zwo=ZwoSettings(**{k: (str(v) if k in ("backend", "camera", "sdk_lib", "data_dir", "sim_camera")
                               else ({str(t): float(c) for t, c in v.items()} if v else None) if k == "sim_model" else float(v))
                           for k, v in ((doc.get("cameras") or {}).get("zwo") or {}).items() if k in ZwoSettings.__dataclass_fields__}),
        closed_loop=_closed_loop(doc.get("closed_loop") or {}),
        optics=_optics(doc.get("optics") or {}),
        spectra=_typed(SpectraSettings, doc.get("spectra") or {}, "spectra"),
        widefield=_typed(WidefieldSettings, (doc.get("cameras") or {}).get("widefield") or {}, "cameras.widefield"),
        pointing_run=_typed(PointingRunSettings, doc.get("pointing_run") or {}, "pointing_run"),
        adsb=AdsbSettings(**{k: (str(v) if k == "source" else float(v))
                             for k, v in (doc.get("adsb") or {}).items() if k in AdsbSettings.__dataclass_fields__}),
        neo=_typed(NeoSettings, doc.get("neo") or {}, "neo"),
        socrates=_typed(SocratesSettings, doc.get("socrates") or {}, "socrates"),
        transients=_typed(TransientSettings, doc.get("transients") or {}, "transients"),
        transits=_typed(TransitSettings, doc.get("transits") or {}, "transits"),
        notify=_typed(NotifySettings, doc.get("notify") or {}, "notify"),
        reporting=_typed(ReportingSettings, doc.get("reporting") or {}, "reporting"),
        acquire=_typed(AcquireSettings, doc.get("acquire") or {}, "acquire"),
    )

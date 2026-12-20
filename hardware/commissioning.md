# Commissioning the iPOS4808 BX-CAT drives

This sheet sets up each axis's drive, then hands it to `mount-rt`, which runs it over EtherCAT
(the Drives screen's **Frequency response → Design** tunes it).

**These drives cannot be set up with EasyMotion.** Both BX-CATs were bought second-hand. The
one read so far (ZR3466) carries a custom firmware, **F6CBI**, built for a machine maker
(application ID `_V303_1079605E_MSM_RotFinger`); EasyMotion Studio II reports "setup
incompatible" for it, even for a new project, and will not update its firmware. Expect the
other drive to be the same, and read it before use. They are set up instead with maxmount's
own RS-232 tools, which speak the drive's binary protocol as EasyMotion does (decoded from a
captured session) and read and write the drive's EEPROM setup table directly. See *Setting up
without EasyMotion* below. The old CAN setups (`easymotion/can-f514i/`, iPOS4808 MY-CAN,
F514I) are the source of the motor, loop and protection values.
  
**Sources:**
- archived setups: `maxmount_az_notched`, `maxmount_el_celestron`;
- Aerotech ADRT hardware manual (`vendor/aerotech/`, not in git): Table 3-4 and the motor
  table, p. 39;
- Teknic Hudson motor user manual, rev. 1.24 (`vendor/teknic/`, not in git): Molex pinout p. 10,
  Hall signalling p. 17, part-number key p. 22, NEMA 23 table p. 23;
- iPOS4808 BX-CAT/-STO Technical Reference (P091.027 BX-CAT, `vendor/technosoft/`): connectors
  J2, J3, J4 and J8;
- iPOS CoE Programming (P091.064): drive-memory objects 0x2064 to 0x2067, touch probe (§15),
  brake status 0x2102, homing (§6);
- the F515K variable table copied from EasyMotion Studio II (`vendor/technosoft/F515K/`,
  `FirmwareVars.xml`) and the TML register pages of the EasyMotion manual
  (technosoftmotion.com/ESM-um-html/tml_registers.htm: SCR, ACR, OSR, PCR, ICR, UPGRADE).

## The drives

| | Drive ZR3466 (az) | Second drive (el) |
|---|---|---|
| Product | P027.214.E221, "iPOS4808 BX-CAT v10" | same model; not read yet |
| Firmware | F6CBI (custom); its setup format is F515E | back it up and check |
| EtherCAT identity | vendor 0x1A3, product 0x019F418D: the standard BX-CAT's | |
| RS-232 | axis 255 (SW1 = SW2 = 0), 9600 baud after power-up | |
| Backup | `vendor/technosoft/bxcat_ZR3466_full.json` (whole EEPROM, as bought) | to do |

What the previous owner left in ZR3466 (all in the backup): a setup for a **stepper with an
800-line encoder** (SCR 0xC138), 40 kHz PWM, motor i²t and over-current protections off, and a
176-word TML program at EEPROM 0x4000–0x40AF with motion commands. Automatic start is off
(ACR), and on EtherCAT the drive stays in Switch On Disabled. Erase the program before the first
motor enable.

**F6CBI against the F515K variable table.** Every firmware address in the drive's own setup
table names an F515K variable of the same type, and the values match what reads back over
EtherCAT (PWMPER 1125, DBT 2827, ERRMAX 16 ...). The core memory map is therefore F515's. Nine
addresses in the setup are not in F515K: eight are the CoE unit notation/dimension indices
(0x0380–0x0381, 0x0396–0x039B, named in the F514 setups), one (0x0120) is unknown. Open
questions: whether F6CBI has the BiQuad filters (their addresses read zero with the old setup,
which does not use them; a test needs a running motor), and what UPGRADE bit 14 (clear on this
drive, set by F515K; documented as reserved) does.

## Setting up without EasyMotion

**Configuration link:** RS-232 on **J8**, a 2×2 Molex Micro-Fit (housing 43025-0400, crimp
pins 43030-0007). BX-CAT manual, Figure 3.26 and §3.6.18:

| J8 pin | Signal | PC DB-9 |
|---|---|---|
| 1 | 232Tx (drive transmits) | 2 (RxD) |
| 3 | 232Rx (drive receives) | 3 (TxD) |
| 2, 4 | GND | 5 |

The levels are true RS-232, so use a USB-to-RS-232 adapter (the bench uses an FTDI one on the
Pi, `/dev/ttyUSB0`), not a TTL one. Use a 3-wire shielded cable with the shield at both ends and
GND as its own wire. Power the drive off before plugging or unplugging J8. The serial link works
while mount-rt runs the drive over EtherCAT; only one program can use the port.

**Tools** (Python, standard library; run on the Pi):

| Tool | Does |
|---|---|
| `tools/tml_serial_read.py PORT OUT.json [--full]` | Read only: baud scan, axis, firmware ID, ID block, setup table; `--full` the whole EEPROM (0x4000–0x7FFF, about 2½ min). **Back up every drive with `--full` before writing anything.** |
| `tools/tml_eeprom_write.py PORT pointer-test BACKUP` | Writes one unused EEPROM word, reads it back, restores it: checks the write path |
| `tools/tml_eeprom_write.py PORT write-setup BACKUP [--table T] [--set ADDR=V] [--yes]` | Writes a setup table (default: the backup's own) and reads every word back; dry run without `--yes`. `--set` changes a 16-bit entry and the checksum |
| `tools/tml_eeprom_write.py PORT verify BACKUP [--table T]` | After a power cycle: the table in EEPROM, every 16-bit entry against RAM, and the error register (MER) |
| `hardware/easymotion/build_bxcat_setup.py BACKUP CAN_SETUP_DIR OUT.json` | Builds a setup table from a CAN setup on the drive's own table; writes OUT.md listing every entry, its old and new value and why |

The writer refuses a drive whose serial number or setup pointer differs from the backup, and a
table that would end at 0x7FBB or above. Keep tables and backups in `hardware/vendor/` (not in
git): they carry the serial number.

**The setup table** (EEPROM; its start is at word 0x7FFF, 0x7D55 on ZR3466):
`[0x649C][?][n16][n32][ngui]`, then n16 words of (RAM address, value), n32 words of
(address, low, high), ngui words of EasyMotion's own GUI data, and a checksum equal to the
16-bit sum of all the words before it. At boot the firmware copies each value into RAM. The
protocol and the decoded EasyMotion session are in `vendor/technosoft/decoded/`.

What has been verified on ZR3466 (each with a power cycle, MER 0 and every entry in RAM):
1. writing one word (pointer test);
2. writing the drive's own table back (round trip; the whole EEPROM then compared unchanged);
3. an edited value with its checksum;
4. a longer table with entries the F515E format lacks (they loaded: the firmware uses F515K's
   sin/cos addresses);
5. a table without the GUI words (the firmware does not need them; maxmount leaves them out,
   which frees room);
6. the az setup (with nothing connected).

Limits found:
- **The firmware rewrites EEPROM 0x7FBB–0x7FBE at boot**, just below the ID block (0x7FBF): a
  table must end below 0x7FBB.
- Two 16-bit entries differ in RAM after boot by design: ICR gains bit 15 (interrupts on) and
  FLAGUV is cleared.
- **The firmware image cannot be changed:** an update goes through the drive's serial
  bootloader with an encrypted Technosoft file. maxmount does not attempt it.

Writing to RAM over serial also works (EasyMotion's command 0x9004): useful for trials, lost at
the next power cycle.

## Wiring (both axes)

| Connector | Pins | Used for |
|---|---|---|
| J2 motor | 1 A, 6 B, 2 C | motor phases |
| J2 | 3 Hall 1, 4 Hall 2, 5 Hall 3 | digital Halls: TTL or open collector, internal 4.7 kΩ pull-ups to 5 V |
| J2 | 9 +5 V out, 8/10 GND | Hall supply |
| J3 Feedback #1 | A1±/Sin±, B1±/Cos±, Z1± | incremental encoder (single-ended or differential) or 1 Vpp sin/cos |
| J3 | 8 Temp Mot, 7/9 GND, 10 +5 V | motor temperature sensor, encoder supply |
| J4 Feedback #2 | differential incremental | second encoder (dual loop) |

- **Pin numbers:** the J3 pins above are for p/n P027.214.E221. Check them against the manual.
- **5 V budget:** the drive's +5 V output gives 200 mA (250 mA maximum).
  - az: the ADRT's Halls take 50 mA; the sin/cos encoder takes its own share (see its label).
  - el: the Hudson's encoder and Hall board alone takes 180 mA loaded. Power the Renishaw
    readhead and REE2000 interpolator from a separate 5 V supply, with its ground tied to the
    drive's GND.
- **Hall naming:** Aerotech's and Technosoft's names for phases and Halls differ. Do not try to
  match them by hand: find the mapping from the Hall states against the encoder (HALLCASE, see
  az's commutation).

## az: Aerotech ADRT150-115 (direct drive)

| Setting | Value | Source |
|---|---|---|
| Motor type | brushless PMSM, rotary, sinusoidal | |
| Pole pairs | 9 (18 poles) | ADRT manual; archive `pp` = 9 |
| Torque constant | 0.75 N·m/A (peak) | ADRT manual; archive `K` = 0.75 |
| Resistance, line-line | 5.6 Ω | ADRT manual; identified 5.77 Ω |
| Inductance, line-line | 1.70 mH | ADRT manual; identified 1.49 mH |
| Rotor inertia | 3.379e-3 kg·m² | ADRT manual; archive `Jm` |
| Continuous / peak current | 3.8 A / 15.2 A (peak values) | ADRT manual; archive `In` / `ImaxM` |
| **Usable peak at 48 V** | **about 9.4 A (≈ 7 N·m)**: the bus, not the motor, limits it | √3 × 2.8 Ω × I ≤ ~46 V; less with hot windings |
| Speed at 48 V | about 500 rpm with no load (back-EMF 90.7 V per 1000 rpm, line-line); torque falls linearly to it | ADRT manual |
| Current limit | 3.8 A continuous; the setup keeps the CAN setup's 11.4 A over-current trip and motor i²t | as far as ~9.5 A peak is usable at 48 V; more buys nothing |
| Feedback #1 (motor = load) | analog sin/cos, 1 Vpp | ADRT encoder; archive used 11,840 lines (check the stage label) |
| Halls | digital Halls on J2 (open collector, 5 V) | ADRT manual, Table 3-4 |
| Motor temperature | J3 Temp Mot | ADRT thermistor is a switch (0 = OK, 1 = over-temperature): set it up as a PTC/switch |
| Total inertia (for tuning) | 0.544 kg·m² | archive `Jt`, measured with the old payload |

**The az setup** (`build_bxcat_setup.py` from `maxmount_az_notched`; table
`vendor/technosoft/az_setup_ZR3466.json`, review in its `.md`, 425 words):
- **Loop timing back to the factory's:** PWM 20 kHz, current loop 10 kHz, slow loop 1 ms
  (PWMPER 2250, CLPER 2, SLPER 20). It equals the CAN setup's, so the tuned current, speed and
  position gains carry over unchanged. The previous owner had 40 kHz.
- **Motor, encoder and protections from the CAN setup:** MECRESL 47,360 (11,840 lines × 4),
  ENC2THL for 9 pole pairs, ENCRES 11,840, sin/cos interpolation SINCOS_FRACT 8 (about
  12,124,160 counts per revolution: check), over-current 11.4 A, the motor i²t, ERRMAX and
  SERRMAX.
- **Registers** (decoded from the TML register manual): SCR 0xA102 (PMSM, sin/cos, drive
  temperature sensor); ACR 0x0700 (position, speed and torque control; no automatic start); OSR
  0x6086 (third-harmonic PWM with dead-time and Vdc compensation, a/b start, current offset
  detection); PCR 0x00BB (drive and motor i²t, over/under-voltage, drive temperature and
  over-current protections). ASR 0x0102 is from the CAN setup and not in the manual.
- **Sin/cos calibration** at the factory values (offsets 0x7FF0, gains 0xFFFF): measure this
  drive's.
- **Brake on** (see *Brake* below).
- The drive's own values for its hardware: voltage and temperature limits, dead time, analog
  inputs, I/O map (the factory one), CoE units (positions in counts).

**Commutation: a/b start for now, Halls later.** The setup starts with the a/b method (OSR
PMSMST 001, **voltage mode**): at the first enable after power-up it applies a fixed voltage
**REFTST** (0x0281, **16000** since 2026-12-15; the CAN setup's 6901 was too weak, see below)
along two field directions for ~10 s each and **swings az up to about ±15°** with ~8°
overshoot to find the rotor angle. Keep the axis clear then. MAX_CURRENT, REF_INC and
TIME_LIMIT (from the CAN setup) play no visible part in this mode.

**The a/b start can fail where the rotor does not move (2026-12-13/14).** Twice the search
barely moved the rotor (0.01° instead of 6–30°) and ended with a wrong angle: once 90° off with
no payload (near full current, no torque, no motion; start in Hall state 110), once more than
90° off with the dummy payload (full torque the wrong way, az to 250°/s and 257° of travel
before both following-error trips cut it; start in state **101**). State 101 also worked
without the payload, and 011 and 001 worked, so **the bad zone is not a Hall sector**: the
search pulls the rotor toward fixed current vectors with a torque ∝ sin δ (δ rotor to field),
and where δ is near 180° the torque is too small to beat friction, the rotor stays put and the
drive's inferred angle is wrong. Friction (the payload) widens that band of rotor angles (it
repeats every electrical turn, 40° of az). The phasing holds until the drive's logic resets
(disable/enable keeps it), so a payload can go on after phasing without it.

**The search's geometry** (2026-12-14, from the clean search of 2026-12-13 with the Hall edges
logged in the same power-up, θ ≈ 284° − 9 × az): step 1 came to rest at θ ≈ 130°, step 2
overshot to ≈ 325° and swung back to rest at ≈ 339°. So the steps pull toward the **phase
axes, 120° then 0°** (EasyMotion: "aligned first with phase B, then with phase A"), 120° apart,
and the search ends with THETA = 0 at the phase-A alignment (as seen after every search). Each
rest lies 10–21° short of its target: **friction ≈ 2.85 N·m × sin(10–20°) ≈ 0.5–1 N·m with no
payload**, a lot for a stage that turns easily by hand (check that the brake is fully released
during the search: 24 V ±10 % on its supply). Steps last ~10 s each and the rotor either moves
within ~1 s or not at all: **more time does not help, more current does.** With 120° steps a
rotor at one step's dead point gets sin 60° ≈ 0.87 of the other's torque, so two steps should
cover each other; but the no-payload failure (start in state 110, near step 1's 120°, so
step 1 rightly silent) also had step 2 move only 0.009° where ~2.5 N·m was available: friction
alone does not explain it, the firmware's search logic may (e.g. step 2 depending on step 1's
motion, or "a/b voltage mode" giving less current than assumed). Record a few searches with a
Hall calibration to see more.

**Solved (2026-12-15): the search was too weak, and is now 2.3× stronger.**
`tools/search_log.py` (currents, voltages and test angle from drive memory, ~20 per s; files in
`~/commission/search_*.csv` on the Pi) showed:
- The search is **voltage mode**: the voltage reference UQREF equals REFTST (0x0281) throughout,
  the current loop does not act, and the current is what the motor's resistance makes of it.
  REFTST 6901 (21 % of the bus, ~10 V) gave **1.95 A**, not the 3.8 A (MAX_CURRENT) assumed:
  at most 1.46 N·m. The current scales with REFTST (12500 → 3.5 A, 16000 → 4.4 A, peaks to
  5.0 A as each step starts) and will rise ~10 % in the cold (copper resistance).
- Steps: THTST 30° then −90° (270°), 120° apart, ~10 s each; the search ends with THETA = 0.
- At 6901, with no payload: step 1 did not move the rotor at all (it lay ~52° from the field,
  ~1.15 N·m); step 2 (~68° away, ~1.35 N·m) moved it 68°. **Stiction ≈ 1.15–1.35 N·m** without
  payload, nearly all the search had.
- At 12500 (bare axis) and 12500 / 16000 / 16000 (EEPROM) with the dummy payload, from Hall
  states 011, 001, **101**, **110** and 011 (101 and 110 are where the 6901 search failed):
  every search moved, **step 2 moved 119.4–122.3° for the field's 120°**, each step settled in
  1 s (bare) to 2.7 s (payload) with up to ~8° of az overshoot.
- **Accuracy:** the Hall edges logged by hand after the 12500 and the 16000 search agree to
  0.05° on average (worst 0.4°), so a stronger search no longer moves the result: the residual
  error at 12500 is ≲ 1–2° electrical (cos 2° = 0.9994 of the torque). The 6901 search had
  set THETA **~7° electrical** lower (all six edges shifted 5.7–7.3°), and failed outright at
  some angles.
- **16000 in EEPROM** (2026-12-15, `tml_eeprom_write.py write-setup --set 0x0281=16000`,
  verified after a power cycle; the backup `az_setup_ZR3466.json` updated) for margin against
  colder grease and the real payload: 3.4 N·m peak, ~2.6× the measured stiction. RINCTST
  (0x0280, the test reference's increment) stays 6901: the voltage reaches 16000 in three steps.
- Testing a value needs no EEPROM write: REFTST written to RAM after the power cycle and before
  the first enable is used (`~/commission/reftst.py [VALUE]`, which also prints the Hall state).

**Motor ratings** (ADRT hardware manual, Table 3-8, ADRT150-115, S-130-39-A): continuous
3.8 A pk (2.7 A rms), peak 15.2 A pk, Kt 0.75 N·m/A pk, 2.85 N·m continuous / 11.39 N·m peak,
5.6 Ω and 1.70 mH line-line, 18 poles. The search's 4.4 A (REFTST 16000) is above the 3.8 A
continuous rating for ~20 s, far inside the thermal time constant and the 15.2 A peak.

**Why a quick stop does not help with a wrong angle:** it is the drive's own servo decelerating
the axis, through the same commutation angle; more than 90° off, every torque it asks for comes
out reversed (it accelerates), near 90° it makes none. Only cutting the power (the axis coasts)
or the brake stops it. Quick stops have also reset this drive three times.

Safeguards and fixes:
- **Done (3d1193f): mount-rt checks every search** (`axes[].commutation` in the system file):
  the search watch (a search that moves the axis less than `search_min_move_deg`), a runaway
  guard (torque and acceleration of opposite sign, both large, for 20 ms), and the Hall sector
  check (THETA read from drive memory after the search, against the table below, ±15°). Any
  failure turns the power stage off (Disable Voltage, no quick stop) and keeps the axis off
  until the drive is power-cycled and mount-rt restarted; the GUI shows why.
- **Done (2026-12-15): the search is stronger:** REFTST 6901 → 16000 (1.95 → 4.4 A), tested
  from four start positions with the payload (above). MAX_CURRENT does not set the search's
  current (voltage mode), so it stays at 3.8 A.
- **Recover without an operator:** a relay on the drive's 24 V logic supply, switched by the Pi,
  lets mount-rt reset the drive (also for the quick-stop resets and any lock-up). After a failed
  search: reset; PMSM Hall start via RAM OSR (no motion, ±35°); nudge the axis half an
  electrical turn (4–5° of az); reset; a/b search again from the new angle; Hall check. Simpler
  fallback: after the reset, stay on the PMSM Hall start for the night.

**The Halls against the drive's commutation angle** (THETA, 0x0224, 65,536 per electrical
turn; it is live, and keeps tracking the encoder while disabled once phased; SINTH/COSTH at
0x0225/0x0226 are its sine and cosine; 1° of az = 1,638.4). Logged by hand-turning across
every edge both ways (`~/commission/halltheta.py`, ~120 samples per s), edges within ~1°
electrical, THETA increasing as az decreases (as the GUI shows az; the drive's raw position
0x0228 has the opposite sign). Measured after the REFTST 12500 and 16000 searches of
2026-12-15, which agree to 0.5°; the 2026-12-13 table (after a 6901 search) was ~7° lower,
the 6901 search's error. In `config/systems/bench-az/system.yaml` for mount-rt's Hall check.

| Hall state (0x60FD bits 27, 26, 24) | THETA (° electrical) |
|---|---|
| 010 | 14 → 79 |
| 110 | 79 → 130 |
| 100 | 130 → 193 |
| 101 | 193 → 258 |
| 001 | 258 → 311 |
| 011 | 311 → 14 |

The sectors are 51–65° wide, not 60° (the Halls' placement); on average the edges lie 14°
past multiples of 60°. Without the maker's Hall alignment that does not give an absolute error,
but the convergence test above does.

**Hall start: not working yet.** To start on the Halls (no motion): OSR 0x608A (PMSMST 010),
HALLCASE (0x0259) and Pos_Hall_Offset (0xAF2E), added to the table (not in the F515E format;
there is room). Tried 2026-12-13:
- F6CBI decodes the Halls only in its motor start at enable: with OSR 0x608A and a valid
  HALLCASE, in RAM or loaded from EEPROM at boot, HALL (0x0227) and POS_HALL (0xB929) stay 0
  at rest and while turning by hand. After a Hall start HALL follows the Hall state (it read
  5 in state 101); POS_HALL stayed 0 (wrong address on F6CBI, or unused).
- **HALLCASE 8 is wrong:** at enable, full torque the wrong way (az +16.5° before the 1°
  following-error trip, ~40°/s).
- **SATS (0x026B) does not limit the current in the start:** set to one-fifth in RAM, the
  torque still reached full scale. Find a current limit proven at standstill before the next
  trial (CiA 0x6072 / 0x6073 through `service_sdo`, another variable, or a lower bus voltage).
- Procedure that works: `~/commission/hall_table.py OSR HALLCASE OFFSET out.json` builds a
  trial table, `tml_eeprom_write.py write-setup --table` writes it, power cycle; for each
  trial cross one Hall edge by hand first (the table above then gives the true angle), enable,
  read THETA. The a/b table (`az_setup_ZR3466.json`) is back in EEPROM.
- **Zero-torque trials** (later the same night): OSR **is** taken from RAM at enable (no a/b
  search with 0x608A written after boot), so trials need no EEPROM writes. With KPS = KIS = 0
  the axis enables without torque and can be turned by hand (raise mount-rt's
  `max_following_error_deg` and the drive's ERRMAXL, 0x09E0, 32-bit counts, for that).
  - The Hall start runs **once per power-up**: a later disable/enable does not repeat it.
  - At enable THETA does not change. At the **first Hall edge** crossed while enabled THETA is
    set once, then follows the encoder only (HALL freezes, later edges change nothing).
  - With HALLCASE 8 THETA was set to **≈ 0° at the first edge both times**, at the 252° edge
    (Pos_Hall_Offset 0) and at the 186° edge (Pos_Hall_Offset −20,025): the edges are not told
    apart and 0xAF2E has no effect. Unexplained. Next: a RAM scan just before and after the
    first-edge sync (a variable holding the edge angle, with THETA reset to 0?), HALL30 = 30,
    and HALLCASE / HALL30 from EEPROM.
  - The drive's HALL variable = 0x60FD bit 24 × 4 + bit 27 × 2 + bit 26; as the true angle
    increases it runs 1 → 3 → 2 → 6 → 4 → 5, the standard forward sequence.
- **What EasyMotion Studio II does** (its installer's decrypted test programs and .NET code,
  studied 2026-12-13; nothing for F6CBI in it):
  - Hall detection (`DetectHallConfiguration`): voltage test mode, THTST at +30° then −90°
    (65,536 per electrical turn), Hall code read at each (IN9 + 2·IN10 + 4·IN11); the pair of
    codes gives HALLCASE 2–13 (6 orders × 2 polarities; e.g. 8 = code 4 at −90°, 1 at +30°).
    Then THTST ramps from −90° to −45°: Halls unchanged → **HALL30 (0x0877) = 30**, else 0.
    HALLCASE goes in through HallCaseUser (0xC0DF). **The Hall offset is HALL30;
    Pos_Hall_Offset is never used** (no test or GUI code touches it).
  - Applied to the 2026-12-13 table (edges 7° lower than the table above; the same result with
    it): code 1 at +30°, code 4 at 270° → **HALLCASE 8**, and the 304°
    edge (311° now) lies in the 270°–315° ramp → **HALL30 = 0**: what every archived setup has. So
    HALLCASE 8 is right by EasyMotion's rule, and the failures above are not a wrong case.
  - EasyMotion applies setup values only by **reset → write all parameters to RAM → ENDINIT**,
    never into a running drive: the firmware probably takes them at ENDINIT, so RAM writes
    after boot may be ignored. Try values through the EEPROM setup and a power cycle.
- **2026-12-14, start methods on the bench** (each trial: power cycle, cross a Hall edge by hand
  for the true angle, enable; recordings from the Mac):
  - **HALLCASE / HALL30 must come from EEPROM** (loaded before initialisation). With HALLCASE 8
    from EEPROM the BLDC Hall start's first-edge sync was right (−7°); written into RAM after
    boot it was not (trials above). OSR is taken from RAM at each enable.
  - **ACR bit 15 picks the Hall start** (EasyMotion: "HALLST"): 0 = BLDC (six-step until the
    first Hall edge, then sinusoidal, synced there), 1 = PMSM (sinusoidal from the start).
  - **PMSM Hall start** (OSR 0x608A, ACR 0x8700, HALLCASE 8, HALL30 0 from EEPROM): no motion
    at any start position; THETA is set from the Hall sector at enable (state 011 → 0°), but
    **never corrected at an edge** (HALL updates once, then freezes), so the error is that of
    the sector: +1.6°, +20°, +47° seen, up to ~56° possible. Unchanged with UPGRADE 0x7FBB
    (bit 14, documented only as "reserved"; tried as a guess, effect unknown) and 0x0808 = 84,869 (high word 0x0809 = 1), i.e. every value
    EasyMotion would write. HALL30 = 30 (sector centre, ±35°?) not yet tried.
  - **BLDC Hall start** (ACR bit 15 = 0): the first-edge sync is right, but before it the
    six-step stage pushes **the wrong way** (trial 8: full torque, az +16.5°). The drive asked
    for positive torque and the axis moved toward lower counts: a sign inversion. Unexplained.
  - **Motionless start** (OSR 0x6096): supported; estimates within −9°…+21° of the truth with
    ~0.2–1.3° of movement, but always ends in fault 0x8611 at TIME_LIMIT (the start never
    accepts its result; START_POS changes the procedure, ERRMAXL and ABSTART_MINMOVE do not).
  - **Direct start** (OSR 0x609E): enables with no motion, but takes THETA as 0 at the power-up
    position; THETA cannot be written (recomputed), and THETAOFF, INITANGLE, Pos_Hall_Offset
    and 0x2081 (set motor position: moves 6064h, not THETA) do not shift it.
  - With UPGRADE 0x7FBB and gains ×0.5 the hold showed a 302 Hz oscillation (±400 units),
    the 293 Hz mode again; ×0.4 was quiet. Set UPGRADE back to 0x3FBB unless needed.
  - **Plan: hybrid start chosen by mount-rt** at the first enable after a drive reset: the a/b
    search (precise), checked against the Hall table as soon as the loops close (and watched
    for too little motion), and, if it fails, the PMSM Hall start via RAM OSR (no motion,
    approximate until the next reset) or an alert; no quick stops on this drive. (A "park
    outside Hall state 110" rule is not enough: the bad zone is not a sector, see the a/b note
    above.)
- **To do: low-gain BLDC Hall start test** (why does six-step push the wrong way?). EEPROM:
  OSR 0x608A, **ACR 0x0700** (bit 15 = 0), HALLCASE 8, HALL30 0. For each of three start
  sectors (well inside a sector): power cycle; KPS/KIS ×0.1 in RAM; cross an
  edge by hand for the true angle; enable with mount-rt's 1° following-error trip; record the
  torque sign against the direction of motion before the first edge.
  - Wrong in every sector → a sign/phase-order convention: then try swapping two motor phases
    **and** reversing the encoder (Sin+/Sin−) together (a phase swap alone breaks the
    sinusoidal commutation), redo the Hall table, HALLCASE by EasyMotion's rule, and repeat.
    (Rewiring Halls only is pointless: any Hall order is just another HALLCASE.)
  - Wrong in some sectors only → a lead-angle offset: try HALL30 = 30.
  - **Run 1 (2026-12-14):** start in state 011 (drive Hall code 5, true ≈ 350°), KPS/KIS ×0.1:
    the speed loop built negative torque to hold, the axis crept the other way (count rising),
    then ran away within ~0.15 s (torque to −12,158, ~28°/s); mount-rt's 1° trip, drive fault,
    az coasted ~14°. With trial 8 (state 010, code 1) that is **two sectors, both reversed**:
    looks like a consistent sign inversion, not a lead offset. Low gains only delay it (the
    feedback is positive), and every run costs ~15° of coasting. The a/b table is back in EEPROM.

**Order of work on the bench (az):**
1. Write the az setup, power-cycle, `verify`.
2. **Brake** (motor phases disconnected): Drives → Brake → Release / Engage, and listen.
3. **Encoder only** (no motor phases): release the brake, turn az by hand, and check the counts
   per revolution, the direction, and the reference mark on Z1±; record the raw sin/cos levels
   (CoE 0x208B / 0x208C; list them in the descriptor's `service_sdo` to read them through
   mount-rt) to set this drive's sin/cos offsets and gains (F6CBI turned out not to apply them: see step 6).
   **Done 2026-12-12, except the sin/cos levels** (Halls on J2, encoder on J3, motor phases off):
   - Encoder: clean, ±1 count at rest; CW seen from above counts down.
   - Halls: 0x60FD bits 24–27 (24 and 25 always equal); CW sequence (27, 26, 24)
     010 → 011 → 001 → 101 → 100 → 110, never 000 or 111, exactly reversed CCW; electrical cycle
     about 1.35 M counts, as 12,124,160 / 9 pole pairs predicts. Unconnected, they read 111.
   - Reference mark, with `MM_RT_ARGS=--probe-watch` (touch probe 2 kept armed on the zero
     impulse, drive disabled): over 419° of travel, one latch each way, 4,844,417 counting up
     and 4,845,644 counting down. The 1,227 counts between them (about 1.2 lines) is the
     pulse's width: the positive edge is the other side of it in the other direction, so home
     with a fixed `approach`. Same-direction repeatability not measured yet.
   - Same direction, 4 crossings each way (hand speed 9–20 °/s): CCW latches within 338 counts
     (±18″), CW within 391; no trend with speed. The two directions stay ~1,300 counts apart.
   - Direction: the drive counts up CCW seen from above, while azimuth increases CW (north
     through east), so az has `invert: true` (mount-rt's angles; the drive is unchanged). With
     it the mark is at about −143.9° in the power-up frame.
   - **Sin/cos levels** (`tools/sincos_log.py` while turning by hand, then
     `tools/sincos_plot.py`; plots in `vendor/az_sincos_*.png`). With the power stage off the
     firmware's corrected sin/cos variables (SIN_CORRECTED, SINRES ...) read 0; the raw ADCs
     AD3 (sin, 0x023F) and AD6 (cos, 0x0242) follow the encoder. They are 12-bit, stored << 4
     (full scale 65,520), but the input stage saturates first, at 64,064 (code 4,004) and
     about 640 (code 40).
     - SW3 3–5 as found: 6,800 to 64,064, flat at the top for about 10 % of the time.
       Switched the other way: about twice the swing, pinned at both ends: so as found is the
       terminated setting, which Renishaw specifies; it stays as found.
     - **The terminator is 150 Ω, not the manual's 120 Ω** (label next to SW3; measured
       across Sin+/Sin−, drive and encoder unplugged: 143 Ω terminated, 3.3 kΩ with SW3 3–5
       the other way, and 150 ∥ 3.3 k = 143.5 Ω). The SiGNUM's 1 Vpp is specified into 120 Ω,
       so the lighter load likely adds to the swing and the top clipping below. Signal
       integrity is unaffected (short cable, tens of kHz at most). To reach 120 Ω, add 680 Ω
       across Sin+/Sin− and Cos+/Cos− at the drive (143.5 ∥ 680 ≈ 118 Ω), keep SW3 as is, and
       re-log the levels.
     - **Done 2026-12-13: 680 Ω fitted, the clipping is gone** (`vendor/az_sincos_680ohm_20261213.png`).
       sin 8,976 to 63,536, cos 9,264 to 63,760, 0 % at either limit (was 10–11 % at the
       top); amplitude 26,700 / 26,350 (7–8 % smaller), centre 34,300 / 34,700, sine-fit
       residual unchanged at ~5° rms (read timing, not the signal). 300–500 counts of margin
       below 64,064; the centre still sits 1,500–2,000 above the factory SINOFF/COSOFF, for
       the powered offset calibration.
     - The encoder is a Renishaw SiGNUM Si-NN-0000 (analogue: 0.7–1.35 Vpp green LED,
       0.95–1.05 blue, into 120 Ω, centred on 1.65 V; datasheets in `vendor/renishaw/`). Its
       calibration (opt LED blue, sig LED green) left the levels as they were: equal
       amplitudes (0.1 %), 90.2° apart, clean sines.
     - So the signal fills about 90 % of the input range and sits 3,000–4,000 counts above the
       drive's centre (SINOFF/COSOFF 32,752): centre about 35,000–36,600, amplitude about
       ±28,500–29,300, the top ~6 % clipped. The BX-CAT asks for 1 (max 1.25) Vpp around
       2.5 V. Simulated angle error within a line (109.5″): ±10.7° electrical = ±3.3″ with
       the factory offsets, ±0.15″ with the offsets at the true centre despite the clip.
     - SINOFF/COSOFF (0xAF12/0xAF13) and the gains are digital, after the ADC. Set in RAM to
       35,500 they did not change the position the drive reports while disabled (fit residual
       5.5°/5.2° against 5.8°/4.8° rms), so that path does not use them. With the motor
       running they made no difference either (step 6 below): F6CBI does not read them there.
     - **Drive-memory access is not safe across processes:** drivemem's lock is per process,
       and 0x2064 (address) then 0x2065/0x2066 (value) are separate SDOs. A logger running
       during a RAM write scrambled reads and could have redirected the write (a logic power
       cycle restored RAM from EEPROM). Before any tool writes drive memory for real, mount-rt
       should do the address and value SDOs as one request.
   - The working-counter error after a drive power-up: the drive leaves OP for SAFE-OP after
     mount-rt has brought the bus up (wkc 1/3: inputs only; outputs ignored, so the touch
     probe stays off), and nothing brought it back. mount-rt now checks the slave states
     once a second, acknowledges an error and requests OP again, and logs the AL status
     code (`!! bus: ...`). A drive power cycle with mount-rt running shows as INIT ("not
     recoverable here"): restart mount-rt. After a logic power cycle, a restart a minute later
     came up clean, so the drop looks like mount-rt starting while the drive still boots (both
     bad runs started within seconds of power-up); not yet caught by the supervisor.
4. ~~Touch probe and brake status~~ (done 2026-12-04): F6CBI has 0x60B8–0x60BD, 0x2102,
   0x60FE / 0x2090 and the homing objects, and the BX-CAT descriptor now maps the touch probe
   and the brake status (the bus reaches OP with them). 0x2103 reads 12,124,160 with the az
   setup: the drive's counts per revolution, as predicted.
5. ~~Erase the previous owner's TML program (0x4000–0x40AF).~~ Already blank in the
   2026-12-12 backup (`bxcat_ZR3466_full_20261212.json`; 167 words as bought).
6. **Motor connected, reduced limits first** (`--set` on IMAXS / IMAXP): the a/b start, then
   the current loop and small moves; then the tuned limits.
   **First enables, 2026-12-13** (no telescope; recordings from the Mac with the raw
   telemetry, which local subscribers on the Pi do not receive):
   - All four gains scaled together (×0.25, ×0.1) made it worse: in the cascade the outer
     loop's gain goes as the square. At ×0.1 a growing stick-slip oscillation (0.3–0.6 Hz)
     reached mount-rt's 1° following-error limit.
   - Original EEPROM gains, no payload: **293 Hz at full current** (±14,500 torque units,
     ±50″). Disable did not take effect: the drive never finished its disable-operation ramp,
     then stayed in Quick Stop Active. mount-rt now sends Disable Voltage when a drive still has
     torque on 2 s after being told to stop (847805a).
   - In the same runs mount-rt saw the brake as still releasing (0x2102 nonzero) and copied
     the actual position into the target every cycle, so the drive had no fixed position to
     hold; it now holds the enable-time position (847805a). Why 0x2102 stayed nonzero is open.
   - **KPS and KIS ×0.5 (14,258 / 10,797), KPP and KIP as set: a good hold** with no payload:
     ±0.5″, torque ripple ±60 units, a faint buzz (broadband, a small peak at 150 Hz). Jogs of
     ±1° and ±5° at 1°/s land exactly; following error 23–29″ while moving (≈11″ of it the
     3 ms command lead), ±3–5″ settling at 0.5 s. RAM only (`~/commission/azgain.py speed 0.5`).
   - **Sin/cos offset error, measured:** while moving, a once-per-line (109.5″) ripple of
     ±4″ in the following error and ±115 in torque, twice-per-line ±0.6″ (so the gains match).
     **SINOFF/COSOFF at 0xAF12/0xAF13 had no effect when written in RAM:** set to the measured
     centres (34,300 / 34,700) the ripple stayed the same. A RAM scan found no other 0x7FF0
     pair.
   - **The same error with the drive disabled (2026-12-15),** from the two hand-turned Hall
     sweeps (`~/commission/halltheta.py`: APOS ~120 per s, ~2°/s of az, ~66 lines per s): a
     quadratic fitted over a sliding 31-sample window (~0.25 s) takes out the hand's motion,
     and the residual, sorted by position within the line (APOS mod 1024), averaged over
     ~4,000 samples per sweep (the rest, ~87 counts rms, is the Pi-side timestamps):
     **once per line 34 / 31 counts = 3.6″ / 3.3″, twice per line 5.3 counts = 0.57″** in
     both sweeps (detection limit ~2 counts). The encoder alone, no servo: the offsets (the
     ±3.3″ predicted above), gains and phase matched. At standstill (the disabled stretches
     of the search logs, ~20 per s, 9–83 s): **0.67–0.90 counts rms = 0.07–0.1″**, white
     (sample-to-sample as large as overall), a 14-count spread over 83 s: the interpolation's
     noise floor is not a limit. (The sweeps after the EEPROM offsets, below, use a
     least-squares fit of the once- and twice-per-line terms instead of bin averages: the same
     sweeps then give 33.8 / 31.2 counts once and 2.5 counts = 0.26″ twice per line.)
   - **EasyMotion's sin/cos calibration** (`DetectEncoderGainAndOffset`): the motor turns
     open loop at a set speed while AD6 (sin) and AD3 (cos) are logged (2,000 points); the PC
     fits an ellipse and writes **SINOFF/COSOFF = the raw ADC centres** (32,752 = none; ours
     34,300 / 34,700), **SINGAIN/COSGAIN = gain × 65,535** (0xFFFF = 1.0; only the larger
     signal is reduced, limits 0.85–1.01), **SINEPS/COSEPS = 32,767 × sin / cos of the phase
     error** (0 / 32,767 = none; limit ±10°). F514/F515 addresses are the ones above. It
     applies them by reset → RAM → ENDINIT. The TML part only moves the motor and logs; it
     writes no correction variables, so a setup write plus a reset is the whole procedure.
   - **F6CBI does not apply sin/cos offset correction (2026-12-15).**
     - SINOFF/COSOFF 34,300 / 34,700 written to the EEPROM setup (`tml_eeprom_write.py
       write-setup --set 0xAF12=34300 --set 0xAF13=34700`; backup `az_setup_ZR3466.json`
       updated, checksum 57,180), power cycle, `verify`: loaded into RAM, MER 0. A hand sweep
       with the drive disabled: **once per line 29.7 counts = 3.2″** (±0.4″), unchanged.
     - SIN_CORRECTED / COS_CORRECTED (0xAF34/0xAF35, the correction stage's outputs on F515K)
       read 0 while AD6/AD3 move.
     - UPGRADE bit 14 (set by F515K and the CAN setups, clear here, documented only as
       "reserved") written in RAM (0x3FBB → 0x7FBB, `~/commission/upgrade_test.py`): the outputs
       stay 0, and a hand sweep gives once per line 31.1 counts = 3.3″. **From EEPROM too**
       (UPGRADE 0x7FBB in the setup with the offsets 34,300 / 34,700, power cycle, `verify`
       clean): the outputs stay 0, and 0xB972 (below; `~/commission/interp_centre.py`, 75 s of
       slow hand-turning, 503 slow samples) fits the factory centre, error 37 units, against
       148 for the offsets. Bit 14 does not enable the correction.
     - **The interpolation, found:** a read-only search (`~/commission/sincos_hunt.py`: two
       full RAM scans while az is turned slowly by hand, then each of the 109 words that
       changed read between symmetric reads of AD6/AD3, ~5,500 samples) found **0xB972 = the
       angle within the line**, −atan2(sin, cos) × 65,536 per line. Fitted on the 21 slowest
       samples, its centre is sin 33,000 / cos 32,600: median error 28 units, **40 with the
       factory centre 32,752, 588 with SINOFF/COSOFF 34,300 / 34,700**. So F6CBI interpolates
       around a fixed 32,752 and never uses SINOFF/COSOFF; 588 units = ±3.2° of a line = the
       ±3.2″ measured. (0x0B04/0x0B05 are AD6/AD3 as 12-bit samples, ≈ AD/16.)
     - **Remedies:** (1) take the offset out of the signal at the drive's input (a bias on
       each pair; the 680 Ω trial showed the inputs respond), which also removes the
       once-per-line torque ripple; (2) subtract the once-per-line term in maxmount's position
       for pointing (fixed phase, ±3.2″), which does not touch the ripple; (3) ask Technosoft
       whether F6CBI supports the correction. For the C8, (2) is enough. **Plan: a bias
       resistor at the drive input, later** (not yet designed; measure the input circuit first).
     - **Setup restored** (2026-12-15): UPGRADE 0x3FBB, SINOFF/COSOFF 32,752 in EEPROM, checksum
       back to 53,684 (the setup as it was after REFTST 16000); backup updated.
   - **Drive resets** (back to INIT, RAM from EEPROM, encoder count zeroed): three, **each at
     a quick stop** (a following-error trip, the manual quick stop during the 293 Hz
     oscillation, and a 10° trip in a zero-torque trial with **no current flowing**). So the
     quick stop itself, not supply sag, is the likely trigger; avoid quick stops on this drive
     until understood (check its quick-stop option code, 0x605A). The J1 bulk capacitor
     (≥ 330 µF; 1000 µF, 100 V, low ESR; none fitted, and the logic's 24 V comes from the same
     48 V through a DC-DC) is still wanted.
7. Set `counts_per_rev`, home az (give an approximate az the first time), then inertia
   identification with the C8 mounted and **Frequency response → Design**, which also tests
   the BiQuad notches.

**Control (starting point):**
- speed loop and position loop, at the 1 ms slow loop;
- speed bandwidth 10 Hz and position bandwidth 30 rad/s;
- acceleration feedforward on;
- BiQuads on the current reference: notches at 211, 369 and 422 Hz, Q 0.95. Leave out the
  archive's 4th notch at 499 Hz, which does nothing.

**Later:** measure with Frequency response (a shaped full-band pass plus a flat 100–450 Hz pass)
and use Design. In the simulator it reached a 41–52 Hz speed loop. It keeps the 422 Hz notch,
whose mode hides under it.

**The notches are not on the drive (2026-12-13).** The CAN setup the az gains come from ran
four current-reference notches (`IQREF_BQ_INI` 4: 211, 369, 422, 499 Hz); the BX-CAT table has
no BiQuad entries, so the drive runs those gains without them. With no payload as well, that
fits the 293 Hz oscillation at full gains and the good hold at KPS/KIS ×0.5. Next for tuning:
find out whether F6CBI has the BiQuads (open question above), and put the notches back.
- **Why they are missing:** a setting, not the drive ignoring one. `build_bxcat_setup.py` builds
  on the BX-CAT's own table (F515E format), which has no BiQuad entries (no `IQREF_BQ_INI`, no
  coefficients at 0xBF00+), so the CAN setup's notches had nowhere to go and were never written.
  Whether F6CBI runs BiQuads at all is untested.
- **The old frequencies may not fit:** 211/369/422 Hz were the old payload's modes; the
  oscillation now is at ~302 Hz, between them. Measure (Frequency response) and Design rather
  than copy the CAN notches.

**Notch test (planned as RAM only; done 2026-12-15, results below).** Does F6CBI run current-reference BiQuads?
1. Power cycle, search, KPS/KIS ×0.5 (`~/commission/azgain.py speed 0.5`): the faint ~302 Hz
   buzz. Read the drive's filters first (Drives → Frequency response → Read drive filters, or
   `drivemem.DriveMemory.snapshot()`): `SPDREF_BQ_INI` (0x080C) and `IQREF_BQ_INI` (0x080D)
   and BQ1.. at 0xBF00 + 0x0C·k (A1 A2 B0 B1 B2, float32, a0 = 1). Expected: counts 0, words 0.
2. Disable az. Write one RBJ notch at 302 Hz, Q ~1, fs 1 kHz into the first slot after the
   speed-reference filters (BQ1 if `SPDREF_BQ_INI` is 0), then `IQREF_BQ_INI` = 1. Writes go
   through 0x2064/0x2065 (mount-rt allows them with the axis disabled; the descriptor's
   `verified: false` makes svc's own filter writer refuse, so use `DriveMemory.write` directly).
   Read them back.
3. Enable az: **the buzz stops → the filters run**; then the frequency response should show
   the dip, and `verified: true` can go in the BX-CAT descriptors. No change → F6CBI lacks them or
   keeps them elsewhere (try a RAM scan for the written floats); the notches then go in
   mount-rt's command path (weaker: it filters the command, not the drive's inner loop).
4. Undo: `IQREF_BQ_INI` = 0, or a power cycle (nothing is in EEPROM).

**Notch test results (2026-12-15, dummy payload, KPS/KIS ×0.5): F6CBI runs the BiQuads, but
only when they come from the EEPROM setup at start-up.**
- **Frequency response, measured from the Mac** (the GUI's Drives → Frequency response fails on
  the Pi with "excitation recorded for 0 cycles": subscribers on the Pi receive no raw
  telemetry, see below). Same code as the GUI, `ident.run` with the default spec (60″,
  1–450 Hz, 8 periods), on mount-rt over zenoh from the Mac. No notches: resonances **70.6 Hz
  (Q 14), 200.6 Hz (Q 10), 222.1 Hz (Q 32)**, closed loop **+20 dB at 226 Hz** (the payload's
  version of the bare axis's 293–302 Hz oscillation), 9 Hz bandwidth, J 0.51 kg·m², fit error
  1.1 %. Design proposed RBJ notches at 70.6, 200.6 and 222.1 Hz, Q ~5.
- **In RAM: no effect.** BQ1 = the 222.1 Hz Q 5 notch (A1 0xBEA294C7, A2 0x3F521A9D, B0
  0x3F690D4E, B1 = A1, B2 = B0) and `IQREF_BQ_INI` = 1, written with az disabled and read back:
  the response unchanged within 0.2 dB (+20.4 dB at 226 Hz).
- **From the EEPROM setup: it runs.** The same entries added to the setup table (a 16-bit
  entry 0x080D = 1 and five 32-bit entries at 0xBF00–0xBF08; 442 words, ending 0x7F0E), power
  cycle, `verify` clean, the values in RAM. On enable at ×0.5 a **sustained oscillation at
  248.6 Hz** (torque ±0.29 N·m rms, position ±2.9″ rms; passive raw capture): the notch's phase
  just above 222 Hz, where the 222 Hz mode still gives gain, tipped the loop over. So a notch
  changes the loop, and notches must be designed with the gains and checked for margin as a
  set, never added one by one.
- Setup restored (no BiQuads, checksum 53,684), ×0.4 holds quietly.
- **Consequences:** notches and gains go into the setup table (EEPROM) and need a power cycle
  per trial; svc's filter writer (RAM, 0x2064/0x2065) cannot tune this drive. The descriptor's
  `verified: false` stays until the addresses are confirmed for the speed-reference filters
  too. Next: settle the torque scale (below), then Design on the no-notch measurement, then
  load the designed set through the setup at reduced gains and measure.
- **Torque scale or inertia (settled 2026-12-16 below: the scale is right, J ≈ 0.5):** the frequency response gives J 0.51 kg·m² (0.54 in the
  repeat), the search swings 0.33. Both use 1,638 drive units per A and Kt 0.75 N·m/A, so the
  ratio (1.54, close to 20 A / 13 A) points at a current or torque scale, not units. Check with
  a known torque (a known weight hanging from a string led tangentially off the payload over a
  pulley or table edge, while az holds) or with the dummy payload's J from its masses and
  dimensions.
- **Raw telemetry on the Pi:** a fresh subscriber on the Pi gets no samples from
  maxmount/lab/mount/telemetry/raw (`zenoh.publish_raw: true`), while the Mac gets every cycle.
  Fix before the GUI's identification can run on the Pi. *Found 2026-12-16:* zenoh's shared
  memory between processes on the same host. The ~6 KB raw batches go by shared memory, the
  small telemetry does not, and the Python subscriber never got the shared-memory batches.
  With `transport/shared_memory/enabled: false` in the subscriber it gets all 100 batches/s.
  `MountClient` now turns it off for every service.

**Torque scale, friction and the frequency response (2026-12-16, dummy payload, ×0.4).**
- **The torque scale is right.** A 2.5 lb (1.134 kg) weight on a string, 9.5 in (0.2413 m)
  out on the arm and led tangentially over a pulley: 2.68 N·m, 5,859 drive units expected at
  4.58e-4 N·m/unit (1,638 units/A × Kt 0.75). Measured 6,245 / 5,709 / 6,134 units net,
  ratio **1.03 ± 0.05**. So `torque_nm_per_unit` stands, J is the frequency response's
  ~0.5 kg·m², and the search-swing fit's 0.33 is wrong (its model, not the scale). The CAN
  gains' design inertia (0.544) is about this payload's, so ×1 gains are the designed loop.
- **Sliding friction ~0.37 N·m** (the drive's mean torque while turning at 3°/s), four times
  the swing fit's Tc.
- **Lower a load gently.** Reversing the weight by hand tripped mount-rt's runaway check
  (torque and acceleration in opposite directions: true of an external push). That needs a
  drive power cycle and an rt restart.
- **The standstill frequency response is friction, not the plant.** Below sliding, bearing
  friction is a stiff spring (pre-sliding, the Dahl effect). A multisine of tens of arcseconds
  while holding then measures that spring with the inertia: non-physical phases at 5–40 Hz,
  and the "70.6 Hz mode" is probably the friction spring against 0.5 kg·m² (σ ≈ J (2π·70)² ≈
  1e5 N·m/rad). A single-tone check (5/10/20/40 Hz) was inconsistent the same way. The
  simulator with a Dahl model (`axes[].sim.friction: {coulomb, stiffness}`) reproduces it:
  0.5 kg·m² with 0.37 N·m friction measures as J 1.56 with phases of −51°, +61°, −101° at
  2–10 Hz; without friction, 0.500 and −180°. The 200 and 222 Hz modes and the 226–250 Hz
  closed-loop peak are well above this and still stand.
- **Telemetry sign bug (fixed in rt, 2026-12-16):** with `invert: true` rt negated the
  positions but passed the drive's torque and velocity raw, so on az they had the opposite
  sign to the position, and every az frequency response so far has a 180° phase error
  (magnitudes unaffected). Proof: at a steady speed the drive's torque only balances friction
  and must point along the motion; it read −0.31 N·m at +5°/s and +0.35 N·m at −5°/s. (A
  first check, flipping the standstill data's sign, "confirmed" the raw sign, because it was
  fitting the friction spring.) rt now negates `velocity_actual` and `torque_actual` on an
  inverted axis. The runaway check uses the drive's raw values and was never affected.
- **Measure while moving.** Turning at a constant speed keeps the bearings sliding, and the
  friction becomes a constant torque outside the analysis. Drives → Frequency response has a
  **Move °/s** field (0 holds) and a preset "Full band, moving" (10″, 0.5 s periods × 6, 5°/s, ~33°
  of travel). The axis makes a trapezoidal move through mount-rt's trajectory input, the
  multisine runs in the cruise, and the ramp is removed before the analysis. It refuses a move
  outside the limits or slower than the excitation's own speed, and warns if the axis reversed
  or mount-rt's loop missed cycles. A first manual try at 3°/s with a 10 Hz corner and 20″ had
  too little excitation, and the encoder's once-per-line error at 99 Hz dominated. At 5°/s
  that error sits at ~165 Hz, at 10°/s at ~330 Hz.
- **The first moving runs (×0.4 speed loop only, KPP and KIP at full):** at 10″ the axis
  *reversed* (−2 to +11.5°/s): a closed-loop peak of +25 dB at 8 Hz, hidden at standstill by
  the friction spring. `azgain.py speed` scales only KPS and KIS, so the position loop was
  2.5× too fast for the speed loop. With all four gains ×0.4 (`azgain.py set 0.4`) a plain
  3°/s jog shows a ~5 Hz loop mode of ±10″ that persists through the cruise, and a 20″ lag.
  Moving runs at 3″ and 10″ then did not reverse (4.0–5.7°/s) but scattered 27–45 %
  per period: the 5 Hz mode and the 165 Hz line error are too large for 6 periods. Next: more
  periods (12, ~60° of travel) or a faster move.
- **With the sign fixed, 12 periods (2026-12-16 afternoon):** 10″ full band at +5°/s, then 3″
  flat 20–150 Hz at −5°/s (all gains ×0.4; speed 4.1–5.7°/s, no missed cycles; scatter 21 % and
  11 %, the clean part 70–130 Hz at 1–5 %). Mean torque +0.30 N·m at +5°/s, −0.33 at −5°/s:
  the sign is right now.
  - **2–24 Hz: rigid body**, phase −171 to −183°, J ≈ 0.29 (2–10 Hz).
  - **Two-mass: antiresonance ~32–36 Hz, resonance ~72 Hz.** The phase rises to ~0° at
    36–68 Hz and falls back through −110…−145° at 72–76 Hz, where |G|ω² peaks; above it the
    encoder side looks like ~0.05–0.1 kg·m². Modes also at ~207 and 221 Hz.
  - `tuning.fit_plant` on both runs, with 72/200/222 Hz given as candidates: **J 0.387 kg·m²,
    delay −0.5 ms, 72.0 Hz (ζ 0.12, participation 3.1 → antiresonance 35.5 Hz), 207 Hz
    (3.3), 221 Hz (1.9)**, 4.5 dB rms. A 138 Hz mode adds nothing.
  - **So the standstill "70.6 Hz mode" was real**, not the friction spring as written above.
    Friction still spoils the standstill low band (non-physical phases below ~40 Hz).
  - **Where the compliance is (hypothesis):** the dummy is an 18″ × 1.25″ × 0.75″ aluminium
    bar with a 5 lb weight clamped ~6″ out on each side, in the C8's dovetail clamp on the
    Bell-Everman stage: ≈ 0.105 (weights) + 0.01 (their own) + 0.013 (bar) ≈ **0.13 kg·m²**.
    The 72 Hz mode's flexible side is ~0.3 kg·m², more than the whole dummy, so the spring
    (~14,000 N·m/rad) is probably between the az rotor and the Bell-Everman stage (its mount or
    its structure), and the real payload will see it too, lower. The bar's own bending (6″
    cantilevers with 5 lb ends: ~110–220 Hz) likely accounts for the 130–220 Hz features.
    Check by tapping the stage and the bar with az disabled while recording the encoder.
- **The drive's gains in SI, not yet:** EasyMotion's `Kp_S_scl` etc. are only the normalised
  integers (K · 2^SFT / 32767: KPS 28,515 sft 5 → 27.85, KIS 0.659, KPP 0.060, KIP 0.00089).
  Taking the drive's units literally (current units 1,638/A, speed in counts per 1 ms,
  1.9296e6 counts/rad) gives at ×1 kv 24.6 N·m·s/rad, kp_pos 60/s, ki_speed 24/s; the
  simulator's archive-based values are 34, 30 and 12. Fitting the ×0.4 closed loop with the
  measured plant does not pin the gains down (three good bins below 40 Hz), but it is clear
  that **the drive applies almost no acceleration feedforward to mount-rt's CSP targets**
  (the fit wants 0.1; with 1 it is twice as bad) and that the **effective delay is ~2.3
  cycles**, not 1. `tuning.py`'s defaults (full feedforward, 1 cycle) are wrong for this
  drive. A clean 1–30 Hz moving measurement, or Technosoft's documented scaling (the manuals'
  text needs poppler to read), is needed before a design can be converted to drive integers.
- `ident`'s inertia now uses rigid-body bins only (phase within 30° of −180°): 0.29 on the
  full-band run (was 0.022), and in the simulator 0.50 even holding with friction.
- **Excitation size with 0.5 s periods:** 30″ (corner 30 Hz) saturates the simulated 7 N·m
  drive even holding (fewer, stronger low tones than with 1 s periods); 10″ does not. The
  preset is 10″.
- **The simulator misses cycles on the Mac:** macOS is not real-time, and mount-rt re-aligns
  to the clock after an overrun, so a moving command jumps by the missed travel (43 misses of
  up to 27 ms in one 4 s run). Standstill measurements count cycles and do not notice. The Pi:
  0 overruns in 1.55 M cycles, wake latency ≤ 18 µs.

**What the search swings say (2026-12-15).** In each a/b step az swings like a pendulum toward
the held current vector (torque Kt × |I| × sin(9 × angle to it), ~1.5 Hz with the payload) and
settles, so the search logs identify the plant. `tools/search_swing_fit.py` simulates every step
from the logged current and fits inertia J, sliding friction Tc and viscous friction b to the
logged position (numpy; `svc/.venv/bin/python tools/search_swing_fit.py search_*.csv`):

| | Dummy payload | Bare axis |
|---|---|---|
| Steps | 10 (5 searches, 3.5 and 4.4 A) | 3 (2.0 and 3.5 A) |
| **J** | **0.33 kg·m²** | **0.15 kg·m²** |
| Tc | 0.08 N·m | 0.09–0.21 N·m (3 steps do not separate Tc from b) |
| b (incl. ~0.13 of back-EMF damping in voltage mode) | 0.45 N·m·s/rad | 0.47–0.59 N·m·s/rad |
| Rms fit | 0.18–0.67° on ~20° swings | 0.18–0.35° |

One model fits all ten payload steps at both currents. The small sliding friction agrees with the
convergence test above: it leaves the rotor asin(Tc / Kt|I|) ≈ 1.6° electrical short at
REFTST 12500 and 1.3° at 16000, 0.3° apart (measured: 0.05°, worst edge 0.4°).
- **The gains are not sized for this inertia.** The CAN gains were designed for 0.544 kg·m²
  (the old real payload); the loop gain goes as Kt/J, so with the dummy payload KPS/KIS ×0.6
  reproduce that design, ×0.4 is about **two-thirds of its speed-loop bandwidth** (stable and
  quiet, softer than intended), and ×1 is 1.7× it, which with the missing notches is the
  293–302 Hz oscillation. ×0.5 still buzzed, so **the limit now is the resonance, not the
  plant**: put the notches back before raising the gains.
- **Friction may be stick-slip:** sliding friction is ~3 % of the continuous torque, but the
  6901 search's step 1 did not break free with ~1.15 N·m (an estimate resting on the inferred
  start angle). A breakaway ten times the sliding friction would show in slow tracking and
  reversals as stick, integrator wind-up and a jump. Measure it with a very slow torque ramp.
- **Torque is plentiful:** 2.85 N·m continuous on 0.33 kg·m² is ~500°/s².
- **Needs the Pi (closed loop, 1 kHz):** Drives → Frequency response for crossover, phase margin
  and the resonances; holding jitter and following error during jogs and slow constant-speed
  moves with a reversal; the breakaway ramp.

**EasyMotion's tuning against maxmount's** (from EasyMotion Studio II's installer: decrypted
test programs and .NET code; the BiQuad coefficient code is in a native DLL, not read):

| | EasyMotion | maxmount |
|---|---|---|
| Identification | open-loop: R and L from voltage tests, J from a speed ramp, J/F/K from random or swept torque (MODE TES), least-squares / chirp fits | closed loop: a multisine on the position command, inertia + modes + delay fitted (`ident.py`) |
| Design | PI/PID for a bandwidth, phase or gain margin (az archive: speed 72.7 Hz, PM 68°; position PM 43°); pole placement in drive units | the largest ω meeting PM 45°, GM 8 dB, Ms 6 dB, crossover ≤ fs/8 and a quantisation-noise limit (`tuning.py`) |
| Gain encoding | every gain a mantissa with its own shift: G = K · 2^SFT / 32767 (G ≤ 1: SFT 0; else SFT = ceil(log2 G)); FFs share a shift (SFTAFFW ≤ 11, SFTKFF the rest) | mantissas only (`drivemem.py`); **no conversion from a design to drive integers: Design only loads the simulator** |
| Position loop | PID (KPP, KIP, KDP; the az archive has KIP) | P only |
| Feedforward | KFFA (acceleration) on in the az archive; KFFS (speed) 0 in every archive | the model assumes speed FF 1 plus acceleration FF |
| Filters | BiQuads on the speed reference (SPDREF_BQ_INI), current reference (IQREF_BQ_INI) and speed feedback (ASPD_BQ_INI), BQ_MASK, a speed-estimator filter; RBJ at fs = 1 kHz, A1 A2 B0 B1 B2 (the factory BQ1 checks out) | current-reference notches only in the model; the speed-reference low-pass and speed-feedback filters left out |
| Current loop | PI from identified R and L | the drive's, never checked |
| Loop rates | 100 µs current, 1 ms speed/position (or both in the fast loop) | 1 kHz, one sample of delay |

**Motionless start** (OSR PMSMST 101, OSR 0x6096; "on select firmware versions only"): a test
current is ramped in and held, and an electric-angle controller (KPTHT/SFTKPTHT, KITHT/SFTKITHT,
0x0892–0x0895) estimates the rotor angle from a very small movement into `Electric_Angle`
(0x0891). The az table carries values tuned on the old MY-CAN-STO (KPTHT 17,278 / shift 4,
KITHT 53; factory 32,767 / 1, 164), where it was tried and did not work, so the a/b start was
used. `InitialPositioning` is not a start method: it finds the voltage that drives a set
current at angle 0, for the a/b start's level.

**The drive's gains in physical units** (2026-12-16, from EasyMotion Studio II: its help on
internal units and its .NET tuning code, `InternalFunctions` and `TuningFunctions`; the
controller structure is EasyMotion's simulation model, not a firmware document):

| Quantity | Internal unit | az (iPOS4808, 11,840 lines, SINCOS_FRACT 8) |
|---|---|---|
| Current | Kif = (65536 − 2^(16−ADC bits)) / (2 Imax) units per A | 65,520 / 40 = **1,638 /A** (measured: 1,638) |
| Position | Kpf2 counts per rad: sin/cos 2 · lines · 2^SINCOS_FRACT / π; quadrature 4 · lines / 2π | **1,929,610 /rad** (12,124,160 per rev) |
| Speed | Kvf2 = Kpf2 · Ts_S, counts per slow-loop sample per rad/s | **1,929.6** (Ts_S 1 ms; Ts_C 0.1 ms) |
| Acceleration | Kpf2 · Ts_S², counts per sample² per rad/s² | 1.9296 |
| `Jt` | 1e-7 kg·m² | 5,438,634 = 0.544 kg·m² |

Every gain register is a mantissa and shift, **g = K · 2^SFT / 32767** (EasyMotion's `Kp_S_scl`
etc. are exactly these g, in internal units; written back as SFT = ceil(log2 g) for g > 1,
else 0, and K = 32767 g / 2^SFT). Feedforward: g = KFFA · 2^(SFTAFFW + SFTKFF) / 32767,
SFTAFFW taking up to 11 of the shift. Saturations: SATS = 32767 − Ilim · Kif (output),
IMAXS = 32767 − (IPSat / 100) · Ilim · Kif (integral part).

Controller (per slow-loop sample, internal units):
- **Speed PI:** Iref = g_KPS · e_v + Σ g_KIS · e_v (the sum includes the current sample,
  z/(z−1)); e_v in counts per sample. In SI: **kv = g_KPS · Kvf2 / Kif · Kt** (N·m·s/rad),
  integral corner **ki = g_KIS / (g_KPS · Ts_S)** (1/s).
- **Position with a speed loop:** speed reference = g_KPP · e_pos (counts) + the reference's
  increment per sample (speed feedforward), plus g_KIP · Σ e_pos. **kp_pos = g_KPP / Ts_S**
  (1/s). Without a speed loop it is a PID on position (KPP, KIP, KDP).
- **Acceleration feedforward** added to the current reference: full feedforward is
  **g_KFFA = J · Kif / (Kt · Kpf2 · Ts_S²)**.
- EasyMotion's pole placement: speed g_KIS = ω² Ts J Kif / (Kvf2 Kt), g_KPS = 2ζω J Kif /
  (Kvf2 Kt); position g_KIP = ω² Ts², g_KPP = 2ζω Ts.
- `GS_User_*` (gain scheduling, off) are untouched template defaults.

**az's gains, in SI** (Kt 0.75 N·m/A): the CAN set at ×1 is **kv 24.6 N·m·s/rad, ki 23.7 /s,
kp_pos 60 /s**, KIP 29 (g 8.9e-4), and **KFFA 31,764 → g 62.0, only ~10 % of full
feedforward** for its design inertia 0.544 (full: 616). The moving measurements agree: a fit
of the ×0.4 closed loop wanted 0.10 feedforward, and with these documented gains, 14 %
feedforward and a fitted delay of **2.2 cycles** the model matches the measured closed loop
at 40–130 Hz; below 10 Hz it puts the loop peak near 6 Hz, measured 4–5 Hz (KIP, left out of
the model, and thin data there).

Done since: the conversion both ways (`tuning.controller_from_drive` / `controller_to_drive`,
`DriveScale`), KIP in the model, and `tools/setup_table_edit.py` to build a setup table with
the gains and BiQuads offline. Still to do: the speed-reference and speed-feedback filters in
the model, then the current loop against the ADRT's R and L.

### A redesign on the dummy (2026-12-16, offline, not yet on the drive)

With the documented conversion, the fitted moving plant (J 0.387; modes 72 Hz ζ 0.12, 207 and
221 Hz) and 2.2 cycles of delay, the model gives the **current ×0.4 set 0.5° of phase margin at
5 Hz** (the ±10″ ringing of the 3°/s jog) and the CAN set at ×1 19° at 11.6 Hz. In both the
position loop (kp 24 or 60 /s) is about as fast as the speed loop inside it (kv/J ≈ 25 or 64
rad/s) and the speed integral corner (24 /s) is high; that, not the resonances, sets the 5–8 Hz
peaks seen so far. It also explains the old 248.6 Hz oscillation only roughly: the model's
modes above 200 Hz are misplaced (it puts that peak near 205 Hz).

Design (PM ≥ 45°, GM ≥ 8 dB, Ms ≤ 6 dB): kv 17.6, speed integral corner 9.1 /s, kp 11.4 /s,
KIP 0, **100 % acceleration feedforward**, current-reference notch 72 Hz Q 2.1 and low-pass
58 Hz: PM 45.7° at 7.4 Hz, GM 12 dB at 64 Hz, Ms 3.1 dB, command bandwidth 23 Hz. It is ~15 dB
softer to disturbances at 1 Hz than the ×0.4 set (gentler integrators). The 207/221 Hz notches
were dropped (misplaced modes; a mis-centred notch caused the 248.6 Hz oscillation); the
58 Hz low-pass covers that band. The 72 Hz notch holds GM ≥ 4.3 dB for the mode anywhere
61–83 Hz.

**First trial table** (`hardware/vendor/technosoft/az_setup_trial_x05_n72_lp58.json`, git-ignored;
the normal setup plus): P and speed gains at ×0.5 — KPP 187, KIP 0, KPS 20,405 / SFTKPS 4,
KIS 2,974, KFFA 28,001 / SFTAFFW 9 (100 % at J 0.387); `IQREF_BQ_INI` 0x080D = 2; BQ1 notch
72 Hz Q 2.08 at 0xBF00 (A1 0xBFD05ACD, A2 0x3F4F510C, B0 = B2 0x3F67A886, B1 = A1); BQ2
low-pass 58 Hz Q 0.707 at 0xBF0C (A1 0xBFBF092D, A2 0x3F18ED23, B0 = B2 0x3CD6D645, B1
0x3D56D645). 457 words, 0x7D55–0x7F1D, checksum 0x9683. Model: PM 46.8°, GM 17.6 dB, Ms 2.1 dB.
Plan: `tml_eeprom_write.py write-setup` dry run, write, power cycle, `verify`, enable, hold and
listen, a recorded slow jog, one moving measurement; then the full set the same way. The normal
table (az_setup_ZR3466.json) restores it.

### Retuning for the C8 (plan)

The C8 goes on as the dummy does, cantilevered from the el arm, ~4″ further out (≈10″ from az);
the el arm slides sideways to put the combined CG over az. Estimate: C8 with camera, filter
wheel, focuser and dovetail ≈ 7.5 kg, plus the shifted arm: **added J ≈ 0.8–1.1 kg·m² with an
8 kg arm (shifted ≈ 9″), 1.4–1.8 with a 4 kg arm (≈ 19″)**, against ≈ 0.1 for the dummy's
weights; el from zenith to horizon changes it by only ~0.1. A heavier counterweight closer in
gives less inertia.

With the same spring the extra payload barely moves the ~72 Hz resonance (set by the light
encoder side, ≈ 0.09 kg·m²) but drops the antiresonance (34 Hz on the dummy → ~19 Hz at 1 kg·m²,
~15 Hz at 1.5), and fixed gains lose low-frequency damping. The dummy trial set would fall to
PM 21° / Ms 9 dB at 1 kg·m² and 10° / 16 dB at 1.5: the danger with the C8 is slow ringing,
worse than seen so far, not a squeal.

**Interim set for the first power-up with the C8** (`az_setup_interim_c8.json`, git-ignored),
chosen to hold across payload J 0.3–2.2 kg·m², spring 14,000 and 9,800 N·m/rad, ζ 0.06–0.12:
kv 10, speed integral corner 1.0 /s, kp 2.1 /s, KIP 0, feedforward 100 % at J 0.8 (~2× on the
dummy: tracking only), notch 60 Hz Q 1, low-pass 40 Hz. Registers: KPP 70, KIP 0, KPS 23,179 /
SFTKPS 4, KIS 382, KFFA 28,974 / SFTAFFW 10, 0x080D = 2; checksum 0x8D5B. Model, worst case
over that range: PM 51°, GM 9.6 dB, Ms 3.5 dB (crossover 4 Hz on the dummy, 0.8 Hz at 2.2).
It holds and moves but is soft and sluggish: for measuring, not tracking. Not modelled: the
C8's own modes (dovetail, tube; maybe 20–50 Hz) and bending of the shifted arm, which the
40 Hz low-pass partly covers.

Procedure:
1. Before mounting, write the interim table and power-cycle; check it holds on the dummy.
2. Mount the C8 and balance el (el held or braked during az work).
3. Enable az: hold and listen, then a short recorded slow jog, as after every change.
4. Moving measurements with el near the horizon and near the zenith.
5. Fit, design for the worst case across el, check margins; a ×0.5 trial table, then the full
   set, each by EEPROM write and power cycle.
6. Review the following-error and runaway limits for the heavier load.

## el: Teknic Hudson M-2321P-LN-16D + Bell-Everman ServoBelt 5:1 + Renishaw RGH41

| Setting | Value | Source |
|---|---|---|
| Motor type | brushless PMSM, rotary, sinusoidal | |
| Part number | M-2321**P**-L**N**-**16D**: NEMA 23, stack 2, winding 1; Molex Mini-Fit Jr pigtail, parallel winding; standard shaft; IP41; 16,000 counts/rev (4000 lines) differential | Hudson manual, p. 22 |
| Pole pairs | 4 (8 poles) | Hudson manual; archive `pp` |
| Torque constant | 0.100 N·m/A (14.2 oz-in/A); the archive used 0.0965 | Hudson manual, p. 23; archive `K` |
| Back-EMF | 11.65 V peak per 1000 rpm | Hudson manual |
| Resistance, phase-phase | 0.62 Ω (identified 0.68 Ω) | Hudson manual; archive `R_line` |
| Inductance, phase-phase | 0.92 mH (identified 0.75 mH) | Hudson manual; archive `L_line` |
| Rotor inertia | 4.8e-6 kg·m² | archive `Jm` (not in the manual) |
| Peak current | 10 A, as in the archive's `ImaxM` | archive. At 48 V the bus is no limit: 0.62 Ω, about 3900 rpm with no load (11.65 V peak per 1000 rpm), about 790 rpm at the load |
| Start current | 4 A, as the archive's `MAX_CURRENT` (a/b initial positioning, if used) | |
| Connector limit | the Molex Mini-Fit Jr limits continuous current to 10 A rms | Hudson manual |
| Transmission | 5 motor revolutions : 1 load revolution | archive |
| Motor encoder | 4000 lines (16,000 counts), differential A/B; index single-ended | Hudson manual (ENC I comes from a 74HC14) |
| Load encoder | Renishaw RGH41 + REE2000, 6,419,975 lines/rev, RS-422 | archive (Feedback 1 in the CAN setup) |
| **Halls** | **yes:** every Hudson has optical commutation sensors, 120° spaced, 5 V TTL totem-pole outputs (10 mA), on pigtail pins 3/4/5 | Hudson manual, pp. 15, 17 |

Hudson pigtail (Molex Mini-Fit Jr, 16 positions) → iPOS:

| Pin | Hudson signal | iPOS |
|---|---|---|
| 9, 10, 11 | PHASE R, PHASE S, PHASE T | J2 A, B, C. Order: checked when the Hall case is found (the Hall sequence against the encoder) |
| 3 / 4 / 5 | COMM S-T / R-S / T-R | J2 Hall 1–3, any order: HALLCASE takes care of it |
| 12 / 7 | +5 V IN / GND | J2 or J3 +5 V and GND (180 mA) |
| 15, 8 / 14, 16 / 13 | ENC A, A~ / ENC B, B~ / ENC I | J3 A1±, B1±, Z1+. The index is single-ended: with differential A/B, check how the drive wants Z1−, or leave the index unused |
| 1, 6 | phase and logic cable drains | shield / PE, as in the iPOS manual |

Teknic's convention: wired correctly, the encoder counts up when the shaft turns CCW (looking
into the shaft), and the Hall codes then run 100, 101, 001, 011, 010, 110. If the counts go the
other way, swap A and A~.

**Layout: as the CAN setup had it** (`maxmount_el_celestron`: *LoadPosition = Incremental
Encoder on Feedback 1*, *MotorPosition = Incremental Encoder on Feedback 2*):
- **load encoder** (Renishaw RGH41 + REE2000, RS-422) on **J3, Feedback #1**: A1±, B1±, and its
  reference mark on Z1± (for homing el later);
- **motor encoder** (Hudson, differential A/B) on **J4, Feedback #2**, which takes only
  differential incremental signals. Its index is single-ended: leave it unconnected;
- Halls on J2 (not used while the setup starts with a/b);
- dual loop: commutation from the motor encoder, position on the load.

The registers for this layout come from the CAN setup (SCR 0x2940, OSR 0x7086 with "position
sensor on load"), including bits the register manual calls reserved. The reverse layout would
need register values nobody has verified, so keep this one.

**Setup:** as for az, without EasyMotion. The el rules are in `build_bxcat_setup.py --axis el`
(registers, a/b start at 4 A as in the CAN setup, ENCRES 4000, no brake; everything else from
`maxmount_el_celestron`, which keeps its current loop, its position PID without a speed loop,
MECRESL 16,000, TRANSMISSION and the 5:1 gear). A preview built on ZR3466's table is
`vendor/technosoft/el_setup_preview.json`.
1. Swap the drives (same J8 and EtherCAT cables). The rotary switches can stay at 0: maxmount
   addresses drives by their position on the bus, and the serial tools find the axis ID.
2. Back up the el drive (`tml_serial_read.py --full`) and check its firmware and table.
3. Build the el table on that backup and review the `.md`; write it, power-cycle, `verify`.
4. Erase the previous owner's TML program if it has one.
5. `SYS=config/systems/bench-el/system.yaml`: check the bus reaches OP with the dual-loop
   descriptor (motor encoder 0x2088 and touch probe 2 mapped).
6. Encoder test, by hand (no motor phases): the load counts (0x6064, 25,679,900 per load
   revolution expected) and the motor counts (0x2088, 80,000 per load revolution), their
   directions (they must agree with the transmission's sign), and the load encoder's reference
   mark.
7. Motor connected, reduced limits first; the a/b start moves the motor up to 45° (9° at the
   load): balance el, or keep it clear.

The Hall start needs HALLCASE and Pos_Hall_Offset as described for az.

**Commutation:** sinusoidal, **start with Halls**. The Hudson has Halls, so no motion-based
phasing is needed. Six-step (Hall-only) commutation also works with a Hudson, but
gives more torque ripple; use the encoder-based sinusoidal mode.

**Checks:** as for az, plus the load encoder's resolution and direction (the transmission sign
must make motor and load agree).

**Control: the inertia ratio decides the structure.**
- The motor's rotor, reflected through 5:1, is 4.8e-6 × 25 = 1.2e-4 kg·m², about 2000 times less
  than the C8 side (≈ 0.25 kg·m²).
- A speed loop closed on the motor encoder therefore sees almost only the motor. At any gain
  that does something useful at the load, it crosses over far above what a 1 ms loop allows,
  and the 4000-line encoder (16″ of load angle per count) turns it into torque noise.
- Close the loops on the **load** encoder instead. The archive did this: position control
  without a speed loop (PID), on the load. Start from its values, with the 400 Hz low-pass
  BiQuad.

**Later:**
- Frequency response gives the belt's stiffness, which is not yet known. The simulator assumes
  a 40 Hz load antiresonance and a resonance near 1.8 kHz.
- Design then proposes gains with the speed loop on the load encoder. In the simulator: a 52 Hz
  speed loop, 47° phase margin.

### el on CAN: MY-CAN-STO results (2026-12-17/18)

el was run on its original **iPOS4808 MY-CAN-STO** (CANopen) instead of the BX-CAT, with a
balanced-ish dummy load in place of the C8. The CANopen/PVT backend design and the raw survey
are in `docs/design.md` ("CANopen backend with drive-side PVT"); this section is the axis record.

| Item | Value |
|---|---|
| Drive | iPOS4808 MY-CAN-STO, firmware F514K, CANopen node 2, 1 Mbit/s; serial axis ID 0x20 |
| Pi interface | Innomaker USB2CAN-C (gs_usb) as `can0`, `txqueuelen 100`; RS-232 on `/dev/ttyUSB0` at 115200 (`--fast`, SCIBR) |
| Load encoder | 25,679,900 counts/rev = 71,333 counts/° = 0.05″/count; incremental, **no reference mark: zero each session** |
| Zero, 2026-12-18 | el horizontal (set by eye) = 4533 counts (`vendor/technosoft/el_zero_20261218.json`) |
| Range used | ±10° about horizontal (user's limit); avoid the ~20° tape blank |
| Gear, Kt | 5:1; 0.0965 N·m/A at the motor (0.48 N·m/A at the load); current 0.61 mA per unit (Ipeak 20 A) |

**Gains** (position PID on the load encoder, 1 ms; KPP/SFT, KIP/SFT, KDP/SFT, KDFP; written to
**RAM only** over RS-232, so a power cycle brings back the EEPROM set):

| Set | KPP | KIP | KDP | KDFP | Notes |
|---|---|---|---|---|---|
| EEPROM (archived CAN setup) | 19700/2 | 7002/0 | 24140/5 | — | model-unstable at J 0.15 |
| 5 Hz | 11329/0 | 161/0 | 21029/3 | 16221 | first CAN moves (12-17/18) |
| **8 Hz (in use)** | 25489/0 | 542/0 | 31544/3 | 16221 | model-stable to J ≈ 0.5–0.7, unstable at 1.0; C8 J estimated 0.25–0.35 |

Profile-position parameters (RAM): 0x6081 = 2337442 (0.5 °/s), 0x6083 = 4675 (1 °/s²),
0x6085 = 23374 (5 °/s² quick stop). Scripts check 0x6081 to detect a power cycle.

**Small moves and slow tracking** (near horizontal):

| | 5 Hz | 8 Hz |
|---|---|---|
| ±0.5°, ±2° at 0.5 °/s: start lag | 35–64″ | 15–25″ |
| settle | ≈ 0.9 s | 0.1–0.2 s, end within ±0.25″ |
| sidereal (15″/s) rms | 0.38–0.52″ | 0.18–0.35″ |
| 150″/s rms | ≈ 2″ | ≈ 1.5″ |

One 10 Hz ±45″ burst in the first 8 Hz run was traced to walking on the porch; the repeat
was clean. The start lag is Coulomb friction (fit 0.12–0.19 N·m, position-dependent) against a
slow integral (the fit prefers ki × 0.25–0.35): friction feedforward is the remedy, not
acceleration feedforward.

**Larger moves, 8 Hz, profile position, −8° → −8° + d and back** (`mycan_el_bigmoves_20261218.json`;
command = drive demand 0x6062, following error 0x60F4 at 2 ms):

| Speed | d | Constant-speed rms | Peak | Settle to < 1″ | Final |
|---|---|---|---|---|---|
| sidereal 15″/s | 0.125° | 0.41–0.46″ (≈ 0.37″ friction lag) | 2.2″ | immediate | ≤ 0.04″ |
| 60″/s | 0.5° | 0.75–0.89″ | 5.1″ | 0.35–0.44 s | ≤ 0.12″ |
| 180″/s | 1° | 1.8–2.1″ | 10″ | 0.39–0.43 s | ≤ 0.06″ |
| 0.25 °/s | 3° | 3.6–4.3″ | 16–26″ | 0.40 s | ≤ 0.05″ |
| 1 °/s | 8° | 6.4–8.1″ | 26–50″ | 0.31–0.38 s | ≤ 0.06″ |
| 2 °/s | 10° | 10.9–11.8″ | 45–56″ | 0.33–0.43 s | ≤ 0.07″ |

**Position-dependent error.** At 60–900″/s most of the error is a bumpy pattern tied to el
position, with bumps roughly 0.3–0.4° apart (20 s at 60″/s, 7 s at 180″/s). It is not a clean
periodic signal: fitted one period at a time over the 0.25 °/s cruise, the best period is
0.38°, and the phase wanders by about 120°.

Within this session the pattern repeats by position:
- **Up against down at the same speed,** with slow trends removed and multiplied by the
  direction of travel, the patterns correlate +0.83 at 60″/s, +0.88 at 180″/s and +0.87 at
  900″/s.
- **Subtracting the up run's pattern** from the down run takes it from 0.76″ to 0.43″ rms at
  60″/s, and from 3.1″ to 1.7″ at 900″/s.
- **It flips sign with direction.** That suggests drag that changes with position (belt mesh,
  pulley runout) rather than cogging, which would push the same way in both directions.
- **At 1–2 °/s** the pattern is at 3–6 Hz, near the loop bandwidth. The loop's lag shifts it in
  opposite directions going up and going down, and the two no longer match (correlation +0.03
  and −0.62). So a correction table must hold torque, applied as current feedforward. A table
  of following error would not work.

The pattern costs under about 2″ rms up to 180″/s. It is a candidate for a torque table only if
full-range current sweeps (60–180″/s, both directions) agree across days and with the C8 on.
At 1–2 °/s short 20–50″ spikes also appear during cruise. (Analysis: offline, from this log,
2026-12-18.)

**PVT over CAN** (host-streamed, relative, 20 ms points, +0.3° and back at 0.2 °/s): all points
accepted with the integrity check on; demand matches the plan to 1.2 counts rms in drive-clock
(0x1013) time; following error peaks +14″/−16″ (model +17″/−31″), 4–5″ rms at 720″/s;
returned to exactly 0 counts of demand.

**Imbalance and friction** (0.25 °/s sweep over ±1.5° near −4.5°, motor current over RS-232):
- holding torque **0.34 N·m** at the load (−0.71 A), pulling toward increasing counts;
- moving friction **0.38 N·m** (0.79 A); both nearly constant over the 3°;
- so stiction holds stationary el, but a released, settling el can slide: after a power-off
  quick stop it slid 0.21°. **Rebalance el** (≈ 1 kg at 3.5 cm), and again with the C8; repeat
  the sweep to confirm.

**Stops** (no brake on el):
- Life guarding 100 ms × 3: the drive faulted 306 ms after the Pi stopped guarding; power off.
- Quick stop with 0x605A = 2 (default): power off within 29 ms → el free.
- Quick stop with **0x605A = 6**: stays powered in quick stop active, holding (−1 count after
  2.5 s); 0x0F resumes. Use this for host aborts. Faults and STO always release the axis.

**Open for el:** rebalance and repeat the imbalance sweep; communication loss with 0x6007 = 3
(quick stop, holding); friction feedforward; full-range current sweeps to test whether the position-dependent error repeats; C8 attach with session
limits (software limits, following-error abort 0.5°, current limit 4 A); store the 8 Hz gains in
EEPROM once settled for the C8.

## The drive's data logger (decoded 2026-12-18, not yet run)

The iPOS drives can record chosen variables into their own RAM, sampled by the drive at the
position-loop rate (1 kHz) or the current-loop rate (10 kHz). Read back afterwards, the record has exact
timing, which neither CAN TPDOs nor RS-232 polling give. EasyMotion's Logger view uses this.

**How the procedure was decoded:** static reading of EasyMotion Studio II's `ESM_Model.dll`
(`LoggerHelper`: StartLoggerRecord, EndRecord, ReadLoggerPoint, GetCurvePoints,
ChangeMemBufferSettings), the TML help (the STARTLOG/STOPLOG binary-code tables) and the F514K
variable table. No vendor code was run.

**The procedure:**

- **Buffer.** A block of drive RAM starting at B, with B a multiple of 4. It holds a header,
  then the samples:

  | Word | Content |
  |---|---|
  | B+0 | points still to take: N when set up, **counted down by the drive** |
  | B+1 | 1 (meaning unknown; EasyMotion always writes 1) |
  | B+2 | skip: one sample every *skip* loop periods |
  | B+3 | B + 5 + nw: where the samples start (nw = words per point) |
  | B+4 … | the address of each logged word (a 32-bit variable takes addr and addr+1), then 0 |
  | B+5+nw … | the samples, point after point: point i at B + 5 + nw + i·nw |

- **Start.** Write `LOG_PTR` (0x0365) = B + source, where source 1 is the position/speed loop
  (1 kHz) and source 2 the current loop (10 kHz). This was measured on el on 2026-12-19; the
  decode had guessed them the other way round. TML's `STARTLOG n` is the same operation: its binary code
  is SRB 0x0365, AND 0x7FFC, OR n. So `LOG_PTR` is EasyMotion's (name-obfuscated) variable.
- **Progress.** Read B+0: N − [B+0] points are done. EasyMotion reads points while logging
  runs and finishes at [B+0] = 0.
- **Stop.** Write `LOG_PTR` = 0. EasyMotion's EndRecord does this, and so does STOPLOG
  (SRB 0x0365, 0x7FFC, 0).
- **Time axis.** EasyMotion's "AquisitionTime" (address 0xFFFF in its logger files) is computed
  on the host as i × skip × loop period. It is not logged.

**Where the buffer goes on el (F514K):**

- RAM is 0xC000–0xFFFF; EasyMotion's product file gives RAMStart 0xC000 and RAMSize 0x4000.
- No firmware variables are at 0xC000 or above.
- The PVT buffer is at 0xC000 and takes 9 words × 0x2073 points, which is 0xC000–0xC086 at
  mount-rt's capacity of 15.
- The cam area starts at 0xCE00; el uses no cams.
- So B = 0xC100 leaves about 16,100 words. EasyMotion's own default for this drive is 2600 points
  of 6 words, which spans the same area.
- At 1 kHz this gives about 3.2 s of 5 words (ATIME, APOS, IQREF) or 5.4 s of 3 words
  (APOS, IQREF).

**Tool:** `tools/tml_logger.py` (RS-232, F514K only).
- Without `--yes` it only reads: `LOG_PTR`, `PVTBUFBEGIN` (0x0864) and `PVTBUFLEN` (0x0865), and
  prints the plan.
- With `--yes` it:
  - checks that the buffer is aligned, lies in RAM and misses the PVT buffer, and refuses if
    `LOG_PTR` is not 0;
  - writes and reads back the header;
  - starts the logger and follows the countdown;
  - writes `LOG_PTR` = 0 and reads the samples.
- It has been tested only against a simulated drive that behaves as decoded above.

**First test (reads, then RAM writes only; axis disabled; no motion; needs a go-ahead):**
`--vars ATIME APOS --points 200 --yes`, then the same with `--source current`. This should
answer five questions:
1. Does the header take?
2. Does B+0 count down?
3. Does the drive clear `LOG_PTR` by itself at the end?
4. Do the ATIME steps equal skip at source 2?
5. At source 1, the steps give the current-loop rate as a fraction of the position loop.

**Results, 2026-12-19** (el; logger output in `hardware/vendor/technosoft/logger_20261219-*`):
- **Disabled:** the header takes and `LOG_PTR` reads back B+2 (or B+1), but the drive takes **no
  samples** at either source: B+0 stays 200. The logger runs only with the power stage on.
- **Enabled, holding** (at source 2, 200 points): over RS-232, and through mount-rt over CAN
  (header written while disabled, started while enabled). Both took 200 points.
  1. The header takes.
  2. B+0 counts down.
  3. The drive does **not** clear `LOG_PTR` at the end: the tools stop it with `LOG_PTR` = 0.
  4. **ATIME steps 1 every 10 samples** (179 zeros, 20 ones). ATIME counts about 1 ms (248
     counts in about 0.24 s, read over RS-232). So source 2 samples at about **10 kHz**: the
     current loop. 200 points is 20 ms.
  5. **Source 1** (second hold, same two paths): ATIME steps exactly 1 per point, so source 1 is
     the **1 kHz position loop**. The decode had the two the other way round: fixed in
     `drivelog.py` (`SOURCES`, `PERIOD_S`) and the tools. No phasing search at this enable (el
     −2.1178° before and after; −2.1176° after disabling).
- 32-bit samples are low word first: ATIME and APOS read sensibly (APOS −167,373 counts, about
  −2.35° on the load scale; mount-rt showed −2.41° with its own zero).
- The enable started el's **a/b phasing search** (first enable after the drive powered up):
  el went from −0.06° to +3.54°, then to −2.41° in about 3 s before OperationEnabled. Holding
  error after that was 0.25–0.5″. After disabling, el sagged 0.29° in 1 s and kept creeping
  (about 0.002°/10 s): imbalance, no brake. `bench_el_can.py` now reads el's position after
  enabling and aborts if the search left it outside the window.

**Not yet known:**
- what B+1 means;

**Through mount-rt (EtherCAT or CAN):** `tools/drive_logger.py`. It uses
`svc/src/maxmount_svc/drivelog.py`, which `tools/tml_logger.py` shares, and drivemem's
0x2064/0x2065/0x2066 service SDOs.
- **Header:** written only with the axis disabled, as for any drive-memory write.
- **Start and stop:** allowed while the axis is enabled, through the drive descriptors' service
  rule `while_enabled: {after: 0x2064, values: [0x03650084]}`. mount-rt accepts a 0x2065 write
  on an enabled axis only if the last 0x2064 it wrote there selects `LOG_PTR`, as a 16-bit data
  word with no auto-increment. Because mount-rt checks the selection it actually last wrote, a
  select from another client between the two SDOs gets the write refused, not misdirected.
  For writes with the axis disabled the old hazard remains (Hall check notes above): the two
  SDOs are still separate requests.
- **So a record can start in the middle of a move:** set up while disabled (`--setup-only`),
  enable and move, then `--start-only`.
- **Tested in simulation:** the simulated drive memory and the simulated CANopen node implement
  the logger as decoded above. Tested over the CAN backend while moving (rt test
  `DataLoggerOverServiceSdoWhileMoving`) and end to end through mount-rt
  (`svc/tests/test_drivelog.py`).
- **Read-back cost on CAN:** two SDOs per two words, so about 15–30 s per 10,000 words.
  Auto-increment reads would halve that, but they are not yet tried on the drive.

## First bench session: el on CAN (mount-rt's CANopen backend)

Each step is one `tools/bench_el_can.py` command, run on the Pi from the repository with
`svc/.venv/bin/python`. Results are saved in `~/.local/state/maxmount/bench/` (JSON, and NPZ for
traces). Steps marked **go-ahead** write to the drive or move el: run them only with the user's
explicit go-ahead for that step, with the E-stop at hand.

| # | Step | Drive | Pass when |
|---|---|---|---|
| 0 | Build on the Pi: mount-rt (with Zenoh and the capabilities), `canopen-node-sim`, tests | — | builds; `preflight` lists them |
| 1 | `preflight` | reads only (listens on can0) | can0 up, 1 Mbit/s, ERROR-ACTIVE, txqueuelen ≥ 100; no mount-rt running |
| 2 | `rehearse --setup-vcan` | **none**: vcan0 and `canopen-node-sim` | SocketCAN tests pass; moves and a ±2° sweep complete without an abort; a simulated drive power cycle while enabled faults el, and FaultReset clears the fault and leaves el disabled (mount-rt never re-enables an axis by itself) |
| 3 | `logger --yes` (**go-ahead given 2026-12-18; done 2026-12-19**: no samples while disabled; run again enabled, see the results under "The drive's data logger") | RAM 0xC100–0xC17C and `LOG_PTR`; disabled | the five questions in "The drive's data logger" answered |
| 4 | `monitor --yes` (**go-ahead**) | start-up table into RAM (PDOs, mode 7, PVT, 0x605A = 6, 0x6007 = 1, guarding); never enabled | no alarm lines; statusword and position plausible |
| 4a | `range LO HI` (optional; after checking the mount by eye) | none: writes `config/systems/bench-el-can-session/system.yaml` (git-ignored), bench-el-can with el limited to LO..HI | the range keeps the readhead off the tape blank; then use that file below (`SYS=…` and `--system …`) |
| 5 | `SYS=config/systems/bench-el-can/system.yaml tools/mm start rt`, then `moves --yes` (**go-ahead**) | enables el; moves of ±0.1° and ±0.5°, then constant rates of 15–900″/s, up to 2° from where el stands | no abort; **el went up on the first +0.1° move** (else `invert: true`); following errors close to the profile-position table above |
| 6 | `sweep --yes` (**go-ahead**; default 180″/s over the whole range: about 13 min at ±9.5°, about 1 h for 90°; `--from`/`--to` for part, `--speeds 900` for a quick survey) | enables el, full-range constant-speed passes recording motor current | no abort; friction and imbalance agree with the earlier sweep |
| 7 | Later sessions: `sweep --yes --compare <earlier output>` | as 6 | the torque patterns correlate across sessions: only then is a position-indexed torque table worth building |

Not in the script (manual, separate go-aheads): communication loss with 0x6007 = 3; the
imbalance sweep after rebalancing; the 8 Hz gains into EEPROM.

**Aborts:** `moves` and `sweep` quick-stop el if any of these happen:
- a mount-rt following-error trip;
- a drive fault;
- a drive following error over `--abort-arcsec` (120″).

**First enable after the drive powers up:** the a/b phasing search moves el, up to 9° at the
load (2026-12-19: +3.5°, then −2.4°). Keep clear of el and start well inside the range.
Later enables keep the phasing until the drive resets.

After a quick stop el stays powered and holding (0x605A = 6). The scripts disable el only at
rest. Every commanded position stays 0.5° inside the system's el limits: ±10° in
bench-el-can, or the session range from `range`.

**Bench session 2026-12-19 (mount-rt on CAN, `tools/bench_el_can.py`):** preflight and the vcan
rehearsal passed; `monitor` clean; `moves` from −2.11°: following error (0x60F4) rms 0.16–0.20″ at
15″/s, 0.32–0.38″ at 180″/s, 0.7″ at 900″/s, peaks ≤ 3.1″; ±0.5° steps 0.7–0.8″ rms. `sweep`
−9.5° to +9.5° and back at 180″/s, no abort: following error 0.25″ rms, peak 1.3″. Motor current
(0x6077 is drive units, 1638 per A, not per mille of rated): up +0.24 A, down −1.62 A, so
friction 0.93 A and imbalance −0.69 A (−0.71 A near −4.5° before). After removing trends
over 0.6°, the current pattern (0.10–0.12 A rms, peaks 0.5–0.7 A) **repeats between up and down
with the same sign** (correlation +0.88): a position-dependent torque, not a drag. Its strongest
period is **0.37°** (then 0.68°). el's direction (`invert:`) is still to check by eye.

**Repeatability, same day** (drive logger through mount-rt at 1 kHz ÷ 5 or ÷ 25: APOS, IQ,
IQREF, POSERR; −6.5° to −2.0°, 900″/s and 180″/s, up and down, twice each; then the sweep
again with `--compare`):
- **Within a series it repeats closely:** records minutes apart correlate +0.92 to +0.98, up vs
  down included (the same sign: a torque set by position, not a drag). The position error's
  pattern does not repeat (0.15–0.4″ rms, mostly noise).
- **Between series it repeats only in part:** +0.4 to +0.8. The second sweep against the first
  over the 19°: +0.77 up, +0.75 down. Used as a table, the first would cut the second's
  pattern from 0.167 to 0.107 A rms (35 %).
- **The largest features are where el has rested.** Pattern rms in 0.5° bins:
  - −2.0° (where el was parked most of the day): 0.37 A in the first sweep, 0.50 A in the
    second;
  - −6.5° (where the logged passes stopped and disabled el, between the sweeps): a new 0.28 A
    feature;
  - away from rest positions: 0.03–0.07 A, correlating only +0.4 to +0.7 between sweeps.

  The sweep ends (±9.5°) are larger too, but they include the turn-around. So most of the
  "position-dependent" torque looks like a rest mark: something that builds up where el sits,
  such as lubricant squeezed out of a contact or the belt taking a set. A fixed table would
  not track it. **To confirm:** park el at a fresh angle (e.g. +5°) for a set time, then sweep
  through it.
- Mount-rt's position and the drive's APOS differ by 0.064° (mount-rt −2.4099° vs APOS
  −2.3463°): shift one to compare the logger with telemetry.
- **Disabling el away from horizontal can let it slide.** Disabled at −6.5°, el slid 1.38° in
  under 1 s once, and another time 0.26°, then on to about 1.5° in the next minute. Two other
  times it slid 0.10°. At −2.0° it slid ≤ 0.03°. The imbalance (−0.69 A) is close to the
  friction (0.93 A), so stiction decides. Disable only near −2°, and rebalance.

## Next bench session: az and el together (bench-mixed), az braked

`config/systems/bench-mixed/system.yaml`: az on the BX-CAT over EtherCAT (eth0), el on the
MY-CAN-STO over CAN (can0), one mount-rt. az stays **disabled**: the steps below never enable
it (az's own steps come later, each with a go-ahead). With its brake released (as on
2026-12-19) a disabled az turns freely: nothing holds it, but its encoder still counts. `tools/bench_el_can.py` with `--system config/systems/bench-mixed/system.yaml`:

| # | Step | Drive | Pass when |
|---|---|---|---|
| 1 | `preflight` | reads only | the EtherCAT link has carrier; can0 as before |
| 2 | `monitor --yes` (**go-ahead**) | start-up tables to RAM on both drives; never enabled | az at OP with distributed clocks, el operational; no lost frames, no alarms; az's brake state (0x2102) as expected |
| 3 | `SYS=… tools/mm start`, level el with a bubble level, then `zero --yes` (or Drives → Reference → Set position here) | none (mount-rt only) | el reads 0.000° |
| 4 | `moves --yes` (**go-ahead**) | enables el only | as on bench-el-can, with EtherCAT cycling: no lost frames or overruns |

**el's zero** is a manual reference (mount-rt's SetPosition): el has no reference mark. It
lasts until mount-rt restarts or the drive restarts (then mount-rt drops it and el reports not
homed). The phasing search at the first enable moves el, but the encoder counts it, so a zero
latched before then stays right. The pointing model refines the zero later; a bubble level
puts it within a few arcminutes.

**Bench session 2026-12-19, evening (bench-mixed):** preflight clean; `monitor` clean on both
buses (az's EtherCAT at OP, el's CAN; 20,566 cycles, no overruns or lost frames, worst latency
33 µs); keep-out active (site from the GNSS fix). az disabled with its brake released, not yet
homed, so the keep-out's az is relative to az's power-up position. el **rebalanced** and
levelled by the user, then latched as 0 (`zero`). `moves` with EtherCAT cycling: following
error 0.2–0.6″ rms (peak 4.7″ on the slow reversal), no overruns or lost frames, worst latency
86 µs. From the moves' currents the imbalance is now −0.34 to −0.45 A (was −0.69 A) and
friction about 0.7 A. **Direction: `invert: true`.** A 0.1° move was misjudged as up; a move to
+20° later that evening put el at −20° (seen by the user), so with `invert: false` mount-rt's el
increased downward. Every el angle and sign in the el notes before this line is in that
mirrored frame: the imbalance pulls el *down* (disabled, it crept down 0.11° and 0.14°).

**az homed, same evening.** With `--probe-watch` and az turned by hand across its mark, the mark
latched at −29.43° in the power-up frame. The user's estimate (az ≈ 170° true at −5.67°) puts
it at 146.2° true: `home_deg: 146.2` in bench-mixed, good to a few degrees until the pointing
model refines it. First Home: az's first enable ran the motor-start search, which left az
20.8° from where it was, so the hint was 20° stale and homing stopped with "the mark is not
where the hint puts it" (as designed: no wrong turn). The second Home (no new search) found
the mark: offset +175.63°. mount-rt now corrects the hint by how far the axis moved between
Home and Operation Enabled. **Still to do:** place the cable wrap's neutral in the true-az
frame (the soft limits ±270° assume it is at az 0); until then keep az moves short.

## After commissioning, in maxmount

**1. Drive memory map.** maxmount reads the drive's BiQuad filters and loop gains from its
data memory (objects 0x2064/0x2066, P091.064 §16.2) and, for a notches-off measurement, writes
them. The CoE manual does not list the variables' addresses: they depend on the firmware. The
descriptor `config/drives/technosoft_ipos4808_bx_cat*.yaml` (`memory:`) carries the addresses
of the BX-CAT firmware F515K, taken from its variable table
(`hardware/easymotion/bx-cat-f515k/`, from an EasyMotion Studio II project of a factory-set
drive), with `verified: false`, which allows reading only. On F6CBI the gain addresses are
confirmed by the drive's own setup table (above); the BiQuad addresses are not, and the filters
themselves may be missing from this firmware. To verify them on the drive:
- With mount-rt running, use **Drives → Frequency response → Read drive filters** for each axis.
  A drive with its factory setup shows one speed-reference filter (BQ1, a 400 Hz low-pass,
  Q 0.707), no current-reference filters, and gains KPP 24046, KIP 19237, KPS 26717, KIS 32061
  (0x5DEE, 0x4B25, 0x685D, 0x7D3D). A configured drive shows its setup's filters and gains
  instead (compare with the setup's review file). Garbage, unstable filters or an implausible
  count mean the addresses differ. The az setup has no BiQuads (the F515E format has none):
  its filters read zero until mount-rt writes some.
- Then load a notch and measure (Frequency response): a dip at the notch shows the filters run.
  If they do not, the notches go in mount-rt's command path instead.
- If it agrees, set `verified: true` in both BX-CAT descriptors.

The BiQuads BQ1..BQ10 are shared: `SPDREF_BQ_INI` (0x080C) of them filter the speed reference,
from BQ1, and `IQREF_BQ_INI` (0x080D) the current reference. Put the notches on the current
reference. Notches off bypasses current-reference notches only, and refuses when both chains
have filters, because which slots the current-reference ones then use is not documented.

mount-rt allows only data memory, never EEPROM or program memory, and writes only while the
axis is disabled (the descriptor's `service_sdo` list). Changes stay in RAM: a drive reset or
power cycle reloads the setup from EEPROM.

**2. Fill in `config/systems/maxmount-reference/system.yaml`:**
- `counts_per_rev` for each axis, in drive position units per load revolution:
  - az: the ADRT's interpolated sin/cos counts;
  - el: 6,419,975 × 4 = 25,679,900 (load encoder).
- `torque_nm_per_unit` (already filled in, marked *verify*). One unit of 0x6077 is
  2 × Ipeak / 65520 A, with Ipeak = 20 A on this drive (0.61 mA per unit):
  - az: × 0.75 N·m/A ≈ 4.58e-4 N·m;
  - el: × 0.100 N·m/A × 5 ≈ 3.05e-4 N·m at the load, ignoring belt losses.

  Check one point: hold a known torque, for example a weight on an arm, and compare.
- el: `motor_counts_per_rev` 80000 (already set). The dual-loop descriptor
  `technosoft_ipos4808_bx_cat_dual` maps 0x2088 (the motor encoder). Confirm 0x2088 is
  mappable on this firmware with `slaveinfo -sdo` first.

**3. Homing** (`axes[].homing` in the system file; Drives → Home). mount-rt homes the axis
itself in CSP: the drive's own homing modes are TML routines that EasyMotion downloads with an
application, and these drives do not have them.

**az: the encoder ring's reference mark alone** (`flag: none`). az has no flag and no limit
switches. Its mark repeats every turn, while the cable wrap spans ±270°, so a position hint
picks the turn:
- **The hint:** while az is homed, mount-rt saves its position (on change: at once at rest, at
  most once a second while moving) to `~/.local/state/maxmount/<system>-az-position.yaml`. The
  ADRT's brake holds az while it is off, so at the next start that position is still right.
  Without a saved position, or if az was moved by hand, give an approximate az in the Home
  panel. mount-rt refuses to home with no hint at all.
- **Sequence:** az heads for the mark nearest the hint (the nearest within the soft limits),
  fast, with touch probe 2 armed on the zero impulse. It must find the mark within
  `hint_tolerance_deg` (default 10°) of where the hint puts it. Otherwise it stops and keeps
  the old frame: the hint is wrong, and guessing a turn could wind the cable wrap past its end.
  It then backs off and crosses the mark again slowly in the `approach` direction, for a
  repeatable latch. That mark becomes `home_deg`, plus the turn the hint chose.
- **Margin:** a wrong turn passes the check only if az moved by a whole turn, give or take the
  tolerance, while mount-rt was not running. Keep `hint_tolerance_deg` small; 10° allows for
  the last save while moving.
- **Wiring:** the ring's reference mark on Feedback #1, Z1± (J3). The CAN setup used it through
  the touch probe too: its control panel watched 0x60B8–0x60BA.

**To a flag** (any other axis with a flag; not az). Sequence:
1. A fast search for the flag edge. The flag is a vane active on one side of its edge (a half circle
   on a rotary axis), so its state says which way the edge is and the search never runs into a
   cable wrap.
2. Back off to the inactive side.
3. A slow approach into the flag. With `capture: touch_probe`, touch probe 1 latches the edge in
   the drive; with `poll`, the edge is read from 0x60FD every cycle.
4. With `index: true`, on to the encoder's first reference mark, latched by touch probe 2
   (source: zero impulse).
5. The axis stops, and its frame is shifted so the reference is at `home_deg`.

Wiring and drive objects:
- **Flag on LSP (IN2/LSP)** for touch-probe capture: touch probe 1's input is LSP on the
  BX-CAT. Bit 6 of 0x60B8 then turns the drive's limit-switch quick stop off
  (`limit_switches_off`, on by default with `capture: touch_probe`). Otherwise the drive would
  quick-stop on the flag. Any other input works with `capture: poll`.
- **PDOs:** the descriptor must map `touch_probe_function` (0x60B8, rx), `touch_probe_status`
  (0x60B9), `touch_probe_1` (0x60BA) and `touch_probe_2` (0x60BC), plus `digital_inputs`
  (0x60FD) for a flag; mark-only homing needs 0x60B8, 0x60B9 and 0x60BC. mount-rt refuses the
  system file otherwise. `technosoft_ipos4808_bx_cat` maps all of them (checked on F6CBI: the
  drive has only four TxPDOs, so the inputs are packed into exactly 64 bits each);
  `technosoft_ipos4808_bx_cat_dual` (el) does not yet.

Notes:
- Homing works on the position in 0x6064, which is right for az (motor = load). On a dual-loop
  axis the touch probe latches the *motor* position (P091.064 §15). el needs that handled before
  it can home on a reference mark.
- The homed frame lives in mount-rt. After a mount-rt restart or a drive power cycle, home again
  (for az, the saved position makes that a short move to the nearest mark).
- The simulator models a flag and the reference mark (`sim.home_flag_deg`,
  `sim.index_every_deg`, `sim.index_phase_deg`). `config/systems/sim-altaz` homes az on the
  mark alone, as on the real mount.
- The saved position relies on the brake holding az while it is off (see Brake below).

**Brake (az).** The drive operates the ADRT's holding brake. The setup
(`build_bxcat_setup.py`) uses what the CAN setup had: BRAKECFG 0x1601, the brake on OUT0 with
polarity 0. It adds 100 ms brake apply and release delays (BRAKEAPPLYDELAY / BRAKERELEASEDELAY;
the CAN setup had 0). The drive releases the brake from the CiA 402 Switch On command, and
applies it when the power stage turns off, after the apply delay, so az is still held while the
brake closes. mount-rt (`axes[].brake: {release_ms: 100}`) waits that long after Operation
Enabled before moving.
- **Wiring:** OUT0 (J7-15) is a 0.5 A sinking (NPN) output, 5–36 V. The ADRT150's brake takes
  24 V, 615 mA (ADRT manual §3.3), so OUT0 switches a relay (24 V coil, contacts ≥ 2 A DC) and
  the relay feeds the brake: Brake + is pin 25 and Brake − pin 13 of the ADRT's 25-pin feedback
  connector (Table 3-3), not the motor connector. Fit flyback diodes across the relay coil and
  the brake coil. The brake must be released with the coil energised (fail-safe), so the brake holds when
  the drive or its 24 V is off.
- **Until the relay is fitted:** a hand switch putting 24 V (≥ 1 A supply) across pins 25 (+) and
  13 (−) releases the brake; fit the flyback diode (1N4007, cathode to Brake +) across the coil,
  since the switch otherwise sends the coil's spike into the 24 V line. The drive then has no
  control of the brake: release it **before** enabling and engage it only **after** disabling, or
  the motor works against it until a following-error or i²t trip. OUT0 still switches with nothing
  on it, and 0x2102 reports what the drive commands, not the real brake.

**Enable inputs and e-stop.** The az drive is the plain BX-CAT (P027.214.E221; el is the same model, not read yet), not the
BX-CAT-STO (P027.314.…): there are **no STO inputs**. Instead **J9 "Enable"** (Micro-Fit 2×2,
housing 43025-0400) has two inputs, **ENA1 on J9-2 and ENA2 on J9-1**; both must be pulled to
+Vlog (18–36 V) for the power stage to run (manual Fig. 3.3, §3.4.8.2). **SW2 DIP switches 1 and 2
ON bypass them**: that is how the drive must be set while nothing is wired to J9.
- **Wiring:** set SW2 1 and 2 OFF, and feed +24 V (the logic supply, same ground) through the
  e-stop's **normally closed** contacts to J9-2 and J9-1, one NC contact block per input if the
  button has two, so a welded contact cannot defeat it. Pressing it, or a broken wire, removes
  the enable.
- **What a press does:** the power stage turns off and the motor has no torque; there is no
  dynamic braking, so az coasts on friction. With the relay fitted the drive should apply the
  brake when its power stage drops; with the hand switch it does not, so a spare NC contact in
  series with the brake supply makes the e-stop brake az as well. The ADRT brake is a holding
  brake: an occasional emergency stop on it is acceptable, routine stops are not.
- **Not a safety rating:** ENA is a hardware power-stage cut, without the SIL3/PLe certification
  of the -STO drive's inputs.
- **To check:** what the drive reports in mount-rt when the enable is removed (statusword,
  error register / 0x2000 bits), so the GUI can show an e-stop rather than a generic fault.
- **Check on the drive first:** BRAKECFG's bits and the delays' units are not documented (the
  values are EasyMotion's for the CAN setup, and the delays are assumed in ms). With the motor
  disconnected, use Drives → Brake → Release / Engage and listen for the brake. Then time the
  release against Operation Enabled. The descriptor maps 0x2102 (brake status), so mount-rt
  uses the drive's own report rather than the timing.
- **Release for the encoder test:** Drives → Brake → Release brings the drive to Switched On,
  where the brake opens and the motor has no torque, so az turns by hand. mount-rt allows it
  only with the axis disabled. Engage, Enable, Home, Disable, STOP, a fault or a trip end it.
- **STOP** (GUI) decelerates every axis to rest at its limits, then disables it; the drive
  applies the brake before its power stage turns off. A quick stop is used only if that
  command fails.

**4. Measure each axis** (Drives → Frequency response). The inertia should come out near the
values above (az 0.544 kg·m² with the old payload). Then use **Design**.

**After a payload change** the resonances move: added inertia on the elevation side lowers them,
f ∝ √(k/J). A drive notch removes the torque at its own frequency, so a mode under a notch shows
only as a torque dropout. Design then keeps that notch where it is and cannot re-centre it. A
mode that has moved out of the notch's deep band appears beside it and gets a new notch. To see
under the notches, use the preset **High band, notches off**, or tick **Notches off**:
- maxmount disables the axis, sets each notch to pass-through (b0 = 1, the rest 0; low-passes
  stay) and scales KPP, KIP, KPS and KIS by the chosen factor (0.5), so the loop stays stable
  without the notches;
- it enables the axis, measures, disables it, writes back every word, reads them back to check,
  and enables the axis again;
- what was there is saved first (`~/.local/state/maxmount/drive/<axis>-restore.json`). If the
  measurement is interrupted, **Read drive filters** shows **Restore filters**, or reset the drive.

Use a small amplitude (the preset's 0.75″): nothing holds the torque at the modes down any more.
Design then models such a measurement with the controller that actually ran, and places the
notches on the modes it finds.

**Later on 2026-12-19: quick stop released el; lost counts.** Twice a quick stop ended with el
disabled 2 s later and swinging under its imbalance (45° → 53°, then 34° → 59.5°, in the
mirrored frame): mount-rt turned the power stage off of any axis left in Quick Stop Active after
2 s (meant for az, whose brake then holds). Fixed: an axis without a brake keeps holding in
Quick Stop Active until Disable, Enable or FaultReset. After the second swing, el levelled by
hand read +28° off its zero: about 28° of travel went uncounted, probably during the fast
uncontrolled swing (the interpolator's speed limit) or across the tape blank. Re-zero el after
any uncontrolled motion. az: the cable wrap's neutral is az 146.2° (where the mark is);
slews from −86.7° to +313° were fine.

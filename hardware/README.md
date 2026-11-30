# Hardware reference

Setting up the BX-CAT drives (EasyMotion Studio, wiring, Hall start, values for each axis):
[commissioning.md](commissioning.md).

## `easymotion/can-f514i/`: archived drive setups

These are EasyMotion Studio projects from the earlier CAN drives (Technosoft iPOS4808 MY-CAN-STO, firmware F514I, 2021–2022). They were built before the BX-CAT EtherCAT drives and without Hall sensors connected, so the drive had to find the commutation angle by moving the motor at power-up. They are kept as the starting point for tuning the EtherCAT drives.

| Setup | Axis | Notes |
|---|---|---|
| `maxmount_az_notched` | az | **The one in use.** <br>Notches at 211, 369 and 422 Hz (Q 0.95) plus an unused one at 499 Hz. <br>Speed loop 10 Hz, position loop 30 rad/s, acceleration feedforward. <br>Measured total inertia 0.544 kg·m². |
| `maxmount_el_celestron` | el | **The one in use.** <br>C8 payload, ServoBelt 5:1 (motor:load). <br>Renishaw load encoder on Feedback 1 (6,419,975 lines/rev); Hudson motor encoder on Feedback 2 (4000 lines). <br>PID position control (no separate speed loop) with a 400 Hz low-pass BiQuad. |
| `maxmount_az` | az | The az setup before the notches were added. |
| `maxmount_el_nikon_adimec` | el | Earlier payload (Nikon lens and Adimec camera); includes a TML application. |
| `max_mount_f514e` | — | Early project. |

**Reading `parameters.cfg`:**
- Each line has a type, name, `@address` and `=value`.
- Addresses below 0x8000 (and the filter coefficient block at 0xBF00) are drive memory. They can be read and written over EtherCAT with objects 0x2064, 0x2065 and 0x2066. Check the address map on the BX-CAT firmware before writing.
- Addresses at 0x8000 and above are EasyMotion's own design parameters, stored in the project file only.

**Loop timing:** PWMPER 2250 at 90 MHz gives 20 kHz PWM. CLPER 2 gives a 10 kHz current loop. SLPER 20 gives a 1 kHz speed and position loop.

**BiQuad filters:**
- They act on the current reference and run at the 1 kHz slow loop.
- Filter *k* stores its coefficients A1, A2, B0, B1, B2 as 32-bit floats at 0xBF00 + 0xC·(k−1).
- `IQREF_BQ_INI` (0x080D) is the number of active filters.
- The stored notch coefficients match the standard (RBJ) biquad notch at fs = 1 kHz exactly.

## `vendor/`: manufacturer documents (not in git)

Manufacturer manuals and CAD models are copyrighted, so `vendor/` is ignored by git. Download them from the manufacturers:

| File | Source |
|---|---|
| `vendor/aerotech/ADRT-hardware-manual.pdf` | Aerotech ADRT hardware manual (aerotech.com, ADRT product page). Load ratings: Table 1-3. Cantilevered load: Figure 2-11. |
| `vendor/aerotech/ADRT150-115-BK.step` | Aerotech ADRT150-115 CAD model (aerotech.com, ADRT product page). |
| Technosoft iPOS CoE Programming manual (P091.064) | technosoftmotion.com |
| Technosoft iPOS4808 BX-CAT technical reference (P091.027) | technosoftmotion.com |

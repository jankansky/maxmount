# iPOS4808 BX-CAT, firmware F515K: variable table

`Parameters.xml` is from an EasyMotion Studio II project (`.e2pf`, a zip) of a BX-CAT drive
(P027.214.E221, configuration 8350) with its factory setup. It lists every TML variable of
firmware F515K with its data-memory address and the factory value, and is the source of the
`memory:` map in `config/drives/technosoft_ipos4808_bx_cat*.yaml`.

The variables the tuning service uses (`svc/src/maxmount_svc/drivemem.py`):

| Variable | Address | Factory value |
|---|---|---|
| KPP / SFTKPP | 0x025E / 0x025F | 0x5DEE / 7 |
| KIP / SFTKIP | 0x0260 / 0x0261 | 0x4B25 / 3 |
| KPS / SFTKPS | 0x0267 / 0x0268 | 0x685D / 9 |
| KIS / SFTKIS | 0x0269 / 0x026A | 0x7D3D / 5 |
| SPDREF_BQ_INI (BiQuads on the speed reference) | 0x080C | 1 |
| IQREF_BQ_INI (BiQuads on the current reference) | 0x080D | 0 |
| BQ_MASK | 0xAF10 | 0 |
| BQk A1 A2 B0 B1 B2 (float32), k = 1..10 | 0xBF00 + 0x0C (k-1), +0 +2 +4 +6 +8 | BQ1: 400 Hz low-pass, Q 0.707; others 0 |

The archived CAN setups (`../can-f514i`, firmware F514I) use the same addresses.

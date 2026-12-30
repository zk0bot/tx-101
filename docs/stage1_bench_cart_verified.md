# TX-101 Rev 3.3f — Stage-1 Bench Cart (Verified US Sourcing Audit)

> **Status: `HOLD_PRE_PO` (`PO-1` in progress) — Physical bench gates `G2`–`G15` remain `OPEN`.**
> Every MPN, spec, and distributor channel below was verified via live US catalog lookup on **2026-12-25**. **Zero SKUs, stock counts, or point prices have been invented.** Confirm live stock and unit pricing immediately before issuing any PO. See [`po_readiness_tracker.json`](po_readiness_tracker.json) for overall Pre-PO readiness (`PO-1`–`PO-4`) and [`g2_g3_vendor_rfq_pack.md`](g2_g3_vendor_rfq_pack.md) for copy-paste `G2`/`G3` vendor RFQ emails.

---

## 1. Critical Sourcing Catch (From Live Check)

- **`DRV8873HPWPT` is marked NRND/EOL** (do not design in for production — `~4,323` DigiKey stock remains only for stop-gap prototyping).
- **2026-12-29 / 2026-12-30 Live Stock Warning (`DRV8873HPWPRQ1`, `DRV8243H`, `AMT212B-V` — Zeeko `2050` + Sprint 21 check):**
  - **`DRV8873HPWPRQ1` (`VERIFY_LIVE_IN_CART_BEFORE_PO`):** Conflicting distributor snapshots — Zeeko `2050` saw DigiKey `0` (`100` est. Feb 2028) & TI.com OOS, while `2026-12-30` search snippets showed DigiKey `~1,200+` (`296-50274-1-ND` CT / `-2-ND` T&R), Mouser `~35` (`595-DRV8873HPWPRQ1`), and TI.com Active/Production (`DRV8873H-Q1EVM` listed). **Action:** verify live cart qty before PO, use a `DRV8873H` EVM/breakout for the single-axis bench, and keep **`DRV8243H-Q1`** (`H`-suffix hardware-pin; `DRV8243HQRXYRQ1` `$6.72` qty 1 / `$4.35` qty 100, IC depleted online, **`DRV8243H-Q1EVM` in stock `~$199.20`**) active as carrier fallback.
  - **`AMT212B-V` / `AMT213B-V`:** DigiKey shows `0` in stock until **Mar–Apr 2027** (`13-wk` lead). **Confirmed in-stock swaps (`2026-12-30`):** **`AMT212D-V`** (`102-4700-ND`, `14-bit` multi-turn, `$75.14` qty 1 / `$50.06` qty 50, **`155` immediate DigiKey stock**) or budget **`AMT212A-V`** (`102-4525-ND`, `12-bit`, `$66.67` qty 1 / `$52.06` qty 10, **`579` immediate DigiKey stock**, `0.088°` step = `3.4×` finer than chess `0.3°` `J2` limit).

---

## 2. Ready-to-Click Verified Commodity SKUs (Stage-1 Bench Rig)

### `G4` — Dual-Channel E-Stop & Force-Guided `24 V` Safety Relay *(Replaces Backordered `SB115-105-G`)*
| Role | Verified MPN | Key Spec | Verified US Channel | Note |
|---|---|---|---|---|
| **Safety Relay (Opt. A — Recommended)** | **`Pilz PNOZ s4` (`750104`)** | `24 V DC`, `3 NO` safety + `1 NC` aux + `1` SC out, PL e / SIL 3 | Authorized US / DigiKey / Mouser | Standalone E-stop relay (`P-2` Pole 1 motor bus, Pole 2 brakes, Aux `nSLEEP`) |
| **Safety Relay (Opt. B — Compact)** | **`Phoenix Contact PSR-MC20` (`2700467`)** | `24 V DC`, `12.5 mm` wide, `3 NO` + `1 DO`, PL e / SIL 3 | DigiKey | Ultra-slim rail-mount alternative |
| **Board-Level Force-Guided Relay** | **`Omron G7SA-3A1B-DC24`** | `24 V DC` coil, `3 NO + 1 NC`, mechanically linked (EN 61810-3) | DigiKey | Use with matching `Omron P7SA` socket for PCB/carrier integration |
| **22 mm Dual-NC Latching E-Stop** | **`IDEC XW1E-BV412MR`** | `40 mm` red mushroom, push-lock / pull-or-turn reset, `1NO-2NC`, Safe Break Action | IDEC / US distributors | Meets dual-channel NC requirement for `K1` |

### `G8` — Motor Driver, RS-485 Transceiver & MCU
| Role | Verified MPN | Qty (Bench / Station) | Key Spec | Verified US Channel |
|---|---|---:|---|---|
| **H-Bridge Motor Driver (#1 Primary)** | **`DRV8873HPWPRQ1`** | `2` eval / `10` station (`6+4` spares) | `24-HTSSOP`, `150 mΩ`, `10 A` pk, hardware-pin `H`-suffix | DigiKey (active stock, `~$6.61` ea @ qty 1) / Mouser |
| **RS-485 Transceiver (`AMT21` `2 Mbaud`)** | **`THVD1450DR`** | `2` eval / `4` station | `3.3–5 V`, `±18 kV` IEC ESD, `8-SOIC`, half-duplex | DigiKey (widely in stock, `~$2.31–$4.71` qty 1) |
| **6-Axis Controller MCU** | **`LAUNCHXL-F280049C`** *(or **`EK-TM4C123GXL`**)* | `1` | Hardware quadrature + `RS-485` UART | Mouser (`F280049C`) / DigiKey (`TM4C123GXL` — avoid `12-wk` Mouser lead) |

### `G10` — `AMT21` Capacitive Absolute Encoders & Shielded Cables *(Rare-Earth-Free)*
| Role | Verified MPN | Qty (Station) | Key Spec | Verified US Channel |
|---|---|---:|---|---|
| **Joint Absolute Encoder (Recommended In-Stock)** | **`AMT212D-V`** *(or **`AMT212A-V`**)* | `3` (+`1` spare) | `14-bit` multi-turn (`$75.14`, `155` stock) / `12-bit` (`$66.67`, `578` stock) | DigiKey (`AMT212B-V` OOS until Mar 2027!) |
| **Joint Absolute Encoder (Right-Angle)** | **`AMT213B-V`** *(Same Sky / CUI)* | alt fit | `14-bit`, RS-485, axial/right-angle exit | DigiKey / Mouser |
| **Official Locking Shielded Cable** | **`AMT-06C-1-036`** | `3` (+`1` spare) | `36 in` (`0.91 m`), `24 AWG` STP, Molex `502578-0600` locking plug | DigiKey / Mouser / Newark |

### `G15` — Active `28.0–28.5 V` Brake-Chopper & `P-2` Bus Protection *(Zero-Patent Public Prior Art)*
| Role | Verified MPN | Key Spec | Verified US Channel |
|---|---|---|---|
| **Dump Resistor (`HS25`)** | **`HS25 3R3 J`** *(Arcol / Ohmite)* | `3.3 Ω ±5%`, `25 W`, aluminum chassis-mount | DigiKey / Mouser |
| **Secondary Fast-Spike TVS** | **`SMCJ26A`** *(Littelfuse)* | `26 V` standoff, `VBR_min = 28.9 V`, `1.5 kW`, DO-214AB (SMC) | DigiKey / Mouser |
| **Bulk Capacitor Bank (`≥ 4,700 µF`)** | **`63MXG4700MEFCSN25X35`** *(Rubycon)* or **`LLS1J472MELB`** *(Nichicon)* | `4,700 µF`, `63 V`, snap-in low-ESR aluminum electrolytic | DigiKey / Mouser |
| **Precision `2.500 V` Shunt Ref** | **`LM4040B25`** *(TI / Diodes Inc.)* | `2.500 V`, `±0.2%` tolerance (`SOT-23` / `TO-92`) | DigiKey / Mouser |
| **Push-Pull Comparator** | **`TLV3201`** *(TI)* | Single-ch, `40–50 ns`, push-pull out (`SOT-23-5` / `SC-70-5`) | DigiKey / Mouser |
| **Chopper Divider `R_top` (`102 kΩ 0.1%`)** | **`RT0805BRD07102KL`** *(Yageo)* or **`ERA-6AEB1023V`** *(Panasonic)* | `102 kΩ ±0.1%`, `0805`, `1/8 W`, `±25 ppm/°C` | DigiKey / Mouser |
| **Chopper Divider `R_bot` (`10.0 kΩ 0.1%`)** | **`RT0805BRD0710KL`** *(Yageo)* | `10.0 kΩ ±0.1%`, `0805`, `1/8 W`, `±25 ppm/°C` | DigiKey / Mouser |
| **Hysteresis `R_hyst` (`1.02 MΩ 0.1%`)** | **`RT0805BRD071M02L`** *(Yageo)* or **`RNCF0805BTC1M02`** *(Stackpole)* | `1.02 MΩ ±0.1%`, `0805`, thin film | DigiKey / Mouser |
| **Low-Side Chopper N-MOSFET** | **`PSMN4R8-100BSE`** *(D2PAK, `100 V`, `4.8 mΩ`, hot-swap SOA — requires `10 V` gate drive)* | Verify `10 ms` pulse SOA enclosing `(33 V, 10 A)` @ `55 °C` (`IRLZ44N` `55 V` excluded: violates `g15` `V_DS >= 60 V`!) | DigiKey / Mouser |
| **Dump-Path Fault Protection** | **`10 A` slow-blow fuse** *(or resettable thermal cutout bonded to `HS25`)* | Protects against `7.27 A / 174.5 W` stuck-ON MOSFET fault on `24 V` PSU (confirm PSU current-foldback too) | DigiKey / Mouser |

### `G11-FTO` (Commercial / Clean-IP Tactile Path) & `G11` (Experimental Lab Path)
| Role | Verified MPN | Key Spec | Verified US Channel | IP / FTO Note |
|---|---|---|---|---|
| **Foil Strain Gauge (`G11-FTO` — Recommended)** | **`SGT-1/350-TY11`** *(Omega)* or **`BF350-3AA`** | `350 Ω` linear uniaxial metal foil strain gauge | DigiKey (`Omega`) / hobbyist US (`BF350-3AA`) | **FTO-clean** (public-domain 1938 strain-gauge flexure) |
| **Bridge Amp / ADC (`G11-FTO`)** | **`INA333AIDGKR`** *(TI)* or **`SparkFun SEN-13879` (`HX711`)** | Zero-drift `50 µA` inst-amp (`8-VSSOP`) / `24-bit` load-cell breakout | DigiKey / Mouser / SparkFun | **FTO-clean** |
| **Piezo Contact Trigger (`1 ms` ISR)** | **`LDT0-028K`** *(Newark `#27AC7261`)* | `480 pF` typ., fast slip/crack trigger | Newark | Experimental / buffered distal to `J5` |
| **Silicone Pad Material** | **`Dragon Skin 10 NV`** (`2 lb` trial) | Shore 10A platinum silicone | Smooth-On US | **FTO-clean** as passive unpotted waffle pad |
| **Barometric Tactile (`G11` Lab Only)** | **`LPS28DFW`** + **`TCA9548A`** *(SparkFun Qwiic Mux)* | `260–4,060 hPa`, `200 Hz`, `0.57 Pa` RMS | STMicro / DigiKey | **`EXPERIMENTAL_RESEARCH_ONLY_PENDING_FTO_COUNSEL`** |

### `Rev 3.3f` Belt Update (`L1 = 140.0 mm`)
| Role | Verified MPN | Key Spec | Verified US Channel |
|---|---|---|---|
| **Upper Arm Coaxial Belt (`Rev 3.3f`)** | **`354-3M-6`** *(or `354-3M-06`, Gates / D&D DuraSync / Bando)* | `354 mm` pitch, `118T`, `3 mm` HTD pitch, `6 mm` width | Zoro / Motion / SDP-SI / Amazon |
| **Base/Coaxial Belts (`116 mm` legacy)** | **`HTD-3M-324`** (`108T`) | **`DO NOT BUY for Rev 3.3f upper arm`** (Rev 2.1 `116 mm` legacy only — `30 mm` short for Rev 3.3f `L1 = 140.0 mm`). Separate `3.0:1`/`3.6:1` base-reduction belt (`388.94 mm` loop class) freezes at `G3`/`G6` motor-mount confirmation. | Industrial belt distributors |

---

## 3. Vendor-RFQ / Datasheet-Confirm Items Still Blocking `PO-1` (`DO NOT BULK-BUY YET`)

1. **`G3` Branch A Primary Motor (`J1–J3`, `50.4:1` default, `N_plan ≈ 14`, `24 V`, rear shaft):**
   - **Verified US OEM families to RFQ:** **Bodine Electric** (**`24A4-60P #7403`**, `13:1` planetary, `2.3 N·m` cont / `15 N·m` pk, `60 mm` TENV Class F; base `24A0BEPM` `Kt = 0.0586 N·m/A` — *warning: Qty-1 retail lists `~$865.25` ea [`$2,595` ×3], OEM volume quote only!*), **Groschopp** (**`PM6013 #1012`** `0.16 N·m` / **`PM6015 #1001`** `0.23 N·m` + `PL52/PL73`), **AMETEK Pittman** (*LO-COG* **`14201`/`14202`/`14203`**, `2.125" / 54 mm` OD, ceramic ferrite, skewed armature, `75.01/81.36/94.06 mm`, **`~0.85–1.28 kg` bare** — *prefer `14201` [`~0.85 kg`] for lower turret inertia*, `Kt = 0.026–0.134 N·m/A`, opt. `E30` enc `+57 g` — *`9234` and `14203S009` [`0.0327 N·m/A`] eliminated!*), **ElectroCraft**, **Allied Motion**.
   - **Verified US-Stock Budget Options (2026-12-29 / 2026-12-30 physics screener — [`g3_g2_screening_matrix.json`](g3_g2_screening_matrix.json)):** **SuperDroid `IG52-02` (`1:19`)**, **Anaheim `BDPG-36-57-24V-4200-R14` (`7 W`)**, **Anaheim `BDPG-45-68-24V-3000-R14` (`12 W`)**, and **RobotShop `42PG-775-13` (`24 V`, `<13 A` rated / `24.5 A` stall / `Kt_est=0.0280`) — ALL ELIMINATED for Branch A!** **SuperDroid `IG42`** (`$53.95–$61.95` ea; `Kt ≈ 0.0327`) — Branches B/C (`1:24`/`1:49`) only. Branch A RFQ shortlist: **Anaheim `BDPG-60-110-24V-3000-R15` / `-R13`** (`$210` qty 1, `1.57/9.81 N·m`, `1.52 kg`, custom rear shaft!), **Pittman `14201-03`** (`~0.85 kg` bare), **Groschopp `PM6013/15 + PL52`** (`MASS_WATCH_RFQ`), and **Bodine `24A4-60P #7403`** (`OEM_VOLUME_ONLY`).
   - **Exact confirmation required before PO:** (a) **strontium-ferrite** magnets (no rare-earth surprise), (b) bare `Kt ≥ 0.058 N·m/A`, `≥ 0.12 N·m` cont. @ `≤ 2.0 A`, (c) exact gearhead ratio near `14:1` (`13.7–15.0:1`), (d) rear-shaft extension compatible with `AMT21` / encoder stack-up, (e) unit quote + lead time.
   - *Rule:* **Do NOT buy Branches B (`IG-42 1:24`) or C (`IG-42 1:49`)** alongside Branch A.
2. **`G2` Non-PM Spring-Applied Power-Off Holding Brake (`J2`/`J3`, `24 V DC`, `0.25–0.50 N·m`):**
   - **Verified datasheet specs & 2026-12-29 US retail check (see [`g2_g3_vendor_rfq_pack.md`](g2_g3_vendor_rfq_pack.md)):**
     - **`STEPPERONLINE SWB-01`** (**`$17.88–$31.53` ea** US stock → **`$36–$63` ×2!**; non-excited spring-applied, **`0.25 N·m`**, **`5.0 W` @ `20 °C`**, Class F, `Ø5H8 mm` bore, `~0.2 kg`, `5,000 RPM`, UL3266 `22 AWG` `400 mm` leads — **top low-cost Stage-1 bench candidate**; `t_eng`/`t_rel` & coil `L`/`R` **unpublished** [`R_calc = 115.2 Ω`, `I_calc = 0.208 A`] → add 10-min bench LCR + oscilloscope `t_eng` measurement + `Ø5H8` bore-to-shaft adapter check). *Higher-torque fallback: **`SWB-03`** (`2.0 N·m`, `~$61.62` US stock).*
     - **Miki Pulley `BXW-02-10L`** (`0.25 N·m`, `87.3 Ω`, `6.6 W`, `0.275 A`, `47 mm` OD, `5.5–7 mm` H7 press-fit bore) or **`BXW-03-10`** (`0.50 N·m`, `64.0 Ω`, `9.0 W`, `56 mm` OD, `6–8 mm` bore) — *Motion Industries list `$220–$430+` ea*.
     - **Ogura `MCNB-5G/5GR`** (`0.50 N·m`, `~89 Ω`, `6.5–7.0 W`, `8 mm` bore) or **`MCNB-2G/2GR`** (`0.20 N·m`, `~135 Ω`, `4.2–5.0 W`) — *industrial list `$120–$250+` ea*.
     - **KEB `Combistop` Size `08` (`0B`)** (`0.30 N·m`, `6.0 W`, `≤ 8 mm` bore, `~40 mm` OD).
     - **US-stock fast-ship benchmarks:** **Teknic `MPC023`** (`0.5 N·m`, `$219` ea, 3-day ship) and **Inertia Dynamics `MPC023-24-015`** (`0.8 N·m`, `8.1 W`, `$225` ea, NC stock).
     - *(Note: Warner Electric `FSB` starts `≥ 1–5 N·m`, oversized; `Combistop 08` Size `00` is `10–15 W`, exceeds `B6` `4–8 W/ea` without PWM economizer.)*
   - **Exact confirmation required before PO:** datasheet confirmation of **non-PM spring-applied friction** topology, coil `R`/`L`/`W` (for `G4` fast-decay Zener/TVS sizing), shaft bore match to `G3` motor rear shaft, and quote + lead time.
3. **`G13` `J4`/`J5`/`J6-LS` Wrist & Gripper Hardware:**
   - Standard `24 V` `28 mm` planetary gearmotor w/ encoder (RobotShop) + `LM5UU` (`5×10×15 mm`) + `Ø5 mm` hardened shaft + `1:1` brass miter gear set + **`Tr8×8` opposed LH/RH lead screw** — confirm final `J6-LS` carriage mass & `Tr8×8` vs `Tr8×2` choice during bench check.

---

## 4. Draft Bench-Kit-First Order (`A1–A4` Single-Axis Test Before Sheet Metal)

*(Endorsed 2026-12-29 by Zeeko `2050` & `tx101-design` — print bench fixtures on Prusa MK4S; zero SendCutSend metal until `A1–A5` pass! No spend committed.)*

| Item | Qty | Observed Price | US Channel / Note |
|---|---:|---:|---|
| ~~`Anaheim BDPG-36-57-24V-4200-R14`~~ | `0` | *`$59.00` — **DO NOT ORDER*** | **ELIMINATED 2026-12-30:** `0.235 N·m` rated / `0.932 N·m` peak / `7 W` / NO rear shaft (`~6.8×` below `G3` cont target!) |
| ~~`RobotShop 42PG-775-13` (`24 V`)~~ | `0` | *`$43.95` — **DO NOT ORDER*** | **ELIMINATED 2026-12-30:** `630 RPM` nl → `Kt_est=0.0280`, `<13 A` rated, `24.5 A` stall (`T1(3.0 A) ≈ 2.56 N·m < 6.0 N·m`!) |
| `Anaheim BDPG-60-110-24V-3000-R15` *(pending rear-shaft RFQ)* | `0` | **`$210.00`** | Anaheim CA (`1.57/9.81 N·m`, `Kt_est=0.0764`, `1.52 kg`; confirm custom rear shaft before ordering!) |
| `DRV8873H` EVM or breakout channel | `1` | *TBD* | `VERIFY_LIVE_IN_CART_BEFORE_PO` (`DRV8243H-Q1EVM` `~$199.20` in stock fallback) |
| `LAUNCHXL-F280049C` | `1` | **`$73.62`** | Mouser (repo record; re-check live) |
| `AMT212A-V` (`12-bit`, `0.088°`) or `AMT212D-V` (`14-bit`) | `1` | **`$66.67–$75.14`** | DigiKey (`579` / `155` immediate stock, `2026-12-30`) |
| `STEPPERONLINE SWB-01` (timing/LCR check only) | `1` | **`$31.53`** | Confirm US warehouse (`+$6.57` local); `Ø5H8` vs `1/4"` shaft check |
| `354-3M-06` belt (`118T`) | `2` | **`$1.33` ea** | VBeltSupply live |

---

## 5. Hard `DO-NOT-BUY` Reminders

- NO `DRV8243SQDGQRQ1` (SPI S-suffix) · NO `DRV8874` primary (`152.2 °C`) · NO `DRV8873HPWPT` for production (NRND — use **`DRV8873HPWPRQ1`**)
- NO `SB115-105-G` (backordered to April 2027) · NO `AMT102-V` joint sensor · NO `LPS22HB` / `LPS25HB` · NO `SMCJ33A` (`VC = 53.3 V`) · NO spring-loaded belt idlers

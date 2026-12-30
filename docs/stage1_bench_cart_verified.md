# TX-101 Rev 3.3f — Stage-1 Bench Cart (Verified US Sourcing Audit)

> **Status: `STAGE-1 OFF-THE-SHELF PROTOTYPE PIVOT` (`2026-12-30`) — Physical bench gates `G2`–`G15` remain `OPEN`.**
> Per Founder direction (`2026-12-30`), **Stage-1 single-axis prototyping uses 100% off-the-shelf Add-to-Cart parts (zero custom shafts, zero OEM RFQs)**. Batch OEM RFQs (`Pittman 14201-03`, `Miki BXW`, `Ogura MCNB`, custom rear-shaft motors) are cleanly decoupled to **Stage-2 / Batch Production (`Qty 100+`)** in [`g2_g3_vendor_rfq_pack.md`](g2_g3_vendor_rfq_pack.md).
> Every MPN, spec, and distributor channel below was verified via live US catalog lookup on **2026-12-25 – 2026-12-30**. **Zero SKUs, stock counts, or point prices have been invented.** Confirm live stock and unit pricing immediately before checkout. See [`po_readiness_tracker.json`](po_readiness_tracker.json) for overall readiness (`PO-1`–`PO-4`).

---

## 1. Critical Sourcing Catch (From Live Check)

- **`DRV8873HPWPT` is marked NRND/EOL** (do not design in for production — `~4,323` DigiKey stock remains only for stop-gap prototyping).
- **2026-12-29 / 2026-12-30 Live Stock Warning (`DRV8873HPWPRQ1`, `DRV8243H`, `AMT212B-V` — 2026-12-29 distributor check + Sprint 21 check):**
  - **`DRV8873HPWPRQ1` (`VERIFY_LIVE_IN_CART_BEFORE_PO`):** Conflicting distributor snapshots — 2026-12-29 check saw DigiKey `0` (`100` est. Feb 2028) & TI.com OOS, while `2026-12-30` search snippets showed DigiKey `~1,200+` (`296-50274-1-ND` CT / `-2-ND` T&R), Mouser `~35` (`595-DRV8873HPWPRQ1`), and TI.com Active/Production (`DRV8873H-Q1EVM` listed). **Action:** verify live cart qty before PO, use a `DRV8873H` EVM/breakout for the single-axis bench, and keep **`DRV8243H-Q1`** (`H`-suffix hardware-pin; `DRV8243HQRXYRQ1` `$6.72` qty 1 / `$4.35` qty 100, IC depleted online, **`DRV8243H-Q1EVM` in stock `~$199.20`**) active as carrier fallback.
  - **`AMT212B-V` / `AMT213B-V`:** DigiKey shows `0` in stock until **Mar–Apr 2027** (`13-wk` lead). **Confirmed in-stock swaps (`2026-12-30`):** **`AMT212D-V`** (`102-4700-ND`, `14-bit` multi-turn, `$75.14` qty 1 / `$50.06` qty 50, **`155` immediate DigiKey stock** — **recommended** for native `14-bit` framing match!) or budget **`AMT212A-V`** (`102-4525-ND`, `12-bit`, `$66.67` qty 1 / `$52.06` qty 10, **`579` immediate DigiKey stock**, `0.088°` step = `3.4×` finer than chess `0.3°` `J2` limit).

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
| **H-Bridge Motor Driver (#1 Primary)** | **`DRV8873HPWPRQ1`** | `2` eval / `10` station (`6+4` spares) | `24-HTSSOP`, `150 mΩ`, `10 A` pk, hardware-pin `H`-suffix | DigiKey (`VERIFY_LIVE_IN_CART_BEFORE_PO`, `~$6.61` ea @ qty 1) / Mouser |
| **RS-485 Transceiver (`AMT21` `2 Mbaud`)** | **`THVD1450DR`** | `2` eval / `4` station | `3.3–5 V`, `±18 kV` IEC ESD, `8-SOIC`, half-duplex | DigiKey (widely in stock, `~$2.31–$4.71` qty 1) |
| **6-Axis Controller MCU** | **`LAUNCHXL-F280049C`** *(or **`EK-TM4C123GXL`**)* | `1` | Hardware quadrature + `RS-485` UART | Mouser (`F280049C`) / DigiKey (`TM4C123GXL` — avoid `12-wk` Mouser lead) |

### `G10` — `AMT21` Capacitive Absolute Encoders & Shielded Cables *(Rare-Earth-Free)*
| Role | Verified MPN | Qty (Station) | Key Spec | Verified US Channel |
|---|---|---:|---|---|
| **Joint Absolute Encoder (Recommended In-Stock)** | **`AMT212D-V`** *(or **`AMT212A-V`**)* | `3` (+`1` spare) | `14-bit` multi-turn (`$75.14`, `155` stock) / `12-bit` (`$66.67`, `579` stock) | DigiKey (`AMT212B-V` OOS until Mar 2027!) |
| **Joint Absolute Encoder (Right-Angle)** | **`AMT213B-V`** *(Same Sky / CUI)* | alt fit | `14-bit`, RS-485, axial/right-angle exit *(check OOS — `AMT212B-V`/`213B-V` Mar–Apr 2027)* | DigiKey / Mouser |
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
| **Dump-Path Fault Protection** | **`90–125 °C` thermal cutout bonded to `HS25` chassis** *(primary)* + confirmed PSU current-foldback *(opt. `2–3.15 A` time-lag fuse verified `I²t >= 2×` `0.68 A²s` pulse)* | Interrupts sustained `7.27 A / 174.5 W` (`24 V` / `3.3 Ω`) stuck-ON MOSFET fault (`10 A` slow-blow WILL NOT open at `7.27 A`!) | DigiKey / Mouser |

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
| **Base/Coaxial Belts (`116 mm` legacy)** | **`HTD-3M-324`** (`108T`) | **`DO NOT BUY for Rev 3.3f upper arm`** (Rev 2.1 `116 mm` legacy only — `30 mm` short for Rev 3.3f `L1 = 140.0 mm`). Separate `3.6:1` base-reduction belt (`72T/20T`): **`423-3M-6` / `426-3M-6`** @ `C = 140.0 mm` (`L = 422.4 mm`), or reuse `354-3M-6` only @ **`C = 105.1 mm`**. | Industrial belt distributors |

---

## 3. Vendor-RFQ / Datasheet-Confirm Items Still Blocking `PO-1` (`DO NOT BULK-BUY YET`)

1. **`G3` Branch A Primary Motor (`J1–J3`, `50.4:1` default, `N_plan ≈ 14`, `24 V`, rear shaft):**
   - **Verified US OEM families to RFQ:** **Bodine Electric** (**`24A4-60P #7403`**, `13:1` planetary, `2.3 N·m` cont / `15 N·m` pk, `60 mm` TENV Class F; base `24A0BEPM` `Kt = 0.0586 N·m/A` — *warning: Qty-1 retail lists `~$865.25` ea [`$2,595` ×3], OEM volume quote only!*), **Groschopp** (**`PM6013 #1012`** `0.16 N·m` / **`PM6015 #1001`** `0.23 N·m` + `PL52/PL73`), **AMETEK Pittman** (*LO-COG* **`14201`/`14202`/`14203`**, `2.125" / 54 mm` OD, ceramic ferrite, skewed armature, `75.01/81.36/94.06 mm`, **`~0.85–1.28 kg` bare** — *prefer `14201` [`~0.85 kg`] for lower turret inertia*, `Kt = 0.026–0.134 N·m/A`, opt. `E30` enc `+57 g` — *`9234` and `14203S009` [`0.0327 N·m/A`] eliminated!*), **ElectroCraft**, **Allied Motion**.
   - **Verified US-Stock Budget Options (2026-12-29 / 2026-12-30 physics screener — [`g3_g2_screening_matrix.json`](g3_g2_screening_matrix.json)):** **SuperDroid `IG52-02` (`1:19`)**, **Anaheim `BDPG-36-57-24V-4200-R14` (`7 W`)**, **Anaheim `BDPG-45-68-24V-3000-R14` (`12 W`)**, and **RobotShop `42PG-775-13` (`24 V`, `<13 A` rated / `24.5 A` stall / `Kt_est=0.0280`) — ALL ELIMINATED for Branch A!** **SuperDroid `IG42`** (`$53.95–$61.95` ea; `Kt ≈ 0.0327`) — Branches B/C (`1:24`/`1:49`) only. Branch A RFQ shortlist: **Anaheim `BDPG-60-110-24V-3000-R15` / `-R13`** (`$210` qty 1, `1.57/9.81 N·m`, `1.52 kg`, custom rear shaft!), **Pittman `14201-03`** (`~0.85 kg` bare), **Groschopp `PM6013/15 + PL52`** (`MASS_WATCH_RFQ`), and **Bodine `24A4-60P #7403`** (`OEM_VOLUME_ONLY`).
   - **Exact confirmation required before PO:** (a) **strontium-ferrite** magnets (no rare-earth surprise), (b) bare `Kt ≥ 0.058 N·m/A`, `≥ 0.12 N·m` cont. @ `≤ 2.0 A`, (c) exact gearhead ratio near `14:1` (`13.7–15.0:1`), (d) rear-shaft extension compatible with `AMT21` / encoder stack-up, (e) unit quote + lead time.
   - *Rule:* **Do NOT buy Branches B (`IG-42 1:24`) or C (`IG-42 1:49`)** alongside Branch A.
2. **`G2` Non-PM Spring-Applied Power-Off Holding Brake (`J2`/`J3`, `24 V DC`, `0.25–0.50 N·m`):**
   - **Verified datasheet specs & 2026-12-29 US retail check (see [`g2_g3_vendor_rfq_pack.md`](g2_g3_vendor_rfq_pack.md)):**
     - **`STEPPERONLINE SWB-01`** (**`$17.88–$31.53` ea** US stock → **`$36–$63` ×2!**; non-excited spring-applied, **`0.25 N·m`**, **`5.0 W` @ `20 °C`**, Class F, `Ø5H8 mm` bore, `~0.2 kg`, `5,000 RPM`, UL3266 `22 AWG` `400 mm` leads — **top low-cost Stage-1 bench candidate**; `t_eng`/`t_rel` & coil `L`/`R` **unpublished** [`R_calc = 115.2 Ω`, `I_calc = 0.208 A`] → add 10-min bench LCR + oscilloscope `t_eng` measurement + `Ø5H8` bore-to-shaft adapter check). *Higher-torque fallback: **`SWB-03`** (`2.0 N·m`, **`$32.67` official StepperOnline store**; reseller `~$61.62`).*
     - **Miki Pulley `BXW-02-10L`** (`0.25 N·m`, `87.3 Ω`, `6.6 W`, `0.275 A`, `47 mm` OD, `5.5–7 mm` H7 press-fit bore) or **`BXW-03-10`** (`0.50 N·m`, `64.0 Ω`, `9.0 W`, `56 mm` OD, `6–8 mm` bore) — *Motion Industries list `$220–$430+` ea*.
     - **Ogura `MCNB-5G/5GR`** (`0.50 N·m`, `~89 Ω`, `6.5–7.0 W`, `8 mm` bore) or **`MCNB-2G/2GR`** (`0.20 N·m`, `~135 Ω`, `4.2–5.0 W`) — *industrial list `$120–$250+` ea*.
     - **KEB `Combistop` Size `08` (`0B`)** (`0.30 N·m`, `6.0 W`, `≤ 8 mm` bore, `~40 mm` OD).
     - **US-stock fast-ship benchmarks:** **Teknic `MPC023`** (`0.5 N·m`, `$219` ea, 3-day ship) and **Inertia Dynamics `MPC023-24-015`** (`0.8 N·m`, `8.1 W`, `$225` ea, NC stock).
     - *(Note: Warner Electric `FSB` starts `≥ 1–5 N·m`, oversized; `Combistop 08` Size `00` is `10–15 W`, exceeds `B6` `4–8 W/ea` without PWM economizer.)*
   - **Exact confirmation required before PO:** datasheet confirmation of **non-PM spring-applied friction** topology, coil `R`/`L`/`W` (for `G4` fast-decay Zener/TVS sizing), shaft bore match to `G3` motor rear shaft, and quote + lead time.
3. **`G13` `J4`/`J5`/`J6-LS` Wrist & Gripper Hardware:**
   - Standard `24 V` `28 mm` planetary gearmotor w/ encoder (RobotShop) + `LM5UU` (`5×10×15 mm`) + `Ø5 mm` hardened shaft + `1:1` brass miter gear set + **`Tr8×8` opposed LH/RH lead screw** — confirm final `J6-LS` carriage mass & `Tr8×8` vs `Tr8×2` choice during bench check.

---

## 4. Stage-1 Prototype Order — 100% Off-the-Shelf Add-to-Cart (`A1–A4`, Zero RFQs, `~$527–$536` Core)

*(Zero SendCutSend metal until `A1–A5` pass on 3D-printed Prusa MK4S fixtures! **Do NOT cut existing bench DXFs** for `BDPG-60-110` (`60 mm` OD overlaps current PCB slot by `22 mm`). Download Anaheim's official `BDPG-60-110` STEP file to freeze exact faceplate pilot/bolt-circle before printing the final `A1` motor adapter plate. No spend is committed here.)*

| Role | Off-the-Shelf Part | Qty | Observed Price (`2026-12-30`) | Verified US Channel / Notes |
|---|---|---:|---:|---|
| **`G3` Motor (`15:1`)** | **`Anaheim BDPG-60-110-24V-3000-R15`** | `1` | **`$210.00`** | **In stock (`12` pcs)** — Anaheim Automation Add-to-Cart (`60 mm` OD, `12 mm` front shaft, `1.568 / 9.808 N·m`, `1.52 kg`; cleared MuJoCo `4.2.0` turret-mass/H3/anti-tip audit! **Firmware:** parameterize **`n_plan = 15.0` (`n_total = 54.0:1`)** before energizing so `slip_residuals_rad()` does not false-trip vs `50.4:1`; enforce `DRV8873H` `ITRIP` / `3.0 A` clamp since `I_stall` is unpublished. Download STEP/3D PDF before final `A1` print) |
| **`G2` Non-PM Brake** | **`STEPPERONLINE SWB-03`** (`2.0 N·m`, `24 V`, `Ø8 mm`) | `1` | **`$32.67`** *(reseller `~$61.62`)* | **In stock** — Official StepperOnline store (`$32.67` new / `$33.33` open-box). Mount on **front `3.6:1` belt stage** → **`6.12 N·m` joint hold (`1.35×` margin vs `4.52 N·m` full-dress `500 g`!)** — **zero custom rear shaft!** *(Note: `11.5 W` ea exceeds `B6` `4–8 W/ea` un-economized → bench test **`12 V` PWM hold economizer (`~2.88 W` ea)** with continuous-conduction recirculating diode bypassed/switched to **fast-decay Zener/TVS ONLY when `K1` opens**, NEVER a bare freewheel diode on E-stop! Run 10-min LCR + scope `t_eng` check.)* |
| **Front-Stage `3.6:1` Drive Kit** | **Steel** `12 mm → 8 mm` rigid clamping coupler + **`Ø8 mm × 150 mm`** hardened D-cut shaft + `2× F688-2RS` (straddle-mount `20T` between bearings; `608-2RS` if cantilevered) + **`20T` HTD-3M `Ø8 mm` bore** extended-hub set-screw pulley (`6 mm` belt, NO keyway under root) + **`1× 72T` HTD-3M (`6 mm` belt) driven pulley w/ matching bore/hub** | `1` set | *est. `~$45–$75` kit* | Standard McMaster / SDP-SI / Amazon off-the-shelf *(straddle-mount handles `209.4 N` ΔT @ `2.0 N·m`; `150 mm` shaft clears coupler + 2× brg + pulley + `SWB-03` stackup!)* |
| **HTD-3M Timing Belts** | **Base `3.6:1` (`72T/20T`):** **`426-3M-6` *(preferred, `+1.83 mm` take-up)*** or `423-3M-6` (`141–142T`, **Gates GT3/HNBR or Kevlar-PU** for `209 N` cord margin @ `C ≈ 140–141.8 mm`!) + **Upper `1:1` (`24T/24T`):** `2× 354-3M-06` (`118T` @ `L1 = 140.0 mm`) | `1` + `2` | **`$2.66`** (`354-3M-06`) + *est. `~$6–$12`* (`426/423-3M-6`) | VBeltSupply live (`354-3M-06` `$1.33` ea). *Alt: omit `426/423-3M-6` only if printed `A1` bench fixture locks `C = 105.1 mm` to reuse `354-3M-06` (`8.48T` in mesh).* |
| **`G10` Joint Encoder *(Recommended)*** | **`AMT212D-V`** (`14-bit` multi-turn, `0.022°`, native `14-bit` framing match!) *(budget alt: `AMT212A-V`, `12-bit`, `$66.67`, `579` pcs)* | `1` | **`$75.14`** *(alt `$66.67`)* | **In stock (`155` pcs)** — DigiKey (`102-4700-ND`). **`AMT212` `VDD = 5.0 V`** (LaunchPad `+5 V` rail within USB budget). |
| **`G10` Encoder Cable** | **`AMT-06C-1-036`** (`36 in` shielded locking cable) | `1` | **`$33.64–$36.63`** | **In stock** — Mouser (`253` pcs, `$33.64`) / DigiKey (`385` pcs, `$36.63`) |
| **`G8` RS-485 Transceiver** | **`THVD1450DR`** (`3.0–5.5 V`, `±18 kV` ESD, `8-SOIC`) + `SOIC-8→DIP` breakout + `0.1 µF` bypass + `120 Ω` term resistor | `2` + kit | **`~$2.31` ea** (+ *`~$3–$6`*) | **In stock** — DigiKey. **WIRING HAZARD:** `THVD1450DR` has NO separate `VIO` pin and `F280049C` GPIOs are NOT `5 V`-tolerant → **tie `THVD1450DR` `VCC = 3.3 V` (NEVER `5 V`!)**. |
| **`G8` Driver EVM** | **`DRV8873H-Q1EVM`** *(or **`DRV8873HEVM`**)* | `1` | **`$106.73–$113.26`** | **In stock** — Mouser (`$106.73`) / DigiKey (`$113.26`); `DRV8873HEVM` `$106.85` DigiKey / `$82.50` TI Store (`DRV8243H-Q1EVM` `~$199.20` fallback). Active `DRV8873HPWPRQ1` / `HPWPR` H-suffix silicon. |
| **`G8` MCU** | **`LAUNCHXL-F280049C`** | `1` | **`$61.35`** | TI Store base (`$94.47` DigiKey backorder; check live Mouser `595-LAUNCHXLF280049C`) |
| **`G15` Brake-Chopper Bench Kit** | `HS25 3R3 J` (`3.3 Ω, 25 W`), `SMCJ26A`, `63MXG4700MEFCSN25X35` (`4,700 µF 63 V`), `LM4040B25`, `TLV3201` (`V_CC,max=5.5 V`), **`PSMN4R8-100BSE`** (`100 V` D2PAK), **`90–125 °C` thermal cutout bonded to `HS25` chassis** *(replaces ineffective `10 A` fuse!)*, **`10–12 V` gate-drive rail/driver or NPN/PNP level-shifter** *(drives `PSMN4R8-100BSE` at `V_GS = 10 V`!)*, **`5.0 V` aux regulator + `1–4.7 kΩ` `LM4040` bias R**, `10–100 kΩ` G–S pull-down, `10–22 Ω` `R_g`, + `0.1%` `RT0805BRD07{102K|10K|1M02}L` | `1` set | *est. `~$35–$55`* | DigiKey / Mouser — confirm live cart pricing (`IRLZ44N` `55 V` excluded!; `10 A` fuse excluded — will NOT open at `7.27 A`!) |
| **`G4` Safety Interlock *(if not on bench)*** | **`IDEC XW1E-BV412MR`** NC latching E-stop + **`Pilz PNOZ s4`** (`750104`) or **`Omron G7SA-3A1B-DC24`** + fast-decay Zener/TVS brake clamp | `1` set | *bench-existing or `~$60–$160`* | Required before Stage-1 `A5` Shot 3 (mid-decel E-stop drop) and any speed `> 1.4 rad/s` |
| **Bench PSU *(if not already on bench)*** | **`24 V DC ≥ 10 A`** regulated bench power supply (w/ verified current limit / foldback) | `1` | *bench-existing or `~$35–$80`* | Required for `BDPG-60-110` (`2.2 A` cont / `~10 A` transient) + `SWB-03` (`0.48 A` un-economized) + `G15` regen test |
| **Eliminated (DO NOT ORDER)** | ~~`Anaheim BDPG-36-57-R14`~~ · ~~`RobotShop 42PG-775-13 24V`~~ | `0` | *`$59` / `$43.95`* | Eliminated by [`g3_g2_screening_matrix.json`](g3_g2_screening_matrix.json) (`7 W` / `0.235 N·m` and `<13 A` / `24.5 A` stall / `Kt_est=0.0280`) |

**Stage-1 Core Subtotal (verified retail rows w/ recommended `AMT212D-V` `$75.14`, `SWB-03` `$32.67`, `AMT-06C-1-036` & `2× THVD1450DR`, excl. shipping/tax):** **`~$527–$536`** *(alt `AMT212A-V`: `~$518–$528`; plus est. `~$89–$148` for `72T`/coupler/shaft/belt kit, `SOIC-8` breakout, and complete `G15` gate-drive/cutout kit = **`~$616–$684`** before optional `G4` E-stop/relay, PSU, shipping & tax; zero OEM RFQs).*

---

## 5. Hard `DO-NOT-BUY` Reminders

- NO `DRV8243SQDGQRQ1` (SPI S-suffix) · NO `DRV8874` primary (`152.2 °C`) · NO `DRV8873HPWPT` for production (NRND — use **`DRV8873HPWPRQ1`**)
- NO `SB115-105-G` (backordered to April 2027) · NO `AMT102-V` joint sensor · NO `LPS22HB` / `LPS25HB` · NO `SMCJ33A` (`VC = 53.3 V`) · NO spring-loaded belt idlers

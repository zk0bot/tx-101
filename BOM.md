# TX-101 RC2 — Purchasable Bill of Materials (`BOM.md`)

> **PURCHASING HONESTY NOTICE — READ BEFORE ISSUING ANY PO**
> **TX-101 RC2 is a design release candidate, NOT a build release.** Physical bench gates **`G2`–`G15`** remain **OPEN** (starting with **`G3`** motor bench freeze).
> - **Stage 1 (`BENCH-FIRST` / `BUY`):** Purchasable commodity items that can be ordered immediately to stand up the **`G3` motor bench** and **`G11` tactile calibration rig**, plus frozen off-the-shelf station items with verified SKUs in the RC2 record.
> - **Stage 2 (`NOT YET FROZEN`):** Lines whose final SKU, vendor datasheet, or CAD fabrication files are gated on **`G2`, `G3`, `G4`, `G6`, `G8`, `G10`, `G13`, or `G15`** — **DO NOT issue production POs for these lines until the named gate closes.**
> - **Stage 3 (`ALTERNATE - DO NOT BUY` & `DO-NOT-BUY`):** Documented alternatives and explicitly banned/rejected parts — **never purchase alongside the default branch.**

Every part number, specification, cost band, and gate citation below traces strictly to [`DESIGN.md`](DESIGN.md), [`DECISIONS.md`](DECISIONS.md), and [`analysis/supply-chain.md`](analysis/supply-chain.md). Zero SKUs, vendors, or point prices have been invented.

---

## 1. Quick-Action Staging: `BENCH-FIRST` Orderable Lines (`G3` Motor Bench & `G11` Tactile Rig)

To unblock physical verification without waiting for post-bench CAD/PCB gates, stage these verified **`BENCH-FIRST`** lines first:

1. **`G11` Tactile Calibration Rig:** `LPS28DFW` barometric MEMS sensors (10 pcs/station), `TCA9548A` SparkFun Qwiic I²C Mux (1 pc), `LDT0-028K` TE Connectivity piezo film (`Newark #27AC7261`, 2 pcs), Smooth-On `Dragon Skin 10 NV` 2 lb trial silicone unit (1 kit).
2. **`G3` Motor Bench & Controller Harness:** `DRV8873HPWPR` #1 motor driver ICs (10 pcs ordered for 6 slots + 4 spares; verify `≥ 20 pcs` distributor stock at **G8**), `LAUNCHXL-F280049C` (`Mouser`) or `EK-TM4C123GXL` (`DigiKey`) MCU dev board (1 pc), `SMCJ26A` TVS backup diodes (2 pcs for **G15** bench scope proof), and **G3** vendor-datum/sample motor evaluation for **Branch A default** only.

---

## 2. Primary Drivetrain Motors (`J1–J3`) — UNMISSABLE BRANCH DISCIPLINE

> **CRITICAL PURCHASING RULE:** **Buy ONLY ONE primary motor branch.**
> - **Branch A (`50.4:1` default)** is the sole physics-passing default branch (`H1/H3/H4 PASS`).
> - **Branches B and C are `ALTERNATE - DO NOT BUY`** — **`G3` bench decides; buying more than one branch wastes company money.**

| Item Name | Exact Part Number / SKU | Qty (1 Complete Station) | Spec Note | Subsystem | Buy Flag | Gate Status |
|---|---|---:|---|---|---|---|
| Primary Motors `J1–J3` — **Branch A (Default `50.4:1`)** | `NOT YET FROZEN` (low-Kv industrial ferrite brushed PMDC, `N_plan = 14`, bare `Kt ≥ 0.058 N·m/A`, `≥ 0.12 N·m` cont. @ `≤ 2.0 A`, factory rear shaft) | 3 (+1 spare) | Default #1 branch (`258.63 N` driven crash PASS, `1.00×` inertia); per-SKU ferrite confirmation & 4-wire Kelvin/Ke/`I₀`/`45 °C` soak required (`$138–$257` class baseline for 3) | Motors (`J1–J3`) | **`BUY (DEFAULT)`** · **`BENCH-FIRST`** · **`NOT YET FROZEN`** | **OPEN — `G3`** (motor bench freeze; do not bulk-buy until SKU passes G3) |
| Primary Motors `J1–J3` — Branch B (Commodity Fallback `86.4:1`) | `IG-42 1:24` (SuperDroid encoder-equipped `IG42` class, `$83.89–$85.65 ea`) | 0 (3 if promoted) | Fallback #2 only (`317.37 N` driven crash FAIL; `0.89×` uncoupled margin; requires `I₀ ≤ 0.452 A` at G3; vendor datasheet unverified) | Motors (`J1–J3`) | **`ALTERNATE - DO NOT BUY`** (G3 bench decides; buying more than one branch wastes company money) | **OPEN — `G3` / `G9`** (do not purchase unless Branch A fails G3) |
| Primary Motors `J1–J3` — Branch C (High-Margin Alt `176.4:1`) | `IG-42 1:49` (SuperDroid `IG42` 1:49 class) | 0 (3 if promoted) | Documented #3 alt only (`389.05/352.11 N` crash FAIL; `3.55 rad/s < 4.7 rad/s` slew FAIL; `12.25×` inertia; `4.98` vs `5.31 N·m` unresolved) | Motors (`J1–J3`) | **`ALTERNATE - DO NOT BUY`** (G3 bench decides; buying more than one branch wastes company money) | **OPEN — `G3` / Founder Call** (do not purchase) |

---

## 3. Complete Line-Item Bill of Materials (1 Complete TX-101 RC2 Station)

| Item Name | Exact Part Number / SKU | Qty (1 Complete Station) | Spec Note | Subsystem | Buy Flag | Gate Status |
|---|---|---:|---|---|---|---|
| Flat Turret & Structural Plates (`6061-T6`) | `NOT YET FROZEN` (SendCutSend laser-cut `6061-T6` flat plates, `0.100"` / `0.187"` — no bending) | 1 set | Baseline `$55–$85/set`; requires exported DXF/STEP from production CAD | Frame (`F1`) | **`NOT YET FROZEN`** | **OPEN — `G6`** (CAD & structure quotes) |
| Bent Arm U-Channels & Wrist Clevises (`5052-H32`) | `NOT YET FROZEN` (SendCutSend press-brake bent `5052-H32`, `0.100"`) | 1 set | Baseline `$30–$50/set`; includes `F3` fold relief (`≈ −0.10 mm` @ `+97°`) & split side-access plate | Frame (`F1` / `F2`) | **`NOT YET FROZEN`** | **OPEN — `G6`** (CAD & structure quotes) |
| Impact Bumpers (Chest-Reachable & Exposed Edges) | `NOT YET FROZEN` (compliant bumper geometry, `A_eff ≥ 1.20 cm²` chest-reachable, `≥ 0.5–1.0 cm²` elsewhere) | 1 set | Zero exposed `0.100"` edges; sized against `287.60 N` conservative screening input | Safety (`B4`) | **`NOT YET FROZEN`** | **OPEN — `G6` / `G9`** (CAD + ISO/TS 15066 compliant assessment) |
| Coaxial Timing Belts (`J1`, `J2`, `J3`) | `HTD-3M-324` (Gates GT3-class HNBR or Kevlar-PU near-zero-stretch cord) | 3 (+2 spares) | `116 mm` centers (`322.28 mm` loop, `1.72 mm` locked jackscrew take-up); open-belt sign locked | Drivetrain (`D1`–`D3`, `F2`) | **`BENCH-FIRST`** | **OPEN — `G6` / `G12`** (Track-A endurance & `446 N` cord margin check) |
| Turret Bearings (`J1` Dual Pair) | `6808-2RS` (`40×52×7 mm` double-sealed) | 2 | Verified US retail `$19.99–$29.65 ea`; included in `$70–$120` bearings/fasteners kit | Drivetrain / Frame | **`BUY`** | **CLOSED (CAD fit verified in `G6`)** |
| Joint & Locked-Idler Bearings + Seals & Fasteners | `F688-2RS` (flanged double-sealed) + dowel pins + shoulder bolts + Viton V-rings | 1 kit (`8–10× F688-2RS`) | `$70–$120` combined kit allowance with `6808-2RS`, belts & Viton seals; final fastener count from CAD | Drivetrain / Frame (`F2`) | **`NOT YET FROZEN`** | **OPEN — `G6`** (final fastener count from CAD) |
| Locked Jackscrew / Eccentric Belt Idler Hardware | `NOT YET FROZEN` (rigid locked jackscrew/eccentric idler — strictly NO springs) | 3 | Tensioned to logged acoustic frequency target; `24–48 h` run-in check | Drivetrain (`F2` / `S4`) | **`NOT YET FROZEN`** | **OPEN — `G6` / `G12`** |
| Bench-Backup Capstan Cable (Consumable Only) | `1/16" 7×19 MIL-DTL-83420` galvanized carbon steel cable | 0 (optional bench backup) | `D/d = 28.9`, `SF = 7.53×`; bench-backup consumable only, NOT primary drive | Drivetrain (`D7`) | **`ALTERNATE - DO NOT BUY`** | **Not primary (optional bench stock only)** |
| Wrist & Gripper Motors (`J4`, `J5`, `J6` Revolute Jaw) | `NOT YET FROZEN` (2× `24 V` `28 mm` planetary + 1× backdrivable planetary revolute `J6`; RobotShop `28 mm` encoder class `$28.99 ea`, basket `$90–$150`) | 3 | `J4 ≥ 1.065 N·m` bare / `1.1483 N·m` full-dress hold; `J6` backdrivable `≥ 11.04 N/pad` @ `μ=0.5` & `2–3 N/pad` egg band | Wrist & Gripper (`J4–J6`, `Gp1`) | **`NOT YET FROZEN`** | **OPEN — `G13`** (J4–J6 motor/gearhead SKU + `45 °C` thermal soak freeze) |
| Spring-Applied Holding Brakes (`J2` / `J3`) | `NOT YET FROZEN` (`24 V` spring-applied power-off friction brake, non-permanent-magnet, Warner Electric FSB/XS class `≥ 0.25–0.5 N·m`) | 2 | `0 W` hold; coupled opposing hold `5.90 / 9.69 N·m`; `$60–$110` budget unproven (quote-only through Motion/Purvis) | Brakes (`B1` / `B2`) | **`NOT YET FROZEN`** | **OPEN — `G2`** (datasheet proof of spring-applied + rear-shaft/encoder stack-up) |
| Joint-Side Absolute Encoders (`J1–J3` min) | `AMT21` class (Same Sky capacitive RS-485 absolute; exact SKU & `CUI-313x` cables `NOT YET FROZEN`) | 3 (+1 spare) | Position truth of record (`S5`); verified rare-earth-free capacitive ASIC; stock & cables frozen at G10 | Sensing (`S1` / `S5`) | **`NOT YET FROZEN`** | **OPEN — `G10`** (captured stock check + cable SKUs) |
| Motor-Shaft Incremental Encoders (`J1–J3`) & `J4–J6` Encoders | `NOT YET FROZEN` (retained `J1–J3` motor-shaft incremental for `E3`/`S3` slip residuals + `J4–J6` output encoders) | 6 (`3` motor + `3` wrist/jaw) | Feeds 6-axis quadrature counters & exact decoupled slip residuals (`r2`, `r3`); `J1–J3` shares rear shaft with G2 brake | Sensing (`S1` / `S3`) | **`NOT YET FROZEN`** | **OPEN — `G10` / `G2`** (`J1–J6` encoder SKU freeze + brake stack-up) |
| Motor Driver ICs (#1 Primary) | `DRV8873HPWPR` (TI, `24-HTSSOP`, `150 mΩ`, `10 A` peak, `RθJA = 27.8 °C/W`) | 10 (`6` populated + `4` spares) | `Tj = 111.3 °C` @ `3.00 A / 55 °C` air; verify `≥ 20 pcs` distributor stock (`G8`) | Electronics (`E1`) | **`BENCH-FIRST`** · **`BUY`** | **OPEN — `G8`** (captured stock check + carrier layout) |
| Motor Driver ICs (#3 Backup Only — Hardware-Pin H-Suffix) | `DRV8243H-Q1` (hardware-pin H-suffix ONLY) | 0 | #3 fallback only if `DRV8873HPWPR` unavailable; SPI S-suffix `DRV8243SQDGQRQ1` is BANNED | Electronics (`E1`) | **`ALTERNATE - DO NOT BUY`** | **OPEN — `G8`** |
| Custom 6-Channel Motor Carrier PCB (Fab + SMT + RS-485 Transceiver) | `NOT YET FROZEN` (6-ch `DRV8873HPWPR` `24-HTSSOP` carrier + RS-485 transceiver) | 1 | Must achieve `RθJA ≤ 35 °C/W` as laid out; unpriced in baseline `$25–$55+` IC line | Electronics (`E4`) | **`NOT YET FROZEN`** | **OPEN — `G8`** (PCB quote + thermal layout verification) |
| Main 6-Axis Controller MCU | `LAUNCHXL-F280049C` (`Mouser`, `$73.62`, in stock) OR `EK-TM4C123GXL` (`DigiKey`, `$25.70`, in stock — NOT Mouser) OR `STM32G474RE` class | 1 | 6-axis hardware quadrature counting; external RS-485 transceiver required (`G8`) | Electronics (`E3`) | **`BENCH-FIRST`** · **`BUY`** | **OPEN — `G8`** (pair with RS-485 transceiver) |
| E-Stop Station & Dual-Channel `24 V` Force-Guided Safety Relay | `NOT YET FROZEN` (in-stock NC latching E-stop + dual-channel `24 V` force-guided relay; `$55–$90` budget) | 1 set | Dedicated pole cuts `24 V` brake coil (fast-decay Zener/TVS flyback) & asserts `nSLEEP/DISABLE`; `SB115-105-G` excluded | Safety (`B3` / `P-2`) | **`NOT YET FROZEN`** | **OPEN — `G4`** (captured in-stock substitute table; safety-critical before `> 1.4 rad/s`) |
| `18 V → 24 V ± 5%` Boost Stage (`≥ 15 A` / `360 W`) + Active `28–30 V` Brake-Chopper + `≥ 4,700 µF` (`≥ 50 V`) Bank + Pre-Charge | `NOT YET FROZEN` (boost + active `28.0–28.5 V` MOSFET chopper + `≥ 4,700 µF` low-ESR bulk + inrush pre-charge + ideal-diode keep-alive OR-ing) | 1 set | Mounted **downstream** of E-stop relay (`P-2`); holds `V_bus < 33 V` (`1.45 J` bounded to `34.5 V` by cap bank alone); unpriced in baseline `$45–$75+` | Power Bus (`E5` / `B6` / `P-1`–`P-2`) | **`NOT YET FROZEN`** | **OPEN — `G15`** (oscilloscope proof before `> 1.4 rad/s`) |
| Secondary Fast-Transient Bus TVS Diode | `SMCJ26A` (Littelfuse, `26 V` standoff, `VBR = 28.9–31.9 V @ 1 mA`) | 2 | Fast low-energy spike backup (`< 15 A`) downstream of E-stop relay; `0.4–0.9 V` separation from chopper verified in G15 | Power Bus (`E5` / `P-1`) | **`BENCH-FIRST`** · **`BUY`** | **OPEN — `G15`** (verified on bench oscilloscope) |
| Primary Tactile Barometric Sensors (5 taxels/finger) | `LPS28DFW` (STMicro, Mode 2: `260–4,060 hPa`, `200 Hz`, `0.57 Pa` RMS) | 10 | Wired `5 × 2` via `SA0` (`0x5C`/`0x5D`); replaces saturated `LPS22HB`; `α`/`k` calibrated in G11 | Tactile (`Gp3`) | **`BENCH-FIRST`** · **`BUY`** | **OPEN — `G11`** (bench calibration rig) |
| Tactile I²C Multiplexer | `TCA9548A` (SparkFun Qwiic Mux, DigiKey `$15.01`) | 1 | Uses 5 channels (`5 × 2` `SA0` array); mounts on local wrist daughter PCB distal to `J5` (`P-4`) | Tactile (`Gp3` / `P-4`) | **`BENCH-FIRST`** · **`BUY`** | **OPEN — `G11`** |
| Transient Tactile Piezo Film (1/finger) | `LDT0-028K` (TE Connectivity, `480 pF` typ., Newark `#27AC7261`, `$6.78 ea`) | 2 | Drives `1 ms` hardware-ISR contact stop, slip & crack abort; buffered on local wrist PCB distal to `J5` | Tactile (`Gp4` / `P-4`) | **`BENCH-FIRST`** · **`BUY`** | **OPEN — `G11`** |
| Tactile Pad Casting Silicone | `Dragon Skin 10 NV` (Smooth-On Shore 10A platinum silicone, `2 lb` trial unit, `$40.12`) | 1 unit | Vacuum-cast `3–4 mm` pads over `LPS28DFW` array; casts dozens of replacement pads | Tactile (`Gp3`) | **`BENCH-FIRST`** · **`BUY`** | **OPEN — `G11`** |
| Wrist/Gripper Daughter PCB & Shielded High-Flex `J5` Cable | `NOT YET FROZEN` (local piezo buffer/comparator + `TCA9548A` PCB distal to `J5`; shielded fine-strand silicone/PTFE cable across `320.0°` `J5`) | 1 set | Prevents raw high-Z piezo leads crossing `J5` alongside `24 V` PWM (`P-4`) | Wiring / Tactile (`W1` / `P-4`) | **`NOT YET FROZEN`** | **OPEN — `G6` / `G11`** |
| Main Harness Trunk Bundles (`24 V` Motor + Shielded `5 V` Encoder) | `NOT YET FROZEN` (two keyed locking trunk bundles, `XT30`/`JST-XH`, sleeving) | 1 set | Included in `$45–$75+` power/harness baseline; routing sweep verified in G6/G14 | Wiring (`W1` / `W3`) | **`NOT YET FROZEN`** | **OPEN — `G6` / `G14`** |
| Station Power Battery Pack (`20 V MAX / 8 Ah`) & Charger | `DCB208` (DeWalt `20 V MAX 8 Ah`, `$95–$159`) or `M18 8 Ah` class + charger (`NOT YET FROZEN`) | 1 pack (+ charger) | `129.6 Wh` usable (`~4.3 h` planning runtime, band `3.7–5.2 h`); charger unpriced | Station Power (`B6`) | **`BUY`** (pack) / **`NOT YET FROZEN`** (charger/dock) | **OPEN — `G15`** (hot-swap droop `< 5%`) |
| Edge Compute Module | `Jetson Orin Nano Super Developer Kit` (NVIDIA Marketplace, `$399`) + storage (`NOT YET FROZEN`) | 1 | `15 W` power budget; storage ships separately | Station Compute | **`BUY`** | **CLOSED (storage SKU open)** |
| Station Cameras (`top` / `front` / `wrist`, 2–3×) | `NOT YET FROZEN` (global-shutter camera SKUs unpriced; rolling-shutter floor `≥ $48–$104` for 2, e.g. `IMX219-160` `$24` / `IMX477` `$52`) | 3 (`top`, `front` 12° tilt, `wrist`) | `12°` down-tilted front mount frames all 7 poses; global-shutter SKU frozen at G6/G14 | Station Vision (`W2`) | **`NOT YET FROZEN`** | **OPEN — `G6` / `G14`** |
| Teleoperation Leader Arm | Stock SO-101 leader class (`≈ $108` parts delta) | 1 | Required for LeRobot teleop data collection until TX-101 leader exists | Station Teleop (`SW1`) | **`BUY`** | **OPEN — `G7`** (LeRobot software owner) |
| Field Spares Kit & IP54 Enclosures | 1× spare primary motor (`G3`) + 1× spare `AMT21` encoder (`G10`) + IP54 enclosures (`NOT YET FROZEN`) | 1 kit | Minimum credible spares `~$115–$120+`; IP54 enclosures unpriced | Spares / Enclosure | **`NOT YET FROZEN`** | **OPEN — `G3` / `G6` / `G10`** |

---

## 4. Explicit `DO-NOT-BUY` Exclusion Table (HARD BANS — VERBATIM FROM RECORD)

The purchaser MUST reject any quote, substitute, or BOM line proposing any of the following parts:

| Excluded Part / Substitute | Quantitative / Engineering Reason for Exclusion | Approved RC2 Replacement |
|---|---|---|
| **`DRV8243` S-suffix (`DRV8243SQDGQRQ1`)** | Banned SPI-controlled variant on motor power stages (`DESIGN.md` §4 / `E1`). | `DRV8873HPWPR` (#1); `DRV8243H-Q1` hardware-pin H-suffix only as #3 backup. |
| **`DRV8874` as primary driver** | Exceeds thermal limits at sustained clamp: **`Tj = 152.2 °C`** @ `3.00 A / 55 °C` (`> 125 °C` ceiling and `> 150 °C` operating max; `DECISIONS.md` `ADR-003`). | **`DRV8873HPWPR`** (`Tj = 111.3 °C` @ `3.00 A / 55 °C`, `RθJA = 27.8 °C/W`). |
| **`SB115-105-G` safety relay / E-stop** | Backordered at AutomationDirect until **April 2027** (`analysis/supply-chain.md` §2; `B3`). | In-stock NC latching E-stop + dual-channel `24 V` force-guided safety relay table (**`G4`**). |
| **`AMT102-V` as a joint sensor** | Incremental-only joint sensing loses absolute joint position on every power cycle or hot-swap (`ADR-006` / `S1`; Mouser stock = 1 unit). | **`AMT21`**-class RS-485 joint-side absolute encoders (`G10`) + retained motor-shaft incremental encoders. |
| **`LPS22HB` (and `LPS25HB`)** | `LPS22HB`'s `1,260 hPa` rail leaves only `246.75 hPa` (`0.0247 N/mm²`) headroom — **`10.1×` below** the `0.25 N/mm²` egg limit (`ADR-005`); `LPS25HB` caps at `25 Hz`. | **`LPS28DFW`** in Mode 2 (`3,046.75 hPa` headroom = `12.35×`, `200 Hz`, `0.57 Pa` RMS). |
| **Spring-loaded automatic belt idlers** | Bidirectional reversing drives (`189–446 N` tight-side) have no permanent slack span; spring idlers collapse/ratchet and corrupt chirp resonance (`ADR-002`). | **Rigid locked jackscrew / eccentric idler** (`F2` / `S4`). |
| **Any weld-assist or non-record substitute** (incl. `DRV8876` thermal fail `204 °C`, `SMCJ33A` `VC = 53.3 V > 40 V`, `IG-42` at `50.4:1` `0.51×` torque, self-locking worm `J6`, `DIGIT`, `FSR-402` primary, 4-bar linkage parts) | Violates verified RC2 physics, thermal, electrical surge, or compatibility fences (`DECISIONS.md` §§2–4). | Follow exact RC2 specification and close open gates **`G2`–`G15`** before substituting. |

---

## 5. Exact Cost Reconciliation (Verbatim to [`DESIGN.md`](DESIGN.md) Section 8)

| Roll-Up Scope | Verified Baseline Range (USD) | Open-Quote / Unpriced Items Reflected in `"+"` |
|---|---:|---|
| **Arm-Only Baseline** | **`$750–1,255`** (`≈ $750–$1,255+`) | Custom 6-ch carrier PCB fab + SMT (`G8`), wrist piezo daughter PCB (`G11`), `G15` boost/chopper/bulk-cap bank (`G15`), final SendCutSend DXF/STEP quotes (`G6`), brake quotes (`G2`), `AMT21` + `J4–J6` encoder cables (`G10`), RS-485 transceiver (`G8`). |
| **Station Additions (Priced Items)** | **`+$660–$820+`** | `20 V / 8 Ah` battery (`$95–$159`), Jetson Orin Nano Super (`$399`), 2–3 cameras (`≥ $48–$104+` rolling floor; global-shutter unpriced), SO-101 leader (`≈ $108`), minimum spares (`~$115–$120`), shipping & Texas sales tax (`$60–$100`). |
| **Complete Working Station Total** | **`$1,575–2,245+`** (`≈ $1,575–$2,245+`) | Includes arm + station additions; **the `"+"` is load-bearing** for unpriced RC2 hardware (`G8` PCB, `G15` bus protection, `G10` encoders/cables, `G11` tactile PCB, charger, IP54 enclosures, global-shutter cameras, and `G7` software labour). Single bottom-up quoted roll-up closes at **`G2`/`G3`/`G4`/`G8`/`G13`/`G15`** freeze. |

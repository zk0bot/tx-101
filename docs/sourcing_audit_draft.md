# TX-101 RC2 — `G4` / `G10` Verified US Sourcing & Zero-CNC Fabrication Audit (`PRE_G3_SOURCING_AUDIT_DRAFT`)

> **PURCHASING HONESTY NOTICE**
> Every part number, vendor channel, price band, and exclusion rule below traces strictly to [`../BOM.md`](../BOM.md), [`../DESIGN.md`](../DESIGN.md), and [`../analysis/supply-chain.md`](../analysis/supply-chain.md), combined with verified Draft PR #5 CAD/thermal findings (`cad/README.md`, `software/tx101_endurance_sim.py`). **Zero SKUs, distributors, lead times, or point prices have been invented.** Open gates **`G2`–`G15`** remain **`OPEN`**.

---

## 1. Zero-CNC Sheet-Metal & FDM Fabrication Matrix (`12/12` Audited CAD Parts)

TX-101 enforces a single canonical zero-CNC structural frame (`6061-T6` flat plates + `5052-H32` press-brake bent channels, matching SendCutSend's explicit rule that **`6061-T6` is NOT bent**), plus FDM PETG/PLA strictly for non-structural shrouds and silicone molds.

| Subsystem / Script | Part Name | Alloy / Process | Gauge (mm) | Bend / Print Rule | Export / Note |
|---|---|---|---:|---|---|
| `cad/tx101_rc2_g6_proto.py` | `base_turret_plate_6061` | `6061-T6` flat laser-cut | `4.75` (`0.187"`) | **Zero bends** | `flat_6061_base_turret_plate.dxf`; includes `HS25` dump-resistor holes & M3 witness hole |
| `cad/tx101_rc2_g6_proto.py` | `turret_side_plate_6061` (×2) | `6061-T6` flat laser-cut | `4.75` (`0.187"`) | **Zero bends** | `flat_6061_turret_side_plate.dxf`; `D3` asymmetric idler slot & poka-yoke tabs |
| `cad/tx101_rc2_g6_proto.py` | `upper_arm_u_channel_5052` | `5052-H32` press-brake bent | `2.54` (`0.100"`) | `r_in = 2.54 mm` (`1.0t`), `r_out = 5.08 mm` | `sheet_metal` DFM PASS (`spread = 0.0004`, `0` sharp edges) |
| `cad/tx101_rc2_g6_proto.py` | `forearm_u_channel_5052` | `5052-H32` press-brake bent | `2.54` (`0.100"`) | `r_in = 2.54 mm` (`1.0t`), `r_out = 5.08 mm` | `sheet_metal` DFM PASS (`spread = 0.0038`, `F2`/`F3` `2.5 mm` rounded reliefs) |
| `cad/tx101_rc2_g6_proto.py` | `front_cam_bracket_12deg_5052` | `5052-H32` bent | `2.54` (`0.100"`) | `12.0°` down-tilt (`step4_fov.py`) | `2.54 mm` uniform wall verified |
| `cad/tx101_rc2_g6_proto.py` | `j4_wrist_clevis_120deg_5052` | `5052-H32` press-brake bent | `2.54` (`0.100"`) | `r_in = 2.54 mm` (`1.0t`), `+120°` relief | `sheet_metal` DFM PASS (`spread = 0.0`, `0` sharp edges) |
| `cad/tx101_rc2_g6_proto.py` | `j4_dorsal_bridge_cap_5052` | `5052-H32` press-brake bent | `2.54` (`0.100"`) | `r_in = 2.54 mm` (`1.0t`), `0.15 mm`/side fit | `sheet_metal` DFM PASS (`spread = 0.0028`, `0` sharp edges) |
| `cad/tx101_rc2_g6_proto.py` | `wrist_cam_cradle_fdm` | FDM PETG | `2.00` walls | `r = 1.5 mm` fillets, `0` overhangs | `fdm` DFM PASS (`findings = []`, `4.3 g` non-conductive shroud) |
| `cad/tx101_rc2_g6_proto.py` | `g11_waffle_pad_mold_fdm` | FDM PLA | `≥ 2.43` min wall | `0` overhangs, `0` knife edges | `fdm` DFM PASS (`findings = []`, `p01 = 3.5 mm`, `±30 mm` pins) |
| `cad/tx101_b6_battery_dock.py` | `b6_base_plate_6061` | `6061-T6` flat laser-cut | `4.75` (`0.187"`) | **Zero bends** | `flat_6061_b6_base_plate.dxf`; shared stock with turret plate |
| `cad/tx101_b6_battery_dock.py` | `b6_dock_riser_5052` | `5052-H32` press-brake bent | `2.54` (`0.100"`) | `r_in = 2.54 mm` (`1.0t`), `r_out = 5.08 mm` | `sheet_metal` DFM PASS (`spread = 0.0`, `27.46 mm` PCB bay) |
| `cad/tx101_b6_battery_dock.py` | `b6_tool_battery_shoe_fdm` | FDM PETG | `2.50` walls | `0` overhangs, `0` knife edges | `fdm` DFM PASS (`OPEN_G15` generic terminal pitch) |

- **Locked sheet-metal fastener rule (Sprint 6 `gemcad_check_step` audit):** Direct tapping thin `2.54 mm` (`0.100"`) `5052-H32` provides only `2.80–3.46 mm` engagement (`< 3.60 mm = 1.2×D` for M3). **Through-bolt all `J4` bridge-cap and cradle joints using `M3 × 10 mm` SHCS + `DIN 985` nylon-insert locknuts.**
- **Regional laser/brake note (verified in `analysis/supply-chain.md` §1):** SendCutSend (`Arlington, TX`, ISO-9001 facility) offers free US shipping over `$39`, though orders auto-route across Reno / Paris KY / Arlington rather than guaranteeing local fulfillment. Exact part quotes remain **`OPEN GATE G6`** pending vendor-frozen motor/brake datums.

---

## 2. Verified US Domestic Channels & First-Dollar `BENCH-FIRST` Staging

Per the locked TX-101 v1 ADR, stand up the parallel **`G11` tactile rig** and **`G3`+`G15` single-axis motor/regen bench** *before* ordering full 6-DOF metal (`G6`):

| Bench Rig | Verified Item / SKU | Qty | Verified US Channel & Price Evidence | Critical Engineering / Lead-Time Note |
|---|---|---:|---|---|
| **`G11` Tactile** | `LPS28DFW` barometric MEMS (Mode 2) | `10` | STMicro / US distributors (unit pricing **`OPEN GATE G11`**) | `3,046.75 hPa` headroom (`12.35×` `LPS22HB`), `200 Hz`, `0.57 Pa` RMS |
| **`G11` Tactile** | `TCA9548A` SparkFun Qwiic I²C Mux | `1` | **DigiKey (`$15.01`)** | 5 channels for `5 × 2` `SA0` (`0x5C`/`0x5D`) array |
| **`G11` Tactile** | `LDT0-028K` TE Connectivity piezo film | `2` | **Newark `#27AC7261` (`$6.78 @ qty 1`, `4,787` in stock)** | Drives `1 ms` hardware-ISR contact stop (prevents barometric-lag overshoot) |
| **`G11` Tactile** | Smooth-On `Dragon Skin 10 NV` (`2 lb` trial) | `1` | **Smooth-On US domestic (`$40.12`)** | Vacuum-cast into `g11_waffle_pad_mold_fdm`; casts dozens of replacement pads |
| **`G3`+`G15` Bench** | `DRV8873HPWPR` (#1 primary driver IC) | `10` | **Mouser Electronics (`Mansfield, TX`) / TI US** (`$2–$3 ea` class) | `6` populated + `4` spares; **Sprint 2 rule:** hold PCB `RθJA ≤ 34.5 °C/W` OR derate sustained clamp to `≤ 2.95 A` @ `55 °C` |
| **`G3`+`G15` Bench** | `LAUNCHXL-F280049C` **OR** `EK-TM4C123GXL` | `1` | **Mouser (`$73.62`, in stock)** OR **DigiKey (`$25.70`, in stock)** | **Lead-time warning:** `EK-TM4C123GXL` is **`12-week` lead at Mouser** — buy from **DigiKey**! |
| **`G3`+`G15` Bench** | `SMCJ26A` Littelfuse TVS backup | `2` | US distributors | `26 V` standoff, `VBR = 28.9–31.9 V @ 1 mA`; secondary fast-spike backup downstream of E-stop relay |
| **`G3`+`G15` Bench** | `HTD-3M-324` GT3 / Kevlar-PU timing belt | `3` (+`2` spares) | US industrial belt distributors | `116 mm` centers (`322.28 mm` loop, `1.72 mm` locked jackscrew take-up) |
| **`G3`+`G15` Bench** | Branch A default motor sample (`50.4:1`) | `1` (eval) | **`NOT YET FROZEN`** (`$138–$257` class baseline for 3) | **Buy ONLY Branch A default for eval** — Branches B & C are `ALTERNATE - DO NOT BUY` |

---

## 3. Open Procurement Gates (`G2`–`G15`) & Closure Evidence Checklists

| Gate | Status | Blocking Item(s) | Exact Closure Evidence Required |
|---|---|---|---|
| **`G2`** | **OPEN** | `J2`/`J3` `24 V` spring-applied friction brakes (Warner Electric FSB/XS class, quote-only Motion/Purvis) | Orderable SKU + quote + datasheet proof of **non-PM spring-applied** topology + rear-shaft stack-up with `S1` encoder |
| **`G3`** | **OPEN** | Branch A `J1–J3` industrial ferrite brushed PMDC SKU (`N_plan = 14`, `Kt ≥ 0.058 N·m/A`) | Named SKU + vendor ferrite confirmation (rare-earth-free check) + 4-wire Kelvin `R_m`, `Ke`, `I₀`, `45 °C` soak `< 105 °C` |
| **`G4`** | **OPEN (Safety)** | In-stock NC latching E-stop + dual-channel `24 V` force-guided safety relay (`$55–$90` budget) | Captured distributor listings proving **in-stock** substitutes (**`SB115-105-G` is backordered to April 2027 — excluded**) |
| **`G6`** | **OPEN** | Final SendCutSend DXF/STEP quotes + `F688-2RS` / fastener / bumper kit count | Regenerated DXFs/STEPs after `G2`/`G3`/`G13` freeze + captured vendor quotes |
| **`G8`** | **OPEN** | `DRV8873HPWPR` stock capture + 6-ch carrier PCB fab/SMT + RS-485 transceiver | **`≥ 20 pcs` distributor stock capture** + quoted PCB/SMT + thermal proof of **`RθJA ≤ 34.5 °C/W`** (or `≤ 2.95 A` clamp @ `55 °C`) |
| **`G10`** | **OPEN** | `AMT21`-class RS-485 absolute encoders (`J1–J3` min) + `CUI-313x` cables + `J4–J6` output encoders | Captured stock check + frozen orderable SKUs + power-loss/homing procedure |
| **`G11`** | **OPEN** | `LPS28DFW` unit pricing + wrist piezo daughter PCB quote + elastomer calibration | Measured `α`/`k`/`μ` on vacuum-cast `Dragon Skin 10 NV` pads + `≥ 60` consecutive zero-fracture egg grasps |
| **`G12`** | **OPEN** | `HTD-3M-324` belt life, `446 N` cord margin, & physical harness-flex routing | Track-A locked-idler endurance data + physical sweep verifying `cab_*` flex loops |
| **`G13`** | **OPEN** | `J4–J6` `28 mm` planetary + backdrivable revolute `J6` SKUs | Orderable SKUs + `45 °C` thermal soaks (`J4 ≥ 1.1483 N·m` full-dress) + `J6` dual force band |
| **`G15`** | **OPEN (Safety)** | `18 V → 24 V` boost + active `28.0–28.5 V` chopper + `≥ 4,700 µF` (`≥ 50 V`) + OR-ing stage | Orderable BOM + **oscilloscope proof** (`V_bus < 33 V`, `0.4–0.9 V` chopper/TVS separation, `< 5%` droop at `≤ 2.0 ms` OR-ing gap) **before `> 1.4 rad/s`** |

---

## 4. Hard `DO-NOT-BUY` Exclusion Cross-Check (Verbatim from `BOM.md` §4)

Reject any PO, vendor substitute, or community PR proposing any of the following:

1. **`DRV8243` S-suffix (`DRV8243SQDGQRQ1`)** — Banned SPI-controlled variant (`DRV8873HPWPR` #1; `DRV8243H-Q1` hardware-pin H-suffix only as #3 backup).
2. **`DRV8874` as primary driver** — Hits `Tj = 152.2 °C` @ `3.00 A / 55 °C` (`> 125 °C` ceiling & `> 150 °C` operating max).
3. **`SB115-105-G` safety relay / E-stop** — Backordered at AutomationDirect until **April 2027**.
4. **`AMT102-V` as a joint sensor** — Incremental-only loses absolute joint truth on power loss / hot-swap (Mouser stock = `1`).
5. **`LPS22HB` and `LPS25HB`** — `LPS22HB` saturates `10.1×` below the `0.25 N/mm²` egg limit; `LPS25HB` caps at `25 Hz`.
6. **Spring-loaded automatic belt idlers** — Bidirectional reversing drives (`189–446 N` tight-side) collapse/ratchet spring idlers and corrupt acoustic chirp tensioning.
7. **Other excluded substitutes:** `DRV8876` (`204 °C` thermal fail), `SMCJ33A` (`VC = 53.3 V > 40 V`), `IG-42` at `50.4:1` (`0.51×` torque), self-locking worm `J6`, `DIGIT`, `FSR-402` primary, and 4-bar linkage parts.
8. **Multi-branch buying:** Buy **ONLY Branch A (`50.4:1` default)** — Branches B (`IG-42 1:24`) and C (`IG-42 1:49`) are `ALTERNATE - DO NOT BUY`.

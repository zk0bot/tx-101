# TX-101 Stage-2 `Concept C-Rev2.11` Maintenance, Spare-Parts & Field-Serviceability Schedule

> **Status:** `SIM_SCREENING_ONLY` · Physical Bench Gates **`G2–G15 OPEN`** · `stage2_full_metal_ready = false` · `physical_bench_signoff_complete = false` · **Stage-1 bench order remains on Founder `HOLD` (zero spend, zero purchases, zero supplier outreach).**
> **Honesty & Pricing Fence:** **Zero fabricated distributor pricing or vendor quotes** and **zero fabricated endurance wear-life hours** (all empirical replacement intervals remain **`BENCH_TBD`** until empirical `G2/G3` belt fatigue, `G5/G10` thermal soak, and `G11` tactile wear benches close).
> **Authoritative Cross-References:** Reconciled 1-to-1 against [`docs/concept_c_rev211_hardware_kit.json`](concept_c_rev211_hardware_kit.json) (`46/46` modeled COTS + `19/19` unmodeled `G6` hardware bins = **`123` net pcs/arm + `59` bench spares = `182` total kit pcs**), [`docs/concept_c_rev211_assembly_runbook.md`](concept_c_rev211_assembly_runbook.md), [`docs/concept_c_rev211_commissioning_contract.json`](concept_c_rev211_commissioning_contract.json) (`10/10` firmware safety invariants), [`docs/concept_c_rev211_harness_and_umbilical_spec.json`](concept_c_rev211_harness_and_umbilical_spec.json) (`7/7` harness invariants), and [`docs/concept_c_rev26_g6_detail_pack.md`](concept_c_rev26_g6_detail_pack.md).

---

## 1. Field-Serviceability & Modular Access Procedures (`6` Service Points)

Every wear-prone component on `Concept C-Rev2.11` is engineered for modular field access using standard metric hex keys (`1.5 / 2.0 / 2.5 / 3.0 / 4.0 / 5.0 mm`) plus a `7 mm` wrench for `M4` nylon-insert locknuts, without disassembling press-fit structural bearings (`6810-2RS`, `6804-2RS`) or unsoldering harnesses:

| Procedure | Serviceable Subsystem | Fastener / Access Path | Required Re-Verification Before Return to Service |
| :--- | :--- | :--- | :--- |
| **A. Gripper Blade & Tactile Pad Swap** | `blade_r`, `blade_l` (`4.0×14.0 mm` 6061 Z-lap jaws) & `pad_r`, `pad_l` (`G11-FTO` strain-gauge pads; `LPS28DFW` strictly lab-only) | Remove **`4× M2×8`** vertical Z-lap screws (`2×` per jaw at `X = 101.50, 106.00 mm`). **Zero split-palm disassembly required.** Seat `X = 108.7` shear shoulder flush on reinstall. | Run dead-weight calibration & pad self-friction tare via [`tools/tactile-cal/index.html`](../tools/tactile-cal/index.html); verify `0.60–69.60 mm` clear stroke & `<= 10.7 N/jaw` hardware pinch limit. |
| **B. Split-Palm Rack, `J6` Gear Train & Thermal Bridge Service** | `grip_body_front`/`rear` (Delrin/POM), `rack_r`/`rack_l`, `j6_bevel_in`/`input_pinion`/`transfer_gear`/`rack_pinion`, hybrid `4× F684ZZ` (`3× j6_gear_base` + `1× grip_body_rear Z = 28.0 mm`) + `2× MR74ZZ` (`grip_body_rear Z = 0.0, 13.6 mm` blind stepped POM pockets per pre-G6 `S4B_2`), `0.30 mm` thrust washers, `j6_motor` | Remove **`4× M3×20`** SHCS (`2× Ø3×12 mm` dowels locate palm) for open-front drop-in rack access; **`4× M2.5×8`** for removable `j6_bevel_cap`; **`2× M2×8`** on symmetric `±X` ears for `j6_motor_endcap`. Refresh **high-k thermal grease** (`0.15 mm` radial bore) and **`0.5 mm` TIM pad** (`0.40 mm` thermal-bridge lap). | Verify `>= 2.79` engaged rack pitches across `100%` of stroke, `3.4 mm` ISO 13857 front slots `14.30 mm` flush-bolted ahead of `14T` pinion (`7.11×` min), hardware `J6 <= 0.16 N·m` / `10.7 N/jaw`, and `<= 51 °C` (`1.2 W` foldback) thermal check (`G10`). |
| **C. `C-Rev2.11` Elbow Belt (`426-3MGT-15`) & `Ø18.0 mm` Roller Swap** | `j3_upper_belt` (`426-3MGT-15`, `142T`), `j3_elbow_idler` (`2× 625-2RS` inside ground `Ø18.0 mm` sleeve), `j3_elbow_belt_guard` | Remove **`4× M3×8`** clamshell screws on split `j3_elbow_belt_guard`; loosen **Class 10.9 `M5` precision shoulder bolt** in the `5.80 mm` G6 vertical stadium slot (`z_i = 18.60..24.40 mm`, nominal `20.93 mm` per `S3` exact `b_bot = -pi/2 - phi_bot`). Swap belt or press fresh `625-2RS` bearings (`TIR <= 0.05 mm`). | Confirm `13.34°` nominal wrap (`17.60°` WC-loose) & `11.79T` mesh on `24T`, zero belt/clamshell rub across `q3 = -115°..+115°` (`±2.01 rad`, incl. pre-G6 `S3` `fore.f_shell_hi/lo` `X = 54.0..149.0 mm` `+0.7563 mm` clear at `q3 = -115°`), acoustic pluck check via [`tools/belt-tuner/index.html`](../tools/belt-tuner/index.html) *(Custom Span / Belt mode for `3MGT`)*, and `2.5°` coaxial slip observer clear. |
| **D. `9 mm` Turret Base Belts (`414-3MGT-09`, `360-3MGT-09`) & Idlers** | `j2_base_belt` (`414-3MGT-09`), `j3_base_belt` (`360-3MGT-09`), `j2_idler`, `j3_base_idler`, `j2/j3_belt_guard` | Remove **`4× M3×8`** per split base belt guard clamshell (`8×` total); adjust **`4× M4×16`** eccentric slot bolts + nylon-insert locknuts (`±3.0 mm` slot travel on `turret_deck`). | Verify `>= 6` teeth in mesh on `20T` pinions, zero lid-slot exposure when guards close, and log `0 / 24 / 48 h` run-in pluck frequency ([`tools/belt-tuner/index.html`](../tools/belt-tuner/index.html), *Custom Span / Belt mode for `3MGT`*). |
| **E. Radial `SWB-01` Brake & `AMT212D-V` Rear Encoder Access** | `j2_brake`, `j3_brake` (`SWB-01`), `j2_enc`, `j3_enc` (`AMT212D-V`), `port_cover_j2`, `port_cover_j3` | Remove **`4× M3×6`** captive stainless screws per conformal radial service cover (`8×` total). **Zero dome removal required** for visual inspection or encoder diagnostic probing. | Verify `24 V` battery-backed manual-release circuit (ISO 10218-1), `12 V` PWM hold (`1.25 W/brake`), and `AMT21` 14-bit parity check (`tx101_commissioning_selftest.py`). |
| **F. Dome Thermal Plenum, Cooling Fan & Umbilical Grommet** | `dome_pos_x`/`neg_x`, `dome_lid_pos`/`neg`, `cooling_fan` (`40×40×10 mm`), `fan_shroud`, silicone foam seams, `Ø20 mm` split EPDM grommet | Remove **`8× M3×8`** dome-to-deck captive screws (`4× M3×16` for fan + shroud). Inspect `5`-slot `3.5 mm` ISO 13857 `-X` intake grille, foam lap seams, `Ø16 mm` grommet clear ID (`31.75%` fill), and `19.0 mm` harness clearance behind `f_cross_tie`. | Confirm unobstructed airflow (`34.3 W` dome screening budget; escalate to `40×20 mm` high-SP fan if `G5` hot spots approach `65 °C`), intact shield grounding, and zero cable chafe. |

---

## 2. Prototype Bench Inspection Triggers & Pass/Replace Thresholds (`G2–G15 OPEN`)

> **No Fabricated Wear Hours:** Empirical cycle-life replacement intervals (`hours` or `cycles`) are intentionally marked **`BENCH_TBD`** until physical `G2/G3`, `G5/G10`, and `G11` endurance runs produce measured wear curves. Use the deterministic event-based triggers below during prototype bench bring-up:

| Subsystem | Prototype Inspection Trigger | Empirical Life Interval | Measurable Pass / Replace Threshold | Verification Tool / Contract |
| :--- | :--- | :---: | :--- | :--- |
| **`414-3MGT-09` & `360-3MGT-09` Base Belts** | `0 / 24 / 48 h` run-in + after any E-stop brake slam (`314.1 N` / `478.9 N` back-drive upper bound) | `BENCH_TBD` (`G2/G3 OPEN`) | Zero frayed cords, zero tooth shear, `>= 6` teeth in mesh, pluck `f1` within target band, coaxial slip observer `< 2.5°` | [`tools/belt-tuner/index.html`](../tools/belt-tuner/index.html) *(Custom Span / Belt)* & [`docs/concept_c_rev211_commissioning_contract.json`](concept_c_rev211_commissioning_contract.json) |
| **`426-3MGT-15` Elbow Belt & `Ø18.0 mm` Roller (`2× 625-2RS`)** | `0 / 24 / 48 h` run-in + after any E-stop slam (`523.6 N` / `798.1 N` back-drive upper bound) | `BENCH_TBD` (`G2/G3 OPEN`) | Zero reverse-bend back-crack or edge wear on `426-3MGT-15`; roller `TIR <= 0.05 mm`, smooth bearing spin, zero `M5` shoulder-bolt slip in `5.80 mm` G6 vertical slot (`z_i = 18.60..24.40 mm`) | [`docs/concept_c_rev26_g6_detail_pack.md`](concept_c_rev26_g6_detail_pack.md) §3 |
| **`SWB-01` Rear Brakes (`J2` / `J3`)** | Pre-energize daily + after any emergency power-loss drop | `BENCH_TBD` (`G4/G9 OPEN`) | Holding torque `>= 2.0×` FoS (`10.8 / 11.0 N·m` nominal = `2.84× / 3.72×`), clean `24 V` battery manual release, `12 V` PWM hold `<= 1.25 W/brake` | [`tools/brake-power-calc/index.html`](../tools/brake-power-calc/index.html) |
| **Dome (`34.3 W`) & `J6` Sleeve (`1.2 W`) Thermal Path** | Every `G5/G10` full-load `500 g` soak + after any motor/sleeve reassembly | `BENCH_TBD` (`G5/G10 OPEN`) | Dome internal air `<= 65 °C` (`<= 85 °C` ferrite), intake grille dust-free (`630 mm²`), `j6_motor_sleeve <= 51.0 °C` (ISO 13732-1), intact TIM/grease bridge | [`docs/concept_c_rev211_commissioning_contract.md`](concept_c_rev211_commissioning_contract.md) |
| **`G11-FTO` Tactile Pads & `2× M2` Z-Lap Blades** | After any jaw impact, blade swap, or provisional bring-up zero-point drift `> 0.3 N` *(final `G11` threshold `BENCH_TBD`)* | `BENCH_TBD` (`G11 OPEN`) | Clean zero-tare self-friction check, fragile-object soft-close `<= 2.5 N/jaw`, zero elastomer delamination or Z-lap fastener looseness | [`tools/tactile-cal/index.html`](../tools/tactile-cal/index.html) |
| **Umbilical Harness (`Ø36 / Ø16 mm`) & `AMT212D-V` RS-485** | After any `100` full-ROM cycles during bring-up + after dome/guard opening | `BENCH_TBD` (`G8/G10 OPEN`) | Zero jacket abrasion at `Ø20 mm` split EPDM grommet or `f_cross_tie` (`19.0 mm` clear), `0` RS-485 parity errors (`2 Mbaud / 1 kHz`, `36.0%` util), intact single-point shield ground | [`docs/concept_c_rev211_harness_and_umbilical_spec.md`](concept_c_rev211_harness_and_umbilical_spec.md) |
| **Base Clamping (`4× M6×20`) & Structural Fasteners** | Before every powered bench session | `Pre-session mandatory` | All `4× M6×20` bench clamp bolts torqued tight (`r_clear >= 145 mm` free zone); zero witness-mark movement on `M4` cradle/cross-tie bolts | [`docs/concept_c_rev211_assembly_runbook.md`](concept_c_rev211_assembly_runbook.md) Stage 6 |

---

## 3. Recommended Prototype Field Spare-Parts Kit (Zero Fabricated Pricing)

### Tier 1 — High-Turnover Wear & Consumable Modeled COTS / Custom Spares (Recommended Per Prototype Bench)

| Spare Item | Mapped CAD Solid(s) | Recommended Bench Spare Qty | Notes / Open Gate |
| :--- | :--- | :---: | :--- |
| **Gates PowerGrip GT3 `414-3MGT-09`** (`138T`, `9 mm`) | `turret.j2_base_belt` | `+1` | Clears ISO 13050 `-0.50 mm` short extreme (`+2.623 mm` min slack); `G2/G3 OPEN` |
| **Gates PowerGrip GT3 `360-3MGT-09`** (`120T`, `9 mm`) | `turret.j3_base_belt` | `+1` | Clears ISO 13050 `-0.50 mm` short extreme (`+0.551 mm` min slack); `G2/G3 OPEN` |
| **Gates PowerGrip GT3 `426-3MGT-15`** (`142T`, `15 mm`) | `upper.j3_upper_belt` | `+1` | Primary `C-Rev2.11` elbow belt (`+0.334 mm` min ISO 13050 slack); `G2/G3 OPEN` |
| **Replaceable `4.0×14.0 mm` 6061 Z-Lap Jaw Blades** | `wrist.blade_r`, `wrist.blade_l` | `+1 pair` (`2` pcs) | Swaps via `4× M2×8` without opening split palm |
| **Custom `G11-FTO` Strain-Gauge Tactile Pads** | `wrist.pad_r`, `wrist.pad_l` | `+1 pair` (`2` pcs) | Production default (`LPS28DFW` strictly lab-only); `G11 OPEN` |
| **`40×40×10 mm` `24 V` Axial Dome Fan** *(+ `40×20 mm` high-SP fallback)* | `turret.cooling_fan` | `+1` | Escalate to `40×20 mm` high-SP if `G5` `34.3 W` soak hot spots approach `65 °C` |

### Tier 2 — Complete `19/19`-Bin Unmodeled `G6` Hardware Bench Spares (Exact Match to `concept_c_rev211_hardware_kit.json`)

Exact reconciliation: **`123` net pcs/arm** (`99` metric fasteners + `24` dowels, miniature bearings, E-clips, TIM/seals) + **`59` recommended bench spares** = **`182` total kit pcs** across all **`19` unique kitting bins**:

| # | Category | Hardware Item (Exact `concept_c_rev211_hardware_kit.json` Label) | Qty / Arm | Bench Spares | Total Kit Qty |
|---:|:---|:---| :---: | :---: | :---: |
| 1 | Fastener (SHCS / Shoulder) | `M6×20 Class 10.9 SHCS + hardened washer` | `4` | `+2` | **`6`** |
| 2 | Fastener (SHCS / Shoulder) | `M5 Class 10.9 precision shoulder bolt (w/ locknut or straddle pin option)` | `1` | `+1` | **`2`** |
| 3 | Fastener (SHCS / Shoulder) | `M4×25 Class 12.9 SHCS` | `8` | `+4` | **`12`** |
| 4 | Fastener (SHCS / Shoulder) | `M4×16 Class 12.9 SHCS + nylon-insert locknut` | `4` | `+2` | **`6`** |
| 5 | Fastener (SHCS / Shoulder) | `M4×12 Class 12.9 SHCS` | `18` | `+6` | **`24`** |
| 6 | Fastener (SHCS / Shoulder) | `M3×20 Class 12.9 SHCS` | `4` | `+2` | **`6`** |
| 7 | Fastener (SHCS / Shoulder) | `M3×16 Stainless SHCS` | `4` | `+2` | **`6`** |
| 8 | Fastener (SHCS / Shoulder) | `M3×10 Class 12.9 SHCS` | `12` | `+6` | **`18`** |
| 9 | Fastener (SHCS / Shoulder) | `M3×8 Stainless SHCS (captive / clamshell / pinch)` | `26` | `+8` | **`34`** |
| 10 | Fastener (SHCS / Shoulder) | `M3×6 Stainless captive screw` | `8` | `+2` | **`10`** |
| 11 | Fastener (SHCS / Shoulder) | `M2.5×8 Class 12.9 SHCS` | `4` | `+2` | **`6`** |
| 12 | Fastener (SHCS / Shoulder) | `M2×8 Class 12.9 SHCS` | `6` | `+4` | **`10`** |
| 13 | Dowel, Miniature Bearing & Retention | `Ø3×12 mm hardened alloy steel dowel pin (ISO 2338 m6)` | `6` | `+4` | **`10`** |
| 14 | Dowel, Miniature Bearing & Retention | `F684ZZ flanged miniature ball bearing (Ø4×Ø9×4 mm, Ø9 H7 pocket)` | `6` | `+2` | **`8`** |
| 15 | Dowel, Miniature Bearing & Retention | `625-2RS miniature bearing (Ø5×Ø16×5 mm) (for Ø18.0 mm elbow idler sleeve)` | `2` | `+2` | **`4`** |
| 16 | Dowel, Miniature Bearing & Retention | `Ø4 mm retaining E-clip (DIN 6799, carbon spring steel)` | `6` | `+6` | **`12`** |
| 17 | Thermal, Sealing & Cable Protection | `0.5 mm silicone TIM pad (>= 3.0 W/m·K) + high-k thermal grease` | `2` | `+2` | **`4`** |
| 18 | Thermal, Sealing & Cable Protection | `Closed-cell silicone foam sealing strip (0.8–1.0 mm thick, adhesive-backed)` | `1` | `+1` | **`2`** |
| 19 | Thermal, Sealing & Cable Protection | `Elastomeric split umbilical grommet (Ø20 mm panel bore, Shore 60A EPDM/silicone)` | `1` | `+1` | **`2`** |
| — | **TOTAL (`19/19` BINS)** | **Exact Parity with `docs/concept_c_rev211_hardware_kit.json`** | **`123`** | **`+59`** | **`182`** |

> **Pre-G6 `S4B-1` / `S4B-2` Kitting Delta Note (Bins #14 & #16):** The 19-bin table above preserves exact 1-to-1 parity with the frozen Round-11 R2 CAD manifest in `docs/concept_c_rev211_hardware_kit.json`. Prior to cutting Stage-2 metal, apply the live-OCCT-verified `S4B-1` / `S4B-2` substitution ([`docs/concept_c_rev211_pre_g6_cad_verification.md`](concept_c_rev211_pre_g6_cad_verification.md)): split Bin #14 (`6× F684ZZ`) into **`4× F684ZZ`** (`3× j6_gear_base` + `1× +X-flanged Z = 28.0 mm grip_body_rear`) + **`2× MR74ZZ`** (`Ø4×Ø7×2.50 mm` at `Z = 0.0, 13.6 mm grip_body_rear`, plus `+2` bench spares), and supersede Bin #16's `-X` counterbore `E-clips` with **`6× Ø4×Ø5.5×0.30 mm` inner-race thrust washers** (keeping optional E-clip on the open-air `Z = 28.0 mm` `-X` stub).

### Tier 3 — Low-Turnover Structural Bearings & Electro-Mechanical Shelf Spares (Multi-Unit / Endurance Bench Only)

| Spare Item | Mapped CAD Solid(s) | Recommended Multi-Unit Shelf Qty | Open Gate |
| :--- | :--- | :---: | :--- |
| **`6810-2RS` Deep-Groove Bearing** (`Ø50×Ø65×7.0 mm`) | `base.brg_lower`, `base.brg_upper` | `+2` | `Ø65 H7 / Ø50 js6` (`G6 OPEN`) |
| **`6804-2RS` Deep-Groove Bearing** (`Ø20×Ø32×7.0 mm`) | `upper.j3_coax_brg_6804` | `+1` | `Ø32 H7 / Ø20 js6` (`G6 OPEN`) |
| **Same Sky `AMT212D-V` Modular Encoder** (`RS-485`) | `turret.j2_enc`, `turret.j3_enc`, `turret.j2_out_enc`, `fore.j3_out_enc` | `+1` | Written SKU/COO gate `OPEN` |
| **Ogura / Thomson `SWB-01` Rear Holding Brake** (`24 V`) | `turret.j2_brake`, `turret.j3_brake` | `+1` | Written SKU/COO & ISO 10218-1 release `OPEN` |

---

## 4. Mandatory Post-Maintenance Return-to-Service Gate

Before re-energizing `24 V` drive power after any service procedure above:
1. Confirm **`4× M6×20`** base clamp bolts are torqued tight and `r_clear >= 145 mm` tabletop keep-out zone is clear.
2. Perform an unpowered full-ROM hand sweep using the **`24 V` battery-backed `SWB-01` manual-release circuit** (zero clash, smooth umbilical motion, `<= 0.05 mm` elbow roller TIR).
3. Run the software pre-energize verification suite:
   - `python software/tx101_commissioning_selftest.py` (`14/14` software safety/comms checks PASS)
   - `python software/tx101_concept_c_rev211_commissioning_contract.py` (`10/10` firmware safety invariants PASS)
   - `python software/tx101_concept_c_rev211_harness_audit.py` (`7/7` harness & RS-485 invariants PASS)
4. Re-confirm controller enforcement of `docs/concept_c_rev211_commissioning_contract.json` (`J1` cubic SLS `>= 2.80 s`, `2.5°` coaxial slip observer trip, `J6 <= 10.7 N / 1.2 W` foldback, active decel before `SWB-01` drop).

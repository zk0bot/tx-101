# TX-101 Stage-2 `Concept C-Rev2.11` Complete COTS, Belt & G6 Assembly Hardware Kitting Schedule

> **Status:** `SIM_SCREENING_ONLY` · Physical Bench Gates **`G2–G15 OPEN`** · `stage2_full_metal_ready = false` · **Zero purchases, zero supplier outreach, and zero fabricated distributor quotes.**
> **Auto-Generated & Cross-Checked Against:** [`docs/concept_c_rev211_part_schedule.json`](concept_c_rev211_part_schedule.json) (`46/46` modeled COTS/tactile B-Rep solids = **`5511.68 g`**, zero silent omissions), live [`cad/tx101_concept_c_rev2_dome_study.py`](../cad/tx101_concept_c_rev2_dome_study.py) belt geometry, and [`docs/concept_c_rev26_g6_detail_pack.md`](concept_c_rev26_g6_detail_pack.md) §1 & §3 (`99` fasteners + `24` dowels/miniature bearings/E-clips/seals = **`123` unmodeled hardware pcs per arm**, `182` pcs with bench spares).

---

## 1. Live-CAD Gates PowerGrip GT3 Belt Verification (ISO 13050 `±0.50 mm` Mountability)

| Belt Solid | Pulleys | Center Dist (`mm`) | Open Pitch (`mm`) | Recommended Stock GT3 | Nominal Take-Up (`mm`) | ISO 13050 `-0.50 mm` Min Slack | Short-Belt Mountable | Engineering Note |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| `turret.j2_base_belt` | `20T -> 72T` | `134.134` | `410.877` | **`414-3MGT-09`** | `+3.123` | `+2.623 mm` | **PASS** | Preferred over 411-3MGT-09 (+0.12 mm < 0.50 mm ISO 13050 tol); +3.12 mm take-up absorbed by +-3.0 mm turret-deck eccentric idler |
| `turret.j3_base_belt` | `20T -> 40T` | `134.134` | `358.949` | **`360-3MGT-09`** | `+1.051` | `+0.551 mm` | **PASS** | Clears ISO 13050 -0.50 mm short-belt extreme (+0.55 mm min slack); 363-3MGT-09 (+4.05 mm) optional alternate |
| `upper.j3_upper_belt` | `24T -> 44T` | `161.300` | `425.166` | **`426-3MGT-15`** | `+0.834` | `+0.334 mm` | **PASS** | Primary stock Gates GT3; exact b_bot=-pi/2-phi_bot Ø18.0 mm backside roller absorbs ISO 13050 +-0.50 mm belt (4.569 mm) + +-0.05 mm CD (5.641 mm combined WC) -> 5.80 mm G6 M5 slot travel (z_i=18.60..24.40 mm) + mandatory z_stad=18.60..24.80 mm guard |

---

## 2. Modeled COTS & Tactile-Pad B-Rep Rollup (`46/46` Solids — Zero Silent Omissions)

| Procurement Bucket | Modeled Solids | Exact OCCT Mass (`g`) |
| :--- | :---: | :---: |
| **A. Motors, Gearboxes & Brakes** | `10` | `4233.10` |
| **B. Encoders, Thermal Fan & Tactile Pads** | `7` | `50.30` |
| **C. Belts, Timing Pulleys, Gears, Axles & Idlers** | `26` | `1094.50` |
| **D. Modeled Structural Bearings** | `3` | `133.78` |
| **TOTAL MODELED COTS + TACTILE SOLIDS** | **`46`** | **`5511.68`** |

### Complete `46/46` Modeled COTS Part-by-Part Specification

| Part (`subassembly.part`) | Bucket | Exact Mass (`g`) | `C-Rev2.11` Delta | Mechanical / Electrical Specification | COO / Physical Bench Gate (`G2–G15 OPEN`) |
| :--- | :--- | :---: | :---: | :--- | :--- |
| `base.brg_lower` | `D` | `56.52` | `UNCHANGED` | 6810-2RS thin-section deep-groove ball bearing (Ø50×Ø65×7.0 mm, lower turret spindle) | Housing Ø65 H7 / spindle Ø50 js6 (24 mm axial spacing) |
| `base.brg_upper` | `D` | `56.52` | `UNCHANGED` | 6810-2RS thin-section deep-groove ball bearing (Ø50×Ø65×7.0 mm, upper turret spindle) | Housing Ø65 H7 / spindle Ø50 js6 (24 mm axial spacing) |
| `base.j1_motor` | `A` | `277.25` | `UNCHANGED` | AMETEK Pittman GM8724 brushed DC gearmotor (24 V, Ø30.5×83.4 mm) | USMCA PA/MX — written factory COO verification OPEN |
| `base.j1_bevel_in` | `C` | `6.83` | `UNCHANGED` | Steel 45-deg conjugate miter bevel gear (Ø19.6 mm heel, J1 input) | COTS stock steel miter pair (G6 shaft keying) |
| `base.j1_bevel_out` | `C` | `6.83` | `UNCHANGED` | Steel 45-deg conjugate miter bevel gear (Ø19.6 mm heel, J1 vertical pinion shaft) | COTS stock steel miter pair (G6 shaft keying) |
| `base.j1_vert_shaft` | `C` | `4.24` | `UNCHANGED` | Precision ground Ø9 mm alloy steel vertical intermediate shaft (8.5 mm exposed + tower journal) | G6 bushing/bearing journal fit in j1_vert_brg_tower |
| `base.j1_spur_18t` | `C` | `30.77` | `UNCHANGED` | Steel m=1.5 18T spur pinion (Ø27.0 mm pitch, 7.0 mm face) | COTS stock m=1.5 steel spur (C=63.0 mm w/ 66T) |
| `turret.j1_spur_66t` | `C` | `310.80` | `UNCHANGED` | Steel m=1.5 66T spur bull gear (Ø99.0 mm pitch, 7.0 mm face, 3.67:1 J1 stage) | COTS stock m=1.5 steel spur bored/bolted to spindle |
| `turret.j2_enc` | `B` | `7.40` | `UNCHANGED` | Same Sky AMT212D-V capacitive modular encoder (motor rear shaft, RS-485) | SKU / COO verification OPEN |
| `turret.j2_brake` | `A` | `167.12` | `UNCHANGED` | Ogura / Thomson SWB-01 24 V spring-set rear holding brake (Ø37.0×27.5 mm, 12 V PWM hold) | SKU / COO & 24 V battery-backed manual release (ISO 10218-1) OPEN |
| `turret.j2_motor` | `A` | `980.15` | `UNCHANGED` | AMETEK Pittman 14203 brushed DC motor (24 V, Ø54.0×94.1 mm, custom >=32 mm rear shaft) | USMCA PA/MX — custom rear-shaft drawing & COO OPEN |
| `turret.j2_gb` | `A` | `677.02` | `UNCHANGED` | PLG52 planetary gearbox mated to Pittman 14203 (Ø52.0×65.5 mm) | Paired USMCA factory assembly — COO & backlash spec OPEN |
| `turret.j2_pinion` | `C` | `29.24` | `UNCHANGED` | Steel GT3-3M 20T flanged motor pinion (for 9 mm belt, Ø19.10 mm pitch) | Keyed / D-shaft fit to PLG52 output shaft (G6 detail) |
| `turret.j3_enc` | `B` | `7.40` | `UNCHANGED` | Same Sky AMT212D-V capacitive modular encoder (motor rear shaft, RS-485) | SKU / COO verification OPEN |
| `turret.j3_brake` | `A` | `167.12` | `UNCHANGED` | Ogura / Thomson SWB-01 24 V spring-set rear holding brake (Ø37.0×27.5 mm, 12 V PWM hold) | SKU / COO & 24 V battery-backed manual release (ISO 10218-1) OPEN |
| `turret.j3_motor` | `A` | `980.15` | `UNCHANGED` | AMETEK Pittman 14203 brushed DC motor (24 V, Ø54.0×94.1 mm, custom >=32 mm rear shaft) | USMCA PA/MX — custom rear-shaft drawing & COO OPEN |
| `turret.j3_gb` | `A` | `677.02` | `UNCHANGED` | PLG52 planetary gearbox mated to Pittman 14203 (Ø52.0×65.5 mm) | Paired USMCA factory assembly — COO & backlash spec OPEN |
| `turret.j3_pinion` | `C` | `29.24` | `UNCHANGED` | Steel GT3-3M 20T flanged motor pinion (for 9 mm belt, Ø19.10 mm pitch) | Keyed / D-shaft fit to PLG52 output shaft (G6 detail) |
| `turret.cooling_fan` | `B` | `18.40` | `UNCHANGED` | 40×40×10 mm 24 V DC axial dome cooling fan (40×20 mm high-SP fallback if G5 >30 C amb hot spot) | G5 dome thermal soak at 34.3 W I^2R screening load OPEN |
| `turret.j2_axle` | `C` | `214.85` | `UNCHANGED` | Precision ground Ø12×242 mm hardened alloy steel main shoulder axle | js6 bearing/cheek fit + AMT212D-V output-encoder stub |
| `turret.j2_out_enc` | `B` | `7.08` | `UNCHANGED` | Same Sky AMT212D-V output-side encoder on J2 axle (coaxial 2.5 deg slip observer) | Dual-channel SLS/STO slip-observer bench check (G4/G9 OPEN) |
| `turret.j2_base_belt` | `C` | `12.19` | `UNCHANGED` | Gates PowerGrip GT3 414-3MGT-09 (138T, 9 mm wide, +3.12 mm take-up over 410.88 mm open pitch) | G2/G3 dynamic tooth-jump & E-stop slam test OPEN |
| `turret.j3_base_belt` | `C` | `10.78` | `UNCHANGED` | Gates PowerGrip GT3 360-3MGT-09 (120T, 9 mm wide, +1.05 mm take-up over 358.95 mm open pitch) | G2/G3 dynamic tooth-jump & E-stop slam test OPEN |
| `turret.j2_idler` | `C` | `24.08` | `UNCHANGED` | Turret-deck eccentric backside belt idler assembly (Ø13.0×9.0 mm roller + stanchion) | ±3.0 mm eccentric tensioner slot on turret_deck (G6 detail) |
| `turret.j3_base_idler` | `C` | `25.42` | `UNCHANGED` | Turret-deck eccentric backside belt idler assembly (Ø13.0×9.0 mm roller + stanchion) | ±3.0 mm eccentric tensioner slot on turret_deck (G6 detail) |
| `upper.j2_pulley_72t` | `C` | `126.10` | `UNCHANGED` | 6061-T6 GT3-3M 72T flanged timing pulley (for 9 mm belt, Ø68.76 mm pitch) | Pinned/bolted to u_spine_pos hub (G6 detail) |
| `upper.j3_in_40t` | `C` | `35.99` | `UNCHANGED` | 6061-T6 GT3-3M 40T flanged timing pulley (for 9 mm belt, Ø38.20 mm pitch) | Coaxial input on j3_coax_sleeve (G6 detail) |
| `upper.j3_coax_24t` | `C` | `13.39` | `UNCHANGED` | 6061-T6 GT3-3M 24T flanged timing pulley (for 15 mm belt, Ø22.92 mm pitch) | Coaxial output on j3_coax_sleeve (G6 detail) |
| `upper.j3_coax_brg_6804` | `D` | `20.74` | `UNCHANGED` | 6804-2RS deep-groove ball bearing (Ø20×Ø32×7.0 mm, coaxial J3 elbow hub) | Centered in 7.2 mm u_spine_neg boss (Ø32 H7 / Ø20 js6) |
| `upper.j3_upper_belt` | `C` | `21.28` | `MODIFIED` | Gates PowerGrip GT3 426-3MGT-15 (142T, 15 mm wide, +0.834 mm take-up over 425.17 mm open pitch) | G2/G3 tooth-jump, E-stop slam & Ø18 mm backside flex fatigue OPEN |
| `upper.j3_elbow_idler` | `C` | `33.55` | `MODIFIED` | C-Rev2.11 Gates-compliant Ø18.0 mm smooth flat backside roller + hardened slotted bracket (5.80 mm G6 M5 slot travel z_i=18.60..24.40 mm under exact b_bot=-pi/2-phi_bot) | Class 10.9 M5 shoulder bolt / straddle pin; TIR <= 0.05 mm (G2/G6 OPEN) |
| `fore.j3_axle` | `C` | `34.53` | `UNCHANGED` | Precision ground Ø10×56 mm hardened alloy steel elbow axle | js6 fit + AMT212D-V output-encoder stub |
| `fore.j3_out_enc` | `B` | `5.50` | `UNCHANGED` | Same Sky AMT212D-V output-side encoder on J3 elbow axle (coaxial 2.5 deg slip observer) | Dual-channel SLS/STO slip-observer bench check (G4/G9 OPEN) |
| `fore.j3_pulley_44t` | `C` | `59.75` | `UNCHANGED` | 6061-T6 GT3-3M 44T flanged timing pulley (for 15 mm belt, Ø42.02 mm pitch) | Pinned/keyed to j3_axle & f_spine (G6 detail) |
| `fore.j4_motor` | `A` | `179.31` | `UNCHANGED` | 24 V compact DC planetary gearmotor (Ø28.0×64.0 mm, >=1.13 N·m hot cont. output) | SKU / COO & unbraked power-loss droop bench check OPEN |
| `fore.j4_bevel_pinion` | `C` | `11.51` | `UNCHANGED` | Steel m=1.0 16T conjugate bevel pinion (33.69 deg pitch half-angle) | COTS stock m=1.0 16T/24T bevel set (1.5:1) |
| `wrist.j4_axle` | `C` | `22.10` | `UNCHANGED` | Precision ground Ø8×56 mm hardened alloy steel wrist pitch axle | js6 fit + keyed j4_bevel_crown seat |
| `wrist.j4_bevel_crown` | `C` | `6.19` | `UNCHANGED` | Steel m=1.0 24T conjugate bevel crown (R_heel=12.00 mm, 1.5:1 J4 stage) | COTS stock m=1.0 16T/24T bevel set (G6 drum clearance >=0.8 mm) |
| `wrist.j5_motor` | `A` | `76.10` | `UNCHANGED` | 24 V compact DC planetary gearmotor (Ø22.0×44.0 mm, >=0.45 N·m hot cont. output) | SKU / COO verification OPEN |
| `wrist.j6_motor` | `A` | `51.86` | `UNCHANGED` | 24 V compact DC planetary gearmotor (Ø20.0×36 mm body / 43.1 mm OAL, 1.2 W foldback = 10.7 N grip) | Lock exact winding R & gear ratio proving 1.2 W sustains 10.7 N (G10 soak OPEN) |
| `wrist.j6_bevel_in` | `C` | `1.22` | `UNCHANGED` | Steel AGMA m=0.6 16T miter bevel input w/ Ø7.6×3.4 mm COTS hub (b/R_e=30.0%) | COTS stock m=0.6 16T/16T miter set (3.57 mm MD room verified) |
| `wrist.j6_input_pinion` | `C` | `7.09` | `UNCHANGED` | Steel multi-piece keyed Ø4 mm shaft w/ m=0.6 16T bevel_out + m=0.8 16T spur pinion | Keyed/pinned stock gears + 0.30 mm inner-race thrust washers + 2× F684ZZ (gear_base & +X-flanged Z=28.0 grip_body_rear, 2.77× static FoS @ 10.7 N/jaw) |
| `wrist.j6_transfer_gear` | `C` | `7.26` | `UNCHANGED` | Steel m=0.8 20T transfer spur gear on Ø4 mm shaft (pre-G6 extend X=63.00..75.70 mm) | Keyed/pinned stock gear + 0.30 mm inner-race thrust washers + F684ZZ (gear_base) & pre-G6 S4B-2 MR74ZZ (grip_body_rear) |
| `wrist.j6_rack_pinion` | `C` | `9.27` | `UNCHANGED` | Steel m=0.8 14T rack-drive spur pinion (x=+0.18 profile shift) on Ø4 mm shaft | Keyed/pinned stock gear + 0.30 mm inner-race thrust washers + F684ZZ (gear_base) & pre-G6 S4B-2 MR74ZZ (grip_body_rear) |
| `wrist.pad_r` | `B` | `2.26` | `UNCHANGED` | Custom G11-FTO strain-gauge tactile finger pad (40.0×13.0×2.35 mm, FR4/G11 + silicone) | G11-FTO strain-gauge production default (LPS28DFW strictly lab-only) |
| `wrist.pad_l` | `B` | `2.26` | `UNCHANGED` | Custom G11-FTO strain-gauge tactile finger pad (40.0×13.0×2.35 mm, FR4/G11 + silicone) | G11-FTO strain-gauge production default (LPS28DFW strictly lab-only) |

---

## 3. Unmodeled `G6` Assembly Hardware Kit — Consolidated Kitting Bins

Total unmodeled assembly hardware per arm: **`99` metric fasteners** + **`24` dowels, miniature bearings, E-clips, TIM pads & seals** = **`123` pcs/arm** (`182` pcs including recommended prototype bench spares).

| Category | Hardware Item | Qty / Arm | Bench Spares | Total Kit Qty | Subassembly Joint Assignments |
| :--- | :--- | :---: | :---: | :---: | :--- |
| Fastener (SHCS / Shoulder) | **M6×20 Class 10.9 SHCS + hardened washer** | `4` | `+2` | **`6`** | base: 4× (4× base_plate clamp ears to rigid bench (mandatory for powered ops)) |
| Fastener (SHCS / Shoulder) | **M5 Class 10.9 precision shoulder bolt (w/ locknut or straddle pin option)** | `1` | `+1` | **`2`** | upper: 1× (C-Rev2.11 Ø18.0 mm smooth flat elbow backside idler axle (32.7 N steady / 121.6 N E-stop nominal 13.34 deg wrap; conservative 20.7 deg upper bounds 50.4 / 187.9 N)) |
| Fastener (SHCS / Shoulder) | **M4×25 Class 12.9 SHCS** | `8` | `+4` | **`12`** | turret: 8× (4× per Pittman 14203 split-clamp cradle/strap (cradle_j2/strap_j2 & cradle_j3/strap_j3)) |
| Fastener (SHCS / Shoulder) | **M4×16 Class 12.9 SHCS + nylon-insert locknut** | `4` | `+2` | **`6`** | turret: 4× (2× eccentric tensioner slot bolts per turret-deck base idler (j2_idler, j3_base_idler)) |
| Fastener (SHCS / Shoulder) | **M4×12 Class 12.9 SHCS** | `18` | `+6` | **`24`** | base: 6× (brg_housing bolted to base_plate); turret: 8× (4× per motor cradle (cradle_j2, cradle_j3) bolted to turret_deck); upper: 4× (u_cross_tie bolted to u_spine_pos/neg (2× per side)) |
| Fastener (SHCS / Shoulder) | **M3×20 Class 12.9 SHCS** | `4` | `+2` | **`6`** | wrist: 4× (grip_body_front bolted to grip_body_rear (Delrin/POM split palm)) |
| Fastener (SHCS / Shoulder) | **M3×16 Stainless SHCS** | `4` | `+2` | **`6`** | turret: 4× (40×40×10 mm dome cooling fan + fan_shroud mounting) |
| Fastener (SHCS / Shoulder) | **M3×10 Class 12.9 SHCS** | `12` | `+6` | **`18`** | fore: 4× (C-Rev2.11 proximal f_cross_tie bolted to f_spine_pos/neg (2× per side)); fore: 4× (j4_thermal_saddle bolted to f_spine_pos/neg); wrist: 4× (j6_gear_base bolted to wrist_flange) |
| Fastener (SHCS / Shoulder) | **M3×8 Stainless SHCS (captive / clamshell / pinch)** | `26` | `+8` | **`34`** | turret: 16× (8× dome-to-deck captive screws + 4× j2_belt_guard clamshell + 4× j3_belt_guard clamshell); upper: 4× (4× split j3_elbow_belt_guard clamshell screws); fore: 6× (4× split j4_bevel_guard clamshell + 2× j4_thermal_saddle pinch-clamp screws) |
| Fastener (SHCS / Shoulder) | **M3×6 Stainless captive screw** | `8` | `+2` | **`10`** | turret: 8× (4× captive screws per radial SWB-01 brake service cover (port_cover_j2, port_cover_j3)) |
| Fastener (SHCS / Shoulder) | **M2.5×8 Class 12.9 SHCS** | `4` | `+2` | **`6`** | wrist: 4× (4× removable j6_bevel_cap retention screws) |
| Fastener (SHCS / Shoulder) | **M2×8 Class 12.9 SHCS** | `6` | `+4` | **`10`** | wrist: 6× (4× interlocking 9.5×4.0 mm Z-lap blade-to-rack screws (2× per jaw) + 2× symmetric ±X j6_motor_endcap ear screws) |
| Dowel, Miniature Bearing & Retention | **Ø3×12 mm hardened alloy steel dowel pin (ISO 2338 m6)** | `6` | `+4` | **`10`** | upper/fore/wrist: 6× (2× u_cross_tie + 2× C-Rev2.11 f_cross_tie + 2× grip_body_rear/front split palm alignment) |
| Dowel, Miniature Bearing & Retention | **F684ZZ flanged miniature ball bearing (Ø4×Ø9×4 mm, Ø9 H7 pocket)** | `6` | `+2` | **`8`** | wrist: 6× (2× dual-end support on each of 3 keyed Ø4 mm J6 gear shafts (frozen CAD 6× F684ZZ; pre-G6 S4B-1 adds 2× Ø11.50×1.25 mm wrist_flange counterbores for 3× j6_gear_base F684ZZ, & S4B-2 uses hybrid 1× +X-flanged F684ZZ at cantilevered Z=28.0 mm [2.77× static FoS] + 2× catalog shielded MR74ZZ [Ø4×Ø7×2.50 mm, 8.04×/4.28× FoS] in grip_body_rear blind stepped Ø6.985 ±0.010×2.50 mm POM press-fit pockets at Z=0.0, 13.6 mm before cutting)) |
| Dowel, Miniature Bearing & Retention | **625-2RS miniature bearing (Ø5×Ø16×5 mm) (for Ø18.0 mm elbow idler sleeve)** | `2` | `+2` | **`4`** | upper: 2× (Dual shielded bearings pressed inside modeled Ø18.0 mm smooth flat elbow backside idler sleeve (upper.j3_elbow_idler, TIR <= 0.05 mm)) |
| Dowel, Miniature Bearing & Retention | **Ø4 mm retaining E-clip (DIN 6799, carbon spring steel)** | `6` | `+6` | **`12`** | wrist: 6× (Frozen CAD 2× axial retention grooves per Ø4 mm J6 gear shaft (pre-G6 S4B-1/S4B-2 supersedes -X counterbore E-clips with 0.30 mm Ø4×Ø5.5 mm inner-race thrust washers between spur gears & bearings; optional E-clip retained on open-air Z=28.0 mm -X stub)) |
| Thermal, Sealing & Cable Protection | **0.5 mm silicone TIM pad (>= 3.0 W/m·K) + high-k thermal grease** | `2` | `+2` | **`4`** | fore/wrist: 2× (1× 0.5 mm pad in j4_thermal_saddle pinch bore + 1× 0.5 mm pad at j6_motor_sleeve 0.40 mm bridge lap (plus thermal grease in 0.15 mm radial j6_motor bore)) |
| Thermal, Sealing & Cable Protection | **Closed-cell silicone foam sealing strip (0.8–1.0 mm thick, adhesive-backed)** | `1` | `+1` | **`2`** | turret: 1× (X=0 dome_pos/neg_x & dome_lid_pos/neg overlapping lap seams + fan_shroud 0.30 mm gasket seat (1 m kit)) |
| Thermal, Sealing & Cable Protection | **Elastomeric split umbilical grommet (Ø20 mm panel bore, Shore 60A EPDM/silicone)** | `1` | `+1` | **`2`** | turret: 1× (dome_lid Ø20 mm top umbilical collar (zero thermal bypass / cable chafe)) |

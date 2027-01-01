# TX-101 Stage-2 `Concept C-Rev2.11` — First-Article Machining & RFQ Tolerance Pack

> **Status:** `SIM_SCREENING_ONLY` · **Physical Bench Gates:** `G2–G15 OPEN` · **`stage2_full_metal_ready = false`** · **Stage-1 Bench Order:** `GO_STAGE1_BENCH_ONLY` *(Founder `HOLD`, zero spend)*
> **Zero-Quote & Zero-Outreach Fence:** **Zero fabricated machine-shop or vendor quotes** (zero currency figures) and **zero supplier outreach executed**. All STEP/STL/DXF deliverables are generated on demand outside git (`0` binary blobs in repo).
> **Live OpenCASCADE Parity:** `99/99` unique solids accounted (`55` custom-fabricated shop RFQ parts + `44` pure COTS = `99/99`; note that the `2` custom `G11-FTO` tactile pads `wrist.pad_l/r` appear both here and in [`docs/concept_c_rev211_hardware_kit.md`](concept_c_rev211_hardware_kit.md)'s `46` modeled COTS+tactile list; max live OCCT bbox drift `0.0000 mm`; `10/10` automated invariants PASS).

---

## 1. RFQ Lot Summary by Fabrication Process (`55` Custom Parts)

| Fabrication Bucket | Part Count | Net Finished Mass (g) | On-Demand CAD Deliverable (Outside Git) |
| :--- | :---: | :---: | :--- |
| **3-Axis CNC 6061-T6** | `32` | `2371.99` | Individual `.step` solids via `cad/export_concept_c_rev2_release_pack.py --variant c_rev211 --with-step` |
| **3-Axis CNC Delrin/POM** | `2` | `84.61` | Individual `.step` solids (`grip_body_rear`, `grip_body_front`) via `--with-step` |
| **Custom G11-FTO Tactile Pad** | `2` | `4.52` | FR4/G11 + foil strain-gauge pad build spec (`G11-FTO` default; `LPS28DFW` strictly lab-only) |
| **Laser-Cut 6061-T6 Plate** | `9` | `2029.92` | `9/9` flat-plate + `4/4` nested gauge DXFs via `cad/tx101_concept_c_rev211_laser_dxfs.py` |
| **PC-ABS Print / Mold** | `10` | `245.87` | Individual `.stl` / `.step` solids via `cad/export_concept_c_rev2_release_pack.py --with-parts` |
| **TOTAL CUSTOM RFQ PARTS** | **`55`** | **`4736.91`** | Plus `44` modeled COTS = **`99/99`** zero silent omissions |

> **High-BTF Cost-Down Flag (`8` Shells = `93.6%` of Naive CNC Billet Waste):** `base.base_shell`, `turret.dome_lid_neg`, `turret.dome_lid_pos`, `turret.dome_neg_x`, `turret.dome_pos_x`, `turret.port_cover_j2`, `turret.port_cover_j3`, `upper.u_spine_neg` — quote as 3-axis CNC for Qty-1 first-article bring-up, then migrate to rolled/spun sheet or laser-plate-with-collar at volume (zero physics change; see [`docs/concept_c_rev211_manufacturing_schedule.md`](concept_c_rev211_manufacturing_schedule.md) §4–§5).

---

## 2. Material Certifications, General Tolerances & Surface Finish Standards

| Material | Mandatory Certification Standard | General Tolerance Class | Default Finish & Masking Rule |
| :--- | :--- | :--- | :--- |
| **6061-T6 Aluminum** | AMS 4027 / ASTM B209 (plate/bar) — USMCA / domestic mill test report (MTR) required | ISO 2768-mK (+/-0.10 mm CNC general; +/-0.13 mm fiber-laser plate profile) | MIL-A-8625 Type II matte anodize on exterior shells/links; raw deburred on internal thermal saddles & flat laser plates; mask all H7/js6 bores |
| **Acetal / Delrin POM** | ASTM D6778 Homopolymer (DuPont Delrin 150 or equivalent; NO copolymer substitution on rack tracks) | ISO 2768-m (+/-0.08 mm general; +/-0.03 mm T-slot guidance; H7 on Ø3 mm dowel bores) | As-machined Ra <= 1.6 um from stress-relieved billet; dry-air or water-miscible coolant only (no stress-cracking solvents) |
| **PC-ABS (FR)** | UL 94 V-0 flame-retardant PC-ABS (SLA/SLS/MJF/FDM prototype; injection mold at volume) | +/-0.20 mm general; verify 0.0000 mm3 clash clearance on j3_elbow_belt_guard +1.6 mm stadium blister | Vapor-smoothed or fine bead-blasted matte charcoal; clean support removal on clamshell split seams |
| **FR4/G11 + Silicone** | NEMA G11/FR4 carrier + foil strain-gauge bridge + Shore-A molded silicone elastomer (LPS28DFW strictly lab-only) | +/-0.10 mm footprint (40.0 x 13.0 x 2.35 mm); dead-weight calibrated per G11 | Bonded zero-delamination elastomer contact face; clean solder-mask strain-gauge relief |

---

## 3. Mandatory First-Article CMM / Inspection Checkpoints (`12` Checks — Feeds Gate `G6`)

| Checkpoint ID | Part(s) | Mandatory First-Article Verification Criterion |
| :---: | :--- | :--- |
| **`CMM-01`** | `base.brg_housing` | CMM-01: Dual Ø65 H7 bore diameter, cylindricity <= 0.015 mm, bore coaxiality <= 0.025 mm, 24.00 +/-0.05 mm bearing center-to-center spacing (17.00 mm inner shoulder spacing between 7.0 mm 6810-2RS seats) |
| **`CMM-02`** | `turret.spindle` | CMM-02: Dual Ø50 js6 journal OD, runout <= 0.015 mm to Ø36.0 mm through-bore |
| **`CMM-03`** | `upper.u_spine_neg` | CMM-03: Ø32 H7 bore size, C = 161.30 +/-0.05 mm center distance, Y = -19.50 mm idler-bracket mating face flatness <= 0.05 mm (mating j3_elbow_idler bracket M5 5.6 mm slot w/ 2.84 mm vertical travel z_i = 15.74..18.58 mm) |
| **`CMM-04`** | `upper.j3_coax_sleeve` | CMM-04: Ø20 js6 OD, wall concentricity <= 0.020 mm across full 76.6 mm length |
| **`CMM-05`** | `wrist.j6_gear_base / wrist.grip_body_rear` | CMM-05: Mated pair 6x Ø9 H7 F684ZZ pockets (3x in j6_gear_base rear wall + 3x opposing in grip_body_rear), shaft center-to-center pitch & coaxiality +/-0.025 mm, 3.60 mm rear wall flatness <= 0.03 mm |
| **`CMM-06`** | `wrist.grip_body_rear` | CMM-06: 3x opposing Ø9 H7 pockets & 2x Ø3 H7 dowel alignment, T-slot channel width +/-0.03 mm, 3.60 mm roof thickness |
| **`CMM-07`** | `wrist.grip_body_front` | CMM-07: ISO 13857 slot height 3.40 +/-0.10 mm, standalone plate thickness 14.25 +/-0.05 mm (>= 14.50 mm assembled distance to 14T pinion), flush split mating flatness <= 0.05 mm |
| **`CMM-08`** | `wrist.j6_motor_sleeve` | CMM-08: Ø20.30 +/-0.05 mm bore, 1.50 mm bulkhead thickness, thermal-bridge lap step flatness <= 0.05 mm |
| **`CMM-09`** | `wrist.rack_r / wrist.rack_l` | CMM-09: m=0.8 pitch error <= 0.025 mm over 49.0 mm span, Z-lap step +/-0.05 mm, 2x Ø2.20 mm clearance bores at X=101.5, 106.0 mm |
| **`CMM-10`** | `wrist.blade_r / wrist.blade_l` | CMM-10: Z-lap fit & 2x M2x0.4 tapped holes to rack_r / rack_l, jaw-neck fillet >= R1.5 mm, pad mounting face parallelism <= 0.05 mm |
| **`CMM-11`** | `upper.u_cross_tie / fore.f_cross_tie` | CMM-11: Spine-to-spine width 38.60 +/-0.05 mm (u_cross_tie) / 47.60 +/-0.05 mm (f_cross_tie) & end perpendicularity <= 0.03 mm |
| **`CMM-12`** | `fore.j4_thermal_saddle` | CMM-12: Ø28.80 mm split TIM-bore concentricity & 47.60 +/-0.05 mm flange parallelism |

---

## 4. Complete `55/55` Custom-Part RFQ Schedule (Live OCCT Stock Envelopes & Callouts)

> **Machinist Drawing-Precedence Note (STEP B-Rep Clearance Offsets):** Exported `.step` solids intentionally carry `0.1–0.2 mm` radial clash-verification clearance offsets (e.g., `turret.spindle` `49.8 mm` vs `Ø50.000 js6`; `base.brg_housing` `Ø65.2 mm` vs `Ø65 H7`; `upper.u_spine_neg` `Ø32.2 mm` vs `Ø32 H7`). Machine **all `H7`/`js6`/TIM bores and journals strictly to the G6 2D drawing callouts below**, never by scaling STEP mesh clearances.

| Part (`sub.part`) | Process | Material | Live Part BBox (mm) | Raw Stock Envelope (mm) | `Ra` (µm) | Critical Fit / Tolerance Callout | Finish & BTF Note |
| :--- | :--- | :--- | :---: | :---: | :---: | :--- | :--- |
| `base.base_plate` | Laser-Cut 6061-T6 Plate | 6061-T6 Aluminum | `272.0×272.0×6.0` | `282.0×282.0×6.0` | `3.2` | Fiber-laser profile +/-0.13 mm; flatness <= 0.30 mm/100 mm; 0.0000% DXF area parity | Raw deburred 6061-T6 plate (tumbled/hand-deburred; Type II anodize optional) |
| `base.base_shell` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `271.0×271.0×46.5` | `277.0×277.0×52.5` | `1.6` | ISO 2768-mK (+/-0.10 mm general CNC) | MIL-A-8625 Type II matte anodize (mask mating dowel/datum faces) **[HIGH-BTF MIGRATION]** |
| `base.brg_housing` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `76.0×76.0×37.0` | `82.0×82.0×43.0` | `0.8` | Dual 6810-2RS housing bores Ø65.000 +0.030/-0.000 mm (H7); coaxiality <= 0.025 mm | Raw / masked on Ø65 H7 bores; Type II clear anodize optional exterior |
| `base.j1_cradle` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `54.0×28.0×7.0` | `60.0×34.0×13.0` | `1.6` | ISO 2768-mK (+/-0.10 mm); single-piece 54.0 mm-long half-saddle Ø30.5 mm nominal motor cradle bore (GM8724; Ø30.9 mm STEP clearance bore; passive thermal conduction into base_plate) | Raw deburred 6061-T6 (un-anodized half-saddle for J1 GM8724 motor conduction) |
| `base.j1_vert_brg_tower` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `29.5×20.0×36.4` | `35.5×26.0×42.4` | `1.6` | ISO 2768-mK (+/-0.10 mm); vertical bearing/bushing journal bore concentric to Ø9.0 mm steel j1_vert_shaft | Raw deburred 6061-T6 (or Type II clear anodize masking shaft bore) |
| `turret.spindle` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `49.8×49.8×45.8` | `55.8×55.8×51.8` | `0.8` | Dual 6810-2RS journals Ø50.000 +/-0.008 mm (js6); Ø36.0 mm hollow umbilical bore w/ R>=1.0 mm deburred entry | Raw precision-ground/turned Ø50 js6 journals (mask if anodized) |
| `turret.turret_deck` | Laser-Cut 6061-T6 Plate | 6061-T6 Aluminum | `268.0×268.0×5.0` | `278.0×278.0×5.0` | `3.2` | Fiber-laser profile +/-0.13 mm; flatness <= 0.30 mm/100 mm; 0.0000% DXF area parity | Raw deburred 6061-T6 plate (tumbled/hand-deburred; Type II anodize optional) |
| `turret.dome_pos_x` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `133.6×268.0×61.8` | `139.6×274.0×67.8` | `1.6` | ISO 2768-mK (+/-0.10 mm general CNC) | MIL-A-8625 Type II matte anodize (mask mating dowel/datum faces) **[HIGH-BTF MIGRATION]** |
| `turret.dome_neg_x` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `133.6×268.0×61.8` | `139.6×274.0×67.8` | `1.6` | ISO 2768-mK (+/-0.10 mm general CNC) | MIL-A-8625 Type II matte anodize (mask mating dowel/datum faces) **[HIGH-BTF MIGRATION]** |
| `turret.port_cover_j2` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `20.2×24.3×24.0` | `26.2×30.3×30.0` | `1.6` | ISO 2768-mK (+/-0.10 mm general CNC) | MIL-A-8625 Type II matte anodize (mask mating dowel/datum faces) **[HIGH-BTF MIGRATION]** |
| `turret.port_cover_j3` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `20.2×24.3×24.0` | `26.2×30.3×30.0` | `1.6` | ISO 2768-mK (+/-0.10 mm general CNC) | MIL-A-8625 Type II matte anodize (mask mating dowel/datum faces) **[HIGH-BTF MIGRATION]** |
| `turret.dome_lid_pos` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `129.6×260.0×9.8` | `135.6×266.0×15.8` | `1.6` | ISO 2768-mK (+/-0.10 mm general CNC) | MIL-A-8625 Type II matte anodize (mask mating dowel/datum faces) **[HIGH-BTF MIGRATION]** |
| `turret.dome_lid_neg` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `129.6×260.0×9.8` | `135.6×266.0×15.8` | `1.6` | ISO 2768-mK (+/-0.10 mm general CNC) | MIL-A-8625 Type II matte anodize (mask mating dowel/datum faces) **[HIGH-BTF MIGRATION]** |
| `turret.cradle_j2` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `72.0×26.0×30.6` | `78.0×32.0×36.6` | `1.6` | ISO 2768-mK (+/-0.10 mm); split motor-clamp bore +0.10/-0.00 mm | Raw deburred 6061-T6 (un-anodized bore for motor thermal conduction) |
| `turret.strap_j2` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `72.0×26.0×29.3` | `78.0×32.0×35.3` | `1.6` | ISO 2768-mK (+/-0.10 mm); split motor-clamp bore +0.10/-0.00 mm | Raw deburred 6061-T6 (un-anodized bore for motor thermal conduction) |
| `turret.cradle_j3` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `72.0×26.0×30.6` | `78.0×32.0×36.6` | `1.6` | ISO 2768-mK (+/-0.10 mm); split motor-clamp bore +0.10/-0.00 mm | Raw deburred 6061-T6 (un-anodized bore for motor thermal conduction) |
| `turret.strap_j3` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `72.0×26.0×29.3` | `78.0×32.0×35.3` | `1.6` | ISO 2768-mK (+/-0.10 mm); split motor-clamp bore +0.10/-0.00 mm | Raw deburred 6061-T6 (un-anodized bore for motor thermal conduction) |
| `turret.j2_outboard_stanchion` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `20.0×5.0×40.8` | `26.0×11.0×46.8` | `1.6` | ISO 2768-mK (+/-0.10 mm general CNC) | MIL-A-8625 Type II matte anodize (mask mating dowel/datum faces) |
| `turret.j3_outboard_stanchion` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `20.0×5.0×40.8` | `26.0×11.0×46.8` | `1.6` | ISO 2768-mK (+/-0.10 mm general CNC) | MIL-A-8625 Type II matte anodize (mask mating dowel/datum faces) |
| `turret.fan_shroud` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `16.4×46.0×51.2` | `22.4×52.0×57.2` | `1.6` | ISO 2768-mK (+/-0.10 mm); rectangular 40x40x10 mm axial fan mounting pocket + 0.30 mm gasket seat to dome_neg_x | Type II matte anodize exterior (or raw deburred internal plenum shroud) |
| `turret.cheek_pos` | Laser-Cut 6061-T6 Plate | 6061-T6 Aluminum | `44.0×6.0×176.8` | `186.8×54.0×6.0` | `3.2` | Fiber-laser profile +/-0.13 mm; flatness <= 0.30 mm/100 mm; 0.0000% DXF area parity | Raw deburred 6061-T6 plate (tumbled/hand-deburred; Type II anodize optional) |
| `turret.cheek_neg` | Laser-Cut 6061-T6 Plate | 6061-T6 Aluminum | `44.0×6.0×176.8` | `186.8×54.0×6.0` | `3.2` | Fiber-laser profile +/-0.13 mm; flatness <= 0.30 mm/100 mm; 0.0000% DXF area parity | Raw deburred 6061-T6 plate (tumbled/hand-deburred; Type II anodize optional) |
| `turret.j2_belt_guard` | PC-ABS Print / Mold | PC-ABS (FR) | `104.4×23.4×130.4` | `104.4×23.4×130.4` | `3.2` | +/-0.20 mm general; confirm zero rub on guard/clamshell split seams | UL 94 V-0 PC-ABS matte charcoal; clean support removal |
| `turret.j3_belt_guard` | PC-ABS Print / Mold | PC-ABS (FR) | `89.1×23.4×115.4` | `89.1×23.4×115.4` | `3.2` | +/-0.20 mm general; confirm zero rub on guard/clamshell split seams | UL 94 V-0 PC-ABS matte charcoal; clean support removal |
| `upper.j2_hub_sleeve` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `24.0×70.1×24.0` | `30.0×76.1×30.0` | `1.6` | ISO 2768-mK (+/-0.10 mm general CNC) | MIL-A-8625 Type II matte anodize (mask mating dowel/datum faces) |
| `upper.j3_coax_sleeve` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `20.0×76.6×20.0` | `26.0×82.6×26.0` | `0.8` | 6804-2RS inner bearing journal Ø20.000 +/-0.0065 mm (js6); concentricity <= 0.020 mm | Raw precision-turned Ø20 js6 journal |
| `upper.u_spine_pos` | Laser-Cut 6061-T6 Plate | 6061-T6 Aluminum | `190.3×3.5×30.0` | `200.3×40.0×3.5` | `3.2` | Fiber-laser profile +/-0.13 mm; flatness <= 0.30 mm/100 mm; 0.0000% DXF area parity | Raw deburred 6061-T6 plate (tumbled/hand-deburred; Type II anodize optional) |
| `upper.u_spine_neg` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `194.3×7.2×38.0` | `200.3×13.2×44.0` | `0.8` | 6804-2RS coaxial elbow bore Ø32.000 +0.025/-0.000 mm (H7) in 7.2 mm boss; C = 161.30 +/-0.05 mm; inboard idler-bracket mating face Y = -19.50 mm (mates hardened steel j3_elbow_idler bracket w/ M5 Ø5.0 mm / 5.6 mm slot across 2.84 mm vertical travel z_i = 15.74..18.58 mm) | Type II matte anodize exterior; mask Ø32 H7 bearing bore & Y = -19.50 mm idler-bracket face **[HIGH-BTF MIGRATION]** |
| `upper.u_cross_tie` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `16.0×38.6×10.0` | `22.0×44.6×16.0` | `1.6` | 2x Ø3.000 H7 dowel holes + 4x M4 tapped ends; 38.60 +/-0.05 mm spine-to-spine width | Raw deburred 6061-T6 (or Type II clear anodize masking Ø3 H7) |
| `upper.j3_elbow_belt_guard` | PC-ABS Print / Mold | PC-ABS (FR) | `204.9×21.6×56.7` | `204.9×21.6×56.7` | `3.2` | +/-0.20 mm general; confirm zero rub on guard/clamshell split seams | UL 94 V-0 PC-ABS matte charcoal; clean support removal |
| `upper.u_shell_hi` | PC-ABS Print / Mold | PC-ABS (FR) | `74.5×68.4×33.8` | `74.5×68.4×33.8` | `3.2` | +/-0.20 mm general; confirm zero rub on guard/clamshell split seams | UL 94 V-0 PC-ABS matte charcoal; clean support removal |
| `upper.u_shell_lo` | PC-ABS Print / Mold | PC-ABS (FR) | `74.5×68.4×33.8` | `74.5×68.4×33.8` | `3.2` | +/-0.20 mm general; confirm zero rub on guard/clamshell split seams | UL 94 V-0 PC-ABS matte charcoal; clean support removal |
| `fore.f_spine_pos` | Laser-Cut 6061-T6 Plate | 6061-T6 Aluminum | `206.5×3.5×26.0` | `216.5×36.0×3.5` | `3.2` | Fiber-laser profile +/-0.13 mm; flatness <= 0.30 mm/100 mm; 0.0000% DXF area parity | Raw deburred 6061-T6 plate (tumbled/hand-deburred; Type II anodize optional) |
| `fore.f_spine_neg` | Laser-Cut 6061-T6 Plate | 6061-T6 Aluminum | `206.5×3.5×26.0` | `216.5×36.0×3.5` | `3.2` | Fiber-laser profile +/-0.13 mm; flatness <= 0.30 mm/100 mm; 0.0000% DXF area parity | Raw deburred 6061-T6 plate (tumbled/hand-deburred; Type II anodize optional) |
| `fore.j4_thermal_saddle` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `48.0×47.6×32.0` | `54.0×53.6×38.0` | `1.6` | Split pinch bore Ø28.80 +0.10/-0.00 mm (allows ~20% compression of 0.5 mm TIM pad on Ø28.0 mm j4_motor; confirm final bore to selected TIM datasheet at G6 drawing release); 47.60 +/-0.05 mm spine mounting span | Raw un-anodized 6061-T6 (maximum thermal conduction to f_spine_pos/neg) |
| `fore.j4_bevel_guard` | PC-ABS Print / Mold | PC-ABS (FR) | `42.8×47.6×28.6` | `42.8×47.6×28.6` | `3.2` | +/-0.20 mm general; confirm zero rub on guard/clamshell split seams | UL 94 V-0 PC-ABS matte charcoal; clean support removal |
| `fore.f_shell_hi` | PC-ABS Print / Mold | PC-ABS (FR) | `98.5×66.0×32.6` | `98.5×66.0×32.6` | `3.2` | +/-0.20 mm general; confirm zero rub on guard/clamshell split seams | UL 94 V-0 PC-ABS matte charcoal; clean support removal |
| `fore.f_shell_lo` | PC-ABS Print / Mold | PC-ABS (FR) | `98.5×66.0×32.6` | `98.5×66.0×32.6` | `3.2` | +/-0.20 mm general; confirm zero rub on guard/clamshell split seams | UL 94 V-0 PC-ABS matte charcoal; clean support removal |
| `fore.f_cross_tie` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `16.0×47.6×10.0` | `22.0×53.6×16.0` | `1.6` | 2x Ø3.000 H7 dowel holes + 4x M3 tapped ends; 47.60 +/-0.05 mm spine-to-spine width (C-Rev2.11 NEW part) | Raw deburred 6061-T6 (or Type II clear anodize masking Ø3 H7) |
| `wrist.j4_yoke_pos` | Laser-Cut 6061-T6 Plate | 6061-T6 Aluminum | `21.3×8.0×14.0` | `31.3×24.0×8.0` | `3.2` | Fiber-laser profile +/-0.13 mm; flatness <= 0.30 mm/100 mm; 0.0000% DXF area parity | Raw deburred 6061-T6 plate (tumbled/hand-deburred; Type II anodize optional) |
| `wrist.j4_yoke_neg` | Laser-Cut 6061-T6 Plate | 6061-T6 Aluminum | `21.3×8.0×14.0` | `31.3×24.0×8.0` | `3.2` | Fiber-laser profile +/-0.13 mm; flatness <= 0.30 mm/100 mm; 0.0000% DXF area parity | Raw deburred 6061-T6 plate (tumbled/hand-deburred; Type II anodize optional) |
| `wrist.wrist_collar` | PC-ABS Print / Mold | PC-ABS (FR) | `44.5×39.0×39.0` | `44.5×39.0×39.0` | `3.2` | +/-0.20 mm general; confirm zero rub on guard/clamshell split seams | UL 94 V-0 PC-ABS matte charcoal; clean support removal |
| `wrist.wrist_flange` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `4.4×38.0×38.0` | `10.4×44.0×44.0` | `1.6` | ISO 2768-mK (+/-0.10 mm general CNC) | MIL-A-8625 Type II matte anodize (mask mating dowel/datum faces) |
| `wrist.j6_gear_base` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `8.9×26.8×50.4` | `14.9×32.8×56.4` | `0.8` | 3x rear-wall F684ZZ bearing pockets Ø9.000 +0.015/-0.000 mm (H7) at Z = 0.0, 13.6, 28.0 mm (mates 3x opposing pockets in wrist.grip_body_rear = 6x total; note 4.0 mm F684ZZ depth vs 3.60 mm rear wall); 16T->20T->14T gear center true position +/-0.025 mm | Raw 6061-T6 (preserves H7 pockets & direct thermal-bridge pad to j6_motor_sleeve) |
| `wrist.grip_body_rear` | 3-Axis CNC Delrin/POM | Acetal / Delrin POM | `10.6×90.0×55.4` | `16.6×96.0×61.4` | `1.6` | 3x opposing F684ZZ bearing pockets Ø9.000 +0.015/-0.000 mm (H7) at Z = 0.0, 13.6, 28.0 mm; 2x Ø3.000 +0.010/-0.000 mm (H7) ISO 2338 dowel holes; T-slot rack track axial clearance 0.20-0.25 mm; built-in 0.60/69.60 mm end stops | As-machined DuPont Delrin 150 homopolymer (stress-relieved, zero coolant crazing) |
| `wrist.grip_body_front` | 3-Axis CNC Delrin/POM | Acetal / Delrin POM | `14.2×90.0×32.0` | `20.2×96.0×38.0` | `1.6` | 2x Ø3.000 +0.010/-0.000 mm (H7) ISO 2338 dowel holes; 3.40 +/-0.10 mm ISO 13857 front slots; standalone thickness 14.25 +/-0.05 mm (>= 14.50 mm assembled distance from X=98.00 front face to 14T pinion incl. 0.25 mm axial gap) | As-machined DuPont Delrin 150 homopolymer (stress-relieved, flush split at X=83.55/83.75 mm) |
| `wrist.j6_motor_sleeve` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `41.3×37.6×23.7` | `47.3×43.6×29.7` | `1.6` | Ø20.30 +/-0.05 mm motor thermal-grease bore (0.15 mm radial gap on Ø20.0 mm motor); 1.70 mm wall + 1.50 mm bulkhead; symmetric +/-X M2 bolt ears | MIL-A-8625 Type III Hard Anodize (25-50 um) exterior; mask 0.40 mm thermal-bridge contact pad to j6_gear_base |
| `wrist.j6_motor_endcap` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `34.0×1.6×23.7` | `40.0×7.6×29.7` | `1.6` | ISO 2768-mK (+/-0.10 mm general CNC) | MIL-A-8625 Type II matte anodize (mask mating dowel/datum faces) |
| `wrist.j6_bevel_cap` | PC-ABS Print / Mold | PC-ABS (FR) | `21.2×18.9×21.2` | `21.2×18.9×21.2` | `3.2` | +/-0.20 mm general; confirm zero rub on guard/clamshell split seams | UL 94 V-0 PC-ABS matte charcoal; clean support removal |
| `wrist.rack_r` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `31.0×49.0×6.2` | `37.0×55.0×12.2` | `1.6` | m=0.8 spur rack tooth pitch +/-0.025 mm; 9.5x4.0 mm Z-lap +/-0.05 mm w/ 2x Ø2.20 mm M2 clearance holes at X=101.5, 106.0 mm | Type III Hard Anodize (low-friction wear surface) or raw w/ PTFE dry film |
| `wrist.rack_l` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `31.0×49.0×6.2` | `37.0×55.0×12.2` | `1.6` | m=0.8 spur rack tooth pitch +/-0.025 mm; 9.5x4.0 mm Z-lap +/-0.05 mm w/ 2x Ø2.20 mm M2 clearance holes at X=101.5, 106.0 mm | Type III Hard Anodize (low-friction wear surface) or raw w/ PTFE dry film |
| `wrist.blade_r` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `53.3×4.0×17.6` | `59.3×10.0×23.6` | `1.6` | 4.0x14.0 mm jaw blade; 9.5x4.0 mm interlocking Z-lap +/-0.05 mm w/ 2x M2x0.4 tapped holes (Ø1.60 mm pilot) at X=101.5, 106.0 mm; X=108.7 mm shear shoulder; >= R1.5 mm jaw-neck fillets | Type II matte dark anodize (deburred edges) |
| `wrist.blade_l` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `53.3×4.0×17.6` | `59.3×10.0×23.6` | `1.6` | 4.0x14.0 mm jaw blade; 9.5x4.0 mm interlocking Z-lap +/-0.05 mm w/ 2x M2x0.4 tapped holes (Ø1.60 mm pilot) at X=101.5, 106.0 mm; X=108.7 mm shear shoulder; >= R1.5 mm jaw-neck fillets | Type II matte dark anodize (deburred edges) |
| `wrist.pad_r` | Custom G11-FTO Tactile Pad | FR4/G11 + Silicone | `40.0×2.4×13.0` | `40.0×2.4×13.0` | `3.2` | +/-0.10 mm (40.0 x 13.0 x 2.35 mm); G11-FTO strain-gauge default (LPS28DFW lab-only) | Zero-delamination molded Shore-A silicone pad on FR4/G11 carrier |
| `wrist.pad_l` | Custom G11-FTO Tactile Pad | FR4/G11 + Silicone | `40.0×2.4×13.0` | `40.0×2.4×13.0` | `3.2` | +/-0.10 mm (40.0 x 13.0 x 2.35 mm); G11-FTO strain-gauge default (LPS28DFW lab-only) | Zero-delamination molded Shore-A silicone pad on FR4/G11 carrier |

---

## 5. Related Stage-2 Artifacts

- Single-hub release index: [`docs/concept_c_rev211_release_index.md`](concept_c_rev211_release_index.md)
- `99/99`-part manufacturing schedule & CNC BTF audit: [`docs/concept_c_rev211_manufacturing_schedule.md`](concept_c_rev211_manufacturing_schedule.md)
- `G6` detail-drawing & bench-protocol pack: [`docs/concept_c_rev26_g6_detail_pack.md`](concept_c_rev26_g6_detail_pack.md)
- Physical bench acceptance test cards (`G2–G15`): [`docs/concept_c_rev211_bench_test_cards.md`](concept_c_rev211_bench_test_cards.md)
- Complete COTS & `19`-bin `G6` hardware kitting pack: [`docs/concept_c_rev211_hardware_kit.md`](concept_c_rev211_hardware_kit.md)

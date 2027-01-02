# TX-101 Stage-2 `Concept C-Rev2.11` Step-by-Step `G6` Bench Assembly & Tensioning Runbook

> **Status:** `SIM_SCREENING_ONLY` · Physical Bench Gates **`G2–G15 OPEN`** · `stage2_full_metal_ready = false` · `physical_bench_signoff_complete = false`
> **Applies To:** Stage-2 `Concept C-Rev2.11` (`L1 = 161.3 mm`, `L2 = 182.0 mm`, `R = 473.8 mm`, `99/99` OpenCASCADE solids = `10.2440 kg`, `39,825/39,825 = 0.0000 mm³`).
> **Companion Contracts:** [`docs/concept_c_rev211_manufacturing_schedule.md`](concept_c_rev211_manufacturing_schedule.md) (`99/99` parts & `34/34` CNC BTF), [`docs/concept_c_rev211_hardware_kit.md`](concept_c_rev211_hardware_kit.md) (`46/46` COTS + `3/3` ISO 13050 belts + `19` `G6` kitting bins = `123` pcs/arm), [`docs/concept_c_rev26_g6_detail_pack.md`](concept_c_rev26_g6_detail_pack.md) (`H7/js6` bearing fits), [`docs/concept_c_rev211_commissioning_contract.md`](concept_c_rev211_commissioning_contract.md) (`10/10` firmware safety invariants & `G2–G15` gates), [`docs/concept_c_rev211_harness_and_umbilical_spec.md`](concept_c_rev211_harness_and_umbilical_spec.md) (`Ø36 / Ø20 mm` umbilical fill & RS-485 bus audit), [`docs/concept_c_rev211_maintenance_and_spares.md`](concept_c_rev211_maintenance_and_spares.md) (field maintenance & spares), and offline browser tools [`tools/rev211-bom-explorer/index.html`](../tools/rev211-bom-explorer/index.html) & [`tools/rev211-coax-inspector/index.html`](../tools/rev211-coax-inspector/index.html).

---

## Pre-Assembly Bench Prep & Incoming Inspection Gate

1. **Zero-Power Bench Rule:** Do **not** connect `24 V` power or release `SWB-01` brakes until Stages 1–5 are mechanically torqued, hand-cycled across full ROM with zero binding, and the base is bolted down with **`4× M6×20` Class 10.9 bench clamp bolts** (`r_clear >= 145 mm` open-tabletop keep-out zone around the `Ø272 mm` saucer).
2. **Incoming Fit Verification (`G6`):** Check all precision bores/journals with pin gauges or bore micrometers before press-fitting:
   - `brg_housing` (`Ø65 H7`) & `spindle` (`Ø50 js6`) for dual `6810-2RS` (`Ø50×Ø65×7.0 mm`).
   - `u_spine_neg` `7.2 mm` boss (`Ø32 H7`) & `j3_coax_sleeve` (`Ø20 js6`) for `6804-2RS` (`Ø20×Ø32×7.0 mm`).
   - `j6_gear_base` pockets (`Ø9 H7`) for `6× F684ZZ` (`Ø4×Ø9×4 mm`).
   - `j3_elbow_idler` smooth flat roller sleeve (`Ø18.0 mm` OD, `TIR <= 0.05 mm`) for dual `625-2RS` (`Ø5×Ø16×5 mm`).
3. **Kitting Verification:** Lay out all **`19` hardware bins (`123` unmodeled pcs/arm, `182` w/ spares)** using [`tools/rev211-bom-explorer/index.html`](../tools/rev211-bom-explorer/index.html) Tab 4 and verify all **`9/9` flat-plate 6061-T6 laser parts** are deburred flat.

---

## Stage 1 — Stationary Base & `J1` Spindle Drive (`12` Modeled Parts)

**Modeled Parts (`12/99`):** `base_plate`, `base_shell`, `brg_housing`, `brg_lower`, `brg_upper`, `j1_motor`, `j1_cradle`, `j1_bevel_in`, `j1_bevel_out`, `j1_vert_shaft`, `j1_vert_brg_tower`, `j1_spur_18t`.

1. **Press Dual Spindle Bearings:** Press `brg_lower` (`6810-2RS`) and `brg_upper` (`6810-2RS`) squarely into `brg_housing` (`24.0 mm` axial spacing) using an outer-race arbor press tool; never press through the balls.
2. **Mount Bearing Housing:** Bolt `brg_housing` to `base_plate` with **`6× M4×12` Class 12.9 SHCS** (star pattern, medium-strength threadlocker).
3. **Install `J1` Miter & Spur Stage (`m=1.5`, `18T → 66T`, `C = 63.0 mm`):**
   - Seat `j1_motor` (`AMETEK Pittman GM8724`) into `j1_cradle` (`Y = -63.0 mm`), fit `j1_bevel_in` on motor shaft, and assemble `j1_bevel_out` + `j1_vert_shaft` + `j1_spur_18t` inside `j1_vert_brg_tower`.
   - Confirm crisp `45°` bevel mesh (`~0.10–0.15 mm` backlash) with zero axial bind before tightening `j1_cradle` and `j1_vert_brg_tower` to `base_plate`.
4. **Fit Outer Base Shell:** Dry-fit `base_shell` over `base_plate` (leave final closure until Stage 2 confirms `j1_spur_18t ↔ j1_spur_66t` mesh at `C = 63.0 mm`).

---

## Stage 2 — Turret Saucer, Twin Pittman Drives & `9 mm` Base Belts (`37` Modeled Parts)

**Modeled Parts (`37/99`):** `spindle`, `j1_spur_66t`, `turret_deck`, `dome_pos_x`, `dome_neg_x`, `port_cover_j2`, `port_cover_j3`, `dome_lid_pos`, `dome_lid_neg`, `j2_enc`, `j2_brake`, `j2_motor`, `j2_gb`, `j2_pinion`, `j3_enc`, `j3_brake`, `j3_motor`, `j3_gb`, `j3_pinion`, `cradle_j2`, `strap_j2`, `cradle_j3`, `strap_j3`, `j2_outboard_stanchion`, `j3_outboard_stanchion`, `cooling_fan`, `fan_shroud`, `cheek_pos`, `cheek_neg`, `j2_axle`, `j2_out_enc`, `j2_base_belt`, `j3_base_belt`, `j2_idler`, `j3_base_idler`, `j2_belt_guard`, `j3_belt_guard`.

1. **Mate Turret Spindle to Base & Finalize `base_shell`:** Attach `j1_spur_66t` to `spindle`, slide `spindle` cleanly through `brg_upper` and `brg_lower` (`Ø50 js6`), and verify smooth `360°` hand rotation with `j1_spur_18t` (`0` tight spots); seat and secure Stage 1's `base_shell` once `J1` spur mesh is verified. Bolt `turret_deck` onto `spindle` keeping the `Ø36 mm` hollow umbilical corridor clear.
2. **Mount Twin `J2/J3` USMCA Drives:**
   - Pre-assemble rear `SWB-01` brakes (`j2_brake`, `j3_brake`) and `AMT212D-V` motor encoders (`j2_enc`, `j3_enc`) onto the `>= 32 mm` rear shafts of `j2_motor`/`j3_motor` (`Pittman 14203`) mated to `j2_gb`/`j3_gb` (`PLG52`).
   - Fit steel `20T` flanged pinions (`j2_pinion`, `j3_pinion`) to `PLG52` output shafts.
   - Bolt `cradle_j2` & `cradle_j3` to `turret_deck` with **`8× M4×12` SHCS** (`4×` per cradle), clamp `strap_j2` & `strap_j3` over the `Ø54.0 mm` housings with **`8× M4×25` SHCS** (`4×` per strap; confirm `0.4 mm` pinch gap), and bolt `j2_outboard_stanchion` & `j3_outboard_stanchion`.
3. **Install Shoulder Cheeks, Cooling Fan & Base Idlers:**
   - Bolt `cheek_pos` & `cheek_neg` (`6.0 mm` laser plate) to `turret_deck` (`Y = ±116.5 mm`), pre-install `j2_idler` & `j3_base_idler` on `turret_deck` with **`4× M4×16` SHCS + nylon-insert locknuts** inside their `±3.0 mm` eccentric tensioner slots (hand-tight until belts are mounted).
   - Mount `cooling_fan` (`40×40×10 mm` 24 V) + `fan_shroud` at `-X` with **`4× M3×16` stainless SHCS** and closed-cell silicone foam gasket along the `0.30 mm` shroud seat.
4. **Loop `9 mm` Gates GT3 Base Belts (Before Closing Upper Arm):**
   - Pre-loop **`j2_base_belt` (`414-3MGT-09`, `138T`, `+3.123 mm` nominal / `+2.623 mm` min ISO 13050 slack over `410.877 mm` open pitch)** on `j2_pinion` and **`j3_base_belt` (`360-3MGT-09`, `120T`, `+1.051 mm` nominal / `+0.551 mm` min slack over `358.949 mm` open pitch)** on `j3_pinion`.
   - Slide `j2_axle` (`Ø12×242 mm`) through `cheek_pos`/`cheek_neg` when mating Stage 3, then mount output-side `AMT212D-V` (`j2_out_enc`) on `+Y`.
5. **Route Umbilical Harness & Close Saucer Dome, Lid & Split Base Guards (After Stage 3 Belt Tensioning & Stage 4–5 Arm Harness Pull):**
   - Pull all `10` turret/arm circuits (`19` elements, `10.14%` fill) up through the `Ø36.0 mm` hollow spindle and route the `6` arm circuits (`9` elements, `31.75%` fill) out through the `Ø20 mm` elastomeric split umbilical grommet (`Ø16.0 mm` clear ID) per [`docs/concept_c_rev211_harness_and_umbilical_spec.md`](concept_c_rev211_harness_and_umbilical_spec.md) (`J1` stays in the stationary base).
   - Apply `0.8–1.0 mm` closed-cell silicone foam strip along the `X = 0` lap seams of `dome_pos_x`, `dome_neg_x`, `dome_lid_pos`, and `dome_lid_neg`, and seat the `Ø20 mm` elastomeric split umbilical grommet in the top lid collar.
   - Fasten dome halves to `turret_deck` (**`8× M3×8` stainless SHCS**), close split `j2_belt_guard` & `j3_belt_guard` (**`8× M3×8`**, `4×` per clamshell — verify zero lid-slot slit), and close radial brake service covers `port_cover_j2` & `port_cover_j3` (**`8× M3×6` captive stainless screws**, `4×` per cover).

---

## Stage 3 — Upper Arm, Coaxial Hub & `C-Rev2.11` Primary `426-3MGT-15` Elbow Drive (`14` Modeled Parts)

**Modeled Parts (`14/99`):** `j2_pulley_72t`, `j3_in_40t`, `j3_coax_24t`, `j3_coax_brg_6804`, `j2_hub_sleeve`, `j3_coax_sleeve`, `u_spine_pos`, `u_spine_neg`, `u_cross_tie`, `j3_upper_belt`, `j3_elbow_idler`, `j3_elbow_belt_guard`, `u_shell_hi`, `u_shell_lo`.

1. **Assemble Coaxial `J2/J3` Hub & Upper Spine Frame:**
   - Press `j3_coax_brg_6804` (`6804-2RS`, `7.0 mm` wide) centered inside the `7.2 mm` boss of `u_spine_neg` (`Ø32 H7`).
   - Couple `j3_in_40t` and `j3_coax_24t` onto `j3_coax_sleeve` (`Ø20 js6`) so the coaxial shaft rotates freely inside `j3_coax_brg_6804` independent of `u_spine_neg`.
   - Pin `j2_pulley_72t` to `u_spine_pos` via `j2_hub_sleeve`.
   - Join `u_spine_pos` and `u_spine_neg` with `u_cross_tie` (`X = 78.65 mm`) using **`2× Ø3×12 mm` hardened dowel pins** and **`4× M4×12` Class 12.9 SHCS** (`2×` per side).
2. **Mount onto `j2_axle` & Tension `9 mm` Base Belts:**
   - Engage `j2_base_belt` (`414-3MGT-09`) over `j2_pulley_72t` and `j3_base_belt` (`360-3MGT-09`) over `j3_in_40t` while sliding `j2_axle` through `cheek_pos`/`cheek_neg`.
   - Set `j2_idler` and `j3_base_idler` eccentric slots so both belts run true with `>= 6` teeth in mesh on the `20T` pinions, lock the `M4×16` locknuts, and verify pluck frequency via [`tools/belt-tuner/index.html`](../tools/belt-tuner/index.html).
3. **Install `C-Rev2.11` Primary `426-3MGT-15` Belt & `Ø18.0 mm` Smooth Flat Backside Idler *(After Stage 4 Step 1 Forearm & `j3_pulley_44t`/`j3_axle` Mating)*:**
   - Press **`2× 625-2RS` (`Ø5×Ø16×5 mm`)** into the ground `Ø18.0 mm` smooth steel roller sleeve of `j3_elbow_idler` (`TIR <= 0.05 mm`).
   - Once Stage 4 Step 1 mates `j3_pulley_44t` and `j3_axle` into `u_spine_pos/neg`, loop primary stock Gates PowerGrip GT3 **`j3_upper_belt` (`426-3MGT-15`, `142T`, `+0.834 mm` nominal / `+0.334 mm` min ISO 13050 slack over `425.166 mm` open pitch at `C = 161.3 mm`)** across `j3_coax_24t` and `j3_pulley_44t`.
   - Install `j3_elbow_idler` at `(X = 115.0 mm, z_i = 18.60..24.40 mm; nominal 20.93 mm)` on its flush `-19.20 mm` hardened slotted spine bracket using the **Class 10.9 `M5` precision shoulder bolt** (or straddle pin option into `+Y` guard cheek). Adjust vertical slot position (`5.80 mm` G6 combined travel covers full ISO 13050 `±0.50 mm` belt + `±0.05 mm` CD = `5.641 mm` WC under exact `b_bot = -pi/2 - phi_bot`; see [`docs/concept_c_rev211_tolerance_stackup.md`](concept_c_rev211_tolerance_stackup.md) `S3`) for smooth flange-free tracking (`13.34°` nominal wrap, `11.79T` mesh on `24T`) and torque firmly (`32.7 N` steady / `121.6 N` E-stop nominal radial load; conservative `20.7°` upper bounds `50.4 / 187.9 N`).
4. **Close Elbow Guard & Upper Clamshells *(After Stage 4 Step 1 Belt Tensioning & Harness Routing)*:**
   - Close 2-piece split `j3_elbow_belt_guard` (pre-G6 mandatory stadium blister `z_stad = 18.60..24.80 mm`, `brk_cut_z >= 29.80 mm`, superseding frozen Round-11 R2 `+1.6 mm` CAD prior to cutting metal) with **`4× M3×8` stainless clamshell SHCS** and verify zero rub across `q3 = -115°..+115°` (`±2.01 rad` verified CAD/URDF/MJCF ROM).
   - Snap/fasten `u_shell_hi` & `u_shell_lo` (`X = 26.0..100.5 mm`, `+3.3 mm` clear of stadium blister).

---

## Stage 4 — Forearm, Proximal `f_cross_tie` & `J4` Bevel Drum (`12` Modeled Parts)

**Modeled Parts (`12/99`):** `j3_axle`, `j3_out_enc`, `j3_pulley_44t`, `f_spine_pos`, `f_spine_neg`, `f_cross_tie`, `j4_motor`, `j4_thermal_saddle`, `j4_bevel_pinion`, `j4_bevel_guard`, `f_shell_hi`, `f_shell_lo`.

1. **Build Stretched `L2 = 182.0 mm` Forearm Box Frame:**
   - Join `f_spine_pos` and `f_spine_neg` (`3.5 mm` laser plates) with **`C-Rev2.11` proximal 6061 `f_cross_tie`** (`X = 62.0 mm`, `16.0 × 47.6 × 10.0 mm`) using **`2× Ø3×12 mm` dowel pins** and **`4× M3×10` Class 12.9 SHCS** (`2×` per side) — restores `5.15×` Vierendeel lateral stiffness.
   - Mate `j3_pulley_44t` and `j3_axle` (`Ø10×56 mm`) into Stage 3's elbow boss (`u_spine_pos/neg`) and mount output-side `AMT212D-V` (`j3_out_enc`) on `+Y`.
2. **Mount `J4` Gearmotor, Thermal Saddle & Bevel Pinion:**
   - Place **`1× 0.5 mm` silicone TIM pad (`>= 3.0 W/m·K`)** inside the split pinch bore of `j4_thermal_saddle`, seat `j4_motor` (`Ø28×64 mm`), bolt `j4_thermal_saddle` to `f_spine_pos/neg` (**`4× M3×10` SHCS**), and tighten the **`2× M3×8` pinch-clamp screws**. Confirm `19.0 mm` axial harness clearance to `f_cross_tie`.
   - Mount `j4_bevel_pinion` (`m=1.0`, `16T`) onto `j4_motor` shaft; after mating Stage 5's `j4_bevel_crown` (`24T`, `R_heel = 12.00 mm`), close the 2-piece split `j4_bevel_guard` clamshell with **`4× M3×8` stainless SHCS** (confirm `>= 0.8 mm` machining radial clearance at crown/nose).
3. **Close Forearm Clamshells:** Install `f_shell_hi` & `f_shell_lo` (pre-G6 `S3` symmetric trim `X = 54.0..149.0 mm` vs frozen Round-11 R2 CAD `50.5..149.0 mm`, clearing raised `z_stad = 18.60..24.80 mm` elbow guard at `q3 = -115°` by `+0.7563 mm` 3D while covering `100%` of `f_cross_tie`), confirming all 3 cooling vent slots align directly over `j4_motor` (`vx = 96, 118, 140 mm`) and `>= 5.6 mm` internal clearance over `f_cross_tie`.

---

## Stage 5 — Wrist & `90×32 mm` Open-Front Split-Palm Captured-Rack Gripper (`24` Modeled Parts)

**Modeled Parts (`24/99`):** `j4_axle`, `j4_bevel_crown`, `j4_yoke_pos`, `j4_yoke_neg`, `wrist_collar`, `j5_motor`, `wrist_flange`, `j6_gear_base`, `grip_body_rear`, `grip_body_front`, `j6_motor_sleeve`, `j6_motor_endcap`, `j6_bevel_cap`, `j6_motor`, `j6_bevel_in`, `j6_input_pinion`, `j6_transfer_gear`, `j6_rack_pinion`, `rack_r`, `rack_l`, `blade_r`, `blade_l`, `pad_r`, `pad_l`.

1. **Assemble `J4` Yoke & `J5` Roll Stage:**
   - Key `j4_bevel_crown` (`24T`) onto `j4_axle` (`Ø8×56 mm`) between `j4_yoke_pos` & `j4_yoke_neg` (`8.0 mm` laser plates) and verify smooth `16T → 24T` bevel mesh with Stage 4 across `q4 = ±100°`.
   - Mount `j5_motor` (`Ø22×44 mm`) inside `wrist_collar` and bolt `wrist_flange` to `j5_motor` output shaft.
2. **Build `J6` Gearbox & Thermal-Bridged Motor Sleeve:**
   - Press **`3× F684ZZ` (`Ø4×Ø9×4 mm`)** into `Ø9 H7` rear-wall pockets of `j6_gear_base` (applying pre-G6 `S4B_1` `2× Ø11.50×1.25 mm` relief counterbores on `wrist_flange` `+X` face) and install hybrid opposing `grip_body_rear` bearings per pre-G6 `S4B_2`: **`2× MR74ZZ` (`Ø4×Ø7×2.50 mm`)** into blind stepped `Ø6.985 ±0.010 × 2.50 mm` light POM press-fit pockets at `Z = 0.0, 13.6 mm` (`0.70 / 1.00 mm` integral `+X` POM shoulders) + **`1× +X`-flanged `F684ZZ` (`Ø4×Ø9×4 mm`)** into the stepped `Ø9 H7` bore at cantilevered `Z = 28.0 mm` (`0.50 mm` `-X` POM step; `4× F684ZZ + 2× MR74ZZ` total across the J6 gearbox).
   - Assemble keyed `Ø4 mm` shafts (extended to `X = 63.00 mm` on `-X` and `X = 75.70 mm` on `j6_transfer_gear` `+X`) for `j6_input_pinion` (`m=0.6 16T bevel_out + m=0.8 16T spur`), `j6_transfer_gear` (`20T`), and `j6_rack_pinion` (`14T`, `x = +0.18` profile shift) with `0.30 mm` inner-race thrust washers between spur gears and bearings.
   - Bolt `j6_gear_base` to `wrist_flange` with **`4× M3×10` Class 12.9 SHCS**.
   - Coat the `0.15 mm` radial bore of `j6_motor_sleeve` with **high-k thermal grease**, insert `j6_motor` (`Ø20×36 mm`) with `j6_bevel_in` (`m=0.6 16T` w/ `Ø7.6×3.4 mm` hub) clearing the `1.50 mm` bulkhead by `+0.70 mm`, seat **`1× 0.5 mm` TIM pad** across the `0.40 mm` thermal-bridge lap to `j6_gear_base`, close `j6_motor_endcap` using **`2× M2×8` Class 12.9 SHCS** on symmetric `±X` ears, and fasten removable `j6_bevel_cap` with **`4× M2.5×8` Class 12.9 SHCS**.
3. **Drop-In Open-Front Split-Palm Assembly (`X = 83.55 / 83.75 mm`):**
   - Mate replaceable 6061 blades `blade_r`/`blade_l` (`4.0×14.0 mm`) into the interlocking `9.5×4.0 mm` Z-lap joints of `rack_r`/`rack_l` (`49.0 mm` captured T-slot racks) using **`4× M2×8` Class 12.9 SHCS** (`2×` vertical screws per jaw at `X = 101.50, 106.00 mm`; confirm `X = 108.7` shear shoulder seats flush).
   - Bond/mount custom `G11-FTO` strain-gauge tactile pads `pad_r` & `pad_l` (`40.0×13.0×2.35 mm`, zero-crush default; `LPS28DFW` strictly lab-only) to jaw faces.
   - Drop `rack_r` and `rack_l` symmetrically from the open front into `grip_body_rear` (Delrin/POM) engaging central `j6_rack_pinion` (`>= 2.79` pitches on both sides), insert **`2× Ø3×12 mm` dowel pins**, and bolt `grip_body_front` flush with **`4× M3×20` Class 12.9 SHCS**.
   - Hand-cycle jaws smoothly across full **`0.60–69.60 mm`** clear stroke against built-in Delrin stops; verify `3.4 mm` ISO 13857 front slots stay `14.30 mm` flush-bolted (`14.5 mm` nominal CAD gap) ahead of the `14T` pinion with zero protruding racks or side openings.

---

## Stage 6 — Bench Clamping, Dry-Run Mechanics & Pre-Energize `G2–G15` Checklist (`OPEN`)

1. **Bolt Base Down:** Fasten all `4` clamp ears of `base_plate` to a rigid tabletop using **`4× M6×20` Class 10.9 SHCS + hardened washers**. Verify `r_clear >= 145 mm` free radius around the `Ø272 mm` saucer.
2. **Manual Brake-Release & Unpowered ROM Sweep:** Using the **ISO 10218-1 `24 V` battery-backed `SWB-01` manual-release circuit** (no drive power), hand-sweep every axis across full verified ROM (`J2`, `J3 = -115°..+115°` / `±2.01 rad`, `J4 = ±100°`, `J5 = ±180°`, `J6 = 0.60..69.60 mm`) verifying zero mechanical clash, smooth umbilical routing through the `Ø20 mm` grommet, and `<= 0.05 mm` TIR on the `Ø18.0 mm` elbow backside roller.
3. **Software & Firmware Pre-Energize Self-Test:**
   - Run `python software/tx101_commissioning_selftest.py` (`14/14` software safety/comms checks PASS) and `python software/tx101_concept_c_rev211_commissioning_contract.py` (`10/10` firmware invariants PASS).
   - Load [`docs/concept_c_rev211_commissioning_contract.json`](concept_c_rev211_commissioning_contract.json) into the controller: hot `65 °C` caps (`J1 2.57 / J2 4.62 / J3 4.47 / J4 1.13 / J5 0.45 / J6 0.60 N·m`), `J6` pinch/foldback cap (`<= 10.7 N/jaw`, `<= 1.2 W`), `J1` `90°` cubic slew floor (`>= 1.10 s` motor / **`>= 2.80 s` ISO `0.40 m/s` SLS**), `2.5°` coaxial slip observer trip, and `28–30 V` active brake chopper before `SWB-01` brake drop.
4. **Execute Physical Bench Gates (`G2–G15 OPEN`):** Do not declare `stage2_full_metal_ready = true` until empirical bench tests close **`G2/G3`** (belt tooth-jump & E-stop slam), **`G4/G9`** (PL d SLS/STO, `2.5°` slip trip, `SWB-01` manual release, unbraked `J4` droop), **`G5/G10`** (`34.3 W` dome soak `<= 65 °C`, passive `J1` base soak, `J6` `1.2 W` sleeve soak `<= 51 °C`), **`G6`** (first-article CMM/fit sign-off), **`G11`** (`G11-FTO` dead-weight & egg calibration), **`G15`** (active chopper `< 33.5 V`), and written USMCA **SKU/COO** verification.

# TX-101 Stage-2 `Concept C-Rev2.11` — Complete 99-Part OpenCASCADE Manufacturing Schedule & `C-Rev2.10` Diff

> **Status:** `SIM_SCREENING_ONLY` · Physical Bench Gates **`G2-G15 OPEN`** · `stage2_full_metal_ready = false` · Zero silent omissions (`99/99` single-manifold solids accounted for directly from live OpenCASCADE B-Rep via [`cad/tx101_concept_c_rev211_bom_manifest.py`](../cad/tx101_concept_c_rev211_bom_manifest.py)).
> **Totals:** **`10.2441 kg`** (`99` parts) vs `C-Rev2.10` `10.1573 kg` (`98` parts) = **`+86.8 g`** (`87` `UNCHANGED`, `11` `MODIFIED`, `1` `NEW`).

---

## 1. Rollup by Manufacturing Process

| Manufacturing Process | Parts | Exact OCCT Mass (`g`) | Share (`%`) |
| :--- | ---: | ---: | ---: |
| **COTS Steel Drive / Bearing / Brake** | `26` | `2637.08` | `25.7%` |
| **COTS Motor / Gearmotor** | `6` | `2544.82` | `24.8%` |
| **3-Axis CNC 6061-T6** | `32` | `2371.99` | `23.2%` |
| **Laser-Cut 6061-T6 Plate** | `9` | `2029.92` | `19.8%` |
| **PC-ABS Print / Mold** | `10` | `245.87` | `2.4%` |
| **COTS Timing Pulley (Al)** | `4` | `235.23` | `2.3%` |
| **3-Axis CNC Delrin/POM** | `2` | `84.61` | `0.8%` |
| **COTS Sensor / Fan** | `5` | `45.78` | `0.4%` |
| **COTS Gates GT3-3M Belt** | `3` | `44.25` | `0.4%` |
| **Custom G11-FTO Tactile Pad** | `2` | `4.52` | `0.0%` |
| **Total (`99/99` solids)** | **`99`** | **`10244.10`** | **`100.0%`** |

---

## 2. Subassembly Rollup & `C-Rev2.10` Carry-Over Audit

| Subassembly | Parts | Mass (`g`) | `UNCHANGED` | `MODIFIED` | `NEW` |
| :--- | ---: | ---: | ---: | ---: | ---: |
| **`base`** | `12` | `1953.83` | `12` | `0` | `0` |
| **`turret`** | `37` | `6831.52` | `37` | `0` | `0` |
| **`upper`** | `14` | `527.50` | `7` | `7` | `0` |
| **`fore`** | `12` | `553.50` | `7` | `4` | `1` |
| **`wrist`** | `24` | `377.72` | `24` | `0` | `0` |

---

## 3. Complete 99-Part Schedule (Zero Silent Omissions)

| # | Subassembly | Part Name | Process | Material | BBox `X×Y×Z` (`mm`) | Vol (`cm³`) | Mass (`g`) | vs `C-Rev2.10` | `Δg` |
|---:|:---|:---|:---|:---|---:|---:|---:|:---:|---:|
| 1 | `base` | `base_plate` | Laser-Cut 6061-T6 Plate | 6061-T6 Aluminum | `272.0×272.0×6.0` | `345.589` | `933.09` | `UNCHANGED` | `0.00` |
| 2 | `base` | `base_shell` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `271.0×271.0×46.5` | `152.989` | `413.07` | `UNCHANGED` | `0.00` |
| 3 | `base` | `brg_housing` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `76.0×76.0×37.0` | `44.315` | `119.65` | `UNCHANGED` | `0.00` |
| 4 | `base` | `brg_lower` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `64.8×64.8×7.0` | `9.231` | `56.52` | `UNCHANGED` | `0.00` |
| 5 | `base` | `brg_upper` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `64.8×64.8×7.0` | `9.231` | `56.52` | `UNCHANGED` | `0.00` |
| 6 | `base` | `j1_motor` | COTS Motor / Gearmotor | USMCA Ferrite / COTS | `83.4×30.5×30.5` | `60.933` | `277.25` | `UNCHANGED` | `0.00` |
| 7 | `base` | `j1_cradle` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `54.0×28.0×7.0` | `8.107` | `21.89` | `UNCHANGED` | `0.00` |
| 8 | `base` | `j1_bevel_in` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `5.0×19.6×19.6` | `0.870` | `6.83` | `UNCHANGED` | `0.00` |
| 9 | `base` | `j1_bevel_out` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `19.6×19.6×5.0` | `0.870` | `6.83` | `UNCHANGED` | `0.00` |
| 10 | `base` | `j1_vert_shaft` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `9.0×9.0×8.5` | `0.541` | `4.24` | `UNCHANGED` | `0.00` |
| 11 | `base` | `j1_vert_brg_tower` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `29.5×20.0×36.4` | `10.065` | `27.17` | `UNCHANGED` | `0.00` |
| 12 | `base` | `j1_spur_18t` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `26.7×26.7×7.0` | `3.919` | `30.77` | `UNCHANGED` | `0.00` |
| 13 | `turret` | `spindle` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `49.8×49.8×45.8` | `42.591` | `115.00` | `UNCHANGED` | `0.00` |
| 14 | `turret` | `j1_spur_66t` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `98.7×98.7×7.0` | `39.592` | `310.80` | `UNCHANGED` | `0.00` |
| 15 | `turret` | `turret_deck` | Laser-Cut 6061-T6 Plate | 6061-T6 Aluminum | `268.0×268.0×5.0` | `276.963` | `747.80` | `UNCHANGED` | `0.00` |
| 16 | `turret` | `dome_pos_x` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `133.6×268.0×61.8` | `84.582` | `228.37` | `UNCHANGED` | `0.00` |
| 17 | `turret` | `dome_neg_x` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `133.6×268.0×61.8` | `82.913` | `223.87` | `UNCHANGED` | `0.00` |
| 18 | `turret` | `port_cover_j2` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `20.2×24.3×24.0` | `1.441` | `3.89` | `UNCHANGED` | `0.00` |
| 19 | `turret` | `port_cover_j3` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `20.2×24.3×24.0` | `1.441` | `3.89` | `UNCHANGED` | `0.00` |
| 20 | `turret` | `dome_lid_pos` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `129.6×260.0×9.8` | `95.894` | `258.91` | `UNCHANGED` | `0.00` |
| 21 | `turret` | `dome_lid_neg` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `129.6×260.0×9.8` | `95.894` | `258.91` | `UNCHANGED` | `0.00` |
| 22 | `turret` | `j2_enc` | COTS Sensor / Fan | COTS Electro-Mech | `32.0×8.0×32.0` | `6.434` | `7.40` | `UNCHANGED` | `0.00` |
| 23 | `turret` | `j2_brake` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `37.0×27.5×37.0` | `29.568` | `167.12` | `UNCHANGED` | `0.00` |
| 24 | `turret` | `j2_motor` | COTS Motor / Gearmotor | USMCA Ferrite / COTS | `54.0×94.1×54.0` | `215.418` | `980.15` | `UNCHANGED` | `0.00` |
| 25 | `turret` | `j2_gb` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `52.0×65.5×52.0` | `139.103` | `677.02` | `UNCHANGED` | `0.00` |
| 26 | `turret` | `j2_pinion` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `19.1×13.0×19.1` | `3.725` | `29.24` | `UNCHANGED` | `0.00` |
| 27 | `turret` | `j3_enc` | COTS Sensor / Fan | COTS Electro-Mech | `32.0×8.0×32.0` | `6.434` | `7.40` | `UNCHANGED` | `0.00` |
| 28 | `turret` | `j3_brake` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `37.0×27.5×37.0` | `29.568` | `167.12` | `UNCHANGED` | `0.00` |
| 29 | `turret` | `j3_motor` | COTS Motor / Gearmotor | USMCA Ferrite / COTS | `54.0×94.1×54.0` | `215.418` | `980.15` | `UNCHANGED` | `0.00` |
| 30 | `turret` | `j3_gb` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `52.0×65.5×52.0` | `139.103` | `677.02` | `UNCHANGED` | `0.00` |
| 31 | `turret` | `j3_pinion` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `19.1×13.0×19.1` | `3.725` | `29.24` | `UNCHANGED` | `0.00` |
| 32 | `turret` | `cradle_j2` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `72.0×26.0×30.6` | `27.350` | `73.85` | `UNCHANGED` | `0.00` |
| 33 | `turret` | `strap_j2` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `72.0×26.0×29.3` | `24.917` | `67.28` | `UNCHANGED` | `0.00` |
| 34 | `turret` | `cradle_j3` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `72.0×26.0×30.6` | `27.350` | `73.85` | `UNCHANGED` | `0.00` |
| 35 | `turret` | `strap_j3` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `72.0×26.0×29.3` | `24.917` | `67.28` | `UNCHANGED` | `0.00` |
| 36 | `turret` | `j2_outboard_stanchion` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `20.0×5.0×40.8` | `2.906` | `7.85` | `UNCHANGED` | `0.00` |
| 37 | `turret` | `j3_outboard_stanchion` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `20.0×5.0×40.8` | `2.906` | `7.85` | `UNCHANGED` | `0.00` |
| 38 | `turret` | `cooling_fan` | COTS Sensor / Fan | COTS Electro-Mech | `10.0×40.0×40.0` | `16.000` | `18.40` | `UNCHANGED` | `0.00` |
| 39 | `turret` | `fan_shroud` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `16.4×46.0×51.2` | `11.312` | `30.54` | `UNCHANGED` | `0.00` |
| 40 | `turret` | `cheek_pos` | Laser-Cut 6061-T6 Plate | 6061-T6 Aluminum | `44.0×6.0×176.8` | `44.441` | `119.99` | `UNCHANGED` | `0.00` |
| 41 | `turret` | `cheek_neg` | Laser-Cut 6061-T6 Plate | 6061-T6 Aluminum | `44.0×6.0×176.8` | `44.441` | `119.99` | `UNCHANGED` | `0.00` |
| 42 | `turret` | `j2_axle` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `12.0×242.0×12.0` | `27.370` | `214.85` | `UNCHANGED` | `0.00` |
| 43 | `turret` | `j2_out_enc` | COTS Sensor / Fan | COTS Electro-Mech | `28.0×10.0×28.0` | `6.158` | `7.08` | `UNCHANGED` | `0.00` |
| 44 | `turret` | `j2_base_belt` | COTS Gates GT3-3M Belt | HNBR / Fiberglass | `95.9×9.0×175.9` | `9.033` | `12.19` | `UNCHANGED` | `0.00` |
| 45 | `turret` | `j3_base_belt` | COTS Gates GT3-3M Belt | HNBR / Fiberglass | `80.7×9.0×160.7` | `7.983` | `10.78` | `UNCHANGED` | `0.00` |
| 46 | `turret` | `j2_idler` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `13.0×13.3×99.3` | `3.068` | `24.08` | `UNCHANGED` | `0.00` |
| 47 | `turret` | `j3_base_idler` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `20.0×13.3×99.3` | `3.238` | `25.42` | `UNCHANGED` | `0.00` |
| 48 | `turret` | `j2_belt_guard` | PC-ABS Print / Mold | PC-ABS (FR) | `104.4×23.4×130.4` | `39.060` | `44.92` | `UNCHANGED` | `0.00` |
| 49 | `turret` | `j3_belt_guard` | PC-ABS Print / Mold | PC-ABS (FR) | `89.1×23.4×115.4` | `27.845` | `32.02` | `UNCHANGED` | `0.00` |
| 50 | `upper` | `j2_pulley_72t` | COTS Timing Pulley (Al) | 6061-T6 / COTS | `68.8×13.0×68.8` | `46.703` | `126.10` | `UNCHANGED` | `0.00` |
| 51 | `upper` | `j3_in_40t` | COTS Timing Pulley (Al) | 6061-T6 / COTS | `38.2×13.0×38.2` | `13.329` | `35.99` | `UNCHANGED` | `0.00` |
| 52 | `upper` | `j3_coax_24t` | COTS Timing Pulley (Al) | 6061-T6 / COTS | `22.9×17.0×22.9` | `4.961` | `13.39` | `UNCHANGED` | `0.00` |
| 53 | `upper` | `j3_coax_brg_6804` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `32.0×7.0×32.0` | `3.386` | `20.74` | `UNCHANGED` | `0.00` |
| 54 | `upper` | `j2_hub_sleeve` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `24.0×70.1×24.0` | `23.247` | `62.77` | `UNCHANGED` | `0.00` |
| 55 | `upper` | `j3_coax_sleeve` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `20.0×76.6×20.0` | `14.814` | `40.00` | `UNCHANGED` | `0.00` |
| 56 | `upper` | `u_spine_pos` | Laser-Cut 6061-T6 Plate | 6061-T6 Aluminum | `190.3×3.5×30.0` | `13.345` | `36.03` | **`MODIFIED`** | `+4.02` |
| 57 | `upper` | `u_spine_neg` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `194.3×7.2×38.0` | `13.297` | `35.90` | **`MODIFIED`** | `+4.02` |
| 58 | `upper` | `u_cross_tie` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `16.0×38.6×10.0` | `6.176` | `16.68` | `UNCHANGED` | `0.00` |
| 59 | `upper` | `j3_upper_belt` | COTS Gates GT3-3M Belt | HNBR / Fiberglass | `199.7×15.0×48.0` | `15.762` | `21.28` | **`MODIFIED`** | `+2.16` |
| 60 | `upper` | `j3_elbow_idler` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `18.0×18.7×26.1` | `4.274` | `33.55` | **`MODIFIED`** | `+21.84` |
| 61 | `upper` | `j3_elbow_belt_guard` | PC-ABS Print / Mold | PC-ABS (FR) | `204.9×21.6×56.7` | `40.405` | `46.47` | **`MODIFIED`** | `+4.94` |
| 62 | `upper` | `u_shell_hi` | PC-ABS Print / Mold | PC-ABS (FR) | `74.5×68.4×33.8` | `16.784` | `19.30` | **`MODIFIED`** | `+3.63` |
| 63 | `upper` | `u_shell_lo` | PC-ABS Print / Mold | PC-ABS (FR) | `74.5×68.4×33.8` | `16.784` | `19.30` | **`MODIFIED`** | `+3.63` |
| 64 | `fore` | `j3_axle` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `10.0×56.0×10.0` | `4.398` | `34.53` | `UNCHANGED` | `0.00` |
| 65 | `fore` | `j3_out_enc` | COTS Sensor / Fan | COTS Electro-Mech | `26.0×9.0×26.0` | `4.778` | `5.50` | `UNCHANGED` | `0.00` |
| 66 | `fore` | `j3_pulley_44t` | COTS Timing Pulley (Al) | 6061-T6 / COTS | `42.0×17.0×42.0` | `22.131` | `59.75` | `UNCHANGED` | `0.00` |
| 67 | `fore` | `f_spine_pos` | Laser-Cut 6061-T6 Plate | 6061-T6 Aluminum | `206.5×3.5×26.0` | `11.747` | `31.72` | **`MODIFIED`** | `+4.09` |
| 68 | `fore` | `f_spine_neg` | Laser-Cut 6061-T6 Plate | 6061-T6 Aluminum | `206.5×3.5×26.0` | `11.747` | `31.72` | **`MODIFIED`** | `+4.09` |
| 69 | `fore` | `j4_motor` | COTS Motor / Gearmotor | USMCA Ferrite / COTS | `64.0×28.0×28.0` | `39.408` | `179.31` | `UNCHANGED` | `0.00` |
| 70 | `fore` | `j4_thermal_saddle` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `48.0×47.6×32.0` | `42.707` | `115.31` | `UNCHANGED` | `0.00` |
| 71 | `fore` | `j4_bevel_pinion` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `21.1×16.3×16.3` | `1.466` | `11.51` | `UNCHANGED` | `0.00` |
| 72 | `fore` | `j4_bevel_guard` | PC-ABS Print / Mold | PC-ABS (FR) | `42.8×47.6×28.6` | `7.799` | `8.97` | `UNCHANGED` | `0.00` |
| 73 | `fore` | `f_shell_hi` | PC-ABS Print / Mold | PC-ABS (FR) | `98.5×66.0×32.6` | `23.747` | `27.31` | **`MODIFIED`** | `+6.91` |
| 74 | `fore` | `f_shell_lo` | PC-ABS Print / Mold | PC-ABS (FR) | `98.5×66.0×32.6` | `23.747` | `27.31` | **`MODIFIED`** | `+6.91` |
| 75 | `fore` | `f_cross_tie` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `16.0×47.6×10.0` | `7.616` | `20.56` | **`NEW`** | `+20.56` |
| 76 | `wrist` | `j4_axle` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `8.0×56.0×8.0` | `2.815` | `22.10` | `UNCHANGED` | `0.00` |
| 77 | `wrist` | `j4_bevel_crown` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `24.0×3.0×24.0` | `0.789` | `6.19` | `UNCHANGED` | `0.00` |
| 78 | `wrist` | `j4_yoke_pos` | Laser-Cut 6061-T6 Plate | 6061-T6 Aluminum | `21.3×8.0×14.0` | `1.774` | `4.79` | `UNCHANGED` | `0.00` |
| 79 | `wrist` | `j4_yoke_neg` | Laser-Cut 6061-T6 Plate | 6061-T6 Aluminum | `21.3×8.0×14.0` | `1.774` | `4.79` | `UNCHANGED` | `0.00` |
| 80 | `wrist` | `wrist_collar` | PC-ABS Print / Mold | PC-ABS (FR) | `44.5×39.0×39.0` | `14.176` | `16.30` | `UNCHANGED` | `0.00` |
| 81 | `wrist` | `j5_motor` | COTS Motor / Gearmotor | USMCA Ferrite / COTS | `44.0×22.0×22.0` | `16.726` | `76.10` | `UNCHANGED` | `0.00` |
| 82 | `wrist` | `wrist_flange` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `4.4×38.0×38.0` | `4.990` | `13.47` | `UNCHANGED` | `0.00` |
| 83 | `wrist` | `j6_gear_base` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `8.9×26.8×50.4` | `6.971` | `18.82` | `UNCHANGED` | `0.00` |
| 84 | `wrist` | `grip_body_rear` | 3-Axis CNC Delrin/POM | Acetal / Delrin POM | `10.6×90.0×55.4` | `23.048` | `32.50` | `UNCHANGED` | `0.00` |
| 85 | `wrist` | `grip_body_front` | 3-Axis CNC Delrin/POM | Acetal / Delrin POM | `14.2×90.0×32.0` | `36.956` | `52.11` | `UNCHANGED` | `0.00` |
| 86 | `wrist` | `j6_motor_sleeve` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `41.3×37.6×23.7` | `6.343` | `17.13` | `UNCHANGED` | `0.00` |
| 87 | `wrist` | `j6_motor_endcap` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `34.0×1.6×23.7` | `0.767` | `2.07` | `UNCHANGED` | `0.00` |
| 88 | `wrist` | `j6_bevel_cap` | PC-ABS Print / Mold | PC-ABS (FR) | `21.2×18.9×21.2` | `3.456` | `3.97` | `UNCHANGED` | `0.00` |
| 89 | `wrist` | `j6_motor` | COTS Motor / Gearmotor | USMCA Ferrite / COTS | `20.0×43.1×20.0` | `11.399` | `51.86` | `UNCHANGED` | `0.00` |
| 90 | `wrist` | `j6_bevel_in` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `9.4×4.8×9.4` | `0.156` | `1.22` | `UNCHANGED` | `0.00` |
| 91 | `wrist` | `j6_input_pinion` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `19.2×12.5×12.5` | `0.903` | `7.09` | `UNCHANGED` | `0.00` |
| 92 | `wrist` | `j6_transfer_gear` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `8.8×15.7×15.7` | `0.925` | `7.26` | `UNCHANGED` | `0.00` |
| 93 | `wrist` | `j6_rack_pinion` | COTS Steel Drive / Bearing / Brake | Alloy Steel / COTS | `26.5×10.9×10.9` | `1.181` | `9.27` | `UNCHANGED` | `0.00` |
| 94 | `wrist` | `rack_r` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `31.0×49.0×6.2` | `2.100` | `5.67` | `UNCHANGED` | `0.00` |
| 95 | `wrist` | `rack_l` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `31.0×49.0×6.2` | `2.100` | `5.67` | `UNCHANGED` | `0.00` |
| 96 | `wrist` | `blade_r` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `53.3×4.0×17.6` | `2.746` | `7.41` | `UNCHANGED` | `0.00` |
| 97 | `wrist` | `blade_l` | 3-Axis CNC 6061-T6 | 6061-T6 Aluminum | `53.3×4.0×17.6` | `2.746` | `7.41` | `UNCHANGED` | `0.00` |
| 98 | `wrist` | `pad_r` | Custom G11-FTO Tactile Pad | FR4/G11 + Silicone | `40.0×2.4×13.0` | `1.222` | `2.26` | `UNCHANGED` | `0.00` |
| 99 | `wrist` | `pad_l` | Custom G11-FTO Tactile Pad | FR4/G11 + Silicone | `40.0×2.4×13.0` | `1.222` | `2.26` | `UNCHANGED` | `0.00` |

---

## 4. 3-Axis CNC Billet Buy-to-Fly & Process-Migration DFM Audit (34/34 CNC Parts)

> **Key Cost-Down Finding:** Across all `34` CNC parts (`32` `6061-T6` + `2` `Delrin/POM`), naive solid-billet milling wastes `8603.9 cm³`. Just **`8` shell/contoured parts** (`base_shell`, `dome_pos/neg_x`, `dome_lid_pos/neg`, `port_cover_j2/j3`, `u_spine_neg`) account for **`8049.2 cm³` = `93.6%`** of all CNC chip waste! Migrating those 5 part families to rolled/spun sheet + laser-plate-with-collar cuts billet waste by **`>90%`** without altering CAD geometry or MuJoCo physics; the remaining `26` CNC parts span `1.0×–5.8×` BTF (`21/26` already lean at `1.0×–2.7×` from bar/plate stock, with 2-axis CNC lathe bar/tube guidance for `brg_housing` `4.8×` and `j6_motor_sleeve` `5.8×`).

| Part | BBox (`mm`) | Part Vol (`cm³`) | Naive Billet (`cm³`) | BTF | Chip `%` | Recommended Production Process |
| :--- | ---: | ---: | ---: | ---: | ---: | :--- |
| `base.base_shell` | `271.0×271.0×46.5` | `152.99` | `3415.0` | `22.3×` | `95.5%` | Sheet-Roll / Extruded Tube |
| `turret.dome_neg_x` | `133.6×268.0×61.8` | `82.91` | `2212.7` | `26.7×` | `96.3%` | Spun / Rolled Frustum -> Die-Cast Q100 |
| `turret.dome_pos_x` | `133.6×268.0×61.8` | `84.58` | `2212.7` | `26.2×` | `96.2%` | Spun / Rolled Frustum -> Die-Cast Q100 |
| `turret.dome_lid_pos` | `129.6×260.0×9.8` | `95.89` | `330.2` | `3.4×` | `71.0%` | Laser 3.5 mm Plate + Pressed Collar |
| `turret.dome_lid_neg` | `129.6×260.0×9.8` | `95.89` | `330.2` | `3.4×` | `71.0%` | Laser 3.5 mm Plate + Pressed Collar |
| `base.brg_housing` | `76.0×76.0×37.0` | `44.31` | `213.7` | `4.8×` | `79.3%` | Lathe from Ø80 mm 6061 Bar/Tube |
| `turret.spindle` | `49.8×49.8×45.8` | `42.59` | `113.6` | `2.7×` | `62.5%` | Lathe from Ø55 mm 6061 Bar/Tube |
| `upper.u_spine_neg` | `194.3×7.2×38.0` | `13.30` | `53.2` | `4.0×` | `75.0%` | Laser 3.5 mm Plate + Bolted Boss |
| `wrist.j6_motor_sleeve` | `41.3×37.6×23.7` | `6.34` | `36.8` | `5.8×` | `82.8%` | Lathe + 3-Axis Mill from Ø45 mm Bar |
| `fore.j4_thermal_saddle` | `48.0×47.6×32.0` | `42.71` | `73.1` | `1.7×` | `41.6%` | Lean 3-Axis CNC / Lathe Bar Stock |
| `turret.cradle_j2` | `72.0×26.0×30.6` | `27.35` | `57.3` | `2.1×` | `52.3%` | Lean 3-Axis CNC / Lathe Bar Stock |
| `turret.strap_j2` | `72.0×26.0×29.3` | `24.92` | `54.9` | `2.2×` | `54.6%` | Lean 3-Axis CNC / Lathe Bar Stock |

*(All 34 CNC parts audited in full inside [`docs/concept_c_rev211_part_schedule.json`](concept_c_rev211_part_schedule.json) under `cnc_billet_dfm_audit.parts_by_waste`; top 12 by waste shown above.)*

---

## 5. Laser-Cut 6061-T6 Flat-Plate Sheet Nesting Summary (`9/9` Plates · `4/4` Sheets)

Export all `9/9` verified constant-thickness plates (`0.0000%` 2D-area-vs-3D-volume parity) and `4/4` zero-overlap `5.0 mm`-kerf nested sheet DXFs via `python cad/tx101_concept_c_rev211_laser_dxfs.py --variant c_rev211 --out /tmp/tx101_dxfs`:

| Stock Gauge (`6061-T6`) | Plates | Part Area (`cm²`) | Nested Blank (`mm`, `5 mm` kerf/border) | Utilization | Overlaps |
| :--- | ---: | ---: | ---: | ---: | ---: |
| **`3.5 mm`** (`u_spine_pos`, `f_spine_pos/neg`) | `3` | `105.25` | `623.3 × 40.0` | `42.2%` | `0` |
| **`5.0 mm`** (`turret_deck`) | `1` | `553.93` | `278.0 × 278.0` | `71.7%` | `0` |
| **`6.0 mm`** (`base_plate`, `cheek_pos/neg`) | `3` | `724.12` | `380.0 × 282.0` | `67.6%` | `0` |
| **`8.0 mm`** (`j4_yoke_pos/neg`) | `2` | `4.44` | `57.6 × 24.0` | `32.1%` | `0` |

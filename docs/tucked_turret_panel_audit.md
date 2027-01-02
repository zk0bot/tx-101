# TX-101 Rev 3.3f — Tucked Low-Staggered Turret (Rev 3) Blind 3-Seat Audit & Parity Retest

> **Status:** `SIM_SCREENING_ONLY` · Physical Gates **`G2–G15 OPEN`** · **`GO_STAGE1_BENCH_ONLY`** · `stage2_full_metal_ready = false`
> **Target Envelope:** **Stage-2 compact rear-brake turret (`220.0 mm` overall shroud width; `194.0 mm` est. w/ `140 mm` OEM motor).** Today's **Stage-1 off-the-shelf `SWB-03` front-stage bench rig (`~334–376 mm` wide)** is unaffected — **zero changes to Stage-1 checkout SKUs** ([`stage1_bench_cart_verified.md`](stage1_bench_cart_verified.md)).
> **Source Artifacts:** [`../cad/tx101_tucked_turret_study.py`](../cad/tx101_tucked_turret_study.py) · [`../simulation/tx101_tucked_turret_inertia_audit.py`](../simulation/tx101_tucked_turret_inertia_audit.py) · [`../simulation/tucked_turret_inertia_results.json`](../simulation/tucked_turret_inertia_results.json) · [`../software/test_tx101_tucked_turret_study.py`](../software/test_tx101_tucked_turret_study.py)

---

## 1. Blind 3-Seat Panel Scorecard (`R1 → R2 → R3`)

Following the architecture review request to tuck the outward-cantilevered base motors (`402.5 mm` wide) inward without functional compromise, an independent 3-seat blind audit evaluated Rev 1 → Rev 2 → Rev 3:

| Seat | Independent Domain | Round 1 (Rev 1) | Round 2 (Rev 2) | **Round 3 (Rev 3)** | Open `P0` | Key Findings Caught & Closed |
| :--- | :--- | :---: | :---: | :---: | :---: | :--- |
| **Seat 1** | Mechanical & DFM | `FAIL` | `FAIL` | **`PASS`** | **`0`** | Cleared plate↔yoke (`1,805 mm³`), upper_arm↔yoke/base, plate↔shroud, and saddle↔riser contacts; upgraded `J2` axle to `Ø12 mm` w/ `6001-2RS` inner cheeks; bore-safe **`24T → 84T`** (`3.96 mm` radial wall on `Ø12 mm` D-flat/clamp hub — no DIN 6885 keyway); front tab moved `48 → 36 mm`; `p84_neg` bore `16.0 mm` clearing `j3_sleeve`; riser step raised to `Z = 7.0 mm`; removable bolted belt service covers & bolt-on `6001-2RS` retainer cup. |
| **Seat 2** | Thermal, Wiring & Safety | `FAIL` | `FAIL` | **`PASS`** | **`0`** | Eliminated vertical motor plume (`+12.0 mm` horizontal gap, both at `Z = 60.0 mm`); switched unvented cowling to uniform `3.0 mm` **PETG/ABS/PC** shroud (do **not** print in PLA) w/ **closed `3.0 mm` front `84T` nip walls**, ISO 13857 `5.5 mm` top chimney + rear louvers (`89.7 cm²`), `R = 14 mm` outer corners, `+8.0 mm` deflector-skirt gap, `10 mm`/side rear lead relief, and relocated **`HS25` resistor** off turret onto external stationary rear deck bracket outside `R_sweep = 181.21 mm`. |
| **Seat 3** | Sim-Parity & Kinematics | `FAIL` | **`PASS`** | **`PASS`** | **`0`** | Excluded freejoint bodies (`0.5 kg` crate) from static COM / anti-tip audit; swapped placeholder `0.45 kg` chassis mass for exact CAD mass **`1.9854 kg`**; transformed motor `Z` into turret local frame (`dz = Z_motor − J2_Z`); swept **`upper_arm`** across true Rev 3.3f upright-home `q2 ∈ [-105°, +100°]` and **`forearm`** workspace (`0.0 mm³` hits). |

*Additional internal architecture review alignment:* All four screening `P1` items flagged on the initial Rev 1 draft (thermal vents, `J2` bearing span beyond a thin-plate bore, `J1` rear sweep radius, and Stage-2 rear-brake separation) are addressed in Rev 3; environment `wall_left` and OEM rear-brake STEP checks remain explicit open `G6` inputs below.

---

## 2. Geometry, Drivetrain & MuJoCo `4.2.0` Inertia Comparison (`Before` vs `Rev 3`)

All mass/inertia values come from [`simulation/tucked_turret_inertia_results.json`](../simulation/tucked_turret_inertia_results.json) (MuJoCo `4.2.0`, `simulation/model_A_mu1p2_tilt12.xml`, **`free_bodies_excluded_from_com: true`**).

| Metric | Before: Outward Ears | **After: Tucked Rev 3** | Delta | Note |
| :--- | :---: | :---: | :---: | :--- |
| Overall turret shroud width | `402.5 mm` | **`220.0 mm`** | **`-182.5 mm (-45.34%)`** | Bare motor span `162.5 mm`; Stage-2 OEM `140 mm` est. `194.0 mm` |
| `J1` rear sweep radius | `206.44 mm` | **`181.21 mm`** | **`-25.23 mm`** | `HS25` deck bracket placed outside `R_sweep` |
| Motor placement `(X, Z)` | `(-2.0, 39.75) mm`, `Y = ±120 mm` | **`M2 (-32, 60)`, `M3 (-104, 60) mm`, `Y = 0`** | `+12.0 mm` gap | Zero vertical thermal plume stacking; `+8.0 mm` skirt clearance |
| Reduction & belt stage | `20T → 72T` (`3.6:1`) | **`24T → 84T` (`3.5:1 × 15:1 = 52.5:1`)** | `3.96 mm` hub wall | `339-3M-6` (`+1.98 mm` slack, `9.29T` mesh) & `456-3M-6` (`+1.02 mm` slack, `10.47T` mesh) |
| Turret chassis mass (CAD) | `0.4500 kg` | **`1.9854 kg`** | `+1.5354 kg` | `6061` riser `0.0563`, saddle `0.4511`, plates `0.6597`, cheeks `0.1247`, PETG shroud `0.4936` kg |
| Turret total mass (w/ `2×` motors) | `3.4900 kg` | **`5.0254 kg`** | `+1.5354 kg` | `2× BDPG-60-110` (`Ø60 × 162.5 mm`, `Ø12 mm` shaft) |
| Turret `I_zz` | `0.054018 kg·m²` | **`0.029514 kg·m²`** | **`-45.36%`** | Compact radial mass distribution |
| `J1` effective inertia `M_11` | `0.15553 kg·m²` | **`0.13952 kg·m²`** | **`-10.29%`** | `90° / 1 s` slew: **`0.877 N·m`** (`≤ 4.72 N·m` cont.) |
| `H3` lateral impact (`0.5 m/s`) | `111.32 N` | **`105.43 N`** | **`-5.89 N`** | Well below `280 N` ceiling (`PASS`) |
| `J2` / `J3` gravity torque (`500 g`) | `4.2808` / `2.6815 N·m` | **`4.2808` / `2.6815 N·m`** | **`0.000000 N·m`** | Exact kinematic parity |
| System `COM_x` (`500 g` reach) | `62.45 mm` | **`29.45 mm`** | **`-33.00 mm`** | Rearward balance shift |
| Unclamped `500 g` anti-tip margin | `2.55 mm` | **`35.55 mm`** | **`+33.00 mm`** | Inside `R_base = 65 mm`; rear unloaded margin `67.60 mm` |

---

## 3. Complete B-Rep Interference Verification (`41 / 41` Pairs = `0.0000 mm³`)

All **`41`** pairwise OpenCASCADE B-Rep interference and workspace sweep checks in [`cad/tx101_tucked_turret_study.py`](../cad/tx101_tucked_turret_study.py) returned exactly **`0.0 mm³`** (`interference_free: true`, `j2_sweep_hits: []`, `forearm_sweep_hits: []`):

- **Motors, Pulleys & Belts (`15` checks):** `m2_vs_m3`, `m2_vs_p24_pos`, `m3_vs_p24_neg`, `m2_vs_p84_pos`, `m3_vs_p84_neg`, `m2_vs_plate_pos`, `m3_vs_plate_neg`, `m2_vs_saddle`, `m3_vs_saddle`, `m2_vs_shroud`, `m3_vs_shroud`, `idler_pos_vs_p84_p24`, `idler_neg_vs_p84_p24`, `belt_pos_vs_shroud`, `belt_neg_vs_shroud` (all `0.0 mm³`).
- **Structure, Inner Cheeks & Concentric Sleeve (`17` checks):** `plate_pos_vs_saddle`, `plate_neg_vs_saddle`, `plate_pos_vs_shroud`, `plate_neg_vs_shroud`, `inner_pos_vs_saddle`, `inner_neg_vs_saddle`, `inner_pos_vs_m2`, `inner_neg_vs_m2`, `p84_pos_vs_plate_pos`, `p84_neg_vs_plate_neg`, `p84_pos_vs_shroud`, `p84_neg_vs_shroud`, `p24_pos_vs_shroud`, `p24_neg_vs_shroud`, `j3_sleeve_vs_j2_axle`, `j3_sleeve_vs_p84_neg`, `riser_vs_base_plate` (all `0.0 mm³`).
- **Skirt Keep-Outs, Cable Bore & Wrench Access (`7` checks):** `saddle_vs_skirt_keepout`, `shroud_vs_skirt_keepout`, `m2_vs_skirt_keepout`, `m3_vs_skirt_keepout`, `saddle_vs_j1_cable_bore`, `riser_vs_j1_cable_bore`, `saddle_vs_m5_front_wrench` (all `0.0 mm³`).
- **Dynamic Sweeps (`2` checks):** `upper_arm_rev33_sweep_max_mm3` (`q2 ∈ [-105°, +100°]`, upright home) and `forearm_workspace_sweep_max_mm3` (both `0.0 mm³`).

*(Assembly sequence note: Front `70°/290°` `M5` mounting bolts clear vertically to `Z = 180 mm`; rear `110°/250°` `M5` bolts sit beneath `M2` — bolt the base plate to the bench **first**, or add Stage-2 external clamp ears.)*

---

## 4. Non-Blocking Carry-Forward Items (`G6` / `G9` / `G15`)

None of the items below block Rev 3 as a `SIM_SCREENING_ONLY` Stage-2 concept, and all remain explicitly tracked before cutting Stage-2 metal or declaring `stage2_full_metal_ready = true`:

1. **`G6` Bench `wall_left` Sweep:** Verify `R_sweep = 181.21 mm` clearance against the physical bench fixture and `wall_left` keep-out across full `J1` rotation.
2. **`G6` Official Stage-2 OEM Rear-Brake STEP:** Import vendor 3D STEP for the selected `140 mm` rear-brake motor variant before freezing shroud length (`194.0 mm` estimate).
3. **`G6` Firmware `(q2, q3)` Coupled Rear-Fold Limit:** Enforce software coupled joint-limit envelope (deep rear-fold `q2 = -75°, q3 = -97°` clips `M3`).
4. **`G6` Structural Detail Polish:** Add `2×` mounting tabs on `inner_j2_cheek`; detail `6808-2RS` inner-race shoulder clamp hardware (`Ø39.8 mm` pilot, `Ø30 mm` `J1` bore).
5. **`G9` Thermal & Impact Qualification:** Perform rear-corner blunt impact test and steady-state enclosed thermocouple soak on `PETG/ABS/PC` shroud at rated duty.
6. **`G15` Electrical Margins:** Verify `HS25` adiabatic pulse curve and `PSMN4R8-100BSE` `55 °C` FBSOA curve on bench scope.

---

## 5. Stage 3.1 Rigid & Articulated Parity Retests (`MuJoCo 4.2.0`, `mjEQ_WELD = 0`)

All rigid, crowded-chess, and safety parity suites re-passed with zero active welds:

| Suite | Result | Key Verified Metrics |
| :--- | :---: | :--- |
| `tx101_wegiel30_full_set_parity.py` | **`8 / 8 PASS`** | `mjEQ_WELD = 0`, mean cycle `4.03 s` (max `4.15 s`), max Branch-A `I_m = 0.407 A`, fallen King `78.6 mm` (`0.33 mm` err), `0.00 mm` neighbor shift |
| `tx101_wegiel30_pocket_offset_sweep.py` (`Gate 3b`) | **`22 / 22 PASS`** | `±1.5 mm` band **`18 / 18`** (`0° = 9/9`, `45° = 9/9`), mean cycle `4.30 s`, `0.00 mm` max neighbor shift |
| `tx101_challenging_tasks.py` | **`8 / 8 PASS`** | `mjEQ_WELD = 0`, egg `2.23 N` (`< 6.0 N`), singularity `479.2 mm` (`FoS 4.60×`, `3.70 N·m`), bump recovery `0.00°`, broom sweep `104.7 mm`, chess `0.83 mm` err |
| `step4_fov.py` | **`PASS`** | `level_reproduces_verified_table = true`, `tilt12_fixes_all_poses = true`, `tilt12_grasp_angle_near_minus18p6 = true` |
| `verify_tx101_branch.py --with-pytest` | **`7 / 7 PASS`** | `6/6` zero-CDN HTML, `172/172` links, `88/88` SPDX, `0` binary blobs, `0` prohibited hits, `14/14` commissioning, `206` pytest |

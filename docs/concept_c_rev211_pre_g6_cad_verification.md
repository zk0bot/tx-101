# TX-101 Stage-2 `Concept C-Rev2.11` — Live OpenCASCADE Pre-G6 CAD Revision Feasibility Proof

> **Status:** `SIM_SCREENING_ONLY` · **Physical Bench Gates:** `G2–G15 OPEN` · **`stage2_full_metal_ready = false`** · **Stage-1 Bench Order:** `GO_STAGE1_BENCH_ONLY` *(Founder `HOLD`, zero spend)* · **Zero Fabricated Quotes**
> **Non-Destructive OCCT Verification:** All **`3/3`** mandatory Pre-G6 CAD revisions (`S4B_1`, `S4B_2`, `S3`) verified **`0.0000 mm³`** interference in live OpenCASCADE 3D B-Rep (`8/8` invariants PASS, incl. flush-bolted `MR74ZZ` POM pockets, `11/11` internal forearm solid checks, and `231`-angle `1°` continuous `q3` sweep) while keeping frozen Round-11 R2 [`cad/tx101_concept_c_rev2_dome_study.py`](../cad/tx101_concept_c_rev2_dome_study.py) untouched.
> **Cross-References:** [`docs/concept_c_rev211_tolerance_stackup.md`](concept_c_rev211_tolerance_stackup.md) · [`docs/concept_c_rev211_rfq_pack.md`](concept_c_rev211_rfq_pack.md) · [`docs/concept_c_rev26_g6_detail_pack.md`](concept_c_rev26_g6_detail_pack.md) · [`docs/concept_c_rev211_release_index.md`](concept_c_rev211_release_index.md)

---

## 1. Executive Summary (`3/3` Pre-G6 Revisions Proven `0.0000 mm³` in Live 3D B-Rep)

| Pre-G6 Revision | Frozen Baseline Clash | Revised Pre-G6 Geometry | Verified Live OCCT Clash | Key Physical Proof |
| :--- | :---: | :--- | :---: | :--- |
| **`S4B_1`** (`wrist_flange` `F684ZZ` counterbores) | **`141.5130 mm³`** (`70.76 × 2`) | `2× Ø11.50 ±0.10 × 1.25 ±0.05 mm` counterbores (`Z = 0.0` closed; `Z = 13.6` clean open-rim C-relief `0.35–0.40 mm` past `R = 19.0 mm`) + shafts extended to `X = 63.00 mm` | **`0.0000 mm³`** | `3.15 mm` solid 6061 web; `3.90/4.00 mm` (`97.5%`) bore engagement; `0.0000 mm³` vs `wrist_collar`, `j5_motor`, `j6_gear_base` & extended shafts |
| **`S4B_2`** (`grip_body_rear` hybrid `2× MR74ZZ` + `1× F684ZZ`) | **`11.2470 mm³`** (`F684ZZ`) / **`1.9570 mm³`** (flush `684ZZ`) | **`2× MR74ZZ`** (`Z = 0.0, 13.6 mm`, blind `Ø6.985 ±0.010 × 2.50 mm` POM pockets, `0.70 / 1.00 mm` `+X` shoulders) + **`1× F684ZZ`** (`Z = 28.0 mm`, `+X` flanged `X = 73.30..77.30 mm`, `0.50 mm` `-X` POM step) + transfer shaft `X = 75.70 mm` | **`0.0000 mm³`** | 3D statics @ `10.7 N/jaw`: `8.04×` (`Z=0`), `4.28×` (`Z=13.6`), **`2.77×`** (`Z=28.0` cantilevered bevel `81.22 N`); flush clear `+0.30 / +0.80 mm` gears, `+1.00 mm` (`+0.72 mm` WC) / `+2.65 mm` `j6_bevel_cap`, `+3.10 mm` bevel hub; J6 torque cap `<= 0.16 N·m` |
| **`S3`** (`426-3MGT-15` guard + symmetric `f_shell` trim) | **`646.82 mm³`** idler + **`95.39 mm³`** `f_shell_hi` @ `q3 = -115°` | Exact `b_bot = -pi/2 - phi_bot`, fixed `29.40 mm` M5 bracket, `z_stad = 18.60..24.80 mm`, `brk_cut_z = 29.80 mm` + symmetric `fore.f_shell_hi/lo` trim `f_sh_x0: 50.5 → 54.0 mm` | **`0.0000 mm³`** (`84` pairs & `231` `1°` angles) | Exact frozen `R_out = 33.0..32.5` shells (`0.0000 mm³` vs `11/11` internal `fore` solids), **`+0.7563 mm`** min 3D clear @ `q3 = -115°` (`+0.3563 mm` after dual PC-ABS tol), `100%` `f_cross_tie` coverage |

---

## 2. Live OCCT `S3` Belt / Idler Extreme-Corner Proof (Exact Corner CDs + Fixed `29.40 mm` Bracket)

| Belt / CD Corner | `C` (mm) | Solved `z_i` (mm) | Frozen Guard vs Idler (mm³) | Revised Guard vs Belt (mm³) | Revised Guard vs Idler+Bracket (mm³) | Belt vs Idler (mm³) | Belt vs `u_cross_tie` (mm³) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `wc_loose` | `161.250` | `18.687` | `127.5247` | `0.0000` | `0.0000` | `0.0000` | `0.0000` |
| `nominal` | `161.300` | `20.927` | `506.1186` | `0.0000` | `0.0000` | `0.0000` | `0.0000` |
| `wc_tight` | `161.350` | `24.328` | `646.8159` | `0.0000` | `0.0000` | `0.0000` | `0.0000` |

## 3. Live OCCT Discovery & Closure: Symmetric Forearm Clamshell Trim (`f_sh_x0: 50.5 → 54.0 mm`)

- **Why 3D B-Rep Caught What 1D Stack-Ups Could Not:** Raising `upper.j3_elbow_belt_guard` to `z_stad = 18.60..24.80 mm` (`brk_cut_z = 29.80 mm`) clears all 7 upper-arm parts (`0.0000 mm³`) and all 3 belt extremes (`0.0000 mm³`), **but clips the frozen Round-11 R2 `fore.f_shell_hi` (`f_sh_x0 = 50.5 mm`) by `95.3891 mm³` at `q3 = -115°`**, with interference extending to `X_fore = 53.244 mm`.
- **Zero-Drift Symmetric Closure:** Slicing the exact frozen `dome_study.py` `fore.f_shell_hi` and `fore.f_shell_lo` (`R_out = 33.0 → 32.5 mm`, `R_in = 30.5 → 30.0 mm`, `vx = 96, 118, 140 mm` top/bottom vents) symmetrically by `+3.5 mm` (`f_sh_x0: 50.5 → 54.0 mm`) eliminates the `3.5 mm` clamshell overhang step, yields **`0.0000 mm³`** interference against all **`11/11`** other forearm solids (`f_spine_pos/neg`, `j4_thermal_saddle`, `f_cross_tie`, `j4_bevel_guard`, etc.), retains **`100%` coverage of `f_cross_tie` (`X = 54.0..70.0 mm`)**, and clears `guard_rev` across all **`84` all-part ROM pairs** and all **`231` continuous `1°` angles (`q3 ∈ [-115°, +115°]`)** with exact minimum 3D Euclidean clearance **`+0.7563 mm`** at `q3 = -115°` (`+0.3563 mm` remaining after `0.40 mm` dual PC-ABS worst-case tolerance).

## 4. `S4B_1` & `S4B_2` Flush-Bolted Per-Shaft Proof (`Z = 0.0 / 13.6 / 28.0 mm`)

| Shaft | `S4B_1` Frozen `wrist_flange` (mm³) | `S4B_1` Revised `wrist_flange` (mm³) | `S4B_1` Ext. Gears (mm³) | `S4B_2` Revised Bearing | `S4B_2` Frozen `F684ZZ` vs Cap (mm³) | `S4B_2` Flush Brg vs `gbr_rev` (mm³) | `S4B_2` Flush Brg vs Cap (mm³) | `S4B_2` Ext. Gears (mm³) |
| :--- | :---: | :---: | :---: | :--- | :---: | :---: | :---: | :---: |
| `Z_0.0mm` | `70.7565` | `0.0000` | `0.0000` | `MR74ZZ (shielded, X=72.80..75.30 mm)` | `0.0000` | `0.0000` | `0.0000` | `0.0000` |
| `Z_13.6mm` | `70.7565` | `0.0000` | `0.0000` | `MR74ZZ (shielded, X=72.80..75.30 mm)` | `11.2470` | `0.0000` | `0.0000` | `0.0000` |
| `Z_28.0mm` | `0.0000` | `0.0000` | `0.0000` | `F684ZZ (+X flanged, X=73.30..77.30 mm)` | `0.0000` | `0.0000` | `0.0000` | `0.0000` |

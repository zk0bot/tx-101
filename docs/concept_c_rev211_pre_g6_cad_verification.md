# TX-101 Stage-2 `Concept C-Rev2.11` — Live OpenCASCADE Pre-G6 CAD Revision Feasibility Proof

> **Status:** `SIM_SCREENING_ONLY` · **Physical Bench Gates:** `G2–G15 OPEN` · **`stage2_full_metal_ready = false`** · **Stage-1 Bench Order:** `GO_STAGE1_BENCH_ONLY` *(Founder `HOLD`, zero spend)* · **Zero Fabricated Quotes**
> **Non-Destructive OCCT Verification:** All **`3/3`** mandatory Pre-G6 CAD revisions (`S4B_1`, `S4B_2`, `S3`) verified **`0.0000 mm³`** interference in live OpenCASCADE 3D B-Rep (`5/5` invariants PASS) while keeping frozen Round-11 R2 [`cad/tx101_concept_c_rev2_dome_study.py`](../cad/tx101_concept_c_rev2_dome_study.py) untouched.

---

## 1. Before-vs-After Live 3D OpenCASCADE B-Rep Summary

| Pre-G6 Revision | Frozen Rev2.11 Clash (mm³) | Revised OCCT Clash (mm³) | Verified Pre-G6 Geometry Delta | Verdict |
| :--- | :---: | :---: | :--- | :---: |
| **`S4B_1` (`wrist.wrist_flange` `F684ZZ` relief)** | `141.513` | **`0.0000`** | `2× Ø11.50 ±0.10 × 1.25 ±0.05 mm` counterbores at `Z = 0.0, 13.6 mm` (`3.15 mm` solid web remaining) | **VERIFIED `0.0000 mm³`** |
| **`S4B_2` (`wrist.grip_body_rear` opposing seats)** | `11.247` | **`0.0000`** | `3×` unflanged `684ZZ` (`Ø4×Ø9×4.00 mm`) at `X = 72.70..76.70 mm` (`+0.20 mm` gears / `+0.10 mm` `j6_bevel_cap` / `+0.80 mm` `14T` pinion) | **VERIFIED `0.0000 mm³`** |
| **`S3` (`426-3MGT-15` guard + `q3 = ±115°` ROM)** | `645.1` (idler) · `95.39` (`f_shell_hi`) | **`0.0000`** | Fix `b_bot = -pi/2 - phi_bot`, raise `z_stad = 18.60..24.80 mm` & `brk_cut_z = 29.80 mm`, **AND trim `f_shell_hi` proximal edge `f_sh_x0: 50.5 → 54.0 mm`** (`+0.756 mm` clear at `q3 = -115°`, still covering `100%` of `f_cross_tie` `X = 54.0..70.0 mm`) | **VERIFIED `0.0000 mm³`** |

---

## 2. Live OCCT `S3` Belt-Idler Extremes (`b_bot = -pi/2 - phi_bot`, `5.00 mm` Top M5 Boss)

| Extreme | Solved `z_i` (mm) | Frozen Guard vs Idler (mm³) | Revised Guard vs Belt (mm³) | Revised Guard vs Idler (mm³) | Belt vs Idler (mm³) | Belt vs `u_cross_tie` (mm³) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `wc_loose` | `18.687` | `39.9` | `0.0000` | `0.0000` | `0.0000` | `0.0000` |
| `nominal` | `20.927` | `446.7` | `0.0000` | `0.0000` | `0.0000` | `0.0000` |
| `wc_tight` | `24.328` | `645.1` | `0.0000` | `0.0000` | `0.0000` | `0.0000` |

- **Live OCCT ROM Catch & Closure:** Raising `j3_elbow_belt_guard` to `z_stad = 18.60..24.80 mm` uncovered a **`95.39 mm³`** interference at full negative elbow flexion `q3 = -115°` against the frozen proximal edge of `fore.f_shell_hi` (`f_sh_x0 = 50.5 mm`, clash spanning `X_fore = 50.50..53.244 mm`). Trimming `f_sh_x0` by `+3.5 mm` to **`54.0 mm`** yields **`0.0000 mm³`** across all **`84`** forearm-vs-guard checks (`q3 ∈ [-115, -90, -45, 0, 45, 90, 115]`), retains **`+0.756 mm`** clearance (`> 0.40 mm` dual PC-ABS worst-case tolerance), and still covers `100%` of proximal `f_cross_tie` (`X = 54.0..70.0 mm`).

---

## 3. Related Stage-2 Artifacts

- `16`-chain tolerance stack-up audit: [`docs/concept_c_rev211_tolerance_stackup.md`](concept_c_rev211_tolerance_stackup.md)
- `G6` detail-drawing & bench-protocol pack: [`docs/concept_c_rev26_g6_detail_pack.md`](concept_c_rev26_g6_detail_pack.md)
- Single-hub release index: [`docs/concept_c_rev211_release_index.md`](concept_c_rev211_release_index.md)

# TX-101 Concept C-Rev2 / C-Rev2.1 — Blind 3-Seat Expert Panel Audit Record

> **Date:** 2026-12-30 · **Final Round-2 Verdict:** **`3 / 3 CONDITIONAL_PASS (0 open P0s)`** for `SIM_SCREENING_ONLY` Stage-2 architectural direction promotion
> **Honesty Fence:** `SIM_SCREENING_ONLY` · Physical Bench Gates **`G2–G15 OPEN`** · **`GO_STAGE1_BENCH_ONLY`** (`stage2_full_metal_ready = false`) · Stage-1 off-the-shelf bench cart (`main @ ac85d38`) remains **unchanged**.

---

## 1. Round-1 → Round-2 Blind Panel Progression

| Seat | Domain | Round 1 (`C-Rev2`) | Round 2 (`C-Rev2.1`) | Open P0s | Mandatory Stage-2 Pre-Metal P1s |
| :--- | :--- | :---: | :---: | :---: | :--- |
| **Seat 1** | Mechanical, CAD & DFM | `FAIL` (4 P0) | **`CONDITIONAL_PASS`** | **0** | `8` G6 detail-CAD/RFQ items (outboard pinion support, `m=1.5` J1 `20T/60T` + vert shaft bearings, true conjugate `16T/24T` J4 bevels + yoke, J4 ferrite SKU check, full-width `u_cross_tie`, `6804` bearing in `u_spine_neg`, custom `≥32 mm` rear shaft RFQ, `112–118 mm` gripper frame for full `84.6 mm` stroke). |
| **Seat 2** | Thermal, Safety & Servicing | `FAIL` (4 P0) | **`CONDITIONAL_PASS`** | **0** | `6` G2/G3/G4/G6/G9 items (empirical GT3-3M tooth-jump bench test + stock `15 mm`/tensioners, `SWB-01` `22.5 mm` length/adapter + electrical/side manual release + `85 °C` PWM hold test, relocate `cooling_fan` onto louver duct + 360° upper cradle straps, J4/J5 SKU/bevel/creep check, 3D radial/oblique `H3` eigenvalue SLS `≤ 0.15 m/s` or bumpers, close-fitting belt nip guards). |
| **Seat 3** | Sim-Parity, Controls, US-Sourcing & Hygiene | `FAIL` (4 P0) | **`CONDITIONAL_PASS`** | **0** | `5` G3/G6/G14 items (belt tooth-jump bench test & tensioners, G6 CAD detail cleanup matching Seat 1, radial `X` H3 + opposite-sign pose sweep, exact `GM8724` ratio SKU + J3 two-belt `4.47 N·m` correction [*applied*], unit test for coupled coaxial belt-slip residual `r3`). **Public hygiene (`G0-IP #6`): `0` leaks (`PASS`).** |

---

## 2. Verified `Concept C-Rev2.1` Physics & CAD Scorecard (`SIM_SCREENING_ONLY`)

- **Exhaustive All-Pairs + Full-ROM OpenCASCADE B-Rep (`cad/tx101_concept_c_rev2_dome_study.py`):** **`70` solids** (including all 3 explicit Gates GT3-3M belt loops), **`2,415` zero-pose + `9,410` 5-pose full-ROM (`q2=-110/+25°`, `q3=±115°`, `q4=±100°`) = `11,825 / 11,825` checks = `0.0000 mm³`**.
- **Real Published Catalog Envelopes:** `J2/J3` USMCA `AMETEK Pittman 14203` (`Ø54×94.06 mm`, `0.15 N·m`) + `PLG52` 2-stage `15:1` (`Ø52×65.5 mm`) + rear `SWB-01` (`0.25 N·m`, `12 V` PWM hold `1.25 W`) + rear encoder inside a **2-piece removable `Ø260→252 × 118 mm` circular aluminum saucer dome** (`38 mm` clear central corridor over `Ø36 mm` hollow spindle + dual `6810-2RS` bearings spaced `24 mm`); `J1` `GM8724` + `90°` bevel + `20T→60T` spur; `J4` `Ø28×64 mm` in `6061` thermal saddle + `90°` bevel inside vented forearm.
- **Native Coaxial MuJoCo `4.2.0` Audit (`simulation/tx101_concept_c_rev2_physics_audit.py`):**
  - Native `<tendon><fixed name="j3_coax">` (`c = 24/44 = 0.5455`), coupled reflected inertia `[[0.1221, 0.0528], [0.0528, 0.0968]] kg·m²` independently verified to 6 decimals.
  - **Hot `65 °C`-ambient / `85 °C`-ferrite continuous utilization:** `J2` **`2.861 / 4.62 N·m` (`61.9%`)**, `J3` **`2.401 / 4.47 N·m` (`53.7%`, two-belt η)**, `J4` **`0.851 / 1.13 N·m` (`75.3%`)**, `J1` w/ `500 g` **`1.959 / 2.10 N·m`**.
  - **Rear `SWB-01` Brake Hold:** `J2` `10.80 N·m` (`FoS = 3.77×`), `J3` `11.00 N·m` (`FoS = 4.58×`).
  - **Multi-Pose Directional `H3` (`500 g` + `J4`-locked):** `275.29 ≤ 280 N` (`0.40 m/s`), `137.64 ≤ 140 N` constrained pinch (`0.20 m/s`), `124.74 ≤ 130 N` head (`0.20 m/s`); hardware PL d dual-channel SLS/STO required (`G4/G9`).
  - **Static Unclamped Balance:** `+110.72 mm` (`0 g`) / `+90.06 mm` (`500 g`); `requires_bench_clamp_for_powered_ops: true`.
  - **Zero-Weld 3-Task Manipulation Rollout (`mjEQ_WELD = 0`, real arm/gripper collisions enabled):** `0` floor/wall/illegal contacts; Task 1 Cube Stack `0.28 mm` PASS, Task 2 `J5`-Roll Pin Insert `1.67 mm` PASS, Task 3 Rated `500 g` Steel Lift to `96.27 mm` PASS (`peak_tau_j2 = 2.693`, `j3 = 1.442`, `j4 = 0.677 N·m`).

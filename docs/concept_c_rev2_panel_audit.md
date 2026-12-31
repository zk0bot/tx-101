# TX-101 Concept C-Rev2 → C-Rev2.3 — Blind 3-Seat Expert Panel Audit Record

> **Date:** 2026-12-31 · **Final Round-3 Verdict (`Concept C-Rev2.3`):** **`Seat 1 CONDITIONAL_PASS · Seat 2 CONDITIONAL_PASS · Seat 3 PASS (3/3 SIM_SCREENING_ONLY PASS, 0 open P0s)`**
> **Honesty Fence:** `SIM_SCREENING_ONLY` · Physical Bench Gates **`G2–G15 OPEN`** · **`GO_STAGE1_BENCH_ONLY`** (`stage2_full_metal_ready = false`) · Stage-1 off-the-shelf bench cart (`main @ ac85d38`) remains **unchanged**.

---

## 1. Blind 3-Seat Panel Progression (Round 1 → Round 2 → Round 3)

| Seat | Domain | Round 1 (`C-Rev2`) | Round 2 (`C-Rev2.1`) | Round 3 (`C-Rev2.3`) | Open P0s | Targeted `C-Rev2.4` Pre-Metal G6 Items (Non-Architectural) |
| :--- | :--- | :---: | :---: | :---: | :---: | :--- |
| **Seat 1** | Mechanical, CAD & DFM | `FAIL` (4 P0) | `CONDITIONAL_PASS` (8 P1) | **`CONDITIONAL_PASS`** *(`SIM_SCREENING_ONLY` PASS)* | **0** | `5` B-Rep/topology items: single-manifold `j3_elbow_belt_guard` + cheeks, anchored `j4_bevel_guard` over teeth (`X=136..168`), `j3_elbow_idler` axle pin + belt-contacting base idlers, open-ended `j6_bumper` + J6 pinion/gear, exact `7.0 mm` `6804-2RS` width (`-0.8 mm` shift + boss doubler). |
| **Seat 2** | Thermal, Safety & Servicing | `FAIL` (4 P0) | `CONDITIONAL_PASS` (6 P1) | **`CONDITIONAL_PASS`** *(`SIM_SCREENING_ONLY` PASS)* | **0** | `4` ISO 13857/plenum items: cap/grommet `dome_lid` `Ø72 mm` top hole (`≤ Ø20 mm` umbilical collar), extend `j4_bevel_guard` over teeth, close `j3_elbow_belt_guard` sides + `24T` boot, blister base belt guards over idlers & tighten lid slot overlap (`≥ 3 mm`). |
| **Seat 3** | Sim-Parity, Controls, US-Sourcing & Hygiene | `FAIL` (4 P0) | `CONDITIONAL_PASS` (5 P1) | **`PASS`** | **0** | Docstrings + exact `== 89` / `== 3916` test assertions + `coaxial_slip_observer_selftest` check *(applied immediately)*; Stage-2 RFQ/COO + `G2/G3/G4/G9` bench gates remain open. **Public hygiene (`G0-IP #6`): `0` leaks (`PASS`).** |

---

## 2. Verified `Concept C-Rev2.3` Physics & CAD Scorecard (`SIM_SCREENING_ONLY`)

- **Exhaustive All-Pairs + Full-ROM OpenCASCADE B-Rep (`cad/tx101_concept_c_rev2_dome_study.py`):** **`89` solids** (`10.0478 kg` total), **`3,916` zero-pose + `14,665` 5-pose full-ROM (`q2=-110/+25°`, `q3=±115°`, `q4=±100°`) = `18,581 / 18,581` checks = `0.0000 mm³`**.
- **Closed Round-2 Hardware/Packaging Upgrades:**
  - Real `SWB-01` (`22.5 + 5 mm` adapter) + `8 mm` slim rear optical encoder + `Pittman 14203` (`94.06 mm`) + `PLG52 15:1` (`65.5 mm`) inside 2-piece `Ø268→260 × 121 mm` saucer dome with **actual wall-piercing radial brake ports (`X=±103.85, Y=±81.5`) + captive cover plates**, **5-slot `3.5 mm` ISO 13857 `-X` fan intake grille + conformal `fan_shroud`**, **machinable `72 mm`-wide (`8.8 mm` M4 bolt-ear, `0.4 mm` pinch gap) 360° split-clamp 6061 cradles/straps at `Y=∓35 mm`**, **outboard PLG52 pinion stanchions**, and **output-side `AMT21` joint encoders (`j2_out_enc`, `j3_out_enc`)**.
  - Standard `m=1.5` `J1` **`18T→66T` (`3.67:1`, exact `C = 63.0 mm`)** + `45°` conjugate miter bevels + `j1_vert_brg_tower`; stock **`15 mm` `3MGT-15`** elbow belt (`411-3MGT-09` `8.8` TIM, `360-3MGT-09` `9.5` TIM, `384-3MGT-15` `11.5` TIM) + `6804-2RS` pocket in `u_spine_neg` + full-width `u_cross_tie`; conjugate `m=1.0` `16T→24T` `J4` bevels + split-ear yoke; widened `116 mm` gripper (`86.4 ≥ 84.6 mm` clear stroke).
- **Native Coaxial MuJoCo `4.2.0` Audit (`simulation/tx101_concept_c_rev2_physics_audit.py`):**
  - Native `<tendon><fixed name="j3_coax">` (`c = 24/44 = 0.5455`), coupled inertia verified to 4+ sig figs.
  - **Hot `65 °C`-ambient / `85 °C`-ferrite continuous utilization (`500 g` payload, incl. opposite-sign folded poses `(0,-115,0)` & `(25,-115,-90)`):** `J1` **`2.107 / 2.57 N·m` (`82.0%`)**, `J2` **`3.119 / 4.62 N·m` (`67.5%`)**, `J3` **`2.524 / 4.47 N·m` (`56.5%`, two-belt η)**, `J4` **`0.870 / 1.13 N·m` (`77.0%`)**.
  - **Rear `SWB-01` Brake Hold:** `J2` `10.80 N·m` (`FoS = 3.46×`), `J3` `11.00 N·m` (`FoS = 4.36×`); ISO 10218-1 `24 V` battery-backed manual release honestly documented.
  - **Honest Gates `3MGT` Belt Ratings:** Steady working tension PASS (`90.7/180 N` `FoS=1.98×` 9 mm J2, `72.1/180 N` `FoS=2.50×` 9 mm J3 base, `120.1/300 N` `FoS=2.50×` stock 15 mm J3 elbow); E-stop slam peaks (`314.1 / 523.6 N`) flagged with `empirical_g2_g3_tooth_jump_bench_required: true`.
  - **Full 3D-Eigenvalue `H3` (`1 / λ_min(J_xyz M⁻¹ J_xyz^T)`, `500 g` + `J4`-locked, 6 poses):** 3D reduced hand **`84.85 ≤ 280 N`** (`0.40 m/s`, non-singular unreduced `277.62 ≤ 280 N`), unreduced tabletop Z-pinch **`104.11 ≤ 140 N`** (`0.15 m/s`), 3D reduced head **`121.86 < 130 N`** (`0.15 m/s`, asymptotic even at exact radial singularity); hardware PL d SLS/STO + SLT required (`G4/G9`).
  - **Coupled Coaxial Belt-Slip Observer:** `r2 = θ_m2/54 - q2`, `r3 = θ_m3/55 - (0.5455·q2 + q3)` verified in audit JSON + `pytest` (`0` false trips, clean `2.5°` trip isolating `J2`, `J3`, and combined slip).
  - **Zero-Weld 3-Task Rollout (`mjEQ_WELD = 0`, real collisions enabled):** `0` floor/wall/illegal contacts; Task 1 Cube `2.15 mm` PASS, Task 2 `J5`-Roll Pin `1.98 mm` PASS, Task 3 Rated `500 g` Steel Lift `96.38 mm` PASS. Static unclamped balance `+113.58 / +94.51 mm` (`requires_bench_clamp_for_powered_ops: true`).

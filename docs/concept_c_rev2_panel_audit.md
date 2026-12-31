# TX-101 Concept C-Rev2 → C-Rev2.5 — Blind 3-Seat Expert Panel Audit Record

> **Date:** 2026-12-31 · **Round-4 Verdict (`C-Rev2.4`) + Immediate `C-Rev2.5` Closure:** **`3/3 SIM_SCREENING_ONLY PASS, 0 P0`**; all remaining Round-4 Seat-1/2/3 CAD, guarding & docstring items immediately closed and verified in **`Concept C-Rev2.5`** (`93/93` single-manifold solids, `20,423/20,423 = 0.0000 mm³`, `ZERO_POPOS_HITS`).
> **Honesty Fence:** `SIM_SCREENING_ONLY` · Physical Bench Gates **`G2–G15 OPEN`** · **`GO_STAGE1_BENCH_ONLY`** (`stage2_full_metal_ready = false`; Stage-1 bench order on founder **`HOLD`** per `2026-12-31 14:06 CT` ruling).

---

## 1. Blind 3-Seat Panel Progression (Round 1 → Round 4 → `C-Rev2.5` Closure)

| Seat | Domain | R1 (`C-Rev2`) | R2 (`C-Rev2.1`) | R3 (`C-Rev2.3`) | R4 (`C-Rev2.4`) | `C-Rev2.5` Closure Status |
| :--- | :--- | :---: | :---: | :---: | :---: | :--- |
| **Seat 1** | Mechanical, CAD & DFM | `FAIL` (4 P0) | `CONDITIONAL_PASS` (8 P1) | `CONDITIONAL_PASS` (5 P1) | `CONDITIONAL_PASS` (`SIM PASS`, 0 P0; 3 base-idler/guard items + J6 ear) | **ALL CLOSED in `C-Rev2.5`:** `j2/j3` idlers anchored directly to `turret_deck` (`Z=59.2`); solid tapered-hull base guards staying `100%` inside `R=129.8 mm` lid rim (zero rim overhang, zero `1.2 mm` slit, zero `18.2 mm` fins, sealed blister roof); `j6_saddle` + `j6_brg_ear` + `j6_gear_guard`. |
| **Seat 2** | Thermal, Safety & Servicing | `FAIL` (4 P0) | `CONDITIONAL_PASS` (6 P1) | `CONDITIONAL_PASS` (4 P1) | **`CONDITIONAL_PASS` (`SIM PASS`, `0 P0, 0 P1`, 5 minor P2s)** | **ALL CLOSED in `C-Rev2.5`:** Added snap-on `j6_gear_guard`, stepped `0.6 mm` shaft bores on `j4_drum` & `j3_elbow_belt_guard`, opened `24T` cavity clearance to `+0.74 mm`, eliminated base-guard overhang/slit/fins; plenum foam/grommet & 2-piece split-guard fasteners carried to G6 detail drawings. |
| **Seat 3** | Sim-Parity, Controls, US-Sourcing & Hygiene | `FAIL` (4 P0) | `CONDITIONAL_PASS` (5 P1) | `PASS` | **`CONDITIONAL_PASS` (`0 P0, 0 P1`, 2 stale docstring lines)** | **ALL CLOSED in `C-Rev2.5`:** Synced `cad/tx101_concept_c_rev2_dome_study.py` docstrings (`93` solids, `20,423` checks), `EXACT_JSON_PARITY` verified live on MuJoCo `4.2.0` (`ΔM` error `4.8×10⁻⁸`), and **`0` internal-host hits** repo-wide (`G0-IP #6 PASS`). |

---

## 2. Verified `Concept C-Rev2.5` Physics & CAD Scorecard (`SIM_SCREENING_ONLY`)

- **Exhaustive OpenCASCADE B-Rep + Single-Manifold Topology (`cad/tx101_concept_c_rev2_dome_study.py`):** **`93 / 93` single-manifold solids** (`all_parts_single_solid: true`, `multi_body_parts: {}`, `10.1357 kg` total), **`4,278` zero-pose + `16,145` 5-pose full-ROM (`q2=-110/+25°`, `q3=±115°`, `q4=±100°`) = `20,423 / 20,423` checks = `0.0000 mm³`**.
- **Pre-Metal ISO 13857 & DFM Features Verified Visually in Cycles Stills:**
  - `Ø268→260 × 121 mm` 2-piece aluminum saucer w/ capped **`≤ Ø20 mm` umbilical collar** (`12.96×` area reduction vs `Ø72 mm`), five `3.5 mm` intake slots + conformal `fan_shroud` (`0.30 mm` uniform gasket seat), conformal radial brake service covers over wall-piercing `SWB-01` ports, and `72 mm`-wide (`8.8 mm` M4 bolt-ear) split-clamp cradles/straps at `Y=∓35 mm`.
  - Turret-deck-anchored belt-engaging base idlers (`Z=59.2..152.0`) enclosed inside solid tapered-hull base guards staying `100%` inside `R=130 mm` lid rim; single-manifold cheek-walled elbow belt guard (`+0.74 mm` `24T` clearance, `0.6 mm` stepped `+Y` axle bore) + exact `7.0 mm` `6804-2RS` seated in `7.0 mm` `u_spine_neg` boss doubler; anchored `J4` bevel drum guard w/ stepped `0.6 mm` pinion entry bore directly enclosing `16T/24T` teeth across `q4=±100°`; `116 mm` gripper (`86.4 ≥ 84.6 mm` stroke) w/ integral motor saddle, transfer-gear bearing ear, open-ended `j6_bumper`, 3-gear train, and snap-on `j6_gear_guard`; output-side `AMT21` encoders (`j2_out_enc`, `j3_out_enc`).
- **Native Coaxial MuJoCo `4.2.0` Audit (`simulation/tx101_concept_c_rev2_physics_audit.py`):**
  - Native `<tendon><fixed name="j3_coax">` (`c = 24/44 = 0.5455`, `ΔM` max error `4.8×10⁻⁸ kg·m²`).
  - **6-Pose Hot `65 °C`-Ambient / `85 °C`-Ferrite Utilization (`500 g` payload, incl. opposite-sign folded `(0,-115,0)` & `(25,-115,-90)`):** `J1` `18T→66T` **`2.127 / 2.57 N·m` (`82.8%`)**, `J2` **`3.175 / 4.62 N·m` (`68.7%`)**, `J3` **`2.557 / 4.47 N·m` (`57.2%`, two-belt η)**, `J4` **`0.876 / 1.13 N·m` (`77.5%`)**.
  - **Rear `SWB-01` Brake Hold:** `J2` `10.80 N·m` (`FoS = 3.40×`), `J3` `11.00 N·m` (`FoS = 4.30×`); ISO 10218-1 `24 V` battery-backed manual release documented.
  - **Honest Gates `3MGT` Working Tension:** `J2 9 mm` `92.4 / 180 N` (`FoS = 1.95×`), `J3 base 9 mm` `73.1 / 180 N` (`FoS = 2.46×`), `J3 elbow stock 15 mm` `121.7 / 300 N` (`FoS = 2.46×`); E-stop slam peaks (`314.1 / 523.6 N`) flagged with `empirical_g2_g3_tooth_jump_bench_required: true`.
  - **3D-Eigenvalue `H3` (`1 / λ_min(J_xyz M⁻¹ J_xyz^T)`, `500 g` + `J4`-locked, 6 poses):** 3D reduced hand **`84.85 ≤ 280 N`** (`0.40 m/s`, non-singular unreduced `278.21 ≤ 280 N`), unreduced Z-pinch **`104.33 ≤ 140 N`** (`0.15 m/s`), 3D reduced head **`121.86 < 130 N`** (`0.15 m/s`, asymptotic even at radial singularity); hardware PL d SLS/STO + SLT required (`G4/G9`).
  - **Coupled Coaxial Belt-Slip Observer:** Verified in JSON + `pytest` (`0` false trips, clean `2.5°` trip isolating `J2`, `J3`, and combined slip).
  - **Zero-Weld 3-Task Rollout (`mjEQ_WELD = 0`, real collisions):** `0` illegal contacts; Task 1 Cube `2.28 mm` PASS, Task 2 `J5`-Roll Pin `2.04 mm` PASS, Task 3 `500 g` Steel Lift `96.41 mm` PASS. Static unclamped balance `+113.02 / +94.13 mm` (`requires_bench_clamp_for_powered_ops: true`).

---

## 3. Standard Stage-2 Detail Drawings & Physical Bench Gates (Remain `OPEN`)

- **G6 Detail Drawings (Non-Architectural):** Bolt circles, dowel pins, `H7/js6` bearing fits, 2-piece bolted split seams on guards (`j2/j3_belt_guard`, `j3_elbow_belt_guard`, `j4_bevel_guard`), elastomeric `Ø20 mm` umbilical grommet + `0.8 mm` plenum seam foam strips, and exact per-subassembly wrist URDF/MJCF inertia export.
- **Physical Bench & RFQ Gates (`G2–G15 OPEN`):** Custom `≥32 mm` rear-shaft Pittman `14203 + PLG52` RFQ + SKU/COO confirmation (`J4–J6`, `PLG52`, `SWB-01`, `AMT212D-V`, PCBA), empirical `3MGT` dynamic tooth-ratcheting test under `SWB-01` slam peaks (`314 / 524 N`), continuous `65 °C` full-load thermal soak, and hardware PL d SLS/STO/SLT + `24 V` battery-backed `SWB-01` manual-release commissioning.

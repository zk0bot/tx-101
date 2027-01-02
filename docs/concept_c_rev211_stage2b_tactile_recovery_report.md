# TX-101 Stage-2B Tech-Radar Study #4 — Zero-Weld Tactile Miss-Recovery & Multi-Turn Bolt Driving

> **Status:** `SIM_SCREENING_ONLY` · **Physical Bench Gates:** `G2–G15 OPEN` · **`stage2_full_metal_ready = false`** · **Engine:** `MuJoCo 4.2.0` · **`mjEQ_WELD = 0`** · **Frozen CAD Churn:** `0` lines
> **Primary SSOT:** [`simulation/concept_c_rev211_stage2b_tactile_recovery_results.json`](../simulation/concept_c_rev211_stage2b_tactile_recovery_results.json) · **Runner:** [`simulation/tx101_stage2b_tactile_recovery_tasks.py`](../simulation/tx101_stage2b_tactile_recovery_tasks.py)

---

## 1. Benchmark Summary (`2/2 PASS`, Zero Welds, Zero Saucer Hits)

| Task | Result | `mjEQ_WELD` | Saucer Hits | Key Physical Evidence | Hot `65 °C` Caps |
| :--- | :---: | :---: | :---: | :--- | :---: |
| **Task 9 — Perturbed Miss-and-Recover Grasp** | **PASS** | `0` | `0` | `30.5 mm` stale offset → Attempt 1 empty-jaw miss detected (`F=0.0/0.0 N`, ap `4.6 mm`) → re-observed (`±0.8 mm` noise) & tactile-grasped (`2.44/2.26 N`), lifted `z=105.8 mm`, placed `err=0.80 mm` (`R_zz=1.0000`) | `PASS` |
| **Task 10 — Vision+Touch Multi-Turn Hex-Bolt Driving** | **PASS** | `0` | `0` | `18.0 mm` hex on real `M14×2.0` screw joint (`0.045 N·m` thread friction) → `3/3` tactile-confirmed `180°` `J5` ratchet cycles → **`327.2°`** rotation & **`1.818 mm`** thread advance (`J5` peak `0.450 / 0.45 N·m`) | `PASS` |

---

## 2. Task 10 Per-Cycle Ratcheting Breakdown (`J5` `180°` Indexing)

| Cycle | `pad_r / pad_l` Contact (`N`) | Tactile OK | `J5 Δθ` (`deg`) | Bolt `Δθ` (`deg`) | Cumulative `θ` (`deg`) | Thread Advance (`mm`) | Peak `J5` Torque (`N·m` vs `0.45` Cap) |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `1` | `3.28 / 2.40` | `True` | `179.66°` | `107.87°` | `107.88°` | `0.599` | `0.450` |
| `2` | `3.33 / 2.37` | `True` | `179.65°` | `109.61°` | `217.49°` | `1.208` | `0.450` |
| `3` | `3.24 / 2.49` | `True` | `178.88°` | `109.71°` | `327.20°` | `1.818` | `0.450` |

---

## 3. Honesty & Physical `G11`/`G13` Bench Transfer Notes
- All results above are **`SIM_SCREENING_ONLY`** in `MuJoCo 4.2.0` with `mjEQ_WELD = 0`, TRUE `Ø272/Ø268 mm` saucer collision, native coaxial `J2/J3` tendon coupling (`c = 24/44`), and exact `65 °C` hot continuous torque caps.
- Task 10 models right-hand thread advance via mechanical joint constraint (`mjEQ_JOINT`, NOT `mjEQ_WELD`) plus Coulomb/viscous thread drag (`0.045 N·m` / `0.025 N·m·s/rad`), with net thread advance baselined against post-settle penalty sag (`0.0584 mm`; net **`1.818 mm`** vs kinematic `1.818 mm`).
- **Hex-Corner Cam-Over Disclosure:** Each 180 deg J5 stroke advances the hex bolt ~108-110 deg (~61% angular coupling) because J5 reaches its 0.45 N*m hot cap against joint damping (0.25 N*m*s/rad) and the ~3.3-5.1 N/jaw grip cleanly cams over 1 hex flat (60 deg) + ~10 deg compliance; material for G11/G13 wear-sock corner abrasion testing. Real cross-threading detection and wrench-flat slip margins remain **`BENCH_TBD` (`G11`/`G13`)**.

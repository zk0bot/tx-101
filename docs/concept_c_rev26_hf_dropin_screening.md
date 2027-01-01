# TX-101 Concept C-Rev2.6 → C-Rev2.10 — Certified HF `corpus-20261201/` Drop-In Screening & 3-Factor Ablation

> **Date:** 2026-12-31 · **Status:** `SIM_SCREENING_ONLY` · Physical Bench Gates **`G2–G15 OPEN`** · `stage2_full_metal_ready = false` · `mjEQ_WELD = 0` (zero dynamic welds, unmodified HF scene objects & `CRITERIA.md` scoring)
> **Purpose:** Empirically test whether Stage-2 **`Concept C-Rev2.6`** (`J2_Z = 216.0 mm`, `Ø272 mm` circular saucer base, `116 mm` gripper + outboard `+Y` `J6` gear bay, `10.1473 kg` OCCT inertia) can drop directly into the existing enclosed SO-101 wooden training arena (`83` rigid/articulated scenes across `block`, `eye`, `ring`, `tool` in `zk0bot/sim-scene-solutions` `corpus-20261201/`), compared honestly against **`Rev 3.3f`** (`83 / 83 = 100.0%`).

---

## 1. Executive Verdict (Honest Engineering Result)

- **Raw Bolt-for-Bolt Drop-In Inside Cramped SO-101 Wooden Arena (`wall_left` at `18.8 mm` behind `J1`):** **`2 / 83 (2.4%)` — NOT a drop-in inside the existing enclosed SO-101 wood box.**
  - **Root cause (measured directly in MuJoCo `4.2.0`):** Across `corpus-20261201/`, the wooden back wall (`wall_left`, `X = 15..25 mm`, `Z = 0..60 mm`) sits only **`18.8 mm`** behind the SO-101 shoulder axis (`X = 38.8 mm`), and close-in task props sit as near as **`52.2–102.4 mm`** (`cable` `52.2 mm`, `cube_b` `63.9 mm`, `tool_tip` `71.1 mm`, `basket_rim2` `84.8 mm`, `tool_geom` `101.0 mm`, `tray_rim_w` `102.4 mm`). `Concept C-Rev2.6`'s **`Ø272 mm` (`R = 136 mm`)** circular saucer base physically collides with `wall_left` and swallows those close-in props.
- **Open-Tabletop + 3-Factor Ablation (`r_clear >= 145 mm` around base, keeping exact `J2_Z = 216.0 mm` & `10.15 kg` inertia):**
  - Isolating ONLY the base saucer footprint recovers **`+52` scenes (`54 / 83 = 65.1%`, `block 20/20 = 100%`, `eye 18/18 = 100%`)** — proving `J2_Z = 216.0 mm` kinematics reach `100%` of pick/drop poses (`ik_err = 0.05–0.39 mm`).
  - Slimming the lower jaw blades from `6.0 × 22.0 mm` to **`4.0 × 14.0 mm`** recovers **`+8` scenes (`62 / 83 = 74.7%`; `tool` jumps `35% → 70%`)**.
  - Compacting the gripper palm width from `124 mm` (`116 mm` frame + outboard bay) to **`64 mm`** recovers **`+11` more scenes (`73 / 83 = 88.0%`; `ring` jumps `40% → 76%`, `tool` `70% → 80%`)** by clearing `132 mm` tall peg finials and narrow tool-tray rims.

---

## 2. Quantitative 3-Factor Factorial Ablation (`83` Rigid/Articulated HF Scenes, Zero-Weld)

| Configuration (`mjEQ_WELD = 0`, verbatim `CRITERIA.md` eval) | `block` (`20`) | `eye` (`18`) | `ring` (`25`) | `tool` (`20`) | **Total (`83`)** | Isolated Physical Finding |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **0. `Rev 3.3f` Baseline** (`R_base = 56–62 mm`, `J2_Z = 116.6 mm`, `64 mm` yoke, `4×14 mm` blades) | `20/20` | `18/18` | `25/25` | `20/20` | **`83/83 (100.0%)`** | Cramped SO-101 wooden training arena drop-in reference |
| **1. Raw `Concept C-Rev2.6` inside SO-101 wood box** (`Ø272 mm` saucer, `J2_Z = 216 mm`, `124 mm` grip, `6×22 mm` blades) | `0/20` | `2/18` | `0/25` | `0/20` | **`2/83 (2.4%)`** | `Ø272 mm` saucer jams `wall_left` (`-1.0 mm`) & overlaps close-in props (`r = 64–102 mm`) |
| **2. Open-bench base (`r_clear >= 145 mm`)** *(exact `J2_Z = 216 mm`, `124 mm` grip, `6×22 mm` blades, `10.15 kg`)* | **`20/20`** | **`18/18`** | `9/25` | `7/20` | **`54/83 (65.1%)`** | **`+52` scenes recovered:** `J2_Z = 216 mm` clears `100%` of `block` & `eye` (`ik_err < 0.4 mm`) |
| **3. + Slim `4.0 × 14.0 mm` finger blades** *(keeping `124 mm` grip body & `J2_Z = 216 mm`)* | **`20/20`** | **`18/18`** | `10/25` | **`14/20`** | **`62/83 (74.7%)`** | **`+8` scenes (`tool` `35% → 70%`):** `6×22 mm` stubby blades jammed narrow `32 mm` tray slots |
| **4. + Compact `64 mm` gripper palm** *(ablation target, keeping `J2_Z = 216 mm` & `10.15 kg` inertia)* | **`20/20`** | **`18/18`** | **`19/25`** | **`16/20`** | **`73/83 (88.0%)`** | **`+11` scenes (`ring` `40% → 76%`, `tool` `70% → 80%`):** `124 mm` bar hit `132 mm` peg finials & rims |
| **5. Exact `Concept C-Rev2.10` Composite (Legacy `Rev 3.3f` Solver)** (`90×32 mm` CNC split palm + rear gear bay + `Z=+28 mm` 2-piece motor sleeve/M2-bolted endcap/bevel hood + `4×14 mm` Z-lap blades + `0.6..69.6 mm` stroke, `r_clear >= 145 mm`, unmodified legacy solver) | **`20/20`** | **`18/18`** | `19/25` | `14/20` | **`71/83 (85.5%)`** | **`+17` scenes (`+20.4` pts) over `C-Rev2.6` open-bench** before any `C-Rev2.10`-aware trajectory planning (`spec06*` hood graze, `ep622*/885*` elevated-tray pad bottom, `rd_spec12*` `r=300.3 mm > L1+L2` straight-down reach) |
| **6. Exact `Concept C-Rev2.10` Composite + Collision-Aware Zero-Weld Solver @ Exact Hot Continuous Torque (`±2.57/4.62/4.47/1.13/0.45/0.60 N·m`)** (`r_clear >= 145 mm`, ZERO hardware/object/criteria edits) | **`20/20`** | **`18/18`** | **`25/25`** | **`20/20`** | **`83/83 (100.0%)`** | **Matches `Rev 3.3f` `100.0%` rigid/articulated zero-weld score even at hot `65 °C`-ambient continuous torque caps (`17.5 s`, max IK err `0.12–0.39 mm`)** via 3 pure-trajectory upgrades: collision-aware `180°` `q5` hood flip, dynamic `tray_top_z` pad clearance, and radially tilted tangential-pinch ring IK w/ exact `0.018·cos(θ)+0.011·sin(θ)` pad-corner clearance |

---

## 3. Direct Engineering Actions for Stage-2 G6 Detail Design

1. **Workspace Keep-Out Specification (Mandatory):** Document **`r_clear >= 145 mm`** around `J1` as a hard desktop keep-out zone for **`Concept C-Rev2.10`** (retaining the same `Ø272 mm` circular saucer base as `C-Rev2.6`). Keep **`Rev 3.3f`** (`R_base = 56–62 mm`, `83/83` rigid) as the dedicated drop-in platform for legacy cramped SO-101 enclosed wooden training arenas.
2. **Implemented & Verified in `Concept C-Rev2.10` (`cad/tx101_concept_c_rev2_dome_study.py`, UNANIMOUS Round-10 `3/3 PASS`):** Slimmed lower jaw fingers to replaceable interlocking Z-lap **`4.0 × 14.0 mm`** 6061 blades and replaced the `124.5 mm` wide outboard-geared frame with a **`90.0 × 32.0 mm` 3-axis CNC open-front 2-piece bolted Delrin/POM split palm** (split flush at `X = 83.55 / 83.75 mm`, single central `m=0.8` `14T` pinion + dual `49.0 mm` captured T-slot racks across `0.60–69.60 mm` stroke, `3.4 mm` ISO 13857 front slots, flush transverse motor in a 2-piece `6061-T6` sleeve + symmetric M2-bolted endcap + explicit `Ø7.6×3.4 mm` COTS bevel hub) — empirically verified live at **`71/83 (85.5%)`** on the unmodified legacy `Rev 3.3f` solver and **`83/83 (100.0%)`** (`block 20/20`, `eye 18/18`, `ring 25/25`, `tool 20/20`) with `Concept C-Rev2.10`-aware collision/reach trajectory planning **even when hard-clamped at exact hot `65 °C`-ambient continuous torque ratings (`±2.57 / ±4.62 / ±4.47 / ±1.13 / ±0.45 / ±0.60 N·m`)**. *(Deformable `cable` scenes in `corpus-20261201/` place cable segments at `r = 52.2 mm < 145 mm` and remain `0/23` on `C-Rev2.10` stock flat pads vs `4/23` on `Rev 3.3f`.)*

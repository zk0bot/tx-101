# TX-101 Concept C-Rev2.6 — Certified HF `corpus-20261201/` Drop-In Screening & 3-Factor Ablation

> **Date:** 2026-12-31 · **Status:** `SIM_SCREENING_ONLY` · Physical Bench Gates **`G2–G15 OPEN`** · `mjEQ_WELD = 0` (zero dynamic welds, unmodified HF scene objects & `CRITERIA.md` scoring)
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
| **4. + Compact `64 mm` gripper palm** *(keeping `J2_Z = 216 mm` & `10.15 kg` inertia)* | **`20/20`** | **`18/18`** | **`19/25`** | **`16/20`** | **`73/83 (88.0%)`** | **`+11` scenes (`ring` `40% → 76%`, `tool` `70% → 80%`):** `124 mm` bar hit `132 mm` peg finials & rims |

---

## 3. Direct Engineering Actions for Stage-2 G6 Detail Design

1. **Workspace Keep-Out Specification (Mandatory):** Document **`r_clear >= 145 mm`** around `J1` as a hard desktop keep-out zone for **`Concept C-Rev2.6`** (`Ø272 mm` circular saucer). Keep **`Rev 3.3f`** (`R_base = 56–62 mm`, `83/83` rigid) as the dedicated drop-in platform for legacy cramped SO-101 enclosed wooden training arenas.
2. **G6 Jaw-Blade Slimming (`$0` Architecture Change):** Slim `Concept C-Rev2.6`'s lower gripper fingers from `6.0 × 22.0 mm` to **`4.0 × 14.0 mm`** 6061 blades (matching Rev 3.3f's verified slot clearance while retaining the full `86.4 ≥ 84.6 mm` parallel stroke).
3. **Stage-2 G6 Compact-Palm Gripper Upgrade:** Evaluate a nested dual-rail / telescoping palm (`~68–76 mm` outer width instead of `124 mm` single-bar width, preserving `84.6 mm` stroke and ISO 13857 outboard gear guarding) to unlock tight vertical-peg and narrow-tray manipulation (`+36%` on `ring`).

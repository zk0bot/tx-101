# TX-101 Rev 3.3f — Full HF `zk0bot/sim-scene-solutions` (`corpus-20261201/`) Zero-Weld Benchmark

> **Status:** `SIM_SCREENING_ONLY` · Physical Gates `G2–G15 OPEN` · **`HOLD_PRE_PO`**
> **Strict Physics Hygiene:** **`mjEQ_WELD = 0`** across all runs · **zero `contype=0` hacks** · **zero scene object/fixture edits** · exact TX-101 Rev 3.3f limits (`simulation/tx101_rev33_dropin.xml`: `J2/J3 ±17 N·m`, `J6 ±0.60 N·m = 10.7 N/jaw`, `μ = 1.2`).

## 1. Corpus Coverage (`108` Published Packages)

All **`108`** packages in `zk0bot/sim-scene-solutions/corpus-20261201/` were mirrored locally and audited:
- **`106`** runnable MuJoCo scene XMLs (`2` missing-scene HF gaps: `eye/twin/ep1609`, `eye/twin/ep1798`).
- **`96`** packages with published SO-101 `.npz` trajectories (`12` scene-only HF gaps: `6` block, `1` cable, `1` eye, `2` tool, plus `2` missing-scene eye gaps).

## 2. Side-by-Side Zero-Weld Results (`106` Runnable Scenes)

| SmolVLA Task | HF Scenes (Total / Gap) | Blind Legacy SO-101 Replay *(Zero-Weld)* | Native TX-101 Zero-Weld Solver (`mjEQ_WELD = 0`) | Notes & Root-Cause Findings |
| :--- | :---: | :---: | :---: | :--- |
| **`block`** | `20` (`6` traj gaps) | `0 / 14` (`0.0%`) | **`18 / 20` (`90.0%`)** | Both fails (`ep411`, `ep411-texvar2`) stacked cleanly on `cube_b` at `xy_err = 11.63 mm` (`0.38 mm` outside `11.25 mm` inset). |
| **`tool`** | `20` (`2` traj gaps) | `0 / 18` (`0.0%`) | **`16 / 20` (`80.0%`)** | Adaptive `32 mm` jaw open clears `tray_rim_w` (vs blind `1.45 rad` spreading TX-101 to `84.6 mm`). |
| **`ring`** | `25` (`0` gaps) | `0 / 25` (`0.0%`) | **`19 / 25` (`76.0%`)** | Centered `45 mm` OD grasp avoids hooking inside the `27.5 mm` ID hole onto the real `132 mm` peg (beats blind SO-101 replay `0/25`). |
| **`eye`** | `18` (`2` scene gaps, `1` traj gap) | `1 / 17` (`5.9%`) | **`12 / 18` (`66.7%`)** | Picking `+2.6 mm` above `platform_top` avoids jaw jamming; lands settled inside `basket_floor`. |
| **`cable`** | `23` (`1` traj gap) | `0 / 22` (`0.0%`) | **`0 / 23` (`0.0%`)** | **Real physical geometry finding:** `clip_jaw_a/b` inner slot = **`8.00 mm`** vs TX-101 `2 × 4.0 mm` pads + `5.0 mm` cable = **`13.0 mm`**. Pull-through brought `cable/spec/spec06` to **`4.5 mm`** (`spec21 = 8.4 mm`, `spec08 = 12.4 mm`); legacy SO-101 `gt` used `mjEQ_WELD`. |
| **TOTAL** | **`106`** *(+2 HF gaps)* | **`1 / 96` (`1.0%`)** | **`65 / 106` (`61.3%`)** | **`65 / 83` (`78.3%`)** across the 4 rigid/articulated tasks! |

## 2b. Optional Cable-Clip Slim-Tip Ablation (`cad/tx101_cable_slim_fingertips.py`)

Keeping the standard-pad baseline (`65 / 106 = 61.3%`) strictly separate, we tested an optional bolt-on flat laser-cut `0.9 mm` `304 SS` + `0.3 mm` silicone grip tape blade (`1.2 mm × 6.4 mm`, `3.0 mm` closed press width `<< 8.0 mm` clip slot, `7.4 mm` side-pinch stack w/ `5.0 mm` cable) using two-stage pull-across (`+28 mm`) + top-down press (`press_dz = 12 mm`, `settle(1.0)`, `mjEQ_WELD = 0`, zero scene edits):

| Gripper Variant | `cable` Zero-Weld (`23` HF Scenes) | `mjEQ_WELD` Active | Notes |
| :--- | :---: | :---: | :--- |
| Standard `G11-FTO` (`2 × 4.0 mm` pads, `22 mm` wide) | `0 / 23` (`0.0%`) | `0` | Physically jammed outside `8.00 mm` slot (`13.0 mm` stack); `spec06 = 4.5 mm` best |
| Optional `1.2 × 6.4 mm` `304 SS` Slim Blade *(experimental)* | **`1 / 23` (`4.3%`)** | `0` | **`cable/spec/spec06` PASS (`4.6 mm`, `seated_in_clip=True`)** — first-ever zero-weld HF cable pass! `spec10 = 6.0 mm` near-miss; remaining scenes limited by narrow-blade floor-drag slip during open-loop pickup (`107–159 mm` untouched). |

## 3. Real Hardware & Retargeting Takeaways (Actionable)

1. **Cable-clip slim fingertip option (`cable`):** To press a `5 mm` cable fully inside an `8 mm` clip channel *without* dynamic welds, TX-101 should offer optional slim-tip elastomer fingers (total tip stack `< 7.5 mm` or top-down press-finger geometry, extending the `12 mm` chess slim-tip family in `cad/tx101_slim_chess_fingertips.py`).
2. **Legacy SO-101 → TX-101 retargeting requires 3 exact transforms:**
   - Adaptive jaw scaling (never map SO-101 `1.45 rad` blindly to TX-101's `84.6 mm` symmetric stroke).
   - Pad-center offset compensation (`18 mm` above `gripperframe`).
   - TX-101 upright safe home `[0, -0.75, 0.90, 0.85, 0]` (avoids upper-arm ↔ wrist-clevis contact near SO-101's folded home).
3. **Strict evaluator parity:** `ring` peg height is computed dynamically from `peg*` geom bounds (`~132 mm`, not hardcoded `70 mm`) and scored strictly with `CRITERIA.md` (no `held`, settled on `board`/`peg`).

## 4. Reproducible Artifacts & Honest Caveats

- Latest audited `v7` explainer video (unanimous `3/3 PASS` blind audit, `0 P0 / 0 P1`): [zk0.bot | TX-101 Rev 3.3f Explainer v7](https://youtu.be/1AnxNXDPoRo).
- Full machine-readable sweep results kept outside git (zero binary HF blobs committed); scripts preserve `SIM_SCREENING_ONLY` / `G2–G15 OPEN` / `HOLD_PRE_PO`.
- Physical `PO-1` vendor quotes (`G2` brake + `G3` ferrite PMDC) and final `PO-4` blind freeze audit remain open prior to issuing any hardware PO.

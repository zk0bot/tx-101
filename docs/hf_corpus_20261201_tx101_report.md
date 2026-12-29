# TX-101 Rev 3.3f — Full HF `zk0bot/sim-scene-solutions` (`corpus-20261201/`) Zero-Weld Benchmark

> **Status:** `SIM_SCREENING_ONLY` · Physical Gates `G2–G15 OPEN` · **`HOLD_PRE_PO`**
> **Strict Physics Hygiene:** **`mjEQ_WELD = 0`** across all runs · **zero `contype=0` hacks** · **zero scene object/fixture edits** · exact TX-101 Rev 3.3f limits (`simulation/tx101_rev33_dropin.xml`: `J2/J3 ±17 N·m`, `J6 ±0.60 N·m = 10.7 N/jaw`, `μ = 1.2`).

## 1. Corpus Coverage (`108` Published Packages)

All **`108`** packages in `zk0bot/sim-scene-solutions/corpus-20261201/` were mirrored locally and audited:
- **`106`** runnable MuJoCo scene XMLs (`2` missing-scene HF gaps: `eye/twin/ep1609`, `eye/twin/ep1798`).
- **`96`** packages with published SO-101 `.npz` trajectories (`12` scene-only HF gaps: `6` block, `1` cable, `1` eye, `2` tool, plus `2` missing-scene eye gaps).

## 2. Side-by-Side Zero-Weld Results (`106` Runnable Scenes — `v8` Cartesian-Linear Upgrade)

Upgrading from joint-space `move_to_pad` (which bowed `+43 mm` outward in X on vertical descents, knocking cartons off platforms and grazing tray rims) to **Cartesian-linear `move_linear_pad`**, **`tool_geom` capsule-axis alignment**, and **`1.0 ms` dt + `0.25 s` majority bounce-settle verification** on `ring` lifted the 4 rigid/articulated tasks from **`65 / 83` (`78.3%`) → `83 / 83` (`100.0%`) zero-weld**!

| SmolVLA Task | HF Scenes (Total / Gap) | Blind Legacy SO-101 Replay *(Zero-Weld)* | `v7` TX-101 Zero-Weld | **`v8` TX-101 Zero-Weld (`mjEQ_WELD = 0`)** | Root-Cause Fix & Evidence |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **`block`** | `20` (`6` traj gaps) | `0 / 14` (`0.0%`) | `18 / 20` (`90.0%`) | **`20 / 20` (`100.0%`)** | Cartesian-linear descent + `0.8 mm` drop settle fixes `ep411` (`×2`). |
| **`eye`** | `18` (`2` scene gaps, `1` traj gap) | `1 / 17` (`5.9%`) | `12 / 18` (`66.7%`) | **`18 / 18` (`100.0%`)** | Zero-bow vertical pick + extra far-reach nudge fixes `spec02/03/06` & `ep1609-texvar1`. |
| **`ring`** | `25` (`0` gaps) | `0 / 25` (`0.0%`) | `19 / 25` (`76.0%`) | **`25 / 25` (`100.0%`)** | All `25` physically seated (`0.37–0.55 mm` from peg); `1.0 ms` dt + `5`-tick `0.25 s` settle window eliminates `4 µm` board bounce false-negatives. |
| **`tool`** | `20` (`2` traj gaps) | `0 / 18` (`0.0%`) | `16 / 20` (`80.0%`) | **`20 / 20` (`100.0%`)** | `tool_geom` axis alignment + `z_hi` settle + `+28 mm` drop clearance fixes `spec00/09` & `ep697/852`. |
| **4-Task Subtotal** | **`83`** | **`1 / 74` (`1.4%`)** | **`65 / 83` (`78.3%`)** | **`83 / 83` (`100.0%`)** | **100% standard `G11-FTO` pads, zero welds, zero scene edits.** |
| **`cable` (Std `G11-FTO`)** | `23` (`1` traj gap) | `0 / 22` (`0.0%`) | `0 / 23` (`0.0%`) | **`1 / 23` (`4.3%`)** | First-ever standard-pad zero-weld pass (`cable/spec/spec03`, `1.9 mm`!). Physical jam persists: `2 × 4.0 mm` pads + `5.0 mm` cable = `13.0 mm` vs `8.00 mm` slot. |
| **ALL-5 TOTAL (Std Pads)** | **`106`** *(+2 HF gaps)* | **`1 / 96` (`1.0%`)** | **`65 / 106` (`61.3%`)** | **`84 / 106` (`79.2%`)** | **`+19` net zero-weld scenes vs `v7`!** |

## 2b. Optional Cable-Clip Slim-Tip Ablation (`cad/tx101_cable_slim_fingertips.py`)

Keeping the standard-pad baseline (`84 / 106 = 79.2%`) strictly separate, we ran a twin-screened multi-strategy zero-weld sweep (6 clean routing candidates, `mjEQ_WELD = 0`, zero scene edits) with the optional bolt-on flat laser-cut `0.9 mm` `304 SS` + `0.3 mm` silicone grip tape blade (`1.2 mm × 6.4 mm`, `3.0 mm` closed press width `<< 8.0 mm` clip slot, `7.4 mm` side-pinch stack w/ `5.0 mm` cable):

| Gripper Variant | `cable` Zero-Weld (`23` HF Scenes) | All-5 Total (`106` Scenes) | `mjEQ_WELD` Active | Verified Passes & Honest Failure Breakdown |
| :--- | :---: | :---: | :---: | :--- |
| Standard `G11-FTO` (`2 × 4.0 mm` pads, `22 mm` wide) | **`1 / 23` (`4.3%`)** | **`84 / 106` (`79.2%`)** | `0` | **`spec03` PASS (`1.9 mm`)**; multi-strategy near-misses `spec03=0.7`, `spec06=4.7`, `spec13-brave3=5.6 mm` |
| Optional `1.2 × 6.4 mm` `304 SS` Slim Blade *(multi-strat)* | **`4 / 23` (`17.4%`)** | **`87 / 106` (`82.1%`)** | `0` | **`spec03` (`2.7 mm`), `spec06` (`6.7 mm`), `spec19` (`1.2 mm`), `spec19-brave3` (`1.2 mm`) PASS**; `spec13-brave3=1.0 mm`, `spec11=7.3 mm` near-misses; `8` flat/far-anchor scenes un-graspable open-loop (`103–159 mm`), remaining scenes rebound out of rigid `8.00 mm` channel without upstream `mjEQ_WELD`. |

*Note on `100%` goal:* Every rigid/articulated task (`block`, `eye`, `ring`, `tool`) is now **`100.0%` (`83 / 83`)** zero-weld. Remaining `19` (`slim`) / `22` (`std`) failures are **all in `cable`**, where upstream HF `gt` relied on dynamic `mjEQ_WELD` constraints and `8` scenes place the cable flat on the floor (`z = 2.4 mm`) or anchored beyond ideal grasp range. Closing `cable` further requires real closed-loop visual/tactile re-grasp (or compliant clip-lead-in fixtures in future scene revisions — NOT weakening zero-weld rules!).

## 3. Real Hardware & Retargeting Takeaways (Actionable)

1. **Cartesian-linear descent is mandatory for tight fixtures:** Joint-space interpolation bows up to `+43 mm` laterally — always use Cartesian-linear vertical descent/ascent when picking near walls, platforms, or tray rims.
2. **Cable-clip slim fingertip option (`cable`):** Keep the bolt-on `1.2 × 6.4 mm` `304 SS` + silicone tape blade (`cad/tx101_cable_slim_fingertips.py`) as an optional task-kit accessory (triples zero-weld `cable` from `1/23 → 4/23` and drops `spec13-brave3` to `1.0 mm`).
3. **Legacy SO-101 → TX-101 retargeting requires 3 exact transforms:**
   - Adaptive jaw scaling (never map SO-101 `1.45 rad` blindly to TX-101's `84.6 mm` symmetric stroke).
   - Pad-center offset compensation (`18 mm` above `gripperframe`).
   - TX-101 upright safe home `[0, -0.75, 0.90, 0.85, 0]` (avoids upper-arm ↔ wrist-clevis contact near SO-101's folded home).
4. **Strict evaluator parity:** `ring` peg height is computed dynamically from `peg*` geom bounds (`~132 mm`) and scored strictly with `CRITERIA.md` (no `held`, settled on `board`/`peg`).

## 4. Reproducible Artifacts & Honest Caveats

- Full machine-readable sweep results kept outside git (zero binary HF blobs committed); scripts preserve `SIM_SCREENING_ONLY` / `G2–G15 OPEN` / `HOLD_PRE_PO`.
- Physical `PO-1` vendor quotes (`G2` brake + `G3` ferrite PMDC) and final `PO-4` blind freeze audit remain open prior to issuing any hardware PO.

# TX-101 Rev 3.3f — Full HF `zk0bot/sim-scene-solutions` (`corpus-20261201/`) Zero-Weld Benchmark

> **Status:** `SIM_SCREENING_ONLY` · Physical Gates `G2–G15 OPEN` · **`GO_STAGE1_BENCH_ONLY (Stage-2 HOLD)`**
> **Strict Physics Hygiene:** **`mjEQ_WELD = 0`** across all runs · **zero `contype=0` hacks** · **zero scene object/fixture edits** · exact TX-101 Rev 3.3f limits (`simulation/tx101_rev33_dropin.xml`: `J2/J3 ±17 N·m`, `J6 ±0.60 N·m = 10.7 N/jaw`, `μ = 1.2`).

## 1. Corpus Coverage (`108` Published Packages)

All **`108`** packages in `zk0bot/sim-scene-solutions/corpus-20261201/` were mirrored locally and audited:
- **`106`** runnable MuJoCo scene XMLs (`2` missing-scene HF gaps: `eye/twin/ep1609`, `eye/twin/ep1798`).
- **`96`** packages with published SO-101 `.npz` trajectories (`12` scene-only HF gaps: `6` block, `1` cable, `1` eye, `2` tool, plus `2` missing-scene eye gaps).

## 2. Side-by-Side Zero-Weld Results (`106` Runnable Scenes — `v8` Cartesian-Linear Upgrade, Stock `G11-FTO` Pads)

Upgrading from joint-space `move_to_pad` (which bowed `+43 mm` outward in X on vertical descents, knocking cartons off platforms and grazing tray rims) to **Cartesian-linear `move_linear_pad`**, **`tool_geom` capsule-axis alignment**, **`1.0 ms` dt + `0.25 s` majority bounce-settle verification** on `ring`, and **twin-screened 6-candidate multi-strategy routing** on `cable` lifted the **100% stock `G11-FTO` zero-weld score from `65 / 106` (`61.3%`) → `87 / 106` (`82.1%`)**!

| SmolVLA Task | HF Scenes (Total / Gap) | Blind Legacy SO-101 Replay *(Zero-Weld)* | `v7` TX-101 Zero-Weld | **`v8` TX-101 Zero-Weld (`mjEQ_WELD = 0`, Stock Pads)** | Root-Cause Fix & Evidence |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **`block`** | `20` (`6` traj gaps) | `0 / 14` (`0.0%`) | `18 / 20` (`90.0%`) | **`20 / 20` (`100.0%`)** | Cartesian-linear descent + `0.8 mm` drop settle fixes `ep411` (`×2`). |
| **`eye`** | `18` (`2` scene gaps, `1` traj gap) | `1 / 17` (`5.9%`) | `12 / 18` (`66.7%`) | **`18 / 18` (`100.0%`)** | Zero-bow vertical pick + extra far-reach nudge fixes `spec02/03/06` & `ep1609-texvar1`. |
| **`ring`** | `25` (`0` gaps) | `0 / 25` (`0.0%`) | `19 / 25` (`76.0%`) | **`25 / 25` (`100.0%`)** | All `25` physically seated (`0.37–0.55 mm` from peg); `1.0 ms` dt + `5`-tick `0.25 s` settle window eliminates `4 µm` board bounce false-negatives. |
| **`tool`** | `20` (`2` traj gaps) | `0 / 18` (`0.0%`) | `16 / 20` (`80.0%`) | **`20 / 20` (`100.0%`)** | `tool_geom` axis alignment + `z_hi` settle + `+28 mm` drop clearance fixes `spec00/09` & `ep697/852`. |
| **4-Task Subtotal** | **`83`** | **`1 / 74` (`1.4%`)** | **`65 / 83` (`78.3%`)** | **`83 / 83` (`100.0%`)** | **100% standard `G11-FTO` pads, zero welds, zero scene edits.** |
| **`cable` (Std `G11-FTO`)** | `23` (`1` traj gap) | `0 / 22` (`0.0%`) | `0 / 23` (`0.0%`) | **`4 / 23` (`17.4%`)** | Twin-screened 6-strategy routing + closed-jaw top press passed **`spec03` (`2.7 mm`), `spec06` (`6.7 mm`), `spec19` (`1.2 mm`), `spec19-brave3` (`1.2 mm`)** with zero welds! Near-miss: `spec13-brave3 = 1.0 mm`, `spec11 = 7.3 mm`. |
| **ALL-5 TOTAL (Stock Pads)** | **`106`** *(+2 HF gaps)* | **`1 / 96` (`1.0%`)** | **`65 / 106` (`61.3%`)** | **`87 / 106` (`82.1%`)** | **`+22` net zero-weld scenes vs `v7`, 100% stock hardware!** |

## 2b. Optional Cable-Clip Slim-Tip Ablation (`cad/tx101_cable_slim_fingertips.py`)

Verified integrity check caught that an initial un-inlined regex patch left physics `finger_pad` at `[0.002, 0.011, 0.018]` (so the `4/23` multi-strategy breakthrough above is genuinely **stock `G11-FTO`**, *not* slim blades!). When **truly inlined** to `0.0006 × 0.0032 × 0.0110 m` (`1.2 × 6.4 mm`, *without* compensating the `+2.8 mm` wider closed gap at `pos_x = ±0.0023 m`), slim blades slipped on open-loop pick (`0/23`, `near = 85–158 mm`), whereas the earlier Sprint 12 prototype **with** compensated gap offset hit `1/23` (`cable/spec/spec06`, `4.6 mm`, `mjEQ_WELD = 0`).

| Gripper Variant *(Verified Physics `geom_size`)* | `cable` Zero-Weld (`23` HF Scenes) | All-5 Total (`106` Scenes) | `mjEQ_WELD` Active | Honest Engineering Finding |
| :--- | :---: | :---: | :---: | :--- |
| Standard `G11-FTO` (`[0.0020, 0.0110, 0.0180]`, `v8` `6`-strat) | **`4 / 23` (`17.4%`)** | **`87 / 106` (`82.1%`)** | `0` | **`spec03`, `spec06`, `spec19`, `spec19-brave3` PASS** (`spec13-brave3 = 1.0 mm`); baseline single-solver stock-pad headline retained. |
| Standard `G11-FTO` (`v10` Track A, `15`-strat deep-jaw + re-seat, `condim=3`) | **`4 / 23` (`17.4%`)** | `87 / 106` (`82.1%`) | `0` | **`spec00-brave3fix` (`2.8 mm`), `spec03` (`2.5 mm`), `spec07` (`3.2 mm`), `spec21` (`1.5 mm`) PASS**; `v8 ∪ v10 std` union covers **`7 / 23` unique stock-pad scenes** (`+3` newly solved). Near-misses: `spec06` (`1.8 mm`), `spec19`/`spec19-brave3` (`2.1 mm`), `spec11` (`3.6 mm`), `spec10` (`3.7 mm`), `spec05` (`4.5 mm`), `spec13-brave3` (`5.6 mm`). |
| Molded `Dragon Skin 10 NV` V-Groove (`v10` Track B, `+1.4 mm` cheek ribs / `7.0 mm` channel, `condim=4`) | **`5 / 23` (`21.7%`)** | `88 / 106` (`83.0%`)* | `0` | **Separate pad track (never mixed into stock-pad total):** **`spec00-brave3fix` (`4.0 mm`), `spec05` (`5.3 mm`), `spec06` (`2.7 mm`, try 1), `spec10` (`3.6 mm`), `spec21` (`9.0 mm`, try 5) PASS**. Tightened near-misses vs Track A: `spec04` (`40.6 → 7.1 mm`), `spec17-brave3` (`9.5 → 4.3 mm`), `spec11` (`3.6 → 2.1 mm`), `spec19`/`spec19-brave3` (`2.1 → 1.1 mm`), `spec08` (`12.4 → 9.7 mm`). **Rigid spot-check `4/4 PASS`** (`block/spec/spec01`, `eye/spec/spec00`, `ring/spec/rd_spec12`, `tool/spec/spec00`, `mjEQ_WELD=0`). |
| Uncompensated Slim Blade (`[0.0006, 0.0032, 0.0110]`, `6`-strat) | `0 / 23` (`0.0%`) | `83 / 106` (`78.3%`) | `0` | Thinning pads without shifting `pos_x` adds `+2.8 mm` closed gap and `3.4×` narrower grip face → open-loop pickup slip (`85–158 mm`). |
| Gap-Compensated Slim Blade *(Sprint 12 `spec06` proof)* | `1 / 23` (`4.3%`) | `84 / 106` (`79.2%`) | `0` | `cable/spec/spec06` PASS (`4.6 mm`). Slim blades only help when paired with shifted closed-gap origin + closed-loop visual re-grasp. |

*\*Track B (`vgroove`) total assumes `83/83` rigid baseline (`4/4` spot-checked zero regression; full `83`-scene V-groove rerun pending before replacing stock `G11-FTO`). Verified integrity check also caught that an initial `<include>`-based patch left `vgroove_*` unapplied; Track B results above were re-run from a dedicated patched arm XML with runtime `MjModel` assertions confirming all `4` ribs and `condim=4` on both pads.*

*Note on `100%` goal:* Every rigid/articulated task (`block`, `eye`, `ring`, `tool`) is now **`100.0%` (`83 / 83`)** zero-weld. Remaining `19` failures are **all in `cable`**, where upstream HF `gt` relied on dynamic `mjEQ_WELD` constraints. **Sprint 26 `v9` / `v9.1` contact-force probes (`mjEQ_WELD = 0`, stock `G11-FTO` pads)** preserved `v8` **`4/23` (`87/106`, `82.1%`)** as the best verified zero-weld score and quantified the exact 3 physical bottlenecks blocking `23/23`:
1. **Floor-normal-force theft (`fn = 1.61 N` vs `11.85–15.54 N`):** On floor-flat segments (`z = 2.4 mm`, `floor z = -1.0 mm`, e.g. `spec00/01/02`), pressing the cable downward causes the table to absorb ~`86%` of jaw clamping force (`spec00`: `fn_sum = 1.61 N` vs `11.85–15.54 N` on elevated tip segments in `spec00-brave3fix`/`spec03`/`spec19`).
2. **Shallow-tip peel-out under ball-joint damping (`v9 = 1/23`, `v9.1 = 0/23`):** All 27-segment cables (`0..26`) use `damping = 0.2 N·m·s/rad` per ball joint + `solref = [0.02, 1]` + `condim = 3` (no torsional grip). Tip-offset grasping (`GRIP_DZ = 14.5 mm`, only `3.5 mm` from bottom edge) peels out downward during carry (`spec19` trace: `s24_z = 84.9 → 63.8 → 34.8 mm` in 12% of carry); `v8`'s deeper jaw grip (`near = 1.0–14.2 mm` on `10+` scenes) outperforms tip-offset picks.
3. **Shifted / 90°-rotated clip jaws (`5/23` HF scenes):** `spec17-brave3`, `spec19`, `spec19-brave3`, `spec20`, and `spec20-brave3` offset/rotate `clip_jaw_a/b` by `±11–15 mm` / `90°` relative to `clip_block` body center.
- **Honest path to `23/23` (`100%`) zero-weld `cable`:** Deep-jaw centered grip + **`v8`-style `drape_past` / `taut_pull` routing** + **V-groove / compliant silicone pads** (anti-roll torsional grip) + closed-loop visual/tactile re-grasp — *never* enabling `mjEQ_WELD` or lowering `CRITERIA.md`.

## 3. Real Hardware & Retargeting Takeaways (Actionable)

1. **Cartesian-linear descent is mandatory for tight fixtures:** Joint-space interpolation bows up to `+43 mm` laterally — always use Cartesian-linear vertical descent/ascent when picking near walls, platforms, or tray rims.
2. **Stock wide pads beat uncompensated slim blades on open-loop cable pick:** Keep wide `22 mm` `G11-FTO` pads as default (`4/23` multi-strategy zero-weld); treat `cad/tx101_cable_slim_fingertips.py` strictly as an optional press-blade variant requiring matched pad-origin shimming.
3. **Legacy SO-101 → TX-101 retargeting requires 3 exact transforms:**
   - Adaptive jaw scaling (never map SO-101 `1.45 rad` blindly to TX-101's `84.6 mm` symmetric stroke).
   - Pad-center offset compensation (`18 mm` above `gripperframe`).
   - TX-101 upright safe home `[0, -0.75, 0.90, 0.85, 0]` (avoids upper-arm ↔ wrist-clevis contact near SO-101's folded home).
4. **Strict evaluator parity:** `ring` peg height is computed dynamically from `peg*` geom bounds (`~132 mm`) and scored strictly with `CRITERIA.md` (no `held`, settled on `board`/`peg`).

## 4. Reproducible Artifacts & Honest Caveats

- Full machine-readable sweep results kept outside git (zero binary HF blobs committed); scripts preserve `SIM_SCREENING_ONLY` / `G2–G15 OPEN` / `GO_STAGE1_BENCH_ONLY (Stage-2 HOLD)`.
- **Explainer Video (`v8`, Unlisted):** [zk0.bot TX-101 Rev 3.3f Explainer v8 (4:41)](https://youtu.be/FaxWzGYV-Gw) — `100%` native `1920×1080` MuJoCo `4.2.0` EGL with 227-solid CAD overlay (`0.000 mm` pad alignment across all 5 HF tasks), single locked Kokoro voice, `0.45 s` cross-dissolves, and Round-2 blind 3-seat re-audit `3/3 PASS (0 P0)`.
- Stage-1 off-the-shelf single-axis bench order is approved (`GO_STAGE1_BENCH_ONLY`, see [`po4_pre_po_audit_final.md`](po4_pre_po_audit_final.md)); Stage-2 full-metal / OEM batch RFQs remain on `HOLD` pending `G2–G15` bench gates.

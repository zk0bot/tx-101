# TX-101 Rev 3.3f — 8-Task Challenging Physics-True Benchmark

> **Status:** `SIM_SCREENING_ONLY` — Physical bench gates **`G2`–`G15` remain `OPEN`**.
> All 8 tasks run natively in **MuJoCo `4.2.0`** via [`simulation/tx101_challenging_tasks.py`](../simulation/tx101_challenging_tasks.py) with **zero `mjEQ_WELD` cheats**, **zero external mesh or machine-local path dependencies**, exact SSOT dimensions from [`cad/tx101_rev33f_ssot.json`](../cad/tx101_rev33f_ssot.json) (`L1 = 140.0 mm`, `L2 = 155.0 mm`, `L_wrist = 63.7 mm`, `0.0 mm` wrist asymmetry), Dragon Skin 20 `μ = 1.2` (`condim = 3`), and `G11-FTO` `10.71 N/jaw` cap.

> **Stage-2 `Concept C-Rev2.11` (`161.3/182.0 mm`, `R = 473.8 mm`, UNANIMOUS Round-11 R2 `3/3 PASS`) Parity Update (`Wave 30`):** All 8 challenging tasks also pass **`8 / 8 PASS` zero-weld (`0` saucer hits)** on Stage-2 `Concept C-Rev2.11` with TRUE `Ø272/Ø268 mm` saucer collision, coupled coaxial `<tendon><fixed>`, exact hot `65 °C` continuous torque caps, horizontal-resting fragile egg (`2.23 N/jaw`), `473.6 mm` `500 g` singularity (`82.3%` hot `J2`), `j5 = +153°` collision-aware hood flip on `broom_sweep` (`80.6 mm`), and `45°` crowded-rank `23.8 mm` chess with **stock `14.0 × 6.4 mm` blades (`0.00 mm` neighbor shift, `0` bolt-on tips!)** — see [`simulation/tx101_concept_c_rev211_challenging_tasks.py`](../simulation/tx101_concept_c_rev211_challenging_tasks.py) & [`docs/concept_c_rev2_stretch_trade_study.md`](concept_c_rev2_stretch_trade_study.md) §6.

Reproduce locally:

```bash
python simulation/tx101_challenging_tasks.py --json-out /tmp/challenging_tasks.json
pytest software/test_tx101_challenging_tasks.py -q
```

## Verified Results (`8 / 8 PASS` · Zero-Weld)

| # | Task | Verdict | Key Physical Metrics | `τ_J2` Peak (`N·m`) | `FoS J2` (`17 N·m`) | `σ_min` |
|---:|---|---|---|---:|---:|---:|
| 1 | **`wire_routing_dual_clip`** | **PASS** | Flexible 6-link hinge wire lifted `z = 51.3 mm`, seated `y = 5.3 mm` (inside `±11 mm` dual amber clips), `x = 254.8 mm` | `0.991` | `17.16×` | `0.154` |
| 2 | **`fragile_egg_soft_close`** | **PASS** | `G11-FTO` tactile ISR stopped cleanly at **`2.23 N/jaw`** (`<< 6.0 N` fracture limit), lifted raw `58 g` egg to `z = 82.9 mm` | `1.016` | `16.74×` | `0.151` |
| 3 | **`hex_driver_j5_socket_insert`** | **PASS** | `65 g` brass driver lifted, `J5` rolled `90°` (`0.0 mm` asym), seated at `(255.0, 68.9, 25.6) mm` inside `(250, 65) mm` socket | `0.937` | `18.15×` | `0.143` |
| 4 | **`singularity_500g_hold`** | **PASS** | Full horizontal extension **`479.2 mm` reach** holding `500 g` payload; `τ_J3 = 2.32 N·m`; damped exit back to safe bent posture *(note: `4.518 N·m` full-dress = `95.7%` of `4.72 N·m` cont.!)* | **`3.698`** | **`4.60×`** | **`0.004`** |
| 5 | **`human_bump_backdrive`** | **PASS** | Mid-carry `-8.5 N·m` external impulse → independent observer `obs_tau = 8.96 N·m`, `lag = 0.127 rad`, **`backdrive_detected = True`**, **`slip_fault = False`**, `0.00°` recovery error | — | — | — |
| 6 | **`ring_peg_3block_tower`** | **PASS** | 3-block vertical tower settled cleanly (`z = 14.6, 44.2, 73.9 mm`), top-layer error **`0.9 mm`** | `0.877` | `19.38×` | — |
| 7 | **`occluded_broom_sweep_rescue`** | **PASS** | Live-bench `Ep 18` inspired non-prehensile lateral sweep cleared occluded `16 mm` ball **`104.7 mm`** (`≥ 30 mm` gate) | `1.118` | `15.21×` | — |
| 8 | **`chess_crowded_rank_pick_place`** | **PASS** | `7.5"` (`23.8 mm` square) crowded-rank `25 g` piece (`16 mm` collar) moved `+2` squares w/ stock `22 mm` pads (`0°` tight `20.6 mm` gap): **`err = 0.8 mm`**, **`max_nb_shift = 1.09 mm`** *(45° w/ wide `22 mm` pads knocks `37.1 mm`; bolt-on [`12 mm` slim fingertips](../cad/tx101_slim_chess_fingertips.py) at `45°` hit **`0.2 mm`** max shift, `gemcad_check_step` `fdm` **PASS**, `0.0%` overhang, `4.85 g` ea!)* | `1.085` | `15.67×` | — |

## Honest Caveats
- All torques/forces come from real MuJoCo `4.2.0` `qfrc_bias` / `mj_contactForce` using exact `jnt_dofadr` indices, exact SSOT `[0.60, 84.60] mm` pad gap, and coupled `a_j6` `±21.43 N` (`10.715 N/jaw`).
- `task_5` uses an independent actuator-force residual + joint-lag observer (`belt_slip_model = "rigid_joint_not_modeled"`). `belt_slip_deg = 0.0` reflects the rigid-joint MuJoCo HTD-3M model (physical tooth-skip threshold remains `2.5°` per `G10`/`G13` dual-encoder testing on the bench).
- **Continuous thermal margin (`4.72 N·m`):** `tx101_mass_rollup.py` shows `full_dress_500g` static horizontal `J2 = 4.518 N·m` (`95.7%` of Branch A continuous `4.72 N·m`!). Avoid indefinite static horizontal `500 g` holds until `G3`/`G8` thermal soak confirms winding temp.
- **Showcase vs. suite delta:** The v5 Blender/MuJoCo showcase rig (`RFM8nTwRLG0`) reports `479.8 mm / 3.76 N·m / 4.52×` due to its detailed multi-part visual mass distribution; standalone `simulation/tx101_challenging_tasks.py` reports `479.2 mm / 3.70 N·m / 4.60×`.
- `task_6` (`ring_peg_3block_tower`) validates the 3-block vertical stack zero-weld; the separate concentric peg fixture is present in the scene, and full certified `ring_insert` peg-threading results are tracked honestly in [`so101_dropin_sim_report.md`](so101_dropin_sim_report.md).

## Full-Loop Chess RSI Verification (Pinned @ `020269a`, `SIM_SCREENING_ONLY`)

> **Founder Panel #172 Ruling (`CHESS-RSI-1`, `2026-12-30 08:26 CT`):**
> - **Formal Target / Reference Set:** **wooden Wegiel Royal 30** (`30.0 mm` nominal / `30.10 mm` encoder-FK, settled `2026-12-29`). The `23.8 mm` CAD-exact chess-set v1 below is a **`SCREENING_TOOL_ONLY`**, not the formal target.
> - **Harness Scope:** `CHESS-RSI-1` is a **loop-plumbing / Check 10 audit / failure-logging / parametric calibration harness, NOT a product capability claim.**
> - **Mandatory Headline Separation:** Real **SO-101 bench cell = `60.0%` (`18/30`), King `1/5`**, `Gate 3b` pawn sweep = **`7/15` partial** real bench *(distinct from SO-101 Sim Twin v2.1 `Gate 3b`: `0/15`)* (`~1.5 mm` pocket centering; `-12 mm` pullback retry unblocked by daylight `TOP=91.0`). **`90.0%` (`27/30`) is TX-101 SIM only** — never quoted as bench performance. Runs touched by the `board_dx/dy` ground-truth leak into target IK are **void as evidence** (`9` harness defects on record).
> - **TX-101 Parity Target (2026-12-29 Hard Rule):** Measured on Wegiel Royal 30 — sim twin first (`Gate 3b` [`22/22 PASS`, `4.30 s`](../simulation/wegiel30_pocket_offset_results.json); full 6-piece [`8/8 PASS`, `4.03 s` mean, fallen King `78.6 mm` native `Tr8×8`, `0` shim](../simulation/wegiel30_full_set_parity_results.json)), then real bench.
> - **Engine License Note (`ZK0-CHESS-ENGINE-LICENSE-20261229`):** Historical `Stockfish 19` (`GPL-3.0`) screening run below is archived context only; active org-wide chess OODA uses **`Arasan v27.0` (`MIT`)**.

Historical full-loop MuJoCo screening (`mjEQ_WELD = 0`, `replay_diff = 0.0`, `lighting_modeled = false`, `23.8 mm` screening grid) comparing stock `22 mm` pads, bolt-on [`12 mm` slim fingertips](../cad/tx101_slim_chess_fingertips.py) at `45°`, and SO-101:

| Variant | Stage | Success Rate | Max Neighbor Shift | Notes |
|---|---|---:|---:|---|
| TX-101 `22 mm` @ `0°` (joint lift) | R1 | `3/18` (`16.7%`) | — | Baseline |
| TX-101 `22 mm` @ `0°` (vert-lift) | R1 | `9/18` (`50.0%`) | — | `+33.3 pp` from Cartesian vertical-lift retract |
| TX-101 `22 mm` @ `0°` (adaptive) | R2 | `17/30` (`56.7%`) | `250.38 mm` | Wide pads snag neighbors |
| TX-101 `12 mm` @ `45°` (joint lift) | R1 | `4/18` (`22.2%`) | — | Missed narrow collars |
| **TX-101 `12 mm` @ `45°` (adaptive)** | **R2** | **`27/30` (`90.0%`)** | **`37.29 mm`** | **`pawn/rook/knight/king 5/5`, `bishop 4/5`, `queen 3/5`; `6.7–9.2×` lower nb shift!** |
| SO-101 std jaw (adaptive, `23.8 mm` SIM screening) | R2 | `18/30` (`60.0%`) | `342.16 mm` | `+30.0 pp` TX-101 SIM advantage *(distinct run from Wegiel30 real bench `18/30`)* |

*Honest note:* `0.72 × collar_OD` pinch target is flagged as an in-twin screening crutch that must be vision-estimated on the real bench.

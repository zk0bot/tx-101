# TX-101 Rev 3.3f — 8-Task Challenging Physics-True Benchmark

> **Status:** `SIM_SCREENING_ONLY` — Physical bench gates **`G2`–`G15` remain `OPEN`**.
> All 8 tasks run natively in **MuJoCo `4.2.0`** via [`simulation/tx101_challenging_tasks.py`](../simulation/tx101_challenging_tasks.py) with **zero `mjEQ_WELD` cheats**, **zero external mesh or machine-local path dependencies**, exact SSOT dimensions from [`cad/tx101_rev33f_ssot.json`](../cad/tx101_rev33f_ssot.json) (`L1 = 140.0 mm`, `L2 = 155.0 mm`, `L_wrist = 63.7 mm`, `0.0 mm` wrist asymmetry), Dragon Skin 20 `μ = 1.2` (`condim = 3`), and `G11-FTO` `10.71 N/jaw` cap.

Reproduce locally:

```bash
python simulation/tx101_challenging_tasks.py --json-out /tmp/challenging_tasks.json
pytest software/test_tx101_challenging_tasks.py -q
```

## Verified Results (`8 / 8 PASS` · Zero-Weld)

| # | Task | Verdict | Key Physical Metrics | `τ_J2` Peak (`N·m`) | `FoS J2` (`17 N·m`) | `σ_min` |
|---:|---|---|---|---:|---:|---:|
| 1 | **`wire_routing_dual_clip`** | **PASS** | Flexible 6-link hinge wire lifted `z = 51.2 mm`, seated `y = 9.2 mm` (inside `±11 mm` dual amber clips), `x = 264.0 mm` | `0.991` | `17.16×` | `0.154` |
| 2 | **`fragile_egg_soft_close`** | **PASS** | `G11-FTO` tactile ISR stopped cleanly at **`2.22 N/jaw`** (`<< 6.0 N` fracture limit), lifted raw `58 g` egg to `z = 82.9 mm` | `1.016` | `16.74×` | `0.151` |
| 3 | **`hex_driver_j5_socket_insert`** | **PASS** | `65 g` brass driver lifted, `J5` rolled `90°` (`0.0 mm` asym), seated at `(255.6, 58.6, 26.5) mm` inside `(250, 65) mm` socket | `0.937` | `18.15×` | `0.143` |
| 4 | **`singularity_500g_hold`** | **PASS** | Full horizontal extension **`479.2 mm` reach** holding `500 g` payload; `τ_J3 = 2.32 N·m`; damped exit back to safe bent posture | **`3.698`** | **`4.60×`** | **`0.004`** |
| 5 | **`human_bump_backdrive`** | **PASS** | Mid-carry `8.5 N·m` external impulse → `lag = 0.127 rad`, **`backdrive_detected = True`**, **`slip_fault = False`**, `0.00°` recovery error | — | — | — |
| 6 | **`ring_peg_3block_tower`** | **PASS** | 3-block vertical tower settled cleanly (`z = 14.6, 44.2, 73.9 mm`), top-layer error **`1.1 mm`** | `0.877` | `19.38×` | — |
| 7 | **`occluded_broom_sweep_rescue`** | **PASS** | Live-bench `Ep 18` inspired non-prehensile lateral sweep cleared occluded `16 mm` ball **`104.5 mm`** (`≥ 30 mm` gate) | `1.118` | `15.21×` | — |
| 8 | **`chess_crowded_rank_pick_place`** | **PASS** | `7.5"` (`23.8 mm` square) crowded-rank `25 g` piece (`16 mm` collar) moved `+2` squares w/ stock `22 mm` pads (`0°` tight `20.6 mm` gap): **`err = 1.0 mm`**, **`max_nb_shift = 0.99 mm`** *(45° w/ wide `22 mm` pads knocks `37.1 mm`; bolt-on [`12 mm` slim fingertips](../cad/tx101_slim_chess_fingertips.py) at `45°` hit **`0.2 mm`** max shift, `gemcad_check_step` `fdm` **PASS**, `0.0%` overhang, `4.85 g` ea!)* | `1.085` | `15.67×` | — |

## Honest Caveats
- All torques/forces come from real MuJoCo `4.2.0` `qfrc_bias` / `mj_contactForce` using exact `jnt_dofadr` indices.
- `belt_slip_deg = 0.0` reflects the rigid-joint MuJoCo HTD-3M model (physical tooth-skip threshold remains `2.5°` per `G10`/`G13` dual-encoder testing on the bench).
- `task_6` (`ring_peg_3block_tower`) validates the 3-block vertical stack zero-weld; the separate concentric peg fixture is present in the scene, and full certified `ring_insert` peg-threading results are tracked honestly in [`so101_dropin_sim_report.md`](so101_dropin_sim_report.md).

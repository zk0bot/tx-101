# TX-101 — Complete Certified SO-101 Drop-In Report (All 55/55 Certified Scenes) & RC2 Reproduction

> **Status:** `SIM_SCREENING_ONLY` — Physical bench gates **`G2`–`G15` remain `OPEN`**. Zero physical hardware claims, zero invented SKUs or prices, and zero external machine-local path dependencies in the repository test suite. See also [`rev3_simplification_and_audit.md`](rev3_simplification_and_audit.md) for the Rev 3.2 blind 4-expert audit & closure log.

## 1. Complete 55/55 Certified SO-101 Scene Sweep (`MuJoCo 4.2.0`, 8 Workers, `240 s` Cap)

Every single scene in the certified SO-101 spec-only register (`certification-merged.json` — **`55 / 55` mapped, `0` missing**) was tested with **`simulation/tx101_so101_dropin.xml`** (zero controller edits, zero modifications to upstream scenes). Wall-clock time: **`755.9 s`**, **`0` wall collisions**, **`0` errors**, **`0` timeouts on all 55 certified scenes**.

### A. Zero-Weld Certified Parity (`35` scenes — real contact physics, `mjEQ_WELD` banned)

| Task Family | Certified Scenes | TX-101 Rev 2.1 `PASS` | `FAIL` | `TIMEOUT` | `wall_hits` | Failure Pattern |
|---|---:|---:|---:|---:|---:|---|
| **`block_stack`** | `13` (`5` nom + `8` var) | **`7 / 13` (`53.8%`)** | `6` | `0` | `0` | All `7` passes have target `X ≤ 0.386 m`. All `6` fails (`spec01/03/07/08/17/18`) have target **`X ∈ [0.393, 0.430] m`** — e.g. `spec03` lifted `cube_b` cleanly (`z: 0.015 → 0.081 m`), reached `[0.418, 0.114]` (`+6 mm` past `[0.412, 0.113]`), and missed inset footprint during far-reach release |
| **`eye_drops_to_basket`** | `15` (`1` nom + `14` var) | **`3 / 15` (`20.0%`)** | `12` | `0` | `0` | Passed `spec00 k1`, `spec03 k3`, `spec08 k6` (`z: 0.107 → 0.177..0.179 m`). `11/12` fails: **`grasp of carton infeasible in all yaw branches`**; `1` (`spec02 k1`): lift failed |
| **`tool_insert`** | `7` (`2` nom + `5` var) | **`1 / 7` (`14.3%`)** | `6` | `0` | `0` | Passed `spec00 k0` (`z: 0.001 → 0.056 m`). **`5/6` fails pinch-lifted cleanly (`z: 0.005 → 0.057..0.065 m`)** and missed final slot drop at `[0.35, 0.06, 0.041]`; `1` (`spec12 k2`): yaw infeasible |
| **Zero-Weld Total** | **`35`** | **`11 / 35` (`31.4%`)** | **`24`** | **`0`** | **`0`** | **Every scene finished cleanly with zero wall collisions & zero welds** |

### B. Weld-Assisted Upstream Executor *(Explicitly Excluded from Zero-Weld Parity)*

| Task Family | Certified Scenes | TX-101 `PASS` | `weld_mode` | `wall_hits` | Note |
|---|---:|---:|---|---:|---|
| **`cable_clip`** | `20` (`spec00..19`, `rev21`) | **`20 / 20` (`100%`)** | **`True`** | `0` | Upstream `v1.1` executor uses weld device (`min face gap ~8 mm > 5 mm cable`) — separated strictly so zero-weld metrics are never inflated |

### C. Bonus Uncertified Stress Test (`ring_insert`, SO-101 Certified `0/20`)

| Task Family | Tested | TX-101 `PASS` | Notable Finding |
|---|---:|---:|---|
| **`ring_insert` (`rev3`, `k=0`)** | `4` (`spec00..03`) | `0 / 4` | `spec00`: `240 s` timeout; **`spec01` (`z: 0.006 → 0.053 m`) & `spec02` (`z: 0.006 → 0.037 m`, `0.5°` tilt!) both pinch-lifted cleanly** — failing only final peg seating servo; `spec03`: grasp/lift failed |

### D. Head-to-Head SO-101 Baseline Check in MuJoCo `4.2.0` (`4` Representative Scenes)

| Scene | Controller | Variant | SO-101 Baseline (`MJ 4.2.0`) | TX-101 Rev 2.1 (`MJ 4.2.0`) | Winner |
|---|---|---:|---|---|---|
| **`block_stack__spec02`** | `frozen` | `k=0` | `FAIL` (`86.0 s`, cube miss) | **`PASS` (`123.1 s`, zero-weld)** | **TX-101** |
| **`tool_insert__spec00`** | `frozen` | `k=0` | `FAIL` (`11.1 s`, drop `z=0.005`) | **`PASS` (`77.9 s`, zero-weld)** | **TX-101** |
| **`eye_drops_to_basket__spec16`** | `rev21` | `k=0` | **`PASS` (`92.4 s`, `z: 0.107→0.191`)** | `FAIL` (`158.7 s`, yaw infeasible) | **SO-101** |
| **`cable_clip__spec00`** *(weld)* | `rev21` | `k=0` | `PASS` (`19.0 s`, `weld=1`) | `PASS` (`30.5 s`, `weld=1`) | Parity *(weld)* |

*(Note: SO-101 originally certified these under MuJoCo `4.0.1`; running both arms side-by-side under `4.2.0` shows TX-101's 4-bar parallel jaw outperforms SO-101 on `block_stack__spec02` and `tool_insert__spec00`, while `eye_drops` yaw feasibility needs Rev 3.3 attention.)*

---

## 2. TX-101 Own Certified RC2 Physics Suite (Fresh MuJoCo `4.2.0` Reproduction)

Re-run in an isolated read-only temp copy of `simulation/`:
- **Branch A `μ=1.2` (`run_rc2_task.py A mu1p2`):** **`5/5` primary PASS + `4/4` strict PASS** (`centre_distance = 2.01 mm`, `no_undo = 0.0 mm`, `Ipk = [0.386, 0.599, 0.643] A`, `0` tail contacts)
- **Branch A `μ=0.5` (`run_rc2_task.py A mu0p5`):** **`5/5` primary PASS + `4/4` strict PASS** (`centre_distance = 2.54 mm`, `no_undo = 0.0 mm`, `Ipk = [0.377, 0.599, 0.641] A`, `0` tail contacts)

---

## 3. Live-Bench Parity Absorbed (`test_tx101_live_bench_parity.py` — `5/5 PASS`)

Grounded in published `zk0bot/so101-popos-community-v3` field notes:
- **`DEFAULT_REST_ACTION` (`shoulder_lift = -90.0°`):** `≥ 9.5°` headroom inside TX-101 `J2` limits (`-105°..+100°`), zero false `G12` keepout trip.
- **Active `Z0–Z3` zone reachability:** all 4 live bench zones (`Z0_upper_center`, `Z1_center`, `Z2_inner_right`, `Z3_inner_left`) reached `< 15 mm` IK error.
- **`Ep 18` `broom_sweep_tight` self-rescue:** lateral sweep pushes occluded `16 mm` ball `≥ 2.7 cm` sideways at `LIVE_SURFACE_Z = -0.015 m` without floor crush.
- **`Ep 20` `weigh_place`:** `SoftCloseStateMachine` stops immediately on piezo touch, classifies `soft_compliant` (`≤ 2.5 N`), and maps `32 mm` ball cleanly inside parallel jaw stroke.
- **`cam_staleness_by_camera` (`ep >= 21` schema):** hardened `summarize_camera_staleness_percentiles` in `tx101_dataset_guard.py` (length/key validation, seen-set duplicate detection, `loop_hz`-derived thresholds).

---

## 4. Dual-Encoder Belt-Slip & Back-Driving Telemetry (Exact Tooth-Pitch Corrected)

Per Blind Audit Seat 2 correction, exact single-tooth jump angles at the joint side are:
- `tx101.r1_slip_rad` (`J1` `60T` HTD-3M): **`6.0°`/tooth** (`> 2.5°` trip)
- `tx101.r2_slip_rad` (`J2` `72T` HTD-3M): **`5.0°`/tooth** (`> 2.5°` trip)
- `tx101.r3_slip_rad` (`J3` coaxial `48T`: **`7.5°`/tooth**, elbow `24T`: **`15.0°`/tooth**; legacy RC2 `36T`: `10.0°`/tooth — **all strictly `> 2.5°` trip**)

Any residual `> 2.5°` triggers `tx101.slip_fault = True` + `episode_quarantined = True` (`"belt_slip"`). Compliant bumps with zero tooth slip flag `tx101.backdrive_detected = True` (`|qfrc_applied| > 1.5 N·m` or lag `> 0.12 rad`, excluding `qfrc_constraint` & gated off during `stall_fault`) **without quarantining**, so the VLA policy can yield and recover.

---

## 5. Rev 3.3 Reach-Balanced Kinematic Candidate (`tx101_rev33_dropin.xml`) — `11/35 → 21/35` Zero-Weld Jump

> **Candidate Notice:** `simulation/tx101_rev33_dropin.xml` is a **Rev 3.3 kinematic candidate** (`L1 = 126.0 mm`, `L2 = 140.0 mm`, `L_wrist = 46.0 mm`, `Z_pad = -60 mm`, `gripperframe = -78.0 mm`, `asym = 0.0 mm`). Rev 2.1 `simulation/tx101_so101_dropin.xml` is kept untouched for A/B regression diffs until matching Rev 3.3 CAD geometry and RC2 `H1`/`H3` crash/endurance checks are re-verified.

Root cause of Rev 2.1's `eye_drops_to_basket` failure (`11/12` `"yaw infeasible"`): pure Euclidean geometry. At `z = 0.1075 m`, TX-101's straight-down inline wrist put `J4` **`5.3 mm` outside** `L1 + L2 = 251 mm` (`d_w = 256.3 mm`). Balancing **`+10 mm` `L1`, `+5 mm` `L2`, and a compact `46 mm` wrist** (keeping `asym = 0.0 mm`!) immediately unlocked both elevated grasps and far-reach stacking.

Swept across **all `35 / 35` zero-weld certified SO-101 scenes** (`MuJoCo 4.2.0`, 10 workers, `318.1 s`, `0` timeouts):

| Task Family | Certified | Rev 2.1 (`116/135/61/-80`) | **Rev 3.3 (`126/140/46/-60`)** | Delta | Scene Flips & Remaining Pattern |
|---|---:|---:|---:|---:|---|
| **`block_stack`** | `13` | `7 / 13` (`53.8%`) | **`8 / 13` (`61.5%`)** | **`+1`** | Gained `spec03`, `spec08`; lost `spec09` (`z: 0.015→0.080 m`, missed final stack). `spec10/11/13/16` finished in **`11.4–14.7 s`**! Remaining `5` fails (`spec01/07/09/17/18`) all lifted cleanly |
| **`eye_drops_to_basket`** | `15` | `3 / 15` (`20.0%`) | **`13 / 15` (`86.7%`)** | **`+10`** | Gained `spec01/02/06/07/09/11/14/16/17/19`! Only `spec12` & `spec15` remain `"grasp of carton infeasible in all yaw branches"` |
| **`tool_insert`** | `7` | `1 / 7` (`14.3%`) | `0 / 7` (`0.0%`) | `-1` | `5/6` runnable scenes pinch-lifted cleanly (`z: 0.005→0.053..0.066 m`, missed `[0.35, 0.06, 0.041]` slot); `spec12` yaw infeasible; `spec00` hit upstream `frozen refcore.py` string-arg bug (`ufunc 'matmul' dtype('<U1')`) |
| **Zero-Weld Total** | **`35`** | **`11 / 35` (`31.4%`)** | **`21 / 35` (`60.0%`)** | **`+10` (`+28.6 pts`)** | **`0` timeouts, `0` welds** |

*Note: Weld-assisted `cable_clip` (`20/20`, `weld_mode=True`) remains strictly separated from zero-weld parity (combined across all `55` certified scenes: **`41 / 55` = `74.5%`**).*

---

## 6. Next Priority Queue (Data-Driven From Rev 3.3 Sweep)

1. **`tool_insert` (`5/6` runnable scenes lifted cleanly, missed `[0.35, 0.06, 0.041]` slot):** Diagnose slot-drop TCP offset & jaw release dynamics (plus track upstream `frozen refcore.py` bug on `spec00`).
2. **Remaining `block_stack` (`5/13`) & `eye_drops` (`2/15`):** Audit `spec09` regression & `spec12`/`spec15` yaw feasibility.
3. **CAD / RC2 SSOT sync:** Propagate Rev 3.3 link lengths (`126/140/46/-60`) into Rev 3 CAD once trade-off is confirmed, and re-verify RC2 `H1`/`H3` crash/endurance + bench gate `G13` (`Tr8×8` vs `Tr8×2`).

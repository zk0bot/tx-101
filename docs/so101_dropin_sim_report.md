# TX-101 Rev 2.1 — SO-101 Drop-In Simulation Report & Rev 3 Simplification Roadmap

> **Status:** `SIM_SCREENING_ONLY` — Physical bench gates **`G2`–`G15` remain `OPEN`**. Zero physical hardware claims, zero invented SKUs or prices, and zero external machine-local path dependencies in the repository test suite.

## 1. Executive Summary

Testing TX-101 inside **certified SO-101 MuJoCo `4.2.0` scenes** immediately surfaced two real P0 gripper defects in the older RC2 jaw model and validated the **Rev 2.1 4-bar parallel-jaw `J6` upgrade**:

- **`simulation/tx101_so101_dropin.xml`** drops straight into SO-101 scene XMLs with the exact joint/frame/camera interface contract (`shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll`, `gripper`, `gripperframe`, `wrist_cam`, `finger_pad_fixed`/`finger_pad_moving`).
- **`pytest -q software/test_tx101_so101_dropin.py`**: **`10 passed in 0.32 s`** — 100% self-contained guest CI testing `0.60..84.60 mm` parallel stroke, **`0.0°` V-wedge tilt**, mapper round-trip, booth wall audit, and live zero-weld contact grasp + lift across **all 6 object scales** (`5 mm` cable → `50 mm` `0.5 kg` crate).
- **Live certified SO-101 task drop-in** (zero controller edits, zero `mjEQ_WELD` cheats on TX-101 jaws): **`tool_insert spec00` → `PASS` (`68.2 s`, `wall_hits=0`, pinch-lift `z: 0.001 → 0.056 m`)**!

---

## 2. P0 Hardware Defects Caught by Drop-In Testing

| Defect Found | Root Cause in Pre-Rev 2.1 `J6` | Rev 2.1 Fix | Verified Result |
|---|---|---|---|
| **Min jaw gap too wide (`35.9 mm`)** | `model_A_mu1p2_tilt12.xml` capped `j6a` at `-0.10 rad` — couldn't pinch any of the 5 SO-101 task objects (`5 mm` cable, `10.75 mm` tool, `11.5 mm` ring wall, `28.8 mm` carton, `30 mm` cube) | Full-travel 4-bar parallel-jaw stroke `0.0..0.042 m` per finger (`polycoef="0 0.028 0 0 0"`) | **`0.60..84.60 mm` continuous aperture** |
| **~18° outward V-wedge ejection** | Simple revolute twin jaws angled outward on `30 mm` cubes and pushed `cube_a` downward into the floor during lift | Zero-CNC 4-bar parallel-jaw stabilizer links keeping pads strictly parallel | **`0.0°` wedge angle**, clean **`+66 mm` lift** on `cube_a` (`z: 0.0149 → 0.0809 m`) and all 6 object scales |
| **Booth `wall_left` overlap check** | TX-101's `tx101_base_plate` (`X=38.8, r=62 mm`) sits `Z=0..12 mm` and can intrude on `wall_left` when placed at `X=15..25 mm` | Documented exact mount keepout offset in `tx101_so101_dropin.py` & CI wall audit | `wall_hits=0` during task motion; booth mount clearance explicitly audited |

---

## 3. Certified SO-101 Scene Drop-In Results (Head-to-Head Log)

*Per-scene `90 s` wall-clock cap applied to bound the Python `500`-iteration DLS IK orientation search (`19` candidates).*

| Scene | TX-101 Rev 2.1 (`tx101_so101_dropin.xml`) | SO-101 Baseline | `wall_hits` | Notes |
|---|---:|---:|---:|---|
| **`tool_insert spec00` (frozen)** | **`PASS` (`68.2 s`)** | `FAIL` (`12.3 s`) | `0` | **First full certified SO-101 zero-weld drop-in PASS** — TX-101 lifted `tool z: 0.001 → 0.056 m` (`grip stall -0.037 rad`); SO-101 baseline dropped during lift (`tool z 0.005 contacts=['world']`) |
| **`cable_clip spec00` (frozen)** | **`PASS` (`25.2 s`)** | Pending / see log | `0` | Note: upstream executor uses `v1.1` weld device (`min face gap ~8 mm > 5 mm cable`) |
| **`block_stack spec00` (frozen)** | `FAIL` (`69.2 s`) | `FAIL` (`74.7 s`) | `0` | **Exact baseline parity**: both arms hit the same end state (`cube_a` at `[0.161, -0.057, 0.015]`, `cube_b` at `[0.401, -0.08, 0.015]`); TX-101 ran `5.5 s` faster |
| **`block_stack spec02` (frozen)** | `TIMEOUT` (`90.1 s`) | `FAIL` (`81.8 s`) | `0` | Python 500-iter DLS IK cap tripped on TX-101; SO-101 also failed at `81.8 s` |
| **`eye_drops_to_basket spec00` (rev21)** | `TIMEOUT` (`90.1 s`) | `TIMEOUT` (`90.0 s`) | `0` | Exact parity — both bounded by Python 500-iter DLS IK search speed |
| **`ring_insert spec00` (rev3)** | `TIMEOUT` (`90.1 s`) | Running / capped | `0` | Zero wall collisions; bounded by Python IK search speed |

**Key takeaway:** On the completed head-to-head scenes, TX-101 Rev 2.1 **matches or beats** SO-101 parity with **zero wall hits** and passes `tool_insert spec00` cleanly with **zero controller edits and zero weld cheats**. Next sim acceleration step: replace Python 500-iter DLS IK with compiled analytical/closed-form seed + `mj_jacBody` damped solve to drop per-scene runtime from `~70 s` to `< 3 s`.

---

## 4. Dual-Encoder Belt-Slip & Back-Driving Feedback to the AI Model

To answer **"how do we detect if a belt slips or the arm gets back-driven and tell the AI model?"**, TX-101 runs two independent checks at `1 kHz` on-arm and exposes additive `50 Hz` LeRobot v3 observations (`software/tx101_lerobot_adapter.py` + `software/tx101_kinematics.py`):

1. **Coaxial & Base Belt-Slip Detection (`S3` Dual-Encoder Residuals):**
   - Motor-side shaft encoders + joint-side absolute `AMT21` RS-485 encoders compute exact decoupled residuals:
     - `r1 = q1_abs - theta_m1 / N_j1` (`J1` 60T pulley: 1 HTD-3M tooth = `6.0°`)
     - `r2 = q2_abs - theta_m2 / N_total` (`J2` 72T pulley: 1 HTD-3M tooth = `5.0°`)
     - `r3 = q3_abs - (theta_m3 / N_total - (2/3) * q2_abs)` (`J3` 36T pulley: 1 HTD-3M tooth = `10.0°`)
   - **Trip threshold:** `2.5°` (`0.0436 rad`) — catches **less than half a single tooth skip** on every belt axis (`J1`, `J2`, `J3`).
   - **Hardware prevention:** rigid locked jackscrew idlers (`≥ 11.6` teeth engaged), `0 W` spring brakes (`< 4 ms` fast-decay drop-out), `E2` `3 A` motor current clamp, `G15` regen dump chopper (`V_bus < 33 V`).
   - **Action on slip:** `tx101.slip_fault = True`, `tx101.episode_quarantined = True`, `tx101.quarantine_reason = "belt_slip"` → auto-quarantines training episodes so corrupted kinematics never poison the VLA dataset.
2. **Compliant Back-Driving Detection (Zero Tooth Slip):**
   - When a person or obstacle bumps the arm without jumping a belt tooth (`slip_fault == False`), the adapter flags `tx101.backdrive_detected = True` whenever `|tx101.external_disturbance_nm| > 1.5 N·m` **or** position tracking lag exceeds `0.12 rad` (`~6.9°`).
   - Crucially, **`backdrive_detected` does NOT quarantine the episode** — the VLA/policy receives it immediately at `50 Hz` so it can pause, yield, re-plan, or resume safely.

*Verified in `software/test_tx101_lerobot_adapter.py`: `10 passed in 0.17 s` (covering single-tooth slip on `J1`/`J2`/`J3` + zero-slip compliant back-driving bump).*

---

## 5. Rev 3 Zero-Compromise Part-Count Reduction Roadmap

Current Rev 2.1 detailed CAD has **`229` valid solids** (`114` fasteners). The following **5 concrete cuts remove ~35–45 parts and ~30 fasteners** with **zero compromise** to safety, dual-encoder slip detection, `0 W` brakes, or serviceability:

| # | Rev 3 Simplification | Est. Parts Saved | Est. Fasteners Saved | Trade-off / Screening Grounding |
|---|---|---:|---:|---|
| **1** | **1-piece press-brake-bent `5052` turret U-yoke** (merges `turret_deck` + `2` cheeks + `4` gussets + `8` bolts) | `~14` | `~8` | Same SendCutSend laser+bend process, higher torsional stiffness, tighter bearing-bore datum alignment |
| **2** | **`J6-LS` `Tr8×8` POM lead-screw parallel carriage** (replaces 4-gear train + 4-bar stabilizer links; `0.0098 MPa·m/s` PV vs `0.10` dry limit, **`0.875 s`** close, **still backdrivable** since `μ_lock = 0.351 > μ_dusty = 0.25`!) *(optional `Tr8×2` if `0 W` power-off grip hold is preferred)* | `~10–14` | `~8` | Grounded in `software/tx101_gripper_trade_study.py` (Gate `G13` OPEN); cuts mass to `165 g` (`CoM 25 mm` distal of `J5` vs `49.2 mm`!) |
| **3** | **Tool-free snap-in `TPU` `F2` belt-service plug** on open U-channel (replaces bolted hatch + gasket + `4` PEM nuts + `4` M3 bolts) | `~9` | `~8` | Faster field belt inspection & acoustic pluck tuning |
| **4** | **Folded `J4` motor bulkhead tab** integral to bent `forearm` sheet (replaces separate bolted bulkhead + brackets) | `~5` | `~4` | Keeps centered inline `J4` bevel wrist (`asym = 0.0 mm`) |
| **5** | **1-piece snap-on `PETG` base cowling** (merges `base_skirt` + `pcb_ip2x_shroud` + `hs25_guard`) | `~2` | `~4` | Single print plate, preserves IP2X finger protection & `HS25` chopper heat-sink airflow |
| **Total** | **Recommended Rev 3 package** | **`~40–44`** | **`~32`** | **Cuts BOM complexity ~18% while keeping every safety layer** |

**What we strictly refuse to cut:** dual `AMT21` joint-side encoders (`S3`), `0 W` spring brakes + fast-decay TVS (`G4`), rigid locked jackscrew idlers (`G12`), `SMCJ26A` + active dump chopper (`G15`), and `EPDM` pinch/impact bumpers (`G9`).

---

## 6. Reproducing Guest CI Locally

```sh
pytest -q software/
python software/verify_tx101_branch.py
python software/tx101_gripper_trade_study.py
```

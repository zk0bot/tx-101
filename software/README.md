# TX-101 RC2 Software, Safety & LeRobot v3 Interface

> **Status:** `PRE_G3_SIM_VALIDATED` — Pure-Python reference kinematics, `G15`/`G9` safety screening ODEs, and a drop-in LeRobot v3 `Robot` interface (`TX101Robot`). Physical validation gates **`G2`–`G15`** remain **`OPEN`**.

## Quickstart

```sh
pip install pytest
pytest -v software/
```

`tx101_kinematics.py`, `tx101_safety_sim.py`, and `tx101_lerobot_adapter.py` have **zero hard third-party dependencies at import time**. Install `mujoco==4.2.0` optionally to run `MuJoCoTX101Transport` and the `G9` impact sweep.

## Modules

| File | Purpose |
|---|---|
| `tx101_kinematics.py` | Coaxial coupling (`c = 2/3`), `S3` belt-slip residuals (`r2`/`r3`), `E2` parallelogram `3 A` current clamp, `D1–D3` belt differential tension, acoustic pluck tension (`T = 4 L² λ f₁²`), and closed-form 3-DOF planar IK (`j4_max = +95°` RC2 / `+120°` `G6` clevis) |
| `tx101_safety_sim.py` | `G15` `100 kHz` regen-bus & `HS25` active brake-chopper ODE, `B6` ideal-diode hot-swap droop model, and `G9` MuJoCo `4.2.0` compliant EPDM bumper impact sweep |
| `tx101_lerobot_adapter.py` | LeRobot v3 `TX101Robot` interface with two-tier `G9` speed envelope, contact-gated piezo/baro soft-close classifier, `S3`/`G15` auto episode quarantine, `MockTX101Transport`, and lazy `MuJoCoTX101Transport` |
| `test_tx101_*.py` | `pytest` verification suite covering kinematics, safety ODEs, adapter contracts, soft-close classification, and closed-loop MuJoCo `4.2.0` control |

## LeRobot v3 Contract & Safety Modes

- **Canonical joints (matches `simulation/model_A_mu1p2_tilt12.xml`):**
  `shoulder_pan` (`j1`), `shoulder_lift` (`j2`), `elbow_flex` (`j3`), `wrist_flex` (`j4`), `wrist_roll` (`j5`), `gripper` (`j6a`, `+0.30` open → `-0.10` closed).
- **Additive observation telemetry:**
  `tx101.r2_slip_rad`, `tx101.r3_slip_rad`, `tx101.slip_fault`, `tx101.bus_v`, `tx101.bus_fault`, `tx101.i_m2_a`, `tx101.i_m3_a`, `tx101.piezo_v`, `tx101.baro_force_n`, `tx101.gripper_state`, `tx101.grasp_class`, `tx101.episode_quarantined`, `tx101.quarantine_reason`.
- **Two-tier speed envelope (`SafetyMode`):**
  - `COLLABORATIVE` (default): `≤ 1.4 rad/s` for unattended desktop use with push-on EPDM bulb trim.
  - `SUPERVISED_FAST`: `≤ 5.4 rad/s` — constructor raises `ValueError` unless `acknowledge_g9_bench_passed=True`.
- **Soft-close classifier (`SoftCloseStateMachine`):**
  Freezes the closing target on `LDT0-028K` piezo (`≥ 0.35 V`) or `LPS28DFW` baro (`≥ 0.5 N`) contact to avoid barometric-lag overshoot; classifies `soft_compliant` (`2.5 N` cap) vs `rigid` (`6.0 N` cap) from inward travel to `2.0 N` (`12.0 mm` threshold).

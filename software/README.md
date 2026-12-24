# TX-101 RC2 Software, Safety & LeRobot v3 Interface

> **Status:** `PRE_G3_SIM_VALIDATED` — Pure-Python reference kinematics, `G15`/`G9` safety screening ODEs, and a drop-in LeRobot v3 `Robot` interface (`TX101Robot`). Physical validation gates **`G2`–`G15`** remain **`OPEN`**.

## Quickstart

```sh
pip install pytest
python software/verify_tx101_branch.py --with-pytest
```

`tx101_kinematics.py`, `tx101_safety_sim.py`, and `tx101_lerobot_adapter.py` have **zero hard third-party dependencies at import time**. Install `mujoco==4.2.0` optionally to run `MuJoCoTX101Transport` and the `G9` impact sweep.

## Modules

| File | Purpose |
|---|---|
| `tx101_kinematics.py` | Coaxial coupling (`c = 2/3`), `S3` belt-slip residuals (`r2`/`r3`), `E2` parallelogram `3 A` current clamp, `D1–D3` belt differential tension, acoustic pluck tension (`T = 4 L² λ f₁²`), and closed-form 3-DOF planar IK (`j4_max = +95°` RC2 / `+120°` `G6` clevis) |
| `tx101_safety_sim.py` | `G15` `100 kHz` regen-bus & `HS25` active brake-chopper ODE, `B6` ideal-diode hot-swap droop model, and `G9` MuJoCo `4.2.0` compliant EPDM bumper impact sweep |
| `tx101_thermal_guard.py` | `StallAndThermalGuard`: dynamic `G8` `RθJA`/`Ta` current derating (`3.00 A` @ `27.8 °C/W`, `2.95 A` @ `35.0 °C/W, 55 °C`) & `3.0 s` default stall-timeout latching `quarantine_reason="stall_timeout"` |
| `tx101_collision_audit.py` | `G12` MuJoCo `4.2.0` `cab_*` + `wrist_cam_col` sweep (`1,500` poses), pure-Python `is_pose_collision_safe()` keep-out guard (`58.6×` collision reduction), and `plan_safe_retract()` escape planner (`direct`, `retract_via_transit`, monotonic `escape_lift_then_*`) |
| `tx101_homing_recovery.py` | `G10` `AMT21HomingRecovery`: zero-drift boot/brownout counter re-seed (`16.5 V` / `19.0 V`), rejects incremental-only `AMT102-V`, fails safe on CRC/stale frames, latches `fault_requires_witness_home` on `>5°` sag or `>2.5°` slip |
| `tx101_backlash_audit.py` | `G14` / `P-5` 2-inertia Branch A backlash deadband sweep (`0.1°–2.0°`, un-preloaded zero-gravity) comparing naive joint PID vs. deadband-aware outer-loop `AMT21` feedback |
| `tx101_fault_soak.py` | Integrated `G7`/`G8`/`G10`/`G12`/`G15` multi-fault soak harness exercising `8` injected fault scenarios × `10` cycles (`80/80` events passing, incl. live `retract_safely()` escape recovery) |
| `tx101_wrist_screening.py` | `G13` wrist/gripper (`J4–J6`) static & `0.5g` lift torque screening (`1e-6` MuJoCo `4.2.0` parity; catches `+0.0410 N·m` `G11-FTO` `J4` mass delta), `J6` dual force band (`5.52×`), & `DRV8873` `Tj` sweep |
| `tx101_power_budget.py` | `B6` full-station battery runtime & brake-economizer budget anchored to `129.6 Wh / 22.99 W = 5.64 h` (`3.7–5.2 h` band; quantifies PWM economizer `0.57–0.71 h` gain) |
| `tx101_endurance_sim.py` | 72-hour continuous-duty thermal/brush-wear/chopper Monte Carlo (`25/45/55 °C` ambient) |
| `tx101_grasp_benchmark.py` | Pure sensor-feedback soft-close chaos benchmark (`±20%` `α`) + 16-trial MuJoCo `4.2.0` baseline vs. full-dress `G11-FTO` (`+120°` clevis) pick-place comparison |
| `tx101_belt_diagnostics.py` | `G12` / `S4` pure-stdlib radix-2 FFT acoustic pluck tension estimator (`T = 4 L² λ f₁²`, matches `tools/belt-tuner/index.html` presets), `0/24/48 h` run-in check, & OLS `Δ(dθ/dτ)` stiffness-drift diagnostics |
| `tx101_dataset_guard.py` | `G7` LeRobotDataset v3.0 telemetry/quarantine validator (`keepout_blocked` warning vs. slip/bus/stall/NaN/jitter/limit rejects), born-compliant `EpisodeBenchMeta` validator (`CC BY 4.0` dataset / `Apache-2.0` code, `success_basis`, `task_family`, `zone_map`, per-frame cam staleness, silent clamp wall vs. `rest_setpoint_documented`, `target_error_applicable` gating, `split`, `wrist_present`, optional `require_units=True` SI manifest), `predict_camera_beat_age_ms()`, `summarize_camera_staleness_percentiles()` (`p50`/`p95`/`max`, `stale_gt_50ms`/`75ms`, `duplicate_frame_count`), `DEFAULT_TX101_UNITS` / `validate_units_manifest()`, `export_outcome_blind_bundle()` (`bundle_sha256`, strips builder verdicts & `target_error*`), `clamp_segment_chunk_pad_mask()` / `validate_segment_chunk_boundaries()`, `LowLightBrakeParkStateMachine` (`0 W` dark park + `AMT21` sunrise check), & GR00T `modality.json` draft generator/validator |
| `tx101_rs485_budget.py` | `G10` / `S1` half-duplex `RS-485` `AMT21` `8N1` polling/retry budget (`115.2 k–2 Mbaud`, `3/6` encoders, `200 Hz–1 kHz`) & 14-bit inverted even/odd parity check |
| `tx101_iso15066_audit.py` | `G9` ISO/TS 15066 operational-space `m_eff(q)` screening via MuJoCo `4.2.0` (`mj_fullM`/`mj_jacSite`), baseline vs. `G11-FTO` full dress, `COLLABORATIVE` `1.4 rad/s` vs. `SUPERVISED_FAST` `5.4 rad/s` (`335.2 N > 280 N` hand!) |
| `tx101_commissioning_selftest.py` | Single pure-stdlib JSON-reporting first-power-on commissioning CLI chaining `10` checks (`G10`/`G8`/`G12`/`S3`/`G15`/`S4`/`G7`/`B6`) in `~4.8 ms` |
| `tx101_pcb_thermal_audit.py` | `G8` 6-channel `DRV8873HPWPR` carrier PCB copper-area & `0.30 mm` plated thermal via-farm audit (Thomas-algorithm annular fin calibrated to TI `SLVSET1` `27.80 °C/W`; min `26.42 cm²` `4L 2oz 16v` still air / `15.19 cm²` breeze) |
| `tx101_fto_signal_chain.py` | `G11-FTO` strain-gauge Wheatstone bridge & `LDT0-028K` `ISR_N` signal-chain model (`1,000 Ω` vs `350 Ω` = `2.86×` less heating, `CMOS` `0.100 mV` vs `BJT` `500 mV`, `0.100/0.235 ms` comparator trip, `1 MΩ` weak-tap miss) |
| `tx101_mass_rollup.py` | `G13`/`G12` total arm mass & static horizontal-torque rollup (`< 1e-5 N·m` MuJoCo `4.2.0` `qfrc_bias` parity; moving `J2–J6 +134.15 g`, full-dress `500 g` `J2=4.024 N·m` `85.3%` cont., station `4,247.71 g`) |
| `tx101_eval_predicates.py` | Hardened MuJoCo `4.2.0` + stdlib mechanical eval invariants (bilateral jaw + opening floor, post-`s0` `mj_forward` baseline, dynamic `model.geom_size` bounds, `≤ 25 mm` active retention on soft targets, `≥ 0.30 s` post-settle + `≤ 2%` FP / `≤ 5%` FF calibration) |
| `verify_tx101_branch.py` | One-command zero-friction guest verifier (`--with-pytest`, `--json`): zero-CDN tools, relative links, Apache-2.0 SPDX headers, zero binary CAD blobs, public-hygiene scan, `10/10` commissioning self-test, & optional `pytest` (`7/7 PASS` in `~1.8 s`) |
| `tx101_tolerance_stackup.py` | `G6`/`G10` zero-CNC worst-case & RSS tolerance stack-up (`turret` mortises, `j4_bridge` bend drift, `f2_cover` `M3×10`/`M3×12` clamp, `HTD-3M-324` `dL/dC` & `11.62T` mesh, `witness` pin angular error, & `6808`/`F688` laser-bore advisory) |
| `tx101_lerobot_adapter.py` | LeRobot v3 `TX101Robot` interface wiring two-tier `G9` speed envelope, `SoftCloseStateMachine`, `StallAndThermalGuard`, default-on `enforce_g12_keepout=True`, `retract_safely()`, `S3`/`G15` quarantine, `MockTX101Transport`, and lazy `MuJoCoTX101Transport` (with in-memory `xml_string`) |
| `tx101_telemetry_spool.py` | Non-blocking off-box telemetry spool & ring-buffer watchdog (bounded `deque`, fault-frame priority eviction preserving `slip_fault`/`bus_fault`/`stall_fault`/`episode_quarantined`, exponential backoff, exception isolation, loud `mirror_degraded` latch clearing on FIFO reconnect drain) |
| `tx101_gripper_trade_study.py` | `G13` COTS lead-screw gripper (`J6-LS`: `Tr8×8` backdrivable vs. `Tr8×2`/`M5` self-locking + POM nut + `AS5600`) vs. planetary revolute trade study (`SIM_SCREENING_ONLY`; exact Shigley efficiency, POM `PV`, `J4` mass delta, `B6` `+0.225 h` hold check, & `J1–J5` feasibility screen) |
| `test_tx101_e2e_episode.py` | End-to-end integration test (`MuJoCo 4.2.0` → `capture_post_s0_baseline()` → dynamic seating → `≥ 0.30 s` EQG verdict → segment chunk mask → `CC BY 4.0` `EpisodeBenchMeta` + `0 W` dark park + 1-tooth `72T` `S3` slip quarantine) |
| `test_*.py` | `124`-test `pytest` verification suite across `26` test files (`~1.78 s`) |

## LeRobot v3 Contract & Safety Modes

- **Canonical joints (matches `simulation/model_A_mu1p2_tilt12.xml`):**
  `shoulder_pan` (`j1`), `shoulder_lift` (`j2`), `elbow_flex` (`j3`), `wrist_flex` (`j4`), `wrist_roll` (`j5`), `gripper` (`j6a`, `+0.30` open → `-0.10` closed).
- **Additive observation telemetry:**
  `tx101.r2_slip_rad`, `tx101.r3_slip_rad`, `tx101.slip_fault`, `tx101.bus_v`, `tx101.bus_fault`, `tx101.stall_fault`, `tx101.i_limit_derated_a`, `tx101.i_m2_a`, `tx101.i_m3_a`, `tx101.piezo_v`, `tx101.baro_force_n`, `tx101.gripper_state`, `tx101.grasp_class`, `tx101.keepout_blocked`, `tx101.keepout_reason`, `tx101.episode_quarantined`, `tx101.quarantine_reason`.
- **Two-tier speed envelope (`SafetyMode`):**
  - `COLLABORATIVE` (default): `≤ 1.4 rad/s` for unattended desktop use with push-on EPDM bulb trim.
  - `SUPERVISED_FAST`: `≤ 5.4 rad/s` — constructor raises `ValueError` unless `acknowledge_g9_bench_passed=True`.
- **Soft-close classifier (`SoftCloseStateMachine`):**
  Freezes the closing target on `LDT0-028K` piezo (`≥ 0.35 V`) or `LPS28DFW` baro (`≥ 0.5 N`) contact to avoid barometric-lag overshoot; classifies `soft_compliant` (`2.5 N` cap) vs `rigid` (`6.0 N` cap) from inward travel to `2.0 N` (`12.0 mm` threshold).

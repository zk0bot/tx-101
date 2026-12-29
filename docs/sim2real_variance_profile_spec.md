# TX-101 Rev 3.3f — Sim-to-Real Variance Robustness Sweep & Per-Arm Profile Spec

> **Status:** `SIM_SCREENING_ONLY` (`G2–G15 OPEN`, `HOLD_PRE_PO`) — Directly answers **Founder Addendum 12 (`2026-12-29 00:28 CT`)**.
> **Engine:** Native **MuJoCo `4.2.0`** zero-weld (`mjEQ_WELD = 0`; excludes `mjEQ_JOINT` jaw mimics). Reproducible via [`simulation/tx101_variance_robustness_sweep.py`](../simulation/tx101_variance_robustness_sweep.py) → [`simulation/variance_robustness_results.json`](../simulation/variance_robustness_results.json).
> **Rule:** Zero invented physical bench data. All numbers below are real MuJoCo `4.2.0` outputs (`seed=20261229`, `N=10` MC trials per task per regime).

---

## 1. Core Result — Systematic Calibration vs Random Variance (Addendum 12)

Same random environment spread in both regimes (`pad_mu ∈ [0.55, 1.25]`, `object_mass_scale ∈ [0.70, 1.50]`, `control_latency_ms ∈ [0, 32]`):

| Task | **Regime A: Uncalibrated Bias** (`±0.6–1.0°` `J1–J4`, `±3.5–6.0 mm` XY) | **Regime B: Calibrated Profile** (`AMT212B-V ±0.05°`, `±1.5 mm` residual) | Primary Uncalibrated Failure |
|---|---:|---:|---|
| `fragile_egg_soft_close` | `8/10` (`80%`) | **`10/10` (`100%`)** | `no_contact` (`2`) |
| `hex_driver_j5_socket_insert` | `6/10` (`60%`) | **`10/10` (`100%`)** | `missed_socket` (`4`) |
| `chess_crowded_rank_pick_place` | **`0/10` (`0%`)** | **`10/10` (`100%`)** | `neighbor_bump` (`9`), `target_miss` (`1`) |
| **Total** | **`14/30` (`46.7%`)** | **`30/30` (`100.0%`)** | — |

**Takeaway:** TX-101's architecture directly exploits Addendum 12 — removing systematic biases into a local per-arm calibration profile lifts zero-weld robustness from **`46.7% → 100%`** on the exact same random friction/mass/latency envelope. Even more important: **single-axis `0.3°` shoulder error (`J2`) breaks crowded-rank chess**, validating the hardware choice of **14-bit `AMT212B-V` (`0.022°` resolution)** over uncalibrated low-res hobby potentiometers.

---

## 2. Single-Axis Break-Even Boundaries (Measured in MuJoCo `4.2.0`)

| Perturbation Axis | `fragile_egg_soft_close` | `hex_driver_j5_socket_insert` | `chess_crowded_rank_pick_place` |
|---|---|---|---|
| **Pad Friction `μ`** (`0.40–1.20`) | PASS all (`z_lift = 83.1–85.1 mm`) | PASS all (`err = 5.25–7.67 mm`) | PASS all (`max_nb_shift = 1.11–1.23 mm`) |
| **Mass Scale** (`0.60×–2.00×`) | PASS all (`z_lift = 80.8–84.2 mm`) | PASS all (`err = 6.07–8.63 mm`) | PASS all (`err = 0.59–1.36 mm`) |
| **Pose `Δx`** (`2.0 / 4.0 / 6.0 mm`) | PASS all (`2.23 N/jaw`) | PASS all (`err = 6.03–6.48 mm`) | PASS all (`err = 2.83 / 4.86 / 6.85 mm`) |
| **Pose `Δy`** (`2.0 / 4.0 / 6.0 mm`) | PASS all (`2.23 N/jaw`) | PASS all (`err = 6.74–7.99 mm`) | **FAIL ≥ `4.0 mm`** (`16.28 mm` nb shift, `48.87 mm` err) |
| **`J1` Bias** (`0.3° / 0.6° / 1.0°`) | PASS all (`2.22–2.23 N/jaw`) | PASS all (`err = 7.70–9.31 mm`) | **FAIL ≥ `0.6°`** (`25.37 mm` nb shift, `57.74 mm` err) |
| **`J2` Bias** (`0.3° / 0.6° / 1.0°`) | PASS all (`2.23 N/jaw`) | PASS all (`err = 5.06–5.39 mm`) | **FAIL ≥ `0.3°`** (`3.08 mm` nb shift at `0.3°`; `7.99 mm` at `0.6°`) |
| **Control Latency** (`0 / 16 / 32 / 48 ms`) | PASS all — **`+0.16 N/jaw` overshoot per `16 ms`** (`2.23 → 2.39 → 2.55 → 2.71 N`) | PASS all (`err = 6.60–7.92 mm`) | PASS all (`max_nb_shift = 0.95–1.09 mm`) |

*Honest note:* Single-axis sweeps miss **compounded errors** — `fragile_egg` and `hex_driver` pass every single-axis test individually, yet drop to `8/10` and `6/10` respectively in Regime A when `J1–J4` offsets and XY pose bias stack together.

---

## 3. Per-Arm Calibration Profile Schema (`tx101_arm_profile_v1`)

Embedded in `simulation/variance_robustness_results.json` under `arm_profile_template` and implemented as a pure-stdlib runtime module in [`software/tx101_arm_profile.py`](../software/tx101_arm_profile.py) (verified by Check #11 `g12_arm_profile_and_absorb_bands` in [`software/tx101_commissioning_selftest.py`](../software/tx101_commissioning_selftest.py)). Every physical TX-101 node stores its own local copy (systematic terms updated by EWMA `α = 0.10` gated on settled, fault-free camera/encoder observations — never overwriting immutable safety ceilings):

- **Systematic (calibrated into twin):** `encoder_offset_rad[6]`, `backlash_deg[6]`, `jaw_asymmetry_mm`, `jaw_play_mm`, `camera_extrinsic_rpy_xyz.{overhead,wrist}`, `control_latency_ms`.
- **Random Envelope (variance-robust search ranges):** `pad_mu [0.55, 1.25]`, `object_mass_scale [0.70, 1.50]`, `residual_pose_xy_mm [-1.5, 1.5]`, `residual_joint_deg [-0.05, 0.05]`, `control_latency_ms [0, 32]`.
- **Navigator Absorb Bands (Addendum 11+12):**
  - `fragile_egg_soft_close`: `max_pose_err_mm = 2.0`, `min_pad_mu = 0.55`, hard safety ceiling `max_jaw_force_n = 6.0` (never widened).
  - `hex_driver_j5_socket_insert`: `max_pose_err_mm = 4.0`, `min_pad_mu = 0.55`, `socket_half_clearance_mm = 18.0`.
  - `chess_crowded_rank_pick_place`: `max_pose_err_mm = 2.0`, `max_neighbor_shift_mm = 2.0`, `max_target_err_mm = 8.0` (supports optional `12 mm` slim fingertips for wider margin).

---

## 4. Design Implications for Hardware Freeze & `chess-bench-v1`

1. **Tactile Loop Latency Budget (`G11-FTO`):** Keep closed-loop soft-close latency `≤ 16–32 ms` (on-board MCU stop preferred over USB host round-trip) so peak force stays `≤ 2.55 N/jaw` (`2.35×` below the `6.0 N` egg fracture ceiling).
2. **Encoder & Belt Stack-Up (`G3` / `G10`):** Dual-encoder / `AMT212B-V` feedback is essential for tight `23.8 mm` chess grids because `0.3°` uncalibrated `J2` bias already violates the `2.0 mm` neighbor-shift cap.
3. **Physical Validation Pending (`G2–G15`):** Simulated ranges above must be replaced by measured per-arm Stage-1 bench profiles (encoder repeatability, hysteresis/backlash, real silicone `μ`, loop latency) once `PO-1` vendor quotes close and Stage-1 hardware is built.

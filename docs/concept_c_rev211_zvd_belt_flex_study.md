# TX-101 Stage-2 `Concept C-Rev2.11` — ZVD Input Shaping & Dual-Encoder Belt-Flex Feedforward Study (`G12`/`G14`)

> **Status:** `SIM_SCREENING_ONLY` · **Physical Bench Gates:** `G2–G15 OPEN` · **`stage2_full_metal_ready = false`** · **Frozen CAD Churn:** `0` lines
> **Empirical Parameters:** `BENCH_TBD (G2/G3/G12 static deflection + impulse-hammer identification required before hardware gain lock)`
> **Machine-Readable SSOT:** [`docs/concept_c_rev211_zvd_belt_flex_study.json`](concept_c_rev211_zvd_belt_flex_study.json) · **Generator:** [`software/tx101_zvd_belt_flex_control.py`](../software/tx101_zvd_belt_flex_control.py)

---

## 1. Executive Summary & Zero-BOM-Cost Control Architecture

TX-101 `Concept C-Rev2.11` already mounts **dual `14-bit` `AMT212D-V` encoders** on its belt-driven coaxial axes (`j2_enc, j3_enc` on the motor rear shafts + `j2_out_enc, j3_out_enc` on the joint output shafts, polled at `1 kHz` over `2 Mbaud` RS-485 at `36.0%` active 4-enc / `54.01%` 6-enc bus utilization; `0.02197°` output LSB = `0.120 mm` TCP at `J3`). Without modifying any CAD part or adding hardware BOM cost, combining **Singer-Seering ZVD (Zero Vibration & Derivative) 3-impulse input shaping** (applied jointly to the link trajectory and gravity-windup motor feedforward) with **band-limited `AMT212D-V` output-shaft residual feedback** solves two real belt-drivetrain problems simultaneously:

1. **Static `500 g` Payload Belt Droop Eliminated (`> 98%` reduction):** Under `500 g` outstretched (`τ_J3 = 2.954 N·m`, `τ_J2 = 3.801 N·m`), motor-only PD suffers **`5.77 mm`** (`J3`) and **`6.43 mm`** (`J2`) of static TCP droop at nominal screening stiffness (`160 / 280 N·m/rad`, `BENCH_TBD`). ZVD-shaped windup feedforward + `1 kHz` `14-bit` `AMT212D-V` outer-loop trim pulls steady error down to **`0.043 mm`** (`J3`) and **`0.014 mm`** (`J2`).
2. **Post-Move Residual Tip Ringing Crushed (`84.6%` `J3` / `78.8%` `J2` on SLS jogs):** On the SLS-compliant `0.85 s` `45°` `500 g` trapezoidal elbow move (`0.385 m/s <= 0.40 m/s`), ZVD + shaped windup FF + causal `AMT212D-V` velocity/twist damping drops post-move TCP peak-to-peak ringing from **`1.51 mm`** down to **`0.23 mm`** (`84.6%`; `J2` `1.15 s` SLS trap: **`1.08 → 0.23 mm`**, `78.8%`; analytical Singer-Seering ZVD suppression **`> 95%`** across `±15%` frequency / `±30%` stiffness and **`> 91%`** across `±20%` frequency / `±40%` stiffness) while strictly preserving convexity (`∑A_i = 1`, `A_i > 0`) so ISO/TS 15066 `0.40 m/s` SLS speed caps are never exceeded.
3. **`G2/G3` Hardware Acceptance Floor & `G12` Trajectory-Profile Catch:** Keeping `>= 0.70°` static false-trip margin below the non-bypassable `2.5°` STO latch under `500 g` requires empirical elbow belt+gearbox torsional stiffness **`K_θ,J3 >= 94.1 N·m/rad`** (`80 N·m/rad` drops static margin to `+0.384°`, whereas `96..224 N·m/rad` keeps `>= 0.737°` margin with zero false STO trips). On `J1`, `90°` `0.40 m/s` SLS requires `>= 2.80 s` for **cubic** profiles (`1.5·Δq/T`) and **`>= 3.50 s`** for **quintic minimum-jerk** profiles (`1.875·Δq/T`).
4. **Modeling Scope Honesty Note:** Decoupled single-axis 2-mass elastic-joint screening with causal 80 Hz LPF motor velocity from delayed 14-bit AMT212D-V (zero plant-state peeking); J2 omits coaxial J3 elastic cross-stiffness (+c^2*K_theta3) & M_23 inertial coupling and uses locked-motor fn=sqrt(K/I_L)/(2*pi). Empirical closed-loop modes are BENCH_TBD.

---

## 2. Live MuJoCo `4.2.0` Inertia Anchors & ZVD Shaper Parameters (`BENCH_TBD` `K_θ`, `ζ`)

| Axis / Load State | Link Inertia `I_L` (`kg·m²`) | Reflected Rotor `I_m` (`kg·m²`) | Screening `K_θ` (`N·m/rad`, `BENCH_TBD`) | `f_n` (`Hz`) | ZVD Amplitudes `(A1, A2, A3)` | ZVD Duration `T_d` (`ms`) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **`J3` Elbow (`500 g` outstretched)** | `0.079025` | `0.096800` | `160.0` | `7.161` | `(0.2993, 0.4956, 0.2051)` | `139.9` |
| **`J3` Elbow (`0 g` outstretched)** | `0.030057` | `0.096800` | `160.0` | `11.612` | `(0.2993, 0.4956, 0.2051)` | `86.3` |
| **`J2` Shoulder (`500 g` outstretched)** | `0.215779` | `0.093312` | `280.0` | `5.733` | `(0.2993, 0.4956, 0.2051)` | `174.7` |
| **`J1` Base Slew (`500 g` SLS)** | `0.27672` *(full `M11`)* | `0.0120` | `450.0` *(spur/bevel)* | `6.418` | `3-impulse ZVD` | `156.3` |

---

## 3. 1 kHz Discrete-Time 2-Mass Simulation Results (`14-bit` `AMT212D-V` + `1 ms` RS-485 Delay)

| Benchmark Case | Controller Mode | Peak TCP Speed (`m/s`) | Peak Torque / Cap (`N·m`) | Steady TCP Error (`mm`) | Post-Move TCP Ringing (`mm` pk-pk) | `0.5 mm` Settle (`s`) | Peak Belt Twist (`deg`) |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `J3` 500 g `45°` SLS Trap (`0.85 s`) | `baseline_unshaped_motor_pd` | `0.3850` | `3.715 / 4.47` | `5.768` | `1.510` | `never (>0.5 mm)` | `1.171` |
| `J3` 500 g `45°` SLS Trap (`0.85 s`) | `zvd_motor_pd` | `0.3850` | `3.406 / 4.47` | `5.768` | `0.214` | `never (>0.5 mm)` | `1.067` |
| `J3` 500 g `45°` SLS Trap (`0.85 s`) | `zvd_plus_belt_ff_amt21` | `0.3850` | `3.453 / 4.47` | `0.043` | `0.232` | `0.933` | `1.069` |
| `J3` 500 g `45°` SLS Quintic (`1.20 s`) | `baseline_unshaped_motor_pd` | `0.3835` | `3.064 / 4.47` | `5.768` | `0.180` | `never (>0.5 mm)` | `1.066` |
| `J3` 500 g `45°` SLS Quintic (`1.20 s`) | `zvd_motor_pd` | `0.3784` | `3.060 / 4.47` | `5.768` | `0.058` | `never (>0.5 mm)` | `1.068` |
| `J3` 500 g `45°` SLS Quintic (`1.20 s`) | `zvd_plus_belt_ff_amt21` | `0.3784` | `3.092 / 4.47` | `0.052` | `0.049` | `1.215` | `1.069` |
| `J2` 500 g `30°` SLS Trap (`1.15 s`) | `baseline_unshaped_motor_pd` | `0.2876` | `4.270 / 4.62` | `6.430` | `1.085` | `never (>0.5 mm)` | `0.826` |
| `J2` 500 g `30°` SLS Trap (`1.15 s`) | `zvd_motor_pd` | `0.2876` | `4.120 / 4.62` | `6.430` | `0.121` | `never (>0.5 mm)` | `0.791` |
| `J2` 500 g `30°` SLS Trap (`1.15 s`) | `zvd_plus_belt_ff_amt21` | `0.2876` | `4.171 / 4.62` | `0.014` | `0.230` | `1.252` | `0.794` |
| `J3` 0 g `45°` SLS Trap (`0.85 s`) | `baseline_unshaped_motor_pd` | `0.3850` | `2.149 / 4.47` | `2.775` | `0.600` | `never (>0.5 mm)` | `0.561` |
| `J3` 0 g `45°` SLS Trap (`0.85 s`) | `zvd_plus_belt_ff_amt21` | `0.3850` | `2.076 / 4.47` | `0.050` | `0.193` | `0.883` | `0.527` |

- **`J1` Base Slew (`90°`, `500 g`, `0.40 m/s` SLS):**
  - **Cubic (`2.80 s`):** ZVD peak TCP speed **`0.3981 m/s`** (raw `0.3987 m/s`, `<= 0.40 m/s`), peak torque **`0.316 N·m`** (`<< 2.57 N·m`).
  - **Quintic Minimum-Jerk (`3.50 s`):** ZVD peak TCP speed **`0.3979 m/s`** (raw `0.3987 m/s`, `<= 0.40 m/s`), peak torque **`0.204 N·m`** (`<< 2.57 N·m`).

---

## 4. `±40%` & `2×` Stiffness Uncertainty Sweep (`J3` SLS Trap `500 g`, Fixed Nominal `K_hat = 160 N·m/rad`)

| Actual `K_θ` (`N·m/rad`) | `K / K_nom` | Actual `f_n` (`Hz`) | Static `500 g` Twist (`deg`) | Margin Below `2.5°` STO (`deg`) | Baseline SS Err (`mm`) | ZVD+AMT21 SS Err (`mm`) | Baseline Vib (`mm`) | ZVD+AMT21 Vib (`mm`) | Vib Reduction | Peak τ (`N·m`) / Sat | False STO Trip |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `80` | `0.50×` | `5.06` | `2.116°` | `+0.384°` | `11.53` | `0.017` | `1.33` | `1.19` | `10.5%` | `3.854 (ok)` | `False` |
| `96` | `0.60×` | `5.55` | `1.763°` | `+0.737°` | `9.61` | `0.032` | `1.64` | `0.64` | `61.0%` | `3.713 (ok)` | `False` |
| `128` | `0.80×` | `6.41` | `1.322°` | `+1.178°` | `7.21` | `0.009` | `1.69` | `0.39` | `76.8%` | `3.500 (ok)` | `False` |
| `160` | `1.00×` | `7.16` | `1.058°` | `+1.442°` | `5.77` | `0.043` | `1.51` | `0.23` | `84.6%` | `3.453 (ok)` | `False` |
| `192` | `1.20×` | `7.84` | `0.882°` | `+1.618°` | `4.81` | `0.051` | `1.19` | `0.16` | `86.2%` | `3.445 (ok)` | `False` |
| `224` | `1.40×` | `8.47` | `0.756°` | `+1.744°` | `4.12` | `0.050` | `0.89` | `0.18` | `80.3%` | `3.467 (ok)` | `False` |
| `320` | `2.00×` | `10.13` | `0.529°` | `+1.971°` | `2.88` | `0.050` | `0.55` | `0.28` | `48.7%` | `3.822 (ok)` | `False` |

### Damping Ratio Uncertainty Sweep (`ζ ∈ {0.03, 0.06, 0.12}`, `K_θ = 160 N·m/rad`)

| Actual `ζ` | Baseline Vib (`mm` pk-pk) | ZVD+AMT21 Vib (`mm` pk-pk) | ZVD+AMT21 SS Err (`mm`) | Vib Reduction |
| :---: | :---: | :---: | :---: | :---: |
| `0.03` | `1.696` | `0.233` | `0.042` | `86.3%` |
| `0.06` | `1.510` | `0.232` | `0.043` | `84.6%` |
| `0.12` | `1.258` | `0.225` | `0.043` | `82.1%` |

---

## 5. Safety Fence Preservation & `G2/G3/G12` Bench Identification Protocol

- **Non-Bypassable `2.5°` Coaxial Slip Observer (`G4/G9`):**
  - Instantaneous `3.0°` encoder/registration slip at `t = 0.500 s`: STO trips at **`t = 0.5020 s`** (**`2.0 ms`**, `<= 2 ms`).
  - Dynamic `1-tooth` (`8.18°` on `44T` `426-3MGT-15`) mechanical belt jump under `500 g` load at `t = 0.500 s`: STO trips at **`t = 0.5130 s`** (**`13.0 ms`**, `<= 20 ms`), cutting motor torque to `0 N·m` ahead of `SWB-01` engagement.
- **Required `G2/G3/G12` Bench Identification Before Hardware Gain Lock (`BENCH_TBD`):**
  1. Lock `SWB-01` brakes at `q = (0, 0, 0)` and apply `0..3.0 N·m` dead-weight torque steps at the forearm while logging `AMT212D-V` deflection to measure empirical `K_θ,J2` and `K_θ,J3` (require **`K_θ,J3 >= 94.1 N·m/rad`** at working belt tension to preserve `>= 0.70°` static STO margin under `500 g`).
  2. Run impulse-hammer / chirp ring-down tests at `0 g` and `500 g` to fit empirical `(f_n, ζ)` and populate the two-point payload-scheduled ZVD table in `G12/G14` firmware.
  3. Re-verify `G4/G9` hardware PL d SLS/STO independently of firmware shaping (`SIM_SCREENING_ONLY`; `G2–G15` remain `OPEN`).

---

## 6. Deterministic Verification Summary (`8/8 PASS`)

- `zvd_weights_sum_to_unity_and_positive`: **PASS**
- `zvd_analytical_suppression_gt_95pct_pm15_and_gt_91pct_pm20`: **PASS**
- `j3_500g_sls_steady_droop_reduced_below_0p25mm`: **PASS**
- `j2_500g_sls_steady_droop_reduced_below_0p25mm`: **PASS**
- `j3_500g_trap_vib_reduced_over_80pct`: **PASS**
- `pm40pct_stiffness_sweep_zero_false_sto_and_sub_0p35mm_ss`: **PASS**
- `all_sls_moves_respect_torque_and_0p40mps_caps`: **PASS**
- `coaxial_slip_observer_trips_instant_3deg_le_2ms_and_dynamic_1tooth_le_20ms`: **PASS**

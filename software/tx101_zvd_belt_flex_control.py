#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 Concept C-Rev2.11 — ZVD Input Shaping & Dual-Encoder Belt-Flex Feedforward Study.

Stage-2B Tech-Radar Study #3 (G12 / G14 firmware control architecture; zero frozen-CAD churn):
  - Evaluates Singer-Seering ZVD (Zero Vibration & Derivative) 3-impulse input shaping
    combined with 14-bit AMT212D-V output-shaft vs motor-shaft encoder-residual belt-flex
    feedforward on the coaxial Gates PowerGrip GT3 drivetrain (J2 414-3MGT-09, J3 split
    360-3MGT-09 + 426-3MGT-15) and J1 base slew axis.
  - Anchored directly to live MuJoCo 4.2.0 Concept C-Rev2.11 link-side & reflected rotor
    inertias (simulation/concept_c_rev211_physics_results.json) and commissioning caps
    (docs/concept_c_rev211_commissioning_contract.json).
  - Models a 1 kHz discrete-time 2-mass elastic-joint plant with RK4 integration,
    14-bit AMT212D-V quantization on both motor-shaft (j2_enc, j3_enc) and output-shaft
    (j2_out_enc, j3_out_enc) encoders, 1 ms RS-485 bus delay (36.0% 4-enc / 54.01% 6-enc),
    65 C hot continuous torque saturation (J1 <= 2.57, J2 <= 4.62, J3 <= 4.47 N*m),
    and the non-bypassable 2.5 deg coaxial belt-slip STO observer.

Honesty & Release Fences:
  - Status: SIM_SCREENING_ONLY (G2-G15 OPEN, stage2_full_metal_ready = false).
  - Empirical belt + gearbox torsional stiffnesses (K_theta) and damping ratios (zeta)
    are BENCH_TBD until G2/G3/G12 static-deflection & impulse-hammer identification.
  - ZVD + belt-flex feedforward is a firmware G12/G14 layer and does NOT replace
    hardware PL d SLS/STO (G4/G9) or physical G2/G3 tooth-ratcheting qualification.
"""
from __future__ import annotations

import argparse
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
SIM_DIR = REPO_ROOT / "simulation"
DOCS_DIR = REPO_ROOT / "docs"
DEFAULT_JSON_OUT = DOCS_DIR / "concept_c_rev211_zvd_belt_flex_study.json"
DEFAULT_MD_OUT = DOCS_DIR / "concept_c_rev211_zvd_belt_flex_study.md"

# Frozen Concept C-Rev2.11 physics & commissioning anchors (verified by pytest against SSOT JSONs)
L1_MM = 161.3
L2_MM = 182.0
L3_MM = 130.5
FULL_REACH_MM = 473.8
J3_TCP_LEVER_M = (L2_MM + L3_MM) * 1e-3  # 0.3125 m (elbow axis to gripper pad TCP)
J2_TCP_LEVER_M = FULL_REACH_MM * 1e-3    # 0.4738 m (shoulder axis to outstretched TCP)
COAX_C = 24.0 / 44.0                     # 0.545454...
N_J2_TOTAL = 54.0
N_J3_TOTAL = 55.0
ELBOW_44T_ONE_TOOTH_DEG = 360.0 / 44.0   # 8.1818... deg per tooth on 44T 426-3MGT-15 pulley

# Reflected rotor inertias (N^2 * J_m, J_m = 3.2e-5 kg*m^2 Pittman 14203 + SWB-01 hub)
IA_J1_KGM2 = 0.012
IA_J2_KGM2 = (N_J2_TOTAL ** 2) * 3.2e-5  # 0.093312 kg*m^2
IA_J3_KGM2 = (N_J3_TOTAL ** 2) * 3.2e-5  # 0.096800 kg*m^2

# Live MuJoCo 4.2.0 Concept C-Rev2.11 link-side inertias (M_link, excluding tendon rotor armature)
# Extracted from tx101_concept_c_rev2_physics_audit._build_xml(cad_c_rev211)
MUJOCO_LINK_INERTIAS_KGM2: dict[str, dict[str, float]] = {
    "J3_elbow": {
        "outstretched_0g": 0.030057,
        "vertical_wrist_0g": 0.022069,
        "folded_mid_0g": 0.028130,
        "outstretched_500g": 0.079025,
        "vertical_wrist_500g": 0.047286,
        "folded_mid_500g": 0.070141,
    },
    "J2_shoulder": {
        "outstretched_0g": 0.103396,
        "folded_mid_0g": 0.049727,
        "folded_back_0g": 0.031968,
        "outstretched_500g": 0.215779,
        "folded_mid_500g": 0.089863,
        "folded_back_500g": 0.056905,
    },
    "J1_base_full": {
        "outstretched_0g": 0.164347,
        "outstretched_500g": 0.276720,
        "folded_mid_500g": 0.134373,
    },
}

# Hot continuous 65 C dome torque caps & worst-case 500 g screening gravity torques (N*m)
HOT_CAPS_NM = {"J1": 2.57, "J2": 4.62, "J3": 4.47}
GRAV_500G_NM = {"J1": 0.0, "J2": 3.801, "J3": 2.954}
# Exact 0 g coupled drive torques: J2 = 3.801 - (0.5*9.81*0.4738 - c*0.5*9.81*0.3125) = 2.313 N*m;
# J3 = 2.954 - 0.5*9.81*0.3125 = 1.4212 N*m
GRAV_0G_NM = {"J1": 0.0, "J2": 2.313, "J3": 1.421}

# Encoder & bus hardware parameters (from docs/concept_c_rev211_harness_and_umbilical_spec.json)
CTRL_HZ = 1000.0
CTRL_DT_S = 1.0 / CTRL_HZ
AMT21_BITS = 14
AMT21_COUNTS_PER_REV = 1 << AMT21_BITS  # 16,384 counts/rev
AMT21_LSB_RAD = (2.0 * math.pi) / AMT21_COUNTS_PER_REV
AMT21_LSB_DEG = math.degrees(AMT21_LSB_RAD)  # 0.02197265625 deg at output shaft
MOTOR_AMT21_COUNTS_PER_REV = AMT21_COUNTS_PER_REV  # 14-bit AMT212D-V on motor rear shaft (j2_enc, j3_enc)
RS485_DELAY_STEPS = 1      # 1 ms frame latency at 1 kHz / 2 Mbaud (36.0% 4-enc / 54.01% 6-enc)
SLIP_OBSERVER_TRIP_DEG = 2.5
SLIP_OBSERVER_TRIP_RAD = math.radians(SLIP_OBSERVER_TRIP_DEG)

# Nominal first-principles screening torsional stiffnesses & damping (ALL BENCH_TBD pending G2/G3/G12)
NOMINAL_K_THETA_NM_RAD = {"J3": 160.0, "J2": 280.0}
NOMINAL_ZETA = 0.06
K_SWEEP_J3_NM_RAD = (80.0, 96.0, 128.0, 160.0, 192.0, 224.0, 320.0)
ZETA_SWEEP = (0.03, 0.06, 0.12)


@dataclass(frozen=True)
class ZVDShaper:
    """Singer-Seering 3-impulse ZVD (Zero Vibration & Derivative) input shaper."""

    fn_hz: float
    zeta: float
    amplitudes: tuple[float, float, float]
    times_s: tuple[float, float, float]
    damped_period_s: float

    def residual_vibration_pct(self, actual_fn_hz: float, actual_zeta: float) -> float:
        """Exact analytical residual vibration percentage V(w, zeta_a) * 100."""
        w = 2.0 * math.pi * actual_fn_hz
        wd = w * math.sqrt(max(1e-9, 1.0 - actual_zeta ** 2))
        t_last = self.times_s[-1]
        c_sum = 0.0
        s_sum = 0.0
        for a_i, t_i in zip(self.amplitudes, self.times_s):
            e_i = math.exp(actual_zeta * w * t_i)
            c_sum += a_i * e_i * math.cos(wd * t_i)
            s_sum += a_i * e_i * math.sin(wd * t_i)
        v_mag = math.exp(-actual_zeta * w * t_last) * math.hypot(c_sum, s_sum)
        return 100.0 * v_mag

    def discrete_kernel(self, dt_s: float = CTRL_DT_S) -> np.ndarray:
        """Linear-split discrete FIR kernel preserving sum(kernel) == 1.0 exactly."""
        max_idx = int(math.ceil(self.times_s[-1] / dt_s)) + 1
        kernel = np.zeros(max_idx + 1, dtype=float)
        for a_i, t_i in zip(self.amplitudes, self.times_s):
            pos = t_i / dt_s
            idx = int(math.floor(pos))
            frac = pos - idx
            kernel[idx] += a_i * (1.0 - frac)
            kernel[idx + 1] += a_i * frac
        while len(kernel) > 1 and kernel[-1] == 0.0:
            kernel = kernel[:-1]
        return kernel


def design_zvd_shaper(fn_hz: float, zeta: float = NOMINAL_ZETA) -> ZVDShaper:
    """Compute exact Singer-Seering ZVD 3-impulse shaper parameters."""
    if fn_hz <= 0.0:
        raise ValueError(f"fn_hz must be > 0, got {fn_hz}")
    if not (0.0 <= zeta < 1.0):
        raise ValueError(f"zeta must be in [0, 1), got {zeta}")
    wn = 2.0 * math.pi * fn_hz
    sq = math.sqrt(1.0 - zeta ** 2)
    wd = wn * sq
    td = 2.0 * math.pi / wd
    k = math.exp(-zeta * math.pi / sq)
    denom = (1.0 + k) ** 2
    a1 = 1.0 / denom
    a2 = (2.0 * k) / denom
    a3 = (k ** 2) / denom
    return ZVDShaper(
        fn_hz=fn_hz,
        zeta=zeta,
        amplitudes=(a1, a2, a3),
        times_s=(0.0, 0.5 * td, td),
        damped_period_s=td,
    )


def build_trajectory(
    q_start: float,
    q_end: float,
    move_s: float,
    total_s: float,
    profile: str = "trapezoidal",
    dt_s: float = CTRL_DT_S,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Generate reference trajectory (t, q, qd, qdd) with hold tail.

    Profiles:
      - 'trapezoidal': 25% accel / 50% cruise / 25% decel industrial jog (strong resonant excitation)
      - 'cubic': C^1 cubic polynomial (peak vel = 1.5 * dq / T, matches commissioning contract)
      - 'quintic': C^2 minimum-jerk polynomial (peak vel = 1.875 * dq / T)
    """
    n_steps = int(round(total_s / dt_s)) + 1
    t = np.arange(n_steps, dtype=float) * dt_s
    dq = q_end - q_start
    s = np.clip(t / move_s, 0.0, 1.0)
    if profile == "quintic":
        p = 10.0 * s**3 - 15.0 * s**4 + 6.0 * s**5
        dp = (30.0 * s**2 - 60.0 * s**3 + 30.0 * s**4) / move_s
        ddp = (60.0 * s - 180.0 * s**2 + 120.0 * s**3) / (move_s**2)
    elif profile == "cubic":
        p = 3.0 * s**2 - 2.0 * s**3
        dp = (6.0 * s - 6.0 * s**2) / move_s
        ddp = (6.0 - 12.0 * s) / (move_s**2)
    elif profile == "trapezoidal":
        # 25% accel / 50% cruise / 25% decel -> v_peak = (4/3)*dq/T, a_peak = (16/3)*dq/T^2
        ta = 0.25 * move_s
        v_max = dq / (0.75 * move_s)
        a_max = v_max / ta
        q = np.empty_like(t)
        qd = np.zeros_like(t)
        qdd = np.zeros_like(t)
        for i, ti in enumerate(t):
            if ti <= ta:
                q[i] = q_start + 0.5 * a_max * ti * ti
                qd[i] = a_max * ti
                qdd[i] = a_max
            elif ti <= move_s - ta:
                q[i] = q_start + 0.5 * a_max * ta * ta + v_max * (ti - ta)
                qd[i] = v_max
                qdd[i] = 0.0
            elif ti < move_s:
                rem = move_s - ti
                q[i] = q_end - 0.5 * a_max * rem * rem
                qd[i] = a_max * rem
                qdd[i] = -a_max
            else:
                q[i] = q_end
                qd[i] = 0.0
                qdd[i] = 0.0
        return t, q, qd, qdd
    else:
        raise ValueError(f"Unknown trajectory profile: {profile}")

    mask = t >= move_s
    dp[mask] = 0.0
    ddp[mask] = 0.0
    return t, q_start + dq * p, dq * dp, dq * ddp


def convolve_zvd_signal(
    sig: np.ndarray,
    shaper: ZVDShaper,
    dt_s: float = CTRL_DT_S,
    pad_value: float | None = None,
) -> np.ndarray:
    """Convolve any 1D reference array with ZVD FIR kernel.

    Defaults to holding sig[0] for position arrays; pass pad_value=0.0 for velocity/acceleration
    signals (since the arm starts at rest qd=0, qdd=0 for t < 0 even on trapezoidal/cubic steps).
    """
    kernel = shaper.discrete_kernel(dt_s)
    pval = float(sig[0]) if pad_value is None else float(pad_value)
    pad = np.concatenate([np.full(len(kernel) - 1, pval), sig])
    return np.convolve(pad, kernel, mode="valid")


def quantize_rad(val_rad: float, lsb_rad: float) -> float:
    return round(val_rad / lsb_rad) * lsb_rad


@dataclass(frozen=True)
class AxisSimResult:
    mode: str
    axis: str
    profile: str
    payload_g: int
    k_theta_actual_nm_rad: float
    k_theta_hat_nm_rad: float
    zeta_actual: float
    fn_actual_hz: float
    fn_shaper_hz: float
    move_s: float
    shaper_duration_s: float
    peak_cmd_vel_rad_s: float
    peak_tcp_speed_mps: float
    peak_torque_nm: float
    torque_cap_nm: float
    torque_saturated: bool
    steady_state_err_deg: float
    steady_state_tcp_err_mm: float
    residual_vib_pk2pk_deg: float
    residual_vib_tcp_pk2pk_mm: float
    settle_time_0p5mm_s: float | None
    peak_elastic_twist_deg: float
    slip_observer_tripped: bool
    slip_trip_time_s: float | None


def simulate_elastic_axis(
    *,
    mode: str,
    axis: str,
    payload_g: int,
    i_motor: float,
    i_link: float,
    k_theta_actual: float,
    k_theta_hat: float,
    zeta_actual: float,
    tau_grav_peak_nm: float,
    tau_cap_nm: float,
    tcp_lever_m: float,
    gear_ratio: float,
    q_start_deg: float,
    q_end_deg: float,
    move_s: float,
    profile: str = "trapezoidal",
    total_s: float = 2.6,
    shaper_fn_hz: float | None = None,
    shaper_zeta: float = NOMINAL_ZETA,
    inject_tooth_jump_deg: float = 0.0,
    inject_tooth_jump_t_s: float = 0.50,
    inject_instant_reg_offset_deg: float = 0.0,
) -> AxisSimResult:
    """1 kHz discrete-time 2-mass elastic-joint simulation with RK4 plant integration."""
    fn_actual_hz = math.sqrt(k_theta_actual / i_link) / (2.0 * math.pi)
    c_theta = 2.0 * zeta_actual * math.sqrt(k_theta_actual * i_link)
    b_motor = 0.18  # Reflected viscous friction at joint side (N*m*s/rad)
    b_link = 0.04   # Bearing seal drag at output joint (N*m*s/rad)

    q_start = math.radians(q_start_deg)
    q_end = math.radians(q_end_deg)
    t, q_raw, qd_raw, qdd_raw = build_trajectory(
        q_start, q_end, move_s=move_s, total_s=total_s, profile=profile, dt_s=CTRL_DT_S
    )

    use_zvd = mode in ("zvd_motor_pd", "zvd_plus_belt_ff_amt21", "fault_injection")
    use_belt_ff_and_amt21 = mode in ("zvd_plus_belt_ff_amt21", "fault_injection")

    # Pre-shape link trajectory AND gravity-windup motor trajectory together so ZVD does NOT
    # leave unshaped elastic excitation at move completion!
    delta_g_raw = (tau_grav_peak_nm * np.cos(q_raw)) / k_theta_hat
    delta_gd_raw = (-tau_grav_peak_nm * np.sin(q_raw) * qd_raw) / k_theta_hat
    qm_raw_ff = q_raw + delta_g_raw
    qmd_raw_ff = qd_raw + delta_gd_raw

    if use_zvd:
        fn_design = shaper_fn_hz if shaper_fn_hz is not None else fn_actual_hz
        shaper = design_zvd_shaper(fn_design, shaper_zeta)
        q_ref = convolve_zvd_signal(q_raw, shaper, CTRL_DT_S)
        qd_ref = convolve_zvd_signal(qd_raw, shaper, CTRL_DT_S, pad_value=0.0)
        qdd_ref = convolve_zvd_signal(qdd_raw, shaper, CTRL_DT_S, pad_value=0.0)
        qm_ref_ff = convolve_zvd_signal(qm_raw_ff, shaper, CTRL_DT_S)
        qmd_ref_ff = convolve_zvd_signal(qmd_raw_ff, shaper, CTRL_DT_S, pad_value=0.0)
        shaper_dur_s = shaper.damped_period_s
    else:
        fn_design = 0.0
        q_ref, qd_ref, qdd_ref = q_raw, qd_raw, qdd_raw
        qm_ref_ff, qmd_ref_ff = qm_raw_ff, qmd_raw_ff
        shaper_dur_s = 0.0

    # Initialize at exact static equilibrium for the active controller mode (eliminates t=0 step artifact)
    if use_belt_ff_and_amt21:
        tau_g0 = tau_grav_peak_nm * math.cos(q_start)
        q_l = q_start
        q_m = q_start + (tau_g0 / k_theta_actual)
    else:
        # Uncompensated motor-PD holds q_m = q_start while link sags to static belt equilibrium
        q_m = q_start
        q_l = q_start - (tau_grav_peak_nm * math.cos(q_start)) / k_theta_actual
        for _ in range(4):
            q_l = q_start - (tau_grav_peak_nm * math.cos(q_l)) / k_theta_actual
    w_l = 0.0
    w_m = 0.0

    # Motor inner PD gains (stiff motor velocity/position inner loop)
    kp_m = 210.0
    kd_m = 16.0

    # Outer 14-bit AMT212D-V residual belt-flex trim (slow integral + light proportional + active twist damping)
    # Slow outer loop trims K_theta mismatch without exciting the elastic mode!
    kp_out = 0.18
    ki_out = 3.2
    kd_twist = 1.1
    int_out = 0.0
    int_limit_rad = math.radians(2.0)

    # RS-485 delayed AMT212D-V buffers (1 ms frame latency for both motor & output encoders)
    motor_lsb_rad = (2.0 * math.pi) / (gear_ratio * MOTOR_AMT21_COUNTS_PER_REV)
    amt_out_buf = [quantize_rad(q_l, AMT21_LSB_RAD)] * (RS485_DELAY_STEPS + 1)
    amt_mot_buf = [quantize_rad(q_m, motor_lsb_rad)] * (RS485_DELAY_STEPS + 1)

    # Causal filtered velocity estimators from delayed quantized AMT212D-V readings (zero plant peeking!)
    qm_prev = amt_mot_buf[0]
    wm_meas_filt = 0.0
    alpha_wm = (2.0 * math.pi * 80.0 * CTRL_DT_S) / (1.0 + 2.0 * math.pi * 80.0 * CTRL_DT_S)

    twist_prev = amt_mot_buf[0] - amt_out_buf[0]
    twist_dot_filt = 0.0
    alpha_lpf = (2.0 * math.pi * 20.0 * CTRL_DT_S) / (1.0 + 2.0 * math.pi * 20.0 * CTRL_DT_S)

    n = len(t)
    q_l_hist = np.zeros(n, dtype=float)
    tau_hist = np.zeros(n, dtype=float)
    twist_hist = np.zeros(n, dtype=float)
    tooth_jump_rad = math.radians(inject_tooth_jump_deg)
    reg_offset_rad = math.radians(inject_instant_reg_offset_deg)

    sto_tripped = False
    sto_trip_time: float | None = None
    saturated = False

    def deriv(state: tuple[float, float, float, float], tau_u: float, jump_rad: float) -> tuple[float, float, float, float]:
        qm_s, wm_s, ql_s, wl_s = state
        el_def = (qm_s - jump_rad) - ql_s
        tau_el = k_theta_actual * el_def + c_theta * (wm_s - wl_s)
        tau_g = tau_grav_peak_nm * math.cos(ql_s)
        dwm = (tau_u - tau_el - b_motor * wm_s) / i_motor
        dwl = (tau_el - tau_g - b_link * wl_s) / i_link
        return wm_s, dwm, wl_s, dwl

    substeps = 4
    h = CTRL_DT_S / substeps

    for k in range(n):
        tk = t[k]
        active_jump = tooth_jump_rad if (tooth_jump_rad != 0.0 and tk >= inject_tooth_jump_t_s) else 0.0
        active_reg_off = reg_offset_rad if (reg_offset_rad != 0.0 and tk >= inject_tooth_jump_t_s) else 0.0

        # Sensor reads (1 ms RS-485 delayed 14-bit AMT212D-V on both motor and output shafts)
        qm_meas = amt_mot_buf[0]
        amt_mot_buf = amt_mot_buf[1:] + [quantize_rad(q_m + active_reg_off, motor_lsb_rad)]
        ql_meas = amt_out_buf[0]
        amt_out_buf = amt_out_buf[1:] + [quantize_rad(q_l, AMT21_LSB_RAD)]

        # Raw non-bypassable coaxial slip residual (motor_eq - link_output)
        residual_rad = qm_meas - ql_meas
        twist_hist[k] = residual_rad
        if (not sto_tripped) and abs(residual_rad) >= SLIP_OBSERVER_TRIP_RAD:
            sto_tripped = True
            sto_trip_time = float(tk)

        # Causal 80 Hz LPF motor velocity from delayed quantized AMT212D-V
        raw_wm = (qm_meas - qm_prev) / CTRL_DT_S
        wm_meas_filt += alpha_wm * (raw_wm - wm_meas_filt)
        qm_prev = qm_meas

        raw_twist_dot = (residual_rad - twist_prev) / CTRL_DT_S
        twist_dot_filt += alpha_lpf * (raw_twist_dot - twist_dot_filt)
        twist_prev = residual_rad

        if sto_tripped:
            tau_cmd = 0.0
        else:
            tau_g_ref = tau_grav_peak_nm * math.cos(q_ref[k])
            tau_in_ref = (i_motor + i_link) * qdd_ref[k]
            tau_ff = tau_g_ref + tau_in_ref

            if use_belt_ff_and_amt21:
                # ZVD-shaped gravity-windup motor target + slow outer AMT212D-V integral/prop trim
                q_err_out = q_ref[k] - ql_meas
                int_out = max(-int_limit_rad, min(int_limit_rad, int_out + ki_out * q_err_out * CTRL_DT_S))
                qm_des = qm_ref_ff[k] + kp_out * q_err_out + int_out
                wm_des = qmd_ref_ff[k]
                tau_unsat = kp_m * (qm_des - qm_meas) + kd_m * (wm_des - wm_meas_filt) + tau_ff - kd_twist * twist_dot_filt
            else:
                qm_des = q_ref[k]
                wm_des = qd_ref[k]
                tau_unsat = kp_m * (qm_des - qm_meas) + kd_m * (wm_des - wm_meas_filt) + tau_ff

            if abs(tau_unsat) > tau_cap_nm:
                saturated = True
            tau_cmd = max(-tau_cap_nm, min(tau_cap_nm, tau_unsat))

        q_l_hist[k] = q_l
        tau_hist[k] = tau_cmd

        st = (q_m, w_m, q_l, w_l)
        for _ in range(substeps):
            k1 = deriv(st, tau_cmd, active_jump)
            s2 = tuple(st[i] + 0.5 * h * k1[i] for i in range(4))
            k2 = deriv(s2, tau_cmd, active_jump)
            s3 = tuple(st[i] + 0.5 * h * k2[i] for i in range(4))
            k3 = deriv(s3, tau_cmd, active_jump)
            s4 = tuple(st[i] + h * k3[i] for i in range(4))
            k4 = deriv(s4, tau_cmd, active_jump)
            st = tuple(st[i] + (h / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]) for i in range(4))
        q_m, w_m, q_l, w_l = st

    # Post-move analysis window: starts at t_move_end = move_s + shaper_dur_s
    t_move_end = move_s + shaper_dur_s
    idx_post = int(min(n - 1, math.ceil(t_move_end / CTRL_DT_S)))
    ss_q = float(np.mean(q_l_hist[max(idx_post, n - 200):]))
    ss_err_rad = abs(q_end - ss_q)
    # Post-move oscillation peak-to-peak over 650 ms window after command settles
    idx_vib_end = int(min(n, idx_post + 650))
    vib_slice = q_l_hist[idx_post:idx_vib_end]
    vib_pk2pk_rad = float(np.max(vib_slice) - np.min(vib_slice)) if len(vib_slice) else 0.0

    # 0.5 mm TCP settling time after t = 0
    tcp_err_mm_all = np.abs(q_l_hist - q_end) * tcp_lever_m * 1000.0
    outside = np.where(tcp_err_mm_all > 0.5)[0]
    if len(outside) == 0:
        settle_s: float | None = 0.0
    elif outside[-1] < n - 1:
        settle_s = round(float(t[outside[-1] + 1]), 4)
    else:
        settle_s = None

    peak_vel = float(np.max(np.abs(qd_ref)))
    peak_tcp_mps = peak_vel * tcp_lever_m

    return AxisSimResult(
        mode=mode,
        axis=axis,
        profile=profile,
        payload_g=payload_g,
        k_theta_actual_nm_rad=round(k_theta_actual, 2),
        k_theta_hat_nm_rad=round(k_theta_hat, 2),
        zeta_actual=round(zeta_actual, 4),
        fn_actual_hz=round(fn_actual_hz, 3),
        fn_shaper_hz=round(fn_design, 3),
        move_s=round(move_s, 3),
        shaper_duration_s=round(shaper_dur_s, 4),
        peak_cmd_vel_rad_s=round(peak_vel, 4),
        peak_tcp_speed_mps=round(peak_tcp_mps, 4),
        peak_torque_nm=round(float(np.max(np.abs(tau_hist))), 3),
        torque_cap_nm=round(tau_cap_nm, 3),
        torque_saturated=bool(saturated),
        steady_state_err_deg=round(math.degrees(ss_err_rad), 4),
        steady_state_tcp_err_mm=round(ss_err_rad * tcp_lever_m * 1000.0, 3),
        residual_vib_pk2pk_deg=round(math.degrees(vib_pk2pk_rad), 4),
        residual_vib_tcp_pk2pk_mm=round(vib_pk2pk_rad * tcp_lever_m * 1000.0, 3),
        settle_time_0p5mm_s=settle_s,
        peak_elastic_twist_deg=round(math.degrees(float(np.max(np.abs(twist_hist)))), 4),
        slip_observer_tripped=bool(sto_tripped),
        slip_trip_time_s=round(sto_trip_time, 4) if sto_trip_time is not None else None,
    )


def run_zvd_belt_flex_study() -> dict[str, Any]:
    """Run the complete deterministic Stage-2B ZVD + belt-flex study for Concept C-Rev2.11."""
    i_l3_500 = MUJOCO_LINK_INERTIAS_KGM2["J3_elbow"]["outstretched_500g"]
    i_l3_0 = MUJOCO_LINK_INERTIAS_KGM2["J3_elbow"]["outstretched_0g"]
    i_l2_500 = MUJOCO_LINK_INERTIAS_KGM2["J2_shoulder"]["outstretched_500g"]

    fn_j3_500_nom = math.sqrt(NOMINAL_K_THETA_NM_RAD["J3"] / i_l3_500) / (2.0 * math.pi)
    fn_j3_0_nom = math.sqrt(NOMINAL_K_THETA_NM_RAD["J3"] / i_l3_0) / (2.0 * math.pi)
    fn_j2_500_nom = math.sqrt(NOMINAL_K_THETA_NM_RAD["J2"] / i_l2_500) / (2.0 * math.pi)

    shaper_j3_500 = design_zvd_shaper(fn_j3_500_nom, NOMINAL_ZETA)
    shaper_j3_0 = design_zvd_shaper(fn_j3_0_nom, NOMINAL_ZETA)
    shaper_j2_500 = design_zvd_shaper(fn_j2_500_nom, NOMINAL_ZETA)

    # 1. Analytical ZVD sensitivity curve across +-30% frequency mistuning (Singer-Seering 1990)
    zvd_sensitivity = []
    for ratio in (0.70, 0.75, 0.80, 0.85, 0.90, 0.95, 1.00, 1.05, 1.10, 1.15, 1.20, 1.25, 1.30):
        v_pct = shaper_j3_500.residual_vibration_pct(fn_j3_500_nom * ratio, NOMINAL_ZETA)
        zvd_sensitivity.append({
            "freq_ratio": ratio,
            "residual_vib_pct": round(v_pct, 3),
            "suppression_pct": round(100.0 - v_pct, 3),
        })

    # 2. Core J3 & J2 SLS-compliant trapezoidal jogs (peak TCP <= 0.40 m/s!)
    #    For 25/50/25 trapezoidal jog: v_peak = (4/3) * dq / T
    #    J3 45 deg (0.7854 rad) at T=0.85 s -> v_tcp = (4/3)*(0.7854/0.85)*0.3125 = 0.3850 m/s <= 0.40 m/s!
    #    J2 30 deg (0.5236 rad) at T=1.15 s -> v_tcp = (4/3)*(0.5236/1.15)*0.4738 = 0.2876 m/s <= 0.40 m/s!
    j3_sls_trap_s = 0.85
    j3_sls_quintic_s = 1.20
    j2_sls_trap_s = 1.15

    core_runs: dict[str, dict[str, Any]] = {}
    for mode in ("baseline_unshaped_motor_pd", "zvd_motor_pd", "zvd_plus_belt_ff_amt21"):
        core_runs[f"j3_500g_sls_trap_{mode}"] = asdict(
            simulate_elastic_axis(
                mode=mode,
                axis="J3_elbow",
                payload_g=500,
                i_motor=IA_J3_KGM2,
                i_link=i_l3_500,
                k_theta_actual=NOMINAL_K_THETA_NM_RAD["J3"],
                k_theta_hat=NOMINAL_K_THETA_NM_RAD["J3"],
                zeta_actual=NOMINAL_ZETA,
                tau_grav_peak_nm=GRAV_500G_NM["J3"],
                tau_cap_nm=HOT_CAPS_NM["J3"],
                tcp_lever_m=J3_TCP_LEVER_M,
                gear_ratio=N_J3_TOTAL,
                q_start_deg=-45.0,
                q_end_deg=0.0,
                move_s=j3_sls_trap_s,
                profile="trapezoidal",
                total_s=2.6,
                shaper_fn_hz=fn_j3_500_nom,
            )
        )
        core_runs[f"j3_500g_sls_quintic_{mode}"] = asdict(
            simulate_elastic_axis(
                mode=mode,
                axis="J3_elbow",
                payload_g=500,
                i_motor=IA_J3_KGM2,
                i_link=i_l3_500,
                k_theta_actual=NOMINAL_K_THETA_NM_RAD["J3"],
                k_theta_hat=NOMINAL_K_THETA_NM_RAD["J3"],
                zeta_actual=NOMINAL_ZETA,
                tau_grav_peak_nm=GRAV_500G_NM["J3"],
                tau_cap_nm=HOT_CAPS_NM["J3"],
                tcp_lever_m=J3_TCP_LEVER_M,
                gear_ratio=N_J3_TOTAL,
                q_start_deg=-45.0,
                q_end_deg=0.0,
                move_s=j3_sls_quintic_s,
                profile="quintic",
                total_s=2.6,
                shaper_fn_hz=fn_j3_500_nom,
            )
        )
        core_runs[f"j2_500g_sls_trap_{mode}"] = asdict(
            simulate_elastic_axis(
                mode=mode,
                axis="J2_shoulder",
                payload_g=500,
                i_motor=IA_J2_KGM2,
                i_link=i_l2_500,
                k_theta_actual=NOMINAL_K_THETA_NM_RAD["J2"],
                k_theta_hat=NOMINAL_K_THETA_NM_RAD["J2"],
                zeta_actual=NOMINAL_ZETA,
                tau_grav_peak_nm=GRAV_500G_NM["J2"],
                tau_cap_nm=HOT_CAPS_NM["J2"],
                tcp_lever_m=J2_TCP_LEVER_M,
                gear_ratio=N_J2_TOTAL,
                q_start_deg=-30.0,
                q_end_deg=0.0,
                move_s=j2_sls_trap_s,
                profile="trapezoidal",
                total_s=2.8,
                shaper_fn_hz=fn_j2_500_nom,
            )
        )

    # 3. 0 g payload paired baseline vs payload-scheduled ZVD+AMT21 runs
    for mode_0g in ("baseline_unshaped_motor_pd", "zvd_plus_belt_ff_amt21"):
        core_runs[f"j3_0g_sls_trap_{mode_0g}"] = asdict(
            simulate_elastic_axis(
                mode=mode_0g,
                axis="J3_elbow",
                payload_g=0,
                i_motor=IA_J3_KGM2,
                i_link=i_l3_0,
                k_theta_actual=NOMINAL_K_THETA_NM_RAD["J3"],
                k_theta_hat=NOMINAL_K_THETA_NM_RAD["J3"],
                zeta_actual=NOMINAL_ZETA,
                tau_grav_peak_nm=GRAV_0G_NM["J3"],
                tau_cap_nm=HOT_CAPS_NM["J3"],
                tcp_lever_m=J3_TCP_LEVER_M,
                gear_ratio=N_J3_TOTAL,
                q_start_deg=-45.0,
                q_end_deg=0.0,
                move_s=j3_sls_trap_s,
                profile="trapezoidal",
                total_s=2.4,
                shaper_fn_hz=fn_j3_0_nom,
            )
        )

    # 4. Robustness sweep over empirical K_theta uncertainty [80..320 N*m/rad] (+-40% & 2x extremes)
    #    with FIXED nominal shaper (fn_j3_500_nom) & nominal K_hat = 160 N*m/rad (worst-case mistuning!)
    stiffness_sweep: list[dict[str, Any]] = []
    for k_act in K_SWEEP_J3_NM_RAD:
        base_r = simulate_elastic_axis(
            mode="baseline_unshaped_motor_pd",
            axis="J3_elbow",
            payload_g=500,
            i_motor=IA_J3_KGM2,
            i_link=i_l3_500,
            k_theta_actual=k_act,
            k_theta_hat=NOMINAL_K_THETA_NM_RAD["J3"],
            zeta_actual=NOMINAL_ZETA,
            tau_grav_peak_nm=GRAV_500G_NM["J3"],
            tau_cap_nm=HOT_CAPS_NM["J3"],
            tcp_lever_m=J3_TCP_LEVER_M,
            gear_ratio=N_J3_TOTAL,
            q_start_deg=-45.0,
            q_end_deg=0.0,
            move_s=j3_sls_trap_s,
            profile="trapezoidal",
            total_s=2.8,
            shaper_fn_hz=fn_j3_500_nom,
        )
        ctrl_r = simulate_elastic_axis(
            mode="zvd_plus_belt_ff_amt21",
            axis="J3_elbow",
            payload_g=500,
            i_motor=IA_J3_KGM2,
            i_link=i_l3_500,
            k_theta_actual=k_act,
            k_theta_hat=NOMINAL_K_THETA_NM_RAD["J3"],
            zeta_actual=NOMINAL_ZETA,
            tau_grav_peak_nm=GRAV_500G_NM["J3"],
            tau_cap_nm=HOT_CAPS_NM["J3"],
            tcp_lever_m=J3_TCP_LEVER_M,
            gear_ratio=N_J3_TOTAL,
            q_start_deg=-45.0,
            q_end_deg=0.0,
            move_s=j3_sls_trap_s,
            profile="trapezoidal",
            total_s=2.8,
            shaper_fn_hz=fn_j3_500_nom,
        )
        static_twist_deg = math.degrees(GRAV_500G_NM["J3"] / k_act)
        stiffness_sweep.append({
            "k_theta_actual_nm_rad": k_act,
            "k_ratio_vs_nom": round(k_act / NOMINAL_K_THETA_NM_RAD["J3"], 2),
            "fn_actual_hz": ctrl_r.fn_actual_hz,
            "fn_ratio_vs_shaper": round(ctrl_r.fn_actual_hz / fn_j3_500_nom, 3),
            "static_500g_twist_deg": round(static_twist_deg, 3),
            "margin_below_2p5deg_sto_deg": round(SLIP_OBSERVER_TRIP_DEG - static_twist_deg, 3),
            "baseline_ss_tcp_err_mm": base_r.steady_state_tcp_err_mm,
            "zvd_amt21_ss_tcp_err_mm": ctrl_r.steady_state_tcp_err_mm,
            "baseline_vib_tcp_mm": base_r.residual_vib_tcp_pk2pk_mm,
            "zvd_amt21_vib_tcp_mm": ctrl_r.residual_vib_tcp_pk2pk_mm,
            "vib_reduction_pct": round(
                100.0 * (1.0 - ctrl_r.residual_vib_tcp_pk2pk_mm / max(1e-6, base_r.residual_vib_tcp_pk2pk_mm)),
                1,
            ),
            "zvd_amt21_peak_torque_nm": ctrl_r.peak_torque_nm,
            "zvd_amt21_torque_saturated": ctrl_r.torque_saturated,
            "zvd_amt21_peak_twist_deg": ctrl_r.peak_elastic_twist_deg,
            "false_sto_trip": ctrl_r.slip_observer_tripped,
        })

    # 5. Damping uncertainty sweep zeta in [0.03, 0.06, 0.12]
    damping_sweep: list[dict[str, Any]] = []
    for z_act in ZETA_SWEEP:
        base_z = simulate_elastic_axis(
            mode="baseline_unshaped_motor_pd",
            axis="J3_elbow",
            payload_g=500,
            i_motor=IA_J3_KGM2,
            i_link=i_l3_500,
            k_theta_actual=NOMINAL_K_THETA_NM_RAD["J3"],
            k_theta_hat=NOMINAL_K_THETA_NM_RAD["J3"],
            zeta_actual=z_act,
            tau_grav_peak_nm=GRAV_500G_NM["J3"],
            tau_cap_nm=HOT_CAPS_NM["J3"],
            tcp_lever_m=J3_TCP_LEVER_M,
            gear_ratio=N_J3_TOTAL,
            q_start_deg=-45.0,
            q_end_deg=0.0,
            move_s=j3_sls_trap_s,
            profile="trapezoidal",
            total_s=2.6,
            shaper_fn_hz=fn_j3_500_nom,
        )
        ctrl_z = simulate_elastic_axis(
            mode="zvd_plus_belt_ff_amt21",
            axis="J3_elbow",
            payload_g=500,
            i_motor=IA_J3_KGM2,
            i_link=i_l3_500,
            k_theta_actual=NOMINAL_K_THETA_NM_RAD["J3"],
            k_theta_hat=NOMINAL_K_THETA_NM_RAD["J3"],
            zeta_actual=z_act,
            tau_grav_peak_nm=GRAV_500G_NM["J3"],
            tau_cap_nm=HOT_CAPS_NM["J3"],
            tcp_lever_m=J3_TCP_LEVER_M,
            gear_ratio=N_J3_TOTAL,
            q_start_deg=-45.0,
            q_end_deg=0.0,
            move_s=j3_sls_trap_s,
            profile="trapezoidal",
            total_s=2.6,
            shaper_fn_hz=fn_j3_500_nom,
        )
        damping_sweep.append({
            "zeta_actual": z_act,
            "baseline_vib_tcp_mm": base_z.residual_vib_tcp_pk2pk_mm,
            "zvd_amt21_vib_tcp_mm": ctrl_z.residual_vib_tcp_pk2pk_mm,
            "zvd_amt21_ss_tcp_err_mm": ctrl_z.steady_state_tcp_err_mm,
            "vib_reduction_pct": round(
                100.0 * (1.0 - ctrl_z.residual_vib_tcp_pk2pk_mm / max(1e-6, base_z.residual_vib_tcp_pk2pk_mm)),
                1,
            ),
        })

    # 6. Dual fault-injection proofs:
    #    (a) Instantaneous 3.0 deg registration slip -> STO trip within <= 2 ms (1 RS-485 frame)
    #    (b) Dynamic 1-tooth (8.18 deg on 44T elbow pulley) mechanical belt jump -> STO trip within <= 20 ms
    fault_reg = simulate_elastic_axis(
        mode="fault_injection",
        axis="J3_elbow",
        payload_g=500,
        i_motor=IA_J3_KGM2,
        i_link=i_l3_500,
        k_theta_actual=NOMINAL_K_THETA_NM_RAD["J3"],
        k_theta_hat=NOMINAL_K_THETA_NM_RAD["J3"],
        zeta_actual=NOMINAL_ZETA,
        tau_grav_peak_nm=GRAV_500G_NM["J3"],
        tau_cap_nm=HOT_CAPS_NM["J3"],
        tcp_lever_m=J3_TCP_LEVER_M,
        gear_ratio=N_J3_TOTAL,
        q_start_deg=-45.0,
        q_end_deg=0.0,
        move_s=j3_sls_trap_s,
        profile="trapezoidal",
        total_s=1.0,
        shaper_fn_hz=fn_j3_500_nom,
        inject_instant_reg_offset_deg=3.0,
        inject_tooth_jump_t_s=0.50,
    )
    fault_reg_ms = round((fault_reg.slip_trip_time_s - 0.50) * 1000.0, 2) if fault_reg.slip_trip_time_s is not None else None

    fault_1tooth = simulate_elastic_axis(
        mode="fault_injection",
        axis="J3_elbow",
        payload_g=500,
        i_motor=IA_J3_KGM2,
        i_link=i_l3_500,
        k_theta_actual=NOMINAL_K_THETA_NM_RAD["J3"],
        k_theta_hat=NOMINAL_K_THETA_NM_RAD["J3"],
        zeta_actual=NOMINAL_ZETA,
        tau_grav_peak_nm=GRAV_500G_NM["J3"],
        tau_cap_nm=HOT_CAPS_NM["J3"],
        tcp_lever_m=J3_TCP_LEVER_M,
        gear_ratio=N_J3_TOTAL,
        q_start_deg=-45.0,
        q_end_deg=0.0,
        move_s=j3_sls_trap_s,
        profile="trapezoidal",
        total_s=1.0,
        shaper_fn_hz=fn_j3_500_nom,
        inject_tooth_jump_deg=ELBOW_44T_ONE_TOOTH_DEG,
        inject_tooth_jump_t_s=0.50,
    )
    fault_1tooth_ms = round((fault_1tooth.slip_trip_time_s - 0.50) * 1000.0, 2) if fault_1tooth.slip_trip_time_s is not None else None

    # 7. J1 Base Slew ZVD-SLS compatibility check (2.80 s cubic vs 3.50 s quintic minimum-jerk!)
    m11_500 = MUJOCO_LINK_INERTIAS_KGM2["J1_base_full"]["outstretched_500g"]
    fn_j1_screen_hz = math.sqrt(450.0 / m11_500) / (2.0 * math.pi)
    shaper_j1 = design_zvd_shaper(fn_j1_screen_hz, 0.08)

    _, q1_cub, qd1_cub, qdd1_cub = build_trajectory(0.0, math.pi / 2.0, move_s=2.80, total_s=3.40, profile="cubic")
    qd1_cub_zvd = convolve_zvd_signal(qd1_cub, shaper_j1, pad_value=0.0)
    qdd1_cub_zvd = convolve_zvd_signal(qdd1_cub, shaper_j1, pad_value=0.0)

    _, q1_quin, qd1_quin, qdd1_quin = build_trajectory(0.0, math.pi / 2.0, move_s=3.50, total_s=4.10, profile="quintic")
    qd1_quin_zvd = convolve_zvd_signal(qd1_quin, shaper_j1, pad_value=0.0)
    qdd1_quin_zvd = convolve_zvd_signal(qdd1_quin, shaper_j1, pad_value=0.0)

    j1_sls_check = {
        "m11_500g_kgm2": m11_500,
        "j1_cont_cap_nm": HOT_CAPS_NM["J1"],
        "assumed_gear_stiffness_nm_rad_bench_tbd": 450.0,
        "fn_screen_hz": round(fn_j1_screen_hz, 3),
        "zvd_duration_s": round(shaper_j1.damped_period_s, 4),
        "cubic_2p80s_raw_peak_tcp_mps": round(float(np.max(np.abs(qd1_cub))) * J2_TCP_LEVER_M, 4),
        "cubic_2p80s_zvd_peak_tcp_mps": round(float(np.max(np.abs(qd1_cub_zvd))) * J2_TCP_LEVER_M, 4),
        "cubic_2p80s_zvd_peak_tau_nm": round(float(np.max(np.abs(qdd1_cub_zvd))) * m11_500, 3),
        "quintic_3p50s_raw_peak_tcp_mps": round(float(np.max(np.abs(qd1_quin))) * J2_TCP_LEVER_M, 4),
        "quintic_3p50s_zvd_peak_tcp_mps": round(float(np.max(np.abs(qd1_quin_zvd))) * J2_TCP_LEVER_M, 4),
        "quintic_3p50s_zvd_peak_tau_nm": round(float(np.max(np.abs(qdd1_quin_zvd))) * m11_500, 3),
        "preserves_0p40mps_sls_cap_both_profiles": bool(
            float(np.max(np.abs(qd1_cub_zvd))) * J2_TCP_LEVER_M <= 0.40
            and float(np.max(np.abs(qd1_quin_zvd))) * J2_TCP_LEVER_M <= 0.40
        ),
        "within_j1_cont_cap_both_profiles": bool(
            float(np.max(np.abs(qdd1_cub_zvd))) * m11_500 <= HOT_CAPS_NM["J1"]
            and float(np.max(np.abs(qdd1_quin_zvd))) * m11_500 <= HOT_CAPS_NM["J1"]
        ),
    }

    # 8. Conservative upper-rounded minimum required empirical J3 belt stiffness for >= 0.700 deg STO margin
    k_j3_min_for_sto_margin = math.ceil((GRAV_500G_NM["J3"] / math.radians(SLIP_OBSERVER_TRIP_DEG - 0.7)) * 10.0) / 10.0

    # Machine-checkable invariants
    invariants = {
        "zvd_weights_sum_to_unity_and_positive": (
            abs(sum(shaper_j3_500.amplitudes) - 1.0) < 1e-12
            and all(a > 0.0 for a in shaper_j3_500.amplitudes)
            and abs(float(np.sum(shaper_j3_500.discrete_kernel())) - 1.0) < 1e-12
        ),
        "zvd_analytical_suppression_gt_95pct_pm15_and_gt_91pct_pm20": (
            all(row["suppression_pct"] > 95.0 for row in zvd_sensitivity if 0.85 <= row["freq_ratio"] <= 1.15)
            and all(row["suppression_pct"] > 91.0 for row in zvd_sensitivity if 0.80 <= row["freq_ratio"] <= 1.20)
            and any(row["freq_ratio"] == 1.0 and row["residual_vib_pct"] == 0.0 for row in zvd_sensitivity)
        ),
        "j3_500g_sls_steady_droop_reduced_below_0p25mm": (
            core_runs["j3_500g_sls_trap_baseline_unshaped_motor_pd"]["steady_state_tcp_err_mm"] > 5.0
            and core_runs["j3_500g_sls_trap_zvd_plus_belt_ff_amt21"]["steady_state_tcp_err_mm"] < 0.25
        ),
        "j2_500g_sls_steady_droop_reduced_below_0p25mm": (
            core_runs["j2_500g_sls_trap_baseline_unshaped_motor_pd"]["steady_state_tcp_err_mm"] > 6.0
            and core_runs["j2_500g_sls_trap_zvd_plus_belt_ff_amt21"]["steady_state_tcp_err_mm"] < 0.25
        ),
        "j3_500g_trap_vib_reduced_over_80pct": (
            core_runs["j3_500g_sls_trap_zvd_plus_belt_ff_amt21"]["residual_vib_tcp_pk2pk_mm"]
            < 0.20 * core_runs["j3_500g_sls_trap_baseline_unshaped_motor_pd"]["residual_vib_tcp_pk2pk_mm"]
        ),
        "pm40pct_stiffness_sweep_zero_false_sto_and_sub_0p35mm_ss": all(
            (not r["false_sto_trip"]) and (r["zvd_amt21_ss_tcp_err_mm"] < 0.35)
            for r in stiffness_sweep
            if 96.0 <= r["k_theta_actual_nm_rad"] <= 224.0
        ),
        "all_sls_moves_respect_torque_and_0p40mps_caps": (
            core_runs["j3_500g_sls_trap_zvd_plus_belt_ff_amt21"]["peak_tcp_speed_mps"] <= 0.40
            and not core_runs["j3_500g_sls_trap_zvd_plus_belt_ff_amt21"]["torque_saturated"]
            and core_runs["j2_500g_sls_trap_zvd_plus_belt_ff_amt21"]["peak_tcp_speed_mps"] <= 0.40
            and not core_runs["j2_500g_sls_trap_zvd_plus_belt_ff_amt21"]["torque_saturated"]
            and j1_sls_check["preserves_0p40mps_sls_cap_both_profiles"]
            and j1_sls_check["within_j1_cont_cap_both_profiles"]
        ),
        "coaxial_slip_observer_trips_instant_3deg_le_2ms_and_dynamic_1tooth_le_20ms": (
            fault_reg.slip_observer_tripped
            and fault_reg_ms is not None
            and fault_reg_ms <= 2.0
            and fault_1tooth.slip_observer_tripped
            and fault_1tooth_ms is not None
            and fault_1tooth_ms <= 20.0
        ),
    }

    return {
        "schema": "tx101_stage2_zvd_belt_flex_control_v1",
        "variant": "c_rev211",
        "status": "SIM_SCREENING_ONLY",
        "open_gates": "G2-G15 OPEN",
        "stage2_full_metal_ready": False,
        "frozen_cad_modified": False,
        "empirical_stiffness_and_damping_status": "BENCH_TBD (G2/G3/G12 static deflection + impulse-hammer identification required before hardware gain lock)",
        "physics_anchors": {
            "L1_mm": L1_MM,
            "L2_mm": L2_MM,
            "L3_mm": L3_MM,
            "full_reach_mm": FULL_REACH_MM,
            "coaxial_coupling_c": round(COAX_C, 4),
            "gear_ratios": {"J2": N_J2_TOTAL, "J3": N_J3_TOTAL},
            "elbow_44t_one_tooth_deg": round(ELBOW_44T_ONE_TOOTH_DEG, 4),
            "reflected_rotor_inertias_kgm2": {
                "IA_J1": IA_J1_KGM2,
                "IA_J2": round(IA_J2_KGM2, 6),
                "IA_J3": round(IA_J3_KGM2, 6),
            },
            "mujoco_link_inertias_kgm2": MUJOCO_LINK_INERTIAS_KGM2,
            "hot_65c_continuous_caps_nm": HOT_CAPS_NM,
            "worst_case_500g_gravity_nm": GRAV_500G_NM,
            "ctrl_hz": CTRL_HZ,
            "amt21_bits": AMT21_BITS,
            "amt21_lsb_deg": round(AMT21_LSB_DEG, 5),
            "amt21_lsb_tcp_j3_mm": round(AMT21_LSB_RAD * J3_TCP_LEVER_M * 1000.0, 4),
            "rs485_delay_ms": RS485_DELAY_STEPS,
            "slip_observer_sto_trip_deg": SLIP_OBSERVER_TRIP_DEG,
            "min_j3_belt_stiffness_for_0p7deg_sto_margin_nm_rad": k_j3_min_for_sto_margin,
            "model_scope_note": "Decoupled single-axis 2-mass elastic-joint screening with causal 80 Hz LPF motor velocity from delayed 14-bit AMT212D-V (zero plant-state peeking); J2 omits coaxial J3 elastic cross-stiffness (+c^2*K_theta3) & M_23 inertial coupling and uses locked-motor fn=sqrt(K/I_L)/(2*pi). Empirical closed-loop modes are BENCH_TBD.",
        },
        "zvd_shapers": {
            "J3_500g_nominal": {
                "fn_hz": round(shaper_j3_500.fn_hz, 3),
                "zeta": shaper_j3_500.zeta,
                "amplitudes": [round(a, 6) for a in shaper_j3_500.amplitudes],
                "times_s": [round(ts, 5) for ts in shaper_j3_500.times_s],
                "damped_period_s": round(shaper_j3_500.damped_period_s, 5),
            },
            "J3_0g_nominal": {
                "fn_hz": round(shaper_j3_0.fn_hz, 3),
                "zeta": shaper_j3_0.zeta,
                "amplitudes": [round(a, 6) for a in shaper_j3_0.amplitudes],
                "times_s": [round(ts, 5) for ts in shaper_j3_0.times_s],
                "damped_period_s": round(shaper_j3_0.damped_period_s, 5),
            },
            "J2_500g_nominal": {
                "fn_hz": round(shaper_j2_500.fn_hz, 3),
                "zeta": shaper_j2_500.zeta,
                "amplitudes": [round(a, 6) for a in shaper_j2_500.amplitudes],
                "times_s": [round(ts, 5) for ts in shaper_j2_500.times_s],
                "damped_period_s": round(shaper_j2_500.damped_period_s, 5),
            },
            "analytical_sensitivity_curve": zvd_sensitivity,
        },
        "core_benchmarks": core_runs,
        "j3_stiffness_uncertainty_sweep": stiffness_sweep,
        "j3_damping_uncertainty_sweep": damping_sweep,
        "fault_injection_coaxial_slip": {
            "instant_3deg_registration_slip": {
                "injected_offset_deg": 3.0,
                "injected_at_s": 0.50,
                "sto_tripped": fault_reg.slip_observer_tripped,
                "sto_trip_time_s": fault_reg.slip_trip_time_s,
                "detection_latency_ms": fault_reg_ms,
                "peak_observed_residual_deg": fault_reg.peak_elastic_twist_deg,
            },
            "dynamic_1tooth_44t_belt_jump": {
                "injected_jump_deg": round(ELBOW_44T_ONE_TOOTH_DEG, 4),
                "injected_at_s": 0.50,
                "sto_tripped": fault_1tooth.slip_observer_tripped,
                "sto_trip_time_s": fault_1tooth.slip_trip_time_s,
                "detection_latency_ms": fault_1tooth_ms,
                "peak_observed_residual_deg": fault_1tooth.peak_elastic_twist_deg,
            },
        },
        "j1_sls_zvd_compatibility": j1_sls_check,
        "invariants": invariants,
        "all_invariants_pass": all(invariants.values()),
    }


def render_markdown(data: dict[str, Any]) -> str:
    pa = data["physics_anchors"]
    cb = data["core_benchmarks"]
    sh3 = data["zvd_shapers"]["J3_500g_nominal"]
    sh3_0 = data["zvd_shapers"]["J3_0g_nominal"]
    sh2 = data["zvd_shapers"]["J2_500g_nominal"]
    fj_reg = data["fault_injection_coaxial_slip"]["instant_3deg_registration_slip"]
    fj_1t = data["fault_injection_coaxial_slip"]["dynamic_1tooth_44t_belt_jump"]
    j1 = data["j1_sls_zvd_compatibility"]

    b_j3_v = cb["j3_500g_sls_trap_baseline_unshaped_motor_pd"]["residual_vib_tcp_pk2pk_mm"]
    c_j3_v = cb["j3_500g_sls_trap_zvd_plus_belt_ff_amt21"]["residual_vib_tcp_pk2pk_mm"]
    red_j3_pct = 100.0 * (1.0 - c_j3_v / max(1e-6, b_j3_v))
    b_j2_v = cb["j2_500g_sls_trap_baseline_unshaped_motor_pd"]["residual_vib_tcp_pk2pk_mm"]
    c_j2_v = cb["j2_500g_sls_trap_zvd_plus_belt_ff_amt21"]["residual_vib_tcp_pk2pk_mm"]
    red_j2_pct = 100.0 * (1.0 - c_j2_v / max(1e-6, b_j2_v))

    lines: list[str] = [
        "# TX-101 Stage-2 `Concept C-Rev2.11` — ZVD Input Shaping & Dual-Encoder Belt-Flex Feedforward Study (`G12`/`G14`)",
        "",
        "> **Status:** `SIM_SCREENING_ONLY` · **Physical Bench Gates:** `G2–G15 OPEN` · **`stage2_full_metal_ready = false`** · **Frozen CAD Churn:** `0` lines",
        f"> **Empirical Parameters:** `{data['empirical_stiffness_and_damping_status']}`",
        "> **Machine-Readable SSOT:** [`docs/concept_c_rev211_zvd_belt_flex_study.json`](concept_c_rev211_zvd_belt_flex_study.json) · **Generator:** [`software/tx101_zvd_belt_flex_control.py`](../software/tx101_zvd_belt_flex_control.py)",
        "",
        "---",
        "",
        "## 1. Executive Summary & Zero-BOM-Cost Control Architecture",
        "",
        "TX-101 `Concept C-Rev2.11` already mounts **dual `14-bit` `AMT212D-V` encoders** on its belt-driven coaxial axes (`j2_enc, j3_enc` on the motor rear shafts + `j2_out_enc, j3_out_enc` on the joint output shafts, polled at `1 kHz` over `2 Mbaud` RS-485 at `36.0%` active 4-enc / `54.01%` 6-enc bus utilization; `0.02197°` output LSB = `0.120 mm` TCP at `J3`). Without modifying any CAD part or adding hardware BOM cost, combining **Singer-Seering ZVD (Zero Vibration & Derivative) 3-impulse input shaping** (applied jointly to the link trajectory and gravity-windup motor feedforward) with **band-limited `AMT212D-V` output-shaft residual feedback** solves two real belt-drivetrain problems simultaneously:",
        "",
        f"1. **Static `500 g` Payload Belt Droop Eliminated (`> 98%` reduction):** Under `500 g` outstretched (`τ_J3 = 2.954 N·m`, `τ_J2 = 3.801 N·m`), motor-only PD suffers **`{cb['j3_500g_sls_trap_baseline_unshaped_motor_pd']['steady_state_tcp_err_mm']:.2f} mm`** (`J3`) and **`{cb['j2_500g_sls_trap_baseline_unshaped_motor_pd']['steady_state_tcp_err_mm']:.2f} mm`** (`J2`) of static TCP droop at nominal screening stiffness (`160 / 280 N·m/rad`, `BENCH_TBD`). ZVD-shaped windup feedforward + `1 kHz` `14-bit` `AMT212D-V` outer-loop trim pulls steady error down to **`{cb['j3_500g_sls_trap_zvd_plus_belt_ff_amt21']['steady_state_tcp_err_mm']:.3f} mm`** (`J3`) and **`{cb['j2_500g_sls_trap_zvd_plus_belt_ff_amt21']['steady_state_tcp_err_mm']:.3f} mm`** (`J2`).",
        f"2. **Post-Move Residual Tip Ringing Crushed (`{red_j3_pct:.1f}%` `J3` / `{red_j2_pct:.1f}%` `J2` on SLS jogs):** On the SLS-compliant `0.85 s` `45°` `500 g` trapezoidal elbow move (`0.385 m/s <= 0.40 m/s`), ZVD + shaped windup FF + causal `AMT212D-V` velocity/twist damping drops post-move TCP peak-to-peak ringing from **`{b_j3_v:.2f} mm`** down to **`{c_j3_v:.2f} mm`** (`{red_j3_pct:.1f}%`; `J2` `1.15 s` SLS trap: **`{b_j2_v:.2f} → {c_j2_v:.2f} mm`**, `{red_j2_pct:.1f}%`; analytical Singer-Seering ZVD suppression **`> 95%`** across `±15%` frequency / `±30%` stiffness and **`> 91%`** across `±20%` frequency / `±40%` stiffness) while strictly preserving convexity (`∑A_i = 1`, `A_i > 0`) so ISO/TS 15066 `0.40 m/s` SLS speed caps are never exceeded.",
        f"3. **`G2/G3` Hardware Acceptance Floor & `G12` Trajectory-Profile Catch:** Keeping `>= 0.70°` static false-trip margin below the non-bypassable `2.5°` STO latch under `500 g` requires empirical elbow belt+gearbox torsional stiffness **`K_θ,J3 >= {pa['min_j3_belt_stiffness_for_0p7deg_sto_margin_nm_rad']:.1f} N·m/rad`** (`80 N·m/rad` drops static margin to `+0.384°`, whereas `96..224 N·m/rad` keeps `>= 0.737°` margin with zero false STO trips). On `J1`, `90°` `0.40 m/s` SLS requires `>= 2.80 s` for **cubic** profiles (`1.5·Δq/T`) and **`>= 3.50 s`** for **quintic minimum-jerk** profiles (`1.875·Δq/T`).",
        f"4. **Modeling Scope Honesty Note:** {pa['model_scope_note']}",
        "",
        "---",
        "",
        "## 2. Live MuJoCo `4.2.0` Inertia Anchors & ZVD Shaper Parameters (`BENCH_TBD` `K_θ`, `ζ`)",
        "",
        "| Axis / Load State | Link Inertia `I_L` (`kg·m²`) | Reflected Rotor `I_m` (`kg·m²`) | Screening `K_θ` (`N·m/rad`, `BENCH_TBD`) | `f_n` (`Hz`) | ZVD Amplitudes `(A1, A2, A3)` | ZVD Duration `T_d` (`ms`) |",
        "| :--- | :---: | :---: | :---: | :---: | :---: | :---: |",
        f"| **`J3` Elbow (`500 g` outstretched)** | `{pa['mujoco_link_inertias_kgm2']['J3_elbow']['outstretched_500g']:.6f}` | `{pa['reflected_rotor_inertias_kgm2']['IA_J3']:.6f}` | `160.0` | `{sh3['fn_hz']:.3f}` | `({sh3['amplitudes'][0]:.4f}, {sh3['amplitudes'][1]:.4f}, {sh3['amplitudes'][2]:.4f})` | `{sh3['damped_period_s']*1000.0:.1f}` |",
        f"| **`J3` Elbow (`0 g` outstretched)** | `{pa['mujoco_link_inertias_kgm2']['J3_elbow']['outstretched_0g']:.6f}` | `{pa['reflected_rotor_inertias_kgm2']['IA_J3']:.6f}` | `160.0` | `{sh3_0['fn_hz']:.3f}` | `({sh3_0['amplitudes'][0]:.4f}, {sh3_0['amplitudes'][1]:.4f}, {sh3_0['amplitudes'][2]:.4f})` | `{sh3_0['damped_period_s']*1000.0:.1f}` |",
        f"| **`J2` Shoulder (`500 g` outstretched)** | `{pa['mujoco_link_inertias_kgm2']['J2_shoulder']['outstretched_500g']:.6f}` | `{pa['reflected_rotor_inertias_kgm2']['IA_J2']:.6f}` | `280.0` | `{sh2['fn_hz']:.3f}` | `({sh2['amplitudes'][0]:.4f}, {sh2['amplitudes'][1]:.4f}, {sh2['amplitudes'][2]:.4f})` | `{sh2['damped_period_s']*1000.0:.1f}` |",
        f"| **`J1` Base Slew (`500 g` SLS)** | `{j1['m11_500g_kgm2']:.5f}` *(full `M11`)* | `{pa['reflected_rotor_inertias_kgm2']['IA_J1']:.4f}` | `450.0` *(spur/bevel)* | `{j1['fn_screen_hz']:.3f}` | `3-impulse ZVD` | `{j1['zvd_duration_s']*1000.0:.1f}` |",
        "",
        "---",
        "",
        "## 3. 1 kHz Discrete-Time 2-Mass Simulation Results (`14-bit` `AMT212D-V` + `1 ms` RS-485 Delay)",
        "",
        "| Benchmark Case | Controller Mode | Peak TCP Speed (`m/s`) | Peak Torque / Cap (`N·m`) | Steady TCP Error (`mm`) | Post-Move TCP Ringing (`mm` pk-pk) | `0.5 mm` Settle (`s`) | Peak Belt Twist (`deg`) |",
        "| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]
    ordered_keys = [
        ("`J3` 500 g `45°` SLS Trap (`0.85 s`)", "j3_500g_sls_trap_baseline_unshaped_motor_pd"),
        ("`J3` 500 g `45°` SLS Trap (`0.85 s`)", "j3_500g_sls_trap_zvd_motor_pd"),
        ("`J3` 500 g `45°` SLS Trap (`0.85 s`)", "j3_500g_sls_trap_zvd_plus_belt_ff_amt21"),
        ("`J3` 500 g `45°` SLS Quintic (`1.20 s`)", "j3_500g_sls_quintic_baseline_unshaped_motor_pd"),
        ("`J3` 500 g `45°` SLS Quintic (`1.20 s`)", "j3_500g_sls_quintic_zvd_motor_pd"),
        ("`J3` 500 g `45°` SLS Quintic (`1.20 s`)", "j3_500g_sls_quintic_zvd_plus_belt_ff_amt21"),
        ("`J2` 500 g `30°` SLS Trap (`1.15 s`)", "j2_500g_sls_trap_baseline_unshaped_motor_pd"),
        ("`J2` 500 g `30°` SLS Trap (`1.15 s`)", "j2_500g_sls_trap_zvd_motor_pd"),
        ("`J2` 500 g `30°` SLS Trap (`1.15 s`)", "j2_500g_sls_trap_zvd_plus_belt_ff_amt21"),
        ("`J3` 0 g `45°` SLS Trap (`0.85 s`)", "j3_0g_sls_trap_baseline_unshaped_motor_pd"),
        ("`J3` 0 g `45°` SLS Trap (`0.85 s`)", "j3_0g_sls_trap_zvd_plus_belt_ff_amt21"),
    ]
    for label, key in ordered_keys:
        r = cb[key]
        st = f"{r['settle_time_0p5mm_s']:.3f}" if r["settle_time_0p5mm_s"] is not None else "never (>0.5 mm)"
        lines.append(
            f"| {label} | `{r['mode']}` | `{r['peak_tcp_speed_mps']:.4f}` | `{r['peak_torque_nm']:.3f} / {r['torque_cap_nm']:.2f}` | `{r['steady_state_tcp_err_mm']:.3f}` | `{r['residual_vib_tcp_pk2pk_mm']:.3f}` | `{st}` | `{r['peak_elastic_twist_deg']:.3f}` |"
        )

    lines += [
        "",
        f"- **`J1` Base Slew (`90°`, `500 g`, `0.40 m/s` SLS):**",
        f"  - **Cubic (`2.80 s`):** ZVD peak TCP speed **`{j1['cubic_2p80s_zvd_peak_tcp_mps']:.4f} m/s`** (raw `{j1['cubic_2p80s_raw_peak_tcp_mps']:.4f} m/s`, `<= 0.40 m/s`), peak torque **`{j1['cubic_2p80s_zvd_peak_tau_nm']:.3f} N·m`** (`<< {j1['j1_cont_cap_nm']:.2f} N·m`).",
        f"  - **Quintic Minimum-Jerk (`3.50 s`):** ZVD peak TCP speed **`{j1['quintic_3p50s_zvd_peak_tcp_mps']:.4f} m/s`** (raw `{j1['quintic_3p50s_raw_peak_tcp_mps']:.4f} m/s`, `<= 0.40 m/s`), peak torque **`{j1['quintic_3p50s_zvd_peak_tau_nm']:.3f} N·m`** (`<< {j1['j1_cont_cap_nm']:.2f} N·m`).",
        "",
        "---",
        "",
        "## 4. `±40%` & `2×` Stiffness Uncertainty Sweep (`J3` SLS Trap `500 g`, Fixed Nominal `K_hat = 160 N·m/rad`)",
        "",
        "| Actual `K_θ` (`N·m/rad`) | `K / K_nom` | Actual `f_n` (`Hz`) | Static `500 g` Twist (`deg`) | Margin Below `2.5°` STO (`deg`) | Baseline SS Err (`mm`) | ZVD+AMT21 SS Err (`mm`) | Baseline Vib (`mm`) | ZVD+AMT21 Vib (`mm`) | Vib Reduction | Peak τ (`N·m`) / Sat | False STO Trip |",
        "| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]
    for row in data["j3_stiffness_uncertainty_sweep"]:
        sat_lbl = "SAT" if row["zvd_amt21_torque_saturated"] else "ok"
        lines.append(
            f"| `{row['k_theta_actual_nm_rad']:.0f}` | `{row['k_ratio_vs_nom']:.2f}×` | `{row['fn_actual_hz']:.2f}` | `{row['static_500g_twist_deg']:.3f}°` | `{row['margin_below_2p5deg_sto_deg']:+.3f}°` | `{row['baseline_ss_tcp_err_mm']:.2f}` | `{row['zvd_amt21_ss_tcp_err_mm']:.3f}` | `{row['baseline_vib_tcp_mm']:.2f}` | `{row['zvd_amt21_vib_tcp_mm']:.2f}` | `{row['vib_reduction_pct']:.1f}%` | `{row['zvd_amt21_peak_torque_nm']:.3f} ({sat_lbl})` | `{row['false_sto_trip']}` |"
        )

    lines += [
        "",
        "### Damping Ratio Uncertainty Sweep (`ζ ∈ {0.03, 0.06, 0.12}`, `K_θ = 160 N·m/rad`)",
        "",
        "| Actual `ζ` | Baseline Vib (`mm` pk-pk) | ZVD+AMT21 Vib (`mm` pk-pk) | ZVD+AMT21 SS Err (`mm`) | Vib Reduction |",
        "| :---: | :---: | :---: | :---: | :---: |",
    ]
    for row in data["j3_damping_uncertainty_sweep"]:
        lines.append(
            f"| `{row['zeta_actual']:.2f}` | `{row['baseline_vib_tcp_mm']:.3f}` | `{row['zvd_amt21_vib_tcp_mm']:.3f}` | `{row['zvd_amt21_ss_tcp_err_mm']:.3f}` | `{row['vib_reduction_pct']:.1f}%` |"
        )

    lines += [
        "",
        "---",
        "",
        "## 5. Safety Fence Preservation & `G2/G3/G12` Bench Identification Protocol",
        "",
        f"- **Non-Bypassable `2.5°` Coaxial Slip Observer (`G4/G9`):**",
        f"  - Instantaneous `3.0°` encoder/registration slip at `t = 0.500 s`: STO trips at **`t = {fj_reg['sto_trip_time_s']:.4f} s`** (**`{fj_reg['detection_latency_ms']:.1f} ms`**, `<= 2 ms`).",
        f"  - Dynamic `1-tooth` (`8.18°` on `44T` `426-3MGT-15`) mechanical belt jump under `500 g` load at `t = 0.500 s`: STO trips at **`t = {fj_1t['sto_trip_time_s']:.4f} s`** (**`{fj_1t['detection_latency_ms']:.1f} ms`**, `<= 20 ms`), cutting motor torque to `0 N·m` ahead of `SWB-01` engagement.",
        "- **Required `G2/G3/G12` Bench Identification Before Hardware Gain Lock (`BENCH_TBD`):**",
        f"  1. Lock `SWB-01` brakes at `q = (0, 0, 0)` and apply `0..3.0 N·m` dead-weight torque steps at the forearm while logging `AMT212D-V` deflection to measure empirical `K_θ,J2` and `K_θ,J3` (require **`K_θ,J3 >= {pa['min_j3_belt_stiffness_for_0p7deg_sto_margin_nm_rad']:.1f} N·m/rad`** at working belt tension to preserve `>= 0.70°` static STO margin under `500 g`).",
        "  2. Run impulse-hammer / chirp ring-down tests at `0 g` and `500 g` to fit empirical `(f_n, ζ)` and populate the two-point payload-scheduled ZVD table in `G12/G14` firmware.",
        "  3. Re-verify `G4/G9` hardware PL d SLS/STO independently of firmware shaping (`SIM_SCREENING_ONLY`; `G2–G15` remain `OPEN`).",
        "",
        "---",
        "",
        f"## 6. Deterministic Verification Summary (`{sum(1 for v in data['invariants'].values() if v)}/{len(data['invariants'])} PASS`)",
        "",
    ]
    for inv_k, inv_v in data["invariants"].items():
        lines.append(f"- `{inv_k}`: **{'PASS' if inv_v else 'FAIL'}**")
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    ap = argparse.ArgumentParser(description="Run TX-101 Concept C-Rev2.11 ZVD & belt-flex control study.")
    ap.add_argument("--json-out", type=Path, default=DEFAULT_JSON_OUT)
    ap.add_argument("--md-out", type=Path, default=DEFAULT_MD_OUT)
    ap.add_argument("--check", action="store_true", help="Verify committed JSON & MD match generator bit-for-bit.")
    args = ap.parse_args()

    res = run_zvd_belt_flex_study()
    json_text = json.dumps(res, indent=2) + "\n"
    md_text = render_markdown(res)

    if args.check:
        ok = True
        for path, expected in ((args.json_out, json_text), (args.md_out, md_text)):
            if not path.exists() or path.read_text(encoding="utf-8") != expected:
                print(f"DRIFT: {path} does not match generator output!")
                ok = False
        if not res["all_invariants_pass"]:
            print("FAIL: One or more control invariants failed!")
            ok = False
        if not ok:
            return 1
        print(f"OK: {args.json_out.name} and {args.md_out.name} match generator bit-for-bit (all invariants PASS)")
        return 0

    args.json_out.parent.mkdir(parents=True, exist_ok=True)
    args.json_out.write_text(json_text, encoding="utf-8")
    args.md_out.write_text(md_text, encoding="utf-8")
    passed = sum(1 for v in res["invariants"].values() if v)
    print(f"OK: Wrote {args.json_out} and {args.md_out} ({passed}/{len(res['invariants'])} invariants PASS)")
    if not res["all_invariants_pass"]:
        print("FAILED INVARIANTS:", [k for k, v in res["invariants"].items() if not v])
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

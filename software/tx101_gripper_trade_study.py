#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""G13 COTS lead-screw gripper (`J6-LS`) vs. planetary revolute trade study.

Evaluates whether low-cost, widely stocked commodity lead screws (`Tr8x8`,
`Tr8x2`, `M5x0.8` paired with self-lubricating POM/Delrin nuts and non-contact
`AS5600`/`MT6701` Hall angle sensing) make sense on TX-101 -- and quantifies why
lead screws are strictly unsuitable for `J1-J5` while `Tr8x8` is a viable
modular `G13` alternate for `J6`.

Uses exact Shigley power-screw mechanics with grounded constants from
`tx101_wrist_screening.py` and `tx101_power_budget.py`. Zero invented SKUs or
prices; all figures are `SIM_SCREENING_ONLY` pending physical **G13** tests.

Usage:
    python software/tx101_gripper_trade_study.py
"""
from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass

try:
    from tx101_power_budget import USABLE_ENERGY_WH
    from tx101_wrist_screening import (
        EGG_BAND_HIGH_N,
        G_MPS2,
        GRIPPER_COM_X_M,
        GRIPPER_MASS_KG,
        JAW_LEVER_M,
        L_WRIST_M,
        MU_DESIGN_DUSTY,
        j6_required_pad_force_n,
    )
except ImportError:  # pragma: no cover
    from software.tx101_power_budget import USABLE_ENERGY_WH
    from software.tx101_wrist_screening import (
        EGG_BAND_HIGH_N,
        G_MPS2,
        GRIPPER_COM_X_M,
        GRIPPER_MASS_KG,
        JAW_LEVER_M,
        L_WRIST_M,
        MU_DESIGN_DUSTY,
        j6_required_pad_force_n,
    )

# Conservative dry steel-on-POM continuous PV screening ceiling (MPa * m/s)
POM_DRY_PV_LIMIT_MPA_M_S = 0.10
HEAVY_72H_CYCLES = 12_971  # tx101_endurance_sim.py tabletop_heavy 72h count
DEFAULT_STROKE_MM = 35.0
DEFAULT_MOTOR_RPM = 300.0
PLANETARY_REV_EFF = 0.78
ASSUMED_ACTIVE_STATION_W = 30.14  # ~4.3 h planning runtime anchor on 129.6 Wh
EST_J6_HOLD_POWER_W = 1.5         # illustrative backdrivable coil hold draw (OPEN G13)


@dataclass(frozen=True)
class ScrewSpec:
    name: str
    pitch_diameter_mm: float
    lead_mm: float
    thread_half_angle_deg: float
    nut_length_mm: float
    mu_nominal: float = 0.15
    mu_dusty: float = 0.25
    assembly_mass_kg: float = 0.165
    com_distal_j5_m: float = 0.025  # proximal push-rod motor placement
    encoder_type: str = "AS5600/MT6701_hall"
    thread_depth_ratio: float = 0.50  # projected radial flank fraction of pitch
    pitch_mm: float | None = None


@dataclass(frozen=True)
class ScrewMetrics:
    name: str
    mu_used: float
    lead_angle_deg: float
    mu_lock_threshold: float
    forward_eff: float
    self_locking: bool
    backdrivable: bool
    backdrive_eff: float
    axial_force_n: float
    screw_torque_nm: float
    close_speed_mm_s: float
    close_time_s: float
    sliding_vel_m_s: float
    bearing_pressure_mpa: float
    pv_mpa_m_s: float
    pv_ok_dry_pom: bool
    sliding_dist_72h_m: float


SPEC_TR8X8 = ScrewSpec(
    name="j6_ls_tr8x8_pom",
    pitch_diameter_mm=7.0,
    lead_mm=8.0,
    pitch_mm=2.0,  # 4-start trapezoidal
    thread_half_angle_deg=15.0,
    nut_length_mm=12.0,
)
SPEC_TR8X2 = ScrewSpec(
    name="j6_ls_tr8x2_pom",
    pitch_diameter_mm=7.0,
    lead_mm=2.0,
    pitch_mm=2.0,  # 1-start trapezoidal
    thread_half_angle_deg=15.0,
    nut_length_mm=12.0,
)
SPEC_M5X0P8 = ScrewSpec(
    name="j6_ls_m5x0p8_pom",
    pitch_diameter_mm=4.48,
    lead_mm=0.8,
    pitch_mm=0.8,  # ISO metric 60 deg
    thread_half_angle_deg=30.0,
    nut_length_mm=10.0,
    assembly_mass_kg=0.150,
    com_distal_j5_m=0.025,
)


def evaluate_lead_screw(
    spec: ScrewSpec,
    axial_force_n: float,
    *,
    stroke_mm: float = DEFAULT_STROKE_MM,
    motor_rpm: float = DEFAULT_MOTOR_RPM,
    mu: float | None = None,
) -> ScrewMetrics:
    """Compute exact Shigley trapezoidal/metric power-screw metrics."""
    if axial_force_n < 0.0 or stroke_mm <= 0.0 or motor_rpm <= 0.0:
        raise ValueError("force, stroke_mm, and motor_rpm must be valid positive values")
    mu_eff = spec.mu_nominal if mu is None else mu
    d_m = spec.pitch_diameter_mm * 1e-3
    lead_m = spec.lead_mm * 1e-3
    alpha = math.radians(spec.thread_half_angle_deg)

    lam = math.atan2(lead_m, math.pi * d_m)
    phi_eff = math.atan2(mu_eff, math.cos(alpha))
    mu_lock = math.tan(lam) * math.cos(alpha)

    eta_fwd = math.tan(lam) / math.tan(lam + phi_eff)
    self_locking = lam <= phi_eff
    backdrivable = not self_locking
    eta_back = (math.tan(lam - phi_eff) / math.tan(lam)) if backdrivable else 0.0

    # Ideal work per rev = F * l; actual torque includes thread friction
    tau_nm = axial_force_n * lead_m / (2.0 * math.pi * eta_fwd)

    rev_s = motor_rpm / 60.0
    v_close_mm_s = rev_s * spec.lead_mm
    close_time_s = stroke_mm / v_close_mm_s

    # Mean thread flank sliding velocity (m/s)
    v_slide_m_s = rev_s * (math.pi * d_m / math.cos(lam))

    # Projected thread flank bearing area inside POM nut:
    # A_proj ≈ (n_engaged * pi * d_m * flank_h), where flank_h = 0.5 * pitch
    pitch_mm = spec.pitch_mm if spec.pitch_mm is not None else spec.lead_mm
    n_engaged = spec.nut_length_mm / pitch_mm
    flank_h_m = spec.thread_depth_ratio * (pitch_mm * 1e-3)
    area_m2 = max(1e-9, n_engaged * math.pi * d_m * flank_h_m)
    pressure_mpa = (axial_force_n / area_m2) * 1e-6
    pv = pressure_mpa * v_slide_m_s

    # Approximate total helical sliding path over 72 h heavy pick-place duty
    revs_per_cycle = (2.0 * stroke_mm) / spec.lead_mm
    dist_per_rev_m = math.pi * d_m / math.cos(lam)
    sliding_dist_72h_m = HEAVY_72H_CYCLES * revs_per_cycle * dist_per_rev_m

    return ScrewMetrics(
        name=spec.name,
        mu_used=mu_eff,
        lead_angle_deg=round(math.degrees(lam), 3),
        mu_lock_threshold=round(mu_lock, 4),
        forward_eff=round(eta_fwd, 4),
        self_locking=self_locking,
        backdrivable=backdrivable,
        backdrive_eff=round(eta_back, 4),
        axial_force_n=round(axial_force_n, 4),
        screw_torque_nm=round(tau_nm, 5),
        close_speed_mm_s=round(v_close_mm_s, 3),
        close_time_s=round(close_time_s, 3),
        sliding_vel_m_s=round(v_slide_m_s, 4),
        bearing_pressure_mpa=round(pressure_mpa, 4),
        pv_mpa_m_s=round(pv, 5),
        pv_ok_dry_pom=(pv <= POM_DRY_PV_LIMIT_MPA_M_S),
        sliding_dist_72h_m=round(sliding_dist_72h_m, 1),
    )


def _j4_gripper_static_torque_nm(mass_kg: float, com_distal_j5_m: float) -> float:
    return mass_kg * G_MPS2 * (L_WRIST_M + com_distal_j5_m)


def _runtime_gain_for_zero_hold_w_h(hold_power_w: float = EST_J6_HOLD_POWER_W) -> float:
    t_base = USABLE_ENERGY_WH / ASSUMED_ACTIVE_STATION_W
    t_saved = USABLE_ENERGY_WH / (ASSUMED_ACTIVE_STATION_W - hold_power_w)
    return round(t_saved - t_base, 3)


def check_arm_joint_lead_screw_feasibility(max_crank_span_deg: float = 120.0) -> list[dict]:
    """Screen TX-101 J1-J6 spans against single-crank lead-screw kinematics."""
    joints = [
        ("J1", 220.0, "rotary", "exceeds_crank_span_and_needs_g9_backdrivability"),
        ("J2", 200.0, "rotary", "exceeds_crank_span_and_needs_g9_backdrivability"),
        ("J3", 194.0, "rotary", "exceeds_crank_span_and_needs_g9_backdrivability"),
        ("J4", 215.0, "rotary", "exceeds_crank_span_and_needs_g9_backdrivability"),
        ("J5", 320.0, "rotary", "exceeds_crank_span_and_breaks_roll_envelope"),
        ("J6", 35.0, "linear_mm", "short_stroke_candidate_for_j6_ls"),
    ]
    out: list[dict] = []
    for name, span, kind, reason in joints:
        feasible = kind == "linear_mm" or span <= max_crank_span_deg
        out.append(
            {
                "joint": name,
                "span": span,
                "kind": kind,
                "lead_screw_feasible": feasible,
                "reason": reason,
            }
        )
    return out


def compare_j6_candidates() -> dict:
    """Compare RC2 planetary revolute baseline against 3 COTS lead-screw options."""
    f_dusty_n = j6_required_pad_force_n(mu=MU_DESIGN_DUSTY)
    base_j4_nm = _j4_gripper_static_torque_nm(GRIPPER_MASS_KG, GRIPPER_COM_X_M)
    hold_gain_h = _runtime_gain_for_zero_hold_w_h()

    planetary = {
        "name": "planetary_revolute_rc2",
        "role": "recommended_default_baseline",
        "backdrivable": True,
        "hand_teachable": True,
        "manual_pinch_release_safe": True,
        "power_off_hold_w": EST_J6_HOLD_POWER_W,
        "b6_runtime_gain_h": 0.0,
        "forward_eff": PLANETARY_REV_EFF,
        "required_pad_force_n": round(f_dusty_n, 4),
        "jaw_torque_at_dusty_nm": round(f_dusty_n * JAW_LEVER_M, 4),
        "fragile_torque_at_3n_nm": round(EGG_BAND_HIGH_N * JAW_LEVER_M, 4),
        "assembly_mass_kg": GRIPPER_MASS_KG,
        "com_distal_j5_m": GRIPPER_COM_X_M,
        "j4_gripper_torque_nm": round(base_j4_nm, 4),
        "j4_torque_delta_nm": 0.0,
        "ipropi_force_blinded": False,
        "g11_fto_required": True,
        "encoder_type": "G10_open_output_encoder",
    }

    screw_entries: list[dict] = []
    for spec in (SPEC_TR8X8, SPEC_TR8X2, SPEC_M5X0P8):
        nom = evaluate_lead_screw(spec, f_dusty_n, mu=spec.mu_nominal)
        dusty = evaluate_lead_screw(spec, f_dusty_n, mu=spec.mu_dusty)
        j4_nm = _j4_gripper_static_torque_nm(spec.assembly_mass_kg, spec.com_distal_j5_m)
        if spec.name == SPEC_TR8X8.name:
            role = "recommended_modular_alt"
            notes = "Backdrivable even dusty (mu=0.25); fast close (<1 s); lowers J4 gravity torque via proximal motor."
        elif spec.name == SPEC_TR8X2.name:
            role = "self_locking_alt_needs_release"
            notes = "0 W power-off hold, but zero backdrivability and friction blinds IPROPI; requires G11-FTO + piezo + manual release."
        else:
            role = "ruled_out_too_slow_and_inefficient"
            notes = "Low 24.5% efficiency and 8.75 s close at 300 rpm; not suitable for pick-place cycle time."

        screw_entries.append(
            {
                "name": spec.name,
                "role": role,
                "nominal": asdict(nom),
                "dusty": asdict(dusty),
                "backdrivable_when_dusty": dusty.backdrivable,
                "hand_teachable": nom.backdrivable,
                "manual_pinch_release_safe": nom.backdrivable,
                "power_off_hold_w": 0.0 if nom.self_locking else EST_J6_HOLD_POWER_W,
                "b6_runtime_gain_h": hold_gain_h if nom.self_locking else 0.0,
                "assembly_mass_kg": spec.assembly_mass_kg,
                "com_distal_j5_m": spec.com_distal_j5_m,
                "j4_gripper_torque_nm": round(j4_nm, 4),
                "j4_torque_delta_nm": round(j4_nm - base_j4_nm, 4),
                "ipropi_force_blinded": nom.self_locking,
                "g11_fto_required": True,
                "encoder_type": spec.encoder_type,
                "notes": notes,
            }
        )

    return {
        "status": "SIM_SCREENING_ONLY — OPEN GATE G13 (zero invented SKUs or prices).",
        "recommended_default": "planetary_revolute_rc2",
        "recommended_modular_alt": "j6_ls_tr8x8_pom",
        "design_force_dusty_n": round(f_dusty_n, 4),
        "pom_dry_pv_limit_mpa_m_s": POM_DRY_PV_LIMIT_MPA_M_S,
        "b6_zero_hold_runtime_gain_h": hold_gain_h,
        "candidates": [planetary, *screw_entries],
        "arm_joint_feasibility": check_arm_joint_lead_screw_feasibility(),
    }


def main() -> int:
    print(json.dumps(compare_j6_candidates(), indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

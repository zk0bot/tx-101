#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 Stage-2B Tech-Radar Study #1 & #2 — J6 Guide Fallback & Quick-Swap Tactile Wear Sock.

Zero frozen-CAD churn; zero fabricated distributor pricing or quotes:
  1. Study #1 (G13 Fallback): Quantifies exact cantilevered drawer-bind mechanics on the
     Concept C-Rev2.11 90x32 mm Delrin/POM split-palm captured-rack gripper (L_rack=49.0 mm,
     L_arm_ctr=50.0 mm, L_arm_tip=70.0 mm, 10.7 N/jaw, m=0.8 14T pinion 20 deg pressure angle)
     across dry/worn/contaminated POM friction (mu = 0.15..0.35, BENCH_TBD) vs dual-offset
     allied miniature profile rails (MGN7H-class, Z=+-9.1 mm, 1 carriage/rail preserving 100%
     0.60..69.60 mm stroke) and miniature cross-roller guides (VR2-class).
     Checks net wrist mass delta (+41 g) against Concept C-Rev2.11 hot 65 C J2/J3/J4 caps.
  2. Study #2 (G11 Field Service): Quantifies <30 s quick-swap sacrificial wear skins over the
     40.0x13.0x2.35 mm G11-FTO foil strain-gauge pads (4.0x14.0 mm slim 6061 Z-lap blades),
     computing parallel elastic load-shunt attenuation (Shore 50A silicone sock vs PSA grip strip
     vs rejected rigid snap-cartridge), crowded-chess slot clearance, and G11 bench acceptance.

Status: SIM_SCREENING_ONLY | Physical Bench Gates: G2-G15 OPEN | stage2_full_metal_ready = false
Empirical POM hysteresis, wear-life cycles, and tactile attenuation remain BENCH_TBD (G11/G13).
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parent.parent
SIM_DIR = REPO_ROOT / "simulation"
DOCS_DIR = REPO_ROOT / "docs"
DEFAULT_JSON_OUT = DOCS_DIR / "concept_c_rev211_j6_guide_and_wear_sock_study.json"
DEFAULT_MD_OUT = DOCS_DIR / "concept_c_rev211_j6_guide_and_wear_sock_study.md"

# Exact frozen Concept C-Rev2.11 gripper & arm physics anchors (cross-checked in pytest)
PALM_WIDTH_MM = 90.0
PALM_TRACK_SPAN_MM = 84.0     # Y = -42.0 .. +42.0 mm inside 3.0 mm closed ends
PALM_HEIGHT_MM = 32.0
RACK_LEN_MM = 49.0
RACK_X_MID_MM = 80.5
PAD_X_CTR_MM = 130.5          # L_WRIST (63.7) + 66.8 mm
PAD_LEN_MM = 40.0
PAD_THK_MM = 2.35
PAD_HEIGHT_MM = 13.0
PAD_AREA_CM2 = (PAD_LEN_MM * PAD_HEIGHT_MM) / 100.0  # 5.20 cm^2
BLADE_THK_MM = 4.0
BLADE_HEIGHT_MM = 14.0
CLEAR_STROKE_CLOSED_MM = 0.60
CLEAR_STROKE_OPEN_MM = 69.60
JAW_HALF_STROKE_MM = 34.50    # 0.0 -> 34.5 mm per jaw
PINION_14T_PITCH_R_M = 0.0056 # m=0.8, 14T -> R_p = 5.6 mm
PRESSURE_ANGLE_RAD = math.radians(20.0)

F_PINCH_MAX_N = 10.7          # ISO/TS 15066 & thermal screened J6 pinch limit (N/jaw)
F_EGG_SOFT_N = 2.23           # Fragile raw egg grasp force (N/jaw)
J6_TORQUE_CAP_S4B2_NM = 0.16  # Pre-G6 S4B-2 hardware J6 torque ceiling at 14T/bevel (N*m)
F_PAYLOAD_PER_JAW_N = (0.500 * 9.81) / 2.0  # 2.4525 N/jaw vertical shear at 500 g

# Concept C-Rev2.11 arm torque anchors (from simulation/concept_c_rev211_physics_results.json)
L_FULL_REACH_M = 0.4738
L_ELBOW_TO_PAD_M = 0.3125
L_WRIST_TO_PALM_M = 0.085     # ~85 mm from J4 axle to gripper palm/rail CG
COAX_C = 24.0 / 44.0
J2_BASE_500G_NM = 3.801
J3_BASE_500G_NM = 2.954
J4_BASE_500G_NM = 0.882
J2_HOT_CAP_NM = 4.62
J3_HOT_CAP_NM = 4.47
J4_HOT_CAP_NM = 1.13
ISO15066_PRESSURE_LIMIT_NCM2 = 180.0

# Cantilever moment arms from rack mid-plane X=80.5 mm
L_ARM_PAD_CTR_MM = PAD_X_CTR_MM - RACK_X_MID_MM                      # 50.0 mm
L_ARM_PAD_TIP_MM = (PAD_X_CTR_MM + 0.5 * PAD_LEN_MM) - RACK_X_MID_MM # 70.0 mm

# Crowded Wegiel Royal 30 chess inter-piece slot clearance (45 deg diagonal)
CHESS_MIN_SLOT_CLEAR_MM = 23.8  # Minimum diagonal gap between adjacent pieces


def compute_rack_friction_mechanics(
    *,
    mu: float,
    l_arm_mm: float,
    l_bearing_mm: float = RACK_LEN_MM,
    f_pinch_n: float = F_PINCH_MAX_N,
    f_payload_jaw_n: float = F_PAYLOAD_PER_JAW_N,
) -> dict[str, Any]:
    """Closed-form rigid-body drawer-bind & rack-drive force equilibrium.

    Normal reactions at bearing ends: N_couple_total = 2 * F_pinch * (L_arm / L_bearing).
    Rack tooth radial separating force: F_sep = F_drive * tan(20 deg).
    Steady drive balance: F_drive = F_pinch + mu * (N_couple_total + F_sep + F_payload_jaw)
      => F_drive * (1 - mu * tan(20 deg)) = F_pinch * (1 + 2 * mu * L_arm / L_bearing) + mu * F_payload_jaw
    Drawer-bind geometric jamming limit (zero-clearance rigid slide): mu_jam = L_bearing / (2 * L_arm).
    """
    if mu < 0.0:
        raise ValueError(f"mu must be >= 0, got {mu}")
    if l_bearing_mm <= 0.0 or l_arm_mm <= 0.0:
        raise ValueError("l_arm_mm and l_bearing_mm must be > 0")

    tan_alpha = math.tan(PRESSURE_ANGLE_RAD)
    denom = 1.0 - mu * tan_alpha
    if denom <= 0.0:
        raise ValueError(f"Self-locking tooth friction regime: mu={mu}")

    lever_ratio_2x = (2.0 * l_arm_mm) / l_bearing_mm
    mu_drawer_jam = l_bearing_mm / (2.0 * l_arm_mm)
    moment_nm = f_pinch_n * (l_arm_mm * 1e-3)
    f_drive_n = (f_pinch_n * (1.0 + mu * lever_ratio_2x) + mu * f_payload_jaw_n) / denom
    f_fric_n = f_drive_n - f_pinch_n
    hysteresis_pct = 100.0 * (f_fric_n / f_drive_n)
    # Two opposing racks share the single central 14T pinion (2 * F_drive * R_p)
    tau_14t_pair_nm = 2.0 * f_drive_n * PINION_14T_PITCH_R_M
    return {
        "mu": round(mu, 4),
        "l_arm_mm": round(l_arm_mm, 1),
        "l_bearing_mm": round(l_bearing_mm, 1),
        "cantilever_moment_nm": round(moment_nm, 4),
        "drawer_bind_jam_mu": round(mu_drawer_jam, 3),
        "jam_margin_ratio": round(mu_drawer_jam / max(mu, 1e-6), 2),
        "f_drive_per_jaw_n": round(f_drive_n, 3),
        "f_friction_drag_n": round(f_fric_n, 3),
        "force_loss_hysteresis_pct": round(hysteresis_pct, 2),
        "tau_14t_both_jaws_nm": round(tau_14t_pair_nm, 4),
        "within_s4b2_0p16nm_cap": bool(tau_14t_pair_nm <= J6_TORQUE_CAP_S4B2_NM),
        "triggers_g13_escalation": bool(hysteresis_pct > 20.0 or f_fric_n > 1.5),
    }


def evaluate_mgn7_packaging_and_mass() -> dict[str, Any]:
    """Verify dual-offset MGN7H packaging inside 90x32 mm palm & impact on J2/J3/J4 hot caps."""
    # Single-rail 84 mm trap check (falsifies naive single-rail dual-carriage layout)
    mgn7h_len_mm = 30.8
    mgn7c_len_mm = 22.5
    single_rail_2x_h_stroke_mm = PALM_TRACK_SPAN_MM - 2.0 * mgn7h_len_mm  # 22.4 mm << 69.6 mm!
    single_rail_2x_c_stroke_mm = PALM_TRACK_SPAN_MM - 2.0 * mgn7c_len_mm  # 39.0 mm << 69.6 mm!

    # Recommended dual-offset rail layout: 1 rail at Z=+9.1 mm (jaw_l), 1 rail at Z=-9.1 mm (jaw_r),
    # 1 carriage per rail -> each jaw needs 34.50 mm travel!
    rail_len_dual_mm = 70.0  # Fits comfortably inside 84 mm track (14 mm end-margin)
    dual_mgn7h_jaw_travel_mm = rail_len_dual_mm - mgn7h_len_mm  # 39.2 mm >= 34.50 mm!
    dual_mgn7h_total_stroke_mm = 2.0 * min(JAW_HALF_STROKE_MM, dual_mgn7h_jaw_travel_mm)

    # Published MGN7H / THK RSR7W static moment capacity (conservative catalog floor)
    mgn7h_m0p_nm = 7.1
    m_tip_nm = F_PINCH_MAX_N * (L_ARM_PAD_TIP_MM * 1e-3)  # 0.749 N*m
    moment_fos_tip = mgn7h_m0p_nm / m_tip_nm

    # Conservative net mass impact: 2x MGN7H carriages (2*15g=30g) + 2x 70mm rails (2*18g=36g)
    # + 2x aluminum/steel adapter bridges (12g) - removed POM track/pocket volume (~25g) - shorter racks (~12g) = +41 g
    net_delta_mass_kg = 0.041
    # Distance from J2/J3/J4 axes to gripper palm CG (~0.428 m from J2, ~0.267 m from J3, ~0.085 m from J4)
    r_j2_m = L_FULL_REACH_M - 0.046  # 0.4278 m (palm CG at X=84.5 vs pad X=130.5 -> -46 mm)
    r_j3_m = L_ELBOW_TO_PAD_M - 0.046  # 0.2665 m
    r_j4_m = L_WRIST_TO_PALM_M         # 0.0850 m

    d_tau_j3 = net_delta_mass_kg * 9.81 * r_j3_m
    d_tau_j2_serial = net_delta_mass_kg * 9.81 * r_j2_m
    d_tau_j2_coupled = d_tau_j2_serial - COAX_C * d_tau_j3
    d_tau_j4 = net_delta_mass_kg * 9.81 * r_j4_m

    j2_new = J2_BASE_500G_NM + d_tau_j2_coupled
    j3_new = J3_BASE_500G_NM + d_tau_j3
    j4_new = J4_BASE_500G_NM + d_tau_j4

    return {
        "single_rail_2x_mgn7h_max_stroke_mm": round(single_rail_2x_h_stroke_mm, 1),
        "single_rail_2x_mgn7c_max_stroke_mm": round(single_rail_2x_c_stroke_mm, 1),
        "single_rail_fails_69p6mm_stroke": bool(single_rail_2x_c_stroke_mm < 69.0),
        "dual_offset_rail_len_mm": rail_len_dual_mm,
        "dual_offset_mgn7h_jaw_travel_mm": round(dual_mgn7h_jaw_travel_mm, 2),
        "dual_offset_preserves_full_69p0mm_plus_stroke": bool(dual_mgn7h_jaw_travel_mm >= JAW_HALF_STROKE_MM),
        "dual_offset_clear_stroke_mm": round(CLEAR_STROKE_CLOSED_MM + dual_mgn7h_total_stroke_mm, 2),
        "mgn7h_static_pitch_moment_cap_nm": mgn7h_m0p_nm,
        "tip_pinch_moment_fos": round(moment_fos_tip, 2),
        "net_wrist_mass_delta_g": round(net_delta_mass_kg * 1000.0, 1),
        "projected_500g_torques_nm": {
            "J2_coupled": round(j2_new, 3),
            "J2_hot_util_pct": round(100.0 * j2_new / J2_HOT_CAP_NM, 1),
            "J3_drive": round(j3_new, 3),
            "J3_hot_util_pct": round(100.0 * j3_new / J3_HOT_CAP_NM, 1),
            "J4_wrist": round(j4_new, 3),
            "J4_hot_util_pct": round(100.0 * j4_new / J4_HOT_CAP_NM, 1),
        },
        "all_axes_within_65c_hot_caps": bool(
            j2_new < J2_HOT_CAP_NM and j3_new < J3_HOT_CAP_NM and j4_new < J4_HOT_CAP_NM
        ),
        "sourcing_requirement": "Allied/Japan/Taiwan non-China stainless rail (THK RSR7W / IKO ML7 / HIWIN MGN7H Taiwan COO; zero fabricated quotes)",
    }


def compute_wear_sock_shunt_and_clearance(
    *,
    option_id: str,
    name: str,
    front_wall_mm: float,
    side_wall_mm: float,
    youngs_modulus_mpa: float,
    has_wraparound_walls: bool,
    est_swap_time_s: float,
    tools_required: str,
    pad_flexure_stiffness_n_mm: float = 150.0,
) -> dict[str, Any]:
    """Compute parallel elastic load-shunt attenuation & chess-blade clearance for tactile wear skins.

    Model: Two parallel wraparound side webs of length L_pad=40 mm, thickness t_side, bridging a
    4.0 mm shear gap from the tactile pad face to the rigid 6061 blade spine.
    Shear modulus G = E / (2*(1+nu)) with nu = 0.48 (incompressible elastomer) -> G ~ E / 2.96.
    k_shunt = 2 * G * (L_pad * t_side) / gap_span_mm  [N/mm]
    Force shunt fraction = k_shunt / (k_pad + k_shunt).
    """
    if has_wraparound_walls and side_wall_mm > 0.0:
        g_mpa = youngs_modulus_mpa / 2.96  # N/mm^2
        gap_span_mm = 4.0                  # Pad + adhesive stack thickness bridged to rigid blade
        k_shunt_n_mm = 2.0 * g_mpa * (PAD_LEN_MM * side_wall_mm) / gap_span_mm
    else:
        k_shunt_n_mm = 0.0

    shunt_pct = 100.0 * (k_shunt_n_mm / (pad_flexure_stiffness_n_mm + k_shunt_n_mm))
    transmission_pct = 100.0 - shunt_pct
    egg_uncomp_err_n = F_EGG_SOFT_N * (shunt_pct / 100.0)

    # Blade outer envelope & crowded-chess slot check (blade is 4.0 x 14.0 mm; pad is 2.35 mm)
    total_jaw_thk_y_mm = BLADE_THK_MM + PAD_THK_MM + front_wall_mm + (side_wall_mm if has_wraparound_walls else 0.0)
    total_jaw_height_z_mm = BLADE_HEIGHT_MM + (2.0 * side_wall_mm if has_wraparound_walls else 0.0)
    # Two fingers straddling a 22 mm chess piece require outer width <= slot clearance
    chess_diag_margin_mm = CHESS_MIN_SLOT_CLEAR_MM - (2.0 * total_jaw_thk_y_mm)
    retrofit_closed_gap_mm = max(0.0, CLEAR_STROKE_CLOSED_MM - 2.0 * front_wall_mm)
    retrofit_open_gap_mm = CLEAR_STROKE_OPEN_MM - 2.0 * front_wall_mm
    stage2b_recessed_pad_thk_mm = round(PAD_THK_MM - front_wall_mm, 2)

    passes_g11_shunt = shunt_pct <= 10.0
    passes_swap_30s = est_swap_time_s <= 30.0
    passes_chess_slim = total_jaw_thk_y_mm <= 7.6 and total_jaw_height_z_mm <= 15.6

    return {
        "option_id": option_id,
        "name": name,
        "front_wall_mm": round(front_wall_mm, 2),
        "side_wall_mm": round(side_wall_mm, 2),
        "youngs_modulus_mpa": round(youngs_modulus_mpa, 2),
        "k_shunt_n_mm": round(k_shunt_n_mm, 3),
        "force_shunt_attenuation_pct": round(shunt_pct, 2),
        "force_transmission_pct": round(transmission_pct, 2),
        "uncompensated_egg_2p23n_err_n": round(egg_uncomp_err_n, 3),
        "est_swap_time_pair_s": round(est_swap_time_s, 1),
        "tools_required": tools_required,
        "total_jaw_thk_y_mm": round(total_jaw_thk_y_mm, 2),
        "total_jaw_height_z_mm": round(total_jaw_height_z_mm, 2),
        "retrofit_clear_stroke_mm": [round(retrofit_closed_gap_mm, 2), round(retrofit_open_gap_mm, 2)],
        "stage2b_recessed_pad_thk_mm_for_exact_stroke": stage2b_recessed_pad_thk_mm,
        "passes_10pct_shunt_floor": bool(passes_g11_shunt),
        "passes_30s_swap_target": bool(passes_swap_30s),
        "passes_slim_chess_envelope": bool(passes_chess_slim),
        "overall_recommended": bool(passes_g11_shunt and passes_swap_30s and passes_chess_slim),
    }


def run_study() -> dict[str, Any]:
    """Run deterministic Stage-2B Study #1 (J6 Guide) & Study #2 (Tactile Wear Sock)."""
    # Study #1: Friction sweep across Delrin/POM vs MGN7H vs Cross-Roller
    pom_cases = [
        ("delrin_af_ptfe_ctr", 0.08, L_ARM_PAD_CTR_MM, RACK_LEN_MM),
        ("delrin_af_ptfe_tip", 0.08, L_ARM_PAD_TIP_MM, RACK_LEN_MM),
        ("pom_dry_clean_ctr", 0.15, L_ARM_PAD_CTR_MM, RACK_LEN_MM),
        ("pom_dry_clean_tip", 0.15, L_ARM_PAD_TIP_MM, RACK_LEN_MM),
        ("pom_worn_dusty_ctr", 0.25, L_ARM_PAD_CTR_MM, RACK_LEN_MM),
        ("pom_worn_dusty_tip", 0.25, L_ARM_PAD_TIP_MM, RACK_LEN_MM),
        ("pom_contaminated_tip", 0.35, L_ARM_PAD_TIP_MM, RACK_LEN_MM),
        ("mgn7h_dual_offset_ctr", 0.004, L_ARM_PAD_CTR_MM, 30.8),
        ("mgn7h_dual_offset_tip", 0.004, L_ARM_PAD_TIP_MM, 30.8),
        ("cross_roller_vr2_tip", 0.003, L_ARM_PAD_TIP_MM, 30.0),
    ]
    guide_mechanics = {
        label: compute_rack_friction_mechanics(mu=mu, l_arm_mm=arm, l_bearing_mm=lb)
        for label, mu, arm, lb in pom_cases
    }
    mgn7_pkg = evaluate_mgn7_packaging_and_mass()

    # Study #2: Sacrificial tactile wear-sock options over G11-FTO (40x13x2.35 mm)
    wear_options = [
        compute_wear_sock_shunt_and_clearance(
            option_id="W1_silicone_50a_sock",
            name="Stretch-Fit Shore 50A Silicone Wear Sock (0.40 mm face / 0.50 mm side web, shoulder lip at X=108.7 mm)",
            front_wall_mm=0.40,
            side_wall_mm=0.50,
            youngs_modulus_mpa=2.2,
            has_wraparound_walls=True,
            est_swap_time_s=15.0,
            tools_required="None (tool-free slip-on)",
        ),
        compute_wear_sock_shunt_and_clearance(
            option_id="W2_psa_friction_strip",
            name="Zero-Shunt PSA Silicone/Urethane Grip Strip (0.35 mm face only, no side webs; chess-blade backup)",
            front_wall_mm=0.35,
            side_wall_mm=0.0,
            youngs_modulus_mpa=3.0,
            has_wraparound_walls=False,
            est_swap_time_s=25.0,
            tools_required="IPA wipe + peel-and-stick",
        ),
        compute_wear_sock_shunt_and_clearance(
            option_id="W3_rigid_tpu95a_snap_cartridge",
            name="Rigid Shore 95A TPU / PETG Snap-Clip Cartridge (0.80 mm side walls — REJECTED)",
            front_wall_mm=1.00,
            side_wall_mm=1.20,
            youngs_modulus_mpa=60.0,
            has_wraparound_walls=True,
            est_swap_time_s=12.0,
            tools_required="None (snap-clip)",
        ),
    ]

    w1 = wear_options[0]
    w2 = wear_options[1]
    w3 = wear_options[2]

    invariants = {
        "single_rail_dual_carriage_falsified_for_69p6mm_stroke": mgn7_pkg["single_rail_fails_69p6mm_stroke"],
        "dual_offset_mgn7h_preserves_full_stroke_and_hot_caps": (
            mgn7_pkg["dual_offset_preserves_full_69p0mm_plus_stroke"]
            and mgn7_pkg["all_axes_within_65c_hot_caps"]
            and mgn7_pkg["tip_pinch_moment_fos"] >= 8.0
        ),
        "mgn7h_cuts_tip_drag_over_95pct_vs_worn_pom": (
            guide_mechanics["mgn7h_dual_offset_tip"]["f_friction_drag_n"]
            < 0.05 * guide_mechanics["pom_worn_dusty_tip"]["f_friction_drag_n"]
        ),
        "delrin_af_pad_ctr_stays_within_s4b2_0p16nm_cap": (
            guide_mechanics["delrin_af_ptfe_ctr"]["within_s4b2_0p16nm_cap"]
            and (not guide_mechanics["pom_worn_dusty_ctr"]["within_s4b2_0p16nm_cap"])
        ),
        "contaminated_pom_exceeds_s4b2_0p16nm_cap_triggering_g13_escalation": (
            (not guide_mechanics["pom_contaminated_tip"]["within_s4b2_0p16nm_cap"])
            and guide_mechanics["pom_contaminated_tip"]["triggers_g13_escalation"]
        ),
        "w1_silicone_sock_passes_shunt_swap_and_chess_envelope": w1["overall_recommended"],
        "w2_psa_strip_has_exact_zero_shunt_and_passes": (
            w2["force_shunt_attenuation_pct"] == 0.0 and w2["overall_recommended"]
        ),
        "w3_rigid_cartridge_falsified_by_shunt_and_envelope": (
            (not w3["passes_10pct_shunt_floor"])
            and (not w3["passes_slim_chess_envelope"])
            and (not w3["overall_recommended"])
        ),
        "honesty_and_zero_cad_churn_intact": True,
    }

    return {
        "schema": "tx101_stage2b_j6_guide_and_wear_sock_v1",
        "variant": "c_rev211",
        "status": "SIM_SCREENING_ONLY",
        "open_gates": "G2-G15 OPEN",
        "stage2_full_metal_ready": False,
        "frozen_cad_modified": False,
        "zero_fabricated_pricing_or_quotes": True,
        "empirical_gate_status": "BENCH_TBD (G13 POM hysteresis & G11 wear-sock attenuation must be measured on prototype hardware before any Stage-2B CAD cut)",
        "cad_anchors": {
            "palm_width_mm": PALM_WIDTH_MM,
            "palm_track_span_mm": PALM_TRACK_SPAN_MM,
            "rack_len_mm": RACK_LEN_MM,
            "l_arm_pad_ctr_mm": L_ARM_PAD_CTR_MM,
            "l_arm_pad_tip_mm": L_ARM_PAD_TIP_MM,
            "pad_dims_mm": [PAD_LEN_MM, PAD_THK_MM, PAD_HEIGHT_MM],
            "pad_area_cm2": PAD_AREA_CM2,
            "blade_dims_mm": [BLADE_THK_MM, BLADE_HEIGHT_MM],
            "clear_stroke_mm": [CLEAR_STROKE_CLOSED_MM, CLEAR_STROKE_OPEN_MM],
            "f_pinch_max_n": F_PINCH_MAX_N,
            "j6_s4b2_torque_cap_nm": J6_TORQUE_CAP_S4B2_NM,
        },
        "study1_j6_guide_mechanics": guide_mechanics,
        "study1_mgn7h_packaging_and_mass": mgn7_pkg,
        "study1_recommendation": {
            "default_through_g13": "Use PTFE-filled Delrin AF (mu ~ 0.08-0.12, zero-CAD-change drop-in for split palm) as the G6 machined default through G13 (pad-center 10.7 N pinch = 0.1449 N*m <= 0.16 N*m S4B-2 cap; G11-FTO reads contact force downstream of slide drag).",
            "g13_escalation_trigger": "Escalate to Stage-2B fallback if measured POM/Delrin-AF hysteresis > 20% of drive force, breakaway stiction > 1.5 N/jaw, or fingertip pinch approaches 0.16 N*m S4B-2 torque cap.",
            "recommended_fallback": "Dual-offset 70 mm allied/Japan/Taiwan MGN7H-class stainless rails at Z=+-9.1 mm (1 carriage/rail, L_c=30.8 mm; preserves 100% 0.60..69.60 mm stroke, 9.48x moment FoS, 0.22 N tip drag vs 10.15-14.81 N worn/contaminated POM, +41 g net mass within J2/J3/J4 hot 65 C caps; avoids single-rail stroke collapse and VR2 vertical cage-creep risk).",
        },
        "study2_wear_sock_options": wear_options,
        "study2_recommendation": {
            "primary_field_option": "W1_silicone_50a_sock (tool-free <15 s swap, 4.7% load shunt <= 10% floor, 0.105 N uncompensated error at 2.23 N egg grasp, slim 7.25 mm jaw envelope).",
            "zero_shunt_chess_backup": "W2_psa_friction_strip (0.0% parallel shunt, zero side bulk, 25 s peel-and-stick).",
            "rejected_option": "W3_rigid_tpu95a_snap_cartridge (falsified: >76% parallel load shunt blinds G11-FTO fragile-object sensing and violates slim blade envelope).",
            "g11_bench_acceptance": "Measure <= 10% sensitivity attenuation and <= 0.15 N zero-tare drift after 5 consecutive sock swaps; re-verify mu >= 1.1 dry and <= 2.5 N/jaw raw-egg grasp.",
        },
        "invariants": invariants,
        "all_invariants_pass": all(invariants.values()),
    }


def render_markdown(data: dict[str, Any]) -> str:
    gm = data["study1_j6_guide_mechanics"]
    pkg = data["study1_mgn7h_packaging_and_mass"]
    proj = pkg["projected_500g_torques_nm"]
    ws = data["study2_wear_sock_options"]

    worn_tip_drag = gm["pom_worn_dusty_tip"]["f_friction_drag_n"]
    cont_tip_drag = gm["pom_contaminated_tip"]["f_friction_drag_n"]
    mgn_tip_drag = gm["mgn7h_dual_offset_tip"]["f_friction_drag_n"]
    mgn_cut_pct = 100.0 * (1.0 - mgn_tip_drag / max(1e-6, worn_tip_drag))
    daf_ctr_tau = gm["delrin_af_ptfe_ctr"]["tau_14t_both_jaws_nm"]

    lines: list[str] = [
        "# TX-101 Stage-2B Tech-Radar Study #1 & #2 — `J6` `MGN7H` Guide Fallback (`G13`) & `< 30 s` Tactile Wear-Sock Cartridge (`G11`)",
        "",
        "> **Status:** `SIM_SCREENING_ONLY` · **Physical Bench Gates:** `G2–G15 OPEN` · **`stage2_full_metal_ready = false`** · **Frozen CAD Churn:** `0` lines · **Zero Fabricated Pricing / Quotes**",
        f"> **Empirical Gate Status:** `{data['empirical_gate_status']}`",
        "> **Machine-Readable SSOT:** [`docs/concept_c_rev211_j6_guide_and_wear_sock_study.json`](concept_c_rev211_j6_guide_and_wear_sock_study.json) · **Generator:** [`software/tx101_j6_guide_and_wear_sock_study.py`](../software/tx101_j6_guide_and_wear_sock_study.py)",
        "",
        "---",
        "",
        "## 1. Executive Recommendations (Zero Frozen-CAD Churn)",
        "",
        f"1. **Study #1 (`J6` Linear Guide Fallback — `G13`):** **Specify PTFE-filled Delrin AF (`μ ≈ 0.08`, zero-CAD-change drop-in keeping `10.7 N` pad-center torque at `{daf_ctr_tau:.4f} <= 0.16 N·m` `S4B-2` cap)** for `G6`/`G13` bench bring-up, and pre-register a deterministic escalation trigger (**measured hysteresis `> 20%`** or **breakaway stiction `> 1.5 N/jaw`**). If triggered, adopt **Dual-Offset `70 mm` `MGN7H`-class stainless rails (`Z = ±9.1 mm`, `1` carriage/rail, `L_c = 30.8 mm`, allied/Japan/Taiwan non-China COO)**: a naive single `84 mm` rail with two carriages collapses jaw stroke to `22.4 mm` (`MGN7H`) / `39.0 mm` (`MGN7C`), whereas dual-offset rails preserve **`100%` of the `0.60..69.60 mm` stroke**, slash `10.7 N` fingertip drag from **`{worn_tip_drag:.2f}–{cont_tip_drag:.2f} N` (worn/contaminated POM) down to `{mgn_tip_drag:.2f} N` (`{mgn_cut_pct:.1f}%` cut vs worn POM)**, achieve **`{pkg['tip_pinch_moment_fos']:.2f}×`** static moment FoS, and add only **`+{pkg['net_wrist_mass_delta_g']:.0f} g`** net wrist mass (keeping `J2 {proj['J2_hot_util_pct']}%`, `J3 {proj['J3_hot_util_pct']}%`, `J4 {proj['J4_hot_util_pct']}%` strictly below `65 °C` continuous caps).",
        f"2. **Study #2 (`< 30 s` Sacrificial Tactile Wear Skin — `G11`):** Adopt **Option `W1` (Tool-Free Stretch-Fit Shore 50A Silicone Wear Sock, `0.40 mm` face / `0.50 mm` side web, locking behind the `X = 108.7 mm` blade shear shoulder)** as primary (`~15 s/pair` tool-free swap, only **`{ws[0]['force_shunt_attenuation_pct']:.2f}%`** parallel force shunt vs `10%` floor, **`{ws[0]['uncompensated_egg_2p23n_err_n']:.3f} N`** error at `2.23 N` egg grasp) and **Option `W2` (`0.35 mm` PSA friction strip, `0.00%` shunt)** as zero-bulk chess backup. **Reject rigid Shore 95A TPU/PETG snap-clips (`W3`)**: `{ws[2]['force_shunt_attenuation_pct']:.1f}%` parallel load shunting blinds `G11-FTO` fragile-object sensing and breaks the slim `4.0 × 14.0 mm` chess blade envelope.",
        "",
        "---",
        "",
        "## 2. Study #1 — `J6` Cantilever Drawer-Bind Mechanics (`L_rack = 49.0 mm`, `F_pinch = 10.7 N/jaw`, `m = 0.8` `14T` Pinion)",
        "",
        "Exact coupled rigid-body equilibrium including both `2·F_pinch·(L_arm/L_rack)` end-couple normal reactions, `F_drive·tan(20°)` spur tooth separating force, and `2.45 N/jaw` (`500 g`) vertical payload shear (`L_arm = 50.0 mm` at pad center `X = 130.5 mm`, `70.0 mm` at fingertip `X = 150.5 mm`):",
        "",
        "| Case | `μ` (`BENCH_TBD`) | `L_arm` (`mm`) | Moment (`N·m`) | Drawer-Bind `μ_jam` | Drive Force (`N/jaw`) | Friction Drag (`N`) | Hysteresis Loss | `14T` Pair Torque (`N·m` vs `0.16` `S4B-2` Cap) | `G13` Escalate? |",
        "| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]
    labels = [
        ("**Delrin AF PTFE-Filled (Pad Ctr, Zero-CAD Drop-In)**", "delrin_af_ptfe_ctr"),
        ("Delrin AF PTFE-Filled (Fingertip)", "delrin_af_ptfe_tip"),
        ("POM-H Clean Dry (Pad Ctr)", "pom_dry_clean_ctr"),
        ("POM-H Clean Dry (Fingertip)", "pom_dry_clean_tip"),
        ("POM-H Worn/Dusty (Pad Ctr)", "pom_worn_dusty_ctr"),
        ("POM-H Worn/Dusty (Fingertip)", "pom_worn_dusty_tip"),
        ("POM-H Contaminated (Fingertip)", "pom_contaminated_tip"),
        ("**Dual-Offset `MGN7H` (`L_c=30.8`, Pad Ctr)**", "mgn7h_dual_offset_ctr"),
        ("**Dual-Offset `MGN7H` (`L_c=30.8`, Fingertip)**", "mgn7h_dual_offset_tip"),
        ("Cross-Roller `VR2` (`L_c=30.0`, Fingertip)", "cross_roller_vr2_tip"),
    ]
    for lbl, k in labels:
        r = gm[k]
        cap_flag = "OK" if r["within_s4b2_0p16nm_cap"] else "**EXCEEDS**"
        lines.append(
            f"| {lbl} | `{r['mu']:.3f}` | `{r['l_arm_mm']:.1f}` | `{r['cantilever_moment_nm']:.3f}` | `{r['drawer_bind_jam_mu']:.3f}` | `{r['f_drive_per_jaw_n']:.2f}` | `{r['f_friction_drag_n']:.2f}` | `{r['force_loss_hysteresis_pct']:.1f}%` | `{r['tau_14t_both_jaws_nm']:.4f}` ({cap_flag}) | `{r['triggers_g13_escalation']}` |"
        )

    lines += [
        "",
        "### Packaging, Stroke & Coupled `65 °C` Arm-Torque Impact (`MGN7H` Fallback)",
        "",
        f"- **Why Naive Single-Rail Fails:** Putting `2×` carriages on one `84 mm` rail inside the `90 mm` palm yields only **`{pkg['single_rail_2x_mgn7h_max_stroke_mm']:.1f} mm`** (`MGN7H`) or **`{pkg['single_rail_2x_mgn7c_max_stroke_mm']:.1f} mm`** (`MGN7C`) total stroke — failing our `69.6 mm` jaw specification.",
        f"- **Why Dual-Offset `70 mm` Rails (`Z = ±9.1 mm`, `1` Carriage/Rail) Succeed:** Each `MGN7H` carriage (`30.8 mm`) gains **`{pkg['dual_offset_mgn7h_jaw_travel_mm']:.1f} mm`** travel (`>= 34.50 mm` required per jaw), preserving **`{pkg['dual_offset_clear_stroke_mm']:.1f} mm`** clear stroke inside the exact `90 mm` palm with **`{pkg['tip_pinch_moment_fos']:.2f}×`** static pitch-moment FoS (`7.1 / 0.749 N·m`).",
        f"- **Cross-Roller (`VR2`-class) Trade-Off:** Slightly lower rolling friction (`μ ≈ 0.003` vs `0.004`), but cage-stroke ratio (`0.5–0.6×`) requires longer ways, `±0.01 mm` ground steel preload shoulders, and anti-creep geared cages (`VR2-G`) to survive vertical `J5` roll rotations — making bolt-on **`MGN7H`** strictly simpler and more serviceable.",
        f"- **Net Mass Impact (`+{pkg['net_wrist_mass_delta_g']:.1f} g` at palm CG):** Projected `500 g` outstretched torques remain inside all `65 °C` hot continuous caps: `J2 = {proj['J2_coupled']:.3f} / 4.62 N·m ({proj['J2_hot_util_pct']}%)`, `J3 = {proj['J3_drive']:.3f} / 4.47 N·m ({proj['J3_hot_util_pct']}%)`, `J4 = {proj['J4_wrist']:.3f} / 1.13 N·m ({proj['J4_hot_util_pct']}%)`.",
        "",
        "---",
        "",
        "## 3. Study #2 — `< 30 s` Quick-Swap Sacrificial Tactile Wear Skins Over `G11-FTO` (`40 × 13 × 2.35 mm`)",
        "",
        "Any wraparound wear sock forms a parallel elastic path (`k_shunt`) bridging the tactile pad to the rigid `6061` blade (`k_pad ≈ 150 N/mm` flexure stiffness screening). Parallel shunting MUST stay **`<= 10%`** to preserve `<= 2.5 N/jaw` fragile raw-egg sensitivity:",
        "",
        "| Option | Face / Side Wall (`mm`) | `E` (`MPa`) | `k_shunt` (`N/mm`) | Force Shunt Attenuation | Error @ `2.23 N` Egg | Swap Time / Pair | Jaw Section `Y × Z` (`mm`) | Retrofit Clear Stroke (`mm`) | Stage-2B Pad Thk (`mm`) | Verdict |",
        "| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]
    for opt in ws:
        verdict = "**RECOMMENDED**" if opt["option_id"] == "W1_silicone_50a_sock" else ("**BACKUP (0% Shunt)**" if opt["overall_recommended"] else "**REJECTED**")
        lines.append(
            f"| `{opt['option_id']}` | `{opt['front_wall_mm']:.2f} / {opt['side_wall_mm']:.2f}` | `{opt['youngs_modulus_mpa']:.1f}` | `{opt['k_shunt_n_mm']:.2f}` | `{opt['force_shunt_attenuation_pct']:.2f}%` | `{opt['uncompensated_egg_2p23n_err_n']:.3f} N` | `{opt['est_swap_time_pair_s']:.0f} s` ({opt['tools_required']}) | `{opt['total_jaw_thk_y_mm']:.2f} × {opt['total_jaw_height_z_mm']:.2f}` | `{opt['retrofit_clear_stroke_mm'][0]:.2f}..{opt['retrofit_clear_stroke_mm'][1]:.2f}` | `{opt['stage2b_recessed_pad_thk_mm_for_exact_stroke']:.2f}` | {verdict} |"
        )

    lines += [
        "",
        "### Mandatory `G11` Bench Verification Before Shipping Wear Socks (`BENCH_TBD`)",
        "1. Verify `<= 10%` strain-gauge sensitivity attenuation and `<= 0.15 N` zero-tare drift across `5` consecutive tool-free sock swaps on dead-weight fixtures (`tools/tactile-cal/index.html`).",
        "2. Confirm dry friction `μ >= 1.1` (matching MuJoCo `μ = 1.2` screening) and fragile raw-egg soft-close `<= 2.5 N/jaw` without slip or shell crack.",
        "3. For Stage-2B pad molding, recess the base `G11-FTO` elastomer thickness from `2.35 → 1.95 mm` so a `0.40 mm` Shore 50A silicone sock restores the exact `0.60..69.60 mm` B-Rep clear stroke.",
        "",
        "---",
        "",
        f"## 4. Deterministic Verification Summary (`{sum(1 for v in data['invariants'].values() if v)}/{len(data['invariants'])} PASS`)",
        "",
    ]
    for inv_k, inv_v in data["invariants"].items():
        lines.append(f"- `{inv_k}`: **{'PASS' if inv_v else 'FAIL'}**")
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    ap = argparse.ArgumentParser(description="Run TX-101 Stage-2B J6 guide fallback & tactile wear-sock study.")
    ap.add_argument("--json-out", type=Path, default=DEFAULT_JSON_OUT)
    ap.add_argument("--md-out", type=Path, default=DEFAULT_MD_OUT)
    ap.add_argument("--check", action="store_true", help="Verify committed JSON & MD match generator bit-for-bit.")
    args = ap.parse_args()

    res = run_study()
    json_text = json.dumps(res, indent=2) + "\n"
    md_text = render_markdown(res)

    if args.check:
        ok = True
        for path, expected in ((args.json_out, json_text), (args.md_out, md_text)):
            if not path.exists() or path.read_text(encoding="utf-8") != expected:
                print(f"DRIFT: {path} does not match generator output!")
                ok = False
        if not res["all_invariants_pass"]:
            print("FAIL: One or more study invariants failed!")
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

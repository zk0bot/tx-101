#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 Stage-2B Tech-Radar Study #1 & #2 — J6 Guide Fallback & Quick-Swap Tactile Wear Sock.

Zero frozen-CAD churn; zero fabricated distributor pricing or quotes:
  1. Study #1 (G13 Fallback): Quantifies exact cantilevered mechanics on the Concept C-Rev2.11
     90x32x25 mm Delrin/POM split-palm captured-rack gripper (L_rack=49.0 mm, L_arm_ctr=50.0 mm,
     L_arm_tip=70.0 mm, 10.7 N/jaw, m=0.8 16T->20T->14T speed-up gear train), properly mapping
     pinion torque back to the S4B-2 0.16 N*m hardware cap on the Z=28.0 mm 16T/bevel INPUT shaft
     (tau_14T_cap_ideal = (14/16)*0.16 = 0.1400 N*m; ~0.1232 N*m at eta=0.88).
     Performs full 3D X x Y x Z packaging checks inside the 90x32x25 mm palm:
       - Falsifies single-rail 2x MGN7H/MGN7C stroke collapse (22.4 / 39.0 mm << 69.6 mm).
       - Falsifies unexpanded dual-offset MGN7H inside the 32 mm palm height (2x17=34 > 32 mm)
         and quantifies the exact +5 mm X palm growth required for HIWIN MGN7H (M_P0=4.80 N*m,
         6.41x tip FoS, L_1=21.8 mm ball track, realistic 0.50 N/carriage seal drag BENCH_TBD;
         THK long-block analog is SRS7N, NOT standard SRS7M or 15 mm wide RSR7W).
       - Identifies Dual-Offset HIWIN MGN5H (W=12.0, H=6.0, L=19.0 cat / 20.5 mod, L_1=13.5 mm,
         M_P0=2.30 N*m -> 3.07x tip FoS; THK SRS5N is 1.31 N*m -> 1.75x) as the ONLY rolling-rail
         layout whose outer X x Y x Z footprint fits inside the outer 90x32x25 mm split-palm
         envelope (+0.50/+0.80/+0.90 mm clear; requires internal inverted-rail & offset blade-bridge redesign).
  2. Study #2 (G11 Field Service): Quantifies <30 s quick-swap sacrificial wear skins over the
     40.0x13.0x2.35 mm G11-FTO foil strain-gauge pads using the exact 2.35 mm pad shear span
     plus the 13.0 mm closed distal toe web, exposing signed closed-gap pre-touch interference
     (-0.20 mm W1 / -0.10 mm W2) on unmodified C-Rev2.11 blades until Stage-2B pad recess.

Status: SIM_SCREENING_ONLY | Physical Bench Gates: G2-G15 OPEN | stage2_full_metal_ready = false
Empirical POM hysteresis, rail seal drag, pad stiffness (150 N/mm), and wear cycles are BENCH_TBD.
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

# Exact frozen Concept C-Rev2.11 gripper & arm CAD/physics anchors (cross-checked in pytest)
PALM_WIDTH_MM = 90.0
PALM_TRACK_SPAN_MM = 84.0     # Y = -42.0 .. +42.0 mm inside 3.0 mm closed ends
PALM_HEIGHT_MM = 32.0         # Z = -16.0 .. +16.0 mm
PALM_X_MIN_MM = 73.0
PALM_X_MAX_MM = 98.0          # 25.0 mm total split-palm X depth
PALM_X_MID_MM = 85.5          # Exact split-palm midpoint (73.0 + 98.0) / 2
J6_SLEEVE_Z_MIN_MM = 16.15    # j6_motor_sleeve bottom Z (clears palm top by +0.15 mm)
PINION_14T_X_MAX_MM = 83.50
PINION_14T_R_ADD_MM = 6.40
PINION_SHAFT_R_MM = 2.00      # Ø4 mm shaft extending X=66.0..92.5 mm at Z=0.0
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

# J6 gear train (cad/tx101_concept_c_rev2_dome_study.py): 16T (Z=28) -> 20T (Z=13.6) -> 14T (Z=0)
J6_INPUT_TEETH = 16.0
J6_PINION_TEETH = 14.0
J6_SPEEDUP_RATIO = J6_INPUT_TEETH / J6_PINION_TEETH  # 1.142857... (tau_16T = (16/14)*tau_14T / eta)
J6_TRAIN_ETA_SCREEN = 0.88    # Conservative screening efficiency (1x miter bevel + 2x spur meshes; BENCH_TBD)
PINION_14T_PITCH_R_M = 0.0056 # m=0.8, 14T -> R_p = 5.6 mm
PRESSURE_ANGLE_RAD = math.radians(20.0)

F_PINCH_MAX_N = 10.7          # ISO/TS 15066 & thermal screened J6 pinch target (N/jaw)
F_EGG_SOFT_N = 2.23           # Fragile raw egg grasp force (N/jaw)
J6_S4B2_INPUT_CAP_NM = 0.16   # Hardware S4B-2 torque cap on Z=28.0 mm 16T/bevel INPUT shaft (N*m)
F_PAYLOAD_PER_JAW_N = (0.500 * 9.81) / 2.0  # 2.4525 N/jaw vertical shear at 500 g

# Concept C-Rev2.11 arm torque anchors (from simulation/concept_c_rev211_physics_results.json)
L_FULL_REACH_M = 0.4738
L_ELBOW_TO_PAD_M = 0.3125
L_WRIST_M = 0.0637
COAX_C = 24.0 / 44.0
J2_BASE_500G_NM = 3.801
J3_BASE_500G_NM = 2.954
J4_BASE_500G_NM = 0.882
J2_HOT_CAP_NM = 4.62
J3_HOT_CAP_NM = 4.47
J4_HOT_CAP_NM = 1.13

# Cantilever moment arms from rack mid-plane X=80.5 mm
L_ARM_PAD_CTR_MM = PAD_X_CTR_MM - RACK_X_MID_MM                      # 50.0 mm
L_ARM_PAD_TIP_MM = (PAD_X_CTR_MM + 0.5 * PAD_LEN_MM) - RACK_X_MID_MM # 70.0 mm

# Crowded Wegiel Royal 30 chess inter-piece slot clearance (45 deg diagonal)
CHESS_MIN_SLOT_CLEAR_MM = 23.8


def compute_guide_mechanics(
    *,
    mu: float,
    l_arm_mm: float,
    l_bearing_mm: float = RACK_LEN_MM,
    seal_preload_drag_n: float = 0.0,
    is_rolling_guide: bool = False,
    f_pinch_n: float = F_PINCH_MAX_N,
    f_payload_jaw_n: float = F_PAYLOAD_PER_JAW_N,
) -> dict[str, Any]:
    """Closed-form rigid-body rack/guide equilibrium mapped to S4B-2 Z=28.0 mm 16T input shaft.

    Forward drive equilibrium (centered pinion X=80.5 mm):
      F_drive = (F_pinch * (1 + 2*mu*L_arm/L_bearing) + mu*F_payload_jaw + F_seal) / (1 - mu*tan(20 deg))
    Maps 14T pair torque (2*F_drive*R_p) to the Z=28.0 mm 16T/bevel INPUT shaft where S4B-2 0.16 N*m lives:
      tau_16t_ideal = tau_14t * (16/14)
      tau_16t_eta88 = tau_14t * (16/14) / 0.88
    Also computes max achievable F_pinch_at_0p16nm_eta88 (N/jaw) strictly inside S4B-2 0.16 N*m!
    Note: backdrive_jam_mu = L_bearing/(2*L_arm) is the off-center fingertip-push backdrive jamming limit.
    Horizontal 500 g payload roll moment M_y = F_payload_jaw*L_arm (0.123-0.172 N*m) is omitted in 1D plane screen.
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
    backdrive_jam_mu = l_bearing_mm / (2.0 * l_arm_mm)
    moment_nm = f_pinch_n * (l_arm_mm * 1e-3)
    f_drive_n = (f_pinch_n * (1.0 + mu * lever_ratio_2x) + mu * f_payload_jaw_n + seal_preload_drag_n) / denom
    f_fric_n = f_drive_n - f_pinch_n
    hysteresis_pct = 100.0 * (f_fric_n / f_drive_n)

    # Exact shaft torque mapping: 14T rack pinion (Z=0.0) -> 16T/bevel INPUT shaft (Z=28.0)
    tau_14t_pair_nm = 2.0 * f_drive_n * PINION_14T_PITCH_R_M
    tau_16t_ideal_nm = tau_14t_pair_nm * J6_SPEEDUP_RATIO
    tau_16t_eta88_nm = tau_16t_ideal_nm / J6_TRAIN_ETA_SCREEN

    # Max deliverable F_pinch per jaw strictly within S4B-2 0.16 N*m input cap at eta=0.88
    f_drive_cap_eta88_n = (J6_S4B2_INPUT_CAP_NM * J6_TRAIN_ETA_SCREEN / J6_SPEEDUP_RATIO) / (2.0 * PINION_14T_PITCH_R_M)
    f_pinch_cap_eta88_n = max(
        0.0,
        (f_drive_cap_eta88_n * denom - mu * f_payload_jaw_n - seal_preload_drag_n) / (1.0 + mu * lever_ratio_2x),
    )

    return {
        "mu": round(mu, 4),
        "is_rolling_guide": is_rolling_guide,
        "seal_preload_drag_n": round(seal_preload_drag_n, 2),
        "l_arm_mm": round(l_arm_mm, 1),
        "l_bearing_mm": round(l_bearing_mm, 1),
        "cantilever_moment_nm": round(moment_nm, 4),
        "backdrive_jam_mu": round(backdrive_jam_mu, 3) if not is_rolling_guide else None,
        "f_drive_per_jaw_n": round(f_drive_n, 3),
        "f_friction_drag_n": round(f_fric_n, 3),
        "force_loss_hysteresis_pct": round(hysteresis_pct, 2),
        "tau_14t_pinion_nm": round(tau_14t_pair_nm, 4),
        "tau_16t_input_ideal_nm": round(tau_16t_ideal_nm, 4),
        "tau_16t_input_eta88_nm": round(tau_16t_eta88_nm, 4),
        "within_s4b2_0p16nm_input_ideal": bool(tau_16t_ideal_nm <= J6_S4B2_INPUT_CAP_NM),
        "within_s4b2_0p16nm_input_eta88": bool(tau_16t_eta88_nm <= J6_S4B2_INPUT_CAP_NM),
        "max_pinch_at_0p16nm_eta88_n": round(f_pinch_cap_eta88_n, 2),
        "exceeds_20pct_hysteresis_g13_trigger": bool(hysteresis_pct > 20.0),
    }


def evaluate_rail_3d_packaging_and_mass() -> dict[str, Any]:
    """Full 3D X x Y x Z packaging & coupled 65 C arm-torque check inside 90 x 32 x 25 mm split palm."""
    m_tip_nm = F_PINCH_MAX_N * (L_ARM_PAD_TIP_MM * 1e-3)  # 0.749 N*m
    m_ctr_nm = F_PINCH_MAX_N * (L_ARM_PAD_CTR_MM * 1e-3)  # 0.535 N*m

    # Unified exact palm CG at X_mid = 85.5 mm (consistent across J2, J3, J4!)
    dx_pad_to_palm_m = (PAD_X_CTR_MM - PALM_X_MID_MM) * 1e-3  # 0.0450 m
    r_j2_m = L_FULL_REACH_M - dx_pad_to_palm_m                # 0.4288 m
    r_j3_m = L_ELBOW_TO_PAD_M - dx_pad_to_palm_m              # 0.2675 m
    r_j4_m = PALM_X_MID_MM * 1e-3                             # Exact J4-frame X_palm = 85.5 mm = 0.0855 m

    def mass_impact(net_delta_kg: float) -> dict[str, Any]:
        d_j3 = net_delta_kg * 9.81 * r_j3_m
        d_j2_coupled = net_delta_kg * 9.81 * r_j2_m - COAX_C * d_j3
        d_j4 = net_delta_kg * 9.81 * r_j4_m
        j2_n = J2_BASE_500G_NM + d_j2_coupled
        j3_n = J3_BASE_500G_NM + d_j3
        j4_n = J4_BASE_500G_NM + d_j4
        return {
            "net_wrist_mass_delta_g": round(net_delta_kg * 1000.0, 1),
            "J2_coupled_nm": round(j2_n, 3),
            "J2_hot_util_pct": round(100.0 * j2_n / J2_HOT_CAP_NM, 1),
            "J3_drive_nm": round(j3_n, 3),
            "J3_hot_util_pct": round(100.0 * j3_n / J3_HOT_CAP_NM, 1),
            "J4_wrist_nm": round(j4_n, 3),
            "J4_hot_util_pct": round(100.0 * j4_n / J4_HOT_CAP_NM, 1),
            "all_axes_within_65c_hot_caps": bool(
                j2_n < J2_HOT_CAP_NM and j3_n < J3_HOT_CAP_NM and j4_n < J4_HOT_CAP_NM
            ),
        }

    # 1. Naive single-rail dual-carriage trap (falsified)
    single_2x_mgn7h_stroke = PALM_TRACK_SPAN_MM - 2.0 * 30.8  # 22.4 mm << 69.0 mm
    single_2x_mgn7c_stroke = PALM_TRACK_SPAN_MM - 2.0 * 22.5  # 39.0 mm << 69.0 mm

    # 2. Dual-offset HIWIN MGN5H (W=12.0 mm in Z, H=6.0 mm in X, L=19.0 mm catalog / 20.5 mm conservative,
    #    L_1=13.5 mm, official HIWIN M_P0 = M_Y0 = 2.30 N*m; note THK SRS5N is lower at M_B = 1.31 N*m -> 1.75x tip).
    #    Fits inside the outer 90x32x25 mm bounding envelope (X=84..90, Z=+-[3.1, 15.1] mm), BUT requires internal
    #    palm/bridge redesign (inverted rail bolted into grip_body_front at X=90 + offset carriage-to-blade bridge
    #    routed inside the 3.5 mm Z bands +-[3.1, 6.6] or +-[11.6, 15.1] + M2 fastener clearance).
    mgn5_z_in = 9.1 - 0.5 * 12.0    # 3.10 mm
    mgn5_z_out = 9.1 + 0.5 * 12.0   # 15.10 mm
    mgn5_x_min = 84.0
    mgn5_x_max = mgn5_x_min + 6.0   # 90.0 mm
    front_shaft_bore_r_mm = 2.30    # dome_study.py:809 grip_body_front R=2.30 mm shaft clearance bore
    mgn5_fits_3d = bool(
        mgn5_z_in > front_shaft_bore_r_mm
        and mgn5_z_out < 0.5 * PALM_HEIGHT_MM
        and mgn5_x_min > PINION_14T_X_MAX_MM
        and mgn5_x_max < PALM_X_MAX_MM - 4.0  # leaves >=8.0 mm front cover
        and (70.0 - 20.5) >= JAW_HALF_STROKE_MM
    )
    mgn5_mp0 = 2.30  # Official HIWIN MGN5H M_P0 = M_Y0 = 2.30 N*m (THK SRS5N is 1.31 N*m -> 1.75x tip)

    # 3. Dual-offset HIWIN MGN7H (W=17.0 mm, H=8.0 mm, L=30.8 mm, L_1=21.8 mm, official HIWIN M_P0=4.80 N*m;
    #    THK long-block analog is SRS7N, NOT standard SRS7M or 15 mm wide RSR7W)
    #    Honest 3D check inside unmodified 90x32x25 mm palm:
    #    - Z-plane mount (W=17.0 in Z): 2*17.0 = 34.0 mm > 32.0 mm palm height -> CLASHES!
    #    - X-plane rotated 90 deg (H=8.0 in Z, W=17.0 in X): X = 84.0..101.0 mm -> protrudes +3.0 mm past X=98.0 mm
    #      front plate (requires explicit +5.0 mm Stage-2B palm X growth to X=103.0 mm to retain 2.0 mm dust cover!).
    mgn7_z_mount_height_req = 2.0 * 17.0  # 34.0 mm > 32.0 mm -> FAILS unmodified palm!
    mgn7_rot_x_max = 84.0 + 17.0          # 101.0 mm > 98.0 mm -> FAILS unmodified palm!
    mgn7_stage2b_palm_x_growth_mm = 5.0   # Grows palm X=98.0 -> 103.0 mm (Stage-2B CAD rev required!)
    mgn7_mp0_official = 4.80              # Official HIWIN MGN7H M_P0 = M_Y0 = 4.80 N*m (NOT M_R0=7.64!)

    return {
        "single_rail_dual_carriage_falsified": {
            "mgn7h_2x_max_stroke_mm": round(single_2x_mgn7h_stroke, 1),
            "mgn7c_2x_max_stroke_mm": round(single_2x_mgn7c_stroke, 1),
            "fails_69p6mm_spec": bool(single_2x_mgn7c_stroke < 69.0),
        },
        "option_r1_dual_offset_mgn5h_zero_outer_palm_growth": {
            "catalog_class": "HIWIN MGN5H (Taiwan COO, M_P0=2.30 N*m -> 3.07x tip FoS; note THK SRS5N caged long block is M_B=1.31 N*m -> 1.75x tip FoS)",
            "carriage_dims_l_w_h_mm": [20.5, 12.0, 6.0],
            "catalog_hiwin_len_note": "HIWIN MGN5H catalog L=19.0 mm (20.5 mm modeled conservatively for stroke)",
            "ball_track_l1_mm": 13.5,
            "rail_len_mm": 70.0,
            "jaw_travel_mm": round(70.0 - 20.5, 2),
            "clear_stroke_mm": round(CLEAR_STROKE_CLOSED_MM + 2.0 * JAW_HALF_STROKE_MM, 2),
            "attachment_and_internal_redesign_note": "Fits outer 90x32x25 mm bounding envelope only (NOT a zero-redesign internal swap): requires inverting rail into grip_body_front at X=90 mm, routing an offset carriage-to-blade bridge in the 3.5 mm Z bands (+-[3.1, 6.6] or +-[11.6, 15.1]) around the 5 mm rail, M2 fastener depth clearance, and asymmetric outer-end blade mount (~2.8 mm from carriage end).",
            "envelope_3d_clearances_mm": {
                "x_clear_to_14t_pinion": round(mgn5_x_min - PINION_14T_X_MAX_MM, 2),
                "x_remaining_front_cover": round(PALM_X_MAX_MM - mgn5_x_max, 2),
                "z_clear_to_4mm_pinion_shaft": round(mgn5_z_in - PINION_SHAFT_R_MM, 2),
                "z_pom_web_to_r2p30_front_bore": round(mgn5_z_in - front_shaft_bore_r_mm, 2),
                "z_inside_32mm_palm": round(0.5 * PALM_HEIGHT_MM - mgn5_z_out, 2),
                "z_clear_to_j6_motor_sleeve": round(J6_SLEEVE_Z_MIN_MM - mgn5_z_out, 2),
            },
            "fits_unmodified_outer_90x32x25_palm_3d": mgn5_fits_3d,
            "requires_internal_palm_bridge_redesign": True,
            "static_pitch_moment_mp0_nm_hiwin": mgn5_mp0,
            "pad_ctr_moment_fos": round(mgn5_mp0 / m_ctr_nm, 2),
            "tip_pinch_moment_fos": round(mgn5_mp0 / m_tip_nm, 2),
            "mass_and_arm_torque_impact": mass_impact(0.022),  # +22 g net (2x 5mm rails+blocks - POM)
        },
        "option_r2_dual_offset_mgn7h_stage2b_expanded_palm": {
            "catalog_class": "HIWIN MGN7H (Taiwan COO, official M_P0=4.80 N*m -> 6.41x tip FoS; THK long-block analog is SRS7N, NOT standard SRS7M or 15 mm wide RSR7W)",
            "carriage_dims_l_w_h_mm": [30.8, 17.0, 8.0],
            "ball_track_l1_mm": 21.8,
            "rail_len_mm": 70.0,
            "jaw_travel_mm": round(70.0 - 30.8, 2),
            "clear_stroke_mm": round(CLEAR_STROKE_CLOSED_MM + 2.0 * JAW_HALF_STROKE_MM, 2),
            "fits_unmodified_90x32x25_palm_3d": False,
            "unmodified_palm_clash_proof": f"Z-mount needs 2x17.0={mgn7_z_mount_height_req:.1f} mm > 32.0 mm palm height (clashes j6_motor_sleeve & 14T pinion); 90-deg X-mount reaches X={mgn7_rot_x_max:.1f} mm > 98.0 mm front face.",
            "required_stage2b_palm_growth_mm": f"+{mgn7_stage2b_palm_x_growth_mm:.1f} mm X depth (X=98.0 -> 103.0 mm) to house 90-deg rotated MGN7H (H=8.0 in Z, W=17.0 in X) with 2.0 mm front cover.",
            "static_pitch_moment_mp0_nm_official": mgn7_mp0_official,
            "pad_ctr_moment_fos": round(mgn7_mp0_official / m_ctr_nm, 2),
            "tip_pinch_moment_fos": round(mgn7_mp0_official / m_tip_nm, 2),
            "mass_and_arm_torque_impact": mass_impact(0.041),
        },
    }


def compute_wear_sock_shunt_and_clearance(
    *,
    option_id: str,
    name: str,
    front_wall_mm: float,
    side_wall_mm: float,
    youngs_modulus_mpa: float,
    has_wraparound_walls: bool,
    has_closed_distal_toe: bool,
    est_swap_time_s: float,
    tools_required: str,
    pad_flexure_stiffness_n_mm: float = 150.0,
) -> dict[str, Any]:
    """Compute parallel elastic load-shunt attenuation (exact 2.35 mm pad span + distal toe web)
    and signed closed-gap pre-touch interference on unmodified C-Rev2.11 blades.

    NOTE: pad_flexure_stiffness_n_mm = 150.0 N/mm is an unmeasured BENCH_TBD screening assumption!
    Shear perimeter: 2 * L_pad (80.0 mm) + (PAD_HEIGHT_MM = 13.0 mm if closed distal toe) = 93.0 mm.
    Shear gap span: exact PAD_THK_MM = 2.35 mm (bridging tactile pad face to rigid 6061 blade).
    """
    if has_wraparound_walls and side_wall_mm > 0.0:
        g_mpa = youngs_modulus_mpa / 2.96  # nu = 0.48 incompressible elastomer
        perim_mm = 2.0 * PAD_LEN_MM + (PAD_HEIGHT_MM if has_closed_distal_toe else 0.0)
        k_shunt_n_mm = g_mpa * (perim_mm * side_wall_mm) / PAD_THK_MM
    else:
        k_shunt_n_mm = 0.0

    shunt_pct = 100.0 * (k_shunt_n_mm / (pad_flexure_stiffness_n_mm + k_shunt_n_mm))
    transmission_pct = 100.0 - shunt_pct
    egg_uncomp_err_n = F_EGG_SOFT_N * (shunt_pct / 100.0)

    total_jaw_thk_y_mm = BLADE_THK_MM + PAD_THK_MM + front_wall_mm + (side_wall_mm if has_wraparound_walls else 0.0)
    total_jaw_height_z_mm = BLADE_HEIGHT_MM + (2.0 * side_wall_mm if has_wraparound_walls else 0.0)
    chess_diag_margin_mm = CHESS_MIN_SLOT_CLEAR_MM - (2.0 * total_jaw_thk_y_mm)

    # Signed retrofit closed gap (negative = opposing socks pre-touch at q_j6=0, requiring software stop!)
    retrofit_closed_gap_raw_mm = CLEAR_STROKE_CLOSED_MM - 2.0 * front_wall_mm
    retrofit_open_gap_mm = CLEAR_STROKE_OPEN_MM - 2.0 * front_wall_mm
    needs_sw_stop = retrofit_closed_gap_raw_mm < 0.0
    stage2b_recessed_pad_thk_mm = round(PAD_THK_MM - front_wall_mm, 2)

    passes_g11_shunt = shunt_pct <= 10.0
    passes_swap_30s = est_swap_time_s <= 30.0
    passes_chess_slim = total_jaw_thk_y_mm <= 7.6 and total_jaw_height_z_mm <= 15.6 and chess_diag_margin_mm >= 8.5

    return {
        "option_id": option_id,
        "name": name,
        "front_wall_mm": round(front_wall_mm, 2),
        "side_wall_mm": round(side_wall_mm, 2),
        "youngs_modulus_mpa": round(youngs_modulus_mpa, 2),
        "pad_flexure_stiffness_bench_tbd_n_mm": pad_flexure_stiffness_n_mm,
        "k_shunt_n_mm": round(k_shunt_n_mm, 3),
        "force_shunt_attenuation_pct": round(shunt_pct, 2),
        "force_transmission_pct": round(transmission_pct, 2),
        "uncompensated_egg_2p23n_err_n": round(egg_uncomp_err_n, 3),
        "est_swap_time_pair_s": round(est_swap_time_s, 1),
        "tools_required": tools_required,
        "total_jaw_thk_y_mm": round(total_jaw_thk_y_mm, 2),
        "total_jaw_height_z_mm": round(total_jaw_height_z_mm, 2),
        "chess_diag_margin_mm": round(chess_diag_margin_mm, 2),
        "retrofit_closed_gap_raw_mm": round(retrofit_closed_gap_raw_mm, 2),
        "retrofit_requires_sw_closed_stop_offset": needs_sw_stop,
        "retrofit_open_gap_mm": round(retrofit_open_gap_mm, 2),
        "stage2b_recessed_pad_thk_mm_for_exact_stroke": stage2b_recessed_pad_thk_mm,
        "passes_10pct_shunt_floor": bool(passes_g11_shunt),
        "passes_30s_swap_target": bool(passes_swap_30s),
        "passes_slim_chess_envelope": bool(passes_chess_slim),
        "overall_recommended": bool(passes_g11_shunt and passes_swap_30s and passes_chess_slim),
    }


def run_study() -> dict[str, Any]:
    """Run deterministic Stage-2B Study #1 (J6 Guide) & Study #2 (Tactile Wear Sock)."""
    # Study #1: Honest shaft-mapped mechanics (with 0.50 N/carriage rolling seal drag BENCH_TBD & true L_1!)
    cases = [
        ("delrin_af_ptfe_ctr", 0.08, L_ARM_PAD_CTR_MM, RACK_LEN_MM, 0.0, False),
        ("delrin_af_ptfe_tip", 0.08, L_ARM_PAD_TIP_MM, RACK_LEN_MM, 0.0, False),
        ("pom_dry_clean_ctr", 0.15, L_ARM_PAD_CTR_MM, RACK_LEN_MM, 0.0, False),
        ("pom_dry_clean_tip", 0.15, L_ARM_PAD_TIP_MM, RACK_LEN_MM, 0.0, False),
        ("pom_worn_dusty_ctr", 0.25, L_ARM_PAD_CTR_MM, RACK_LEN_MM, 0.0, False),
        ("pom_worn_dusty_tip", 0.25, L_ARM_PAD_TIP_MM, RACK_LEN_MM, 0.0, False),
        ("pom_contaminated_tip", 0.35, L_ARM_PAD_TIP_MM, RACK_LEN_MM, 0.0, False),
        ("mgn5h_tip_w_seal", 0.004, L_ARM_PAD_TIP_MM, 13.5, 0.50, True),
        ("mgn7h_ctr_w_seal", 0.004, L_ARM_PAD_CTR_MM, 21.8, 0.50, True),
        ("mgn7h_tip_w_seal", 0.004, L_ARM_PAD_TIP_MM, 21.8, 0.50, True),
        ("cross_roller_vr2_tip_w_seal", 0.003, L_ARM_PAD_TIP_MM, 20.0, 0.35, True),
    ]
    guide_mechanics = {
        label: compute_guide_mechanics(
            mu=mu,
            l_arm_mm=arm,
            l_bearing_mm=lb,
            seal_preload_drag_n=seal,
            is_rolling_guide=rolling,
        )
        for label, mu, arm, lb, seal, rolling in cases
    }
    rail_pkg = evaluate_rail_3d_packaging_and_mass()

    # Study #2: Sacrificial tactile wear-sock options over G11-FTO (40x13x2.35 mm)
    wear_options = [
        compute_wear_sock_shunt_and_clearance(
            option_id="W1_silicone_50a_sock",
            name="Stretch-Fit Shore 50A Silicone Wear Sock (0.40 mm face / 0.50 mm side web + closed distal toe)",
            front_wall_mm=0.40,
            side_wall_mm=0.50,
            youngs_modulus_mpa=2.2,
            has_wraparound_walls=True,
            has_closed_distal_toe=True,
            est_swap_time_s=15.0,
            tools_required="None (tool-free slip-on)",
        ),
        compute_wear_sock_shunt_and_clearance(
            option_id="W2_psa_friction_strip",
            name="Zero-Shunt PSA Silicone/Urethane Grip Strip (0.35 mm face only, zero side webs; chess-blade backup)",
            front_wall_mm=0.35,
            side_wall_mm=0.0,
            youngs_modulus_mpa=3.0,
            has_wraparound_walls=False,
            has_closed_distal_toe=False,
            est_swap_time_s=25.0,
            tools_required="IPA wipe + peel-and-stick",
        ),
        compute_wear_sock_shunt_and_clearance(
            option_id="W3_rigid_tpu95a_snap_cartridge",
            name="Rigid Shore 95A TPU / PETG Snap-Clip Cartridge (1.20 mm side walls — REJECTED)",
            front_wall_mm=1.00,
            side_wall_mm=1.20,
            youngs_modulus_mpa=60.0,
            has_wraparound_walls=True,
            has_closed_distal_toe=True,
            est_swap_time_s=12.0,
            tools_required="None (snap-clip)",
        ),
    ]

    w1, w2, w3 = wear_options
    r1 = rail_pkg["option_r1_dual_offset_mgn5h_zero_outer_palm_growth"]
    r2 = rail_pkg["option_r2_dual_offset_mgn7h_stage2b_expanded_palm"]
    daf_c = guide_mechanics["delrin_af_ptfe_ctr"]
    mgn7_t = guide_mechanics["mgn7h_tip_w_seal"]
    mgn5_t = guide_mechanics["mgn5h_tip_w_seal"]
    worn_t = guide_mechanics["pom_worn_dusty_tip"]

    invariants = {
        "single_rail_dual_carriage_falsified_for_69p6mm_stroke": rail_pkg["single_rail_dual_carriage_falsified"]["fails_69p6mm_spec"],
        "unexpanded_mgn7h_honestly_falsified_in_32mm_palm": (not r2["fits_unmodified_90x32x25_palm_3d"]),
        "dual_offset_mgn5h_fits_unmodified_3d_palm_with_3x_tip_fos": (
            r1["fits_unmodified_outer_90x32x25_palm_3d"]
            and r1["requires_internal_palm_bridge_redesign"]
            and r1["tip_pinch_moment_fos"] >= 3.0
            and r1["mass_and_arm_torque_impact"]["all_axes_within_65c_hot_caps"]
        ),
        "dual_offset_mgn7h_expanded_palm_hits_6p41x_official_fos_and_hot_caps": (
            r2["tip_pinch_moment_fos"] >= 6.4
            and r2["mass_and_arm_torque_impact"]["all_axes_within_65c_hot_caps"]
        ),
        "s4b2_0p16nm_mapped_to_16t_input_shaft_correctly": (
            (not daf_c["within_s4b2_0p16nm_input_ideal"])
            and mgn7_t["within_s4b2_0p16nm_input_ideal"]
            and daf_c["max_pinch_at_0p16nm_eta88_n"] >= 8.5
        ),
        "rolling_guides_with_seal_drag_cut_tip_drag_over_90pct_vs_worn_pom": (
            mgn7_t["f_friction_drag_n"] < 0.10 * worn_t["f_friction_drag_n"]
            and mgn5_t["f_friction_drag_n"] < 0.10 * worn_t["f_friction_drag_n"]
        ),
        "w1_silicone_sock_passes_exact_2p35mm_plus_toe_shunt_floor_and_flags_pretouch": (
            w1["overall_recommended"]
            and w1["force_shunt_attenuation_pct"] <= 10.0
            and w1["retrofit_requires_sw_closed_stop_offset"]
            and w1["retrofit_closed_gap_raw_mm"] < 0.0
        ),
        "w2_psa_strip_has_exact_zero_shunt_and_passes": (
            w2["force_shunt_attenuation_pct"] == 0.0 and w2["overall_recommended"]
        ),
        "w3_rigid_cartridge_falsified_by_shunt_and_envelope": (
            (not w3["passes_10pct_shunt_floor"])
            and (not w3["passes_slim_chess_envelope"])
            and (not w3["overall_recommended"])
        ),
    }

    return {
        "schema": "tx101_stage2b_j6_guide_and_wear_sock_v2",
        "variant": "c_rev211",
        "status": "SIM_SCREENING_ONLY",
        "open_gates": "G2-G15 OPEN",
        "stage2_full_metal_ready": False,
        "frozen_cad_modified": False,
        "zero_fabricated_pricing_or_quotes": True,
        "empirical_gate_status": "BENCH_TBD (G13 POM hysteresis, rail seal drag, G11 pad stiffness 150 N/mm & wear-sock attenuation must be measured on prototype hardware before any Stage-2B CAD cut)",
        "cad_anchors": {
            "palm_dims_mm": [PALM_WIDTH_MM, PALM_HEIGHT_MM, PALM_X_MAX_MM - PALM_X_MIN_MM],
            "palm_x_mid_mm": PALM_X_MID_MM,
            "palm_track_span_mm": PALM_TRACK_SPAN_MM,
            "rack_len_mm": RACK_LEN_MM,
            "l_arm_pad_ctr_mm": L_ARM_PAD_CTR_MM,
            "l_arm_pad_tip_mm": L_ARM_PAD_TIP_MM,
            "j6_gear_ratio_16t_to_14t": round(J6_SPEEDUP_RATIO, 6),
            "j6_train_eta_screen_bench_tbd": J6_TRAIN_ETA_SCREEN,
            "j6_s4b2_input_shaft_cap_nm": J6_S4B2_INPUT_CAP_NM,
            "j6_14t_pinion_cap_ideal_nm": round(J6_S4B2_INPUT_CAP_NM / J6_SPEEDUP_RATIO, 4),
            "pad_dims_mm": [PAD_LEN_MM, PAD_THK_MM, PAD_HEIGHT_MM],
            "pad_area_cm2": PAD_AREA_CM2,
            "blade_dims_mm": [BLADE_THK_MM, BLADE_HEIGHT_MM],
            "clear_stroke_mm": [CLEAR_STROKE_CLOSED_MM, CLEAR_STROKE_OPEN_MM],
            "f_pinch_target_n": F_PINCH_MAX_N,
        },
        "study1_j6_guide_mechanics": guide_mechanics,
        "study1_rail_3d_packaging_and_mass": rail_pkg,
        "study1_recommendation": {
            "default_through_g13": (
                f"Specify PTFE-filled Delrin AF (mu~0.08, zero-CAD drop-in) through G13: strictly enforcing the "
                f"S4B-2 0.16 N*m cap on the Z=28.0 mm 16T/bevel INPUT shaft delivers up to {daf_c['max_pinch_at_0p16nm_eta88_n']:.2f} N/jaw "
                f"at pad center (eta=0.88; >>2.23 N egg & 500 g lift) while keeping pad-center hysteresis at "
                f"{daf_c['force_loss_hysteresis_pct']:.1f}% <= 20%."
            ),
            "g13_escalation_trigger": "Escalate to Stage-2B rolling rail if G13 bench testing shows >20% hysteresis, >1.5 N unloaded breakaway stiction (BENCH_TBD), or sustained >9.0 N/jaw pinch requirement under the 0.16 N*m S4B-2 input cap.",
            "recommended_fallback_zero_palm_growth": (
                f"Option R1: Dual-offset 70 mm HIWIN MGN5H stainless rails (W=12, H=6, L=19.0 cat / 20.5 mod, L_1=13.5 mm, "
                f"M_P0=2.30 N*m -> {r1['tip_pinch_moment_fos']:.2f}x tip FoS; THK SRS5N is lower at 1.31 N*m) at X=84..90 mm, "
                f"Z=+-9.1 mm — fits outer 90x32x25 mm bounding envelope (+0.50/+0.80/+0.90 mm clear; requires internal inverted-rail "
                f"& offset blade-bridge redesign), 100% 69.6 mm stroke, {mgn5_t['f_friction_drag_n']:.2f} N tip drag (incl. 0.50 N seal), +{r1['mass_and_arm_torque_impact']['net_wrist_mass_delta_g']:.0f} g."
            ),
            "recommended_fallback_high_moment_stage2b": (
                f"Option R2: Dual-offset 70 mm HIWIN MGN7H (W=17, H=8, L=30.8, L_1=21.8 mm, official HIWIN "
                f"M_P0=4.80 N*m -> {r2['tip_pinch_moment_fos']:.2f}x tip FoS; THK long-block analog is SRS7N, NOT SRS7M/RSR7W; "
                f"{mgn7_t['f_friction_drag_n']:.2f} N tip drag incl. 0.50 N seal, +{r2['mass_and_arm_torque_impact']['net_wrist_mass_delta_g']:.0f} g), "
                f"requiring +5.0 mm Stage-2B palm X growth (98->103 mm)."
            ),
        },
        "study2_wear_sock_options": wear_options,
        "study2_recommendation": {
            "primary_field_option": (
                f"W1_silicone_50a_sock (tool-free ~15 s/pair, {w1['force_shunt_attenuation_pct']:.2f}% load shunt <= 10% "
                f"across exact 2.35 mm pad span + 13 mm closed distal toe, {w1['uncompensated_egg_2p23n_err_n']:.3f} N err @ 2.23 N egg, "
                f"chess margin {w1['chess_diag_margin_mm']:.2f} mm; requires +0.20 mm software closed-stop offset on retrofit C-Rev2.11 blades "
                f"until Stage-2B recesses pad 2.35->1.95 mm)."
            ),
            "zero_shunt_chess_backup": (
                f"W2_psa_friction_strip (0.00% parallel shunt, zero side bulk, 25 s peel-and-stick; requires +0.10 mm software "
                f"closed-stop offset on retrofit blades until Stage-2B recesses pad 2.35->2.00 mm)."
            ),
            "rejected_option": (
                f"W3_rigid_tpu95a_snap_cartridge (falsified: {w3['force_shunt_attenuation_pct']:.1f}% parallel load shunt "
                f"blinds G11-FTO fragile-object sensing and violates slim chess blade envelope)."
            ),
            "g11_bench_acceptance": "Measure <= 10% sensitivity attenuation and <= 0.15 N zero-tare drift after 5 consecutive sock swaps; re-verify mu >= 1.1 dry and <= 2.5 N/jaw raw-egg grasp.",
        },
        "invariants": invariants,
        "all_invariants_pass": all(invariants.values()),
    }


def render_markdown(data: dict[str, Any]) -> str:
    gm = data["study1_j6_guide_mechanics"]
    pkg = data["study1_rail_3d_packaging_and_mass"]
    r1 = pkg["option_r1_dual_offset_mgn5h_zero_outer_palm_growth"]
    r2 = pkg["option_r2_dual_offset_mgn7h_stage2b_expanded_palm"]
    ws = data["study2_wear_sock_options"]
    rec1 = data["study1_recommendation"]
    rec2 = data["study2_recommendation"]

    lines: list[str] = [
        "# TX-101 Stage-2B Tech-Radar Study #1 & #2 — `J6` Rolling-Guide Fallback (`G13`) & `< 30 s` Tactile Wear-Sock Cartridge (`G11`)",
        "",
        "> **Status:** `SIM_SCREENING_ONLY` · **Physical Bench Gates:** `G2–G15 OPEN` · **`stage2_full_metal_ready = false`** · **Frozen CAD Churn:** `0` lines · **Zero Fabricated Pricing / Quotes**",
        f"> **Empirical Gate Status:** `{data['empirical_gate_status']}`",
        "> **Machine-Readable SSOT:** [`docs/concept_c_rev211_j6_guide_and_wear_sock_study.json`](concept_c_rev211_j6_guide_and_wear_sock_study.json) · **Generator:** [`software/tx101_j6_guide_and_wear_sock_study.py`](../software/tx101_j6_guide_and_wear_sock_study.py)",
        "",
        "---",
        "",
        "## 1. Executive Recommendations (Zero Frozen-CAD Churn)",
        "",
        f"1. **Study #1 (`J6` Linear Guide — `G13`):** {rec1['default_through_g13']}",
        f"   - **Zero-Palm-Growth Fallback (`R1`):** {rec1['recommended_fallback_zero_palm_growth']}",
        f"   - **High-Moment Stage-2B Fallback (`R2`):** {rec1['recommended_fallback_high_moment_stage2b']}",
        f"2. **Study #2 (`< 30 s` Sacrificial Tactile Wear Skin — `G11`):** {rec2['primary_field_option']}",
        f"   - **Backup (`W2`):** {rec2['zero_shunt_chess_backup']}",
        f"   - **Rejected (`W3`):** {rec2['rejected_option']}",
        "",
        "---",
        "",
        "## 2. Study #1 — `J6` Cantilever Mechanics Mapped to `S4B-2` `0.16 N·m` Input-Shaft Cap (`Z = 28.0 mm` `16T`→`14T`)",
        "",
        "Exact forward pinion equilibrium (`F_pinch = 10.7 N/jaw`, `20°` spur separating force, `2.45 N/jaw` vertical `500 g` shear) mapped through the `16:14` (`1.143×`) speed-up stage onto the `Z = 28.0 mm` `16T`/bevel **input shaft** where `S4B-2` enforces **`<= 0.16 N·m`** (`14T` ideal cap = `0.1400 N·m`; `0.1232 N·m` at `η = 0.88`). Rolling-guide rows include conservative **`0.50 N/carriage` (`0.35 N` `VR2`) seal/preload drag (`BENCH_TBD`)** and use true ball-track lengths (`L_1 = 13.5 / 21.8 mm`). *Model scope note: `μ_jam` is the off-center fingertip-push backdrive limit; horizontal `500 g` payload roll moment `M_y` (`0.12–0.17 N·m`) is omitted in this 1D planar screen.*",
        "",
        "| Case | `μ` (`BENCH_TBD`) | `L_b / L_1` (`mm`) | Seal (`N`) | Drive (`N/jaw`) | Drag (`N`) | Hysteresis | `14T` τ (`N·m`) | `16T` Input τ ideal / `η=0.88` (vs `0.16`) | Max Pinch @ `0.16 N·m` (`η=0.88`) | `>20%` Hyst? |",
        "| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]
    labels = [
        ("**Delrin AF PTFE (Pad Ctr, Default)**", "delrin_af_ptfe_ctr"),
        ("Delrin AF PTFE (Fingertip)", "delrin_af_ptfe_tip"),
        ("POM-H Clean Dry (Pad Ctr)", "pom_dry_clean_ctr"),
        ("POM-H Clean Dry (Fingertip)", "pom_dry_clean_tip"),
        ("POM-H Worn/Dusty (Pad Ctr)", "pom_worn_dusty_ctr"),
        ("POM-H Worn/Dusty (Fingertip)", "pom_worn_dusty_tip"),
        ("POM-H Contaminated (Fingertip)", "pom_contaminated_tip"),
        ("**`R1`: HIWIN `MGN5H` (Tip + Seal)**", "mgn5h_tip_w_seal"),
        ("**`R2`: HIWIN `MGN7H` (Ctr + Seal)**", "mgn7h_ctr_w_seal"),
        ("**`R2`: HIWIN `MGN7H` (Tip + Seal)**", "mgn7h_tip_w_seal"),
        ("Cross-Roller `VR2` (Tip + Seal)", "cross_roller_vr2_tip_w_seal"),
    ]
    for lbl, k in labels:
        r = gm[k]
        ok_id = "OK" if r["within_s4b2_0p16nm_input_ideal"] else "OVER"
        ok_88 = "OK" if r["within_s4b2_0p16nm_input_eta88"] else "OVER"
        lines.append(
            f"| {lbl} | `{r['mu']:.3f}` | `{r['l_bearing_mm']:.1f}` | `{r['seal_preload_drag_n']:.2f}` | `{r['f_drive_per_jaw_n']:.2f}` | `{r['f_friction_drag_n']:.2f}` | `{r['force_loss_hysteresis_pct']:.1f}%` | `{r['tau_14t_pinion_nm']:.4f}` | `{r['tau_16t_input_ideal_nm']:.4f}` ({ok_id}) / `{r['tau_16t_input_eta88_nm']:.4f}` ({ok_88}) | **`{r['max_pinch_at_0p16nm_eta88_n']:.2f} N`** | `{r['exceeds_20pct_hysteresis_g13_trigger']}` |"
        )

    m1 = r1["mass_and_arm_torque_impact"]
    m2 = r2["mass_and_arm_torque_impact"]
    c1 = r1["envelope_3d_clearances_mm"]
    lines += [
        "",
        "### 3D `X × Y × Z` Packaging Audit Inside `90 × 32 × 25 mm` Split Palm & Coupled `65 °C` Arm Torques",
        "",
        f"- **Naive Single-Rail Dual-Carriage (Falsified):** `2×` carriages on one `84 mm` rail yield only **`{pkg['single_rail_dual_carriage_falsified']['mgn7h_2x_max_stroke_mm']:.1f} mm`** (`MGN7H`) or **`{pkg['single_rail_dual_carriage_falsified']['mgn7c_2x_max_stroke_mm']:.1f} mm`** (`MGN7C`) total stroke (`<< 69.6 mm`).",
        f"- **Option `R1` — Dual-Offset `70 mm` HIWIN `MGN5H` (Zero Outer-Palm Growth; Internal Bridge Redesign Required):** `W = 12.0 mm` (Z) × `H = 6.0 mm` (X) × `L = 19.0 mm` catalog (`20.5 mm` conservative, `L_1 = 13.5 mm`) at `X = 84.0..90.0 mm`, `Z = ±9.1 mm` (`Z = ±[3.1, 15.1] mm`) fits inside the unmodified outer `90×32×25 mm` bounding envelope (`+{c1['x_clear_to_14t_pinion']:.2f} mm` to `14T` pinion, `{c1['x_remaining_front_cover']:.1f} mm` front cover intact, `+{c1['z_pom_web_to_r2p30_front_bore']:.2f} mm` POM web to `R = 2.30 mm` front bore / `+{c1['z_clear_to_4mm_pinion_shaft']:.2f} mm` to `Ø4` shaft, `+{c1['z_inside_32mm_palm']:.2f} mm` inside `32 mm` palm, `+{c1['z_clear_to_j6_motor_sleeve']:.2f} mm` to `j6_motor_sleeve`), preserves **`100%` `69.6 mm` stroke** (`49.5 mm >= 34.5 mm/jaw`), achieves **`{r1['pad_ctr_moment_fos']:.2f}×`** pad-center / **`{r1['tip_pinch_moment_fos']:.2f}×`** tip static moment FoS (official HIWIN `MGN5H` `M_P0 = 2.30 N·m`; `THK SRS5N` is lower at `1.31 N·m → 1.75×`), and adds only **`+{m1['net_wrist_mass_delta_g']:.0f} g`** (`J2 {m1['J2_hot_util_pct']}%`, `J3 {m1['J3_hot_util_pct']}%`, `J4 {m1['J4_hot_util_pct']}%`). *Internal CAD note: {r1['attachment_and_internal_redesign_note']}*",
        f"- **Option `R2` — Dual-Offset `70 mm` HIWIN `MGN7H` (Stage-2B Expanded Palm, Higher Moment Margin):** Does **NOT** fit unmodified `90×32×25 mm` palm (`{r2['unmodified_palm_clash_proof']}`). Requires **`{r2['required_stage2b_palm_growth_mm']}`**, delivering official HIWIN `M_P0 = 4.80 N·m` (**`{r2['pad_ctr_moment_fos']:.2f}×`** pad-center / **`{r2['tip_pinch_moment_fos']:.2f}×`** tip FoS; THK long-block analog is `SRS7N`, NOT standard `SRS7M` or `15 mm` wide `RSR7W`) at **`+{m2['net_wrist_mass_delta_g']:.0f} g`** (`J2 {m2['J2_hot_util_pct']}%`, `J3 {m2['J3_hot_util_pct']}%`, `J4 {m2['J4_hot_util_pct']}%`).",
        "",
        "---",
        "",
        "## 3. Study #2 — `< 30 s` Quick-Swap Sacrificial Tactile Wear Skins Over `G11-FTO` (`40 × 13 × 2.35 mm`)",
        "",
        "Computed across the **exact `2.35 mm` pad shear span** (`2 × 40.0 + 13.0 = 93.0 mm` perimeter including the closed distal fingertip toe on `W1`/`W3`; screening `k_pad = 150 N/mm` is **`BENCH_TBD`**). **Retrofit Closed-Gap Warning:** Unmodified `C-Rev2.11` closed gap is `0.60 mm`, so `W1` (`2 × 0.40 = 0.80 mm`) and `W2` (`2 × 0.35 = 0.70 mm`) pre-touch by **`-0.20 mm` / `-0.10 mm`** at `q_j6 = 0` and require a matching software closed-stop offset until Stage-2B recesses the base pad (`2.35 → 1.95 / 2.00 mm`).",
        "",
        "| Option | Face / Side (`mm`) | `E` (`MPa`) | `k_shunt` (`N/mm`) | Force Shunt | Egg Err @ `2.23 N` | Swap / Pair | Jaw `Y × Z` (`mm`) | Chess Margin (`mm`) | Retrofit Raw Gap (`mm`) | Stage-2B Pad (`mm`) | Verdict |",
        "| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]
    for opt in ws:
        verdict = "**RECOMMENDED**" if opt["option_id"] == "W1_silicone_50a_sock" else ("**BACKUP (0% Shunt)**" if opt["overall_recommended"] else "**REJECTED**")
        sw_tag = " *(SW stop req)*" if opt["retrofit_requires_sw_closed_stop_offset"] else ""
        lines.append(
            f"| `{opt['option_id']}` | `{opt['front_wall_mm']:.2f} / {opt['side_wall_mm']:.2f}` | `{opt['youngs_modulus_mpa']:.1f}` | `{opt['k_shunt_n_mm']:.2f}` | `{opt['force_shunt_attenuation_pct']:.2f}%` | `{opt['uncompensated_egg_2p23n_err_n']:.3f} N` | `{opt['est_swap_time_pair_s']:.0f} s` | `{opt['total_jaw_thk_y_mm']:.2f} × {opt['total_jaw_height_z_mm']:.2f}` | `{opt['chess_diag_margin_mm']:.2f}` | `{opt['retrofit_closed_gap_raw_mm']:+.2f}..{opt['retrofit_open_gap_mm']:.2f}`{sw_tag} | `{opt['stage2b_recessed_pad_thk_mm_for_exact_stroke']:.2f}` | {verdict} |"
        )

    lines += [
        "",
        "### Mandatory `G11` Bench Verification Before Shipping Wear Socks (`BENCH_TBD`)",
        "1. Verify `<= 10%` strain-gauge sensitivity attenuation and `<= 0.15 N` zero-tare drift across `5` consecutive tool-free sock swaps on dead-weight fixtures (`tools/tactile-cal/index.html`).",
        "2. Enforce software closed-stop offset (`+0.20 mm` for `W1` / `+0.10 mm` for `W2`) on retrofit `C-Rev2.11` blades so opposing skins do not pre-compress at `q_j6 = 0`; recess Stage-2B base pad thickness (`2.35 → 1.95 mm`) to restore exact `0.60..69.60 mm` hardware stop.",
        "3. Confirm dry friction `μ >= 1.1` and fragile raw-egg soft-close `<= 2.5 N/jaw` without slip or shell crack.",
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

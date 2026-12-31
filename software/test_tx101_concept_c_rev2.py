#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Regression tests for TX-101 Concept C-Rev2.6 (Pre-Metal Single-Manifold Saucer Hybrid)."""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
CAD_DIR = REPO_ROOT / "cad"
SIM_DIR = REPO_ROOT / "simulation"
if str(CAD_DIR) not in sys.path:
    sys.path.insert(0, str(CAD_DIR))
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

from tx101_concept_c_rev2_dome_study import run_study  # noqa: E402
from tx101_concept_c_rev2_physics_audit import (  # noqa: E402
    COAX_C,
    N_J2_TOTAL,
    N_J3_TOTAL,
    evaluate_coaxial_slip_observer,
    run_audit_and_rollout,
)


def test_concept_c_rev26_all_pairs_and_full_rom_sweeps_interference_free() -> None:
    rep = run_study(out_dir=None, export_meshes=False)
    assert rep["status"] == "SIM_SCREENING_ONLY"
    assert rep["belts_modeled_in_brep"] is True
    assert rep["tensioners_and_guards_modeled"] is True
    assert rep["output_joint_encoders_modeled"] is True
    assert rep["all_parts_single_solid"] is True
    assert rep["multi_body_parts"] == {}
    assert rep["solid_count"] == 93
    assert rep["all_pairs_zero_pose"]["pairs_checked"] == 4278
    assert rep["all_pairs_zero_pose"]["clashing_pair_count"] == 0
    rom_pairs = sum(v["pairs_checked"] for v in rep["articulated_rom_sweeps"].values())
    assert rom_pairs == 16145
    assert rep["all_pairs_zero_pose"]["pairs_checked"] + rom_pairs == 20423
    assert rep["interference_free_all_poses"] is True
    kin = rep["kinematics_mm"]
    assert kin["L1_mm"] == 140.0
    assert kin["L2_mm"] == 155.0
    assert kin["L_wrist_mm"] == 63.7
    assert kin["gripper_clear_stroke_mm"] >= 84.6


def test_concept_c_rev26_coupled_mujoco_3d_h3_honest_belts_and_3task_zero_weld() -> None:
    res = run_audit_and_rollout(rollout_out=None)
    assert res["status"] == "SIM_SCREENING_ONLY"
    assert res["coaxial_tendon_modeled"] is True
    assert res["free_bodies_excluded_from_com"] is True
    sa = res["static_and_safety_audit"]
    assert sa["j1_pass_with_500g"] is True
    assert sa["j2_pass_hot_65c_amb"] is True
    assert sa["j3_pass_hot_65c_amb"] is True
    assert sa["j4_pass_hot"] is True
    assert sa["swb01_rear_brake_j2_fos"] >= 2.0
    assert sa["swb01_rear_brake_j3_fos"] >= 2.0
    assert "folded_neg_elbow" in sa["multi_pose_h3_with_500g"]
    assert "folded_neg_elbow_wrist" in sa["multi_pose_h3_with_500g"]
    ba = sa["belt_tension_audit_n"]
    assert ba["all_belts_pass_steady_working_rating"] is True
    assert ba["j2_9mm_3mgt_work_fos"] >= 1.9
    assert ba["j3_base_9mm_3mgt_work_fos"] >= 2.0
    assert ba["j3_elbow_15mm_3mgt_work_fos"] >= 2.0
    assert ba["j2_9mm_3mgt_backdrive_slip_upper_n"] > ba["j2_9mm_3mgt_estop_peak_n"]
    assert ba["j3_elbow_15mm_3mgt_backdrive_slip_upper_n"] > ba["j3_elbow_15mm_3mgt_estop_peak_n"]
    assert sa["tau_j1_90deg_1s_rms_500g_nm"] < sa["tau_j1_90deg_1s_smooth_500g_nm"]
    assert ba["empirical_g2_g3_tooth_jump_bench_required"] is True
    assert "dome_thermal_screening_budget" in sa
    assert sa["dome_thermal_screening_budget"]["j1_passive_base_soak_required"] is True
    assert sa["h3_pass_all_zones_under_sls"] is True
    assert sa["h3_worst_head_3d_0p15mps_n"] <= 130.0
    assert sa["coaxial_slip_observer_selftest"]["nominal"]["trip"] is False
    assert sa["coaxial_slip_observer_selftest"]["j3_slip_3deg"]["trip"] is True
    assert sa["coaxial_slip_observer_selftest"]["j3_slip_3deg"]["fault_class"] == "j3_coax_belt_slip"
    assert sa["hardware_pl_d_sls_sto_required"] is True
    assert sa["stands_statically_unclamped_0g"] is True
    assert sa["stands_statically_unclamped_500g"] is True
    assert sa["requires_bench_clamp_for_powered_ops"] is True
    ro = res["zero_weld_3task_rollout"]
    assert ro["mjEQ_WELD_active"] == 0
    assert ro["arm_link_collisions_enabled"] is True
    assert ro["pad_floor_contact_steps"] == 0
    assert ro["pad_socket_wall_contact_steps"] == 0
    assert ro["arm_illegal_contact_steps"] == 0
    assert ro["task1_cube_stack_pass"] is True
    assert ro["task2_pin_insert_pass"] is True
    assert ro["task3_500g_lift_pass"] is True
    assert ro["peak_tau_j2_nm"] <= sa["j2_cont_hot_65c_amb_nm"]
    assert ro["peak_tau_j3_nm"] <= sa["j3_cont_hot_65c_amb_nm"]
    assert ro["peak_tau_j4_nm"] <= sa["j4_cont_hot_nm"]
    saved = json.loads((SIM_DIR / "concept_c_rev2_physics_results.json").read_text(encoding="utf-8"))
    assert saved == res


def test_concept_c_rev26_coaxial_belt_slip_residual_observer() -> None:
    # 1. Nominal coupled trajectory across wide ROM: zero false trips
    for q2_d, q3_d in ((-110.0, 115.0), (-45.0, 90.0), (0.0, -115.0), (25.0, -60.0)):
        q2 = math.radians(q2_d)
        q3 = math.radians(q3_d)
        tm2 = N_J2_TOTAL * q2
        tm3 = N_J3_TOTAL * (COAX_C * q2 + q3)
        out = evaluate_coaxial_slip_observer(tm2, tm3, q2, q3, threshold_deg=2.5)
        assert out["trip"] is False
        assert out["fault_class"] == "nominal"

    # 2. Injected 3.0 deg J2 base-belt slip (joint lags motor by 3.0 deg)
    q2, q3 = math.radians(-45.0), math.radians(90.0)
    tm2 = N_J2_TOTAL * (q2 + math.radians(3.0))
    tm3 = N_J3_TOTAL * (COAX_C * q2 + q3)
    out_j2 = evaluate_coaxial_slip_observer(tm2, tm3, q2, q3, threshold_deg=2.5)
    assert out_j2["trip"] is True
    assert out_j2["fault_class"] == "j2_base_belt_slip"
    assert abs(out_j2["r2_deg"] - 3.0) < 1e-3

    # 3. Injected 3.0 deg J3 elbow-belt slip (joint q3 lags coaxial drive by 3.0 deg)
    tm2 = N_J2_TOTAL * q2
    tm3 = N_J3_TOTAL * (COAX_C * q2 + q3 + math.radians(3.0))
    out_j3 = evaluate_coaxial_slip_observer(tm2, tm3, q2, q3, threshold_deg=2.5)
    assert out_j3["trip"] is True
    assert out_j3["fault_class"] == "j3_coax_belt_slip"
    assert abs(out_j3["r3_deg"] - 3.0) < 1e-3

    # 4. Combined J2 + J3 slip (both belts ratchet under crash impact)
    tm2 = N_J2_TOTAL * (q2 + math.radians(4.0))
    tm3 = N_J3_TOTAL * (COAX_C * q2 + q3 - math.radians(3.5))
    out_both = evaluate_coaxial_slip_observer(tm2, tm3, q2, q3, threshold_deg=2.5)
    assert out_both["trip"] is True
    assert out_both["fault_class"] == "combined_j2_j3_belt_slip"

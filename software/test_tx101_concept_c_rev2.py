#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Regression tests for TX-101 Concept C-Rev2.1 (Sculpted Circular-Saucer Coaxial-Belt Hybrid)."""
from __future__ import annotations

import json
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
from tx101_concept_c_rev2_physics_audit import run_audit_and_rollout  # noqa: E402


def test_concept_c_rev21_all_pairs_and_full_rom_sweeps_interference_free() -> None:
    rep = run_study(out_dir=None, export_meshes=False)
    assert rep["status"] == "SIM_SCREENING_ONLY"
    assert rep["belts_modeled_in_brep"] is True
    assert rep["solid_count"] >= 70
    assert rep["all_pairs_zero_pose"]["pairs_checked"] >= 2415
    assert rep["all_pairs_zero_pose"]["clashing_pair_count"] == 0
    assert rep["interference_free_all_poses"] is True
    kin = rep["kinematics_mm"]
    assert kin["L1_mm"] == 140.0
    assert kin["L2_mm"] == 155.0
    assert kin["L_wrist_mm"] == 63.7


def test_concept_c_rev21_coupled_mujoco_belts_h3_and_3task_zero_weld() -> None:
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
    assert sa["belt_tension_audit_n"]["all_belts_pass_working_and_estop"] is True
    assert sa["h3_pass_all_zones_under_sls"] is True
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

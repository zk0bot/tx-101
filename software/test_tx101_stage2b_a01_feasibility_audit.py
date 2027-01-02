#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Parity & physics tests for TX-101 Stage-2B Candidate A01 Live OCCT + MuJoCo 4.2.0 Feasibility Audit."""
from __future__ import annotations

import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
SCRIPT_PATH = REPO_ROOT / "cad" / "tx101_stage2b_a01_feasibility_audit.py"
JSON_PATH = REPO_ROOT / "docs" / "concept_c_rev211_stage2b_a01_feasibility_audit.json"
MD_PATH = REPO_ROOT / "docs" / "concept_c_rev211_stage2b_a01_feasibility_audit.md"


def test_stage2b_a01_feasibility_ssot_invariants_and_honesty_fences() -> None:
    rep = json.loads(JSON_PATH.read_text(encoding="utf-8"))
    md_txt = MD_PATH.read_text(encoding="utf-8")
    json_txt = JSON_PATH.read_text(encoding="utf-8")

    # Honesty, zero-spend, zero-pricing, zero frozen-CAD churn fences
    assert rep["schema"] == "tx101_stage2b_a01_feasibility_audit_v1"
    assert rep["status"] == "SIM_SCREENING_ONLY"
    assert rep["open_gates"] == "G2-G15 OPEN"
    assert rep["stage2_full_metal_ready"] is False
    assert rep["frozen_cad_churn_lines"] == 0
    assert rep["all_invariants_pass"] is True
    assert all(rep["invariants"].values())
    assert "$" not in json_txt and "$" not in md_txt
    assert "SIM_SCREENING_ONLY" in md_txt and "G2-G15 OPEN" in md_txt

    # Belt & ISO 13050 mountability audit + PLG52 output-shaft bore audit (P1-1 / P2-1..P2-3)
    b_base = rep["belt_and_idler_audit"]["j3_base_belt_18t_48t"]
    assert b_base["catalog_candidates"]["369-3MGT-09"]["iso13050_mountable"] is False
    assert b_base["catalog_candidates"]["369-3MGT-09"]["iso13050_short_long_cd_slack_mm"] < 0.0
    assert "-0.399" in b_base["falsified_belt"]
    assert b_base["catalog_candidates"]["372-3MGT-09"]["iso13050_mountable"] is True
    assert b_base["stays_inside_dome_lid_rim"] is True
    assert b_base["roller_blister_r_vs_dome_lid_mm"] < 129.8
    assert b_base["passes_6t_min_mesh"] is True

    plg = rep["plg52_pinion_bore_audit"]
    assert plg["raw_a01_18t_plg52_shaft_blocked"] is True
    assert plg["pinion_tooth_root_walls_mm"]["18T"]["wall_over_12mm_din6885_keyway_mm"] < 0.0
    assert plg["pinion_tooth_root_walls_mm"]["20T"]["viable_on_10mm_keyed_or_12mm_d_flat"] is True
    assert plg["pinion_tooth_root_walls_mm"]["22T"]["viable_on_unmodified_12mm_keyed_plg52"] is True
    assert plg["base_stage_upgrade_matrix"]["A01_20T_54T"]["stock_belt"] == "384-3MGT-09"
    assert plg["base_stage_upgrade_matrix"]["A01_22T_58T"]["stock_belt"] == "393-3MGT-09"

    b_el = rep["belt_and_idler_audit"]["j3_elbow_belt_28t_40t"]
    assert b_el["recommended_belt"] == "390-3MGT-15"
    assert b_el["iso13050_short_long_cd_slack_mm"] > 1.0
    assert b_el["idler_wc_travel_mm"] < b_el["rev211_s3_wc_travel_mm"]
    assert b_el["passes_6t_min_mesh"] is True

    # Live 99-solid OCCT B-Rep verification (incl. 3 base + 3 elbow ISO 13050 corners)
    cad = rep["live_occt_brep_audit"]
    assert cad["solid_count"] == 99
    assert cad["all_single_manifold"] is True
    assert cad["zero_pose_pairs_checked"] == 4851
    assert cad["zero_pose_clashes_mm3"] == {}
    assert cad["rom_9pose_pairs_checked"] == 34146
    assert cad["rom_9pose_clashes_mm3"] == {}
    assert all(v == 0.0 for v in cad["iso13050_elbow_corner_clashes_mm3"].values())
    assert all(v == 0.0 for v in cad["iso13050_base_corner_clashes_mm3"].values())
    assert cad["j3_belt_guard_actual_max_r_mm"] <= 129.8
    assert cad["j3_belt_guard_min_rim_corner_wall_mm"] >= 1.5
    assert cad["all_poses_interference_free"] is True
    assert cad["min_3d_clear_elbow_guard_to_f_shell_hi_q3_neg115_mm"] > 1.0
    assert cad["clears_stock_f_sh_x0_50p5mm_without_trim"] is True

    # Live MuJoCo 4.2.0 coupled physics, 64/64 Wegiel-30 sweep & zero-weld 3-task rollout
    ph = rep["live_mujoco_physics_audit"]
    assert ph["coaxial_coupling_c"] == 0.7
    assert abs(ph["full_reach_mm"] - 471.5) <= 0.2
    assert ph["j2_hot_utilization_pct"] < 70.0
    assert ph["j3_hot_utilization_pct"] < 70.0
    assert ph["belt_working_fos"]["min_belt_fos"] >= 1.75
    assert ph["h3_pass_all_zones"] is True
    assert ph["wegiel30_64sq_sweep"]["grasp_pass_count"] == 64
    assert ph["wegiel30_64sq_sweep"]["transit_pass_count"] == 64
    assert ph["wegiel30_64sq_sweep"]["all_64_grasp_and_transit_pass"] is True
    assert ph["wegiel30_a8_reach_check"]["reachable_inside_joint_limits"] is True
    assert ph["wegiel30_a8_reach_check"]["ik_err_mm"] < 0.5
    rw = ph["zero_weld_3task_rollout"]
    assert rw["mjEQ_WELD_active"] == 0
    assert rw["arm_illegal_contact_steps"] == 0
    assert rw["all_3_tasks_pass"] is True

    # Complete 99/99 part churn accounting
    ch = rep["part_churn_99_inventory"]
    assert ch["total_solids"] == 99
    assert ch["a01_unchanged_count"] + ch["a01_modified_or_repositioned_count"] == 99
    assert ch["a01_unchanged_count"] == 75
    assert len(ch["turret_modified_4_of_37"]) == 4
    assert len(ch["upper_modified_10_of_14"]) == 10
    assert len(ch["fore_modified_or_repositioned_10_of_12"]) == 10


def test_stage2b_a01_feasibility_cli_check_parity() -> None:
    if importlib.util.find_spec("build123d") is None:
        pytest.skip("build123d not installed in minimal test environment")
    proc = subprocess.run(
        [sys.executable, str(SCRIPT_PATH), "--check"],
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, f"--check failed:\nSTDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
    assert "match generator bit-for-bit" in proc.stdout

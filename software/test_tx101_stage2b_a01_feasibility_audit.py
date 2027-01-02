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

    # Belt & ISO 13050 mountability audit
    b_base = rep["belt_and_idler_audit"]["j3_base_belt_18t_48t"]
    assert b_base["catalog_candidates"]["369-3MGT-09"]["iso13050_mountable"] is False
    assert b_base["catalog_candidates"]["369-3MGT-09"]["iso13050_short_long_cd_slack_mm"] < 0.0
    assert b_base["catalog_candidates"]["372-3MGT-09"]["iso13050_mountable"] is True
    assert b_base["stays_inside_dome_lid_rim"] is True
    assert b_base["guard_outer_r_vs_dome_lid_mm"] < 129.8
    assert b_base["passes_6t_min_mesh"] is True

    b_el = rep["belt_and_idler_audit"]["j3_elbow_belt_28t_40t"]
    assert b_el["recommended_belt"] == "390-3MGT-15"
    assert b_el["iso13050_short_long_cd_slack_mm"] > 1.0
    assert b_el["idler_wc_travel_mm"] < b_el["rev211_s3_wc_travel_mm"]
    assert b_el["passes_6t_min_mesh"] is True

    # Live 99-solid OCCT B-Rep verification
    cad = rep["live_occt_brep_audit"]
    assert cad["solid_count"] == 99
    assert cad["all_single_manifold"] is True
    assert cad["zero_pose_pairs_checked"] == 4851
    assert cad["zero_pose_clashes_mm3"] == {}
    assert cad["rom_9pose_pairs_checked"] == 34146
    assert cad["rom_9pose_clashes_mm3"] == {}
    assert cad["all_poses_interference_free"] is True
    assert cad["min_3d_clear_elbow_guard_to_f_shell_hi_q3_neg115_mm"] > 1.0
    assert cad["clears_stock_f_sh_x0_50p5mm_without_trim"] is True

    # Live MuJoCo 4.2.0 coupled physics & zero-weld 3-task rollout
    ph = rep["live_mujoco_physics_audit"]
    assert ph["coaxial_coupling_c"] == 0.7
    assert abs(ph["full_reach_mm"] - 471.5) <= 0.2
    assert ph["j2_hot_utilization_pct"] < 70.0
    assert ph["j3_hot_utilization_pct"] < 70.0
    assert ph["belt_working_fos"]["min_belt_fos"] >= 1.75
    assert ph["h3_pass_all_zones"] is True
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

#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Parity & live OCCT/MuJoCo verification tests for Stage-2B PLG52-compliant A01-20T & A01-22T upgrades."""
from __future__ import annotations

import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
SCRIPT_PATH = REPO_ROOT / "cad" / "tx101_stage2b_a01_plg52_variants_verify.py"
JSON_PATH = REPO_ROOT / "docs" / "concept_c_rev211_stage2b_a01_plg52_variants.json"
MD_PATH = REPO_ROOT / "docs" / "concept_c_rev211_stage2b_a01_plg52_variants.md"


def test_stage2b_a01_plg52_variants_ssot_invariants_and_fences() -> None:
    rep = json.loads(JSON_PATH.read_text(encoding="utf-8"))
    json_txt = JSON_PATH.read_text(encoding="utf-8")
    md_txt = MD_PATH.read_text(encoding="utf-8")

    assert rep["schema"] == "tx101_stage2b_a01_plg52_variants_v1"
    assert rep["status"] == "SIM_SCREENING_ONLY"
    assert rep["open_gates"] == "G2-G15 OPEN"
    assert rep["stage2_full_metal_ready"] is False
    assert rep["frozen_cad_churn_lines"] == 0
    assert rep["all_invariants_pass"] is True
    assert all(rep["invariants"].values())
    assert "$" not in json_txt and "$" not in md_txt
    assert "SIM_SCREENING_ONLY" in md_txt and "G2-G15 OPEN" in md_txt

    for key, exp_belt, exp_unchanged in (("A01_20T", "384-3MGT-09", 76), ("A01_22T", "393-3MGT-09", 75)):
        v = rep["variants"][key]
        assert v["stock_base_belt"] == exp_belt
        assert v["stock_elbow_belt"] == "390-3MGT-15"
        assert v["base_belt_and_idler"]["iso13050_short_long_cd_slack_mm"] > 1.5
        assert v["base_belt_and_idler"]["passes_6t_min_mesh"] is True

        cad = v["live_occt_brep"]
        assert cad["solid_count"] == 99
        assert cad["all_single_manifold"] is True
        assert cad["unchanged_solids_vs_rev211"] == exp_unchanged
        assert cad["j3_belt_guard_actual_max_r_mm"] <= 129.8
        assert cad["j3_belt_guard_min_rim_corner_wall_mm"] >= 1.5
        assert cad["dome_lid_slot_belt_n_exposed_mm3"] == 0.0
        assert cad["zero_pose_pairs_checked"] == 4851
        assert cad["zero_pose_clashes_mm3"] == {}
        assert cad["rom_9pose_pairs_checked"] == 34146
        assert cad["rom_9pose_clashes_mm3"] == {}
        assert all(val == 0.0 for val in cad["iso13050_base_corner_clashes_mm3"].values())
        assert cad["min_3d_clear_elbow_guard_to_f_shell_hi_q3_neg115_mm"] > 2.0
        assert cad["all_poses_interference_free"] is True

        ph = v["live_mujoco_physics"]
        assert ph["coaxial_coupling_c"] == 0.7
        assert abs(ph["full_reach_mm"] - 471.5) <= 0.2
        assert ph["j2_hot_utilization_pct"] < 70.0
        assert ph["j3_hot_utilization_pct"] <= 70.5
        assert ph["belt_working_fos"]["min_belt_fos"] >= 1.75
        assert ph["h3_pass_all_zones"] is True
        assert ph["wegiel30_64sq_sweep"]["all_64_grasp_and_transit_pass"] is True
        assert ph["zero_weld_3task_rollout"]["mjEQ_WELD_active"] == 0
        assert ph["zero_weld_3task_rollout"]["arm_illegal_contact_steps"] == 0
        assert ph["zero_weld_3task_rollout"]["all_3_tasks_pass"] is True


def test_stage2b_a01_plg52_variants_cli_check_parity() -> None:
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

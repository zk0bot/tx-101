#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Tests for Sprint 21 full 6-piece Wegiel Royal 30 parity & tx101_rev33f@1.1.0 bundle spec."""
from __future__ import annotations

import json
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
SSOT_PATH = REPO_ROOT / "cad" / "tx101_rev33f_ssot.json"
BUNDLE_SPEC_PATH = REPO_ROOT / "cad" / "tx101_rev33f_asset_bundle_spec.json"
FULL_SET_RESULTS_PATH = REPO_ROOT / "simulation" / "wegiel30_full_set_parity_results.json"


def test_wegiel30_full_set_results_zero_weld_and_speed() -> None:
    data = json.loads(FULL_SET_RESULTS_PATH.read_text(encoding="utf-8"))
    assert data["status"] == "SIM_SCREENING_ONLY"
    assert data["mjEQ_WELD_active"] == 0
    assert data["total_tasks"] == 8
    assert data["passed_tasks"] == 8
    assert set(data["piece_classes_covered"]) == {
        "pawn",
        "rook",
        "knight",
        "bishop",
        "queen",
        "king",
    }
    assert data["max_branch_a_i_motor_a"] < 2.0
    assert data["mean_cycle_time_s"] < 5.0

    by_id = {t["task_id"]: t for t in data["tasks"]}
    assert by_id["king_fallen_lengthwise_tr8x8"]["jaw_open_mm"] > 65.0
    assert by_id["king_fallen_lengthwise_tr8x8"]["shim_required"] is False
    for t in data["tasks"]:
        assert t["pass"] is True
        assert t["weld_count"] == 0
        assert t["shim_required"] is False
        assert t["branch_a_i_motor_a"] < 2.0


def test_rev33f_asset_bundle_spec_matches_ssot() -> None:
    ssot = json.loads(SSOT_PATH.read_text(encoding="utf-8"))
    spec = json.loads(BUNDLE_SPEC_PATH.read_text(encoding="utf-8"))
    assert spec["bundle_id"] == "tx101_rev33f@1.1.0"
    assert spec["supersedes"] == "tx101_rc2@1.0.0"
    assert spec["tier"] == "T1_ESTIMATE"
    assert spec["status"] == "SIM_SCREENING_ONLY"
    assert spec["verdict"] == "HOLD_PRE_PO"
    assert spec["gripper"]["chess_tip_shim_required"] is False
    assert spec["gripper"]["aperture_range_mm"] == ssot["gripper_j6_ls"]["aperture_range_mm"]
    assert spec["gripper"]["pinch_force_per_jaw_n"] == ssot["gripper_j6_ls"]["pinch_force_per_jaw_n"]
    assert spec["gripper"]["pad_mu"] == ssot["gripper_j6_ls"]["pad_mu"]
    assert spec["gripper"]["pad_condim"] == ssot["gripper_j6_ls"]["pad_condim"]
    for k, v in spec["kinematics_mm"].items():
        assert v == ssot["kinematics_mm"][k], f"kinematics mismatch on {k}"
    for k, v in spec["torque_limits_nm"].items():
        assert v == ssot["torque_limits_nm"][k], f"torque mismatch on {k}"
    assert "EXPERIMENTAL_RESEARCH_ONLY_PENDING_FTO_COUNSEL" in spec["sensing_profile"]["experimental_lab_only"]
    assert "Wegiel Royal 30" in spec["sim_parity_notes"]["panel_172_ruling"]
    assert "SCREENING_TOOL_ONLY" in spec["sim_parity_notes"]["panel_172_ruling"]
    assert "Arasan" in spec["sim_parity_notes"]["chess_engine_license"]

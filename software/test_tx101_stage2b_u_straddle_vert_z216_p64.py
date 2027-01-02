#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Tests for Stage-2B Perfection v3 U_STRADDLE_VERT_Z216_P64 live 3D OCCT + MuJoCo 4.2.0 proof."""
from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
SCRIPT = REPO_ROOT / "cad" / "tx101_stage2b_u_straddle_vert_z216_p64_cad.py"
OUT_JSON = REPO_ROOT / "docs" / "concept_c_rev211_stage2b_u_straddle_vert_z216_p64.json"
OUT_MD = REPO_ROOT / "docs" / "concept_c_rev211_stage2b_u_straddle_vert_z216_p64.md"


def test_u_straddle_vert_z216_p64_invariants_and_fences() -> None:
    rep = json.loads(OUT_JSON.read_text(encoding="utf-8"))
    md = OUT_MD.read_text(encoding="utf-8")

    assert rep["schema"] == "tx101_stage2b_u_straddle_vert_z216_p64_v1"
    assert rep["status"] == "SIM_SCREENING_ONLY"
    assert rep["open_gates"] == "G2-G15 OPEN"
    assert rep["stage2_full_metal_ready"] is False
    assert rep["frozen_cad_modified"] is False
    assert rep["zero_fabricated_pricing_or_quotes"] is True
    assert rep["all_invariants_pass"] is True
    assert all(rep["invariants"].values())

    o = rep["live_occt_brep"]
    assert o["all_single_manifold"] is True
    assert o["zero_pose_clashes_mm3"] == {}
    assert o["rom_9pose_clashes_mm3"] == {}
    assert o["iso13050_9corner_clashes_mm3"] == {}
    assert len(o["allied_brake_dual_axis_envelope_sweep"]) == 6
    assert all(v["passes_dual_axis_zero_clash"] for v in o["allied_brake_dual_axis_envelope_sweep"].values())
    assert o["wall_left_clashes_mm3"] == {}
    assert o["wall_left_clearances_mm"]["d_nose_to_wall_left_mm"] >= 1.25
    assert o["wall_left_clearances_mm"]["over_wall_bridge_above_wall_left_mm"] >= 15.9
    assert o["ep411_prop_clearance_mm"] >= 3.25
    assert o["track_b1_closed_pair_y_mm"] <= 7.11
    assert o["track_b1_8mm_clip_slot_margin_per_side_mm"] >= 0.44
    assert o["b1_concavev_g0_pad_gap_mm"] >= 0.35
    assert o["b1_concavev_g0_self_inter_mm3"] == 0.0
    assert rep["kinematics_mm"]["sled_plate_mm"] == [258.0, 380.0, 6.35]
    assert 4.88 <= rep["kinematics_mm"]["sled_plate_mass_kg"] <= 4.90

    t = rep["live_occt_true_2d_anti_tip_zero_ballast"]
    assert t["all_3_axes_ge_50mm_zero_ballast"] is True

    p = rep["live_mujoco_physics"]
    assert "swb01_j2_hold_nm" not in p
    assert p["h3_pass_all_zones"] is True
    assert p["wegiel30_u_straddle_x_front_39p5mm"]["all_64_grasp_and_transit_pass"] is True
    assert p["zero_weld_3task_rollout"]["all_3_tasks_pass"] is True
    assert p["zero_weld_3task_rollout"]["mjEQ_WELD_active"] == 0
    assert "SIM_SCREENING_ONLY" in md and "G2–G15 OPEN" in md
    assert "$" not in OUT_JSON.read_text(encoding="utf-8")


def test_u_straddle_vert_z216_p64_bit_exact_reproducibility() -> None:
    proc = subprocess.run([sys.executable, str(SCRIPT), "--check"], capture_output=True, text=True, check=False)
    assert proc.returncode == 0, f"--check failed:\nSTDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"

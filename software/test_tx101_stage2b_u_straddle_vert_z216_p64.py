#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Tests for Stage-2B Perfection v3 U_STRADDLE_VERT_Z216_P64 + B1-ConcaveV live 3D OCCT + MuJoCo 4.2.0 proof."""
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

    assert rep["schema"] == "tx101_stage2b_u_straddle_vert_z216_p64_v3"
    assert rep["status"] == "SIM_SCREENING_ONLY"
    assert rep["open_gates"] == "G2-G15 OPEN"
    assert rep["stage2_full_metal_ready"] is False
    assert rep["frozen_cad_modified"] is False
    assert rep["zero_fabricated_pricing_or_quotes"] is True
    assert rep["all_invariants_pass"] is True
    assert len(rep["invariants"]) == 10
    assert all(rep["invariants"].values())

    k = rep["kinematics_mm"]
    assert k["sled_plate_xy_thk_mm"] == [258.0, 380.0, 6.35]
    assert k["sled_x_range_mm"] == [-360.0, -102.0]
    assert k["sled_y_range_mm"] == [-190.0, 190.0]
    assert 4.88 <= k["sled_plate_mass_kg"] <= 4.90
    assert k["pad_offset_x_mm"] == 119.5
    assert abs(k["motor_j2_arc_radius_mm"] - k["motor_j3_arc_radius_mm"]) < 1e-3

    o = rep["live_occt_brep"]
    assert o["all_single_manifold"] is True
    assert o["non_single_manifold_parts"] == []
    assert o["zero_pose_clashes_mm3"] == {}
    assert o["wrist_closed_g0_clashes_mm3"] == {}
    assert o["wrist_open_g22_44mm_clashes_mm3"] == {}
    assert o["load_path_connectivity"]["connected_components_count"] == 1
    assert o["load_path_connectivity"]["all_parts_connected_and_torque_continuous"] is True
    assert o["load_path_connectivity"]["kinematic_torque_path_failures"] == {}
    assert o["rom_9pose_clashes_mm3"] == {}
    assert o["iso13050_9corner_clashes_mm3"] == {}
    assert len(o["allied_brake_dual_axis_envelope_sweep"]) == 8
    assert o["allied_brake_dual_axis_envelope_sweep"]["miki_bxw_02_10l_plus5mm"]["brake_od_mm"] == 47.0
    assert o["allied_brake_dual_axis_envelope_sweep"]["miki_bxw_03_10_plus5mm"]["brake_od_mm"] == 56.0
    assert all(v["passes_dual_axis_zero_clash"] for v in o["allied_brake_dual_axis_envelope_sweep"].values())
    assert o["wall_left_clashes_mm3"] == {}
    assert o["wall_eye_spec_clashes_mm3"] == {}
    assert o["wall_clearances_mm"]["d_nose_to_wall_left_mm"] >= 1.25
    assert o["wall_clearances_mm"]["rear_sled_to_eye_spec_wall_mm"] >= 3.15
    assert o["wall_clearances_mm"]["over_wall_bridge_above_walls_mm"] >= 15.9
    assert o["wall_clearances_mm"]["j1_363_belt_above_both_walls_mm"] >= 2.4
    assert o["ep411_clearance_audit_mm"]["ep411_stationary_z_lt_76_clear_mm"] >= 3.25
    assert "q1_180deg" in o["ep411_clearance_audit_mm"]["rotating_turret_max_x_below_z120_by_q1_mm"]
    assert o["track_b1_closed_pair_y_mm"] <= 7.11
    assert o["track_b1_8mm_clip_slot_margin_per_side_mm"] >= 0.44
    assert o["b1_concavev_g0_pad_gap_mm"] >= 0.35
    assert o["b1_concavev_g0_self_inter_mm3"] == 0.0
    assert o["b1_concavev_groove_depth_mm"] >= 0.30

    assert rep["over_wall_bridge_beam_check"]["passes_fos_5x_with_kt"] is True
    assert rep["j1_363_belt_drive_check"]["passes_fos_2x"] is True
    assert rep["mass_reconciliation_vs_lane_d_15p328kg"]["j4_full_hw_under_85pct_cap"] is True

    t = rep["live_occt_exact_360deg_convex_hull_anti_tip_zero_ballast"]
    assert t["passes_ge_50mm_all_360deg_zero_ballast"] is True
    assert t["governing_360deg_min_margin_mm"] >= 50.0

    ab = rep["allied_holding_brakes_fos"]
    assert ab["ogura_mcnb_5g_jp_nj"]["requires_mandatory_active_decel"] is True
    assert ab["miki_bxw_02_10l_jp_mn"]["estop_slam_tip_fos_fwd_500g"] >= 1.0

    p = rep["live_mujoco_physics"]
    assert "swb01_j2_hold_nm" not in p
    assert "dome_heat_i2r_screening_w" not in p
    assert abs(p["full_reach_mm"] - 414.5) <= 0.5
    assert p["h3_pass_all_zones"] is True
    assert p["wegiel30_u_straddle_true_119p5mm_pad"]["recommended_standoff_x60mm"]["all_64_grasp_and_transit_pass"] is True
    assert p["shared_kinematics_3task_zero_weld_smoke"]["all_3_tasks_pass"] is True
    assert p["shared_kinematics_3task_zero_weld_smoke"]["mjEQ_WELD_active"] == 0
    assert p["turret_open_bay_thermal_screening_w"]["with_keb_08_0b_24v_full_12p0w_total_w"] > (
        p["turret_open_bay_thermal_screening_w"]["with_keb_08_0b_12v_pwm_3p0w_total_w"] + 8.0
    )

    assert "SIM_SCREENING_ONLY" in md and "G2–G15 OPEN" in md and "Idler Wrap" in md
    assert "$" not in OUT_JSON.read_text(encoding="utf-8")


def test_u_straddle_vert_z216_p64_bit_exact_reproducibility() -> None:
    proc = subprocess.run([sys.executable, str(SCRIPT), "--check"], capture_output=True, text=True, check=False)
    assert proc.returncode == 0, f"--check failed:\nSTDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"

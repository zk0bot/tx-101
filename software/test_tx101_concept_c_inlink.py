#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Falsification regression tests for TX-101 Concept C v1 (Inline-Link Ferrite Study).

Locks in the blind 3-seat expert panel FAIL (0/3) proof so future revisions
never silently claim inline US ferrite gearmotors fit inside locked L1=140 /
L2=155 mm links with zero interference, positive unloaded balance, or adequate
J2 continuous torque margin.
"""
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

from tx101_concept_c_inlink_study import run_study  # noqa: E402
from tx101_concept_c_physics_audit import run_audit_and_rollout  # noqa: E402


def test_concept_c_v1_brep_exposes_inline_packaging_clashes() -> None:
    rep = run_study(out_dir=None, export_meshes=False)
    assert rep["status"] == "ARCHITECTURAL_SCREENING_FAILED"
    assert rep["brep_pair_count"] >= 43
    assert rep["interference_free"] is False
    assert rep["clashing_pair_count"] == 12
    # Confirm key cross-frame & spine-vs-shell clashes caught by Seats 1-3 remain visible
    chk = rep["brep_interference_mm3"]
    assert chk["slew_bearing_vs_base_shell_mm3"] > 1000.0
    assert chk["pedestal_vs_j2_gb_mm3"] > 500.0
    assert chk["pedestal_vs_u_shell_lo_mm3"] > 1000.0
    assert chk["j2_motor_vs_j3_crown_mm3"] > 100.0
    assert chk["u_spine_pos_vs_u_shell_hi_mm3"] > 500.0
    kin = rep["kinematics_mm"]
    assert kin["L1_mm"] == 140.0
    assert kin["L2_mm"] == 155.0
    assert kin["L_wrist_mm"] == 63.7


def test_concept_c_v1_mujoco_exposes_j2_overload_and_unloaded_tipover() -> None:
    res = run_audit_and_rollout(rollout_out=None)
    assert res["status"] == "ARCHITECTURAL_SCREENING_FAILED"
    assert res["free_bodies_excluded_from_com"] is True
    sa = res["static_and_safety_audit"]
    assert sa["j2_pass"] is False  # 6.617 N*m > 5.90 N*m @ 74.5% realistic efficiency
    assert sa["tips_over_unloaded_0g"] is True  # -54.23 mm completely unloaded
    assert sa["h3_pass_at_1p0mps_500g"] is False  # 282.4 N > 280.0 N
    ro = res["zero_weld_action_rollout"]
    assert ro["mjEQ_WELD_active"] == 0
    saved = json.loads((SIM_DIR / "concept_c_physics_results.json").read_text(encoding="utf-8"))
    assert saved == res

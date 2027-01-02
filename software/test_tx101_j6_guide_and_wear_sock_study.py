#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Regression & full CAD/physics-anchor parity tests for Stage-2B J6 guide fallback & wear-sock study."""
from __future__ import annotations

import json
import math
import subprocess
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
SOFT_DIR = REPO_ROOT / "software"
DOCS_DIR = REPO_ROOT / "docs"
SIM_DIR = REPO_ROOT / "simulation"

if str(SOFT_DIR) not in sys.path:
    sys.path.insert(0, str(SOFT_DIR))

import tx101_j6_guide_and_wear_sock_study as J6S  # noqa: E402


def test_j6_guide_mechanics_shaft_mapping_and_validation() -> None:
    daf = J6S.compute_guide_mechanics(mu=0.08, l_arm_mm=50.0)
    dry = J6S.compute_guide_mechanics(mu=0.15, l_arm_mm=50.0)
    worn = J6S.compute_guide_mechanics(mu=0.25, l_arm_mm=50.0)
    rail = J6S.compute_guide_mechanics(mu=0.004, l_arm_mm=50.0, l_bearing_mm=21.8, seal_preload_drag_n=0.50, is_rolling_guide=True)
    assert rail["f_friction_drag_n"] < daf["f_friction_drag_n"] < dry["f_friction_drag_n"] < worn["f_friction_drag_n"]
    # Exact 16:14 shaft torque mapping check
    assert math.isclose(daf["tau_16t_input_ideal_nm"], daf["tau_14t_pinion_nm"] * (16.0 / 14.0), abs_tol=2e-4)
    assert math.isclose(daf["tau_16t_input_eta88_nm"], daf["tau_16t_input_ideal_nm"] / 0.88, abs_tol=2e-4)
    assert dry["backdrive_jam_mu"] == round(49.0 / 100.0, 3)
    assert rail["backdrive_jam_mu"] is None

    with pytest.raises(ValueError):
        J6S.compute_guide_mechanics(mu=-0.1, l_arm_mm=50.0)
    with pytest.raises(ValueError):
        J6S.compute_guide_mechanics(mu=0.15, l_arm_mm=0.0)


def test_j6_guide_and_wear_sock_ssot_parity_and_check_cli() -> None:
    phys = json.loads((SIM_DIR / "concept_c_rev211_physics_results.json").read_text(encoding="utf-8"))
    preg6 = json.loads((DOCS_DIR / "concept_c_rev211_pre_g6_cad_verification.json").read_text(encoding="utf-8"))
    sa = phys["static_and_safety_audit"]

    # Physics JSON anchor checks
    assert math.isclose(J6S.L_FULL_REACH_M * 1000.0, sa["full_reach_mm"], abs_tol=1e-6)
    assert math.isclose(J6S.J2_BASE_500G_NM, sa["worst_case_j2_coupled_drive_500g_nm"], abs_tol=1e-6)
    assert math.isclose(J6S.J3_BASE_500G_NM, sa["worst_case_j3_drive_500g_nm"], abs_tol=1e-6)
    assert math.isclose(J6S.J4_BASE_500G_NM, sa["worst_case_j4_500g_nm"], abs_tol=1e-6)
    assert math.isclose(J6S.J2_HOT_CAP_NM, sa["j2_cont_hot_65c_amb_nm"], abs_tol=1e-6)
    assert math.isclose(J6S.J3_HOT_CAP_NM, sa["j3_cont_hot_65c_amb_nm"], abs_tol=1e-6)
    assert math.isclose(J6S.J4_HOT_CAP_NM, sa["j4_cont_hot_nm"], abs_tol=1e-6)
    assert math.isclose(J6S.F_PINCH_MAX_N, sa["j5_j6_actuator_and_pinch_audit"]["j6_max_pinch_force_per_jaw_n"], abs_tol=1e-6)
    assert math.isclose(J6S.PAD_AREA_CM2, sa["j5_j6_actuator_and_pinch_audit"]["j6_pad_contact_area_cm2"], abs_tol=1e-6)
    # Cross-check S4B-2 0.16 N*m input-shaft cap against pre_g6_cad_verification.json
    assert "0.16" in json.dumps(preg6["revisions"])
    # Cross-check frozen CAD palm/blade/stroke anchors directly against dome_study.py source
    cad_src = (REPO_ROOT / "cad" / "tx101_concept_c_rev2_dome_study.py").read_text(encoding="utf-8")
    assert "Box(10.55, 90.0, 32.0)" in cad_src
    assert "rack_len = 49.0" in cad_src
    assert "Box(40.0, 2.35, 13.0)" in cad_src

    res = J6S.run_study()
    assert res["status"] == "SIM_SCREENING_ONLY"
    assert res["open_gates"] == "G2-G15 OPEN"
    assert res["stage2_full_metal_ready"] is False
    assert res["frozen_cad_modified"] is False
    assert res["zero_fabricated_pricing_or_quotes"] is True
    assert "BENCH_TBD" in res["empirical_gate_status"]
    assert res["all_invariants_pass"] is True
    assert all(res["invariants"].values())

    chk = subprocess.run(
        [sys.executable, str(SOFT_DIR / "tx101_j6_guide_and_wear_sock_study.py"), "--check"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert chk.returncode == 0, f"--check failed:\n{chk.stdout}\n{chk.stderr}"
    saved = json.loads((DOCS_DIR / "concept_c_rev211_j6_guide_and_wear_sock_study.json").read_text(encoding="utf-8"))
    assert saved == res
    # Confirm zero currency symbols in BOTH JSON and MD (zero fabricated quotes/pricing)
    md_txt = (DOCS_DIR / "concept_c_rev211_j6_guide_and_wear_sock_study.md").read_text(encoding="utf-8")
    json_txt = (DOCS_DIR / "concept_c_rev211_j6_guide_and_wear_sock_study.json").read_text(encoding="utf-8")
    assert "$" not in md_txt and "$" not in json_txt

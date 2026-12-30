#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Guard tests for TX-101 Rev 3.3f sim-to-real variance sweep & arm profile schema."""
from __future__ import annotations

import json
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
SIM_DIR = REPO_ROOT / "simulation"
RESULTS_PATH = SIM_DIR / "variance_robustness_results.json"

if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

import tx101_variance_robustness_sweep as vrs


def test_variance_results_artifact_integrity() -> None:
    assert RESULTS_PATH.exists(), "Run simulation/tx101_variance_robustness_sweep.py first"
    data = json.loads(RESULTS_PATH.read_text(encoding="utf-8"))
    assert data["revision"] == "Rev 3.3f"
    assert data["status"] == "SIM_SCREENING_ONLY"
    assert data["weld_violations"] == 0
    assert data["nominal_all_pass"] is True

    regimes = data["regimes"]
    a_pass = sum(v["passed"] for v in regimes["A_uncalibrated"].values())
    b_pass = sum(v["passed"] for v in regimes["B_calibrated_profile"].values())
    a_tot = sum(v["total"] for v in regimes["A_uncalibrated"].values())
    b_tot = sum(v["total"] for v in regimes["B_calibrated_profile"].values())
    assert a_tot == b_tot > 0
    # Calibrated per-arm profile must strictly beat uncalibrated systematic bias (Addendum 12)
    assert b_pass > a_pass
    assert regimes["B_calibrated_profile"]["chess_crowded_rank_pick_place"]["pass_rate"] == 1.0


def test_arm_profile_schema_completeness() -> None:
    prof = vrs.ARM_PROFILE_SCHEMA_V1
    assert prof["schema_version"] == "tx101_arm_profile_v1"
    assert len(prof["joint_names"]) == 6
    sys_cal = prof["systematic_calibrated"]
    for key in (
        "encoder_offset_rad",
        "backlash_deg",
        "jaw_asymmetry_mm",
        "jaw_play_mm",
        "camera_extrinsic_rpy_xyz",
        "control_latency_ms",
    ):
        assert key in sys_cal
    assert len(sys_cal["encoder_offset_rad"]) == 6
    assert len(sys_cal["backlash_deg"]) == 6
    assert "navigator_absorb_bands" in prof
    assert prof["navigator_absorb_bands"]["fragile_egg_soft_close"]["max_jaw_force_n"] <= 6.0


def test_live_nominal_tasks_zero_weld() -> None:
    assert vrs.run_egg()["pass"] is True
    assert vrs.run_driver()["pass"] is True
    assert vrs.run_chess()["pass"] is True

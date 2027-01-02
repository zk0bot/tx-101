#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Regression tests for Stage-2B zero-weld tactile miss-recovery & multi-turn bolt driving."""
from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
SIM_DIR = REPO_ROOT / "simulation"
DOCS_DIR = REPO_ROOT / "docs"

if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

import tx101_stage2b_tactile_recovery_tasks as T2B  # noqa: E402


def test_stage2b_tactile_recovery_and_bolt_driving_zero_weld_parity() -> None:
    res = T2B.run_all()
    assert res["status"] == "SIM_SCREENING_ONLY"
    assert res["open_gates"] == "G2-G15 OPEN"
    assert res["stage2_full_metal_ready"] is False
    assert res["frozen_cad_modified"] is False
    assert res["coaxial_tendon_modeled"] is True
    assert res["passed"] == 2 and res["total"] == 2
    assert res["all_zero_weld"] is True
    assert res["all_zero_saucer_hits"] is True
    assert res["all_within_hot_65c_caps"] is True

    t9, t10 = res["tasks"]
    assert t9["attempt1_miss_detected"] is True
    assert t9["attempt2_tactile_confirmed"] is True
    assert t9["final_xy_err_mm"] <= 6.0
    assert t10["all_3_cycles_tactile_confirmed"] is True
    assert t10["cumulative_rotation_deg"] >= 300.0
    assert t10["cumulative_thread_advance_mm"] >= 1.65

    chk = subprocess.run(
        [sys.executable, str(SIM_DIR / "tx101_stage2b_tactile_recovery_tasks.py"), "--check"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert chk.returncode == 0, f"--check failed:\n{chk.stdout}\n{chk.stderr}"
    saved = json.loads((SIM_DIR / "concept_c_rev211_stage2b_tactile_recovery_results.json").read_text(encoding="utf-8"))
    assert saved == res

# SPDX-License-Identifier: Apache-2.0
"""Pytest verification for TX-101 Rev 3.3f 7-task challenging physics-true suite."""
from __future__ import annotations

import sys
from pathlib import Path

import pytest

SIM_DIR = Path(__file__).resolve().parent.parent / "simulation"
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

mujoco = pytest.importorskip("mujoco")
import tx101_challenging_tasks as CT  # noqa: E402


def test_challenging_tasks_zero_weld_suite():
    rep = CT.run_all()
    assert rep["all_zero_weld"] is True
    assert rep["status"] == "SIM_SCREENING_ONLY"
    assert rep["total"] == 7
    failures = [r for r in rep["results"] if not r["pass"]]
    assert not failures, f"Challenging task failures: {failures}"


def test_singularity_500g_margin_and_slip_free():
    r = CT.task_4_singularity_500g_hold()
    assert r["pass"] is True
    assert r["reach_mm"] >= 475.0
    assert r["fos_j2"] >= 4.0
    assert r["min_sigma"] < 0.25
    assert r["belt_slip_deg"] == 0.0

#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Regression tests for TX-101 Rev 2 tucked low-staggered turret CAD & MuJoCo inertia audit."""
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

from tx101_tucked_turret_study import compute_width_metrics, run_study  # noqa: E402
from tx101_tucked_turret_inertia_audit import run_audit  # noqa: E402


def test_tucked_turret_rev2_metrics_and_clearances() -> None:
    m = compute_width_metrics()
    assert m["width_reduction_pct"] > 45.0
    assert m["tucked_total_width_mm"] <= 220.0
    assert m["m2_m3_horizontal_gap_mm"] >= 12.0
    assert m["vertical_plume_stacking"] is False
    assert m["m2_skirt_clearance_mm"] >= 4.0
    assert m["rear_lead_relief_per_side_mm"] >= 10.0
    assert m["p24_radial_wall_mm"] >= 3.5
    assert m["m2_belt"]["teeth_in_mesh_24t"] >= 6.0
    assert m["m3_belt"]["teeth_in_mesh_24t"] >= 6.0
    assert m["m2_belt"]["takeup_slack_mm"] > 0.0
    assert m["m3_belt"]["takeup_slack_mm"] > 0.0


def test_tucked_turret_rev2_zero_brep_interference() -> None:
    res = run_study(out_dir=None, export_meshes=False)
    assert res["interference_free"] is True, res["brep_interference_mm3"]
    assert res["j2_sweep_hits"] == []
    assert res["forearm_sweep_hits"] == []
    assert len(res["brep_interference_mm3"]) >= 34
    for k, v in res["brep_interference_mm3"].items():
        assert v < 1e-3, f"{k} = {v} mm^3"


def test_tucked_turret_rev2_inertia_and_antitip_audit() -> None:
    res = run_audit()
    assert res["free_bodies_excluded_from_com"] is True
    cs = res["comparison_summary"]
    assert cs["j2_grav_delta_nm"] == 0.0
    assert cs["j3_grav_delta_nm"] == 0.0
    assert cs["m11_delta_pct"] < -8.0
    assert cs["turret_izz_delta_pct"] < -40.0
    assert cs["tip_margin_gain_mm"] > 25.0
    assert cs["h3_force_delta_n"] < 0.0
    saved = json.loads((SIM_DIR / "tucked_turret_inertia_results.json").read_text(encoding="utf-8"))
    assert saved == res

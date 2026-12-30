#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Tests for Sprint 23 MuJoCo 4.2.0 G3 motor turret-mass impact audit."""
from __future__ import annotations

import json
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
RESULTS_PATH = REPO_ROOT / "simulation" / "g3_turret_mass_sweep_results.json"


def test_g3_turret_mass_invariance_and_monotonicity() -> None:
    data = json.loads(RESULTS_PATH.read_text(encoding="utf-8"))
    assert data["status"] == "SIM_SCREENING_ONLY"
    assert data["j2_grav_spread_nm"] == 0.0
    assert data["j3_grav_spread_nm"] == 0.0

    cfgs = data["configs"]
    assert len(cfgs) == 4
    m11_vals = [c["m11_j1_inertia_kgm2"] for c in cfgs]
    assert m11_vals == sorted(m11_vals) and m11_vals[-1] > m11_vals[0]

    by_id = {c["id"]: c for c in cfgs}
    # Anaheim BDPG-60-110-R15 (1.52 kg ea) stays well under J1 continuous torque
    # and improves unclamped base COM_x relative to lighter baseline!
    anaheim = by_id["anaheim_bdpg60_r15"]
    baseline = by_id["baseline_xml"]
    assert anaheim["j1_within_cont_4p72"] is True
    assert anaheim["system_com_x_mm"] < baseline["system_com_x_mm"]
    assert anaheim["clamp_pull_at_100mm_n"] <= baseline["clamp_pull_at_100mm_n"]
    assert all(c["h3_pass_280n"] for c in cfgs)

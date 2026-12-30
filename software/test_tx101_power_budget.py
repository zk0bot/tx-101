# SPDX-License-Identifier: Apache-2.0
"""Unit tests for B6 full-station battery runtime & brake-economizer budget."""
from __future__ import annotations

import math

import pytest

from tx101_power_budget import (
    BASE_LOADS_ONLY_W,
    G11_FTO_BRIDGE_350_W,
    G11_FTO_BRIDGE_1000_W,
    PowerScenario,
    USABLE_ENERGY_WH,
    evaluate_power_scenario,
    run_power_budget,
)


def test_base_loads_anchor_matches_design_md_5p64h():
    res = evaluate_power_scenario(
        PowerScenario("anchor", 0.0, 0.0, 0.0, 0.0, tactile_bridge_w=0.0, base_loads_w=BASE_LOADS_ONLY_W)
    )
    assert math.isclose(res.total_avg_w, 22.99, abs_tol=1e-6)
    assert math.isclose(res.runtime_h, 5.64, abs_tol=0.01)
    assert math.isclose(USABLE_ENERGY_WH / BASE_LOADS_ONLY_W, 5.6372, abs_tol=0.001)


def test_brake_economizer_recovers_runtime_inside_planning_band():
    rep = run_power_budget()
    by_name = {s["name"]: s for s in rep["scenarios"]}
    assert by_name["nominal_full_dc_6w"]["in_planning_band"] is False
    assert by_name["nominal_economized_6w_50pct"]["in_planning_band"] is True
    assert by_name["nominal_full_dc_6w"]["runtime_h"] < by_name["nominal_economized_6w_50pct"]["runtime_h"]
    assert by_name["heavy_full_dc_8w"]["in_planning_band"] is False
    assert by_name["heavy_economized_8w_35pct"]["packs_for_8h_shift"] < by_name["heavy_full_dc_8w"]["packs_for_8h_shift"]
    assert rep["economizer_gain_h"]["nominal_6w_50pct_vs_full_dc"] >= 0.5
    assert rep["economizer_gain_h"]["heavy_8w_35pct_vs_full_dc"] >= 0.6


def test_g11_fto_1000ohm_bridge_reduces_power_and_invalid_duty_rejected():
    assert G11_FTO_BRIDGE_1000_W < G11_FTO_BRIDGE_350_W
    with pytest.raises(ValueError):
        evaluate_power_scenario(PowerScenario("bad", 6.0, 1.5, 0.0, 0.0))

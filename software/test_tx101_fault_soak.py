# SPDX-License-Identifier: Apache-2.0
"""Unit tests for integrated multi-fault TX-101 safety soak harness."""
from __future__ import annotations

from tx101_fault_soak import (
    run_multi_fault_soak,
    scenario_brownout_zero_drift_recovery,
    scenario_g12_keepout_block,
    scenario_stall_timeout_and_g8_derating,
)


def test_full_multi_fault_soak_passes_all_cycles():
    rep = run_multi_fault_soak(cycles=10)
    assert rep["all_passed"] is True
    assert rep["total_fault_events"] == 70
    assert rep["passed_fault_events"] == 70


def test_keepout_does_not_quarantine_and_recovers():
    res = scenario_g12_keepout_block()
    assert res.passed is True


def test_brownout_recovers_cleanly_at_b6_ups_floor():
    res = scenario_brownout_zero_drift_recovery()
    assert res.passed is True


def test_stall_timeout_quarantines_and_g8_derates():
    res = scenario_stall_timeout_and_g8_derating()
    assert res.passed is True

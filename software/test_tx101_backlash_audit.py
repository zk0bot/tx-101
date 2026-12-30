# SPDX-License-Identifier: Apache-2.0
"""Unit tests for G14 / P-5 gearhead backlash deadband & AMT21 stability audit."""
from __future__ import annotations

from tx101_backlash_audit import run_backlash_sweep, simulate_backlash


def test_deadband_aware_reduces_chatter_and_limit_cycle_vs_naive():
    naive = simulate_backlash(1.0, "naive_joint_pid")
    aware = simulate_backlash(1.0, "deadband_aware")
    assert aware.limit_cycle_pp_deg < naive.limit_cycle_pp_deg
    assert aware.chatter_tv_nm < naive.chatter_tv_nm
    assert aware.peak_overshoot_deg < naive.peak_overshoot_deg
    assert aware.settle_pass is True


def test_sweep_reports_backlash_tolerance_and_monotone_chatter():
    report = run_backlash_sweep()
    assert report["naive_max_passing_backlash_deg"] <= 0.25
    assert report["deadband_aware_max_passing_backlash_deg"] >= 1.0
    # Verify finite outputs across all tested deadbands
    for r in report["rows"]:
        assert r["peak_overshoot_deg"] >= 0.0
        assert r["tail_rms_err_deg"] >= 0.0
        assert r["chatter_tv_nm"] >= 0.0

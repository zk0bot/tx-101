# SPDX-License-Identifier: Apache-2.0
"""Unit tests for integrated multi-fault TX-101 safety soak harness."""
from __future__ import annotations

from tx101_fault_soak import (
    _new_connected_robot,
    run_multi_fault_soak,
    scenario_brownout_zero_drift_recovery,
    scenario_g12_keepout_block,
    scenario_g12_safe_retract_escape,
    scenario_stall_timeout_and_g8_derating,
)


def test_full_multi_fault_soak_passes_all_cycles():
    rep = run_multi_fault_soak(cycles=10)
    assert rep["all_passed"] is True
    assert rep["total_fault_events"] == 80
    assert rep["passed_fault_events"] == 80


def test_keepout_does_not_quarantine_and_recovers():
    res = scenario_g12_keepout_block()
    assert res.passed is True


def test_brownout_recovers_cleanly_at_b6_ups_floor():
    res = scenario_brownout_zero_drift_recovery()
    assert res.passed is True


def test_stall_timeout_quarantines_and_g8_derates():
    res = scenario_stall_timeout_and_g8_derating()
    assert res.passed is True


def test_g12_safe_retract_escape_end_to_end():
    res = scenario_g12_safe_retract_escape()
    assert res.passed is True


def test_retract_safely_detours_via_transit():
    from tx101_kinematics import BRANCH_A
    from tx101_lerobot_adapter import MockTX101Transport, TX101Config, TX101Robot

    tr = MockTX101Transport(BRANCH_A)
    bot = TX101Robot(
        config=TX101Config(
            control_dt_s=0.05,
            allow_g6_j4_120deg=True,
            enforce_g12_keepout=True,
        ),
        transport=tr,
    )
    bot.connect()
    tr.set_joint_position("j2", 0.67)
    tr.set_joint_position("j3", -0.96)
    tr.set_joint_position("j4", 0.54)
    bot.reset_episode()
    res = bot.retract_safely((-0.21, -0.31, 1.97))
    obs = bot.get_observation()
    tr.disconnect()
    assert res.completed is True
    assert res.plan.strategy == "retract_via_transit"
    assert obs["tx101.keepout_blocked"] is False
    assert obs["tx101.episode_quarantined"] is False


def test_retract_safely_refuses_when_quarantined():
    bot, tr = _new_connected_robot(control_dt_s=0.05)
    tr.set_bus_voltage(33.5)
    res = bot.retract_safely((-0.2, -0.2, 0.2))
    tr.disconnect()
    assert res.completed is False
    assert res.ticks == 0
    assert res.aborted_reason == "bus_overvoltage"


def test_retract_safely_refuses_invalid_goal():
    bot, tr = _new_connected_robot(control_dt_s=0.05)
    res = bot.retract_safely((1.2, 0.0, 0.0))
    tr.disconnect()
    assert res.completed is False
    assert res.ticks == 0
    assert res.plan.strategy == "invalid_goal"

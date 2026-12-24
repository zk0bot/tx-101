# SPDX-License-Identifier: Apache-2.0
"""Tests for TX-101 firmware stall-timeout and G8 DRV8873HPWPR thermal derating."""
from __future__ import annotations

import math

from tx101_lerobot_adapter import MockTX101Transport, TX101Config, TX101Robot
from tx101_thermal_guard import StallAndThermalGuard, derated_current_limit_a


def test_derating_preserves_3a_typ_and_derates_g8_ceiling_at_55c():
    # TI datasheet 27.8 C/W @ 55 C -> I_max = 3.345 A -> capped at hardware 3.00 A
    assert math.isclose(derated_current_limit_a(55.0, 27.8), 3.00, abs_tol=1e-9)
    # G8 worst-case PCB 35.0 C/W @ 55 C -> I_max = 2.981 A -> derated to <= 2.951 A
    i_g8 = derated_current_limit_a(55.0, 35.0)
    assert 2.90 < i_g8 <= 2.96


def test_stall_timeout_trips_and_recovers_after_cooling_or_reset():
    g = StallAndThermalGuard(stall_timeout_s=3.0)
    # 2.5 s stalled -> not yet tripped
    for _ in range(25):
        fault, cap = g.update(0.1, 2.8, 0.2, 0.0, 0.0)
        assert not fault and cap > 2.9
    # Recover cleanly during idle
    for _ in range(20):
        g.update(0.1, 0.2, 0.2, 0.5, 0.5)
    assert g.stall_accum_s == 0.0

    # Sustained 3.1 s stall -> trips and zeroes torque cap
    for _ in range(31):
        fault, cap = g.update(0.1, 2.9, 0.1, 0.01, 0.0)
    assert fault is True
    assert cap == 0.0
    assert g.max_joint_torque_nm(50.4, 0.78, 0.065) == 0.0

    g.reset()
    assert g.stall_fault is False and g.stall_accum_s == 0.0


def test_tx101_robot_quarantines_on_stall_timeout():
    tr = MockTX101Transport()
    cfg = TX101Config(control_dt_s=0.5, stall_timeout_s=2.0, ambient_c=55.0, pcb_r_theta_ja_c_w=35.0)
    robot = TX101Robot(config=cfg, transport=tr)
    robot.connect()
    try:
        # Force simulated stalled current at zero velocity
        tr._i_m2_a = 2.9
        for _ in range(4):
            robot.send_action({"shoulder_pan.pos": 0.0})
        obs = robot.get_observation()
        assert obs["tx101.stall_fault"] is True
        assert obs["tx101.episode_quarantined"] is True
        assert obs["tx101.quarantine_reason"] == "stall_timeout"
        assert float(obs["tx101.i_limit_derated_a"]) == 0.0

        tr._i_m2_a = 0.0
        robot.reset_episode()
        obs_ok = robot.get_observation()
        assert obs_ok["tx101.stall_fault"] is False
        assert obs_ok["tx101.episode_quarantined"] is False
        assert 2.90 < float(obs_ok["tx101.i_limit_derated_a"]) <= 2.96
    finally:
        robot.disconnect()

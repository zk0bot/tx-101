# SPDX-License-Identifier: Apache-2.0
"""Unit and MuJoCo 4.2.0 tests for the TX-101 LeRobot v3 adapter (G7/G9/G15)."""
from __future__ import annotations

import math

import pytest

from tx101_lerobot_adapter import (
    LEROBOT_JOINTS,
    MockTX101Transport,
    MuJoCoTX101Transport,
    SafetyMode,
    TX101Config,
    TX101Robot,
)


def _zero_action() -> dict[str, float]:
    return {f"{name}.pos": 0.0 for name in LEROBOT_JOINTS}


def test_lerobot_v3_feature_contract_and_roundtrip():
    robot = TX101Robot()
    assert set(robot.action_features.keys()) == {f"{name}.pos" for name in LEROBOT_JOINTS}
    for key in robot.action_features:
        assert key in robot.observation_features
    assert "tx101.episode_quarantined" in robot.observation_features
    assert "tx101.grasp_class" in robot.observation_features

    robot.connect()
    try:
        sent = robot.send_action({"shoulder_pan.pos": 0.01})
        obs = robot.get_observation()
        assert math.isclose(obs["shoulder_pan.pos"], sent["shoulder_pan.pos"], abs_tol=1e-9)
        assert obs["tx101.episode_quarantined"] is False
    finally:
        robot.disconnect()
        assert not robot.is_connected


def test_collaborative_slew_limit_and_supervised_fast_gate():
    robot_collab = TX101Robot(config=TX101Config(control_dt_s=0.02))
    robot_collab.connect()
    sent = robot_collab.send_action({"shoulder_pan.pos": 1.0})
    # Default COLLABORATIVE caps velocity at 1.4 rad/s -> 0.028 rad per 20 ms tick.
    assert math.isclose(sent["shoulder_pan.pos"], 1.4 * 0.02, abs_tol=1e-9)
    robot_collab.disconnect()

    with pytest.raises(ValueError, match="acknowledge_g9_bench_passed"):
        TX101Config(safety_mode=SafetyMode.SUPERVISED_FAST, acknowledge_g9_bench_passed=False)

    fast_cfg = TX101Config(
        safety_mode=SafetyMode.SUPERVISED_FAST,
        acknowledge_g9_bench_passed=True,
        control_dt_s=0.02,
    )
    robot_fast = TX101Robot(config=fast_cfg)
    robot_fast.connect()
    sent_fast = robot_fast.send_action({"shoulder_pan.pos": 1.0})
    assert math.isclose(sent_fast["shoulder_pan.pos"], 5.4 * 0.02, abs_tol=1e-9)
    robot_fast.disconnect()


def test_g6_j4_120deg_limit_toggle():
    transport_std = MockTX101Transport()
    transport_std.set_joint_position("j4", math.radians(95.0))
    robot_std = TX101Robot(
        config=TX101Config(allow_g6_j4_120deg=False, enforce_g12_keepout=False, control_dt_s=0.5),
        transport=transport_std,
    )
    robot_std.connect()
    sent_std = robot_std.send_action({"wrist_flex.pos": math.radians(120.0)})
    assert math.isclose(sent_std["wrist_flex.pos"], 1.658, abs_tol=1e-6)
    robot_std.disconnect()

    transport_g6 = MockTX101Transport()
    transport_g6.set_joint_position("j4", math.radians(95.0))
    # Raw joint-limit toggle test disables the tabletop G12 keep-out (tested separately below).
    robot_g6 = TX101Robot(
        config=TX101Config(allow_g6_j4_120deg=True, enforce_g12_keepout=False, control_dt_s=0.5),
        transport=transport_g6,
    )
    robot_g6.connect()
    sent_g6 = robot_g6.send_action({"wrist_flex.pos": math.radians(120.0)})
    assert math.isclose(sent_g6["wrist_flex.pos"], math.radians(120.0), abs_tol=1e-6)
    robot_g6.disconnect()


def test_g12_keepout_guard_in_tx101_robot():
    transport = MockTX101Transport()
    robot = TX101Robot(config=TX101Config(allow_g6_j4_120deg=True, control_dt_s=0.5), transport=transport)
    assert robot.config.enforce_g12_keepout is True
    robot.connect()
    try:
        # J2 harness pinch (>62 deg) is blocked and holds the previous safe pose without quarantining.
        transport.set_joint_position("j2", 1.0)
        robot.reset_episode()
        sent_pinch = robot.send_action({"shoulder_lift.pos": 1.2, "elbow_flex.pos": -0.6, "wrist_flex.pos": 0.0})
        obs_pinch = robot.get_observation()
        assert math.isclose(sent_pinch["shoulder_lift.pos"], 1.0, abs_tol=1e-9)
        assert obs_pinch["tx101.keepout_blocked"] is True
        assert obs_pinch["tx101.keepout_reason"] == "j2_harness_base_pinch"
        assert obs_pinch["tx101.episode_quarantined"] is False

        # Base/deck collision at flat shoulder + j4=+120 deg is blocked cleanly.
        transport.set_joint_position("j2", 0.0)
        transport.set_joint_position("j3", 0.0)
        robot.reset_episode()
        robot.send_action({"shoulder_lift.pos": 0.0, "elbow_flex.pos": 0.0, "wrist_flex.pos": math.radians(120.0)})
        obs_deck = robot.get_observation()
        assert obs_deck["tx101.keepout_blocked"] is True
        assert "deck_clearance" in str(obs_deck["tx101.keepout_reason"])

        # Moving to a safe elevated tabletop pose clears the keep-out block smoothly.
        sent_ok = robot.send_action({"shoulder_lift.pos": -0.2, "elbow_flex.pos": -0.2, "wrist_flex.pos": 0.2})
        obs_ok = robot.get_observation()
        assert obs_ok["tx101.keepout_blocked"] is False
        assert obs_ok["tx101.keepout_reason"] == ""
        assert math.isclose(sent_ok["shoulder_lift.pos"], -0.2, abs_tol=1e-6)
    finally:
        robot.disconnect()


def test_s3_single_tooth_belt_slip_triggers_quarantine():
    transport = MockTX101Transport()
    robot = TX101Robot(transport=transport)
    robot.connect()
    # J2 72T pulley: 1 tooth = 5.0 deg; J3 36T: 1 tooth = 10.0 deg at joint -> multiply by N_total.
    n = robot.config.branch.n_total
    transport.inject_slip(math.radians(5.0) * n, 0.0)
    obs = robot.get_observation()
    assert obs["tx101.slip_fault"] is True
    assert obs["tx101.episode_quarantined"] is True
    assert obs["tx101.quarantine_reason"] == "belt_slip"
    robot.disconnect()


def test_j1_single_tooth_slip_and_j3_slip_trigger_quarantine():
    # J1 60T pulley: 1 tooth = 6.0 deg > 2.5 deg trip threshold
    t1 = MockTX101Transport()
    r1 = TX101Robot(transport=t1)
    r1.connect()
    t1.inject_j1_slip(math.radians(6.0) * r1.config.branch.n_j1)
    obs1 = r1.get_observation()
    assert math.isclose(abs(float(obs1["tx101.r1_slip_rad"])), math.radians(6.0), abs_tol=1e-6)
    assert obs1["tx101.slip_fault"] is True
    assert obs1["tx101.backdrive_detected"] is False
    assert obs1["tx101.episode_quarantined"] is True
    assert obs1["tx101.quarantine_reason"] == "belt_slip"
    r1.disconnect()

    # J3 36T pulley: 1 tooth = 10.0 deg > 2.5 deg trip threshold
    t3 = MockTX101Transport()
    r3 = TX101Robot(transport=t3)
    r3.connect()
    t3.inject_slip(0.0, math.radians(10.0) * r3.config.branch.n_total)
    obs3 = r3.get_observation()
    assert math.isclose(abs(float(obs3["tx101.r3_slip_rad"])), math.radians(10.0), abs_tol=1e-6)
    assert obs3["tx101.slip_fault"] is True
    assert obs3["tx101.episode_quarantined"] is True
    assert obs3["tx101.quarantine_reason"] == "belt_slip"
    r3.disconnect()


def test_compliant_backdrive_bump_flags_without_quarantine():
    transport = MockTX101Transport()
    robot = TX101Robot(transport=transport)
    robot.connect()
    # External bump torque > 1.5 N*m with zero belt-tooth slip -> alert VLA, do NOT quarantine
    transport.set_external_disturbance(2.2)
    obs_bump = robot.get_observation()
    assert obs_bump["tx101.slip_fault"] is False
    assert obs_bump["tx101.backdrive_detected"] is True
    assert math.isclose(float(obs_bump["tx101.external_disturbance_nm"]), 2.2, abs_tol=1e-9)
    assert obs_bump["tx101.episode_quarantined"] is False

    # Position lag > 0.12 rad with zero torque disturbance and zero belt slip also flags backdrive
    transport.set_external_disturbance(0.0)
    robot.send_action({"shoulder_pan.pos": 0.0})
    transport.set_joint_position("j1", 0.20)
    obs_lag = robot.get_observation()
    assert obs_lag["tx101.slip_fault"] is False
    assert obs_lag["tx101.backdrive_detected"] is True
    assert obs_lag["tx101.episode_quarantined"] is False
    robot.disconnect()


def test_g15_bus_overvoltage_triggers_quarantine():
    transport = MockTX101Transport()
    robot = TX101Robot(transport=transport)
    robot.connect()
    transport.set_bus_voltage(34.5)
    obs = robot.get_observation()
    assert obs["tx101.bus_fault"] is True
    assert obs["tx101.episode_quarantined"] is True
    assert obs["tx101.quarantine_reason"] == "bus_overvoltage"

    transport.set_bus_voltage(24.0)
    robot.reset_episode()
    obs_ok = robot.get_observation()
    assert obs_ok["tx101.bus_fault"] is False
    assert obs_ok["tx101.episode_quarantined"] is False
    robot.disconnect()


def test_soft_close_piezo_stop_and_koozie_vs_can_classification():
    # Case 1: Empty soft koozie (>= 12 mm travel between contact and 2 N) -> 2.5 N cap
    t_soft = MockTX101Transport()
    r_soft = TX101Robot(config=TX101Config(control_dt_s=0.05), transport=t_soft)
    r_soft.connect()
    t_soft.set_joint_position("j6a", 0.25)
    t_soft.set_tactile(piezo_v=0.6, baro_force_n=0.4)
    sent_hold = r_soft.send_action({"gripper.pos": -0.05})
    assert sent_hold["gripper.pos"] >= 0.25  # frozen at contact, no barometric overshoot
    assert math.isclose(t_soft.last_gripper_force_limit_n, 2.5, abs_tol=1e-6)

    # Simulate compliant inward travel of 0.25 rad * 55 mm = 13.75 mm to reach 2.1 N.
    t_soft.set_joint_position("j6a", 0.0)
    t_soft.set_tactile(piezo_v=0.2, baro_force_n=2.1)
    r_soft.send_action({"gripper.pos": -0.05})
    obs_soft = r_soft.get_observation()
    assert obs_soft["tx101.grasp_class"] == "soft_compliant"
    assert math.isclose(t_soft.last_gripper_force_limit_n, 2.5, abs_tol=1e-6)
    r_soft.disconnect()

    # Case 2: Filled rigid can (< 12 mm travel between contact and 2 N) -> 6.0 N cap
    t_rig = MockTX101Transport()
    r_rig = TX101Robot(config=TX101Config(control_dt_s=0.05), transport=t_rig)
    r_rig.connect()
    t_rig.set_joint_position("j6a", 0.20)
    t_rig.set_tactile(piezo_v=0.7, baro_force_n=0.6)
    r_rig.send_action({"gripper.pos": -0.05})

    t_rig.set_joint_position("j6a", 0.16)  # 0.04 rad * 55 mm = 2.2 mm
    t_rig.set_tactile(piezo_v=0.2, baro_force_n=2.4)
    r_rig.send_action({"gripper.pos": -0.05})
    obs_rig = r_rig.get_observation()
    assert obs_rig["tx101.grasp_class"] == "rigid"
    assert math.isclose(t_rig.last_gripper_force_limit_n, 6.0, abs_tol=1e-6)
    r_rig.disconnect()


def test_mujoco_transport_closed_loop_step():
    pytest.importorskip("mujoco")
    transport = MuJoCoTX101Transport(n_substeps=20)
    robot = TX101Robot(config=TX101Config(control_dt_s=0.02), transport=transport)
    robot.connect()
    try:
        target = _zero_action()
        target["shoulder_pan.pos"] = 0.25
        target["shoulder_lift.pos"] = 0.15
        for _ in range(50):
            robot.send_action(target)
        obs = robot.get_observation()
        assert all(math.isfinite(float(obs[f"{n}.pos"])) for n in LEROBOT_JOINTS)
        assert abs(float(obs["shoulder_pan.pos"]) - 0.25) < 0.08
        assert abs(float(obs["shoulder_lift.pos"]) - 0.15) < 0.08
        assert obs["tx101.slip_fault"] is False
        assert abs(float(obs["tx101.i_m2_a"])) <= 3.05
        assert abs(float(obs["tx101.i_m3_a"])) <= 3.05
    finally:
        robot.disconnect()

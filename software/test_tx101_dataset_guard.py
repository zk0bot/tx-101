# SPDX-License-Identifier: Apache-2.0
"""Unit tests for G7 LeRobotDataset v3.0 guard & GR00T modality.json draft."""
from __future__ import annotations

import math

from tx101_dataset_guard import (
    LowLightBrakeParkStateMachine,
    LowLightParkConfig,
    build_groot_modality_draft,
    clamp_segment_chunk_pad_mask,
    filter_dataset_episodes,
    validate_episode_frames,
    validate_modality_draft,
    validate_segment_chunk_boundaries,
)
from tx101_kinematics import BRANCH_A
from tx101_lerobot_adapter import MockTX101Transport, TX101Config, TX101Robot


def _record_clean_episode(n_frames: int = 5, *, control_dt_s: float = 0.02) -> list[dict[str, float | bool | str]]:
    tr = MockTX101Transport(BRANCH_A)
    bot = TX101Robot(config=TX101Config(control_dt_s=control_dt_s, enforce_g12_keepout=True), transport=tr)
    bot.connect()
    frames: list[dict[str, float | bool | str]] = []
    for i in range(n_frames):
        bot.send_action({"shoulder_lift.pos": -0.1, "elbow_flex.pos": -0.1, "wrist_flex.pos": 0.1})
        obs = bot.get_observation()
        obs["timestamp_s"] = round(i * control_dt_s, 6)
        frames.append(obs)
    tr.disconnect()
    return frames


def test_clean_and_keepout_warning_episodes_are_accepted():
    clean = _record_clean_episode()
    res_clean = validate_episode_frames(clean, episode_id="ep_clean")
    assert res_clean.accepted is True
    assert res_clean.reject_reasons == ()
    assert res_clean.keepout_blocked_count == 0

    # Keepout block alone is a non-quarantining warning (consistent with TX101Robot contract)
    tr = MockTX101Transport(BRANCH_A)
    bot = TX101Robot(config=TX101Config(control_dt_s=0.5, enforce_g12_keepout=True), transport=tr)
    bot.connect()
    tr.set_joint_position("j2", 1.0)
    bot.reset_episode()
    bot.send_action({"shoulder_lift.pos": 1.2, "elbow_flex.pos": -0.6, "wrist_flex.pos": 0.0})
    obs_bad = bot.get_observation()
    tr.disconnect()
    res_ko = validate_episode_frames([obs_bad], episode_id="ep_keepout", expected_dt_s=0.5)
    assert res_ko.accepted is True
    assert res_ko.keepout_blocked_count == 1


def test_quarantine_rejects_slip_nan_jitter_and_limit_breaches():
    slip_frames = _record_clean_episode(3)
    slip_frames[1]["tx101.slip_fault"] = True
    slip_frames[1]["tx101.episode_quarantined"] = True
    slip_frames[1]["tx101.quarantine_reason"] = "belt_slip"

    nan_frames = _record_clean_episode(3)
    nan_frames[2]["tx101.bus_v"] = float("nan")

    jitter_frames = _record_clean_episode(3)
    jitter_frames[2]["timestamp_s"] = 0.09  # 0.07 s gap vs 0.02 s expected

    limit_frames = _record_clean_episode(3)
    limit_frames[0]["wrist_flex.pos"] = 1.95  # exceeds RC2 +95 deg (1.658 rad)

    summary = filter_dataset_episodes(
        {
            "ep_clean": _record_clean_episode(3),
            "ep_slip": slip_frames,
            "ep_nan": nan_frames,
            "ep_jitter": jitter_frames,
            "ep_limit": limit_frames,
        }
    )
    assert summary["total_episodes"] == 5
    assert summary["accepted_count"] == 1
    assert summary["quarantined_count"] == 4
    assert "belt_slip" in summary["quarantined"]["ep_slip"]
    assert "non_finite_value:tx101.bus_v" in summary["quarantined"]["ep_nan"]
    assert "timestamp_jitter" in summary["quarantined"]["ep_jitter"]
    assert "joint_limit_exceeded:wrist_flex" in summary["quarantined"]["ep_limit"]


def test_g6_j4_120deg_config_allows_1p95_rad():
    frames = _record_clean_episode(2)
    frames[0]["wrist_flex.pos"] = 1.95
    res_g6 = validate_episode_frames(frames, config=TX101Config(allow_g6_j4_120deg=True))
    assert res_g6.accepted is True
    assert math.isclose(res_g6.max_dt_jitter_frac, 0.0, abs_tol=1e-6)


def test_groot_modality_draft_schema_valid():
    mod = build_groot_modality_draft()
    assert validate_modality_draft(mod) == []
    assert list(mod["video"].keys()) == ["top_cam", "front_cam_tilt12", "wrist_cam"]
    # Corrupt coverage -> validator catches it
    bad = dict(mod)
    bad["state"] = {"single_arm": {"start": 0, "end": 4}, "gripper": {"start": 5, "end": 6}}
    assert any(e.startswith("bad_coverage:state") for e in validate_modality_draft(bad))


def test_segment_chunk_boundary_guard_catches_and_fixes_leakage():
    # Simulate leaked approach sample: segment ends at s1=40, t=20, chunk_size=50,
    # parent episode length=120 -> 30 frames [40..69] leaked with action_is_pad=False!
    leaked_sample = {
        "t": 20,
        "segment_end_s1": 40,
        "chunk_indices": list(range(20, 70)),
        "action_is_pad": [False] * 50,
        "primitive": "approach",
    }
    res_bad = validate_segment_chunk_boundaries([leaked_sample])
    assert res_bad.passed is False
    assert res_bad.leaked_samples == 1
    assert res_bad.leaked_slots == 30
    assert res_bad.leaked_by_primitive == {"approach": 1}

    # Apply zero-data-cost clamp helper -> 0 leaked slots, clamped to s1-1=39
    idx, pad = clamp_segment_chunk_pad_mask(20, 50, segment_end_s1=40, episode_len=120)
    assert idx[19] == 39 and pad[19] is False
    assert idx[20] == 39 and pad[20] is True
    assert idx[-1] == 39 and pad[-1] is True
    fixed_sample = {
        "t": 20,
        "segment_end_s1": 40,
        "chunk_indices": idx,
        "action_is_pad": pad,
        "primitive": "approach",
    }
    res_ok = validate_segment_chunk_boundaries([fixed_sample])
    assert res_ok.passed is True
    assert res_ok.leaked_slots == 0
    assert res_ok.total_slots == 50


def test_low_light_zero_watt_brake_park_and_sunrise_resume():
    sm = LowLightBrakeParkStateMachine(
        LowLightParkConfig(pause_below_gray=8.0, resume_above_gray=14.0, pause_confirm_frames=3, resume_confirm_frames=4)
    )
    # Two dark frames do not trigger park yet (debounce)
    assert sm.update(4.0).state == "active"
    assert sm.update(3.5).motor_enable is True
    # Third dark frame engages 0 W spring-brake park & releases cameras
    parked = sm.update(2.8)
    assert parked.state == "paused_low_light"
    assert parked.motor_enable is False
    assert parked.brake_coil_energized is False
    assert parked.cameras_released is True
    assert parked.estimated_hold_power_w == 0.0

    # Hysteresis band (gray=11.0) stays parked; brief flicker resets counter
    assert sm.update(11.0).state == "paused_low_light"
    assert sm.update(16.0).state == "paused_low_light"
    assert sm.update(12.0).state == "paused_low_light"

    # 4 confirmed bright frames with healthy AMT21 & small sag resume cleanly
    for _ in range(3):
        assert sm.update(22.0, amt21_valid=True, measured_sag_deg=0.4).state == "paused_low_light"
    resumed = sm.update(22.0, amt21_valid=True, measured_sag_deg=0.4)
    assert resumed.state == "active"
    assert resumed.motor_enable is True
    assert resumed.brake_coil_energized is True
    assert resumed.reason == "sunrise_resumed_zero_drift"


def test_low_light_sunrise_locks_out_on_excessive_sag_or_invalid_amt21():
    cfg = LowLightParkConfig(pause_confirm_frames=1, resume_confirm_frames=1, max_resume_sag_deg=5.0)
    sm_sag = LowLightBrakeParkStateMachine(cfg)
    sm_sag.update(2.0)
    fault = sm_sag.update(20.0, amt21_valid=True, measured_sag_deg=6.5)
    assert fault.state == "fault_requires_witness_home"
    assert fault.motor_enable is False
    assert fault.reason == "excessive_park_sag"
    # Stays locked out even in bright light until witness pin check
    assert sm_sag.update(30.0).state == "fault_requires_witness_home"
    sm_sag.confirm_witness_home()
    assert sm_sag.update(30.0).state == "active"

    sm_bad = LowLightBrakeParkStateMachine(cfg)
    sm_bad.update(2.0)
    fault_enc = sm_bad.update(20.0, amt21_valid=False)
    assert fault_enc.state == "fault_requires_witness_home"
    assert fault_enc.reason == "amt21_invalid_on_sunrise"

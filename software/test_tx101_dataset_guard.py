# SPDX-License-Identifier: Apache-2.0
"""Unit tests for G7 LeRobotDataset v3.0 guard & GR00T modality.json draft."""
from __future__ import annotations

import math

from tx101_dataset_guard import (
    build_groot_modality_draft,
    filter_dataset_episodes,
    validate_episode_frames,
    validate_modality_draft,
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

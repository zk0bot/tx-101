# SPDX-License-Identifier: Apache-2.0
"""Unit tests for G7 LeRobotDataset v3.0 guard & GR00T modality.json draft."""
from __future__ import annotations

import math

from tx101_dataset_guard import (
    DEFAULT_TX101_UNITS,
    LowLightBrakeParkStateMachine,
    LowLightParkConfig,
    audit_camera_staleness,
    build_groot_modality_draft,
    clamp_segment_chunk_pad_mask,
    detect_silent_clamp_wall,
    export_outcome_blind_bundle,
    filter_dataset_episodes,
    predict_camera_beat_age_ms,
    summarize_camera_staleness_percentiles,
    validate_episode_bench_meta,
    validate_episode_frames,
    validate_modality_draft,
    validate_segment_chunk_boundaries,
    validate_units_manifest,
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


def test_born_compliant_episode_bench_meta_validator():
    good_meta = {
        "success": True,
        "success_basis": "mechanical_predicate",
        "task_family": "zone_place",
        "family_metrics": {"final_distance_m": 0.008},
        "zone_map": {
            "Z0": {"x_min": 0.12, "x_max": 0.24, "y_min": -0.06, "y_max": 0.06},
            "Z1": {"x_min": 0.12, "x_max": 0.24, "y_min": 0.06, "y_max": 0.18},
        },
        "source_zone": "Z0",
        "target_zone": "Z1",
        "camera_staleness_ms": {
            "top_cam": [4.0, 5.0, 6.0, 8.0, 4.0],
            "front_cam_tilt12": [5.0, 6.0, 7.0, 5.0, 5.0],
            "wrist_cam": [3.0, 4.0, 4.0, 5.0, 4.0],
        },
        "split": "eval",
        "dataset_license": "CC BY 4.0",
        "code_license": "Apache-2.0",
        "wrist_present": True,
        "clamp_check": {
            "shoulder_lift": {"values": [-40.0, -35.0, -90.0, -20.0, -10.0], "limit_value": -90.0, "clamp_documented": True}
        },
    }
    assert validate_episode_bench_meta(good_meta, require_wrist_cam=True) == []

    # Corrupt multiple v3 invariants at once -> all caught loudly
    bad_meta = dict(good_meta)
    bad_meta["success"] = "yes"
    bad_meta["task_family"] = "sweep"  # expects displacement_m, not final_distance_m
    bad_meta["target_zone"] = "Z9"
    bad_meta["dataset_license"] = "Apache-2.0"  # wrong license for dataset!
    bad_meta["wrist_present"] = False
    bad_meta["split"] = "all"
    bad_meta["camera_staleness_ms"] = {"top_cam": [103.0, 102.0, 5.0, 4.0]}  # 50% stale!
    bad_meta["clamp_check"] = {
        "shoulder_lift": {"values": [-90.0, -90.0, -45.0, -20.0], "limit_value": -90.0, "clamp_documented": False}
    }
    errs = validate_episode_bench_meta(bad_meta, require_wrist_cam=True)
    for expected in (
        "missing_or_non_bool:success",
        "missing_family_metric:sweep.displacement_m",
        "undeclared_zone_ref:target_zone=Z9",
        "bad_dataset_license:Apache-2.0",
        "wrist_camera_required_for_eval",
        "invalid_split:all",
        "excessive_stale_frames:top_cam",
        "undocumented_clamp_wall:shoulder_lift:-90.0",
    ):
        assert expected in errs, (expected, errs)


def test_staleness_and_silent_clamp_helpers():
    st = audit_camera_staleness({"top_cam": [10.0, 12.0, 14.0, 103.0] + [10.0] * 16})
    assert st.passed is True  # 1/20 = 5.0% <= 5.0% bar
    assert st.max_staleness_ms["top_cam"] == 103.0
    assert st.stale_frame_counts["top_cam"] == 1

    wall = detect_silent_clamp_wall([-90.0, -90.0, -50.0, -40.0], -90.0, clamp_documented=False)
    assert wall.flagged is True
    assert wall.pinned_frac == 0.5
    wall_doc = detect_silent_clamp_wall([-90.0, -90.0, -50.0, -40.0], -90.0, clamp_documented=True)
    assert wall_doc.flagged is False


def test_units_manifest_catches_non_si_drift():
    assert validate_units_manifest(DEFAULT_TX101_UNITS) == []
    drifted = dict(DEFAULT_TX101_UNITS)
    drifted["joint_pos"] = "deg"
    drifted["gripper_pos"] = "%"
    drifted.pop("motor_current")
    errs = validate_units_manifest(drifted)
    assert "unit_mismatch:joint_pos=deg!=expected:rad" in errs
    assert "unit_mismatch:gripper_pos=%!=expected:rad" in errs
    assert "missing_unit:motor_current" in errs

    meta = {
        "success": True,
        "success_basis": "mechanical_predicate",
        "task_family": "zone_place",
        "family_metrics": {"final_distance_m": 0.005},
        "zone_map": {"Z0": {"x_min": 0.0, "x_max": 0.1, "y_min": 0.0, "y_max": 0.1}},
        "camera_staleness_ms": {"top_cam": [5.0, 6.0]},
        "split": "eval",
        "dataset_license": "CC BY 4.0",
        "code_license": "Apache-2.0",
        "wrist_present": True,
    }
    assert "missing_or_invalid:units" in validate_episode_bench_meta(meta, require_units=True)
    meta["units"] = dict(DEFAULT_TX101_UNITS)
    assert validate_episode_bench_meta(meta, require_units=True) == []


def test_export_outcome_blind_bundle_strips_leaks_and_pins_sha256():
    import pytest

    meta = {
        "task_family": "zone_place",
        "split": "eval",
        "success": True,
        "success_basis": "mechanical_predicate",
        "family_metrics": {"final_distance_m": 0.004},
        "target_error_m": 0.004,
        "cube_after_xy": [0.18, 0.11],
        "builder_notes": "looks great",
        "nested": {"verdict_label": "PASS", "zone_id": "Z1"},
    }
    frames = [
        {"timestamp_s": 0.0, "shoulder_pan.pos": 0.1, "outcome": "pass", "target_error_mm": 4.0},
        {"timestamp_s": 0.02, "shoulder_pan.pos": 0.12},
    ]
    b1 = export_outcome_blind_bundle(meta, frames)
    b2 = export_outcome_blind_bundle(meta, frames)

    assert b1["blind_mode"] is True
    assert b1["bundle_sha256"] == b2["bundle_sha256"]
    assert len(b1["bundle_sha256"]) == 64
    assert b1["units"] == DEFAULT_TX101_UNITS
    assert "success" not in b1["meta"]
    assert "family_metrics" not in b1["meta"]
    assert "target_error_m" not in b1["meta"]
    assert "cube_after_xy" not in b1["meta"]
    assert "verdict_label" not in b1["meta"]["nested"]
    assert b1["meta"]["nested"]["zone_id"] == "Z1"
    assert "outcome" not in b1["frames"][0]
    assert "target_error_mm" not in b1["frames"][0]
    assert "meta.target_error_m" in b1["stripped_keys"]
    assert "frame.outcome" in b1["stripped_keys"]

    # Rejects non-SI unit manifests loudly before export
    bad_units = dict(DEFAULT_TX101_UNITS)
    bad_units["motor_current"] = "mA"
    with pytest.raises(ValueError, match="unit_mismatch:motor_current"):
        export_outcome_blind_bundle(meta, frames, units=bad_units)


def test_camera_staleness_percentiles_and_duplicate_frame_count():
    beat = predict_camera_beat_age_ms(30.0, 20.0)
    assert beat["frame_period_ms"] == 33.333
    assert beat["loop_period_ms"] == 50.0
    assert beat["theoretical_beat_max_ms"] == 33.333
    assert beat["one_frame_pipeline_max_ms"] == 66.667

    ages = {"top_cam": [10.0, 20.0, 30.0, 55.0, 80.0], "front_cam": [12.0, 18.0, 24.0, 30.0, 36.0]}
    seqs = {"top_cam": [100, 101, 101, 102, 102]}
    stats = summarize_camera_staleness_percentiles(ages, per_frame_seq_ids=seqs)

    top = stats["top_cam"]
    assert top.n_frames == 5
    assert top.p50_ms == 30.0
    assert top.p95_ms == 75.0
    assert top.max_ms == 80.0
    assert top.stale_gt_50ms_count == 2
    assert top.stale_gt_75ms_count == 1
    assert top.duplicate_frame_count == 2

    front = stats["front_cam"]
    assert front.stale_gt_50ms_count == 0
    assert front.duplicate_frame_count == 0


def test_target_error_applicable_and_rest_setpoint_gating():
    base = {
        "success": True,
        "success_basis": "mechanical_predicate",
        "zone_map": {"Z0": {"x_min": 0.0, "x_max": 0.1, "y_min": 0.0, "y_max": 0.1}},
        "camera_staleness_ms": {"top_cam": [10.0, 12.0, 15.0]},
        "split": "eval",
        "dataset_license": "CC BY 4.0",
        "code_license": "Apache-2.0",
        "wrist_present": True,
    }

    sweep_bad = {
        **base,
        "task_family": "sweep",
        "family_metrics": {"displacement_m": 0.08},
        "target_error_applicable": True,
    }
    assert "sweep_must_set_target_error_applicable_false" in validate_episode_bench_meta(sweep_bad)
    sweep_ok = {**sweep_bad, "target_error_applicable": False}
    assert validate_episode_bench_meta(sweep_ok) == []

    place_bad = {
        **base,
        "task_family": "zone_place",
        "family_metrics": {"final_distance_m": 0.005},
        "target_error_applicable": False,
    }
    assert "zone_place_requires_target_error_applicable_true" in validate_episode_bench_meta(place_bad)
    place_ok = {
        **place_bad,
        "target_error_applicable": True,
        "clamp_check": {
            "shoulder_lift": {
                "values": [-90.0, -90.0, -45.0, -20.0],
                "limit_value": -90.0,
                "clamp_documented": False,
                "rest_setpoint_documented": True,
            }
        },
    }
    assert validate_episode_bench_meta(place_ok) == []

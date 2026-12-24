# SPDX-License-Identifier: Apache-2.0
"""End-to-end MuJoCo 4.2.0 -> EQG predicates -> born-compliant v3 BenchMeta test.

Exercises the full TX-101 software safety, evaluation, and dataset pipeline in
one cohesive integration test without touching physical hardware:
  TX101Robot + MuJoCoTX101Transport
    -> capture_post_s0_baseline()
    -> dynamic model.geom_size seating check
    -> post-settle >= 0.30 s verdict
    -> clamp_segment_chunk_pad_mask() & validate_segment_chunk_boundaries()
    -> validate_episode_frames() + validate_episode_bench_meta(CC BY 4.0)
    -> validate_modality_draft(build_groot_modality_draft())
    -> LowLightBrakeParkStateMachine (0 W park & sunrise resume)
    -> injected S3 belt-slip quarantine rejection
"""
from __future__ import annotations

import math

import pytest

from tx101_dataset_guard import (
    LowLightBrakeParkStateMachine,
    LowLightParkConfig,
    build_groot_modality_draft,
    clamp_segment_chunk_pad_mask,
    validate_episode_bench_meta,
    validate_episode_frames,
    validate_modality_draft,
    validate_segment_chunk_boundaries,
)
from tx101_eval_predicates import (
    capture_post_s0_baseline,
    check_dynamic_receptacle_seating,
    evaluate_post_settle_outcome,
    summarize_mujoco_contacts,
)
from tx101_lerobot_adapter import MuJoCoTX101Transport, TX101Config, TX101Robot


def test_e2e_mujoco_eqg_to_born_compliant_benchmeta():
    mujoco = pytest.importorskip("mujoco")
    tr = MuJoCoTX101Transport()
    bot = TX101Robot(
        config=TX101Config(control_dt_s=0.02, allow_g6_j4_120deg=True, enforce_g12_keepout=True),
        transport=tr,
    )
    bot.connect()
    try:
        model, data = tr._model, tr._data
        assert model is not None and data is not None

        # Place crate cleanly at target_zone center (read dynamically from model)
        rec_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "target_zone")
        crate_jnt = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "crate_free")
        qadr = int(model.jnt_qposadr[crate_jnt])
        rec_x, rec_y = float(model.geom_pos[rec_id][0]), float(model.geom_pos[rec_id][1])
        rec_hx, rec_hy = float(model.geom_size[rec_id][0]), float(model.geom_size[rec_id][1])
        data.qpos[qadr : qadr + 3] = [rec_x, rec_y, 0.025]

        # Post-s0 baseline calls mj_forward before sampling
        baseline = capture_post_s0_baseline(model, data, "crate_col", tcp_site="tcp")
        assert baseline.obj_pos_m[0] == pytest.approx(rec_x, abs=1e-6)
        assert baseline.obj_pos_m[1] == pytest.approx(rec_y, abs=1e-6)

        # Roll 25 safe collaborative frames (0.50 s >= 0.30 s post-settle gate)
        frames = []
        cam_staleness = {"top_cam": [], "front_cam_tilt12": [], "wrist_cam": []}
        shoulder_vals = []
        for i in range(25):
            bot.send_action({"shoulder_lift.pos": -0.15, "elbow_flex.pos": -0.10, "wrist_flex.pos": 0.10})
            obs = bot.get_observation()
            obs["timestamp_s"] = round(i * 0.02, 6)
            frames.append(obs)
            shoulder_vals.append(float(obs["shoulder_lift.pos"]))
            cam_staleness["top_cam"].append(6.0)
            cam_staleness["front_cam_tilt12"].append(7.0)
            cam_staleness["wrist_cam"].append(5.0)

        # Evaluate dynamic receptacle seating & post-settle EQG verdict
        seating = check_dynamic_receptacle_seating(model, data, "crate_col", "target_zone", required_margin_m=0.01)
        contacts = summarize_mujoco_contacts(model, data, "crate_col")
        verdict = evaluate_post_settle_outcome(
            25 * 0.02,
            {"seated_with_margin": seating.fully_seated, "resting_on_deck": contacts.env_contacts >= 1},
            min_settle_s=0.30,
        )
        assert verdict.passed is True, verdict
        assert verdict.status == "pass"

        # Validate segment-safe action chunk boundary masking (no V5 1C leakage)
        idx, pad = clamp_segment_chunk_pad_mask(t=10, chunk_size=50, segment_end_s1=25, episode_len=100)
        b_res = validate_segment_chunk_boundaries(
            [{"t": 10, "segment_end_s1": 25, "chunk_indices": idx, "action_is_pad": pad, "primitive": "place_release"}]
        )
        assert b_res.passed is True and b_res.leaked_slots == 0

        # Validate observation telemetry, born-compliant BenchMeta & GR00T modality draft
        f_res = validate_episode_frames(frames, episode_id="e2e_ep000", config=bot.config)
        assert f_res.accepted is True, f_res

        zone_map = {
            "Z0_home": {"x_min": 0.05, "x_max": 0.25, "y_min": -0.10, "y_max": 0.10},
            "Z1_target": {
                "x_min": rec_x - rec_hx,
                "x_max": rec_x + rec_hx,
                "y_min": rec_y - rec_hy,
                "y_max": rec_y + rec_hy,
            },
        }
        bench_meta = {
            "success": verdict.passed,
            "success_basis": "mechanical_predicate",
            "task_family": "zone_place",
            "family_metrics": {"final_distance_m": round(max(0.0, -seating.min_margin_m), 6)},
            "zone_map": zone_map,
            "source_zone": "Z0_home",
            "target_zone": "Z1_target",
            "camera_staleness_ms": cam_staleness,
            "split": "eval",
            "dataset_license": "CC BY 4.0",
            "code_license": "Apache-2.0",
            "wrist_present": True,
            "clamp_check": {
                "shoulder_lift": {
                    "values": shoulder_vals,
                    "limit_value": -1.745,
                    "clamp_documented": False,
                }
            },
        }
        assert validate_episode_bench_meta(bench_meta, require_wrist_cam=True) == []
        assert validate_modality_draft(build_groot_modality_draft()) == []
    finally:
        tr.disconnect()


def test_e2e_dark_park_and_slip_quarantine():
    pytest.importorskip("mujoco")
    # 1. Dark-hour 0 W park + zero-drift AMT21 sunrise resume
    park = LowLightBrakeParkStateMachine(LowLightParkConfig(pause_confirm_frames=2, resume_confirm_frames=2))
    assert park.update(3.0).state == "active"
    p = park.update(2.5)
    assert p.state == "paused_low_light" and p.estimated_hold_power_w == 0.0 and p.brake_coil_energized is False
    assert park.update(20.0, amt21_valid=True, measured_sag_deg=0.3).state == "paused_low_light"
    r = park.update(20.0, amt21_valid=True, measured_sag_deg=0.3)
    assert r.state == "active" and r.motor_enable is True

    # 2. Inject single-tooth 72T S3 belt slip (5 deg = 0.0873 rad) -> quarantine caught loudly!
    tr = MuJoCoTX101Transport()
    bot = TX101Robot(config=TX101Config(control_dt_s=0.02, enforce_g12_keepout=True), transport=tr)
    bot.connect()
    try:
        bot.send_action({"shoulder_lift.pos": -0.05})
        # One 72T HTD-3M pulley tooth (5 deg) at the joint equals 5 deg * N_total at motor shaft.
        tooth_rad = math.radians(5.0)
        tr._slip_m2 = tooth_rad * bot.config.branch.n_total
        bot.send_action({"shoulder_lift.pos": -0.05})
        obs = bot.get_observation()
        obs["timestamp_s"] = 0.02
        assert abs(float(obs["tx101.r2_slip_rad"])) == pytest.approx(tooth_rad, abs=1e-6)
        res = validate_episode_frames([obs], episode_id="e2e_slip")
        assert res.accepted is False
        assert "belt_slip" in res.reject_reasons
    finally:
        tr.disconnect()

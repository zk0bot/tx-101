# SPDX-License-Identifier: Apache-2.0
"""Unit & MuJoCo 4.2.0 tests for hardened mechanical eval predicates."""
from __future__ import annotations

from pathlib import Path

import pytest

from tx101_eval_predicates import (
    ContactSummary,
    capture_post_s0_baseline,
    check_dynamic_receptacle_seating,
    check_predicate_calibration,
    evaluate_active_retention,
    evaluate_bilateral_grasp,
    evaluate_post_settle_outcome,
    summarize_mujoco_contacts,
)

MODEL_XML = Path(__file__).resolve().parent.parent / "simulation" / "model_A_mu1p2_tilt12.xml"


def test_bilateral_grasp_rejects_unilateral_brush_and_closed_empty_pinch():
    # Total contacts > 0 with only one jaw brushing -> MUST FAIL
    brush = evaluate_bilateral_grasp(ContactSummary(1, 0, 1, 1), 0.15)
    assert brush.passed is False
    assert brush.reason == "unilateral_jaw_brush"

    # Both jaws touching but below physical opening floor -> MUST FAIL
    pinch = evaluate_bilateral_grasp(ContactSummary(1, 1, 0, 2), 0.008, min_opening_rad=0.02)
    assert pinch.passed is False
    assert pinch.reason == "below_min_grip_opening"

    # Bilateral contact above opening floor -> PASS
    ok = evaluate_bilateral_grasp(ContactSummary(1, 1, 0, 2), 0.11, min_opening_rad=0.02)
    assert ok.passed is True
    assert ok.reason == "ok"


def test_active_retention_rejects_hover_over_soft_table_target():
    # Soft target touching table (env_contacts=1) with empty hovering jaws -> FAIL
    hover = evaluate_active_retention(
        ContactSummary(0, 0, 1, 0), 0.15, (0.20, 0.0, 0.01), (0.20, 0.0, 0.03)
    )
    assert hover.passed is False
    assert hover.reason == "not_actively_grasped:no_jaw_contact"

    # Bilateral contact on trailing part, but center > 25 mm from TCP -> FAIL
    far = evaluate_active_retention(
        ContactSummary(1, 1, 1, 2), 0.10, (0.20, 0.0, 0.01), (0.23, 0.0, 0.01)
    )
    assert far.passed is False
    assert far.reason == "soft_target_exceeded_tcp_radius"

    # Captured within 25 mm of TCP even while trailing part touches table -> PASS
    good = evaluate_active_retention(
        ContactSummary(1, 1, 1, 2), 0.10, (0.20, 0.0, 0.01), (0.215, 0.0, 0.01)
    )
    assert good.passed is True


def test_post_settle_gate_and_calibration_thresholds():
    early = evaluate_post_settle_outcome(0.15, {"grasp": True, "seated": True})
    assert early.passed is False
    assert early.status == "pending_settle"

    done_ok = evaluate_post_settle_outcome(0.30, {"grasp": True, "seated": True})
    assert done_ok.passed is True
    assert done_ok.status == "pass"

    done_fail = evaluate_post_settle_outcome(0.40, {"grasp": True, "seated": False})
    assert done_fail.passed is False
    assert done_fail.reasons == ("seated",)

    # 1 FP in 50 negatives = 2.0% PASS; 2 FP in 50 = 4.0% FAIL
    cal_pass = check_predicate_calibration([True] * 50 + [False] * 49 + [True], [True] * 50 + [False] * 50)
    assert cal_pass.passed is True
    assert cal_pass.false_pass_rate == 0.02

    cal_fail = check_predicate_calibration([True] * 50 + [False] * 48 + [True, True], [True] * 50 + [False] * 50)
    assert cal_fail.passed is False
    assert cal_fail.false_pass_rate == 0.04


def test_mujoco_post_s0_baseline_dynamic_bounds_and_contact_summary():
    mujoco = pytest.importorskip("mujoco")
    model = mujoco.MjModel.from_xml_path(str(MODEL_XML))
    data = mujoco.MjData(model)

    # Shift crate onto target_zone center (read dynamically from model/data)
    rec_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "target_zone")
    crate_jnt = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "crate_free")
    qadr = int(model.jnt_qposadr[crate_jnt])
    # Deliberately do NOT call mj_forward first — baseline helper MUST call it!
    data.qpos[qadr : qadr + 3] = [float(model.geom_pos[rec_id][0]), float(model.geom_pos[rec_id][1]), 0.025]
    baseline = capture_post_s0_baseline(model, data, "crate_col", tcp_site="tcp")
    assert baseline.obj_pos_m[0] == pytest.approx(float(model.geom_pos[rec_id][0]), abs=1e-6)
    assert baseline.obj_pos_m[1] == pytest.approx(float(model.geom_pos[rec_id][1]), abs=1e-6)

    # Centered 50 mm crate inside 90 mm target_zone -> +20 mm margin on X & Y
    seated = check_dynamic_receptacle_seating(model, data, "crate_col", "target_zone", required_margin_m=0.015)
    assert seated.fully_seated is True
    assert seated.margin_x_m == pytest.approx(0.020, abs=1e-5)
    assert seated.margin_y_m == pytest.approx(0.020, abs=1e-5)

    # Shift crate +30 mm in X -> overhangs receptacle by 10 mm -> MUST FAIL
    data.qpos[qadr] = float(model.geom_pos[rec_id][0]) + 0.030
    mujoco.mj_forward(model, data)
    over = check_dynamic_receptacle_seating(model, data, "crate_col", "target_zone")
    assert over.fully_seated is False
    assert over.margin_x_m == pytest.approx(-0.010, abs=1e-5)

    # Resting on deck -> env_contacts >= 1, zero jaw contacts
    contacts = summarize_mujoco_contacts(model, data, "crate_col")
    assert contacts.env_contacts >= 1
    assert contacts.right_jaw_contacts == 0
    assert contacts.left_jaw_contacts == 0

# SPDX-License-Identifier: Apache-2.0
"""Unit tests for pure-stdlib TX-101 runtime arm profile & deviation classifier."""
from __future__ import annotations

import json
import math
from dataclasses import replace
from pathlib import Path

import pytest

from tx101_arm_profile import (
    HARD_MAX_JAW_FORCE_N,
    MAX_INCREMENTAL_TWIN_PATCHES,
    NO_SIM_SOLUTION_STATUS,
    OBSERVATION_SOURCE_LABEL,
    TACTILE_SCHEMA_VERSION,
    TX101_LAB_BAROMETRIC_NOTE,
    SafetyCeilings,
    build_interactive_probe_record,
    classify_deviation,
    compensate_command,
    default_arm_profile,
    profile_from_json,
    profile_to_json,
    tare_pad_self_friction,
    triage_sim_failure,
    update_residual_ewma,
    validate_profile,
    verify_safe_park_transition,
    verify_zero_slam_prelock,
)

REPO_ROOT = Path(__file__).resolve().parent.parent
VAR_RESULTS = REPO_ROOT / "simulation" / "variance_robustness_results.json"


def test_default_profile_valid_and_matches_variance_sweep_json() -> None:
    prof = default_arm_profile()
    assert validate_profile(prof) == []

    data = json.loads(VAR_RESULTS.read_text(encoding="utf-8"))
    tmpl_bands = data["arm_profile_template"]["navigator_absorb_bands"]
    assert prof.absorb_bands is not None
    for task_name in ("fragile_egg_soft_close", "hex_driver_j5_socket_insert", "chess_crowded_rank_pick_place"):
        assert task_name in prof.absorb_bands
        assert task_name in tmpl_bands
        assert prof.absorb_bands[task_name].max_pose_err_mm == tmpl_bands[task_name]["max_pose_err_mm"]
        if "min_pad_mu" in tmpl_bands[task_name]:
            assert prof.absorb_bands[task_name].min_pad_mu == tmpl_bands[task_name]["min_pad_mu"]
    assert prof.absorb_bands["chess_crowded_rank_pick_place"].max_neighbor_shift_mm == tmpl_bands["chess_crowded_rank_pick_place"]["max_neighbor_shift_mm"]
    assert prof.safety_ceilings.max_jaw_force_n == tmpl_bands["fragile_egg_soft_close"]["max_jaw_force_n"]


def test_validate_profile_rejects_bad_bounds_and_relaxed_safety() -> None:
    prof = default_arm_profile()
    assert validate_profile(replace(prof, safety_ceilings=SafetyCeilings(max_jaw_force_n=7.0)))
    assert validate_profile(replace(prof, encoder_offset_rad=(0.0, 0.0)))
    assert validate_profile(replace(prof, encoder_offset_rad=(0.25, 0.0, 0.0, 0.0, 0.0, 0.0)))
    assert validate_profile(replace(prof, backlash_deg=(0.0, 4.0, 0.0, 0.0, 0.0, 0.0)))
    assert validate_profile(replace(prof, control_latency_ms=150.0))


def test_compensate_command_removes_offset_and_directional_backlash() -> None:
    bias_rad = math.radians(0.5)
    bl_deg = 0.4
    prof = replace(
        default_arm_profile(),
        encoder_offset_rad=(0.0, bias_rad, 0.0, 0.0, 0.0, 0.0),
        backlash_deg=(0.0, bl_deg, 0.0, 0.0, 0.0, 0.0),
    )
    q_nom = (0.1, 0.2, 0.3, 0.4, 0.5, 0.01)
    q_pos = compensate_command(q_nom, (0, 1, 0, 0, 0, 0), prof)
    q_neg = compensate_command(q_nom, (0, -1, 0, 0, 0, 0), prof)
    q_zero = compensate_command(q_nom, (0, 0, 0, 0, 0, 0), prof)

    assert math.isclose(q_zero[1], 0.2 - bias_rad, abs_tol=1e-12)
    assert math.isclose(q_pos[1], 0.2 - bias_rad - 0.5 * math.radians(bl_deg), abs_tol=1e-12)
    assert math.isclose(q_neg[1], 0.2 - bias_rad + 0.5 * math.radians(bl_deg), abs_tol=1e-12)
    assert q_pos[0] == q_nom[0]


def test_update_residual_ewma_gating_clamping_and_safety_immutability() -> None:
    prof = default_arm_profile()
    # Ignored when unsettled or fault active
    assert update_residual_ewma(prof, (0.05,) * 6, settled=False, safety_fault_active=False) == prof
    assert update_residual_ewma(prof, (0.05,) * 6, settled=True, safety_fault_active=True) == prof

    # Step clamped to max_step_rad=0.01 and safety_ceilings preserved verbatim
    upd = update_residual_ewma(prof, (0.50, -0.02, 0.0, 0.0, 0.0, 0.0), settled=True, safety_fault_active=False, alpha=0.10, max_step_rad=0.01)
    assert math.isclose(upd.encoder_offset_rad[0], 0.01, abs_tol=1e-12)
    assert math.isclose(upd.encoder_offset_rad[1], -0.002, abs_tol=1e-12)
    assert upd.safety_ceilings == prof.safety_ceilings
    assert upd.safety_ceilings.max_jaw_force_n == HARD_MAX_JAW_FORCE_N


def test_classify_deviation_safety_priority_and_bands() -> None:
    prof = default_arm_profile()
    # Safety Guard always wins even when pose error is 0.0
    assert classify_deviation("chess_crowded_rank_pick_place", pose_err_mm=0.0, jaw_force_n=6.1, profile=prof)[0] == "SAFETY_STOP"
    assert classify_deviation("chess_crowded_rank_pick_place", pose_err_mm=0.0, belt_slip_deg=2.5, profile=prof)[0] == "SAFETY_STOP"
    assert classify_deviation("chess_crowded_rank_pick_place", pose_err_mm=0.0, j2_torque_nm=17.1, profile=prof)[0] == "SAFETY_STOP"

    assert classify_deviation("chess_crowded_rank_pick_place", pose_err_mm=1.2, neighbor_shift_mm=1.0, profile=prof)[0] == "ABSORB"
    assert classify_deviation("chess_crowded_rank_pick_place", pose_err_mm=3.0, neighbor_shift_mm=1.5, profile=prof)[0] == "COURSE_CORRECT"
    assert classify_deviation("chess_crowded_rank_pick_place", pose_err_mm=6.0, neighbor_shift_mm=0.5, profile=prof)[0] == "RESTART_OODA"
    assert classify_deviation("chess_crowded_rank_pick_place", pose_err_mm=1.0, neighbor_shift_mm=4.5, profile=prof)[0] == "RESTART_OODA"

    with pytest.raises(KeyError):
        classify_deviation("unknown_task", pose_err_mm=0.5, profile=prof)


def test_profile_json_round_trip() -> None:
    prof = replace(
        default_arm_profile(node_id="tx101-bench-01"),
        encoder_offset_rad=(0.001, -0.002, 0.003, 0.0, -0.004, 0.005),
        backlash_deg=(0.1, 0.2, 0.15, 0.25, 0.05, 0.0),
        jaw_asymmetry_mm=0.12,
        jaw_play_mm=0.08,
        control_latency_ms=16.0,
    )
    restored = profile_from_json(profile_to_json(prof))
    assert restored == prof
    assert validate_profile(restored) == []


def test_zero_slam_prelock_enforced_fail_closed() -> None:
    q = (0.1, -0.4, 0.5, 0.2, 0.0, 0.0)
    # Unenergized allows inspecting mismatch safely
    ok_off, _ = verify_zero_slam_prelock(q, (0.0,) * 6, brake_energized=False, torque_enabled=False)
    assert ok_off is True
    # Brake release or DRV8873H torque-on blocks mismatch > 0.005 rad
    ok_b, msg_b = verify_zero_slam_prelock(q, (0.1, -0.35, 0.5, 0.2, 0.0, 0.0), brake_energized=True, torque_enabled=False)
    assert ok_b is False and "zero_slam_block" in msg_b
    ok_t, msg_t = verify_zero_slam_prelock(q, (0.1, -0.4, 0.52, 0.2, 0.0, 0.0), brake_energized=False, torque_enabled=True)
    assert ok_t is False and "j3" in msg_t
    # Pre-locked target within tolerance passes
    ok_p, msg_p = verify_zero_slam_prelock(q, tuple(v + 0.003 for v in q), brake_energized=True, torque_enabled=True)
    assert ok_p is True and "prelocked_ok" in msg_p
    # Bad lengths / NaN fail closed
    assert verify_zero_slam_prelock((0.0,) * 5, (0.0,) * 6, brake_energized=False, torque_enabled=False)[0] is False
    assert verify_zero_slam_prelock((math.nan,) * 6, (0.0,) * 6, brake_energized=False, torque_enabled=False)[0] is False


def test_panel176_triage_sim_failure_guard() -> None:
    assert OBSERVATION_SOURCE_LABEL == "live sensed observations (REAL_COMPATIBLE)"
    r0 = triage_sim_failure("SOLVER_BUDGET", patch_count=1)
    assert r0["status"] == NO_SIM_SOLUTION_STATUS
    assert r0["allow_reobserve"] is True
    assert r0["requires_cold_rebuild"] is False

    r2 = triage_sim_failure("TWIN_ERROR", patch_count=MAX_INCREMENTAL_TWIN_PATCHES)
    assert r2["requires_cold_rebuild"] is True
    assert r2["allow_reobserve"] is True

    r_unsat = triage_sim_failure("TWIN_ERROR", patch_count=0, calibrated_unsat=True)
    assert r_unsat["allow_reobserve"] is False

    r_inf = triage_sim_failure("INFEASIBLE", patch_count=0)
    assert r_inf["allow_reobserve"] is False

    with pytest.raises(ValueError):
        triage_sim_failure("UNKNOWN_CAUSE")
    with pytest.raises(ValueError):
        triage_sim_failure("TWIN_ERROR", patch_count=-1)


def test_trial06_safe_park_and_pad_tare_guards() -> None:
    q_home = (0.0,) * 6
    # Pan off-home without vertical retract must FAIL closed
    ok_blk, msg_blk = verify_safe_park_transition((0.45, -0.2, 0.3, 0.0, 0.0, 0.0), q_home, z_retract_ok=False)
    assert ok_blk is False and "park_sweep_block" in msg_blk
    # Pan off-home WITH vertical retract passes
    ok_ret, _ = verify_safe_park_transition((0.45, -0.2, 0.3, 0.0, 0.0, 0.0), q_home, z_retract_ok=True)
    assert ok_ret is True
    # Pan near home passes even without extra retract
    ok_hm, _ = verify_safe_park_transition((0.08, -0.2, 0.3, 0.0, 0.0, 0.0), q_home, z_retract_ok=False)
    assert ok_hm is True
    # Bad lengths / NaN / negative tolerance fail closed
    assert verify_safe_park_transition((0.0,) * 5, q_home, z_retract_ok=True)[0] is False
    assert verify_safe_park_transition((math.nan,) * 6, q_home, z_retract_ok=True)[0] is False
    assert verify_safe_park_transition(q_home, q_home, pan_tol_rad=-0.1, z_retract_ok=True)[0] is False

    # Empty tape/pad self-friction (16.4% trial06 false trigger) rejected
    net0, hit0 = tare_pad_self_friction(0.164, 0.164, contact_margin=0.05)
    assert net0 == 0.0 and hit0 is False
    net1, hit1 = tare_pad_self_friction(0.19, 0.164, contact_margin=0.05)
    assert math.isclose(net1, 0.026, abs_tol=1e-6) and hit1 is False
    # True contact above baseline + margin triggers cleanly
    net2, hit2 = tare_pad_self_friction(0.28, 0.164, contact_margin=0.05)
    assert math.isclose(net2, 0.116, abs_tol=1e-6) and hit2 is True
    with pytest.raises(ValueError):
        tare_pad_self_friction(-0.1, 0.0)
    with pytest.raises(ValueError):
        tare_pad_self_friction(0.2, math.nan)


def test_interactive_probe_schema_alignment_and_fail_closed_promotion() -> None:
    sim_rec = build_interactive_probe_record(
        object_class="wegiel30_rook",
        jaw_width_at_current_knee_mm=23.6,
        touchdown_z_mm=24.2,
        cam_slip_tilt_deg=0.35,
        lift_onset_i_delta_a=0.21,
        is_physical_bench=False,
        g11_alpha_k_calibrated=True,
    )
    assert sim_rec["schema_version"] == TACTILE_SCHEMA_VERSION
    assert sim_rec["trust_tier"] == "T1_ESTIMATE"
    assert sim_rec["evidence_class"] == "SIM_SCREENING_ONLY"
    assert all(
        k in sim_rec
        for k in (
            "jaw_width_at_current_knee_mm",
            "touchdown_z_mm",
            "cam_slip_tilt_deg",
            "lift_onset_i_delta_a",
        )
    )
    assert all("LPS28DFW" not in s for s in sim_rec["sensors"])

    # Uncalibrated physical bench must NOT promote to T2_BENCH_VERIFIED
    uncal = build_interactive_probe_record(
        object_class="wegiel30_rook",
        jaw_width_at_current_knee_mm=23.6,
        touchdown_z_mm=24.2,
        cam_slip_tilt_deg=0.35,
        lift_onset_i_delta_a=0.21,
        is_physical_bench=True,
        g11_alpha_k_calibrated=False,
        include_lab_barometric=True,
    )
    assert uncal["trust_tier"] == "T1_ESTIMATE"
    assert TX101_LAB_BAROMETRIC_NOTE in uncal["sensors"]

    # Calibrated physical bench promotes cleanly
    cal = build_interactive_probe_record(
        object_class="wegiel30_rook",
        jaw_width_at_current_knee_mm=23.6,
        touchdown_z_mm=24.2,
        cam_slip_tilt_deg=0.35,
        lift_onset_i_delta_a=0.21,
        is_physical_bench=True,
        g11_alpha_k_calibrated=True,
    )
    assert cal["trust_tier"] == "T2_BENCH_VERIFIED"
    assert cal["evidence_class"] == "PHYSICAL_BENCH"

    with pytest.raises(ValueError):
        build_interactive_probe_record(
            object_class="  ",
            jaw_width_at_current_knee_mm=16.0,
            touchdown_z_mm=24.0,
            cam_slip_tilt_deg=0.1,
            lift_onset_i_delta_a=0.1,
        )
    with pytest.raises(ValueError):
        build_interactive_probe_record(
            object_class="pawn",
            jaw_width_at_current_knee_mm=-1.0,
            touchdown_z_mm=24.0,
            cam_slip_tilt_deg=0.1,
            lift_onset_i_delta_a=0.1,
        )

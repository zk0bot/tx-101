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
    SafetyCeilings,
    classify_deviation,
    compensate_command,
    default_arm_profile,
    profile_from_json,
    profile_to_json,
    update_residual_ewma,
    validate_profile,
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

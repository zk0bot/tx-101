# SPDX-License-Identifier: Apache-2.0
"""Tests for G12 harness-flex routing, wrist-cam & self-collision keep-out guard."""
from __future__ import annotations

import math

import pytest

from tx101_collision_audit import (
    is_pose_collision_safe,
    is_segment_collision_safe,
    plan_safe_retract,
    run_collision_audit,
)
from tx101_kinematics import planar_ik_3dof


def test_keepout_blocks_j2_harness_pinch_and_allows_nominal_tabletop_ik():
    ok, reason = is_pose_collision_safe(math.radians(85.0), 0.0, 0.0)
    assert not ok and reason == "j2_harness_base_pinch"

    # Standard tabletop pick (vertical straight-down at r=0.20, z=0.05) stays safe!
    sol = planar_ik_3dof(0.20, 0.05, 0.0, j4_max_deg=95.0, elbow_up=False)
    assert sol is not None
    ok_pick, _ = is_pose_collision_safe(*sol)
    assert ok_pick


def test_keepout_blocks_base_fold_in_at_j4_120deg():
    # Folded inward wrist + camera near base cylinder must be rejected
    ok, reason = is_pose_collision_safe(math.radians(24.5), math.radians(82.5), math.radians(108.8))
    assert not ok
    assert "base_keepout" in reason or "deck_clearance" in reason or "j2_" in reason


def test_mujoco_collision_audit_dramatically_reduced_by_keepout():
    pytest.importorskip("mujoco")
    raw = run_collision_audit(n_poses=800, seed=101, enforce_keepout=False, j4_max_deg=120.0)
    guarded = run_collision_audit(n_poses=800, seed=101, enforce_keepout=True, j4_max_deg=120.0)
    assert raw.poses_with_collision > 50
    assert guarded.n_evaluated >= 250
    # Pure-Python keep-out must slash non-adjacent harness/cam/base collisions dramatically (>90% reduction).
    assert guarded.collision_rate < 0.10 * raw.collision_rate


def test_plan_safe_retract_direct_and_invalid_goal():
    p_dir = plan_safe_retract((-0.2, -0.2, 0.2), (-0.35, -0.45, 0.2))
    assert p_dir.ok is True and p_dir.strategy == "direct"
    assert len(p_dir.waypoints) == 2

    p_bad = plan_safe_retract((-0.2, -0.2, 0.2), (1.2, 0.0, 0.0))
    assert p_bad.ok is False and p_bad.strategy == "invalid_goal"


def test_plan_safe_retract_routes_around_deck_and_escapes_violation():
    # Exact Sprint 24 case: start (1.0, 0.0, 0.0) violates deck clearance; monotonic lift escapes safely.
    q_start = (1.0, 0.0, 0.0)
    q_goal = (-0.2, -0.2, 0.2)
    assert is_segment_collision_safe(q_start, q_goal)[0] is False
    plan = plan_safe_retract(q_start, q_goal)
    assert plan.ok is True
    assert plan.strategy in ("escape_lift_then_direct", "escape_lift_then_transit")
    assert plan.waypoints[0] == q_start and plan.waypoints[-1] == q_goal
    # Every leg AFTER the escape lift must be 100% G12 collision-safe.
    for a, b in zip(plan.waypoints[1:-1], plan.waypoints[2:]):
        assert is_segment_collision_safe(a, b)[0] is True

    # Two safe poses whose straight-line midpoint clips deck must detour via safe transit.
    p_safe_a = (0.67, -0.96, 0.54)
    p_safe_b = (-0.21, -0.31, 1.97)
    assert is_pose_collision_safe(*p_safe_a)[0] is True
    assert is_pose_collision_safe(*p_safe_b)[0] is True
    assert is_segment_collision_safe(p_safe_a, p_safe_b)[0] is False
    detour = plan_safe_retract(p_safe_a, p_safe_b)
    assert detour.ok is True and detour.strategy == "retract_via_transit"
    for a, b in zip(detour.waypoints[:-1], detour.waypoints[1:]):
        assert is_segment_collision_safe(a, b)[0] is True

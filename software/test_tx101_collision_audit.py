# SPDX-License-Identifier: Apache-2.0
"""Tests for G12 harness-flex routing, wrist-cam & self-collision keep-out guard."""
from __future__ import annotations

import math

import pytest

from tx101_collision_audit import is_pose_collision_safe, run_collision_audit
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

# SPDX-License-Identifier: Apache-2.0
"""Tests for TX-101 MuJoCo 4.2.0 pick-place & soft-close chaos benchmark."""
from __future__ import annotations

import pytest

from tx101_grasp_benchmark import (
    run_mujoco_pick_place_benchmark,
    run_soft_close_chaos_benchmark,
)


def test_soft_close_chaos_benchmark_beats_baro_only():
    res = run_soft_close_chaos_benchmark(n_trials_per_class=40, seed=19)
    assert res.piezo_classification_accuracy >= 0.90
    assert res.piezo_soft_crush_avoidance_rate == 1.0
    # Piezo-gated stop keeps rigid & soft peaks dramatically below barometric-lag stopping.
    assert res.piezo_soft_peak_force_max_n < res.baro_only_soft_peak_force_max_n
    assert res.piezo_rigid_peak_force_max_n < res.baro_only_rigid_peak_force_max_n


def test_mujoco_pick_place_chaos_benchmark():
    pytest.importorskip("mujoco")
    res = run_mujoco_pick_place_benchmark(n_trials=9, seed=101)
    assert res.nan_count == 0
    assert res.ik_success_rate >= 0.75
    assert res.tracking_pass_rate >= 0.85
    assert res.max_abs_motor_current_a <= 3.05
    assert res.slip_detect_rate == 1.0
    assert res.slip_max_detect_ticks <= 1

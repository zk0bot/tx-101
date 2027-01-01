#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Deterministic unit & adversarial tests for the Concept C-Rev2.11 Tolerance Stack-Up Audit."""
from __future__ import annotations

import copy
import json
import math
from pathlib import Path

import pytest

from tx101_concept_c_rev211_tolerance_stackup import (
    OUT_JSON,
    OUT_MD,
    _deflected_belt_length_mm,
    _linear_stack,
    _open_belt_pitch_mm,
    _solve_idler_z_mm,
    build_tolerance_stackup,
    render_markdown,
    verify_stackup_invariants,
)


def test_tolerance_stackup_matches_committed_json_and_md():
    fresh = build_tolerance_stackup()
    inv = verify_stackup_invariants(fresh)
    assert inv["passed"] is True, f"Invariants failed: {inv}"
    assert inv["checks_passed"] == inv["checks_total"] == 8

    committed_json = json.loads(OUT_JSON.read_text(encoding="utf-8"))
    assert committed_json == fresh
    assert OUT_MD.read_text(encoding="utf-8") == render_markdown(fresh, inv)

    md_text = OUT_MD.read_text(encoding="utf-8")
    assert "SIM_SCREENING_ONLY" in md_text
    assert "G2–G15 OPEN" in md_text
    assert "stage2_full_metal_ready = false" in md_text
    assert "G6_CAD_ACTION_REQUIRED" in md_text
    assert "$" not in md_text


def test_belt_idler_solver_roundtrip_and_monotonicity():
    r1 = 24.0 * 3.0 / (2.0 * math.pi)
    r2 = 44.0 * 3.0 / (2.0 * math.pi)
    open_nom = _open_belt_pitch_mm(161.30, r1, r2)
    assert abs(open_nom - 425.166) < 0.01

    # Round-trip inversion accuracy < 1e-6 mm across all 5 corner cases
    corners = [
        (161.30, 426.00),
        (161.30, 425.50),
        (161.30, 426.50),
        (161.35, 425.50),
        (161.25, 426.50),
    ]
    z_vals = []
    for c_mm, b_mm in corners:
        z_sol = _solve_idler_z_mm(b_mm, c_mm, r1, r2, 115.0, 9.0)
        reconstructed = _deflected_belt_length_mm(c_mm, r1, r2, 115.0, z_sol, 9.0)
        assert abs(reconstructed - b_mm) < 1e-6, f"Round-trip drift {reconstructed - b_mm}"
        z_vals.append(z_sol)

    z_nom, z_short, z_long, z_wc_tight, z_wc_loose = z_vals
    assert z_wc_loose < z_long < z_nom < z_short < z_wc_tight
    assert abs(z_nom - 17.067) < 0.01
    assert abs(z_short - 18.578) < 0.01
    assert abs(z_long - 15.739) < 0.01


def test_linear_stack_negative_paths_and_invariant_mutation_rejection():
    # 1. Negative path: WC fails while RSS still passes
    marginal = _linear_stack(
        "NEG_WC_FAIL_RSS_PASS",
        "Test",
        [("a", +1.0, 10.0 - 0.10, 10.0 + 0.10), ("b", -1.0, 10.0 - 0.10, 10.0 + 0.10)],
        req_min_mm=-0.16,
        req_max_mm=0.16,
        units_note="test",
        g6_note="test",
    )
    assert marginal["wc_pass"] is False
    assert marginal["rss_pass"] is True
    assert marginal["status"] == "G6_CAD_ACTION_REQUIRED"

    # 2. Negative path: both WC and RSS fail
    broken = _linear_stack(
        "NEG_BOTH_FAIL",
        "Test",
        [("a", +1.0, 9.0, 9.2), ("b", -1.0, 10.0, 10.2)],
        req_min_mm=0.0,
        req_max_mm=1.0,
        units_note="test",
        g6_note="test",
    )
    assert broken["wc_pass"] is False
    assert broken["rss_pass"] is False
    assert broken["status"] == "G6_CAD_ACTION_REQUIRED"

    # 3. Invalid inverted bounds raise ValueError
    with pytest.raises(ValueError):
        _linear_stack("BAD_BOUNDS", "Test", [("x", +1.0, 5.0, 4.0)], 0.0, 1.0, "test", "test")

    # 4. Invariant verifier rejects tampered honesty fence or currency leak
    tampered = copy.deepcopy(build_tolerance_stackup())
    tampered["stage2_full_metal_ready"] = True
    assert verify_stackup_invariants(tampered)["passed"] is False

    tampered_price = copy.deepcopy(build_tolerance_stackup())
    tampered_price["belt_and_idler_nonlinear_stack"]["g6_action_note"] += " ($99)"
    assert verify_stackup_invariants(tampered_price)["passed"] is False

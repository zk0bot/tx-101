#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Parity and physics-bounds tests for Stage-2 Concept C-Rev2.11 tolerance stack-up audit."""
from __future__ import annotations

import json
import re
import sys
from pathlib import Path

SOFT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SOFT_DIR.parent
if str(SOFT_DIR) not in sys.path:
    sys.path.insert(0, str(SOFT_DIR))

import tx101_concept_c_rev211_tolerance_stackup as TS  # noqa: E402


def test_tolerance_stackup_invariants_and_json_md_parity() -> None:
    audit = TS.build_tolerance_stackup()
    inv = TS.verify_stackup_invariants(audit)
    assert inv["passed"] is True and inv["checks_passed"] == inv["checks_total"] == 8

    saved_json = json.loads(TS.OUT_JSON.read_text(encoding="utf-8"))
    assert saved_json == audit
    saved_md = TS.OUT_MD.read_text(encoding="utf-8")
    assert saved_md == TS.render_markdown(audit, inv)
    assert "$" not in saved_md
    assert "SIM_SCREENING_ONLY" in saved_md and "G2–G15 OPEN" in saved_md
    assert "stage2_full_metal_ready = false" in saved_md

    links = re.findall(r"\]\(([^)]+)\)", saved_md)
    assert len(links) >= 6
    for rel in links:
        assert not rel.startswith(("http://", "https://", "/")), f"Unexpected external/abs link: {rel}"
        assert (TS.OUT_MD.parent / rel.split("#")[0]).resolve().exists(), f"Broken link: {rel}"


def test_belt_solver_monotonicity_and_open_pitch_accuracy() -> None:
    # Exact analytical open pitch at C = 161.30 mm (24T -> 44T, 3 mm pitch) must match 425.166 mm
    r1 = 24.0 * 3.0 / (2.0 * 3.141592653589793)
    r2 = 44.0 * 3.0 / (2.0 * 3.141592653589793)
    open_p = TS._open_belt_pitch_mm(161.30, r1, r2)
    assert abs(open_p - 425.166) < 0.002

    # Deeper roller deflection (smaller z_i) MUST strictly increase deflected belt length
    l_hi = TS._deflected_belt_length_mm(161.30, r1, r2, 115.0, 18.5, 9.0)
    l_lo = TS._deflected_belt_length_mm(161.30, r1, r2, 115.0, 15.8, 9.0)
    assert l_lo > l_hi > open_p

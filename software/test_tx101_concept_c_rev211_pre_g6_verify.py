#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Live OpenCASCADE parity test for the Stage-2 Concept C-Rev2.11 Pre-G6 CAD revision verifier."""
from __future__ import annotations

import copy
import importlib.util
import json
import sys
from pathlib import Path

import pytest

HAS_B123D = importlib.util.find_spec("build123d") is not None
REPO_ROOT = Path(__file__).resolve().parent.parent
CAD_DIR = REPO_ROOT / "cad"


@pytest.mark.skipif(not HAS_B123D, reason="build123d not installed")
def test_pre_g6_occt_verification_matches_committed_json_and_md():
    if str(CAD_DIR) not in sys.path:
        sys.path.insert(0, str(CAD_DIR))
    import tx101_concept_c_rev211_pre_g6_verify as PG6

    fresh = PG6.run_pre_g6_verification()
    inv = PG6.verify_pre_g6_invariants(fresh)
    assert inv["passed"] is True, f"Invariants failed: {inv}"
    assert inv["checks_passed"] == inv["checks_total"] == 5

    committed = json.loads(PG6.OUT_JSON.read_text(encoding="utf-8"))
    assert committed == fresh
    assert PG6.OUT_MD.read_text(encoding="utf-8") == PG6.render_markdown(fresh, inv)

    # Negative-path mutation check: non-zero clash or tampered honesty fence must fail invariants
    tampered = copy.deepcopy(fresh)
    tampered["revisions"]["S3"]["q3_rom_max_clash_mm3"] = 0.01
    assert PG6.verify_pre_g6_invariants(tampered)["passed"] is False

    tampered_fence = copy.deepcopy(fresh)
    tampered_fence["stage2_full_metal_ready"] = True
    assert PG6.verify_pre_g6_invariants(tampered_fence)["passed"] is False

#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Pure-Python + Live OpenCASCADE parity tests for the Stage-2 Concept C-Rev2.11 Pre-G6 CAD verifier."""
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
OUT_JSON = REPO_ROOT / "docs" / "concept_c_rev211_pre_g6_cad_verification.json"
OUT_MD = REPO_ROOT / "docs" / "concept_c_rev211_pre_g6_cad_verification.md"


def test_committed_pre_g6_json_and_md_pure_python_invariants():
    """Always-on pure-Python verification (never skipped when build123d is absent)."""
    committed = json.loads(OUT_JSON.read_text(encoding="utf-8"))
    md_text = OUT_MD.read_text(encoding="utf-8")

    assert committed["schema"] == "tx101_stage2_pre_g6_cad_verification_v2"
    assert committed["variant"] == "c_rev211"
    assert committed["status"] == "SIM_SCREENING_ONLY"
    assert committed["open_gates"] == "G2-G15 OPEN"
    assert committed["stage2_full_metal_ready"] is False
    assert committed["stage1_founder_hold_zero_spend"] is True
    assert committed["zero_fabricated_quotes"] is True
    assert committed["frozen_round11_r2_cad_untouched"] is True
    assert committed["all_3_pre_g6_revisions_verified_zero_clash"] is True
    assert "$" not in json.dumps(committed)

    r1 = committed["revisions"]["S4B_1"]
    r2 = committed["revisions"]["S4B_2"]
    r3 = committed["revisions"]["S3"]
    disc = r3["live_occt_rom_discovery"]

    assert r1["frozen_total_clash_mm3"] > 140.0 and r1["revised_total_clash_mm3"] == 0.0
    assert all(v == 0.0 for v in r1["adjacent_part_clashes_mm3"].values())
    assert r2["frozen_total_clash_mm3"] > 10.0 and r2["rejected_unflanged_684zz_flush_bcap_clash_mm3"] > 1.5
    assert r2["revised_total_clash_mm3"] == 0.0 and r2["flush_bolted_assembly_checked"] is True
    assert r2["revised_grip_body_rear_is_valid"] is True
    assert r2["integral_pom_shoulders_mm"]["Z_0.0mm_pos_x"] >= 0.70
    assert r2["integral_pom_shoulders_mm"]["Z_13.6mm_pos_x"] >= 1.00
    assert r2["integral_pom_shoulders_mm"]["Z_28.0mm_neg_x_step"] >= 0.50
    assert r2["per_shaft_3d_statics_at_10p7n_per_jaw"]["Z_28.0mm_F684ZZ_cantilevered_bevel"]["static_fos_c0r_225n"] >= 2.50
    assert disc["trimmed_exact_frozen_shells_no_radius_drift"] is True
    assert disc["max_internal_fore_clash_mm3"] == 0.0
    assert disc["exact_min_3d_euclidean_clearance_mm"] > 0.70
    assert disc["f_shell_lo_min_3d_euclidean_clearance_mm"] > 10.0
    assert r3["dense_1deg_sweep_angles_checked"] == 231 and r3["dense_1deg_sweep_max_clash_mm3"] == 0.0
    assert "MR74ZZ" in md_text and "F684ZZ" in md_text and "231" in md_text and "SIM_SCREENING_ONLY" in md_text


@pytest.mark.skipif(not HAS_B123D, reason="build123d not installed")
def test_pre_g6_occt_verification_matches_committed_json_and_md():
    if str(CAD_DIR) not in sys.path:
        sys.path.insert(0, str(CAD_DIR))
    import tx101_concept_c_rev211_pre_g6_verify as PG6

    fresh = PG6.run_pre_g6_verification()
    inv = PG6.verify_pre_g6_invariants(fresh)
    assert inv["passed"] is True, f"Invariants failed: {inv}"
    assert inv["checks_passed"] == inv["checks_total"] == 8

    committed = json.loads(PG6.OUT_JSON.read_text(encoding="utf-8"))
    assert committed == fresh
    assert PG6.OUT_MD.read_text(encoding="utf-8") == PG6.render_markdown(fresh, inv)

    # Negative-path mutation checks: internal fore clash, flush S4B_2 clash, ROM clash, or tampered fence must fail
    for mut_fn in (
        lambda d: d["revisions"]["S3"]["live_occt_rom_discovery"].__setitem__("max_internal_fore_clash_mm3", 0.01),
        lambda d: d["revisions"]["S4B_2"].__setitem__("revised_total_clash_mm3", 0.01),
        lambda d: d["revisions"]["S3"].__setitem__("dense_1deg_sweep_max_clash_mm3", 0.01),
        lambda d: d.__setitem__("stage2_full_metal_ready", True),
    ):
        tampered = copy.deepcopy(fresh)
        mut_fn(tampered)
        assert PG6.verify_pre_g6_invariants(tampered)["passed"] is False

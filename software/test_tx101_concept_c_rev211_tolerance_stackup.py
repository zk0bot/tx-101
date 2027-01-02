#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Deterministic unit & adversarial tests for the Concept C-Rev2.11 Tolerance Stack-Up Audit."""
from __future__ import annotations

import copy
import json
import math
import re
import shutil
import subprocess

import pytest

from tx101_concept_c_rev211_tolerance_stackup import (
    OUT_JSON,
    OUT_MD,
    _deflected_belt_length_mm,
    _linear_stack,
    _open_belt_pitch_mm,
    _solve_idler_z_mm,
    _z_tangent_mm,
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


def test_belt_idler_solver_zero_deflection_boundary_roundtrip_and_monotonicity():
    r1 = 24.0 * 3.0 / (2.0 * math.pi)
    r2 = 44.0 * 3.0 / (2.0 * math.pi)
    open_nom = _open_belt_pitch_mm(161.30, r1, r2)
    assert abs(open_nom - 425.1655) < 1e-3

    # Non-circular physical boundary check: at exact zero-wrap z_tangent, deflected length MUST equal open_pitch
    z_tan = _z_tangent_mm(161.30, r1, r2, 115.0, 9.0)
    l_tan = _deflected_belt_length_mm(161.30, r1, r2, 115.0, z_tan - 1e-9, 9.0)
    assert abs(l_tan - open_nom) < 1e-9, f"Zero-deflection tangent discontinuity: {l_tan - open_nom}"

    # Every deflected idler position below z_tangent must strictly exceed open_pitch
    for zi_probe in (12.0, 17.0, 20.927, 24.328, 27.5):
        assert _deflected_belt_length_mm(161.30, r1, r2, 115.0, zi_probe, 9.0) > open_nom

    # Negative-slack unmountable belt must raise ValueError (never return a spurious root)
    with pytest.raises(ValueError):
        _solve_idler_z_mm(425.10, 161.30, r1, r2, 115.0, 9.0)

    # Round-trip inversion accuracy < 1e-6 mm across all 5 exact corner cases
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
    assert z_wc_loose < z_long < z_nom < z_short < z_wc_tight < z_tan
    assert abs(z_nom - 20.927) < 0.01
    assert abs(z_short - 23.585) < 0.01
    assert abs(z_long - 19.016) < 0.01
    assert abs(z_wc_tight - 24.328) < 0.01
    assert abs(z_wc_loose - 18.687) < 0.01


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


def test_bom_explorer_tab6_stackup_and_js_solver_parity():
    html_path = OUT_JSON.parent.parent / "tools" / "rev211-bom-explorer" / "index.html"
    html = html_path.read_text(encoding="utf-8")
    assert "http://" not in html.lower() and "https://" not in html.lower()
    assert 'data-tab="stackup"' in html
    assert 'id="tab-stackup"' in html

    # Verify embedded STACKUP JSON matches committed docs/concept_c_rev211_tolerance_stackup.json bit-for-bit
    m_json = re.search(r"const STACKUP = (\{.*?\});", html)
    assert m_json is not None, "Missing embedded STACKUP JSON in BOM explorer"
    embedded = json.loads(m_json.group(1))
    committed = json.loads(OUT_JSON.read_text(encoding="utf-8"))
    assert embedded == committed

    node = shutil.which("node")
    if node is None:
        pytest.skip("node not installed; skipping JS solver parity check")

    m_script = re.search(r"<script>([\s\S]*)</script>", html)
    assert m_script is not None
    script_text = m_script.group(1)
    m_funcs = re.search(
        r"(const S3_R1 =[\s\S]*?function evaluateS3Point\([\s\S]*?\n    \})",
        script_text,
    )
    assert m_funcs is not None, "Could not extract S3 JS solver block"
    m_csv = re.search(r"(function csvCell\([\s\S]*?\n    \})", script_text)
    assert m_csv is not None, "Could not extract csvCell helper"

    probe_js = (
        f"const STACKUP = {json.dumps(committed)};\n"
        + m_csv.group(1)
        + "\n"
        + m_funcs.group(1)
        + "\n"
        + """
const cases = [
  ["nominal_g6", 426.00, 161.30, 24.80, 0.20, 29.80],
  ["belt_short_cd_nominal", 425.50, 161.30, 24.80, 0.20, 29.80],
  ["belt_long_cd_nominal", 426.50, 161.30, 24.80, 0.20, 29.80],
  ["wc_tight_frozen", 425.50, 161.35, 18.70, 0.20, 19.00],
  ["wc_tight_g6", 425.50, 161.35, 24.80, 0.20, 29.80],
  ["wc_loose_g6", 426.50, 161.25, 24.80, 0.20, 29.80],
  ["loose_below_slot", 426.80, 161.20, 24.80, 0.20, 29.80],
  ["tight_above_slot", 425.45, 161.35, 26.00, 0.20, 32.00],
  ["boss_only_fail", 425.50, 161.35, 24.80, 0.20, 28.00],
  ["unmountable", 425.10, 161.35, 24.80, 0.20, 29.80]
];
const out = { cases: {}, csv_formula_test: [csvCell("+/-0.20 mm"), csvCell(-0.104), csvCell("=SUM(A1)")] };
for (const [name, b, c, st, tol, brk] of cases) {
  out.cases[name] = evaluateS3Point(b, c, st, tol, brk);
}
console.log(JSON.stringify(out));
"""
    )
    proc = subprocess.run([node, "-e", probe_js], capture_output=True, text=True, check=True)
    payload = json.loads(proc.stdout)
    js_res = payload["cases"]

    # CSV formula injection neutralization on strings (not numbers)
    assert payload["csv_formula_test"] == ['"\'+/-0.20 mm"', '"-0.104"', '"\'=SUM(A1)"']

    # Direct < 1e-4 mm parity against unrounded Python solver across all 5 exact corners
    r1 = 24.0 * 3.0 / (2.0 * math.pi)
    r2 = 44.0 * 3.0 / (2.0 * math.pi)
    for js_key, c_mm, b_mm in (
        ("nominal_g6", 161.30, 426.00),
        ("belt_short_cd_nominal", 161.30, 425.50),
        ("belt_long_cd_nominal", 161.30, 426.50),
        ("wc_tight_frozen", 161.35, 425.50),
        ("wc_loose_g6", 161.25, 426.50),
    ):
        py_open = _open_belt_pitch_mm(c_mm, r1, r2)
        py_zi = _solve_idler_z_mm(b_mm, c_mm, r1, r2, 115.0, 9.0)
        assert abs(js_res[js_key]["open_pitch_mm"] - py_open) < 1e-4
        assert abs(js_res[js_key]["zi_mm"] - py_zi) < 1e-4

    bs = committed["belt_and_idler_nonlinear_stack"]
    # Nominal + G6 guard passes cleanly
    assert js_res["nominal_g6"]["clears_all"] is True
    assert js_res["nominal_g6"]["slot_fits"] is True
    assert js_res["nominal_g6"]["failed_reasons"] == []

    # Frozen guard fails wall, axle slot, and top boss cleanly
    assert js_res["wc_tight_frozen"]["mountable"] is True
    assert js_res["wc_tight_frozen"]["clears_all"] is False
    assert abs(js_res["wc_tight_frozen"]["axle_wc_mm"] - bs["wc_tight_axle_clearance_with_pcabs_tol_mm"]) < 1e-3
    assert "Blister Wall" in js_res["wc_tight_frozen"]["failed_reasons"]
    assert "-Y Axle Slot" in js_res["wc_tight_frozen"]["failed_reasons"]
    assert "Top M5 Boss" in js_res["wc_tight_frozen"]["failed_reasons"]

    # G6 revised guard passes all constraints at both WC tight & WC loose
    assert js_res["wc_tight_g6"]["clears_all"] is True
    assert js_res["wc_tight_g6"]["slot_fits"] is True
    assert abs(js_res["wc_tight_g6"]["axle_wc_mm"] - bs["g6_revised_wc_axle_clearance_with_pcabs_tol_mm"]) < 1e-3
    assert abs(js_res["wc_tight_g6"]["boss_wc_mm"] - bs["g6_revised_wc_top_boss_clearance_with_pcabs_tol_mm"]) < 1e-3
    assert js_res["wc_loose_g6"]["clears_all"] is True
    assert js_res["wc_loose_g6"]["slot_fits"] is True

    # Distinct failure diagnostics for loose-out-of-slot, tight-out-of-slot, boss-only, and unmountable
    assert js_res["loose_below_slot"]["clears_all"] is True
    assert js_res["loose_below_slot"]["slot_fits"] is False
    assert js_res["loose_below_slot"]["failed_reasons"] == ["Bracket Slot (< 18.60 mm)"]

    assert js_res["tight_above_slot"]["clears_all"] is True
    assert js_res["tight_above_slot"]["slot_fits"] is False
    assert js_res["tight_above_slot"]["failed_reasons"] == ["Bracket Slot (> 24.40 mm)"]

    assert js_res["boss_only_fail"]["slot_fits"] is True
    assert js_res["boss_only_fail"]["failed_reasons"] == ["Top M5 Boss"]

    assert js_res["unmountable"]["mountable"] is False
    assert js_res["unmountable"]["failed_reasons"] == ["Unmountable (Belt <= Open Pitch)"]

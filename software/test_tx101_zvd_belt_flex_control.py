#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Regression & physics-anchor parity tests for Stage-2B ZVD & belt-flex control study."""
from __future__ import annotations

import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
SOFT_DIR = REPO_ROOT / "software"
DOCS_DIR = REPO_ROOT / "docs"
SIM_DIR = REPO_ROOT / "simulation"

if str(SOFT_DIR) not in sys.path:
    sys.path.insert(0, str(SOFT_DIR))

import tx101_zvd_belt_flex_control as ZVD  # noqa: E402


def test_zvd_shaper_analytical_properties_and_input_validation() -> None:
    sh = ZVD.design_zvd_shaper(7.161, 0.06)
    assert len(sh.amplitudes) == 3 and len(sh.times_s) == 3
    assert all(a > 0.0 for a in sh.amplitudes)
    assert abs(sum(sh.amplitudes) - 1.0) < 1e-12
    assert sh.times_s[0] == 0.0
    assert abs(sh.times_s[2] - 2.0 * sh.times_s[1]) < 1e-12
    assert sh.residual_vibration_pct(7.161, 0.06) < 1e-9
    # Verify discrete linear-split kernel preserves unity gain & non-negativity
    ker = sh.discrete_kernel(0.001)
    assert np.all(ker >= 0.0)
    assert abs(float(np.sum(ker)) - 1.0) < 1e-12
    # Verify pad_value=0.0 gives exact A1*step at t=0 (zero false pre-t=0 acceleration bleed)
    step_sig = np.ones(300, dtype=float) * 5.0
    conv_zero = ZVD.convolve_zvd_signal(step_sig, sh, 0.001, pad_value=0.0)
    assert abs(conv_zero[0] - sh.amplitudes[0] * 5.0) < 1e-12
    assert abs(conv_zero[-1] - 5.0) < 1e-12

    with pytest.raises(ValueError):
        ZVD.design_zvd_shaper(0.0, 0.06)
    with pytest.raises(ValueError):
        ZVD.design_zvd_shaper(7.0, -0.01)
    with pytest.raises(ValueError):
        ZVD.design_zvd_shaper(7.0, 1.0)


def test_zvd_study_ssot_anchors_and_bit_exact_parity() -> None:
    # 1. Cross-check physics & commissioning anchors against committed SSOT JSONs
    phys = json.loads((SIM_DIR / "concept_c_rev211_physics_results.json").read_text(encoding="utf-8"))
    comm = json.loads((DOCS_DIR / "concept_c_rev211_commissioning_contract.json").read_text(encoding="utf-8"))
    harn = json.loads((DOCS_DIR / "concept_c_rev211_harness_and_umbilical_spec.json").read_text(encoding="utf-8"))

    sa = phys["static_and_safety_audit"]
    assert math.isclose(ZVD.FULL_REACH_MM, sa["full_reach_mm"], abs_tol=1e-6)
    assert math.isclose(ZVD.HOT_CAPS_NM["J1"], sa["j1_cont_rating_nm"], abs_tol=1e-6)
    assert math.isclose(ZVD.HOT_CAPS_NM["J2"], sa["j2_cont_hot_65c_amb_nm"], abs_tol=1e-6)
    assert math.isclose(ZVD.HOT_CAPS_NM["J3"], sa["j3_cont_hot_65c_amb_nm"], abs_tol=1e-6)
    assert math.isclose(ZVD.GRAV_500G_NM["J2"], sa["worst_case_j2_coupled_drive_500g_nm"], abs_tol=1e-6)
    assert math.isclose(ZVD.GRAV_500G_NM["J3"], sa["worst_case_j3_drive_500g_nm"], abs_tol=1e-6)
    # Cross-check exact 0 g coupled gravity constants against 500 g screening torques
    exp_j2_0g = sa["worst_case_j2_coupled_drive_500g_nm"] - (
        0.5 * 9.81 * ZVD.J2_TCP_LEVER_M - ZVD.COAX_C * 0.5 * 9.81 * ZVD.J3_TCP_LEVER_M
    )
    exp_j3_0g = sa["worst_case_j3_drive_500g_nm"] - 0.5 * 9.81 * ZVD.J3_TCP_LEVER_M
    assert math.isclose(ZVD.GRAV_0G_NM["J2"], exp_j2_0g, abs_tol=0.002)
    assert math.isclose(ZVD.GRAV_0G_NM["J3"], exp_j3_0g, abs_tol=0.002)
    assert math.isclose(
        ZVD.MUJOCO_LINK_INERTIAS_KGM2["J1_base_full"]["outstretched_500g"],
        sa["m11_j1_inertia_with_500g_kgm2"],
        abs_tol=1e-6,
    )
    assert math.isclose(
        ZVD.SLIP_OBSERVER_TRIP_DEG,
        comm["safety_supervision_and_brakes"]["coaxial_slip_observer_trip_deg"],
        abs_tol=1e-6,
    )
    assert harn["rs485_2mbaud_1khz_audit"]["active_4_encoder_bus"]["passes_80pct_budget"] is True
    assert harn["rs485_2mbaud_1khz_audit"]["expansion_6_encoder_bus"]["passes_80pct_budget"] is True

    # 2. Verify study passes all 8/8 invariants and preserves honesty fences
    res = ZVD.run_zvd_belt_flex_study()
    assert res["status"] == "SIM_SCREENING_ONLY"
    assert res["open_gates"] == "G2-G15 OPEN"
    assert res["stage2_full_metal_ready"] is False
    assert res["frozen_cad_modified"] is False
    assert "BENCH_TBD" in res["empirical_stiffness_and_damping_status"]
    assert res["all_invariants_pass"] is True
    assert all(res["invariants"].values())

    # 3. Verify committed JSON & MD match generator bit-for-bit via CLI --check
    chk = subprocess.run(
        [sys.executable, str(SOFT_DIR / "tx101_zvd_belt_flex_control.py"), "--check"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert chk.returncode == 0, f"--check failed:\n{chk.stdout}\n{chk.stderr}"
    saved = json.loads((DOCS_DIR / "concept_c_rev211_zvd_belt_flex_study.json").read_text(encoding="utf-8"))
    assert saved == res

    # 4. Anti-drift cross-file check: README.md & release_index.md must quote exact live JSON numbers
    cb = res["core_benchmarks"]
    red_j3 = 100.0 * (
        1.0
        - cb["j3_500g_sls_trap_zvd_plus_belt_ff_amt21"]["residual_vib_tcp_pk2pk_mm"]
        / cb["j3_500g_sls_trap_baseline_unshaped_motor_pd"]["residual_vib_tcp_pk2pk_mm"]
    )
    red_j2 = 100.0 * (
        1.0
        - cb["j2_500g_sls_trap_zvd_plus_belt_ff_amt21"]["residual_vib_tcp_pk2pk_mm"]
        / cb["j2_500g_sls_trap_baseline_unshaped_motor_pd"]["residual_vib_tcp_pk2pk_mm"]
    )
    k_floor = res["physics_anchors"]["min_j3_belt_stiffness_for_0p7deg_sto_margin_nm_rad"]
    expected_ring_tok = f"{red_j3:.1f}% J3 / {red_j2:.1f}% J2"
    expected_k_tok = f"{k_floor:.1f} N·m/rad"
    for doc_path in (REPO_ROOT / "README.md", DOCS_DIR / "concept_c_rev211_release_index.md"):
        txt = doc_path.read_text(encoding="utf-8")
        assert expected_ring_tok in txt, f"{doc_path.name} missing {expected_ring_tok!r}"
        assert expected_k_tok in txt, f"{doc_path.name} missing {expected_k_tok!r}"

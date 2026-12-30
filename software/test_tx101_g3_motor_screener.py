#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Unit tests for physics-based G3 motor & G2 brake screener."""
from __future__ import annotations

import json
import sys
from pathlib import Path

SOFTWARE_DIR = Path(__file__).resolve().parent
REPO_ROOT = SOFTWARE_DIR.parent
if str(SOFTWARE_DIR) not in sys.path:
    sys.path.insert(0, str(SOFTWARE_DIR))

from tx101_g3_motor_screener import (  # noqa: E402
    build_screening_matrix,
    screen_g2_brake,
    screen_g3_motor,
)


def test_real_catalog_eliminations_and_top_candidates() -> None:
    matrix = build_screening_matrix()
    by_id = {r["id"]: r for r in matrix["g3_motors"]}

    for elim in (
        "anaheim_bdpg36_57_r14",
        "anaheim_bdpg45_68_r14",
        "robotshop_42pg_775_13_24v",
        "superdroid_ig52_02_24v",
        "pittman_14203s009",
    ):
        assert by_id[elim]["verdict"].startswith("ELIMINATED"), f"{elim} should be eliminated"

    assert by_id["superdroid_ig42_24v"]["verdict"] == "BRANCH_BC_ONLY"
    assert by_id["bodine_24a4_60p_7403"]["verdict"] == "OEM_VOLUME_ONLY"
    assert by_id["groschopp_pm6013_pl52"]["verdict"] == "MASS_WATCH_RFQ"

    for top in ("anaheim_bdpg60_110_r15", "anaheim_bdpg60_110_r13"):
        row = by_id[top]
        assert row["verdict"] == "TOP_RFQ_CANDIDATE"
        assert row["t1_3a_nm"] >= 6.0
        assert row["tau_gb_cont_nm"] >= 1.35
        assert "TURRET_MASS_WATCH" in row["watches"]
        assert "REAR_SHAFT_RFQ_REQUIRED" in row["watches"]


def test_synthetic_physics_gates_not_hardcoded() -> None:
    low_power = screen_g3_motor({
        "id": "synth_weak",
        "model": "Synthetic Weak",
        "vendor": "Test",
        "n_plan": 14.0,
        "rpm_nl_bare": 3000.0,
        "kt_nm_per_a": 0.070,
        "tau_gb_cont_nm": 0.40,
        "tau_gb_peak_nm": 1.10,
        "i_rated_a": 0.8,
        "i_no_load_a": 0.2,
        "mass_kg": 0.5,
        "rear_shaft": "stock",
    })
    assert low_power["verdict"] == "ELIMINATED_UNDERTORQUE"

    low_kt = screen_g3_motor({
        "id": "synth_low_kt",
        "model": "Synthetic High-RPM",
        "vendor": "Test",
        "n_plan": 13.0,
        "rpm_nl_bare": 9000.0,
        "kt_nm_per_a": None,
        "tau_gb_cont_nm": 2.5,
        "tau_gb_peak_nm": 6.0,
        "i_rated_a": 9.0,
        "i_no_load_a": 0.6,
        "i_stall_a": 22.0,
        "mass_kg": 0.6,
        "rear_shaft": "stock",
    })
    assert low_kt["verdict"] == "ELIMINATED_LOW_KT_HIGH_CURRENT"
    assert low_kt["t1_3a_nm"] < 6.0


def test_g2_non_pm_brake_binding_gate() -> None:
    pm_brake = screen_g2_brake({
        "id": "synth_pm_brake",
        "model": "Bad PM Brake",
        "non_pm": False,
        "static_torque_nm": 0.35,
        "power_w": 5.0,
        "bore_mm": "6",
        "t_eng_ms": 10.0,
    })
    assert pm_brake["verdict"] == "REJECTED"
    assert "REJECTED_PM_BRAKE_NON_PM_BINDING" in pm_brake["hard_fails"]


def test_saved_screening_matrix_matches_runtime() -> None:
    p = REPO_ROOT / "docs" / "g3_g2_screening_matrix.json"
    saved = json.loads(p.read_text(encoding="utf-8"))
    assert saved == build_screening_matrix()


def test_stage1_off_the_shelf_swb03_front_belt_bundle() -> None:
    matrix = build_screening_matrix()
    b_by_id = {b["id"]: b for b in matrix["g2_brakes"]}
    swb03 = b_by_id["stepperonline_swb03"]
    assert swb03["verdict"] == "PASS_SCREENING"
    assert swb03["non_pm"] is True
    assert swb03["mount_location"] == "front_belt_3p6_stage"
    assert swb03["joint_hold_nm"] == 6.12
    assert "ECONOMIZER_WATCH" in swb03["watches"]
    assert "BENCH_LCR_SCOPE_REQUIRED" in swb03["watches"]
    bundle = matrix["stage1_off_the_shelf_bundle"]
    assert "BDPG-60-110-24V-3000-R15" in bundle["g3_motor"]
    assert "SWB-03" in bundle["g2_brake"]
    assert "DRV8873H" in bundle["g8_driver"]

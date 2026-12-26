# SPDX-License-Identifier: Apache-2.0
"""Unit tests for G13 COTS lead-screw gripper (`J6-LS`) trade study."""
from __future__ import annotations

import json

import pytest

from tx101_gripper_trade_study import (
    POM_DRY_PV_LIMIT_MPA_M_S,
    SPEC_M5X0P8,
    SPEC_TR8X2,
    SPEC_TR8X8,
    check_arm_joint_lead_screw_feasibility,
    compare_j6_candidates,
    evaluate_lead_screw,
    main,
)


def test_tr8x8_is_backdrivable_even_when_dusty():
    nom = evaluate_lead_screw(SPEC_TR8X8, axial_force_n=11.04, mu=0.15)
    dusty = evaluate_lead_screw(SPEC_TR8X8, axial_force_n=11.04, mu=0.25)

    assert nom.lead_angle_deg == pytest.approx(19.99, abs=0.05)
    assert nom.forward_eff == pytest.approx(0.6612, abs=0.005)
    assert nom.backdrivable is True and nom.self_locking is False
    assert nom.backdrive_eff > 0.40
    assert nom.close_time_s < 1.0
    assert nom.pv_ok_dry_pom is True
    assert nom.pv_mpa_m_s < POM_DRY_PV_LIMIT_MPA_M_S

    # Remains backdrivable even with dusty steel-on-POM friction mu=0.25
    assert dusty.backdrivable is True
    assert dusty.mu_lock_threshold > 0.25


def test_tr8x2_and_m5_are_self_locking_with_low_efficiency():
    tr8x2 = evaluate_lead_screw(SPEC_TR8X2, axial_force_n=11.04, mu=0.15)
    m5 = evaluate_lead_screw(SPEC_M5X0P8, axial_force_n=11.04, mu=0.15)

    assert tr8x2.self_locking is True and tr8x2.backdrivable is False
    assert tr8x2.backdrive_eff == 0.0
    assert tr8x2.forward_eff == pytest.approx(0.3641, abs=0.005)

    assert m5.self_locking is True and m5.backdrivable is False
    assert m5.backdrive_eff == 0.0
    assert m5.forward_eff == pytest.approx(0.2447, abs=0.005)
    assert m5.close_time_s > 5.0


def test_j1_to_j5_rejected_and_only_j6_feasible_for_lead_screw():
    rows = check_arm_joint_lead_screw_feasibility()
    by_j = {r["joint"]: r for r in rows}
    for j in ("J1", "J2", "J3", "J4", "J5"):
        assert by_j[j]["lead_screw_feasible"] is False
    assert by_j["J6"]["lead_screw_feasible"] is True


def test_compare_candidates_recommendations_and_j4_mass_savings():
    res = compare_j6_candidates()
    assert res["recommended_default"] == "planetary_revolute_rc2"
    assert res["recommended_modular_alt"] == "j6_ls_tr8x8_pom"
    assert res["b6_zero_hold_runtime_gain_h"] < 0.35

    by_name = {c["name"]: c for c in res["candidates"]}
    tr8x8 = by_name["j6_ls_tr8x8_pom"]
    assert tr8x8["j4_torque_delta_nm"] < 0.0
    assert tr8x8["backdrivable_when_dusty"] is True
    assert tr8x8["nominal"]["pv_ok_dry_pom"] is True

    tr8x2 = by_name["j6_ls_tr8x2_pom"]
    assert tr8x2["power_off_hold_w"] == 0.0
    assert tr8x2["manual_pinch_release_safe"] is False
    assert tr8x2["ipropi_force_blinded"] is True


def test_cli_json_output(capsys):
    rc = main()
    assert rc == 0
    payload = json.loads(capsys.readouterr().out)
    assert payload["recommended_default"] == "planetary_revolute_rc2"
    assert len(payload["candidates"]) == 4

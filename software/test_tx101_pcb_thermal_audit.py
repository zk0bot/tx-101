# SPDX-License-Identifier: Apache-2.0
"""Tests for G8 6-channel DRV8873HPWPR carrier PCB thermal audit."""
from __future__ import annotations

import math

import pytest

from tx101_endurance_sim import DRV8873_RTH_JA_G8_MAX_C_W, DRV8873_RTH_JA_TYP_C_W
from tx101_pcb_thermal_audit import (
    CALIBRATED_R_PKG_NECK_C_W,
    H_BOT_BREEZE_W_M2K,
    H_TOP_BREEZE_W_M2K,
    JEDEC_2S2P_AREA_CM2,
    PcbStackupSpec,
    annular_fin_resistance_c_w,
    audit_carrier_matrix,
    evaluate_stackup,
    minimum_area_for_g8_cm2,
    via_array_resistance_c_w,
)


def test_slvset1_anchor_exact_match() -> None:
    ref = PcbStackupSpec("ref", 4, 1.0, 16, JEDEC_2S2P_AREA_CM2)
    res = evaluate_stackup(ref)
    assert math.isclose(res.r_theta_ja_c_w, DRV8873_RTH_JA_TYP_C_W, abs_tol=0.01)
    assert res.meets_g8_35cw is True
    assert res.meets_design_125c_3a_55c is True
    assert math.isclose(res.tj_3a_55c, 111.3, abs_tol=0.1)
    assert 0.0 < CALIBRATED_R_PKG_NECK_C_W < 10.0


def test_fin_exceeds_isothermal_convection_floor() -> None:
    r_pad = math.sqrt(14.08e-6 / math.pi)
    area_m2 = 25.0e-4
    r_out = math.sqrt(area_m2 / math.pi)
    h = 10.0
    r_fin = annular_fin_resistance_c_w(r_pad, r_out, 35e-6, h)
    # Isothermal fin resistance over the ring annulus is the strict lower bound
    r_iso = 1.0 / (h * (math.pi * (r_out * r_out - r_pad * r_pad)))
    assert r_fin > r_iso
    # Adding copper thickness monotonically lowers spreading resistance
    r_fin_2oz = annular_fin_resistance_c_w(r_pad, r_out, 70e-6, h)
    assert r_fin_2oz < r_fin


def test_thermal_vias_and_layers_reduce_resistance() -> None:
    r0 = via_array_resistance_c_w(0)
    r12 = via_array_resistance_c_w(12)
    r16 = via_array_resistance_c_w(16)
    assert r0 > 300.0  # FR-4 alone blocks heat flow
    assert r16 < r12 < r0
    assert r16 < 12.0

    no_via = evaluate_stackup(PcbStackupSpec("2l0", 2, 1.0, 0, 18.0))
    with_vias = evaluate_stackup(PcbStackupSpec("2l12", 2, 1.0, 12, 18.0))
    four_l_2oz = evaluate_stackup(PcbStackupSpec("4l2oz", 4, 2.0, 16, 18.0))
    assert no_via.r_theta_ja_c_w > with_vias.r_theta_ja_c_w > four_l_2oz.r_theta_ja_c_w
    assert no_via.meets_g8_35cw is False
    assert no_via.meets_abs_150c_3a_55c is False


def test_compact_18cm2_fails_still_air_but_passes_with_breeze_or_area() -> None:
    compact_still = evaluate_stackup(PcbStackupSpec("4l2oz18", 4, 2.0, 16, 18.0))
    assert compact_still.meets_g8_35cw is False
    assert compact_still.i_derated_55c_a < 3.0

    compact_breeze = evaluate_stackup(
        PcbStackupSpec(
            "4l2oz18_breeze",
            4,
            2.0,
            16,
            18.0,
            h_top_w_m2k=H_TOP_BREEZE_W_M2K,
            h_bot_w_m2k=H_BOT_BREEZE_W_M2K,
        )
    )
    assert compact_breeze.meets_g8_35cw is True
    assert compact_breeze.meets_design_125c_3a_55c is True

    a_4l_2oz = minimum_area_for_g8_cm2(4, 2.0, 16)
    a_4l_1oz = minimum_area_for_g8_cm2(4, 1.0, 16)
    a_2l_2oz = minimum_area_for_g8_cm2(2, 2.0, 16)
    assert a_4l_2oz < a_4l_1oz
    assert a_4l_2oz < a_2l_2oz
    assert evaluate_stackup(PcbStackupSpec("ok", 4, 2.0, 16, a_4l_2oz)).r_theta_ja_c_w <= DRV8873_RTH_JA_G8_MAX_C_W


def test_matrix_report_schema() -> None:
    report = audit_carrier_matrix()
    assert report["status"] == "SIM_SCREENING_ONLY"
    assert report["gate"] == "OPEN_GATE_G8"
    assert len(report["stackups"]) == 12
    assert report["min_copper_area_for_35cw"]["4l_2oz_16v_breeze_cm2"] < report["min_copper_area_for_35cw"]["4l_2oz_16v_still_cm2"]
    with pytest.raises(ValueError):
        evaluate_stackup(PcbStackupSpec("bad_layers", 6, 1.0, 12, 25.0))

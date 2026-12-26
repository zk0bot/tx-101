# SPDX-License-Identifier: Apache-2.0
"""Tests for G11-FTO strain-gauge bridge & LDT0-028K ISR signal-chain model."""
from __future__ import annotations

import math

import pytest

from tx101_fto_signal_chain import (
    BJT_IB_A,
    CMOS_IB_A,
    PIEZO_C_MIN_PF,
    PIEZO_C_TYP_PF,
    adc_option_a_sigma_delta,
    adc_option_b_ext_ina,
    bias_offset_mv,
    bridge_self_heating,
    build_signal_chain_report,
    cable_capacitive_loss_pct,
    flexure_load_point,
    piezo_filter_table,
    simulate_piezo_isr_trip_ms,
)


def test_flexure_matches_docs_g11_fto_signal_chain_table() -> None:
    p05 = flexure_load_point(0.50)
    assert math.isclose(p05.hinge_moment_nmm, 3.75, abs_tol=0.01)
    assert math.isclose(p05.stress_mpa, 1.37, abs_tol=0.01)
    assert math.isclose(p05.strain_ue, 19.9, abs_tol=0.1)
    assert math.isclose(p05.bridge_mv_per_v, 0.0399, abs_tol=0.0002)
    assert math.isclose(p05.output_mv, 0.199, abs_tol=0.002)
    assert math.isclose(p05.snr_db, 46.0, abs_tol=0.1)

    p11 = flexure_load_point(11.04)
    assert math.isclose(p11.output_mv, 4.400, abs_tol=0.005)
    assert math.isclose(p11.yield_fos, 9.1, abs_tol=0.1)

    p15 = flexure_load_point(15.00)
    assert math.isclose(p15.stress_mpa, 41.19, abs_tol=0.02)
    assert math.isclose(p15.bridge_mv_per_v, 1.1957, abs_tol=0.001)
    assert math.isclose(p15.output_mv, 5.978, abs_tol=0.005)
    assert math.isclose(p15.snr_db, 75.5, abs_tol=0.1)
    assert math.isclose(p15.yield_fos, 6.7, abs_tol=0.1)

    with pytest.raises(ValueError):
        flexure_load_point(0.0)


def test_self_heating_and_adc_options_match_doc() -> None:
    h350 = bridge_self_heating(350.0, 5.0)
    h1k = bridge_self_heating(1000.0, 5.0)
    assert math.isclose(h350.power_per_gauge_mw, 17.86, abs_tol=0.02)
    assert math.isclose(h1k.power_per_gauge_mw, 6.25, abs_tol=0.01)
    assert math.isclose(h350.power_per_gauge_mw / h1k.power_per_gauge_mw, 2.86, abs_tol=0.01)
    assert math.isclose(h1k.output_15n_mv, h350.output_15n_mv, abs_tol=0.001)

    opt_a = adc_option_a_sigma_delta(5.0, 128.0)
    assert math.isclose(opt_a["full_scale_plus_minus_mv"], 39.06, abs_tol=0.01)
    assert math.isclose(opt_a["util_15n_pct"], 15.3, abs_tol=0.1)
    assert opt_a["snr_vs_1uv_rms_ratio"] > 19.0

    opt_b250 = adc_option_b_ext_ina(250.0)
    assert math.isclose(opt_b250["output_15n_v"], 1.494, abs_tol=0.002)
    assert math.isclose(opt_b250["lsb_mv"], 0.806, abs_tol=0.002)
    assert math.isclose(opt_b250["lsbs_per_0p05n"], 6.2, abs_tol=0.1)


def test_piezo_buffer_rules_and_cable_loss() -> None:
    table = {r.r_in_mohm: r for r in piezo_filter_table()}
    assert math.isclose(table[10.0].fc_480pf_hz, 33.2, abs_tol=0.1)
    assert math.isclose(table[22.0].fc_620pf_hz, 11.7, abs_tol=0.1)
    assert table[1.0].suitable is False
    assert table[10.0].suitable is True
    assert table[22.0].suitable is True
    assert table[100.0].suitable is False

    assert math.isclose(bias_offset_mv(CMOS_IB_A), 0.100, abs_tol=0.001)
    assert math.isclose(bias_offset_mv(BJT_IB_A), 500.0, abs_tol=0.1)

    assert math.isclose(cable_capacitive_loss_pct(50.0, PIEZO_C_TYP_PF), 9.4, abs_tol=0.1)
    assert math.isclose(cable_capacitive_loss_pct(100.0, PIEZO_C_MIN_PF), 21.3, abs_tol=0.1)


def test_piezo_isr_trip_latency_under_1ms() -> None:
    t_nom = simulate_piezo_isr_trip_ms()
    assert t_nom is not None and t_nom < 1.0
    t_gentle = simulate_piezo_isr_trip_ms(peak_open_circuit_v=0.60, r_in_ohm=22.0e6)
    assert t_gentle is not None and t_gentle < 1.0
    # 1 MOhm high-pass corner (430 Hz @ 370 pF) misses a slow gentle tap!
    t_miss = simulate_piezo_isr_trip_ms(
        peak_open_circuit_v=0.45, rise_tau_ms=0.6, r_in_ohm=1.0e6, c_piezo_pf=370.0
    )
    assert t_miss is None

    report = build_signal_chain_report()
    assert report["status"] == "SIM_SCREENING_ONLY"
    assert report["gate"] == "OPEN_GATE_G11_FTO"
    assert report["piezo_isr_trip_ms"]["1mohm_370pf_0p45v_weak_tap"] is None

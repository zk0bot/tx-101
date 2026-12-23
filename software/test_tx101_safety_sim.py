# SPDX-License-Identifier: Apache-2.0
"""Unit tests verifying TX-101 G15 regen-bus ODE & G9 MuJoCo 4.2.0 EPDM bumper sweep."""
from __future__ import annotations

from tx101_safety_sim import (
    run_g9_bumper_sweep,
    simulate_hotswap_droop,
    simulate_regen_bus,
)


def test_rc1_1000uf_breaches_40v_abs_max():
    res = simulate_regen_bus(c_uf=1000.0, e_regen_j=0.86, chopper_on_v=None, enable_tvs=False)
    assert res["v_peak_v"] > 45.0
    assert not res["below_40v_abs_max"]


def test_rc2_4700uf_passive_bounds_1p45j_near_34p5v():
    res = simulate_regen_bus(c_uf=4700.0, e_regen_j=1.45, chopper_on_v=None, enable_tvs=False)
    assert 33.5 <= res["v_peak_v"] <= 35.5
    assert res["below_40v_abs_max"]


def test_rc2_active_chopper_3p3ohm_holds_below_33v():
    res = simulate_regen_bus(c_uf=4700.0, e_regen_j=1.45, chopper_on_v=28.2, r_dump_ohm=3.3)
    assert res["v_peak_v"] < 33.0
    assert res["below_33v_g15_target"]
    assert res["i_tvs_peak_a"] < 1.0


def test_hotswap_droop_under_5pct_for_2ms_gap():
    res_base = simulate_hotswap_droop(c_uf=4700.0, p_load_w=23.0, t_gap_ms=2.0)
    res_active = simulate_hotswap_droop(c_uf=4700.0, p_load_w=35.0, t_gap_ms=2.0)
    assert res_base["pass_lt_5pct"]
    assert res_active["pass_lt_5pct"]


def test_epdm_bumper_attenuates_peak_impact_force():
    sw = run_g9_bumper_sweep()["configs"]
    rigid_62 = next(r["peak_force_n"] for r in sw["rigid_deck_0p002"] if r["slew_rad_s"] == 6.2)
    epdm_62 = next(r["peak_force_n"] for r in sw["epdm_mid_0p014"] if r["slew_rad_s"] == 6.2)
    assert epdm_62 < rigid_62 * 0.65

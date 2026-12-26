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


def test_g15_chopper_window_corners_and_margins():
    v_psu_max = 25.2      # 24 V + 5%
    v_tvs_vbr_min = 28.9  # SMCJ26A min breakdown @ 1 mA
    for von in (28.0, 28.2, 28.5):
        voff = round(von - 0.5, 2)
        assert voff > v_psu_max
        assert von < v_tvs_vbr_min
        for e_j in (1.45, 3.0):
            res = simulate_regen_bus(
                c_uf=4700.0,
                e_regen_j=e_j,
                pulse_ms=15.0,
                chopper_on_v=von,
                chopper_off_v=voff,
                r_dump_ohm=3.3,
            )
            assert res["v_peak_v"] < 33.0
            assert res["i_tvs_peak_a"] < 15.0
            assert res["p_avg_1stop_per_5s_w"] < 25.0
    # Extreme 5.0 J fault check at nominal setpoint
    r5 = simulate_regen_bus(c_uf=4700.0, e_regen_j=5.0, pulse_ms=15.0, chopper_on_v=28.2, chopper_off_v=27.7, r_dump_ohm=3.3)
    assert r5["v_peak_v"] < 33.0
    assert r5["i_tvs_peak_a"] < 15.0


def test_g15_e96_divider_tolerance_budget_and_hotswap_sweep():
    v_ref, v_pull = 2.500, 5.0
    r_top, r_bot, r_hyst = 102000.0, 10000.0, 1020000.0
    # Recommended: 0.5% ref + 0.1% resistors + 2% pull-up rail stays inside 28.0-28.5 V
    von_min_ok = v_ref * 0.995 * (1.0 + (r_top * 0.999) / (r_bot * 1.001) + (r_top * 0.999) / (r_hyst * 1.001))
    von_max_ok = v_ref * 1.005 * (1.0 + (r_top * 1.001) / (r_bot * 0.999) + (r_top * 1.001) / (r_hyst * 0.999))
    voff_min_ok = von_min_ok - (v_pull * 1.02) * ((r_top * 1.001) / (r_hyst * 0.999))
    assert 28.0 <= von_min_ok < von_max_ok <= 28.5
    assert 28.9 - von_max_ok > 0.4
    assert voff_min_ok > 25.2
    # Rejected: 1% ref + 1% resistors collides with SMCJ26A VBR_min (28.9 V)
    von_max_1pct = v_ref * 1.01 * (1.0 + (r_top * 1.01) / (r_bot * 0.99) + (r_top * 1.01) / (r_hyst * 0.99))
    assert von_max_1pct > 28.9
    # Hot-swap droop remains < 5% across 0.5-3.0 ms at 4700 uF / 23 W
    for t_ms in (0.5, 1.0, 2.0, 3.0):
        assert simulate_hotswap_droop(c_uf=4700.0, p_load_w=23.0, t_gap_ms=t_ms)["pass_lt_5pct"]

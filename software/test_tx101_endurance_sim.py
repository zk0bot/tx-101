# SPDX-License-Identifier: Apache-2.0
"""Unit tests for the 72-hour continuous-duty endurance & thermal simulator."""
from __future__ import annotations

import math

from tx101_endurance_sim import (
    BRANCH_A_CLAMP_I_A,
    DRV8873_RTH_JA_G8_MAX_C_W,
    DRV8873_RTH_JA_TYP_C_W,
    DRV8873_TJ_DESIGN_MAX_C,
    PROFILES,
    drv8873_tj_c,
    max_safe_continuous_current_a,
    run_72h_monte_carlo,
)


def test_drv8873_matches_design_md_111p3c_anchor():
    tj = drv8873_tj_c(BRANCH_A_CLAMP_I_A, ambient_c=55.0, r_theta_ja_c_w=DRV8873_RTH_JA_TYP_C_W)
    assert math.isclose(tj, 111.295, abs_tol=0.1)


def test_g8_35c_w_ceiling_exceeds_125c_at_3a_55c():
    # Crucial OPEN GATE G8 finding: PCB layout hitting 35.0 C/W breaches 125 C by ~0.9 C at 3.0 A / 55 C.
    tj_g8 = drv8873_tj_c(BRANCH_A_CLAMP_I_A, ambient_c=55.0, r_theta_ja_c_w=DRV8873_RTH_JA_G8_MAX_C_W)
    assert tj_g8 > DRV8873_TJ_DESIGN_MAX_C
    i_safe = max_safe_continuous_current_a(55.0, r_theta_ja_c_w=DRV8873_RTH_JA_G8_MAX_C_W)
    assert 2.95 < i_safe < 3.00


def test_72h_tabletop_light_stays_cool_and_low_wear():
    res = run_72h_monte_carlo(PROFILES["tabletop_light"], ambient_c=45.0, n_runs=80, seed=7)
    assert res.total_picks_mean > 4000.0
    # Includes occasional 2 s stall bursts blended toward 3.0 A clamp; still >50 C below 125 C ceiling.
    assert res.drv_tj_p95_c < 75.0
    assert res.frac_runs_exceeding_125c == 0.0
    assert res.hs25_avg_power_w < 0.01
    assert res.brush_wear_pct_high < 1.0
    assert res.belt_j2_headroom_x >= 2.3
    assert res.belt_j3_headroom_x >= 3.9


def test_72h_tabletop_heavy_45c_remains_below_driver_ceiling():
    res = run_72h_monte_carlo(PROFILES["tabletop_heavy"], ambient_c=45.0, n_runs=80, seed=42)
    assert res.drv_tj_p95_c < 100.0
    assert res.frac_runs_exceeding_125c == 0.0
    assert res.total_picks_mean > 12000.0


def test_sustained_clamp_fault_flags_g8_ceiling_risk():
    res_typ = run_72h_monte_carlo(
        PROFILES["sustained_clamp_fault"],
        ambient_c=55.0,
        r_theta_ja_c_w=DRV8873_RTH_JA_TYP_C_W,
        n_runs=60,
        seed=11,
    )
    res_g8 = run_72h_monte_carlo(
        PROFILES["sustained_clamp_fault"],
        ambient_c=55.0,
        r_theta_ja_c_w=DRV8873_RTH_JA_G8_MAX_C_W,
        n_runs=60,
        seed=11,
    )
    assert res_typ.frac_runs_exceeding_125c == 0.0
    assert res_g8.frac_runs_exceeding_125c > 0.8
    assert res_g8.max_safe_i_cont_a < 3.0

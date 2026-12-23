# SPDX-License-Identifier: Apache-2.0
"""Unit tests verifying TX-101 RC2 decoupled kinematics, E2 clamp, S3 slip & 3-DOF IK."""
from __future__ import annotations

import math

import pytest

from tx101_kinematics import (
    BRANCH_A,
    BRANCH_B,
    BRANCH_C,
    COUPLE_C,
    acoustic_tension_n,
    belt_differential_tension_n,
    joint_to_motor_rad,
    motor_currents_a,
    motor_to_joint_rad,
    parallelogram_clamp,
    planar_fk,
    planar_ik_3dof,
    slip_residuals_rad,
)


def test_branch_constants_match_design_md():
    assert math.isclose(COUPLE_C, 2.0 / 3.0, rel_tol=1e-12)
    assert math.isclose(BRANCH_A.n_total, 50.4, rel_tol=1e-12)
    assert math.isclose(BRANCH_A.n_j1, 42.0, rel_tol=1e-12)
    assert math.isclose(BRANCH_A.t1_clamp_nm, 7.66584, abs_tol=1e-3)
    assert math.isclose(BRANCH_B.n_total, 86.4, rel_tol=1e-12)
    assert math.isclose(BRANCH_C.n_total, 176.4, rel_tol=1e-12)


@pytest.mark.parametrize("q2,q3", [(0.0, 0.0), (0.6, -1.1), (-1.2, 1.693), (1.0, 0.5)])
def test_coaxial_round_trip_and_zero_slip(q2, q3):
    tm2, tm3 = joint_to_motor_rad(q2, q3)
    rq2, rq3 = motor_to_joint_rad(tm2, tm3)
    assert math.isclose(rq2, q2, abs_tol=1e-12)
    assert math.isclose(rq3, q3, abs_tol=1e-12)
    r2, r3 = slip_residuals_rad(q2, q3, tm2, tm3)
    assert abs(r2) < 1e-12 and abs(r3) < 1e-12


def test_single_tooth_slip_residual_matches_pulley_teeth():
    tm2, tm3 = joint_to_motor_rad(0.3, -0.4)
    # 1-tooth slip on J2 (72T = 5.0 deg)
    r2, _ = slip_residuals_rad(0.3 + math.radians(5.0), -0.4, tm2, tm3)
    assert math.isclose(math.degrees(r2), 5.0, abs_tol=1e-9)
    # 1-tooth slip on J3 (36T = 10.0 deg)
    _, r3 = slip_residuals_rad(0.3, -0.4 + math.radians(10.0), tm2, tm3)
    assert math.isclose(math.degrees(r3), 10.0, abs_tol=1e-9)


def test_parallelogram_clamp_enforces_3a_limit():
    for t2, t3 in ((12.0, -10.0), (8.0, 12.0), (-15.0, 5.0), (2.0, 2.0)):
        c2, c3, s = parallelogram_clamp(t2, t3, BRANCH_A)
        assert 0.0 < s <= 1.0
        i2, i3 = motor_currents_a(c2, c3, BRANCH_A)
        assert i2 <= BRANCH_A.i_lim_a + 1e-9
        assert i3 <= BRANCH_A.i_lim_a + 1e-9


def test_belt_dT_matches_cap_screening_bands():
    dt2_lo, dt3_lo = belt_differential_tension_n(6.5, 6.5)
    assert math.isclose(dt2_lo, 189.06, abs_tol=0.05)
    assert math.isclose(dt3_lo, 378.13, abs_tol=0.05)


def test_acoustic_tension_formula():
    f1 = (1.0 / (2.0 * 0.116)) * math.sqrt(120.0 / 0.025)
    assert math.isclose(acoustic_tension_n(f1, 0.116, 0.025), 120.0, rel_tol=1e-12)


@pytest.mark.parametrize(
    "r_m,z_m,tilt_deg,j4_max",
    [
        (0.20, 0.050, 0.0, 95.0),
        (0.13, 0.050, 15.0, 95.0),
        (0.09, 0.050, 40.0, 120.0),
        (0.32, 0.050, -30.0, 95.0),
    ],
)
def test_analytic_ik_fk_exact_closure(r_m, z_m, tilt_deg, j4_max):
    sol = planar_ik_3dof(r_m, z_m, tilt_deg, j4_max_deg=j4_max, elbow_up=False)
    assert sol is not None
    fk_r, fk_z, fk_phi = planar_fk(*sol)
    assert math.isclose(fk_r, r_m, abs_tol=1e-9)
    assert math.isclose(fk_z, z_m, abs_tol=1e-9)
    assert math.isclose(fk_phi, math.radians(90.0 + tilt_deg), abs_tol=1e-9)


def test_inner_rescue_40deg_requires_g6_clevis_upgrade():
    assert planar_ik_3dof(0.09, 0.050, 40.0, j4_max_deg=95.0, elbow_up=False) is None
    assert planar_ik_3dof(0.09, 0.050, 40.0, j4_max_deg=120.0, elbow_up=False) is not None

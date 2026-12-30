#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 RC2 — Pure-Math Decoupled Coaxial Kinematics, Safety Clamp & Slip Residuals (Gate G7).

Zero third-party runtime dependencies (Python stdlib only). Implements the exact
certified equations from DESIGN.md §§1–5 so controllers, LeRobot Robot subclasses,
and offline test benches share one canonical, auditable reference:

  - Coaxial open-belt kinematics (D2, D3, coupling c = 48T / 72T = 2/3):
      theta_m2 = N_total * q2
      theta_m3 = (2/3) * N_total * q2 + N_total * q3
  - Exact decoupled slip residuals (S3):
      r2 = q2_abs - theta_m2 / N_total
      r3 = q3_abs - (theta_m3 / N_total - (2/3) * q2_abs)
  - Motor-space parallelogram current clamp (E2):
      |tau3| <= T1  AND  |tau2 - (2/3) * tau3| <= T1
      T1 = N_total * eta * Kt * I_lim
  - Closed-form 3-DOF planar IK matching model_A_mu1p2_tilt12.xml geometry
    (supports both RC2 j4_max = +95 deg and G6 clevis upgrade j4_max = +120 deg).
  - Acoustic belt tension conversion (S4 / G12):
      T = 4 * L^2 * lambda * f1^2
"""
from __future__ import annotations

import math
from dataclasses import dataclass

# Certified RC2 constants (DESIGN.md §§1–4)
COUPLE_C = 48.0 / 72.0          # exact 2/3 coaxial belt ratio (invariant under N_plan)
R_J2_PULLEY_M = 0.03438         # 72T HTD-3M pitch radius
R_J3_PULLEY_M = 0.01719         # 36T HTD-3M inner pitch radius
ETA_DEFAULT = 0.78

# Link geometry (DESIGN.md §1 & simulation/model_A_mu1p2_tilt12.xml)
X_SHOULDER_M = 0.028
Z_SHOULDER_M = 0.1166           # base 0.008 + turret 0.1086
L1_UPPER_M = 0.116
L2_FOREARM_M = 0.135
L3_WRIST_TO_TCP_M = 0.1621      # wrist 0.0637 + tcp 0.0984


@dataclass(frozen=True)
class BranchParams:
    name: str
    n_plan: float
    kt_nm_per_a: float
    eta: float = ETA_DEFAULT
    i_lim_a: float = 3.00

    @property
    def n_total(self) -> float:
        return 3.6 * self.n_plan

    @property
    def n_j1(self) -> float:
        return 3.0 * self.n_plan

    @property
    def t1_clamp_nm(self) -> float:
        return self.n_total * self.eta * self.kt_nm_per_a * self.i_lim_a


BRANCH_A = BranchParams(name="A", n_plan=14.0, kt_nm_per_a=0.065)
BRANCH_B = BranchParams(name="B", n_plan=24.0, kt_nm_per_a=0.03494)
BRANCH_C = BranchParams(name="C", n_plan=49.0, kt_nm_per_a=0.03494)


def joint_to_motor_rad(q2: float, q3: float, n_total: float = BRANCH_A.n_total) -> tuple[float, float]:
    """Exact certified open-belt coaxial forward coupling (D2/D3)."""
    theta_m2 = n_total * q2
    theta_m3 = COUPLE_C * n_total * q2 + n_total * q3
    return theta_m2, theta_m3


def motor_to_joint_rad(theta_m2: float, theta_m3: float, n_total: float = BRANCH_A.n_total) -> tuple[float, float]:
    """Exact inverse coaxial coupling recovering (q2, q3) from motor shafts."""
    q2 = theta_m2 / n_total
    q3 = theta_m3 / n_total - COUPLE_C * q2
    return q2, q3


def j1_slip_residual_rad(
    q1_abs: float,
    theta_m1: float,
    n_j1: float = BRANCH_A.n_j1,
) -> float:
    """Decoupled J1 base-belt slip residual (r1 = q1_abs - theta_m1 / N_j1)."""
    return q1_abs - theta_m1 / n_j1


def slip_residuals_rad(
    q2_abs: float,
    q3_abs: float,
    theta_m2: float,
    theta_m3: float,
    n_total: float = BRANCH_A.n_total,
) -> tuple[float, float]:
    """Exact decoupled belt-slip residuals (r2, r3) per DESIGN.md §5 (S3)."""
    r2 = q2_abs - theta_m2 / n_total
    r3 = q3_abs - (theta_m3 / n_total - COUPLE_C * q2_abs)
    return r2, r3


def joint_to_motor_torque(tau2: float, tau3: float, br: BranchParams = BRANCH_A) -> tuple[float, float]:
    """Solve G^T * tau_m = tau_joint / eta for open-belt coaxial stage."""
    n = br.n_total
    # G = [[n, 0], [c*n, n]]  =>  G^T = [[n, c*n], [0, n]]
    tau_m3 = tau3 / (n * br.eta)
    tau_m2 = (tau2 - COUPLE_C * tau3) / (n * br.eta)
    return tau_m2, tau_m3


def motor_currents_a(tau2: float, tau3: float, br: BranchParams = BRANCH_A) -> tuple[float, float]:
    """Unsigned motor currents (|I_m2|, |I_m3|) in Amps."""
    tm2, tm3 = joint_to_motor_torque(tau2, tau3, br)
    return abs(tm2) / br.kt_nm_per_a, abs(tm3) / br.kt_nm_per_a


def parallelogram_clamp(tau2: float, tau3: float, br: BranchParams = BRANCH_A) -> tuple[float, float, float]:
    """Exact radial scaling onto the E2 motor-space parallelogram.

    Enforces |tau3| <= T1 AND |tau2 - (2/3)*tau3| <= T1.
    Returns (tau2_clamped, tau3_clamped, scale_s).
    """
    t1 = br.t1_clamp_nm
    s = 1.0
    if abs(tau3) > t1:
        s = min(s, t1 / abs(tau3))
    diff = abs(tau2 - COUPLE_C * tau3)
    if diff > t1:
        s = min(s, t1 / diff)
    return tau2 * s, tau3 * s, s


def belt_differential_tension_n(tau2: float, tau3: float) -> tuple[float, float]:
    """Per-stage differential span tension dT = |tau| / r_pulley (N)."""
    return abs(tau2) / R_J2_PULLEY_M, abs(tau3) / R_J3_PULLEY_M


def acoustic_tension_n(freq_hz: float, span_m: float, lambda_kg_per_m: float) -> float:
    """Belt span tension T = 4 * L^2 * lambda * f1^2 (ADR-002 / G12)."""
    return 4.0 * span_m * span_m * lambda_kg_per_m * freq_hz * freq_hz


def planar_fk(q2: float, q3: float, q4: float) -> tuple[float, float, float]:
    """Exact 3-DOF planar FK in turret XZ plane -> (r_m, z_m, pitch_down_rad)."""
    r = (
        X_SHOULDER_M
        + L1_UPPER_M * math.cos(q2)
        + L2_FOREARM_M * math.cos(q2 + q3)
        + L3_WRIST_TO_TCP_M * math.cos(q2 + q3 + q4)
    )
    z = (
        Z_SHOULDER_M
        - L1_UPPER_M * math.sin(q2)
        - L2_FOREARM_M * math.sin(q2 + q3)
        - L3_WRIST_TO_TCP_M * math.sin(q2 + q3 + q4)
    )
    return r, z, q2 + q3 + q4


def planar_ik_3dof(
    r_m: float,
    z_m: float,
    tilt_inward_deg: float = 0.0,
    *,
    j4_max_deg: float = 95.0,
    j2_bounds_deg: tuple[float, float] = (-100.0, 100.0),
    j3_bounds_deg: tuple[float, float] = (-97.0, 97.0),
    j4_min_deg: float = -95.0,
    elbow_up: bool = True,
) -> tuple[float, float, float] | None:
    """Closed-form 3-DOF planar IK (returns (q2, q3, q4) rad or None if unreachable).

    tilt_inward_deg = 0 -> vertical straight-down tool.
    tilt_inward_deg > 0 -> angled inward toward base (inner dead-zone rescue).
    Pass j4_max_deg=120.0 for the G6 wrist-clevis upgrade (+25 deg pitch margin).
    """
    phi = math.radians(90.0 + tilt_inward_deg)
    xw = r_m - L3_WRIST_TO_TCP_M * math.cos(phi)
    zw = z_m + L3_WRIST_TO_TCP_M * math.sin(phi)
    dx = xw - X_SHOULDER_M
    dz = Z_SHOULDER_M - zw
    d2 = dx * dx + dz * dz
    d = math.sqrt(d2)
    if d > (L1_UPPER_M + L2_FOREARM_M) or d < abs(L1_UPPER_M - L2_FOREARM_M):
        return None
    cos_q3 = max(-1.0, min(1.0, (d2 - L1_UPPER_M**2 - L2_FOREARM_M**2) / (2.0 * L1_UPPER_M * L2_FOREARM_M)))
    q3 = -math.acos(cos_q3) if elbow_up else math.acos(cos_q3)
    q2 = math.atan2(dz, dx) - math.atan2(L2_FOREARM_M * math.sin(q3), L1_UPPER_M + L2_FOREARM_M * math.cos(q3))
    q4 = phi - q2 - q3

    if not (j2_bounds_deg[0] <= math.degrees(q2) <= j2_bounds_deg[1]):
        return None
    if not (j3_bounds_deg[0] <= math.degrees(q3) <= j3_bounds_deg[1]):
        return None
    if not (j4_min_deg <= math.degrees(q4) <= j4_max_deg):
        return None
    return q2, q3, q4

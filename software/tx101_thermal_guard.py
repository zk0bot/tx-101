# SPDX-License-Identifier: Apache-2.0
"""Firmware stall-timeout & G8 DRV8873HPWPR thermal derating controller.

Pure Python stdlib (zero runtime dependencies). Implements the two protective
rules derived from Sprint 2's 72-hour continuous-duty Monte Carlo study:
  1. Dynamic G8 thermal current derating: caps continuous current so DRV8873HPWPR
     junction temperature stays <= 125 C even if carrier PCB R_theta_ja hits 35 C/W
     at 55 C garage ambient (I_max = 2.981 A -> safe derated cap <= 2.95 A).
  2. Locked-rotor stall timeout (default 3.0 s, range 2.0-5.0 s): latches
     `stall_fault = True` if motor current stays near the clamp while joint
     velocity remains negligible, preventing 248-278 C PMDC winding burn-up.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

DRV8873_RDS_HOT_OHM = 0.225
DRV8873_RTH_JA_TYP_C_W = 27.8
DRV8873_TJ_DESIGN_MAX_C = 125.0
HARDWARE_CLAMP_I_A = 3.00


def derated_current_limit_a(
    ambient_c: float,
    r_theta_ja_c_w: float = DRV8873_RTH_JA_TYP_C_W,
    *,
    tj_limit_c: float = DRV8873_TJ_DESIGN_MAX_C,
    r_ds_ohm: float = DRV8873_RDS_HOT_OHM,
    hardware_clamp_a: float = HARDWARE_CLAMP_I_A,
    safety_margin_a: float = 0.03,
) -> float:
    """Return safe continuous current cap (A), never exceeding hardware_clamp_a."""
    if r_theta_ja_c_w <= 0.0 or r_ds_ohm <= 0.0:
        raise ValueError("Thermal resistance and RDS(on) must be positive")
    headroom_c = max(0.0, tj_limit_c - ambient_c)
    if headroom_c == 0.0:
        return 0.0
    i_max = math.sqrt(headroom_c / (r_ds_ohm * r_theta_ja_c_w))
    return max(0.0, min(hardware_clamp_a, i_max - safety_margin_a))


@dataclass
class StallAndThermalGuard:
    """Tracks sustained high-current stall duration and enforces G8 thermal derating."""

    ambient_c: float = 45.0
    r_theta_ja_c_w: float = DRV8873_RTH_JA_TYP_C_W
    stall_current_thresh_a: float = 2.2
    stall_vel_thresh_rad_s: float = 0.05
    stall_timeout_s: float = 3.0
    cool_decay_factor: float = 2.0

    stall_accum_s: float = 0.0
    stall_fault: bool = False

    def reset(self) -> None:
        self.stall_accum_s = 0.0
        self.stall_fault = False

    @property
    def i_limit_a(self) -> float:
        return derated_current_limit_a(self.ambient_c, self.r_theta_ja_c_w)

    def max_joint_torque_nm(self, n_total: float, eta: float, kt_nm_per_a: float) -> float:
        """Convert derated continuous current limit to single-axis joint torque ceiling."""
        if self.stall_fault:
            return 0.0
        return n_total * eta * kt_nm_per_a * self.i_limit_a

    def update(
        self,
        dt_s: float,
        i_m2_a: float,
        i_m3_a: float,
        dq2_rad_s: float,
        dq3_rad_s: float,
    ) -> tuple[bool, float]:
        """Advance stall timer and return (stall_fault, current_limit_a)."""
        if dt_s < 0.0:
            raise ValueError("dt_s must be non-negative")
        i_cap = self.i_limit_a
        if self.stall_fault:
            return True, 0.0

        m2_stalled = (abs(i_m2_a) >= self.stall_current_thresh_a) and (abs(dq2_rad_s) <= self.stall_vel_thresh_rad_s)
        m3_stalled = (abs(i_m3_a) >= self.stall_current_thresh_a) and (abs(dq3_rad_s) <= self.stall_vel_thresh_rad_s)
        if m2_stalled or m3_stalled:
            self.stall_accum_s += dt_s
            if self.stall_accum_s >= self.stall_timeout_s:
                self.stall_fault = True
                return True, 0.0
        else:
            self.stall_accum_s = max(0.0, self.stall_accum_s - dt_s * self.cool_decay_factor)
        return False, i_cap

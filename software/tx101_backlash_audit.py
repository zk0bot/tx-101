# SPDX-License-Identifier: Apache-2.0
"""G14 / P-5 gearhead backlash deadband & AMT21 outer-loop stability audit.

Simulates a 2-inertia Branch A joint (effective motor inertia + arm/payload
inertia coupled through a nonlinear deadband gearhead mesh) under joint-side
AMT21 absolute feedback across backlash values from 0.1 deg to 2.0 deg:
  - `naive_joint_pid`: standard joint-side PID without deadband anti-hunt
  - `deadband_aware`: dual-rate damping (motor + joint) with a smooth
    proportional deadzone (`0.45 * backlash`) and anti-windup integrator leak
    so teeth do not hammer/limit-cycle at reversal

SIM_SCREENING_ONLY: actual G3 gearhead backlash & mesh stiffness must be
measured physically on the G3+G15 bench rig (OPEN GATE G3 / G14).

Usage:
    python software/tx101_backlash_audit.py
"""
from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass

try:
    from tx101_kinematics import BRANCH_A
except ImportError:  # pragma: no cover
    from software.tx101_kinematics import BRANCH_A

BACKLASH_SWEEP_DEG: tuple[float, ...] = (0.1, 0.25, 0.5, 1.0, 1.5, 2.0)


@dataclass(frozen=True)
class BacklashParams:
    j_motor: float = 0.008       # kg*m^2 (motor + gearhead reflected to joint)
    j_joint: float = 0.040       # kg*m^2 (link + 0.5 kg payload)
    b_motor: float = 0.05        # N*m*s/rad
    b_joint: float = 0.04        # N*m*s/rad (light bearing friction exposes gap hunting)
    k_mesh: float = 400.0        # N*m/rad
    c_mesh: float = 2.0          # N*m*s/rad
    tau_max: float = BRANCH_A.n_total * BRANCH_A.eta * BRANCH_A.kt_nm_per_a * 3.0
    dt_s: float = 0.0005
    total_s: float = 3.5


@dataclass(frozen=True)
class BacklashResult:
    backlash_deg: float
    controller: str
    peak_overshoot_deg: float
    tail_rms_err_deg: float
    limit_cycle_pp_deg: float
    chatter_tv_nm: float
    settle_pass: bool


def _mesh_torque(q_m: float, q_j: float, dq_m: float, dq_j: float, half_b: float, p: BacklashParams) -> float:
    d = q_m - q_j
    dd = dq_m - dq_j
    if abs(d) <= half_b:
        return 0.0
    if d > half_b:
        return max(0.0, p.k_mesh * (d - half_b) + p.c_mesh * dd)
    return min(0.0, p.k_mesh * (d + half_b) + p.c_mesh * dd)


def simulate_backlash(
    backlash_deg: float,
    controller: str,
    params: BacklashParams = BacklashParams(),
) -> BacklashResult:
    """Run 3.5 s step response on an un-preloaded (zero-gravity) deadband gearhead."""
    if controller not in ("naive_joint_pid", "deadband_aware"):
        raise ValueError(f"Unknown controller: {controller}")
    half_b = math.radians(backlash_deg) / 2.0
    q_m = q_j = 0.0
    dq_m = dq_j = 0.0
    err_int = 0.0
    q_ref = 0.40  # rad step (~22.9 deg)
    n_steps = int(params.total_s / params.dt_s)
    tail_start = int(2.0 / params.dt_s)

    max_q_j = 0.0
    tail_sq = 0.0
    tail_n = 0
    tail_min = float("inf")
    tail_max = float("-inf")
    prev_tau: float | None = None
    chatter_tv = 0.0

    for k in range(n_steps):
        err = q_ref - q_j

        if controller == "naive_joint_pid":
            err_int = max(-0.5, min(0.5, err_int + err * params.dt_s))
            tau_cmd = 45.0 * err - 0.8 * dq_j + 40.0 * err_int
        else:
            b_rad = math.radians(backlash_deg)
            dz_rad = 0.45 * b_rad
            # Smooth deadzone on position error prevents motor from hammering opposite tooth flank
            # on un-preloaded axes while dual-rate velocity damping absorbs residual energy.
            if abs(err) <= dz_rad:
                err_eff = 0.0
                err_int *= 0.995
            else:
                err_eff = err - math.copysign(dz_rad, err)
                if err_int * err_eff < 0.0:
                    err_int *= 0.95
                err_int = max(-0.5, min(0.5, err_int + err_eff * params.dt_s))
            tau_cmd = 30.0 * err_eff - 0.8 * dq_j - 2.2 * dq_m + 18.0 * err_int

        tau_cmd = max(-params.tau_max, min(params.tau_max, tau_cmd))
        tau_mesh = _mesh_torque(q_m, q_j, dq_m, dq_j, half_b, params)

        ddq_m = (tau_cmd - tau_mesh - params.b_motor * dq_m) / params.j_motor
        ddq_j = (tau_mesh - params.b_joint * dq_j) / params.j_joint

        dq_m += ddq_m * params.dt_s
        dq_j += ddq_j * params.dt_s
        q_m += dq_m * params.dt_s
        q_j += dq_j * params.dt_s

        if q_j > max_q_j:
            max_q_j = q_j
        if k >= tail_start:
            tail_sq += err * err
            tail_n += 1
            if q_j < tail_min:
                tail_min = q_j
            if q_j > tail_max:
                tail_max = q_j
            if prev_tau is not None:
                chatter_tv += abs(tau_cmd - prev_tau)
            prev_tau = tau_cmd

    overshoot_deg = max(0.0, math.degrees(max_q_j - q_ref))
    tail_rms_deg = math.degrees(math.sqrt(tail_sq / max(1, tail_n)))
    pp_deg = math.degrees(tail_max - tail_min) if tail_n > 0 else 0.0
    settle_pass = (pp_deg < 0.25) and (tail_rms_deg < 0.75)

    return BacklashResult(
        backlash_deg=backlash_deg,
        controller=controller,
        peak_overshoot_deg=round(overshoot_deg, 3),
        tail_rms_err_deg=round(tail_rms_deg, 3),
        limit_cycle_pp_deg=round(pp_deg, 3),
        chatter_tv_nm=round(chatter_tv, 3),
        settle_pass=settle_pass,
    )


def run_backlash_sweep(backlash_vals_deg: tuple[float, ...] = BACKLASH_SWEEP_DEG) -> dict:
    rows = []
    for b_deg in backlash_vals_deg:
        rows.append(asdict(simulate_backlash(b_deg, "naive_joint_pid")))
        rows.append(asdict(simulate_backlash(b_deg, "deadband_aware")))
    naive_pass_max = max((r["backlash_deg"] for r in rows if r["controller"] == "naive_joint_pid" and r["settle_pass"]), default=0.0)
    aware_pass_max = max((r["backlash_deg"] for r in rows if r["controller"] == "deadband_aware" and r["settle_pass"]), default=0.0)
    return {
        "note": "SIM_SCREENING_ONLY — measure true G3 gearhead backlash on bench to close G14.",
        "naive_max_passing_backlash_deg": naive_pass_max,
        "deadband_aware_max_passing_backlash_deg": aware_pass_max,
        "rows": rows,
    }


def main() -> int:
    print(json.dumps(run_backlash_sweep(), indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

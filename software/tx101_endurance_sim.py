# SPDX-License-Identifier: Apache-2.0
"""72-hour continuous-duty endurance & thermal Monte Carlo screening simulator.

Pure Python stdlib (zero third-party runtime deps). Every baseline constant is
traced to DESIGN.md, BOM.md, or analysis/durability.md. Parameters that depend
on unclosed bench gates (G3 winding R_th/C_th & SKU brush life, G8 as-laid-out
PCB R_theta_ja, G12 belt tension curve) are explicitly flagged as parametric
screening inputs.

Usage:
    python software/tx101_endurance_sim.py
"""
from __future__ import annotations

import json
import math
import random
from dataclasses import asdict, dataclass

# --- Verified repo constants (DESIGN.md §2/§4, analysis/durability.md §1-2) ---
DRV8873_RDS_TYP_OHM = 0.150          # TI SLVSET1 typical @ 25 C
DRV8873_RDS_HOT_OHM = 0.225          # 1.5x hot derating -> exact 111.3 C @ 3 A, 55 C, 27.8 C/W
DRV8873_RTH_JA_TYP_C_W = 27.8        # TI SLVSET1 evaluation board basis
DRV8873_RTH_JA_G8_MAX_C_W = 35.0     # OPEN GATE G8 carrier PCB ceiling
DRV8873_TJ_DESIGN_MAX_C = 125.0      # Design ceiling
DRV8873_TJ_ABS_MAX_C = 150.0         # Operating absolute max

# Verified Branch A whole-task currents (analysis/durability.md §2)
BRANCH_A_TASK_I_M1_A = 0.386
BRANCH_A_TASK_I_M2_A = 0.599
BRANCH_A_TASK_I_M3_A = 0.643
BRANCH_A_CLAMP_I_A = 3.00

# Verified G15 active chopper energy per emergency stop (3.3 ohm HS25, 28.2 V clamp)
G15_HS25_J_PER_ESTOP = 0.99
G15_HS25_RATED_W = 25.0

# Verified Brush-life range (analysis/durability.md §1: ~8-12 months sustained station)
BRUSH_LIFE_HOURS_MIN = 8.0 * 30.4375 * 24.0   # ~5,844 h
BRUSH_LIFE_HOURS_MAX = 12.0 * 30.4375 * 24.0  # ~8,766 h

# Verified HTD-3M-324 peak differential belt tension bands (analysis/durability.md §1)
BELT_DT_J2_TASK_MAX_N = 82.1
BELT_DT_J3_TASK_MAX_N = 96.0
BELT_DT_J2_CAP_MIN_N = 189.0
BELT_DT_J3_CAP_MIN_N = 378.0


@dataclass(frozen=True)
class DutyProfile:
    name: str
    picks_per_hr_mean: float
    pick_duration_s_mean: float
    i_m2_active_a: float
    i_m3_active_a: float
    i_idle_hold_a: float
    stall_prob_per_pick: float
    stall_duration_s_mean: float
    estop_prob_per_hr: float


PROFILES: dict[str, DutyProfile] = {
    "tabletop_light": DutyProfile(
        name="tabletop_light",
        picks_per_hr_mean=60.0,
        pick_duration_s_mean=12.0,
        i_m2_active_a=BRANCH_A_TASK_I_M2_A,
        i_m3_active_a=BRANCH_A_TASK_I_M3_A,
        i_idle_hold_a=0.18,
        stall_prob_per_pick=0.002,
        stall_duration_s_mean=2.0,
        estop_prob_per_hr=0.10,
    ),
    "tabletop_heavy": DutyProfile(
        name="tabletop_heavy",
        picks_per_hr_mean=180.0,
        pick_duration_s_mean=14.0,
        i_m2_active_a=1.15,
        i_m3_active_a=1.05,
        i_idle_hold_a=0.35,
        stall_prob_per_pick=0.015,
        stall_duration_s_mean=4.0,
        estop_prob_per_hr=0.50,
    ),
    "sustained_clamp_fault": DutyProfile(
        name="sustained_clamp_fault",
        picks_per_hr_mean=12.0,
        pick_duration_s_mean=300.0,
        i_m2_active_a=BRANCH_A_CLAMP_I_A,
        i_m3_active_a=BRANCH_A_CLAMP_I_A,
        i_idle_hold_a=BRANCH_A_CLAMP_I_A,
        stall_prob_per_pick=0.0,
        stall_duration_s_mean=0.0,
        estop_prob_per_hr=2.0,
    ),
}


@dataclass(frozen=True)
class EnduranceSummary:
    profile: str
    ambient_c: float
    r_theta_ja_c_w: float
    duration_h: float
    n_runs: int
    total_picks_mean: float
    drv_tj_p50_c: float
    drv_tj_p95_c: float
    drv_tj_max_c: float
    frac_runs_exceeding_125c: float
    max_safe_i_cont_a: float
    motor_winding_max_est_c: float
    frac_runs_j2_winding_over_105c: float
    hs25_avg_power_w: float
    hs25_total_kj_mean: float
    brush_wear_pct_low: float
    brush_wear_pct_high: float
    belt_j2_headroom_x: float
    belt_j3_headroom_x: float
    note: str = "SIM_SCREENING_ONLY (G3/G8/G12/G15 bench gates remain OPEN)"


def drv8873_tj_c(
    i_rms_a: float,
    ambient_c: float,
    r_theta_ja_c_w: float = DRV8873_RTH_JA_TYP_C_W,
    r_ds_ohm: float = DRV8873_RDS_HOT_OHM,
) -> float:
    """Steady-state DRV8873HPWPR junction temperature (two-FET H-bridge path uses R_DS_HS+LS)."""
    p_cond_w = (i_rms_a ** 2) * r_ds_ohm
    return ambient_c + p_cond_w * r_theta_ja_c_w


def max_safe_continuous_current_a(
    ambient_c: float,
    r_theta_ja_c_w: float = DRV8873_RTH_JA_TYP_C_W,
    tj_limit_c: float = DRV8873_TJ_DESIGN_MAX_C,
    r_ds_ohm: float = DRV8873_RDS_HOT_OHM,
) -> float:
    """Maximum continuous current keeping DRV8873HPWPR Tj <= tj_limit_c."""
    headroom_c = max(0.0, tj_limit_c - ambient_c)
    return math.sqrt(headroom_c / (r_ds_ohm * r_theta_ja_c_w))


def _percentile(sorted_vals: list[float], p: float) -> float:
    if not sorted_vals:
        return 0.0
    idx = min(len(sorted_vals) - 1, max(0, int(round((len(sorted_vals) - 1) * p))))
    return sorted_vals[idx]


def run_72h_monte_carlo(
    profile: DutyProfile,
    ambient_c: float = 45.0,
    r_theta_ja_c_w: float = DRV8873_RTH_JA_TYP_C_W,
    duration_h: float = 72.0,
    n_runs: int = 200,
    seed: int = 101,
    # Parametric PMDC motor winding thermal resistance (freezes at OPEN GATE G3)
    winding_r_th_c_w: float = 8.5,
    motor_r_winding_ohm: float = 2.8,
) -> EnduranceSummary:
    """Run N stochastic 72-hour continuous-duty stations using 1-hour thermal blocks."""
    rng = random.Random(seed)
    tj_peaks: list[float] = []
    winding_peaks: list[float] = []
    total_picks_list: list[float] = []
    hs25_j_list: list[float] = []
    active_hours_list: list[float] = []
    n_hours = max(1, int(round(duration_h)))

    for _ in range(n_runs):
        run_tj_max = ambient_c
        run_wind_max = ambient_c
        run_picks = 0.0
        run_hs25_j = 0.0
        run_active_s = 0.0

        for _h in range(n_hours):
            # Sample pick count & ambient jitter (+/- 2.5 C garage HVAC swing)
            amb_h = ambient_c + rng.gauss(0.0, 2.5)
            picks = max(0.0, rng.gauss(profile.picks_per_hr_mean, max(1.0, 0.12 * profile.picks_per_hr_mean)))
            active_s = min(3600.0, picks * max(1.0, rng.gauss(profile.pick_duration_s_mean, 1.5)))
            stalls = sum(1 for _ in range(int(round(picks))) if rng.random() < profile.stall_prob_per_pick)
            stall_s = min(3600.0 - active_s, stalls * profile.stall_duration_s_mean)
            idle_s = max(0.0, 3600.0 - active_s - stall_s)

            # Hourly RMS current on heaviest coaxial driver (J2 / M2), capped by E2 3.00 A clamp
            i_act_h = min(BRANCH_A_CLAMP_I_A, profile.i_m2_active_a * max(0.75, rng.gauss(1.0, 0.08)))
            i_sq_avg = (
                active_s * (i_act_h ** 2)
                + stall_s * (BRANCH_A_CLAMP_I_A ** 2)
                + idle_s * (profile.i_idle_hold_a ** 2)
            ) / 3600.0
            i_rms_h = math.sqrt(i_sq_avg)

            # Check worst-case steady-state DRV8873 junction temperature
            tj_h = drv8873_tj_c(i_rms_h, amb_h, r_theta_ja_c_w=r_theta_ja_c_w)
            # Stall-burst thermal peak (conservatively blended 35% toward clamp for 4 s burst)
            if stall_s > 0.0:
                tj_stall = drv8873_tj_c(BRANCH_A_CLAMP_I_A, amb_h, r_theta_ja_c_w=r_theta_ja_c_w)
                tj_h = max(tj_h, 0.65 * tj_h + 0.35 * tj_stall)
            if tj_h > run_tj_max:
                run_tj_max = tj_h

            # Parametric PMDC copper-loss winding temp (1st-order steady bound; freezes at G3)
            p_cu_w = (i_rms_h ** 2) * motor_r_winding_ohm
            t_wind_h = amb_h + p_cu_w * winding_r_th_c_w
            if t_wind_h > run_wind_max:
                run_wind_max = t_wind_h

            # E-stop active chopper energy (HS25 3.3 ohm @ 0.99 J/stop)
            n_estops = max(
                0,
                int(round(rng.gauss(profile.estop_prob_per_hr, max(0.05, 0.5 * profile.estop_prob_per_hr)))),
            )
            run_hs25_j += n_estops * G15_HS25_J_PER_ESTOP
            run_picks += picks
            run_active_s += active_s + stall_s

        tj_peaks.append(run_tj_max)
        winding_peaks.append(run_wind_max)
        total_picks_list.append(run_picks)
        hs25_j_list.append(run_hs25_j)
        active_hours_list.append(run_active_s / 3600.0)

    tj_sorted = sorted(tj_peaks)
    exceed_125 = sum(1 for t in tj_peaks if t > DRV8873_TJ_DESIGN_MAX_C) / n_runs
    exceed_105 = sum(1 for t in winding_peaks if t > 105.0) / n_runs
    mean_hs25_j = sum(hs25_j_list) / n_runs
    mean_active_h = sum(active_hours_list) / n_runs

    return EnduranceSummary(
        profile=profile.name,
        ambient_c=ambient_c,
        r_theta_ja_c_w=r_theta_ja_c_w,
        duration_h=duration_h,
        n_runs=n_runs,
        total_picks_mean=round(sum(total_picks_list) / n_runs, 1),
        drv_tj_p50_c=round(_percentile(tj_sorted, 0.50), 2),
        drv_tj_p95_c=round(_percentile(tj_sorted, 0.95), 2),
        drv_tj_max_c=round(tj_sorted[-1], 2),
        frac_runs_exceeding_125c=round(exceed_125, 4),
        max_safe_i_cont_a=round(max_safe_continuous_current_a(ambient_c, r_theta_ja_c_w), 3),
        motor_winding_max_est_c=round(max(winding_peaks), 2),
        frac_runs_j2_winding_over_105c=round(exceed_105, 4),
        hs25_avg_power_w=round(mean_hs25_j / (duration_h * 3600.0), 5),
        hs25_total_kj_mean=round(mean_hs25_j / 1000.0, 4),
        brush_wear_pct_low=round(100.0 * mean_active_h / BRUSH_LIFE_HOURS_MAX, 3),
        brush_wear_pct_high=round(100.0 * mean_active_h / BRUSH_LIFE_HOURS_MIN, 3),
        belt_j2_headroom_x=round(BELT_DT_J2_CAP_MIN_N / BELT_DT_J2_TASK_MAX_N, 2),
        belt_j3_headroom_x=round(BELT_DT_J3_CAP_MIN_N / BELT_DT_J3_TASK_MAX_N, 2),
    )


def run_default_matrix() -> list[dict]:
    results: list[dict] = []
    for pname in ("tabletop_light", "tabletop_heavy", "sustained_clamp_fault"):
        for amb in (25.0, 45.0, 55.0):
            for rth in (DRV8873_RTH_JA_TYP_C_W, DRV8873_RTH_JA_G8_MAX_C_W):
                if pname == "tabletop_light" and rth == DRV8873_RTH_JA_G8_MAX_C_W and amb != 55.0:
                    continue
                results.append(asdict(run_72h_monte_carlo(PROFILES[pname], ambient_c=amb, r_theta_ja_c_w=rth)))
    return results


if __name__ == "__main__":
    print(json.dumps(run_default_matrix(), indent=2))

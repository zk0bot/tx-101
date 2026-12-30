# SPDX-License-Identifier: Apache-2.0
"""G12 first-power-on commissioning self-test CLI (pure Python stdlib).

Chains TX-101's software safety, sensing, comms, dataset, and power-budget
checks into a single deterministic JSON report before energizing physical hardware
or recording LeRobot v3 episodes:
  1. `g10_rs485_2mbaud_1khz`      - 6-encoder RS-485 conservative 1 kHz poll budget
  2. `g10_amt21_parity`           - 14-bit inverted even/odd parity flip detection
  3. `g10_brownout_zero_drift`    - 24 -> 15.5 -> 19.5 V B6 recovery, zero drift
  4. `g8_thermal_and_stall`       - 35 C/W 55 C derating & 3.0 s stall timeout
  5. `g12_keepout_and_retract`    - Default-on keep-out + live monotonic escape
  6. `s3_belt_slip_quarantine`    - 1-tooth 72T coaxial slip latches `belt_slip`
  7. `g15_bus_overvoltage`        - 33.5 V latches `bus_overvoltage`
  8. `s4_belt_pluck_and_stiffness`- FFT f1 pluck recovery + OLS compliance gate
  9. `g7_dataset_and_modality`    - GR00T v3->v2 modality.json schema check
 10. `b6_power_budget_anchor`     - 129.6 Wh / 22.99 W = 5.64 h & econ band
 11. `g12_arm_profile_and_absorb_bands` - tx101_arm_profile_v1 bias cancel, EWMA gate & safety priority
 12. `g4_g12_zero_slam_prelock_and_panel176_guard` - Zero-slam pre-lock & K_patch<=2 OODA triage guard
 13. `g11_g12_trial06_park_and_pad_tare_guard` - Safe park pan_near_home & pad self-friction tare
 14. `g11_interactive_probe_schema_alignment` - SO-101 interactive_probe / zk0-asset-index-v1 parity

SIM_SCREENING_ONLY: passing this software self-test does NOT close physical
gates G2-G15 or substitute for oscilloscope/thermal/impact bench tests.

Usage:
    python software/tx101_commissioning_selftest.py
"""
from __future__ import annotations

import json
import math
import time
from dataclasses import asdict, dataclass, replace

try:
    from tx101_arm_profile import (
        MAX_INCREMENTAL_TWIN_PATCHES,
        NO_SIM_SOLUTION_STATUS,
        build_interactive_probe_record,
        classify_deviation,
        compensate_command,
        default_arm_profile,
        tare_pad_self_friction,
        triage_sim_failure,
        update_residual_ewma,
        validate_profile,
        verify_safe_park_transition,
        verify_zero_slam_prelock,
    )
    from tx101_belt_diagnostics import (
        BELT_PRESETS,
        estimate_pluck_tension,
        fit_compliance_and_drift,
        target_freq_hz,
    )
    from tx101_dataset_guard import build_groot_modality_draft, validate_modality_draft
    from tx101_fault_soak import (
        scenario_brownout_zero_drift_recovery,
        scenario_g12_keepout_block,
        scenario_g12_safe_retract_escape,
        scenario_g15_bus_overvoltage,
        scenario_s3_single_tooth_belt_slip,
        scenario_stall_timeout_and_g8_derating,
    )
    from tx101_power_budget import DEFAULT_SCENARIOS, evaluate_power_scenario
    from tx101_rs485_budget import (
        amt21_check_word_valid,
        amt21_encode_14bit_word,
        evaluate_rs485_poll,
    )
except ImportError:  # pragma: no cover
    from software.tx101_arm_profile import (
        MAX_INCREMENTAL_TWIN_PATCHES,
        NO_SIM_SOLUTION_STATUS,
        build_interactive_probe_record,
        classify_deviation,
        compensate_command,
        default_arm_profile,
        tare_pad_self_friction,
        triage_sim_failure,
        update_residual_ewma,
        validate_profile,
        verify_safe_park_transition,
        verify_zero_slam_prelock,
    )
    from software.tx101_belt_diagnostics import (
        BELT_PRESETS,
        estimate_pluck_tension,
        fit_compliance_and_drift,
        target_freq_hz,
    )
    from software.tx101_dataset_guard import build_groot_modality_draft, validate_modality_draft
    from software.tx101_fault_soak import (
        scenario_brownout_zero_drift_recovery,
        scenario_g12_keepout_block,
        scenario_g12_safe_retract_escape,
        scenario_g15_bus_overvoltage,
        scenario_s3_single_tooth_belt_slip,
        scenario_stall_timeout_and_g8_derating,
    )
    from software.tx101_power_budget import DEFAULT_SCENARIOS, evaluate_power_scenario
    from software.tx101_rs485_budget import (
        amt21_check_word_valid,
        amt21_encode_14bit_word,
        evaluate_rs485_poll,
    )


@dataclass(frozen=True)
class SelfTestCheck:
    name: str
    gate: str
    passed: bool
    detail: str


def run_commissioning_selftest() -> dict:
    t0 = time.perf_counter()
    checks: list[SelfTestCheck] = []

    # 1. G10 RS-485 conservative 6-encoder @ 2 Mbaud / 1 kHz poll budget
    rs = evaluate_rs485_poll(n_encoders=6, baud=2_000_000, loop_hz=1_000, turnaround_us=50.0, interframe_us=25.0)
    checks.append(SelfTestCheck(
        "g10_rs485_2mbaud_1khz", "G10", rs.passes_80pct_budget,
        f"util={rs.bus_util_pct}% poll={rs.poll_total_us}us retries={rs.max_retries_within_80pct}",
    ))

    # 2. G10 AMT21 14-bit parity flip detection
    word = amt21_encode_14bit_word(0x2AAA)
    parity_ok = amt21_check_word_valid(word) and all(not amt21_check_word_valid(word ^ (1 << b)) for b in range(16))
    checks.append(SelfTestCheck("g10_amt21_parity", "G10", parity_ok, "16/16 single-bit flips detected"))

    # 3. G10 brownout zero-drift recovery
    bo = scenario_brownout_zero_drift_recovery()
    checks.append(SelfTestCheck("g10_brownout_zero_drift", "G10", bo.passed, bo.detail))

    # 4. G8 thermal derating & 3.0 s stall timeout
    st = scenario_stall_timeout_and_g8_derating()
    checks.append(SelfTestCheck("g8_thermal_and_stall", "G8", st.passed, st.detail))

    # 5. G12 keep-out block + live safe-retract escape
    ko = scenario_g12_keepout_block()
    esc = scenario_g12_safe_retract_escape()
    checks.append(SelfTestCheck("g12_keepout_and_retract", "G12", ko.passed and esc.passed, f"{ko.detail} | {esc.detail}"))

    # 6. S3 coaxial 1-tooth belt slip
    sl = scenario_s3_single_tooth_belt_slip()
    checks.append(SelfTestCheck("s3_belt_slip_quarantine", "G12", sl.passed, sl.detail))

    # 7. G15 bus overvoltage quarantine
    ov = scenario_g15_bus_overvoltage()
    checks.append(SelfTestCheck("g15_bus_overvoltage", "G15", ov.passed, ov.detail))

    # 8. S4 belt pluck FFT & OLS stiffness health
    pr = BELT_PRESETS["j2"]
    f_tgt = target_freq_hz(pr.placeholder_target_n, pr.span_m, pr.lambda_kg_per_m)
    fs = 4000.0
    sig = [math.sin(2.0 * math.pi * f_tgt * i / fs) * math.exp(-3.0 * i / fs) for i in range(1024)]
    pl = estimate_pluck_tension(sig, fs, pr)
    taus = [0.5, 1.0, 1.5, 2.0, 2.5, 3.0]
    sf = fit_compliance_and_drift(taus, [0.0040 * t for t in taus], baseline_compliance_rad_per_nm=0.0038)
    s4_ok = pl.status == "ok" and sf.status == "ok"
    checks.append(SelfTestCheck(
        "s4_belt_pluck_and_stiffness", "G12", s4_ok,
        f"f1={pl.peak_hz}Hz T={pl.tension_n}N stiff={sf.status}(R2={sf.r_squared})",
    ))

    # 9. G7 GR00T modality.json draft validation
    mod_errs = validate_modality_draft(build_groot_modality_draft())
    checks.append(SelfTestCheck("g7_dataset_and_modality", "G7", len(mod_errs) == 0, f"errors={len(mod_errs)}"))

    # 10. B6 power budget anchor & economized planning band
    pwr = {sc.name: evaluate_power_scenario(sc) for sc in DEFAULT_SCENARIOS}
    b6_ok = math.isclose(pwr["base_loads_only_anchor"].runtime_h, 5.64, abs_tol=0.01) and pwr["nominal_economized_6w_50pct"].in_planning_band
    checks.append(SelfTestCheck(
        "b6_power_budget_anchor", "B6", b6_ok,
        f"base={pwr['base_loads_only_anchor'].runtime_h}h nom_econ={pwr['nominal_economized_6w_50pct'].runtime_h}h",
    ))

    # 11. G12 per-arm calibration profile, EWMA gate & Navigator/Driver deviation bands
    prof = default_arm_profile()
    bias_rad = math.radians(0.5)
    prof_biased = replace(prof, encoder_offset_rad=(0.0, bias_rad, 0.0, 0.0, 0.0, 0.0))
    q_comp = compensate_command((0.0, bias_rad, 0.0, 0.0, 0.0, 0.0), (0, 0, 0, 0, 0, 0), prof_biased)
    ewma_skip_unsettled = update_residual_ewma(prof, (0.05,) * 6, settled=False, safety_fault_active=False) == prof
    ewma_skip_fault = update_residual_ewma(prof, (0.05,) * 6, settled=True, safety_fault_active=True) == prof
    ewma_ok = update_residual_ewma(prof, (0.02,) * 6, settled=True, safety_fault_active=False)
    dev_ok = (
        classify_deviation("chess_crowded_rank_pick_place", pose_err_mm=0.0, jaw_force_n=6.1, profile=prof)[0] == "SAFETY_STOP"
        and classify_deviation("chess_crowded_rank_pick_place", pose_err_mm=1.2, profile=prof)[0] == "ABSORB"
        and classify_deviation("chess_crowded_rank_pick_place", pose_err_mm=3.0, profile=prof)[0] == "COURSE_CORRECT"
        and classify_deviation("chess_crowded_rank_pick_place", pose_err_mm=6.0, profile=prof)[0] == "RESTART_OODA"
    )
    ap_ok = (
        len(validate_profile(prof)) == 0
        and abs(q_comp[1]) < 1e-9
        and ewma_skip_unsettled
        and ewma_skip_fault
        and ewma_ok.safety_ceilings == prof.safety_ceilings
        and dev_ok
    )
    checks.append(SelfTestCheck(
        "g12_arm_profile_and_absorb_bands", "G12", ap_ok,
        f"errs={len(validate_profile(prof))} cancel={abs(q_comp[1]):.1e}rad safety_ewma_ok={ap_ok}",
    ))

    # 12. G4/G12 zero-slam pre-lock (AMT212B-V + G2 brake + DRV8873H) & Panel #176 K_patch<=2 guard
    zs_bad_brake = verify_zero_slam_prelock((0.0,) * 6, (0.0, 0.05, 0.0, 0.0, 0.0, 0.0), brake_energized=True, torque_enabled=False)
    zs_bad_trq = verify_zero_slam_prelock((0.0,) * 6, (0.0, 0.0, 0.02, 0.0, 0.0, 0.0), brake_energized=False, torque_enabled=True)
    zs_ok_lock = verify_zero_slam_prelock((0.1,) * 6, (0.102,) * 6, brake_energized=True, torque_enabled=True)
    tr_err = triage_sim_failure("TWIN_ERROR", patch_count=MAX_INCREMENTAL_TWIN_PATCHES)
    tr_inf = triage_sim_failure("INFEASIBLE", patch_count=0)
    zs_ok = (
        (not zs_bad_brake[0])
        and (not zs_bad_trq[0])
        and zs_ok_lock[0]
        and tr_err["status"] == NO_SIM_SOLUTION_STATUS
        and tr_err["requires_cold_rebuild"] is True
        and tr_err["allow_reobserve"] is True
        and tr_inf["allow_reobserve"] is False
    )
    checks.append(SelfTestCheck(
        "g4_g12_zero_slam_prelock_and_panel176_guard", "G4/G12", zs_ok,
        f"brake_blk={not zs_bad_brake[0]} trq_blk={not zs_bad_trq[0]} lock_ok={zs_ok_lock[0]} k_patch={MAX_INCREMENTAL_TWIN_PATCHES}",
    ))

    # 13. G11/G12 trial06 safe park pan_near_home & pad self-friction tare guard
    pk_blk = verify_safe_park_transition((0.5, 0.0, 0.0, 0.0, 0.0, 0.0), (0.0,) * 6, z_retract_ok=False)
    pk_ret = verify_safe_park_transition((0.5, 0.0, 0.0, 0.0, 0.0, 0.0), (0.0,) * 6, z_retract_ok=True)
    pk_home = verify_safe_park_transition((0.05, 0.0, 0.0, 0.0, 0.0, 0.0), (0.0,) * 6, z_retract_ok=False)
    tare_drag = tare_pad_self_friction(0.164, 0.164, contact_margin=0.05)
    tare_hit = tare_pad_self_friction(0.26, 0.164, contact_margin=0.05)
    t6_ok = (not pk_blk[0]) and pk_ret[0] and pk_home[0] and (not tare_drag[1]) and tare_hit[1]
    checks.append(SelfTestCheck(
        "g11_g12_trial06_park_and_pad_tare_guard", "G11/G12", t6_ok,
        f"park_blk={not pk_blk[0]} park_ret={pk_ret[0]} drag_rej={not tare_drag[1]} hit_ok={tare_hit[1]}",
    ))

    # 14. G11 interactive_probe / zk0-asset-index-v1 tactile schema parity (fail-closed T1->T2)
    ip_sim = build_interactive_probe_record(
        object_class="wegiel30_pawn",
        jaw_width_at_current_knee_mm=16.0,
        touchdown_z_mm=24.0,
        cam_slip_tilt_deg=0.4,
        lift_onset_i_delta_a=0.18,
        is_physical_bench=False,
        g11_alpha_k_calibrated=False,
    )
    ip_bench = build_interactive_probe_record(
        object_class="wegiel30_pawn",
        jaw_width_at_current_knee_mm=16.0,
        touchdown_z_mm=24.0,
        cam_slip_tilt_deg=0.4,
        lift_onset_i_delta_a=0.18,
        is_physical_bench=True,
        g11_alpha_k_calibrated=True,
    )
    ip_ok = (
        ip_sim["trust_tier"] == "T1_ESTIMATE"
        and ip_bench["trust_tier"] == "T2_BENCH_VERIFIED"
        and all(k in ip_sim for k in ("jaw_width_at_current_knee_mm", "touchdown_z_mm", "cam_slip_tilt_deg", "lift_onset_i_delta_a"))
    )
    checks.append(SelfTestCheck(
        "g11_interactive_probe_schema_alignment", "G11", ip_ok,
        f"sim_tier={ip_sim['trust_tier']} bench_tier={ip_bench['trust_tier']}",
    ))

    passed_count = sum(1 for c in checks if c.passed)
    elapsed_ms = round((time.perf_counter() - t0) * 1000.0, 1)
    return {
        "note": "SIM_SCREENING_ONLY — software commissioning self-test; physical G2-G15 bench gates remain OPEN.",
        "total_checks": len(checks),
        "passed_checks": passed_count,
        "all_passed": passed_count == len(checks),
        "elapsed_ms": elapsed_ms,
        "checks": [asdict(c) for c in checks],
    }


def main() -> int:
    rep = run_commissioning_selftest()
    print(json.dumps(rep, indent=2))
    return 0 if rep["all_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())

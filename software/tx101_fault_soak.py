# SPDX-License-Identifier: Apache-2.0
"""G7 / G8 / G10 / G12 / G15 integrated multi-fault safety soak harness.

Exercises TX-101's software interlocks together deterministically across
injected hardware faults (no mocks of the safety logic itself — every guard,
state machine, and quarantine path executes end-to-end):
  1. `g12_keepout_block`: forbidden J2 harness-pinch command blocked safely
     without quarantining the episode; recovers on next safe pose.
  2. `brownout_zero_drift_recovery`: 24 V -> 15.5 V (< 16.5 V) -> 19.5 V
     (B6 UPS-compatible >= 19.0 V) recovers with zero drift & no blind home.
  3. `incremental_amt102v_rejected`: missing absolute encoder on J2 fails closed.
  4. `stall_timeout_quarantine`: 3.0 s high-current stall trips thermal guard,
     zeros torque, latches `stall_timeout`, and verifies G8 35 C/W derating.
  5. `s3_single_tooth_belt_slip`: coaxial slip > 2.5 deg latches `belt_slip`.
  6. `g15_bus_overvoltage`: 33.5 V (> 33.0 V) latches `bus_overvoltage`.
  7. `excessive_sag_witness_lockout`: > 5 deg outage sag locks motion until
     manual 3.2 mm M3 witness-pin zero confirmation at q = 0.
  8. `g12_safe_retract_escape`: recovers from violating pose (1.0, 0.0, 0.0)
     to (-0.2, -0.2, 0.2) via `plan_safe_retract()` monotonic tuck escape.

SIM_SCREENING_ONLY: software interlock verification does NOT close physical
gates G2-G15.

Usage:
    python software/tx101_fault_soak.py
"""
from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass

try:
    from tx101_collision_audit import is_pose_collision_safe
    from tx101_homing_recovery import AMT21HomingRecovery, EncoderSnapshot, HomingConfig
    from tx101_kinematics import BRANCH_A, joint_to_motor_rad
    from tx101_lerobot_adapter import MockTX101Transport, TX101Config, TX101Robot
    from tx101_thermal_guard import StallAndThermalGuard
except ImportError:  # pragma: no cover
    from software.tx101_collision_audit import is_pose_collision_safe
    from software.tx101_homing_recovery import AMT21HomingRecovery, EncoderSnapshot, HomingConfig
    from software.tx101_kinematics import BRANCH_A, joint_to_motor_rad
    from software.tx101_lerobot_adapter import MockTX101Transport, TX101Config, TX101Robot
    from software.tx101_thermal_guard import StallAndThermalGuard


@dataclass(frozen=True)
class FaultScenarioResult:
    name: str
    passed: bool
    detail: str


def _zero_action() -> dict[str, float]:
    return {
        "shoulder_pan.pos": 0.0,
        "shoulder_lift.pos": 0.0,
        "elbow_flex.pos": 0.0,
        "wrist_flex.pos": 0.0,
        "wrist_roll.pos": 0.0,
        "gripper.pos": 0.25,
    }


def _new_connected_robot(*, control_dt_s: float = 0.5, ambient_c: float = 45.0, r_theta_ja: float = 27.8) -> tuple[TX101Robot, MockTX101Transport]:
    tr = MockTX101Transport(BRANCH_A)
    cfg = TX101Config(
        control_dt_s=control_dt_s,
        ambient_c=ambient_c,
        pcb_r_theta_ja_c_w=r_theta_ja,
        enforce_g12_keepout=True,
    )
    bot = TX101Robot(config=cfg, transport=tr)
    bot.connect()
    return bot, tr


def scenario_g12_keepout_block() -> FaultScenarioResult:
    bot, tr = _new_connected_robot(control_dt_s=0.5)
    # Start cleanly at j2=1.0 rad, then command forbidden harness-pinch j2=1.2 rad (>62 deg)
    tr.set_joint_position("j2", 1.0)
    bot.reset_episode()
    bot.send_action({"shoulder_lift.pos": 1.2, "elbow_flex.pos": -0.6, "wrist_flex.pos": 0.0})
    obs_bad = bot.get_observation()
    blocked_ok = (
        bool(obs_bad["tx101.keepout_blocked"])
        and obs_bad["tx101.keepout_reason"] == "j2_harness_base_pinch"
        and not bool(obs_bad["tx101.episode_quarantined"])
    )
    reason_bad = str(obs_bad["tx101.keepout_reason"])
    # Recover cleanly from a neutral deck-clear starting pose into an elevated safe tabletop pose
    tr.set_joint_position("j2", 0.0)
    tr.set_joint_position("j3", 0.0)
    bot.reset_episode()
    bot.send_action({"shoulder_lift.pos": -0.2, "elbow_flex.pos": -0.2, "wrist_flex.pos": 0.2})
    obs_ok = bot.get_observation()
    recovered_ok = (not bool(obs_ok["tx101.keepout_blocked"])) and (not bool(obs_ok["tx101.episode_quarantined"]))
    tr.disconnect()
    ok = blocked_ok and recovered_ok
    return FaultScenarioResult("g12_keepout_block", ok, f"blocked={blocked_ok} reason={reason_bad} recovered={recovered_ok}")


def scenario_brownout_zero_drift_recovery() -> FaultScenarioResult:
    rec = AMT21HomingRecovery(HomingConfig())
    q_init = {"j1": 0.10, "j2": 0.20, "j3": -0.15}
    tm2, tm3 = joint_to_motor_rad(q_init["j2"], q_init["j3"], BRANCH_A.n_total)
    s_boot = rec.update(EncoderSnapshot(bus_v=24.0, q_abs_rad=q_init, motor_counters_retained=True, theta_m2_rad=tm2, theta_m3_rad=tm3))
    s_drop = rec.update(EncoderSnapshot(bus_v=15.5, q_abs_rad=q_init, brake_engaged=True))
    # Return to optional B6 UPS floor (19.5 V >= 19.0 V) with retained counters reset (cold brownout)
    s_rec = rec.update(EncoderSnapshot(bus_v=19.5, q_abs_rad=q_init, motor_counters_retained=False, brake_engaged=True))
    ok = (
        s_boot.motion_allowed
        and (not s_drop.motion_allowed)
        and s_drop.state == "brownout_hold"
        and s_rec.motion_allowed
        and s_rec.reason == "amt21_zero_drift_recovered"
        and (not s_rec.requires_witness_home)
        and s_rec.drift_rad == 0.0
    )
    return FaultScenarioResult("brownout_zero_drift_recovery", ok, f"drop={s_drop.state} rec={s_rec.reason} drift={s_rec.drift_rad}")


def scenario_incremental_amt102v_rejected() -> FaultScenarioResult:
    rec = AMT21HomingRecovery(HomingConfig())
    st = rec.update(
        EncoderSnapshot(
            bus_v=24.0,
            q_abs_rad={"j1": 0.0, "j2": 0.0, "j3": 0.0},
            abs_encoder_present={"j1": True, "j2": False, "j3": True},
        )
    )
    ok = (not st.motion_allowed) and st.state == "fault_incremental_rejected"
    return FaultScenarioResult("incremental_amt102v_rejected", ok, f"state={st.state} reason={st.reason}")


def scenario_stall_timeout_and_g8_derating() -> FaultScenarioResult:
    # Verify dynamic G8 derating ceiling at 35 C/W, 55 C (< 3.0 A)
    g8_guard = StallAndThermalGuard(ambient_c=55.0, r_theta_ja_c_w=35.0, stall_timeout_s=3.0)
    derated_ok = g8_guard.i_limit_a < 3.0

    bot, tr = _new_connected_robot(control_dt_s=0.5, ambient_c=45.0, r_theta_ja=27.8)
    act = _zero_action()
    # Inject sustained 2.8 A stall with zero velocity across 7 ticks (3.5 s > 3.0 s)
    for _ in range(7):
        tr._i_m2_a = 2.8
        tr._dq["j2"] = 0.0
        bot.send_action(act)
    obs = bot.get_observation()
    ok = (
        derated_ok
        and bool(obs["tx101.stall_fault"])
        and bool(obs["tx101.episode_quarantined"])
        and obs["tx101.quarantine_reason"] == "stall_timeout"
        and obs["tx101.i_limit_derated_a"] == 0.0
    )
    tr.disconnect()
    return FaultScenarioResult(
        "stall_timeout_and_g8_derating",
        ok,
        f"g8_i_lim={g8_guard.i_limit_a:.3f}A reason={obs['tx101.quarantine_reason']} i_out={obs['tx101.i_limit_derated_a']}",
    )


def scenario_s3_single_tooth_belt_slip() -> FaultScenarioResult:
    bot, tr = _new_connected_robot(control_dt_s=0.02)
    bot.send_action(_zero_action())
    # J2 72T pulley: 1 tooth = 5.0 deg at joint -> multiply by N_total at motor
    tr.inject_slip(math.radians(5.0) * bot.config.branch.n_total, 0.0)
    bot.send_action(_zero_action())
    obs = bot.get_observation()
    tr.disconnect()
    ok = bool(obs["tx101.episode_quarantined"]) and obs["tx101.quarantine_reason"] == "belt_slip"
    return FaultScenarioResult("s3_single_tooth_belt_slip", ok, f"reason={obs['tx101.quarantine_reason']}")


def scenario_g15_bus_overvoltage() -> FaultScenarioResult:
    bot, tr = _new_connected_robot(control_dt_s=0.02)
    bot.send_action(_zero_action())
    tr.set_bus_voltage(33.5)
    bot.send_action(_zero_action())
    obs = bot.get_observation()
    tr.disconnect()
    ok = bool(obs["tx101.bus_fault"]) and bool(obs["tx101.episode_quarantined"]) and obs["tx101.quarantine_reason"] == "bus_overvoltage"
    return FaultScenarioResult("g15_bus_overvoltage", ok, f"reason={obs['tx101.quarantine_reason']}")


def scenario_excessive_sag_witness_lockout() -> FaultScenarioResult:
    rec = AMT21HomingRecovery(HomingConfig())
    q0 = {"j1": 0.0, "j2": 0.0, "j3": 0.0}
    rec.update(EncoderSnapshot(bus_v=24.0, q_abs_rad=q0))
    rec.update(EncoderSnapshot(bus_v=14.0, q_abs_rad=q0, brake_engaged=True))
    # Return with 7 deg sag (> 5 deg G2 limit) -> must lock until witness pin confirmation
    s_sag = rec.update(EncoderSnapshot(bus_v=24.0, q_abs_rad={"j1": 0.0, "j2": math.radians(7.0), "j3": 0.0}, brake_engaged=True))
    s_pin = rec.confirm_witness_zero(EncoderSnapshot(bus_v=24.0, q_abs_rad=q0, brake_engaged=True))
    ok = (
        (not s_sag.motion_allowed)
        and s_sag.requires_witness_home
        and s_sag.reason == "excessive_outage_sag"
        and s_pin.motion_allowed
        and s_pin.reason == "witness_pin_zero_confirmed"
    )
    return FaultScenarioResult("excessive_sag_witness_lockout", ok, f"sag={s_sag.reason} pin={s_pin.reason}")


def scenario_g12_safe_retract_escape() -> FaultScenarioResult:
    bot, tr = _new_connected_robot(control_dt_s=0.05)
    # Place arm at the Sprint 24 violating pose (1.0, 0.0, 0.0) and recover via monotonic tuck escape
    tr.set_joint_position("j2", 1.0)
    tr.set_joint_position("j3", 0.0)
    tr.set_joint_position("j4", 0.0)
    bot.reset_episode()
    res = bot.retract_safely((-0.2, -0.2, 0.2))
    obs = bot.get_observation()
    tr.disconnect()
    safe_end, end_reason = is_pose_collision_safe(*res.final_pose)
    ok = (
        res.completed
        and res.plan.strategy == "escape_lift_then_direct"
        and res.ticks >= 1
        and safe_end
        and (not bool(obs["tx101.keepout_blocked"]))
        and (not bool(obs["tx101.episode_quarantined"]))
    )
    return FaultScenarioResult(
        "g12_safe_retract_escape",
        ok,
        f"strategy={res.plan.strategy} ticks={res.ticks} end_safe={safe_end} ({end_reason}) abort={res.aborted_reason}",
    )


def run_multi_fault_soak(cycles: int = 10) -> dict:
    if cycles < 1:
        raise ValueError("cycles must be >= 1")
    scenarios = (
        scenario_g12_keepout_block,
        scenario_brownout_zero_drift_recovery,
        scenario_incremental_amt102v_rejected,
        scenario_stall_timeout_and_g8_derating,
        scenario_s3_single_tooth_belt_slip,
        scenario_g15_bus_overvoltage,
        scenario_excessive_sag_witness_lockout,
        scenario_g12_safe_retract_escape,
    )
    total_events = 0
    passed_events = 0
    last_results: list[dict] = []
    for _ in range(cycles):
        cur = [asdict(fn()) for fn in scenarios]
        total_events += len(cur)
        passed_events += sum(1 for r in cur if r["passed"])
        last_results = cur
    return {
        "note": "SIM_SCREENING_ONLY — integrated software interlock soak; physical G2-G15 gates remain OPEN.",
        "cycles": cycles,
        "scenarios_per_cycle": len(scenarios),
        "total_fault_events": total_events,
        "passed_fault_events": passed_events,
        "all_passed": passed_events == total_events,
        "scenarios": last_results,
    }


def main() -> int:
    report = run_multi_fault_soak(cycles=10)
    print(json.dumps(report, indent=2))
    return 0 if report["all_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())

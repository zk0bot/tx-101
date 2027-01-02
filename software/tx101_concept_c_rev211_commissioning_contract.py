#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Stage-2 Concept C-Rev2.11 Machine-Readable Firmware Limits & Bench Commissioning Contract.

Derives a single deterministic, firmware-ingestible safety and bench-acceptance contract
directly from primary verified MuJoCo 4.2.0 screening JSONs and hardware kitting JSONs:
  - simulation/concept_c_rev211_physics_results.json
  - docs/concept_c_rev211_hardware_kit.json
  - docs/concept_c_rev211_part_schedule.json

Emits:
  - docs/concept_c_rev211_commissioning_contract.json
  - docs/concept_c_rev211_commissioning_contract.md

Honesty Fence: SIM_SCREENING_ONLY · Physical Bench Gates G2-G15 OPEN ·
stage2_full_metal_ready = false · zero purchases & zero supplier outreach.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

SOFT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SOFT_DIR.parent
PHYS_JSON = REPO_ROOT / "simulation" / "concept_c_rev211_physics_results.json"
KIT_JSON = REPO_ROOT / "docs" / "concept_c_rev211_hardware_kit.json"
SCHED_JSON = REPO_ROOT / "docs" / "concept_c_rev211_part_schedule.json"
OUT_JSON = REPO_ROOT / "docs" / "concept_c_rev211_commissioning_contract.json"
OUT_MD = REPO_ROOT / "docs" / "concept_c_rev211_commissioning_contract.md"


def build_commissioning_contract() -> dict[str, Any]:
    phys = json.loads(PHYS_JSON.read_text(encoding="utf-8"))
    kit = json.loads(KIT_JSON.read_text(encoding="utf-8"))
    sched = json.loads(SCHED_JSON.read_text(encoding="utf-8"))

    sa = phys["static_and_safety_audit"]
    bt = sa["belt_tension_audit_n"]
    th = sa["dome_thermal_screening_budget"]
    j56 = sa["j5_j6_actuator_and_pinch_audit"]
    obs = sa["coaxial_slip_observer_selftest"]

    r_max_m = float(sa["full_reach_mm"]) * 1e-3
    m11 = float(sa["m11_j1_inertia_with_500g_kgm2"])
    sls_slew_min_s = 2.80  # Rounded up from exact 2.7909 s so peak TCP speed <= 0.400 m/s
    dtheta_90 = math.pi / 2.0
    v_peak_2p80 = round((1.5 * dtheta_90 / sls_slew_min_s) * r_max_m, 4)
    tau_peak_2p80 = round(m11 * (6.0 * dtheta_90 / (sls_slew_min_s ** 2)), 3)

    contract: dict[str, Any] = {
        "schema": "tx101_stage2_commissioning_contract_v1",
        "variant": "c_rev211",
        "status": "SIM_SCREENING_ONLY",
        "open_gates": "G2-G15 OPEN",
        "stage2_full_metal_ready": False,
        "physical_bench_signoff_complete": False,
        "kinematics_and_mass": {
            "L1_mm": 161.3,
            "L2_mm": 182.0,
            "L3_mm": 130.5,
            "J2_z_mm": 216.0,
            "full_reach_mm": sa["full_reach_mm"],
            "saucer_base_od_mm": 272.0,
            "recommended_tabletop_keepout_radius_mm": 145.0,
            "coaxial_coupling_ratio_c": phys["coaxial_coupling_c"],
            "cad_solid_count": phys["cad_solid_count"],
            "cad_total_robot_kg": phys["cad_total_robot_kg"],
            "modeled_cots_count": kit["modeled_cots_part_count"],
            "unmodeled_g6_hardware_pcs_per_arm": kit["unmodeled_g6_total_pcs_per_arm"],
        },
        "firmware_torque_and_slew_limits": {
            "assumed_dome_ambient_c": th["assumed_dome_ambient_c"],
            "hot_continuous_caps_nm": {
                "J1": sa["j1_cont_rating_nm"],
                "J2_coupled_drive": sa["j2_cont_hot_65c_amb_nm"],
                "J3_drive": sa["j3_cont_hot_65c_amb_nm"],
                "J4": sa["j4_cont_hot_nm"],
                "J5": j56["j5_cont_hot_nm"],
                "J6_motor": 0.60,
            },
            "worst_case_500g_screening_nm": {
                "J2_coupled_drive": sa["worst_case_j2_coupled_drive_500g_nm"],
                "J3_drive": sa["worst_case_j3_drive_500g_nm"],
                "J4": sa["worst_case_j4_500g_nm"],
                "J5_eccentric_25mm": j56["j5_eccentric_500g_25mm_nm"],
            },
            "worst_case_500g_screening_utilization_pct": {
                "J2_coupled_drive": sa["j2_hot_utilization_pct"],
                "J3_drive": round(100.0 * sa["worst_case_j3_drive_500g_nm"] / sa["j3_cont_hot_65c_amb_nm"], 1),
                "J4": round(100.0 * sa["worst_case_j4_500g_nm"] / sa["j4_cont_hot_nm"], 1),
                "J5_eccentric_25mm": round(100.0 * j56["j5_eccentric_500g_25mm_nm"] / j56["j5_cont_hot_nm"], 1),
            },
            "j1_90deg_cubic_slew_policy": {
                "m11_with_500g_kgm2": m11,
                "unconstrained_1p00s_tau_nm": sa["tau_j1_90deg_1s_smooth_500g_nm"],
                "unconstrained_1p00s_allowed": False,
                "motor_torque_floor_s": 1.10,
                "motor_torque_floor_tau_nm": sa["tau_j1_90deg_1p10s_smooth_500g_nm"],
                "motor_torque_floor_util_pct": round(100.0 * sa["tau_j1_90deg_1p10s_smooth_500g_nm"] / sa["j1_cont_rating_nm"], 1),
                "sls_0p40mps_min_slew_s": sls_slew_min_s,
                "sls_0p40mps_peak_tcp_speed_mps": v_peak_2p80,
                "sls_0p40mps_peak_tau_nm": tau_peak_2p80,
            },
            "j6_gripper_limits": {
                "hold_power_foldback_w": j56["j6_hold_power_cap_w"],
                "est_case_temp_25c_amb_c": j56["j6_est_case_temp_25c_amb_c"],
                "max_pinch_force_per_jaw_n": j56["j6_max_pinch_force_per_jaw_n"],
                "iso15066_hand_pinch_limit_n": j56["j6_iso15066_hand_pinch_limit_n"],
                "max_pad_pressure_ncm2": j56["j6_pad_contact_pressure_ncm2"],
                "iso15066_pressure_limit_ncm2": j56["j6_iso15066_pressure_limit_ncm2"],
                "iso13732_touch_temp_limit_c": j56["j6_iso13732_burn_limit_c"],
                "hardware_current_limit_required": j56["j6_hardware_current_limit_required"],
                "tactile_default": "G11-FTO strain-gauge (LPS28DFW strictly lab-only)",
            },
            "belt_steady_work_fos": {
                "j2_9mm_3mgt": bt["j2_9mm_3mgt_work_fos"],
                "j3_base_9mm_3mgt": bt["j3_base_9mm_3mgt_work_fos"],
                "j3_elbow_15mm_3mgt": bt["j3_elbow_15mm_3mgt_work_fos"],
            },
        },
        "safety_supervision_and_brakes": {
            "hardware_pl_d_sls_sto_required": sa["hardware_pl_d_sls_sto_required"],
            "coaxial_slip_observer_trip_deg": obs["nominal"]["threshold_deg"],
            "estop_decel_policy": "Controlled active decel (DRV8873H + 28-30 V brake chopper) prior to passive SWB-01 brake drop on non-catastrophic stops",
            "swb01_brake_hold_nm": {
                "J2": sa["swb01_rear_brake_hold_j2_nm"],
                "J3": sa["swb01_rear_brake_hold_j3_nm"],
            },
            "swb01_brake_fos_500g": {
                "J2": sa["swb01_rear_brake_j2_fos"],
                "J3": sa["swb01_rear_brake_j3_fos"],
            },
            "swb01_pwm_hold_w_each": th["swb01_pwm_12v_hold_w_each"],
            "swb01_manual_release_requirement": sa["swb01_manual_release_method"],
            "iso15066_sls_zones": {
                "general_work_max_tcp_mps": 0.40,
                "tabletop_z_pinch_and_skull_max_tcp_mps": 0.15,
                "recommended_head_margin_max_tcp_mps": 0.13,
                "excluded_zones": [
                    "ISO/TS 15066 Face zone (65 N limit, requires <=0.113 m/s)",
                    "Rigid vertical-fixture clamping corridors",
                ],
                "screening_worst_forces_n": {
                    "hand_3d_reduced_0p40mps": sa["h3_worst_hand_3d_reduced_0p40mps_n"],
                    "nonsingular_unreduced_0p40mps": sa["h3_worst_nonsingular_unreduced_0p40mps_n"],
                    "tabletop_z_pinch_0p15mps": sa["h3_worst_pinch_z_0p15mps_n"],
                    "skull_3d_worst_0p15mps": sa["h3_worst_head_3d_0p15mps_n"],
                },
            },
            "bench_clamping": {
                "requires_4x_m6_bench_clamp_for_powered_ops": sa["requires_bench_clamp_for_powered_ops"],
                "unclamped_static_tip_margin_0g_mm": sa["tip_margin_static_unclamped_0g_mm"],
                "unclamped_static_tip_margin_500g_mm": sa["tip_margin_static_unclamped_500g_mm"],
            },
        },
        "physical_bench_acceptance_gates": [
            {
                "gate": "G2 / G3",
                "status": "OPEN",
                "subsystem": "Gates PowerGrip GT3 Belts & Ø18 mm Elbow Backside Idler",
                "pass_criterion": (
                    f"Zero tooth-jump across steady loads ({bt['j2_9mm_3mgt_static_n']}/{bt['j3_base_9mm_3mgt_static_n']}/{bt['j3_elbow_15mm_3mgt_static_n']} N), "
                    f"forward E-stop slams ({bt['j2_9mm_3mgt_estop_peak_n']}/{bt['j3_elbow_15mm_3mgt_estop_peak_n']} N), and back-drive slip upper bounds "
                    f"({bt['j2_9mm_3mgt_backdrive_slip_upper_n']}/{bt['j3_elbow_15mm_3mgt_backdrive_slip_upper_n']} N) on 414-3MGT-09 / 360-3MGT-09 / 426-3MGT-15 "
                    "with >=6 teeth in mesh, Ø18.0 mm smooth flat roller TIR <= 0.05 mm (2× 625-2RS + Class 10.9 M5 shoulder bolt), and zero bolt slip."
                ),
            },
            {
                "gate": "G4 / G9",
                "status": "OPEN",
                "subsystem": "PL d Dual-Channel SLS/STO, Coaxial Slip Observer & SWB-01 Release",
                "pass_criterion": (
                    "Hardware dual-channel SLS/STO enforces <=0.40 m/s work / <=0.15 m/s pinch-skull caps (J1 cubic slew >=2.80 s); "
                    "coaxial AMT212D-V slip observer trips deterministically at >=2.5 deg; 24 V battery-backed SWB-01 manual release verified per ISO 10218-1; "
                    "unbraked J4 (0.882 N·m w/ 500 g) power-loss droop measured and bounded."
                ),
            },
            {
                "gate": "G5 / G10",
                "status": "OPEN",
                "subsystem": "Full-Load 500 g Thermal Soak (Dome, Passive J1 Base & J6 Sleeve)",
                "pass_criterion": (
                    f"Under continuous 500 g duty cycle in 25-35 C room ambient: (a) forced-air dome at {th['dome_steady_heat_est_w']} W I^2R load stays <=65 C internal air / <=85 C ferrite "
                    "(escalate 40×10 -> 40×20 mm high-SP fan if hot spots approach 65 C); (b) unventilated base_shell J1 GM8724 stays within insulation class; "
                    f"(c) 2-piece 6061-T6 j6_motor_sleeve + TIM/grease bridge stays <= {j56['j6_iso13732_burn_limit_c']} C (ISO 13732-1) at {j56['j6_hold_power_cap_w']} W hold foldback."
                ),
            },
            {
                "gate": "G6",
                "status": "OPEN",
                "subsystem": "Machining Tolerances, Fits & Assembly Verification",
                "pass_criterion": (
                    f"All {sched['part_count_c_rev211']} parts conform to H7/js6 bearing fits (6810-2RS Ø65 H7/Ø50 js6, 6804-2RS Ø32 H7/Ø20 js6, 4x F684ZZ Ø9 H7 + pre-G6 S4B-2 2x MR74ZZ Ø6.985 +/-0.010 mm POM press-fit), "
                    "9/9 flat laser plates match 0.0000% DXF parity, split clamshell guards assemble tool-free with ISO 13857 Table 4 slot depth (>= 14.2 mm flush-bolted; 14.30 mm nominal ahead of 14T pinion), "
                    "and all 4× M6 bench clamp bolts + 6× Ø3 mm dowel pins engage cleanly."
                ),
            },
            {
                "gate": "G11 / G15 / COO",
                "status": "OPEN",
                "subsystem": "Tactile Calibration, Active Brake Chopper & Written USMCA COO",
                "pass_criterion": (
                    "G11-FTO strain-gauge pads calibrated (dead-weight + zero-crush egg <=2.5 N/jaw; LPS28DFW strictly lab-only); "
                    "G15 28-30 V active brake chopper bounds regen bus below 33.5 V overvoltage latch; "
                    "written factory COO & custom >=32 mm rear-shaft drawings obtained for Pittman 14203+PLG52, SWB-01, J4-J6 gearmotors (locking J6 winding R for 1.2 W -> 10.7 N), and AMT212D-V."
                ),
            },
        ],
    }
    return contract


def verify_contract_selfcheck(contract: dict[str, Any]) -> dict[str, Any]:
    """Pure-stdlib deterministic self-check asserting every safety invariant of the contract."""
    lim = contract["firmware_torque_and_slew_limits"]
    sl = lim["j1_90deg_cubic_slew_policy"]
    saf = contract["safety_supervision_and_brakes"]
    z = saf["iso15066_sls_zones"]["screening_worst_forces_n"]
    j6 = lim["j6_gripper_limits"]

    checks = {
        "honesty_fences_open": (
            contract["status"] == "SIM_SCREENING_ONLY"
            and contract["open_gates"] == "G2-G15 OPEN"
            and contract["stage2_full_metal_ready"] is False
            and contract["physical_bench_signoff_complete"] is False
        ),
        "j1_1p00s_blocked_and_sls_floor_clears_0p40mps": (
            sl["unconstrained_1p00s_allowed"] is False
            and sl["unconstrained_1p00s_tau_nm"] > lim["hot_continuous_caps_nm"]["J1"]
            and sl["motor_torque_floor_tau_nm"] <= lim["hot_continuous_caps_nm"]["J1"]
            and sl["sls_0p40mps_min_slew_s"] >= 2.80
            and sl["sls_0p40mps_peak_tcp_speed_mps"] <= 0.400
            and sl["sls_0p40mps_peak_tau_nm"] <= lim["hot_continuous_caps_nm"]["J1"]
        ),
        "all_joints_under_hot_65c_continuous_cap": (
            set(lim["worst_case_500g_screening_utilization_pct"].keys())
            == {"J2_coupled_drive", "J3_drive", "J4", "J5_eccentric_25mm"}
            and all(0.0 < v <= 100.0 for v in lim["worst_case_500g_screening_utilization_pct"].values())
        ),
        "swb01_brakes_above_2x_fos": (
            saf["swb01_brake_fos_500g"]["J2"] >= 2.0
            and saf["swb01_brake_fos_500g"]["J3"] >= 2.0
        ),
        "belts_above_1p5x_steady_work_fos": (
            len(lim["belt_steady_work_fos"]) == 3
            and all(v >= 1.5 for v in lim["belt_steady_work_fos"].values())
        ),
        "iso15066_h3_all_zones_within_limits": (
            z["hand_3d_reduced_0p40mps"] <= 280.0
            and z["nonsingular_unreduced_0p40mps"] <= 280.0
            and z["tabletop_z_pinch_0p15mps"] <= 140.0
            and z["skull_3d_worst_0p15mps"] <= 130.0
        ),
        "j6_pinch_pressure_and_thermal_safe": (
            j6["max_pinch_force_per_jaw_n"] <= j6["iso15066_hand_pinch_limit_n"]
            and j6["max_pad_pressure_ncm2"] <= j6["iso15066_pressure_limit_ncm2"]
            and j6["est_case_temp_25c_amb_c"] <= j6["iso13732_touch_temp_limit_c"]
            and j6["hold_power_foldback_w"] <= 1.2
            and j6["hardware_current_limit_required"] is True
        ),
        "coax_slip_clamping_and_tip_margins_enforced": (
            saf["coaxial_slip_observer_trip_deg"] == 2.5
            and saf["hardware_pl_d_sls_sto_required"] is True
            and saf["bench_clamping"]["requires_4x_m6_bench_clamp_for_powered_ops"] is True
            and saf["bench_clamping"]["unclamped_static_tip_margin_0g_mm"] > 15.0
            and saf["bench_clamping"]["unclamped_static_tip_margin_500g_mm"] > 15.0
        ),
        "all_physical_gates_marked_open": (
            len(contract["physical_bench_acceptance_gates"]) >= 5
            and all(g["status"] == "OPEN" for g in contract["physical_bench_acceptance_gates"])
        ),
        "hot_continuous_caps_uniform_nm_units": (
            set(lim["hot_continuous_caps_nm"].keys())
            == {"J1", "J2_coupled_drive", "J3_drive", "J4", "J5", "J6_motor"}
            and all(0.0 < v <= 10.0 for v in lim["hot_continuous_caps_nm"].values())
        ),
    }
    return {
        "passed": all(checks.values()),
        "checks_passed": sum(1 for v in checks.values() if v),
        "checks_total": len(checks),
        "checks": checks,
    }


def render_markdown(contract: dict[str, Any], sc: dict[str, Any]) -> str:
    lim = contract["firmware_torque_and_slew_limits"]
    sl = lim["j1_90deg_cubic_slew_policy"]
    saf = contract["safety_supervision_and_brakes"]
    j6 = lim["j6_gripper_limits"]
    km = contract["kinematics_and_mass"]
    wc = lim["worst_case_500g_screening_nm"]
    bc = saf["bench_clamping"]

    lines = [
        "# TX-101 Stage-2 `Concept C-Rev2.11` Firmware Limits & Physical Bench Commissioning Contract",
        "",
        "> **Status:** `SIM_SCREENING_ONLY` · Physical Bench Gates **`G2–G15 OPEN`** · `stage2_full_metal_ready = false` · `physical_bench_signoff_complete = false`",
        f"> **Auto-Generated From:** [`simulation/concept_c_rev211_physics_results.json`](../simulation/concept_c_rev211_physics_results.json), [`docs/concept_c_rev211_hardware_kit.json`](concept_c_rev211_hardware_kit.json), and [`docs/concept_c_rev211_part_schedule.json`](concept_c_rev211_part_schedule.json) (`{sc['checks_passed']}/{sc['checks_total']}` deterministic contract invariants PASS; machine-readable contract at [`docs/concept_c_rev211_commissioning_contract.json`](concept_c_rev211_commissioning_contract.json)).",
        "",
        "---",
        "",
        "## 1. Firmware Continuous Torque & Slew Caps (`65 °C` Internal Dome Screening)",
        "",
        f"- **Geometry & Mass Lock:** `L1 = {km['L1_mm']} mm`, `L2 = {km['L2_mm']} mm`, `L3 = {km['L3_mm']} mm`, `R = {km['full_reach_mm']} mm`, `J2_Z = {km['J2_z_mm']} mm`, coaxial coupling `c = {km['coaxial_coupling_ratio_c']}`, exact OCCT mass `{km['cad_total_robot_kg']} kg` (`{km['cad_solid_count']}` solids, `{km['modeled_cots_count']}` modeled COTS, `{km['unmodeled_g6_hardware_pcs_per_arm']}` unmodeled `G6` hardware pcs/arm).",
        f"- **Mandatory Bench Clamping & Keep-Out:** `4× M6` base-plate bench clamp bolts **required for all powered operations** (unclamped static tip margins: `+{bc['unclamped_static_tip_margin_0g_mm']} mm` unloaded / `+{bc['unclamped_static_tip_margin_500g_mm']} mm` w/ `500 g` inside `R = {km['saucer_base_od_mm'] / 2.0:.0f} mm`). Maintain `r_clear >= {km['recommended_tabletop_keepout_radius_mm']:.0f} mm` open-tabletop keep-out zone around the `Ø{km['saucer_base_od_mm']:.0f} mm` saucer.",
        "",
        "| Axis / Limit | Firmware Continuous Cap | `500 g` Screening Peak / Util | Mandatory Enforcement Policy |",
        "| :--- | :---: | :---: | :--- |",
        f"| **`J1` Base Slew** | **`{lim['hot_continuous_caps_nm']['J1']} N·m`** | `1.00 s` = `{sl['unconstrained_1p00s_tau_nm']} N·m` (**BLOCKED**) · `{sl['motor_torque_floor_s']:.2f} s` = `{sl['motor_torque_floor_tau_nm']} N·m` (`{sl['motor_torque_floor_util_pct']}%`) · **`>= {sl['sls_0p40mps_min_slew_s']:.2f} s` SLS** = **`{sl['sls_0p40mps_peak_tau_nm']} N·m`** (`{sl['sls_0p40mps_peak_tcp_speed_mps']:.4f} <= 0.40 m/s`) | Firmware rejects `90°` slew `< {sl['motor_torque_floor_s']:.2f} s` (motor floor) and enforces **`>= {sl['sls_0p40mps_min_slew_s']:.2f} s`** under ISO/TS 15066 `0.40 m/s` SLS. |",
        f"| **`J2` Coupled Shoulder Drive** | **`{lim['hot_continuous_caps_nm']['J2_coupled_drive']} N·m`** | `{lim['worst_case_500g_screening_utilization_pct']['J2_coupled_drive']}%` (`{wc['J2_coupled_drive']} N·m`, `SWB-01` `{saf['swb01_brake_fos_500g']['J2']}×`) | Coupled coaxial tendon (`c = {km['coaxial_coupling_ratio_c']}`); active decel before `SWB-01` brake drop. |",
        f"| **`J3` Elbow Drive** | **`{lim['hot_continuous_caps_nm']['J3_drive']} N·m`** | `{lim['worst_case_500g_screening_utilization_pct']['J3_drive']}%` (`{wc['J3_drive']} N·m`, `SWB-01` `{saf['swb01_brake_fos_500g']['J3']}×`) | Coaxial `AMT212D-V` slip observer trips at **`>= {saf['coaxial_slip_observer_trip_deg']}°`**. |",
        f"| **`J4` Wrist Pitch** | **`{lim['hot_continuous_caps_nm']['J4']} N·m`** | `{lim['worst_case_500g_screening_utilization_pct']['J4']}%` (`{wc['J4']} N·m`) | Unbraked axis — measure power-loss droop during `G4/G9` bench bring-up. |",
        f"| **`J5` Wrist Roll** | **`{lim['hot_continuous_caps_nm']['J5']} N·m`** | `{lim['worst_case_500g_screening_utilization_pct']['J5_eccentric_25mm']}%` (`{wc['J5_eccentric_25mm']} N·m` @ `25 mm` eccentric `500 g`) | Standard `24 V` current limit. |",
        f"| **`J6` Gripper Pinch & Foldback** | **`<= {lim['hot_continuous_caps_nm']['J6_motor']:.2f} N·m` / `<= {j6['max_pinch_force_per_jaw_n']} N/jaw` / `<= {j6['hold_power_foldback_w']} W`** | `{j6['max_pad_pressure_ncm2']} N/cm²` (`<< {j6['iso15066_pressure_limit_ncm2']:.0f}`), `{j6['est_case_temp_25c_amb_c']} °C <= {j6['iso13732_touch_temp_limit_c']} °C` | Hardware peak + continuous current limit mandatory; `{j6['tactile_default']}`. |",
        "",
        "---",
        "",
        "## 2. ISO/TS 15066 `H3` Safety Supervision & Workspace Zoning",
        "",
        f"- **Hardware Supervision:** Dual-channel **PL d SLS/STO required** (`{saf['hardware_pl_d_sls_sto_required']}`).",
        f"- **Velocity Caps:** `<= {saf['iso15066_sls_zones']['general_work_max_tcp_mps']} m/s` general collaborative work (`Hand 3D = {saf['iso15066_sls_zones']['screening_worst_forces_n']['hand_3d_reduced_0p40mps']} <= 280 N`; non-singular unreduced `{saf['iso15066_sls_zones']['screening_worst_forces_n']['nonsingular_unreduced_0p40mps']} <= 280 N`), **`<= {saf['iso15066_sls_zones']['tabletop_z_pinch_and_skull_max_tcp_mps']} m/s`** constrained tabletop Z-pinch (`{saf['iso15066_sls_zones']['screening_worst_forces_n']['tabletop_z_pinch_0p15mps']} <= 140 N`) & skull/forehead zones (`{saf['iso15066_sls_zones']['screening_worst_forces_n']['skull_3d_worst_0p15mps']} <= 130 N`; recommend `<= {saf['iso15066_sls_zones']['recommended_head_margin_max_tcp_mps']} m/s` in head-reachable space).",
        "- **Excluded Zones (Must Be Blocked in `G4/G9` Safety Config):** ISO/TS 15066 Face (`65 N`, requires `<= 0.113 m/s`) and rigid vertical-fixture clamping corridors.",
        f"- **E-Stop & Manual Release:** {saf['estop_decel_policy']}. Manual release: {saf['swb01_manual_release_requirement']}.",
        "",
        "---",
        "",
        "## 3. Physical Bench Acceptance Gate Matrix (`G2–G15 OPEN`)",
        "",
        "| Gate | Status | Subsystem | Required Bench Pass Criterion (Before Closing Gate) |",
        "| :--- | :---: | :--- | :--- |",
    ]
    for g in contract["physical_bench_acceptance_gates"]:
        lines.append(f"| **`{g['gate']}`** | **`{g['status']}`** | {g['subsystem']} | {g['pass_criterion']} |")
    lines.append("")
    return "\n".join(lines)


def write_outputs(contract: dict[str, Any], sc: dict[str, Any]) -> None:
    OUT_JSON.write_text(json.dumps(contract, indent=2) + "\n", encoding="utf-8")
    OUT_MD.write_text(render_markdown(contract, sc), encoding="utf-8")


def main() -> None:
    contract = build_commissioning_contract()
    sc = verify_contract_selfcheck(contract)
    if not sc["passed"]:
        raise RuntimeError(f"Commissioning contract self-check failed: {sc}")
    write_outputs(contract, sc)
    print(
        f"OK: Concept C-Rev2.11 Commissioning Contract generated & verified "
        f"({sc['checks_passed']}/{sc['checks_total']} invariants PASS, status={contract['status']}, gates={contract['open_gates']})."
    )


if __name__ == "__main__":
    main()

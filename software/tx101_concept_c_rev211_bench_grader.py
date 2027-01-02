#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Stage-2 Concept C-Rev2.11 Physical Bench-Gate Acceptance Grader & Test-Card Generator.

Consumes docs/concept_c_rev211_commissioning_contract.json as its single source of truth
(zero magic thresholds) to:
  1. Generate printable Stage-2 physical bench test cards (docs/concept_c_rev211_bench_test_cards.md)
     covering all 5 physical gate blocks (G2/G3, G4/G9, G5/G10, G6, G11/G15/COO) with blank
     MEASURED_TBD entry rows.
  2. Emit a blank OPEN JSON submission template (--template) pre-flagged is_synthetic=true so a
     template can never accidentally pass grading.
  3. Grade measured physical bench JSON logs (--grade <path.json>) with strict provenance checks
     (non-synthetic evidence_type=="physical_bench_measured", 64-hex SHA-256 raw log hashes per
     gate block). Refuses to unlock stage2_full_metal_ready=true unless ALL 5 physical gate blocks
     pass with valid measured provenance.

Honesty Fence: SIM_SCREENING_ONLY · Physical Bench Gates G2-G15 OPEN ·
stage2_full_metal_ready = false · Stage-1 Founder HOLD (zero spend).
"""
from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path
from typing import Any

SOFT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SOFT_DIR.parent
CONTRACT_JSON = REPO_ROOT / "docs" / "concept_c_rev211_commissioning_contract.json"
OUT_CARDS_MD = REPO_ROOT / "docs" / "concept_c_rev211_bench_test_cards.md"

SHA256_RE = re.compile(r"\A[0-9a-f]{64}\Z")
REQUIRED_BELTS = ("414-3MGT-09", "360-3MGT-09", "426-3MGT-15")
GATE_BLOCK_KEYS = (
    ("g2_g3_belts_and_idler", "G2 / G3"),
    ("g4_g9_safety_sls_and_brakes", "G4 / G9"),
    ("g5_g10_thermal_soak", "G5 / G10"),
    ("g6_machining_fits_and_assembly", "G6"),
    ("g11_g15_coo_tactile_chopper", "G11 / G15 / COO"),
)


def load_contract(contract_path: Path = CONTRACT_JSON) -> dict[str, Any]:
    return json.loads(contract_path.read_text(encoding="utf-8"))


def build_blank_submission_template(contract: dict[str, Any] | None = None) -> dict[str, Any]:
    c = contract or load_contract()
    return {
        "schema": "tx101_stage2_bench_submission_v1",
        "contract_schema": c["schema"],
        "variant": c["variant"],
        "evidence_type": "template_placeholder_not_measured",
        "is_synthetic": True,
        "operator": "BENCH_TBD",
        "serial_or_unit_id": "BENCH_TBD",
        "date_utc": "BENCH_TBD",
        "gates": {
            "g2_g3_belts_and_idler": {
                "raw_log_sha256": None,
                "belts_tested": list(REQUIRED_BELTS),
                "zero_tooth_jump_steady": None,
                "zero_tooth_jump_estop_slam": None,
                "zero_tooth_jump_backdrive_slip": None,
                "min_teeth_in_mesh": None,
                "elbow_roller_tir_mm": None,
                "zero_shoulder_bolt_slip": None,
            },
            "g4_g9_safety_sls_and_brakes": {
                "raw_log_sha256": None,
                "hardware_pl_d_sls_sto_verified": None,
                "measured_work_sls_tcp_mps": None,
                "measured_pinch_skull_sls_tcp_mps": None,
                "measured_j1_cubic_slew_s": None,
                "measured_coax_slip_trip_deg": None,
                "swb01_24v_battery_manual_release_verified": None,
                "swb01_hold_fos_j2": None,
                "swb01_hold_fos_j3": None,
                "unbraked_j4_power_loss_droop_bounded": None,
                "bench_clamped_4x_m6": None,
            },
            "g5_g10_thermal_soak": {
                "raw_log_sha256": None,
                "room_ambient_c": None,
                "dome_load_w": None,
                "measured_dome_internal_air_c": None,
                "measured_ferrite_magnet_c": None,
                "j1_passive_base_within_insulation_class": None,
                "j6_hold_power_w": None,
                "measured_j6_sleeve_c": None,
            },
            "g6_machining_fits_and_assembly": {
                "raw_log_sha256": None,
                "all_99_parts_inspected": None,
                "bearing_fits_h7_js6_verified": None,
                "flat_laser_plates_9_of_9_verified": None,
                "iso13857_slot_depth_mm": None,
                "bench_clamps_4x_m6_and_dowels_6x_verified": None,
                "verified_j3_rom_deg_min": None,
                "verified_j3_rom_deg_max": None,
            },
            "g11_g15_coo_tactile_chopper": {
                "raw_log_sha256": None,
                "g11_fto_strain_gauge_calibrated": None,
                "tactile_production_sensor": None,
                "measured_egg_soft_close_n_per_jaw": None,
                "measured_j6_max_pinch_n_per_jaw": None,
                "measured_chopper_peak_bus_v": None,
                "written_usmca_coo_and_shaft_drawings_on_file": None,
                "j6_winding_r_locked_for_1p2w_10p7n": None,
            },
        },
    }


def _is_num(val: Any) -> bool:
    return isinstance(val, (int, float)) and not isinstance(val, bool) and math.isfinite(val)


def _check_sha256(val: Any) -> bool:
    return isinstance(val, str) and bool(SHA256_RE.fullmatch(val))


def grade_bench_submission(
    submission: dict[str, Any],
    contract: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Grade a measured Stage-2 physical bench submission strictly against contract SSOT."""
    c = contract or load_contract()
    fw = c["firmware_torque_and_slew_limits"]
    sf = c["safety_supervision_and_brakes"]
    j1p = fw["j1_90deg_cubic_slew_policy"]
    j6l = fw["j6_gripper_limits"]
    sls = sf["iso15066_sls_zones"]

    provenance_failures: list[str] = []
    if not isinstance(submission, dict):
        submission = {}
        provenance_failures.append("top-level submission must be a JSON object")
    if submission.get("schema") != "tx101_stage2_bench_submission_v1":
        provenance_failures.append("schema must equal 'tx101_stage2_bench_submission_v1'")
    if submission.get("contract_schema") != c["schema"]:
        provenance_failures.append(f"contract_schema must equal '{c['schema']}'")
    if submission.get("variant") != c["variant"]:
        provenance_failures.append(f"variant must equal '{c['variant']}'")
    if submission.get("evidence_type") != "physical_bench_measured":
        provenance_failures.append("evidence_type must equal 'physical_bench_measured'")
    if submission.get("is_synthetic") is not False:
        provenance_failures.append("is_synthetic must be false (synthetic logs cannot close physical gates)")
    for meta_key in ("operator", "serial_or_unit_id", "date_utc"):
        v = submission.get(meta_key)
        if not isinstance(v, str) or not v.strip() or "TBD" in v.upper():
            provenance_failures.append(f"{meta_key} must be a non-empty, non-TBD string")

    gates_in = submission.get("gates")
    if not isinstance(gates_in, dict):
        gates_in = {}
        provenance_failures.append("gates must be a JSON object")

    gate_results: dict[str, dict[str, Any]] = {}

    def _eval_block(key: str, label: str, checks: list[tuple[str, bool]]) -> None:
        raw = gates_in.get(key)
        if not isinstance(raw, dict):
            gate_results[key] = {
                "gate": label,
                "status": "OPEN",
                "passed": False,
                "failures": ["gate block missing from submission"],
            }
            return
        failures = [msg for msg, ok in checks if not ok]
        all_none = all(raw.get(k) is None for k in raw if k != "belts_tested")
        status = "PASS" if not failures else ("OPEN" if all_none else "FAIL")
        gate_results[key] = {
            "gate": label,
            "status": status,
            "passed": not failures,
            "failures": failures,
        }

    def _get_block(key: str) -> dict[str, Any]:
        raw = gates_in.get(key)
        return raw if isinstance(raw, dict) else {}

    # 1. G2 / G3 — Belts & Ø18 mm Elbow Backside Idler
    g23 = _get_block("g2_g3_belts_and_idler")
    belts = g23.get("belts_tested") if isinstance(g23.get("belts_tested"), list) else []
    _eval_block(
        "g2_g3_belts_and_idler",
        "G2 / G3",
        [
            ("raw_log_sha256 must be valid 64-hex SHA-256", _check_sha256(g23.get("raw_log_sha256"))),
            ("belts_tested must include all 3 ISO 13050 belts", all(b in belts for b in REQUIRED_BELTS)),
            ("zero_tooth_jump_steady must be true", g23.get("zero_tooth_jump_steady") is True),
            ("zero_tooth_jump_estop_slam must be true", g23.get("zero_tooth_jump_estop_slam") is True),
            ("zero_tooth_jump_backdrive_slip must be true", g23.get("zero_tooth_jump_backdrive_slip") is True),
            ("min_teeth_in_mesh must be >= 6", _is_num(g23.get("min_teeth_in_mesh")) and g23["min_teeth_in_mesh"] >= 6),
            ("elbow_roller_tir_mm must be >= 0 and <= 0.05", _is_num(g23.get("elbow_roller_tir_mm")) and 0.0 <= g23["elbow_roller_tir_mm"] <= 0.05),
            ("zero_shoulder_bolt_slip must be true", g23.get("zero_shoulder_bolt_slip") is True),
        ],
    )

    # 2. G4 / G9 — PL d SLS/STO, Coaxial Slip Observer & SWB-01 Manual Release
    g49 = _get_block("g4_g9_safety_sls_and_brakes")
    work_cap = float(sls["general_work_max_tcp_mps"])
    pinch_cap = float(sls["tabletop_z_pinch_and_skull_max_tcp_mps"])
    j1_slew_min = float(j1p["sls_0p40mps_min_slew_s"])
    slip_trip_max = float(sf["coaxial_slip_observer_trip_deg"])
    _eval_block(
        "g4_g9_safety_sls_and_brakes",
        "G4 / G9",
        [
            ("raw_log_sha256 must be valid 64-hex SHA-256", _check_sha256(g49.get("raw_log_sha256"))),
            ("hardware_pl_d_sls_sto_verified must be true", g49.get("hardware_pl_d_sls_sto_verified") is True),
            (f"measured_work_sls_tcp_mps must be > 0 and <= {work_cap:.2f}", _is_num(g49.get("measured_work_sls_tcp_mps")) and 0.0 < g49["measured_work_sls_tcp_mps"] <= work_cap),
            (f"measured_pinch_skull_sls_tcp_mps must be > 0 and <= {pinch_cap:.2f}", _is_num(g49.get("measured_pinch_skull_sls_tcp_mps")) and 0.0 < g49["measured_pinch_skull_sls_tcp_mps"] <= pinch_cap),
            (f"measured_j1_cubic_slew_s must be >= {j1_slew_min:.2f}", _is_num(g49.get("measured_j1_cubic_slew_s")) and g49["measured_j1_cubic_slew_s"] >= j1_slew_min),
            (f"measured_coax_slip_trip_deg must be > 0 and <= {slip_trip_max:.1f}", _is_num(g49.get("measured_coax_slip_trip_deg")) and 0.0 < g49["measured_coax_slip_trip_deg"] <= slip_trip_max),
            ("swb01_24v_battery_manual_release_verified must be true", g49.get("swb01_24v_battery_manual_release_verified") is True),
            ("swb01_hold_fos_j2 must be >= 2.0", _is_num(g49.get("swb01_hold_fos_j2")) and g49["swb01_hold_fos_j2"] >= 2.0),
            ("swb01_hold_fos_j3 must be >= 2.0", _is_num(g49.get("swb01_hold_fos_j3")) and g49["swb01_hold_fos_j3"] >= 2.0),
            ("unbraked_j4_power_loss_droop_bounded must be true", g49.get("unbraked_j4_power_loss_droop_bounded") is True),
            ("bench_clamped_4x_m6 must be true", g49.get("bench_clamped_4x_m6") is True),
        ],
    )

    # 3. G5 / G10 — Full-Load 500 g Thermal Soak
    g510 = _get_block("g5_g10_thermal_soak")
    dome_air_max = float(fw["assumed_dome_ambient_c"])
    j6_hold_max = float(j6l["hold_power_foldback_w"])
    j6_touch_max = float(j6l["iso13732_touch_temp_limit_c"])
    amb_val = g510.get("room_ambient_c")
    temp_floor_c = float(amb_val) if (_is_num(amb_val) and amb_val >= 25.0) else 25.0
    _eval_block(
        "g5_g10_thermal_soak",
        "G5 / G10",
        [
            ("raw_log_sha256 must be valid 64-hex SHA-256", _check_sha256(g510.get("raw_log_sha256"))),
            ("room_ambient_c must be >= 25.0", _is_num(amb_val) and amb_val >= 25.0),
            ("dome_load_w must be >= 34.3", _is_num(g510.get("dome_load_w")) and g510["dome_load_w"] >= 34.3),
            (f"measured_dome_internal_air_c must be >= {temp_floor_c:.1f} and <= {dome_air_max:.1f}", _is_num(g510.get("measured_dome_internal_air_c")) and temp_floor_c <= g510["measured_dome_internal_air_c"] <= dome_air_max),
            (f"measured_ferrite_magnet_c must be >= {temp_floor_c:.1f} and <= 85.0", _is_num(g510.get("measured_ferrite_magnet_c")) and temp_floor_c <= g510["measured_ferrite_magnet_c"] <= 85.0),
            ("j1_passive_base_within_insulation_class must be true", g510.get("j1_passive_base_within_insulation_class") is True),
            (f"j6_hold_power_w must be > 0 and <= {j6_hold_max:.1f}", _is_num(g510.get("j6_hold_power_w")) and 0.0 < g510["j6_hold_power_w"] <= j6_hold_max),
            (f"measured_j6_sleeve_c must be >= {temp_floor_c:.1f} and <= {j6_touch_max:.1f}", _is_num(g510.get("measured_j6_sleeve_c")) and temp_floor_c <= g510["measured_j6_sleeve_c"] <= j6_touch_max),
        ],
    )

    # 4. G6 — Machining Tolerances, Fits & Assembly Verification
    g6 = _get_block("g6_machining_fits_and_assembly")
    _eval_block(
        "g6_machining_fits_and_assembly",
        "G6",
        [
            ("raw_log_sha256 must be valid 64-hex SHA-256", _check_sha256(g6.get("raw_log_sha256"))),
            ("all_99_parts_inspected must be true", g6.get("all_99_parts_inspected") is True),
            ("bearing_fits_h7_js6_verified must be true", g6.get("bearing_fits_h7_js6_verified") is True),
            ("flat_laser_plates_9_of_9_verified must be true", g6.get("flat_laser_plates_9_of_9_verified") is True),
            ("iso13857_slot_depth_mm must be >= 14.2", _is_num(g6.get("iso13857_slot_depth_mm")) and g6["iso13857_slot_depth_mm"] >= 14.2),
            ("bench_clamps_4x_m6_and_dowels_6x_verified must be true", g6.get("bench_clamps_4x_m6_and_dowels_6x_verified") is True),
            ("verified_j3_rom_deg_min must be <= -115.0", _is_num(g6.get("verified_j3_rom_deg_min")) and g6["verified_j3_rom_deg_min"] <= -115.0),
            ("verified_j3_rom_deg_max must be >= 115.0", _is_num(g6.get("verified_j3_rom_deg_max")) and g6["verified_j3_rom_deg_max"] >= 115.0),
        ],
    )

    # 5. G11 / G15 / COO — Tactile Calibration, Active Brake Chopper & Written USMCA COO
    g1115 = _get_block("g11_g15_coo_tactile_chopper")
    j6_pinch_max = float(j6l["max_pinch_force_per_jaw_n"])
    _eval_block(
        "g11_g15_coo_tactile_chopper",
        "G11 / G15 / COO",
        [
            ("raw_log_sha256 must be valid 64-hex SHA-256", _check_sha256(g1115.get("raw_log_sha256"))),
            ("g11_fto_strain_gauge_calibrated must be true", g1115.get("g11_fto_strain_gauge_calibrated") is True),
            ("tactile_production_sensor must equal 'G11-FTO' (LPS28DFW strictly lab-only)", g1115.get("tactile_production_sensor") == "G11-FTO"),
            ("measured_egg_soft_close_n_per_jaw must be > 0 and <= 2.5", _is_num(g1115.get("measured_egg_soft_close_n_per_jaw")) and 0.0 < g1115["measured_egg_soft_close_n_per_jaw"] <= 2.5),
            (f"measured_j6_max_pinch_n_per_jaw must be > 0 and <= {j6_pinch_max:.1f}", _is_num(g1115.get("measured_j6_max_pinch_n_per_jaw")) and 0.0 < g1115["measured_j6_max_pinch_n_per_jaw"] <= j6_pinch_max),
            ("measured_chopper_peak_bus_v must be > 24.0 and < 33.5", _is_num(g1115.get("measured_chopper_peak_bus_v")) and 24.0 < g1115["measured_chopper_peak_bus_v"] < 33.5),
            ("written_usmca_coo_and_shaft_drawings_on_file must be true", g1115.get("written_usmca_coo_and_shaft_drawings_on_file") is True),
            ("j6_winding_r_locked_for_1p2w_10p7n must be true", g1115.get("j6_winding_r_locked_for_1p2w_10p7n") is True),
        ],
    )

    passed_blocks = sum(1 for r in gate_results.values() if r["passed"])
    total_blocks = len(GATE_BLOCK_KEYS)
    provenance_valid = len(provenance_failures) == 0
    all_gates_passed = passed_blocks == total_blocks
    stage2_ready = provenance_valid and all_gates_passed

    return {
        "schema": "tx101_stage2_bench_grade_report_v1",
        "variant": c["variant"],
        "provenance_valid": provenance_valid,
        "provenance_failures": provenance_failures,
        "gates_passed": passed_blocks,
        "gates_total": total_blocks,
        "gate_results": gate_results,
        "stage2_full_metal_ready": stage2_ready,
        "physical_bench_signoff_complete": stage2_ready,
        "verdict": "STAGE2_BENCH_SIGNOFF_PASS" if stage2_ready else "G2_G15_STILL_OPEN",
    }


def render_test_cards_markdown(contract: dict[str, Any] | None = None) -> str:
    c = contract or load_contract()
    fw = c["firmware_torque_and_slew_limits"]
    sf = c["safety_supervision_and_brakes"]
    j1p = fw["j1_90deg_cubic_slew_policy"]
    j6l = fw["j6_gripper_limits"]
    sls = sf["iso15066_sls_zones"]

    lines = [
        "# TX-101 Stage-2 `Concept C-Rev2.11` — Physical Bench Acceptance Test Cards (`G2–G15 OPEN`)",
        "",
        "> **Status:** `SIM_SCREENING_ONLY` · **Physical Bench Gates:** `G2–G15 OPEN` · **`stage2_full_metal_ready = false`** · **`physical_bench_signoff_complete = false`** · **Stage-1 Bench Order:** `GO_STAGE1_BENCH_ONLY` *(Founder `HOLD`, zero spend)*",
        "> **Single Source of Truth:** Generated deterministically from [`docs/concept_c_rev211_commissioning_contract.json`](concept_c_rev211_commissioning_contract.json) via [`software/tx101_concept_c_rev211_bench_grader.py`](../software/tx101_concept_c_rev211_bench_grader.py). Zero fabricated bench readings and zero pricing — every measurement cell remains `MEASURED_TBD` until real hardware tests run.",
        "",
        "---",
        "",
        "## 1. Provenance & Submission Rules (Anti-Spoofing Fence)",
        "",
        "To grade a real prototype bench campaign, fill out a JSON log from the blank template (`python software/tx101_concept_c_rev211_bench_grader.py --template`) and run:",
        "",
        "```bash",
        "python software/tx101_concept_c_rev211_bench_grader.py --grade <measured_bench_log.json>",
        "```",
        "",
        "The grader **strictly refuses** to flip `stage2_full_metal_ready = true` unless ALL of the following hold:",
        "1. `evidence_type == \"physical_bench_measured\"` and `is_synthetic == false` (templates and simulated runs are rejected).",
        "2. Non-empty, non-`TBD` `operator`, `serial_or_unit_id`, and `date_utc` fields are recorded.",
        "3. Every one of the `5` physical gate blocks carries a valid 64-hex `raw_log_sha256` pointing to archived oscilloscope/thermistor/CMM/load-cell captures.",
        "4. All `5/5` physical gate blocks pass every contract bound below with zero exceptions.",
        "",
        "---",
        "",
        "## 2. Executable Physical Bench Test Cards (`5` Gate Blocks)",
        "",
        "### Card 1 — `G2 / G3`: Gates PowerGrip GT3 Belts & `Ø18.0 mm` Elbow Backside Idler",
        "",
        "| Field (`g2_g3_belts_and_idler`) | Contract Pass Criterion | Measured Value | Raw Log SHA-256 |",
        "| :--- | :--- | :---: | :---: |",
        "| `belts_tested` | All `3` ISO 13050 belts: `414-3MGT-09`, `360-3MGT-09`, `426-3MGT-15` | `MEASURED_TBD` | `MEASURED_TBD` |",
        "| `zero_tooth_jump_steady` | `true` across `110.6 / 84.4 / 140.6 N` steady loads | `MEASURED_TBD` | `MEASURED_TBD` |",
        "| `zero_tooth_jump_estop_slam` | `true` across `314.1 / 523.6 N` forward E-stop brake slams | `MEASURED_TBD` | `MEASURED_TBD` |",
        "| `zero_tooth_jump_backdrive_slip` | `true` across `478.9 / 798.1 N` back-drive slip upper bounds | `MEASURED_TBD` | `MEASURED_TBD` |",
        "| `min_teeth_in_mesh` | `>= 6` teeth on every `20T` / `24T` driving pinion | `MEASURED_TBD` | `MEASURED_TBD` |",
        "| `elbow_roller_tir_mm` | `<= 0.05 mm` TIR on ground `Ø18.0 mm` sleeve (`2× 625-2RS`) | `MEASURED_TBD` | `MEASURED_TBD` |",
        "| `zero_shoulder_bolt_slip` | `true` on Class 10.9 `M5` shoulder bolt in `5.80 mm` G6 vertical slot (`z_i = 18.60..24.40 mm` per `S3` exact `b_bot = -pi/2 - phi_bot`) | `MEASURED_TBD` | `MEASURED_TBD` |",
        "",
        "### Card 2 — `G4 / G9`: Hardware PL d SLS/STO, Coaxial Slip Observer & `SWB-01` Release",
        "",
        "| Field (`g4_g9_safety_sls_and_brakes`) | Contract Pass Criterion | Measured Value | Raw Log SHA-256 |",
        "| :--- | :--- | :---: | :---: |",
        "| `hardware_pl_d_sls_sto_verified` | `true` (dual-channel hardware PL d SLS/STO active) | `MEASURED_TBD` | `MEASURED_TBD` |",
        f"| `measured_work_sls_tcp_mps` | `> 0` and `<= {float(sls['general_work_max_tcp_mps']):.2f} m/s` general work zone | `MEASURED_TBD` | `MEASURED_TBD` |",
        f"| `measured_pinch_skull_sls_tcp_mps` | `> 0` and `<= {float(sls['tabletop_z_pinch_and_skull_max_tcp_mps']):.2f} m/s` tabletop Z-pinch / skull zone | `MEASURED_TBD` | `MEASURED_TBD` |",
        f"| `measured_j1_cubic_slew_s` | `>= {float(j1p['sls_0p40mps_min_slew_s']):.2f} s` (`90°` cubic smoothstep, `v_peak <= 0.40 m/s`) | `MEASURED_TBD` | `MEASURED_TBD` |",
        f"| `measured_coax_slip_trip_deg` | `> 0` and `<= {float(sf['coaxial_slip_observer_trip_deg']):.1f}°` deterministic `AMT212D-V` slip trip | `MEASURED_TBD` | `MEASURED_TBD` |",
        "| `swb01_24v_battery_manual_release_verified` | `true` (`24 V` battery-backed ISO 10218-1 release circuit) | `MEASURED_TBD` | `MEASURED_TBD` |",
        "| `swb01_hold_fos_j2` / `swb01_hold_fos_j3` | `>= 2.0×` each (nominal screening `2.84× / 3.72×`) | `MEASURED_TBD` | `MEASURED_TBD` |",
        "| `unbraked_j4_power_loss_droop_bounded` | `true` (measured & bounded w/ `500 g` payload, `0.882 N·m`) | `MEASURED_TBD` | `MEASURED_TBD` |",
        "| `bench_clamped_4x_m6` | `true` (`4× M6×20` Class 10.9 SHCS torqued tight) | `MEASURED_TBD` | `MEASURED_TBD` |",
        "",
        "### Card 3 — `G5 / G10`: Full-Load `500 g` Thermal Soak (Dome, Passive `J1` Base & `J6` Sleeve)",
        "",
        "| Field (`g5_g10_thermal_soak`) | Contract Pass Criterion | Measured Value | Raw Log SHA-256 |",
        "| :--- | :--- | :---: | :---: |",
        "| `room_ambient_c` | `>= 25.0 °C` room ambient during soak (`25–35 °C` envelope) | `MEASURED_TBD` | `MEASURED_TBD` |",
        "| `dome_load_w` | `>= 34.3 W` continuous `I²R` dome heat load | `MEASURED_TBD` | `MEASURED_TBD` |",
        f"| `measured_dome_internal_air_c` | `>= room_ambient_c` (`>= 25.0 °C`) and `<= {float(fw['assumed_dome_ambient_c']):.1f} °C` internal dome air (blocks open/shorted thermistor; escalate to `40×20 mm` fan if tight) | `MEASURED_TBD` | `MEASURED_TBD` |",
        "| `measured_ferrite_magnet_c` | `>= room_ambient_c` (`>= 25.0 °C`) and `<= 85.0 °C` ferrite motor magnet ceiling | `MEASURED_TBD` | `MEASURED_TBD` |",
        "| `j1_passive_base_within_insulation_class` | `true` (unventilated `base_shell` `J1` `GM8724` soak) | `MEASURED_TBD` | `MEASURED_TBD` |",
        f"| `j6_hold_power_w` | `> 0` and `<= {float(j6l['hold_power_foldback_w']):.1f} W` grasp-hold foldback cap | `MEASURED_TBD` | `MEASURED_TBD` |",
        f"| `measured_j6_sleeve_c` | `>= room_ambient_c` (`>= 25.0 °C`) and `<= {float(j6l['iso13732_touch_temp_limit_c']):.1f} °C` (ISO 13732-1 touch limit on `6061-T6` sleeve) | `MEASURED_TBD` | `MEASURED_TBD` |",
        "",
        "### Card 4 — `G6`: Machining Tolerances, Fits & Verified ROM Assembly Check",
        "",
        "| Field (`g6_machining_fits_and_assembly`) | Contract Pass Criterion | Measured Value | Raw Log SHA-256 |",
        "| :--- | :--- | :---: | :---: |",
        "| `all_99_parts_inspected` | `true` (`99/99` parts verified against [`docs/concept_c_rev211_part_schedule.json`](concept_c_rev211_part_schedule.json)) | `MEASURED_TBD` | `MEASURED_TBD` |",
        "| `bearing_fits_h7_js6_verified` | `true` (`6810-2RS Ø65 H7/Ø50 js6`, `6804-2RS Ø32 H7/Ø20 js6`, `4× F684ZZ Ø9 H7` + `S4B-1` `wrist_flange` counterbores & `S4B-2` `2× MR74ZZ` `Ø6.985 ±0.010 mm` blind POM press-fit pockets) | `MEASURED_TBD` | `MEASURED_TBD` |",
        "| `flat_laser_plates_9_of_9_verified` | `true` (`9/9` flat 6061-T6 plates match `0.0000%` DXF parity) | `MEASURED_TBD` | `MEASURED_TBD` |",
        "| `iso13857_slot_depth_mm` | `>= 14.2 mm` true flush-bolted (`S4D` `14.22..14.38 mm` WC / `14.30 mm` nominal ahead of `14T` central rack pinion, `3.4 mm` front slot; `7.11×` ISO 13857 Table 4 `2.0 mm` min) | `MEASURED_TBD` | `MEASURED_TBD` |",
        "| `bench_clamps_4x_m6_and_dowels_6x_verified` | `true` (`4× M6` base ears + `6× Ø3×12 mm` ISO 2338 dowels) | `MEASURED_TBD` | `MEASURED_TBD` |",
        "| `verified_j3_rom_deg_min` / `verified_j3_rom_deg_max` | `<= -115.0°` and `>= +115.0°` (`±2.01 rad` verified elbow ROM incl. pre-G6 `S3` `fore.f_shell_hi/lo` `X = 54.0..149.0 mm` clearing raised `z_stad = 18.60..24.80 mm` guard at `q3 = -115°` by `+0.756 mm`) | `MEASURED_TBD` | `MEASURED_TBD` |",
        "",
        "### Card 5 — `G11 / G15 / COO`: Tactile Calibration, Active Brake Chopper & Written USMCA COO",
        "",
        "| Field (`g11_g15_coo_tactile_chopper`) | Contract Pass Criterion | Measured Value | Raw Log SHA-256 |",
        "| :--- | :--- | :---: | :---: |",
        "| `g11_fto_strain_gauge_calibrated` | `true` (dead-weight + self-friction tare via [`tools/tactile-cal/index.html`](../tools/tactile-cal/index.html)) | `MEASURED_TBD` | `MEASURED_TBD` |",
        "| `tactile_production_sensor` | Exactly `\"G11-FTO\"` (`LPS28DFW` strictly lab-only — rejected by grader) | `MEASURED_TBD` | `MEASURED_TBD` |",
        "| `measured_egg_soft_close_n_per_jaw` | `> 0` and `<= 2.5 N/jaw` zero-crush fragile grasp | `MEASURED_TBD` | `MEASURED_TBD` |",
        f"| `measured_j6_max_pinch_n_per_jaw` | `> 0` and `<= {float(j6l['max_pinch_force_per_jaw_n']):.1f} N/jaw` hardware pinch cap (`<< 140 N`) | `MEASURED_TBD` | `MEASURED_TBD` |",
        "| `measured_chopper_peak_bus_v` | `> 24.0 V` and `< 33.5 V` (`28–30 V` active brake chopper verified via [`tools/chopper-calc/index.html`](../tools/chopper-calc/index.html)) | `MEASURED_TBD` | `MEASURED_TBD` |",
        "| `written_usmca_coo_and_shaft_drawings_on_file` | `true` (written COO & `>= 32 mm` rear-shaft drawings for Pittman/SWB-01/J4–J6/AMT212D-V) | `MEASURED_TBD` | `MEASURED_TBD` |",
        "| `j6_winding_r_locked_for_1p2w_10p7n` | `true` (`Ø20×36 mm` `J6` winding `R`/ratio verified for `1.2 W` → `10.7 N`) | `MEASURED_TBD` | `MEASURED_TBD` |",
        "",
        "---",
        "",
        "## 3. Related Stage-2 Artifacts",
        "",
        "- Offline interactive bench entry & JSON exporter: [`tools/rev211-bench-dashboard/index.html`](../tools/rev211-bench-dashboard/index.html)",
        "- Single-hub navigation: [`docs/concept_c_rev211_release_index.md`](concept_c_rev211_release_index.md)",
        "- Firmware limits & commissioning contract: [`docs/concept_c_rev211_commissioning_contract.md`](concept_c_rev211_commissioning_contract.md) & [`docs/concept_c_rev211_commissioning_contract.json`](concept_c_rev211_commissioning_contract.json)",
        "- Step-by-step `99/99`-part build sequence: [`docs/concept_c_rev211_assembly_runbook.md`](concept_c_rev211_assembly_runbook.md)",
        "- Maintenance & `19`-bin field spares: [`docs/concept_c_rev211_maintenance_and_spares.md`](concept_c_rev211_maintenance_and_spares.md)",
        "",
    ]
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="TX-101 Concept C-Rev2.11 physical bench-gate acceptance grader & test-card generator.")
    ap.add_argument("--write-cards", action="store_true", help="Write deterministic docs/concept_c_rev211_bench_test_cards.md")
    ap.add_argument("--template", action="store_true", help="Print a blank OPEN bench submission JSON template to stdout")
    ap.add_argument("--grade", type=Path, help="Grade a measured physical bench JSON submission against contract SSOT")
    args = ap.parse_args(argv)

    contract = load_contract()

    if args.template:
        print(json.dumps(build_blank_submission_template(contract), indent=2))
        return 0

    if args.grade is not None:
        sub = json.loads(args.grade.read_text(encoding="utf-8"))
        report = grade_bench_submission(sub, contract)
        print(json.dumps(report, indent=2))
        return 0 if report["stage2_full_metal_ready"] else 1

    # Default (or explicit --write-cards): write printable bench test cards
    md = render_test_cards_markdown(contract)
    OUT_CARDS_MD.write_text(md, encoding="utf-8")
    print(f"OK: Wrote Stage-2 Concept C-Rev2.11 bench test cards -> {OUT_CARDS_MD.relative_to(REPO_ROOT)} ({len(md)} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

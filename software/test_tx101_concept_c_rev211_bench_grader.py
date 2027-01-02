#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Unit and contract-parity tests for Stage-2 Concept C-Rev2.11 bench-gate acceptance grader."""
from __future__ import annotations

import copy
import json
import re
import sys
from pathlib import Path

SOFT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SOFT_DIR.parent
if str(SOFT_DIR) not in sys.path:
    sys.path.insert(0, str(SOFT_DIR))

import tx101_concept_c_rev211_bench_grader as BG  # noqa: E402

SAMPLE_HASH = "a" * 64


def _valid_physical_submission() -> dict:
    return {
        "schema": "tx101_stage2_bench_submission_v1",
        "contract_schema": "tx101_stage2_commissioning_contract_v1",
        "variant": "c_rev211",
        "evidence_type": "physical_bench_measured",
        "is_synthetic": False,
        "operator": "bench-eng-01",
        "serial_or_unit_id": "TX101-C211-PROTO-01",
        "date_utc": "2027-02-15T18:00:00Z",
        "gates": {
            "g2_g3_belts_and_idler": {
                "raw_log_sha256": SAMPLE_HASH,
                "belts_tested": ["414-3MGT-09", "360-3MGT-09", "426-3MGT-15"],
                "zero_tooth_jump_steady": True,
                "zero_tooth_jump_estop_slam": True,
                "zero_tooth_jump_backdrive_slip": True,
                "min_teeth_in_mesh": 8,
                "elbow_roller_tir_mm": 0.03,
                "zero_shoulder_bolt_slip": True,
            },
            "g4_g9_safety_sls_and_brakes": {
                "raw_log_sha256": SAMPLE_HASH,
                "hardware_pl_d_sls_sto_verified": True,
                "measured_work_sls_tcp_mps": 0.39,
                "measured_pinch_skull_sls_tcp_mps": 0.14,
                "measured_j1_cubic_slew_s": 2.85,
                "measured_coax_slip_trip_deg": 2.2,
                "swb01_24v_battery_manual_release_verified": True,
                "swb01_hold_fos_j2": 2.80,
                "swb01_hold_fos_j3": 3.65,
                "unbraked_j4_power_loss_droop_bounded": True,
                "bench_clamped_4x_m6": True,
            },
            "g5_g10_thermal_soak": {
                "raw_log_sha256": SAMPLE_HASH,
                "room_ambient_c": 26.0,
                "dome_load_w": 35.0,
                "measured_dome_internal_air_c": 61.5,
                "measured_ferrite_magnet_c": 79.0,
                "j1_passive_base_within_insulation_class": True,
                "j6_hold_power_w": 1.15,
                "measured_j6_sleeve_c": 44.2,
            },
            "g6_machining_fits_and_assembly": {
                "raw_log_sha256": SAMPLE_HASH,
                "all_99_parts_inspected": True,
                "bearing_fits_h7_js6_verified": True,
                "flat_laser_plates_9_of_9_verified": True,
                "iso13857_slot_depth_mm": 14.3,
                "bench_clamps_4x_m6_and_dowels_6x_verified": True,
                "verified_j3_rom_deg_min": -115.0,
                "verified_j3_rom_deg_max": 115.0,
            },
            "g11_g15_coo_tactile_chopper": {
                "raw_log_sha256": SAMPLE_HASH,
                "g11_fto_strain_gauge_calibrated": True,
                "tactile_production_sensor": "G11-FTO",
                "measured_egg_soft_close_n_per_jaw": 2.1,
                "measured_j6_max_pinch_n_per_jaw": 10.4,
                "measured_chopper_peak_bus_v": 31.2,
                "written_usmca_coo_and_shaft_drawings_on_file": True,
                "j6_winding_r_locked_for_1p2w_10p7n": True,
            },
        },
    }


def test_blank_template_cannot_pass_and_cli_template(capsys) -> None:
    tmpl = BG.build_blank_submission_template()
    rep = BG.grade_bench_submission(tmpl)
    assert rep["stage2_full_metal_ready"] is False
    assert rep["provenance_valid"] is False
    assert rep["gates_passed"] == 0
    assert rep["gates_total"] == 5
    assert rep["verdict"] == "G2_G15_STILL_OPEN"
    assert all(r["status"] == "OPEN" for r in rep["gate_results"].values())

    assert BG.main(["--template"]) == 0
    parsed = json.loads(capsys.readouterr().out)
    assert parsed == tmpl


def test_valid_physical_submission_passes_and_provenance_guards(tmp_path: Path) -> None:
    sub = _valid_physical_submission()
    rep = BG.grade_bench_submission(sub)
    assert rep["provenance_valid"] is True
    assert rep["gates_passed"] == 5
    assert rep["stage2_full_metal_ready"] is True
    assert rep["verdict"] == "STAGE2_BENCH_SIGNOFF_PASS"

    p_ok = tmp_path / "pass.json"
    p_ok.write_text(json.dumps(sub), encoding="utf-8")
    assert BG.main(["--grade", str(p_ok)]) == 0

    for bad_key, bad_val in (
        ("is_synthetic", True),
        ("evidence_type", "sim_screening"),
        ("schema", "wrong_schema_v0"),
        ("contract_schema", "wrong_contract_v0"),
        ("variant", "c_rev210"),
        ("operator", "BENCH_TBD"),
        ("serial_or_unit_id", ""),
        ("date_utc", "TBD"),
    ):
        mut = copy.deepcopy(sub)
        mut[bad_key] = bad_val
        r = BG.grade_bench_submission(mut)
        assert r["provenance_valid"] is False, f"Expected provenance failure for {bad_key}={bad_val}"
        assert r["stage2_full_metal_ready"] is False

    p_syn = tmp_path / "syn.json"
    syn = copy.deepcopy(sub)
    syn["is_synthetic"] = True
    p_syn.write_text(json.dumps(syn), encoding="utf-8")
    assert BG.main(["--grade", str(p_syn)]) == 1


def test_boundary_sensor_fault_bool_and_malformed_rejections() -> None:
    base = _valid_physical_submission()
    cases = [
        ("g2_g3_belts_and_idler", "elbow_roller_tir_mm", 0.06),
        ("g2_g3_belts_and_idler", "elbow_roller_tir_mm", False),
        ("g2_g3_belts_and_idler", "min_teeth_in_mesh", True),
        ("g2_g3_belts_and_idler", "belts_tested", ["414-3MGT-09", "360-3MGT-09"]),
        ("g4_g9_safety_sls_and_brakes", "measured_j1_cubic_slew_s", 2.79),
        ("g4_g9_safety_sls_and_brakes", "measured_j1_cubic_slew_s", float("nan")),
        ("g4_g9_safety_sls_and_brakes", "measured_coax_slip_trip_deg", 2.6),
        ("g5_g10_thermal_soak", "room_ambient_c", float("inf")),
        ("g5_g10_thermal_soak", "measured_dome_internal_air_c", 65.5),
        ("g5_g10_thermal_soak", "measured_dome_internal_air_c", 0.0),
        ("g5_g10_thermal_soak", "measured_ferrite_magnet_c", -10.0),
        ("g5_g10_thermal_soak", "measured_j6_sleeve_c", 51.1),
        ("g5_g10_thermal_soak", "measured_j6_sleeve_c", 20.0),
        ("g6_machining_fits_and_assembly", "verified_j3_rom_deg_max", 110.0),
        ("g6_machining_fits_and_assembly", "iso13857_slot_depth_mm", 14.0),
        ("g11_g15_coo_tactile_chopper", "tactile_production_sensor", "LPS28DFW"),
        ("g11_g15_coo_tactile_chopper", "measured_chopper_peak_bus_v", 33.5),
        ("g11_g15_coo_tactile_chopper", "raw_log_sha256", "not-a-sha256"),
        ("g11_g15_coo_tactile_chopper", "raw_log_sha256", "A" * 64),
        ("g11_g15_coo_tactile_chopper", "raw_log_sha256", SAMPLE_HASH + "\n"),
    ]
    for block_key, field, bad_val in cases:
        mut = copy.deepcopy(base)
        mut["gates"][block_key][field] = bad_val
        rep = BG.grade_bench_submission(mut)
        assert rep["stage2_full_metal_ready"] is False, f"Failed to reject {block_key}.{field}={bad_val!r}"
        assert rep["gate_results"][block_key]["passed"] is False
        assert rep["gate_results"][block_key]["status"] == "FAIL"
        assert rep["gates_passed"] == 4

    # Explicit false on an otherwise-blank gate block must grade FAIL (not OPEN)
    tmpl = BG.build_blank_submission_template()
    tmpl["gates"]["g2_g3_belts_and_idler"]["zero_tooth_jump_steady"] = False
    rep_fail = BG.grade_bench_submission(tmpl)
    assert rep_fail["gate_results"]["g2_g3_belts_and_idler"]["status"] == "FAIL"
    assert rep_fail["gate_results"]["g4_g9_safety_sls_and_brakes"]["status"] == "OPEN"

    # Malformed non-dict top-level or gate blocks must never crash with AttributeError
    rep_non_dict = BG.grade_bench_submission(["not-a-dict"])  # type: ignore[arg-type]
    assert rep_non_dict["stage2_full_metal_ready"] is False
    bad_blk = copy.deepcopy(base)
    bad_blk["gates"]["g2_g3_belts_and_idler"] = "not-a-dict"
    rep_bad_blk = BG.grade_bench_submission(bad_blk)
    assert rep_bad_blk["stage2_full_metal_ready"] is False
    assert rep_bad_blk["gate_results"]["g2_g3_belts_and_idler"]["status"] == "OPEN"


def test_bench_test_cards_markdown_parity_and_links() -> None:
    expected_md = BG.render_test_cards_markdown()
    saved_md = BG.OUT_CARDS_MD.read_text(encoding="utf-8")
    assert saved_md == expected_md
    assert "SIM_SCREENING_ONLY" in saved_md and "G2–G15 OPEN" in saved_md
    assert "stage2_full_metal_ready = false" in saved_md
    assert "MEASURED_TBD" in saved_md
    assert "$" not in saved_md
    links = re.findall(r"\]\(([^)]+)\)", saved_md)
    assert len(links) >= 8
    for rel in links:
        assert not rel.startswith(("http://", "https://", "/")), f"Unexpected external/abs link: {rel}"
        assert (BG.OUT_CARDS_MD.parent / rel.split("#")[0]).resolve().exists(), f"Broken link: {rel}"


def test_offline_bench_dashboard_html_parity_and_limits_contract() -> None:
    cad_dir = REPO_ROOT / "cad"
    if str(cad_dir) not in sys.path:
        sys.path.insert(0, str(cad_dir))
    import build_rev211_bench_dashboard as BD

    expected_html = BD.build_bench_dashboard_html()
    saved_html = BD.OUT_HTML.read_text(encoding="utf-8")
    assert saved_html == expected_html
    assert "http://" not in saved_html.lower() and "https://" not in saved_html.lower()
    assert "//cdn." not in saved_html.lower()
    assert "SIM_SCREENING_ONLY" in saved_html
    assert "G2–G15 OPEN" in saved_html
    assert "tx101_stage2_bench_submission_v1" in saved_html
    assert "is_synthetic" in saved_html
    assert "innerHTML" not in saved_html

    # Parse embedded LIMITS JSON and assert exact parity with commissioning_contract.json
    m = re.search(r"const LIMITS = (\{[^\n]+\});", saved_html)
    assert m is not None, "Missing LIMITS object in bench dashboard HTML"
    limits = json.loads(m.group(1))
    contract = BG.load_contract()
    fw = contract["firmware_torque_and_slew_limits"]
    sf = contract["safety_supervision_and_brakes"]
    assert limits["schema"] == "tx101_stage2_bench_submission_v1"
    assert limits["contract_schema"] == contract["schema"]
    assert limits["variant"] == contract["variant"]
    assert limits["work_sls_max"] == float(sf["iso15066_sls_zones"]["general_work_max_tcp_mps"])
    assert limits["pinch_sls_max"] == float(sf["iso15066_sls_zones"]["tabletop_z_pinch_and_skull_max_tcp_mps"])
    assert limits["j1_slew_min"] == float(fw["j1_90deg_cubic_slew_policy"]["sls_0p40mps_min_slew_s"])
    assert limits["slip_trip_max"] == float(sf["coaxial_slip_observer_trip_deg"])
    assert limits["dome_air_max"] == float(fw["assumed_dome_ambient_c"])
    assert limits["j6_hold_w_max"] == float(fw["j6_gripper_limits"]["hold_power_foldback_w"])
    assert limits["j6_sleeve_c_max"] == float(fw["j6_gripper_limits"]["iso13732_touch_temp_limit_c"])
    assert limits["j6_pinch_n_max"] == float(fw["j6_gripper_limits"]["max_pinch_force_per_jaw_n"])

#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Regression tests for TX-101 Concept C-Rev2.10 (Production-Assemblable 3-Axis CNC Split-Palm Captured-Rack Saucer Hybrid)."""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
CAD_DIR = REPO_ROOT / "cad"
SIM_DIR = REPO_ROOT / "simulation"
if str(CAD_DIR) not in sys.path:
    sys.path.insert(0, str(CAD_DIR))
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

from tx101_concept_c_rev2_dome_study import run_study  # noqa: E402
from tx101_concept_c_rev2_physics_audit import (  # noqa: E402
    COAX_C,
    N_J2_TOTAL,
    N_J3_TOTAL,
    _build_xml,
    evaluate_coaxial_slip_observer,
    run_audit_and_rollout,
)


def test_concept_c_rev210_all_pairs_stroke_and_full_rom_sweeps_interference_free() -> None:
    rep = run_study(out_dir=None, export_meshes=False)
    assert rep["status"] == "SIM_SCREENING_ONLY"
    assert rep["belts_modeled_in_brep"] is True
    assert rep["tensioners_and_guards_modeled"] is True
    assert rep["output_joint_encoders_modeled"] is True
    assert rep["all_parts_single_solid"] is True
    assert rep["multi_body_parts"] == {}
    assert rep["solid_count"] == 98
    assert rep["all_pairs_zero_pose"]["pairs_checked"] == 4753
    assert rep["all_pairs_zero_pose"]["clashing_pair_count"] == 0
    stroke_pairs = sum(v["pairs_checked"] for v in rep["gripper_stroke_checks"].values())
    assert stroke_pairs == 828
    assert all(
        len(v["clashes_mm3"]) == 0 and v["pinion_center_mesh_and_enclosed_ok"]
        for v in rep["gripper_stroke_checks"].values()
    )
    assert rep["gripper_stroke_checks"]["closed_0p6mm"]["clear_pad_gap_mm"] == 0.6
    assert rep["gripper_stroke_checks"]["max_open_69p6mm"]["clear_pad_gap_mm"] == 69.6
    rom_pairs = sum(v["pairs_checked"] for v in rep["articulated_rom_sweeps"].values())
    assert rom_pairs == 33363
    assert rep["all_pairs_zero_pose"]["pairs_checked"] + stroke_pairs + rom_pairs == 38944
    assert rep["interference_free_all_poses"] is True
    kin = rep["kinematics_mm"]
    assert kin["L1_mm"] == 140.0
    assert kin["L2_mm"] == 155.0
    assert kin["L_wrist_mm"] == 63.7
    assert kin["gripper_frame_width_mm"] == 90.0
    assert kin["gripper_frame_height_mm"] == 32.0
    assert kin["gripper_blade_section_mm"] == [4.0, 14.0]
    assert kin["gripper_clear_stroke_mm"] == [0.6, 69.6]
    assert kin["gripper_front_slot_height_mm"] <= 4.0
    assert kin["gripper_palm_split_x_mm"] == [83.55, 83.75]
    assert kin["gripper_rack_blade_lap_mm"] == [9.5, 4.0]
    clrs = kin["gripper_real_addendum_clearances_mm"]
    assert all(v >= 0.40 for v in clrs.values())
    assert clrs["bevel_16t_m06_hub_to_bulkhead_mm"] >= 0.65
    assert clrs["motor_sleeve_bulkhead_mm"] >= 1.50
    ws = rep["wrist_subassembly_inertial_properties"]
    ws_mass = sum(ws[k]["mass_kg"] for k in ("wrist_link", "roll_link", "jaw_r", "jaw_l"))
    assert abs(ws_mass - rep["link_inertial_properties"]["wrist"]["mass_kg"]) <= 0.001
    xml = _build_xml(rep, with_tasks=True)
    for gname in ("grip_col", "grip_rear_col", "grip_motor_col", "blade_r_col", "blade_l_col"):
        assert f'name="{gname}"' in xml
    assert 'name="grip_motor_col" type="box" pos="0.0249 -0.0191 0.028" size="0.0170 0.0293 0.0120"' in xml


def test_concept_c_rev210_coupled_mujoco_3d_h3_honest_belts_and_3task_zero_weld() -> None:
    res = run_audit_and_rollout(rollout_out=None)
    assert res["status"] == "SIM_SCREENING_ONLY"
    assert res["coaxial_tendon_modeled"] is True
    assert res["free_bodies_excluded_from_com"] is True
    sa = res["static_and_safety_audit"]
    assert sa["full_reach_mm"] == 425.5
    assert sa["j1_pass_with_500g"] is True
    assert sa["j2_pass_hot_65c_amb"] is True
    assert sa["j3_pass_hot_65c_amb"] is True
    assert sa["j4_pass_hot"] is True
    assert sa["swb01_rear_brake_j2_fos"] >= 2.0
    assert sa["swb01_rear_brake_j3_fos"] >= 2.0
    assert "folded_neg_elbow" in sa["multi_pose_h3_with_500g"]
    assert "folded_neg_elbow_wrist" in sa["multi_pose_h3_with_500g"]
    ba = sa["belt_tension_audit_n"]
    assert ba["all_belts_pass_steady_working_rating"] is True
    assert ba["j2_9mm_3mgt_work_fos"] >= 1.9
    assert ba["j3_base_9mm_3mgt_work_fos"] >= 2.0
    assert ba["j3_elbow_15mm_3mgt_work_fos"] >= 2.0
    assert ba["j2_9mm_3mgt_backdrive_slip_upper_n"] > ba["j2_9mm_3mgt_estop_peak_n"]
    assert ba["j3_base_9mm_3mgt_backdrive_slip_upper_n"] > ba["j3_base_9mm_3mgt_estop_peak_n"]
    assert ba["j3_elbow_15mm_3mgt_backdrive_slip_upper_n"] > ba["j3_elbow_15mm_3mgt_estop_peak_n"]
    assert sa["tau_j1_90deg_1s_rms_500g_nm"] < sa["tau_j1_90deg_1s_smooth_500g_nm"]
    assert ba["empirical_g2_g3_tooth_jump_bench_required"] is True
    assert "dome_thermal_screening_budget" in sa
    assert sa["dome_thermal_screening_budget"]["j1_passive_base_soak_required"] is True
    assert "j5_j6_actuator_and_pinch_audit" in sa
    j56 = sa["j5_j6_actuator_and_pinch_audit"]
    assert j56["j5_pass_hot"] is True
    assert j56["j6_est_case_temp_25c_amb_c"] < j56["j6_iso13732_burn_limit_c"]
    assert j56["j6_thermal_bench_gate"] == "G10_soak_test_required"
    assert j56["j6_pass_iso15066_and_thermal_screening"] is True
    assert j56["j6_max_pinch_force_per_jaw_n"] <= 140.0
    assert sa["h3_pass_all_zones_under_sls"] is True
    assert sa["h3_worst_head_3d_0p15mps_n"] <= 130.0
    assert sa["coaxial_slip_observer_selftest"]["nominal"]["trip"] is False
    assert sa["coaxial_slip_observer_selftest"]["j3_slip_3deg"]["trip"] is True
    assert sa["coaxial_slip_observer_selftest"]["j3_slip_3deg"]["fault_class"] == "j3_coax_belt_slip"
    assert sa["hardware_pl_d_sls_sto_required"] is True
    assert sa["stands_statically_unclamped_0g"] is True
    assert sa["stands_statically_unclamped_500g"] is True
    assert sa["requires_bench_clamp_for_powered_ops"] is True
    ro = res["zero_weld_3task_rollout"]
    assert ro["mjEQ_WELD_active"] == 0
    assert ro["arm_link_collisions_enabled"] is True
    assert ro["pad_floor_contact_steps"] == 0
    assert ro["pad_socket_wall_contact_steps"] == 0
    assert ro["arm_illegal_contact_steps"] == 0
    assert ro["task1_cube_stack_pass"] is True
    assert ro["task2_pin_insert_pass"] is True
    assert ro["task3_500g_lift_pass"] is True
    assert ro["peak_tau_j2_nm"] <= sa["j2_cont_hot_65c_amb_nm"]
    assert ro["peak_tau_j3_nm"] <= sa["j3_cont_hot_65c_amb_nm"]
    assert ro["peak_tau_j4_nm"] <= sa["j4_cont_hot_nm"]
    saved = json.loads((SIM_DIR / "concept_c_rev2_physics_results.json").read_text(encoding="utf-8"))
    assert saved == res


def test_concept_c_rev210_coaxial_belt_slip_residual_observer() -> None:
    # 1. Nominal coupled trajectory across wide ROM: zero false trips
    for q2_d, q3_d in ((-110.0, 115.0), (-45.0, 90.0), (0.0, -115.0), (25.0, -60.0)):
        q2 = math.radians(q2_d)
        q3 = math.radians(q3_d)
        tm2 = N_J2_TOTAL * q2
        tm3 = N_J3_TOTAL * (COAX_C * q2 + q3)
        out = evaluate_coaxial_slip_observer(tm2, tm3, q2, q3, threshold_deg=2.5)
        assert out["trip"] is False
        assert out["fault_class"] == "nominal"

    # 2. Injected 3.0 deg J2 base-belt slip (joint lags motor by 3.0 deg)
    q2, q3 = math.radians(-45.0), math.radians(90.0)
    tm2 = N_J2_TOTAL * (q2 + math.radians(3.0))
    tm3 = N_J3_TOTAL * (COAX_C * q2 + q3)
    out_j2 = evaluate_coaxial_slip_observer(tm2, tm3, q2, q3, threshold_deg=2.5)
    assert out_j2["trip"] is True
    assert out_j2["fault_class"] == "j2_base_belt_slip"
    assert abs(out_j2["r2_deg"] - 3.0) < 1e-3

    # 3. Injected 3.0 deg J3 elbow-belt slip (joint q3 lags coaxial drive by 3.0 deg)
    tm2 = N_J2_TOTAL * q2
    tm3 = N_J3_TOTAL * (COAX_C * q2 + q3 + math.radians(3.0))
    out_j3 = evaluate_coaxial_slip_observer(tm2, tm3, q2, q3, threshold_deg=2.5)
    assert out_j3["trip"] is True
    assert out_j3["fault_class"] == "j3_coax_belt_slip"
    assert abs(out_j3["r3_deg"] - 3.0) < 1e-3

    # 4. Combined J2 + J3 slip (both belts ratchet under crash impact)
    tm2 = N_J2_TOTAL * (q2 + math.radians(4.0))
    tm3 = N_J3_TOTAL * (COAX_C * q2 + q3 - math.radians(3.5))
    out_both = evaluate_coaxial_slip_observer(tm2, tm3, q2, q3, threshold_deg=2.5)
    assert out_both["trip"] is True
    assert out_both["fault_class"] == "combined_j2_j3_belt_slip"


def test_concept_c_rev211_stretched_161p3_182p0_brep_and_coupled_physics() -> None:
    rep = run_study(out_dir=None, export_meshes=False, l1_mm=161.3, l2_mm=182.0)
    assert rep["solid_count"] == 99
    assert rep["all_parts_single_solid"] is True
    assert rep["interference_free_all_poses"] is True
    stroke_pairs = sum(v["pairs_checked"] for v in rep["gripper_stroke_checks"].values())
    rom_pairs = sum(v["pairs_checked"] for v in rep["articulated_rom_sweeps"].values())
    assert rep["all_pairs_zero_pose"]["pairs_checked"] + stroke_pairs + rom_pairs == 39825
    # Verify +1.6 mm stadium blister clears full ISO 13050 +-0.50 mm belt tolerance (425.5..426.5 mm -> zi=18.58..15.74 mm)
    import build123d as bd
    import tx101_concept_c_rev2_dome_study as _cad_mod
    prev_l1, prev_l2 = _cad_mod.L1_MM, _cad_mod.L2_MM
    try:
        _cad_mod.L1_MM, _cad_mod.L2_MM = 161.3, 182.0
        guard = _cad_mod._build_upper_arm_local()["j3_elbow_belt_guard"]
        for zi in (15.738, 17.066, 18.577):
            roller_at_z = (
                _cad_mod._cyl_y(-15.5, -0.5, 9.0, x=115.0, z=zi)
                + _cad_mod._cyl_y(-19.2, -0.5, 2.5, x=115.0, z=zi)
                + bd.Location((115.0, -17.45, 0.5 * zi)) * bd.Box(7.0, 3.5, zi)
            )
            assert _cad_mod._inter_mm3(roller_at_z, guard) == 0.0
    finally:
        _cad_mod.L1_MM, _cad_mod.L2_MM = prev_l1, prev_l2
    xml = _build_xml(rep, with_tasks=True)
    # Verify dynamic C-Rev2.11 arm-link collision capsule scaling (closes Round-11 Seat 2 P0)
    assert 'name="upper_col" type="capsule" fromto="0.026 0 0 0.10930 0 0" size="0.030"' in xml
    assert 'name="fore_col" type="capsule" fromto="0.05050 0 0 0.14900 0 0" size="0.030"' in xml

    res = run_audit_and_rollout(rollout_out=None, l1_mm=161.3, l2_mm=182.0)
    assert res["status"] == "SIM_SCREENING_ONLY"
    assert res["cad_solid_count"] == 99
    assert res["cad_all_poses_interference_free"] is True
    sa = res["static_and_safety_audit"]
    assert sa["full_reach_mm"] == 473.8
    assert sa["j2_pass_hot_65c_amb"] is True
    assert sa["j3_pass_hot_65c_amb"] is True
    assert sa["j4_pass_hot"] is True
    assert sa["swb01_rear_brake_j2_fos"] >= 2.5
    assert sa["swb01_rear_brake_j3_fos"] >= 3.0
    assert sa["belt_tension_audit_n"]["all_belts_pass_steady_working_rating"] is True
    assert sa["h3_pass_all_zones_under_sls"] is True
    assert sa["h3_worst_head_3d_0p15mps_n"] <= 130.0
    assert sa["stands_statically_unclamped_500g"] is True
    assert sa["j1_pass_1p10s_slew_cap_500g"] is True
    assert sa["j1_sls_0p40mps_cubic_min_slew_s"] >= 2.75
    assert sa["j1_pass_under_sls_0p40mps_500g"] is True
    assert sa["dome_thermal_screening_budget"]["dome_steady_heat_est_w"] > 28.5
    ro = res["zero_weld_3task_rollout"]
    assert ro["mjEQ_WELD_active"] == 0
    assert ro["arm_illegal_contact_steps"] == 0
    assert ro["task1_cube_stack_pass"] is True
    assert ro["task2_pin_insert_pass"] is True
    assert ro["task3_500g_lift_pass"] is True
    saved = json.loads((SIM_DIR / "concept_c_rev211_physics_results.json").read_text(encoding="utf-8"))
    assert saved == res

    import tx101_concept_c_rev210_wegiel30_parity as W30
    w30_res = W30.run_benchmark(variant="c_rev211")
    assert w30_res["pass_count"] == 8 and w30_res["total_count"] == 8
    assert w30_res["zero_weld_verified"] is True
    assert w30_res["zero_saucer_hits_verified"] is True
    saved_w30 = json.loads((SIM_DIR / "concept_c_rev211_wegiel30_parity_results.json").read_text(encoding="utf-8"))
    assert saved_w30 == w30_res


def test_concept_c_rev211_8task_challenging_zero_weld_parity() -> None:
    import tx101_concept_c_rev211_challenging_tasks as CT211
    res = CT211.run_all()
    assert res["status"] == "SIM_SCREENING_ONLY"
    assert res["coaxial_tendon_modeled"] is True
    assert res["passed"] == 8 and res["total"] == 8
    assert res["all_zero_weld"] is True
    assert res["all_zero_saucer_hits"] is True
    saved = json.loads((SIM_DIR / "concept_c_rev211_challenging_tasks_results.json").read_text(encoding="utf-8"))
    assert saved == res


def test_concept_c_rev2_urdf_and_mjcf_release_pack_export(tmp_path: Path) -> None:
    import xml.etree.ElementTree as ET
    import mujoco
    import export_concept_c_rev2_release_pack as EXP

    for variant, exp_reach_mm, exp_solids, with_meshes in (
        ("c_rev210", 425.5, 98, False),
        ("c_rev211", 473.8, 99, True),
    ):
        out_dir = tmp_path / variant
        manifest = EXP.export_release_pack(out_dir=out_dir, variant=variant, export_link_meshes=with_meshes)
        assert manifest["status"] == "SIM_SCREENING_ONLY"
        assert manifest["solid_count"] == exp_solids
        assert manifest["interference_free_all_poses"] is True

        urdf_p = out_dir / manifest["urdf_file"]
        mjcf_p = out_dir / manifest["mjcf_file"]
        root = ET.parse(urdf_p).getroot()
        urdf_mass = sum(float(m.attrib["value"]) for m in root.findall(".//inertial/mass"))
        assert abs(urdf_mass - manifest["total_robot_kg"]) < 0.002

        m_u = mujoco.MjModel.from_xml_path(str(urdf_p))
        d_u = mujoco.MjData(m_u)
        mujoco.mj_forward(m_u, d_u)
        roll_id = mujoco.mj_name2id(m_u, mujoco.mjtObj.mjOBJ_BODY, "roll_link")
        upper_id = mujoco.mj_name2id(m_u, mujoco.mjtObj.mjOBJ_BODY, "upper_link")
        assert abs((float(d_u.xpos[roll_id][0]) + 0.0668) * 1000.0 - exp_reach_mm) < 0.05
        assert abs(float(d_u.xpos[upper_id][2]) * 1000.0 - 216.0) < 0.05
        if with_meshes:
            assert m_u.nmesh == 8

        m_m = mujoco.MjModel.from_xml_path(str(mjcf_p))
        d_m = mujoco.MjData(m_m)
        mujoco.mj_forward(m_m, d_m)
        tcp_id = mujoco.mj_name2id(m_m, mujoco.mjtObj.mjOBJ_SITE, "pad_tcp")
        assert abs(float(d_m.site_xpos[tcp_id][0]) * 1000.0 - exp_reach_mm) < 0.05
        assert m_m.ntendon == 2


def test_concept_c_rev211_99part_manufacturing_schedule_parity(tmp_path: Path) -> None:
    import tx101_concept_c_rev211_bom_manifest as BOM
    import tx101_concept_c_rev211_laser_dxfs as DXF

    sched = BOM.build_schedule()
    assert sched["status"] == "SIM_SCREENING_ONLY"
    assert sched["part_count_c_rev211"] == 99
    assert sched["part_count_c_rev210"] == 98
    assert sched["delta_counts"] == {"UNCHANGED": 87, "MODIFIED": 11, "NEW": 1}
    assert sched["summary_by_process"]["Laser-Cut 6061-T6 Plate"]["count"] == 9
    ca = sched["cnc_billet_dfm_audit"]
    assert ca["cnc_part_count"] == 34
    assert ca["high_waste_migration_part_count"] == 8
    assert ca["high_waste_share_of_total_pct"] >= 85.0
    saved = json.loads((REPO_ROOT / "docs" / "concept_c_rev211_part_schedule.json").read_text(encoding="utf-8"))
    assert saved == sched

    dxf_man = DXF.export_laser_dxfs(out_dir=tmp_path / "dxfs", variant="c_rev211")
    assert dxf_man["flat_plate_count"] == 9
    assert dxf_man["nested_sheet_count"] == 4
    assert dxf_man["all_plates_zero_error_constant_thickness"] is True
    assert dxf_man["all_nested_sheets_zero_overlap"] is True
    assert dxf_man["max_vol_parity_err_pct"] < 0.01

    import tx101_concept_c_rev211_hardware_kit as HK
    kit = HK.build_hardware_kit()
    assert kit["status"] == "SIM_SCREENING_ONLY"
    assert kit["zero_fabricated_pricing"] is True
    assert kit["modeled_cots_part_count"] == 46
    assert kit["all_belts_iso13050_short_mountable"] is True
    assert kit["unmodeled_g6_fastener_count_per_arm"] >= 90
    saved_kit = json.loads((REPO_ROOT / "docs" / "concept_c_rev211_hardware_kit.json").read_text(encoding="utf-8"))
    assert saved_kit == kit

    import build_rev211_bom_explorer as EXP_HTML
    assert len(EXP_HTML.LASER_SHEETS) == len(dxf_man["nested_sheets"])
    for ui_s in EXP_HTML.LASER_SHEETS:
        live_s = dxf_man["nested_sheets"][f"{ui_s['gauge_mm']} 6061-T6"]
        assert ui_s["plates"] == live_s["part_count"]
        assert ui_s["sheet_mm"] == f"{live_s['blank_mm'][0]:.1f} × {live_s['blank_mm'][1]:.1f}"
        assert abs(ui_s["util_pct"] - live_s["utilization_pct"]) < 0.11
        assert ui_s["overlaps"] == live_s["bbox_overlaps"] == 0
    html = EXP_HTML.build_explorer_html()
    assert "http://" not in html.lower() and "https://" not in html.lower()
    saved_html = (REPO_ROOT / "tools" / "rev211-bom-explorer" / "index.html").read_text(encoding="utf-8")
    assert saved_html == html

    import build_rev211_coax_inspector as COAX_HTML
    coax_html = COAX_HTML.build_coax_inspector_html()
    assert "http://" not in coax_html.lower() and "https://" not in coax_html.lower()
    saved_coax = (REPO_ROOT / "tools" / "rev211-coax-inspector" / "index.html").read_text(encoding="utf-8")
    assert saved_coax == coax_html

    import tx101_concept_c_rev211_commissioning_contract as CC211
    cc = CC211.build_commissioning_contract()
    sc = CC211.verify_contract_selfcheck(cc)
    assert sc["passed"] is True and sc["checks_passed"] == sc["checks_total"] == 10
    saved_cc = json.loads((REPO_ROOT / "docs" / "concept_c_rev211_commissioning_contract.json").read_text(encoding="utf-8"))
    assert saved_cc == cc
    saved_cc_md = (REPO_ROOT / "docs" / "concept_c_rev211_commissioning_contract.md").read_text(encoding="utf-8")
    assert saved_cc_md == CC211.render_markdown(cc, sc)

    runbook_md = (REPO_ROOT / "docs" / "concept_c_rev211_assembly_runbook.md").read_text(encoding="utf-8")
    assert "SIM_SCREENING_ONLY" in runbook_md and "G2–G15 OPEN" in runbook_md
    for stage_hdr in ("(`12/99`)", "(`37/99`)", "(`14/99`)", "(`12/99`)", "(`24/99`)", "`123` unmodeled pcs/arm"):
        assert stage_hdr in runbook_md, f"Assembly runbook missing stage/kit count token {stage_hdr}"
    for p in sched["parts"]:
        assert f"`{p['part']}`" in runbook_md, f"Assembly runbook missing part {p['subassembly']}.{p['part']}"
    for token in ("414-3MGT-09", "360-3MGT-09", "426-3MGT-15", "6810-2RS", "6804-2RS", "F684ZZ", "625-2RS"):
        assert token in runbook_md, f"Assembly runbook missing hardware token {token}"

    import tx101_concept_c_rev211_harness_audit as HA211
    ha = HA211.build_harness_audit()
    hi = HA211.verify_harness_invariants(ha)
    assert hi["passed"] is True and hi["checks_passed"] == hi["checks_total"] == 7
    saved_ha = json.loads((REPO_ROOT / "docs" / "concept_c_rev211_harness_and_umbilical_spec.json").read_text(encoding="utf-8"))
    assert saved_ha == ha
    saved_ha_md = (REPO_ROOT / "docs" / "concept_c_rev211_harness_and_umbilical_spec.md").read_text(encoding="utf-8")
    assert saved_ha_md == HA211.render_markdown(ha, hi)

    import re
    maint_path = REPO_ROOT / "docs" / "concept_c_rev211_maintenance_and_spares.md"
    maint_md = maint_path.read_text(encoding="utf-8")
    assert "SIM_SCREENING_ONLY" in maint_md and "G2–G15 OPEN" in maint_md
    assert "stage2_full_metal_ready = false" in maint_md and "$" not in maint_md
    assert "BENCH_TBD" in maint_md
    assert len(kit["unmodeled_g6_consolidated_bins"]) == 19
    tier2_rows = re.findall(r"^\| \d+ \| [^|]+ \| `[^`]+` \| `\d+` \| `\+\d+` \| \*\*`\d+`\*\* \|$", maint_md, flags=re.M)
    assert len(tier2_rows) == 19, f"Expected 19 Tier-2 rows in maintenance doc, got {len(tier2_rows)}"
    for b in kit["unmodeled_g6_consolidated_bins"]:
        expected_row = (
            f"| {b['category']} | `{b['item']}` | `{b['qty_per_arm']}` "
            f"| `+{b['recommended_bench_spares']}` | **`{b['total_bench_kit_qty']}`** |"
        )
        assert expected_row in maint_md, f"Maintenance spares table drift on bin: {b['item']}"
    total_spares = kit["unmodeled_g6_total_pcs_with_spares"] - kit["unmodeled_g6_total_pcs_per_arm"]
    assert f"| **`{kit['unmodeled_g6_total_pcs_per_arm']}`** | **`+{total_spares}`** | **`{kit['unmodeled_g6_total_pcs_with_spares']}`** |" in maint_md
    maint_links = re.findall(r"\]\(([^)]+)\)", maint_md)
    assert len(maint_links) >= 10
    for rel in maint_links:
        assert not rel.startswith(("http://", "https://", "/")), f"Unexpected external/abs link in maint doc: {rel}"
        assert (maint_path.parent / rel.split("#")[0]).resolve().exists(), f"Broken link in maint doc: {rel}"

    idx_path = REPO_ROOT / "docs" / "concept_c_rev211_release_index.md"
    idx_md = idx_path.read_text(encoding="utf-8")
    assert "SIM_SCREENING_ONLY" in idx_md and "G2–G15 OPEN" in idx_md
    assert "stage2_full_metal_ready = false" in idx_md and "$" not in idx_md
    links = re.findall(r"\]\(([^)]+)\)", idx_md)
    assert len(links) >= 25, f"Release index expected >=25 artifact links, got {len(links)}"
    for rel in links:
        assert not rel.startswith(("http://", "https://", "/")), f"Unexpected external/abs link in release index: {rel}"
        target = (idx_path.parent / rel.split("#")[0]).resolve()
        assert target.exists(), f"Broken link in release index: {rel} -> {target}"
    for req_artifact in (
        "concept_c_rev211_part_schedule.json",
        "concept_c_rev211_hardware_kit.json",
        "concept_c_rev211_harness_and_umbilical_spec.json",
        "concept_c_rev211_commissioning_contract.json",
        "concept_c_rev211_assembly_runbook.md",
        "concept_c_rev211_maintenance_and_spares.md",
        "rev211-bom-explorer/index.html",
        "rev211-coax-inspector/index.html",
    ):
        assert req_artifact in idx_md, f"Release index missing core artifact {req_artifact}"
    phys211 = json.loads((REPO_ROOT / "simulation" / "concept_c_rev211_physics_results.json").read_text(encoding="utf-8"))
    st211 = phys211["static_and_safety_audit"]
    hf211 = json.loads((REPO_ROOT / "simulation" / "concept_c_rev211_hf_truecol_summary.json").read_text(encoding="utf-8"))
    chess211 = json.loads((REPO_ROOT / "simulation" / "concept_c_rev211_wegiel30_parity_results.json").read_text(encoding="utf-8"))
    chal211 = json.loads((REPO_ROOT / "simulation" / "concept_c_rev211_challenging_tasks_results.json").read_text(encoding="utf-8"))
    max_vdrop = max(r["v_drop_24v_pct"] for r in ha["power_voltage_drop_65c_24v"])
    rs4 = ha["rs485_2mbaud_1khz_audit"]["active_4_encoder_bus"]["bus_util_pct"]
    rs6 = ha["rs485_2mbaud_1khz_audit"]["expansion_6_encoder_bus"]["bus_util_pct"]
    for req_metric in (
        f"**`{sched['part_count_c_rev211']}/99`**",
        f"**`{phys211['cad_total_robot_kg']:.4f} kg`**",
        f"`{sched['total_mass_c_rev211_kg']:.4f} kg`",
        f"`+{sched['mass_delta_g']:.1f} g`",
        f"`R = {st211['full_reach_mm']:.1f} mm`",
        f"`c = 24/44 = {phys211['coaxial_coupling_c']:.4f}`",
        f"`J2 {st211['worst_case_j2_coupled_drive_500g_nm']:.3f} N·m ({st211['j2_hot_utilization_pct']:.1f}%)`",
        f"`J3 {st211['worst_case_j3_drive_500g_nm']:.3f} N·m ({round(100.0 * st211['worst_case_j3_drive_500g_nm'] / st211['j3_cont_hot_65c_amb_nm'], 1):.1f}%)`",
        f"`J4 {st211['worst_case_j4_500g_nm']:.3f} N·m ({round(100.0 * st211['worst_case_j4_500g_nm'] / st211['j4_cont_hot_nm'], 1):.1f}%)`",
        f"`{st211['swb01_rear_brake_j2_fos']:.2f}× / {st211['swb01_rear_brake_j3_fos']:.2f}×`",
        f"`{st211['belt_tension_audit_n']['j2_9mm_3mgt_work_fos']:.2f}× / {st211['belt_tension_audit_n']['j3_base_9mm_3mgt_work_fos']:.2f}× / {st211['belt_tension_audit_n']['j3_elbow_15mm_3mgt_work_fos']:.2f}×`",
        f"`{st211['h3_worst_hand_3d_reduced_0p40mps_n']:.2f} N` hand",
        f"`{st211['h3_worst_nonsingular_unreduced_0p40mps_n']:.2f} N` non-singular unreduced",
        f"`{st211['h3_worst_pinch_z_0p15mps_n']:.2f} N` Z-pinch",
        f"`{st211['h3_worst_head_3d_0p15mps_n']:.2f} N` skull",
        f"**`{hf211['mode_a_dx0']['total_pass']}/{hf211['mode_a_dx0']['total_clear']} (100.0%)`**",
        f"**`{hf211['mode_b_dx80']['total_pass']}/{hf211['mode_b_dx80']['total_clear']} (100.0%)`**",
        f"**`{chess211['pass_count']}/{chess211['total_count']} PASS`**",
        f"`{chess211['mean_cycle_time_s']:.2f} s` mean cycle",
        f"**`{chal211['passed']}/{chal211['total']} PASS`**",
        f"**`{ca['cnc_part_count']}/34`**",
        f"`{ca['total_part_volume_cm3']:.2f} cm³` part vol vs `{ca['total_naive_billet_cm3']:,.2f} cm³` naive billet = `{ca['total_naive_waste_cm3']:,.2f} cm³` waste",
        f"**`{ca['high_waste_share_of_total_pct']}%` (`{ca['high_waste_migration_cm3']:,.2f} cm³`)**",
        f"**`{kit['modeled_cots_part_count']}/46`**",
        f"`{kit['modeled_cots_total_mass_g']:,.2f} g`",
        f"**`{kit['unmodeled_g6_total_pcs_per_arm']}` net pcs/arm + `+{total_spares}` spares = `{kit['unmodeled_g6_total_pcs_with_spares']}` bench kit pcs across `{len(kit['unmodeled_g6_consolidated_bins'])}` unique bins**",
        f"**`{len(ha['harness_circuits'])}`** circuits",
        f"**`{ha['corridors']['corridor_a_hollow_spindle']['conduit_fill_pct']}%`**",
        f"**`{ha['corridors']['corridor_b_lid_umbilical_grommet']['conduit_fill_pct']}%`**",
        f"**`{max_vdrop:.2f}%`**",
        f"**`{rs4:.1f}%`** (4-enc) / **`{rs6:.2f}%`** (6-enc)",
        f"**`{hi['checks_passed']}/{hi['checks_total']}`** invariants PASS",
        f"**`{sc['checks_passed']}/{sc['checks_total']}`** machine-checked firmware torque/SLS/brake/gate invariants across `{len(cc['physical_bench_acceptance_gates'])}` bench gate blocks",
    ):
        assert req_metric in idx_md, f"Release index metric drift: {req_metric}"

    import tx101_concept_c_rev211_rfq_pack as RFQ
    rfq = RFQ.build_rfq_pack()
    rfq_inv = RFQ.verify_rfq_invariants(rfq)
    assert rfq_inv["passed"] is True and rfq_inv["checks_passed"] == rfq_inv["checks_total"] == 10
    saved_rfq = json.loads((REPO_ROOT / "docs" / "concept_c_rev211_rfq_pack.json").read_text(encoding="utf-8"))
    assert saved_rfq == rfq
    saved_rfq_md = (REPO_ROOT / "docs" / "concept_c_rev211_rfq_pack.md").read_text(encoding="utf-8")
    assert saved_rfq_md == RFQ.render_markdown(rfq, rfq_inv)
    assert "$" not in saved_rfq_md and "SIM_SCREENING_ONLY" in saved_rfq_md and "G2–G15 OPEN" in saved_rfq_md
    assert "concept_c_rev211_rfq_pack.json" in idx_md and "concept_c_rev211_rfq_pack.md" in idx_md

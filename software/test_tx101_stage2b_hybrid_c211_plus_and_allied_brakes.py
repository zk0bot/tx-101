#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Tests for Stage-2B HYBRID_C211_PLUS live 99-solid OCCT/MuJoCo proof, Allied brakes & Rear-Sled architecture."""
from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
SCRIPT = REPO_ROOT / "cad" / "tx101_stage2b_hybrid_c211_plus_and_allied_brakes.py"
OUT_JSON = REPO_ROOT / "docs" / "concept_c_rev211_stage2b_hybrid_c211_plus_and_allied_brakes.json"
OUT_MD = REPO_ROOT / "docs" / "concept_c_rev211_stage2b_hybrid_c211_plus_and_allied_brakes.md"


def test_stage2b_hybrid_c211_plus_and_allied_brakes_invariants_and_fences() -> None:
    rep = json.loads(OUT_JSON.read_text(encoding="utf-8"))
    md = OUT_MD.read_text(encoding="utf-8")

    assert rep["schema"] == "tx101_stage2b_hybrid_c211_plus_and_allied_brakes_v1"
    assert rep["status"] == "SIM_SCREENING_ONLY"
    assert rep["open_gates"] == "G2-G15 OPEN"
    assert rep["stage2_full_metal_ready"] is False
    assert rep["frozen_cad_modified"] is False
    assert rep["zero_fabricated_pricing_or_quotes"] is True
    assert rep["all_invariants_pass"] is True
    assert all(rep["invariants"].values())

    h = rep["hybrid_c211_plus"]
    ho = h["live_occt_brep"]
    hp = h["live_mujoco_physics"]
    assert ho["solid_count"] == 99
    assert ho["all_single_manifold"] is True
    assert ho["all_poses_and_6_corners_interference_free"] is True
    assert ho["unchanged_solids_vs_rev211"] == 90
    assert ho["clears_stock_f_shell_hi_nominally_at_q3_neg115"] is True
    assert ho["stock_f_shell_hi_x0_50p5_q3_neg115_clash_mm3"] == 0.0
    assert ho["stock_f_shell_hi_x0_50p5_q3_neg115_clear_mm"] > 0.20
    assert hp["h3_pass_all_zones"] is True
    assert hp["wegiel30_64sq_sweep"]["all_64_grasp_and_transit_pass"] is True
    assert hp["zero_weld_3task_rollout"]["all_3_tasks_pass"] is True
    assert hp["zero_weld_3task_rollout"]["mjEQ_WELD_active"] == 0

    br = rep["allied_brake_packaging_audit"]
    by_id = {c["model_id"]: c for c in br["candidates"]}
    assert by_id["miki_bxw_02_10l_direct"]["occt_272mm_dome_audit"]["fits_unmodified_272mm_dome"] is True
    assert by_id["miki_bxw_02_10l_5mm_adp"]["occt_272mm_dome_audit"]["fits_unmodified_272mm_dome"] is False
    assert by_id["miki_bxw_02_10l_5mm_adp"]["occt_272mm_dome_audit"]["j3_brake_interference_mm3"] == {}
    assert "dome_pos_x" in by_id["miki_bxw_02_10l_5mm_adp"]["occt_272mm_dome_audit"]["j3_enc_interference_mm3"]
    assert "dome_neg_x" in by_id["miki_bxw_02_10l_5mm_adp"]["occt_272mm_dome_audit"]["j2_enc_interference_mm3"]
    assert by_id["keb_combistop_08_0b_26_plus_5"]["occt_272mm_dome_audit"]["fits_unmodified_272mm_dome"] is True
    assert all(c["dome_heat_est_24v_full_w"] > c["dome_heat_est_12v_pwm_w"] for c in br["candidates"])
    assert len(br["keb_08_0b_axial_sweep_22_to_32mm"]) == 6
    assert br["keb_08_0b_axial_sweep_22_to_32mm"][-2]["plus_5mm_adp_fits_272mm"] is True
    assert br["keb_08_0b_axial_sweep_22_to_32mm"][-1]["plus_5mm_adp_fits_272mm"] is False

    rs = rep["rear_sled_106_superset_architecture"]
    assert "ANALYTICAL_PRE_CAD_SCREENING" in rs["model_fidelity"]
    assert rs["x_front_protrusion_mm"] <= 50.0
    assert rs["front_clearance_at_exact_so101_dx0_mm"] >= 4.0

    coo = rep["us_allied_46_cots_coo_audit"]
    assert coo["total_modeled_cots_audited"] == 46
    assert coo["status_counts"]["REPLACE_WITH_ALLIED_BRAKE"] == 2
    plg_parts = [p for p in coo["parts"] if p["part_fq"] in ("turret.j2_gb", "turret.j3_gb")]
    assert len(plg_parts) == 2 and all("Dunkermotoren PLG52" in p["allied_sourcing_action"] for p in plg_parts)
    assert "SIM_SCREENING_ONLY" in md and "G2–G15 OPEN" in md
    assert "$" not in OUT_JSON.read_text(encoding="utf-8")


def test_stage2b_hybrid_c211_plus_bit_exact_reproducibility() -> None:
    proc = subprocess.run([sys.executable, str(SCRIPT), "--check"], capture_output=True, text=True, check=False)
    assert proc.returncode == 0, f"--check failed:\nSTDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"

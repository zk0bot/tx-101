#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Unit tests for TX-101 & SO-101 chess-bench-v1 geometry, seam & storage audit."""
from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
MOD_PATH = REPO_ROOT / "software" / "tx101_chess_bench_v1_audit.py"
HAS_MUJOCO = importlib.util.find_spec("mujoco") is not None


def _load():
    spec = importlib.util.spec_from_file_location("tx101_chess_bench_v1_audit", MOD_PATH)
    assert spec and spec.loader
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_tx101_12mm_45deg_clears_all_collars():
    mod = _load()
    rows = mod.compute_clearance_matrix()
    slim45 = [r for r in rows if "12mm slim @ 45°" in r["variant"]]
    assert len(slim45) == 6  # nom + VHB x (14, 16, 18 mm)
    assert all(r["pass_crowded_rank"] for r in slim45)
    # Worst case (18 mm collar, 5.8 mm VHB blade) retains >= 2.0 mm neighbor corner margin
    worst = min(r["neighbor_corner_margin_mm"] for r in slim45)
    assert worst >= 2.0


def test_so101_std_jaw_collides_on_18mm_collar():
    mod = _load()
    rows = mod.compute_clearance_matrix()
    so_0_18 = [r for r in rows if "SO-101 std jaw @ 0°" in r["variant"] and r["collar_mm"] == 18.0]
    assert len(so_0_18) == 1
    assert so_0_18[0]["pass_crowded_rank"] is False
    assert so_0_18[0]["per_side_blade_margin_mm"] < 0.0


def test_tx101_reaches_64_squares_and_trays():
    mod = _load()
    sweep = mod.compute_64sq_reach_sweep([180.0, 200.0])
    tx = sweep["TX-101 Rev 3.3f"]
    assert all(r["board_pass"] == 64 and r["tray_pass"] == 8 and r["seam_carry_ok"] for r in tx)


def test_folded_storage_fits_mk4s_and_36_pieces():
    mod = _load()
    fs = mod.compute_folded_storage_envelope()
    assert fs["fits_mk4s_half_flat"] is True
    assert fs["internal_cavity_mm"]["total_slots"] >= 36
    assert fs["folded_thickness_mm"] < 60.0  # far slimmer than 113.6 mm standing


@pytest.mark.skipif(not HAS_MUJOCO, reason="mujoco not installed")
def test_mujoco_seam_step_budget():
    mod = _load()
    res = mod.run_mujoco_seam_sweep()
    assert res["available"] is True
    king = res["pieces"]["king_52mm_base20"]
    pawn = res["pieces"]["pawn_28mm_base18"]
    assert king["max_pass_dg_flat_mm"] >= 4.0
    assert pawn["max_pass_dz_straddle_mm"] >= 0.5
    assert king["max_pass_dz_straddle_mm"] >= 0.5


def test_wegiel30_tx101_reach_and_clearance_parity():
    mod = _load()
    w = mod.compute_wegiel30_parity_audit()
    tx = w["reach_parity"]["TX-101 Rev 3.3f"]
    so = w["reach_parity"]["SO-101 (URDF ref)"]

    assert tx["grasp_20deg"]["pass"] == 64
    assert tx["transit_above_king_45deg"]["pass"] == 64
    assert tx["max_strict_0deg_wood_near_mm"] == 45.0
    assert so["max_strict_0deg_wood_near_mm"] is None

    # Strict TX-101 dominance over SO-101 on Wegiel Royal 30 @ wood_near=75 mm
    assert tx["grasp_0deg"]["pass"] > so["grasp_0deg"]["pass"]
    assert tx["transit_above_king_0deg"]["pass"] > so["transit_above_king_0deg"]["pass"]
    assert tx["transit_above_king_20deg"]["pass"] > so["transit_above_king_20deg"]["pass"]
    assert tx["capture_tray_grasp_margin_mm"] > so["capture_tray_grasp_margin_mm"]

    # Stock 22 mm G11-FTO clears ALL 12-18 mm necks at 45 deg on 30.0 mm squares
    stock45 = [r for r in w["clearance_matrix_30mm"] if "22mm stock @ 45°" in r["variant"]]
    assert len(stock45) == 3
    assert all(r["pass_crowded_rank"] for r in stock45)


def test_wegiel30_sensitivity_capture_zones_and_a8_current():
    mod = _load()
    # TX-101 >= SO-101 across entire PnP/homography/nominal pitch band
    sens = mod.compute_wegiel30_pitch_sensitivity((25.75, 28.5, 30.0))
    assert len(sens) == 3
    assert all(r["tx101_ge_so101"] for r in sens)
    assert all(r["pitch_status"] == "PENDING_FK_TIEOUT" for r in sens)
    # 12 mm slim blades pass at 0 deg across ALL candidate pitches
    assert all(r["tx101_slim12_0deg_all_necks_pass"] for r in sens)

    # Tabletop no-fall capture zone filter approves CAP_NR & CAP_S, flags CAP_R & CAP_UL
    zones = {z["zone"]: z for z in mod.evaluate_tabletop_capture_zones(mod.TX101_KIN)}
    assert zones["CAP_NR"]["disposition"] == "APPROVED"
    assert zones["CAP_S"]["disposition"] == "APPROVED"
    assert zones["CAP_R"]["disposition"] == "unsafe_tabletop_fall_risk"
    assert zones["CAP_UL"]["disposition"] == "unsafe_tabletop_fall_risk"

    # Branch A static a8 lift current well under 2.0 A continuous thermal limit
    a8 = mod.estimate_a8_lift_current_margin(pitch_mm=30.0, piece_mass_kg=0.025)
    assert a8["within_cont_limit"] is True
    assert a8["branch_a_i_motor_a"] < 2.0
    assert a8["cont_margin_pct"] > 50.0


def test_concept_c_rev210_chess_parity_and_stretch_tradeoff():
    import json
    mod = _load()
    cp = mod.compute_concept_c_rev210_chess_parity()
    assert cp["saucer_keepout_mm"] == 145.0
    # Stock Concept C-Rev2.10 14x6.4 mm 2xM2 Z-lap blades pass 100% of Bench v1 @ 45 deg & Wegiel30 @ 0+45 deg!
    assert cp["c_rev210_stock_14mm_45deg_passes_all_v1"] is True
    assert cp["c_rev210_stock_14mm_0deg_and_45deg_pass_all_wegiel30"] is True
    # Chess Bench v1 (206.4 mm outer @ wood_near=145 mm): full 64/64 reach @ <=35 deg
    assert cp["c_rev210_v1_full_64_at_35deg"] is True
    # Honest Wegiel Royal 30 (295 mm outer @ wood_near=145 mm): stock L1=140/L2=155 reaches 52/64 @ 45 deg,
    # whereas UNANIMOUS Round-11 R2 Concept C-Rev2.11 (L1=161.3/L2=182.0, R=473.8 mm, 426-3MGT-15) achieves 64/64 @ <=40 deg & 45 deg!
    assert cp["c_rev210_wegiel30"]["tilt_45deg"]["grasp_pass"] == 52
    assert cp["c_rev211_stretch_wegiel30_full_64_at_40deg"] is True
    assert cp["c_rev211_stretch_wegiel30_full_64_at_45deg"] is True

    # Verify committed MuJoCo 4.2.0 8-task Wegiel30 zero-weld hot-continuous benchmark artifact
    res_p = REPO_ROOT / "simulation" / "concept_c_rev210_wegiel30_parity_results.json"
    assert res_p.exists()
    res = json.loads(res_p.read_text(encoding="utf-8"))
    assert res["status"] == "SIM_SCREENING_ONLY"
    assert res["zero_weld_verified"] is True
    assert res["zero_saucer_hits_verified"] is True
    assert res["pass_count"] == 8 and res["total_count"] == 8
    assert res["max_neighbor_shift_mm"] == 0.0
    assert res["max_j2_hot_cont_pct"] < 100.0

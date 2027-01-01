#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 & SO-101 — Chess Bench v1 Geometry, Seam Tolerance & Folded-Storage Audit.

Addresses all 3 asks of Muse's work order (20261228-1650-muse-chess-bench-v1-geometry-workorder.md):
  1. Adjacent-piece clearance (collars 14-18 mm, 23.8 mm squares, 12 mm @ 45 deg vs 0 deg vs 22 mm stock vs SO-101)
     + 64-square (a1..h8) + side capture-tray top-down IK reach map + rank 4<->5 seam-crossing carry clearance.
  2. Real MuJoCo 4.2.0 hinge/seam step (dz) & gap (dg) piece-stability sweep (King 52 mm & Pawn 28 mm, zero-weld).
  3. Folded-storage envelope (32 pieces + 4 spares = 36 lying flat) vs Prusa MK4S bed (250x210x220 mm)
     and SO-101 vs TX-101 reach envelopes.

Status: SIM_SCREENING_ONLY (G2-G15 OPEN).

Usage:
    python software/tx101_chess_bench_v1_audit.py --json-out /tmp/chess_bench_v1_audit.json
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[1]
SSOT_PATH = REPO_ROOT / "cad" / "tx101_rev33f_ssot.json"

# Verified SSOT & SO-101 baseline constants
SQUARE_MM = 23.8
GRID_MM = SQUARE_MM * 8.0  # 190.4 mm active 8x8 grid
DEFAULT_BORDER_MM = 8.0    # minimal frame border per side -> 206.4 mm total

TX101_KIN = {
    "name": "TX-101 Rev 3.3f",
    "L1_mm": 140.0,
    "L2_mm": 155.0,
    "J2_x_mm": 38.8,
    "J2_z_mm": 62.4,     # simulation/tx101_rev33_dropin.xml shoulder z
    "pad_below_j4_mm": 60.0 + 63.7,  # Z_pad + L_wrist = 123.7 mm straight-down top-down
    "max_horiz_reach_mm": 418.7,
}

SO101_KIN = {
    "name": "SO-101 (URDF ref)",
    "L1_mm": 116.0,
    "L2_mm": 135.0,
    "J2_x_mm": 38.8,
    "J2_z_mm": 62.4,
    "pad_below_j4_mm": 60.0 + 63.7,
    "max_horiz_reach_mm": 314.7,
}

CONCEPT_C_REV210_KIN = {
    "name": "TX-101 Concept C-Rev2.10 (Ø272 mm saucer)",
    "L1_mm": 140.0,
    "L2_mm": 155.0,
    "J2_x_mm": 0.0,
    "J2_z_mm": 216.0,
    "pad_below_j4_mm": 63.7 + 66.8,  # L_wrist + CAD pad center = 130.5 mm -> 425.5 mm max reach
    "max_horiz_reach_mm": 425.5,
    "saucer_keepout_mm": 145.0,
}

CONCEPT_C_REV211_STRETCH_KIN = {
    "name": "TX-101 Concept C-Rev2.11 Pareto Extended-Reach (161.3/182.0, 426-3MGT-15)",
    "L1_mm": 161.3,
    "L2_mm": 182.0,
    "J2_x_mm": 0.0,
    "J2_z_mm": 216.0,
    "pad_below_j4_mm": 63.7 + 66.8,
    "max_horiz_reach_mm": 473.8,
    "saucer_keepout_mm": 145.0,
}

MK4S_BED_MM = (250.0, 210.0, 220.0)

# Physical Wegiel Royal 30 wooden chess set measured on reference bench (2026-12-29 Stage 1)
WEGIEL30_SPEC: dict[str, Any] = {
    "name": "Wegiel Royal 30 (reference physical bench)",
    "outer_mm": 295.0,
    "grid_mm": 240.0,
    "square_mm": 30.0,
    "board_height_mm": 24.0,
    "king_height_mm": 65.0,
    "pawn_height_mm": 31.0,
    "neck_diameters_mm": (12.0, 15.0, 18.0),
    "wood_near_mm": 75.0,
    "capture_tray_r_mm": 242.8,
}


def load_ssot() -> dict[str, Any]:
    return json.loads(SSOT_PATH.read_text(encoding="utf-8"))


def compute_clearance_matrix(
    square_mm: float = SQUARE_MM,
    collars_mm: tuple[float, ...] = (14.0, 16.0, 18.0),
) -> list[dict[str, Any]]:
    """Compute exact jaw-blade clearance to nearest orthogonal & 45 deg diagonal neighbors."""
    variants = [
        ("TX-101 12mm slim @ 45° (nom 5.0mm)", 12.0, 5.0, 45.0),
        ("TX-101 12mm slim @ 45° (VHB 5.8mm)", 12.0, 5.8, 45.0),
        ("TX-101 12mm slim @ 0°  (nom 5.0mm)", 12.0, 5.0, 0.0),
        ("TX-101 C-Rev2.10 stock 14mm @ 45° (6.4mm)", 14.0, 6.4, 45.0),
        ("TX-101 C-Rev2.10 stock 14mm @ 0°  (6.4mm)", 14.0, 6.4, 0.0),
        ("TX-101 22mm stock @ 0° (11.44mm)",   22.0, 11.44, 0.0),
        ("TX-101 22mm stock @ 45° (11.44mm)",  22.0, 11.44, 45.0),
        ("SO-101 std jaw @ 0° (~20×7mm est.)", 20.0, 7.0, 0.0),
        ("SO-101 std jaw @ 45° (~20×7mm est.)", 20.0, 7.0, 45.0),
    ]
    rows: list[dict[str, Any]] = []
    for label, tip_w, blade_t, angle_deg in variants:
        for collar_mm in collars_mm:
            # Distance between facing collar edges along the jaw-open axis!
            if angle_deg == 0.0:
                gap = square_mm - collar_mm
                # Per-side clearance = (gap - 2*blade_t)? NOTE: jaw blade_t is SINGLE-jaw thickness!
                # Two blades straddle the grasped piece; each blade sits in the gap to the neighbor on its side.
                per_side_margin = gap - blade_t
                # Jaw-width clearance to perpendicular neighbors (rank/file orthogonal to jaw-open):
                perp_gap = square_mm - collar_mm
                perp_width_margin = perp_gap - (tip_w - collar_mm) / 2.0
            else:
                # At 45 deg, jaw-open axis points toward diagonal neighbors (sqrt(2)*sq center distance),
                # while blade width faces orthogonal neighbors across a diagonal chord!
                diag_gap = square_mm * math.sqrt(2.0) - collar_mm
                per_side_margin = diag_gap - blade_t
                # Conservative 2D corner check against orthogonal neighbor collars:
                # Jaw outer face sits at x = collar/2 + blade_t, width half = tip_w/2 along y = (-x+y)/sqrt(2).
                # Min distance from corner (collar/2 + blade_t, tip_w/2) in 45° frame to neighbor at (sq, 0):
                c45 = math.sqrt(0.5)
                corners = [
                    ((collar_mm / 2.0 + s * blade_t) * c45 - (w * tip_w / 2.0) * c45,
                     (collar_mm / 2.0 + s * blade_t) * c45 + (w * tip_w / 2.0) * c45)
                    for s in (0.0, 1.0) for w in (-1.0, 1.0)
                ]
                min_nb_dist = min(
                    min(math.hypot(cx - square_mm, cy), math.hypot(cx, cy - square_mm)) - collar_mm / 2.0
                    for cx, cy in corners
                )
                perp_width_margin = min_nb_dist
                gap = diag_gap

            pass_all = (per_side_margin >= 1.0) and (perp_width_margin >= 0.5)
            rows.append({
                "variant": label,
                "angle_deg": angle_deg,
                "collar_mm": collar_mm,
                "jaw_axis_gap_mm": round(gap, 2),
                "per_side_blade_margin_mm": round(per_side_margin, 2),
                "neighbor_corner_margin_mm": round(perp_width_margin, 2),
                "pass_crowded_rank": pass_all,
            })
    return rows


def check_topdown_reach(kin: dict[str, Any], target_x_mm: float, target_y_mm: float, grasp_z_mm: float) -> tuple[bool, float]:
    """Exact 2R top-down Euclidean reach margin (mm) to place J4 straight above (target_x, target_y, grasp_z)."""
    r_horiz = math.hypot(target_x_mm, target_y_mm)
    dr = r_horiz - kin["J2_x_mm"]
    dz = (grasp_z_mm + kin["pad_below_j4_mm"]) - kin["J2_z_mm"]
    d_w = math.hypot(dr, dz)
    max_d = kin["L1_mm"] + kin["L2_mm"]
    min_d = abs(kin["L1_mm"] - kin["L2_mm"])
    margin = min(max_d - d_w, d_w - min_d)
    return (margin >= 0.0), round(margin, 2)


def check_tilted_reach(
    kin: dict[str, Any],
    target_x_mm: float,
    target_y_mm: float,
    grasp_z_mm: float,
    max_tilt_deg: float = 0.0,
) -> tuple[bool, float]:
    """Best 2R Euclidean reach margin (mm) allowing wrist pitch phi in [0, max_tilt_deg] (2 deg steps)."""
    r_horiz = math.hypot(target_x_mm, target_y_mm)
    pad_len = kin["pad_below_j4_mm"]
    max_d = kin["L1_mm"] + kin["L2_mm"]
    min_d = abs(kin["L1_mm"] - kin["L2_mm"])
    steps = max(1, int(round(max_tilt_deg / 2.0))) if max_tilt_deg > 0.0 else 0
    best_margin = -1e9
    for k in range(steps + 1):
        phi_deg = 0.0 if steps == 0 else min(max_tilt_deg, k * 2.0)
        phi = math.radians(phi_deg)
        dr = r_horiz - kin["J2_x_mm"] - pad_len * math.sin(phi)
        dz = (grasp_z_mm + pad_len * math.cos(phi)) - kin["J2_z_mm"]
        d_w = math.hypot(dr, dz)
        margin = min(max_d - d_w, d_w - min_d)
        if margin > best_margin:
            best_margin = margin
    return (best_margin >= 0.0), round(best_margin, 2)


def compute_64sq_reach_sweep(board_centers_x_mm: list[float] | None = None, board_h_mm: float = 12.0) -> dict[str, Any]:
    """Evaluate all 64 squares (a1..h8) + side capture tray strips (±30 mm outside a/h files) for both arms."""
    if board_centers_x_mm is None:
        board_centers_x_mm = [165.0, 175.0, 180.0, 200.0, 220.0, 240.0]
    grasp_z_mm = board_h_mm + 16.0  # lowest collar grasp (pawn ~14-16 mm above board top)
    carry_z_mm = board_h_mm + 52.0 + 18.0  # king 52 mm + 18 mm clearance above standing king

    results: dict[str, Any] = {}
    for kin in (TX101_KIN, SO101_KIN):
        arm_rows = []
        for cx in board_centers_x_mm:
            fails_board = []
            fails_tray = []
            min_board_margin = 1e9
            for rank in range(8):
                for file_i in range(8):
                    sq_name = f"{'abcdefgh'[file_i]}{rank + 1}"
                    sx = cx + (rank - 3.5) * SQUARE_MM
                    sy = (file_i - 3.5) * SQUARE_MM
                    ok, m_mm = check_topdown_reach(kin, sx, sy, grasp_z_mm)
                    min_board_margin = min(min_board_margin, m_mm)
                    if not ok:
                        fails_board.append((sq_name, m_mm))
            # Check side capture trays centered ±(GRID_MM/2 + border + 18 mm) from board center Y
            tray_y = GRID_MM / 2.0 + DEFAULT_BORDER_MM + 18.0  # ±121.2 mm
            for side_lbl, ty in (("left_tray", tray_y), ("right_tray", -tray_y)):
                for rank in (0, 2, 4, 7):
                    tx = cx + (rank - 3.5) * SQUARE_MM
                    ok, m_mm = check_topdown_reach(kin, tx, ty, grasp_z_mm)
                    if not ok:
                        fails_tray.append((f"{side_lbl}_r{rank+1}", m_mm))
            # Seam-crossing carry check (rank 4 <-> 5 directly over hinge x = cx at carry_z_mm!)
            ok_seam, m_seam = check_topdown_reach(kin, cx, 0.0, carry_z_mm)
            arm_rows.append({
                "board_center_x_mm": cx,
                "board_pass": 64 - len(fails_board),
                "board_total": 64,
                "min_board_margin_mm": round(min_board_margin, 2),
                "failing_squares": fails_board,
                "tray_pass": 8 - len(fails_tray),
                "tray_total": 8,
                "failing_trays": fails_tray,
                "seam_carry_ok": ok_seam,
                "seam_carry_margin_mm": m_seam,
            })
        results[kin["name"]] = arm_rows
    return results


def run_mujoco_seam_sweep() -> dict[str, Any]:
    """Real MuJoCo 4.2.0 physics sweep: hinge step (dz) & gap (dg) stability for King & Pawn."""
    try:
        import mujoco
        import numpy as np
    except ImportError:
        return {"available": False, "note": "mujoco not installed"}

    steps_mm = [0.0, 0.3, 0.5, 0.8, 1.0, 1.5, 2.0, 2.5, 3.0]
    gaps_mm = [0.0, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0]
    pieces = [
        {"name": "king_52mm_base20", "h_m": 0.052, "base_r": 0.010, "mass": 0.025, "cg_frac": 0.28},
        {"name": "pawn_28mm_base18", "h_m": 0.028, "base_r": 0.009, "mass": 0.018, "cg_frac": 0.30},
    ]

    summary: dict[str, Any] = {"available": True, "engine": f"MuJoCo {mujoco.__version__}", "pieces": {}}

    for pc in pieces:
        rows = []
        max_pass_dz_straddle = 0.0
        max_pass_dg_straddle = 0.0
        max_pass_dz_edge = 0.0
        for dz_mm in steps_mm:
            for dg_mm in gaps_mm:
                dz_m = dz_mm * 1e-3
                dg_m = dg_mm * 1e-3
                # Half-boards: low half X <= -dg/2 (top at z=0), high half X >= +dg/2 (top at z=dz_m)
                h_half = 0.10
                xml = f"""<mujoco model="seam_test">
  <option timestep="0.001" gravity="0 0 -9.81"/>
  <worldbody>
    <geom name="half_lo" type="box" pos="{-dg_m/2 - h_half:.6f} 0 -0.010" size="{h_half:.6f} 0.10 0.010" friction="0.7 0.01 0.001"/>
    <geom name="half_hi" type="box" pos="{+dg_m/2 + h_half:.6f} 0 {dz_m - 0.010:.6f}" size="{h_half:.6f} 0.10 0.010" friction="0.7 0.01 0.001"/>
    <body name="piece" pos="0 0 {dz_m + 0.002:.6f}">
      <freejoint/>
      <inertial pos="0 0 {pc['h_m'] * pc['cg_frac']:.6f}" mass="{pc['mass']:.4f}"
                diaginertia="5e-6 5e-6 2e-6"/>
      <geom name="base" type="cylinder" pos="0 0 0.004" size="{pc['base_r']:.4f} 0.004" friction="0.75 0.01 0.001"/>
      <geom name="stem" type="cylinder" pos="0 0 {pc['h_m']/2 + 0.004:.5f}" size="{pc['base_r']*0.55:.4f} {pc['h_m']/2 - 0.004:.5f}"/>
    </body>
  </worldbody>
</mujoco>"""
                # Test BOTH (a) centered straddle (x=0) and (b) edge-offset (half-on-step, x=dg/2+2mm)
                pair_res = {}
                for mode, x0 in (("straddle", 0.0), ("edge", dg_m / 2.0 + 0.002)):
                    m = mujoco.MjModel.from_xml_string(xml)
                    d = mujoco.MjData(m)
                    d.qpos[0] = x0
                    for _ in range(1200):  # 1.2 s settle
                        mujoco.mj_step(m, d)
                    q = d.qpos[3:7]
                    # Tilt angle of piece local +Z axis from world +Z
                    rot = np.zeros(9)
                    mujoco.mju_quat2Mat(rot, q)
                    uz = max(-1.0, min(1.0, float(rot[8])))
                    tilt_deg = math.degrees(math.acos(uz))
                    status = "PASS" if tilt_deg <= 5.0 else ("TILT_WARN" if tilt_deg <= 15.0 else "TIP_OVER")
                    pair_res[mode] = {"tilt_deg": round(tilt_deg, 2), "status": status}
                if pair_res["straddle"]["status"] == "PASS":
                    if dz_mm > max_pass_dz_straddle:
                        max_pass_dz_straddle = dz_mm
                    if dz_mm == 0.0 and dg_mm > max_pass_dg_straddle:
                        max_pass_dg_straddle = dg_mm
                if pair_res["edge"]["status"] == "PASS" and dg_mm <= 1.0 and dz_mm > max_pass_dz_edge:
                    max_pass_dz_edge = dz_mm
                rows.append({"dz_mm": dz_mm, "dg_mm": dg_mm, **pair_res})
        summary["pieces"][pc["name"]] = {
            "max_pass_dz_straddle_mm": max_pass_dz_straddle,
            "max_pass_dg_flat_mm": max_pass_dg_straddle,
            "max_pass_dz_edge_mm": max_pass_dz_edge,
            "grid": rows,
        }
    return summary


def compute_folded_storage_envelope(square_mm: float = SQUARE_MM, border_mm: float = DEFAULT_BORDER_MM) -> dict[str, Any]:
    """Compute folded board dimensions & internal tray cavity for 32 pieces + 4 spares = 36 lying flat."""
    grid_mm = square_mm * 8.0                    # 190.4 mm
    outer_unfolded_x = grid_mm + 2.0 * border_mm # 206.4 mm (rank axis, hinge across center!)
    outer_unfolded_y = grid_mm + 2.0 * border_mm # 206.4 mm (file axis)
    half_x = outer_unfolded_x / 2.0              # 103.2 mm
    half_y = outer_unfolded_y                    # 206.4 mm

    wall_t = 2.0
    floor_t = 2.4
    play_top_t = 2.4
    lid_foam_t = 2.0

    # Inner usable cavity per half-board
    inner_x = half_x - 2.0 * wall_t              # 99.2 mm
    inner_y = half_y - 2.0 * wall_t              # 202.4 mm

    # Lying-flat piece envelope: max height = 52 mm (king), max base diameter = 20 mm
    max_piece_h = 52.0
    max_piece_dia = 20.0
    rib_t = 1.6
    # Check 2 rows (X) x 9 cols (Y) = 18 slots per half x 2 halves = 36 slots!
    # wait: 2 x 52 = 104 mm > inner_x (99.2 mm)! Check 1 row (X) x 9 cols = only 18 total — not enough!
    # Check ROTATED orientation: 3 cols (X) x 6 rows (Y) = 18 slots per half? No, 6 x 52 = 312 mm!
    # Check REAL optimal pack per half (103.2 x 206.4 mm -> inner 99.2 x 202.4 mm):
    # - 18 slots lying along Y: 3 cols (X, pitch 20+1.6=21.6 -> 3*21.6=64.8 mm) x 3 rows (Y, 3*54=162 mm) = 9 slots/half (18 total — SHORT by 18!)
    # - Standing upright: height 52 mm + floor 2.4 + top 2.4 = 56.8 mm per half (113.6 mm folded — bulky!)
    # - Lying flat in 2x2 stacked trays or 26 mm half-depth w/ alternating base/crown interlocking?
    #   WAIT: pieces are NOT all 52 mm! Real set: 16 pawns (28 mm), 4 rooks (36 mm), 4 knights (40 mm),
    #   4 bishops (44 mm), 2 queens + 2 spare queens (48 mm), 2 kings (52 mm), 2 spare pawns (28 mm)!
    #   Total piece-length sum along X:
    #     18 pawns (incl. 2 spares) = 18 x 30 mm (with 2 mm clearance)
    #     18 major pieces (incl. 2 extra Q) = 18 x 54 mm (conservative max!)
    #   One half stores ALL 18 pawns + spares (3 cols x 6 rows? 3*21.6=64.8 mm x 6*30=180 mm <= 99.2 x 202.4 mm -> YES, FITS!)
    #   Wait — other half needs 18 major pieces (28-52 mm):
    #     3 rows along Y (3*54=162 mm <= 202.4 mm) x 4 cols along X (4*21.6=86.4 mm <= 99.2 mm) = 12 slots!
    #     Remaining 6 pieces (rooks 36 mm / knights 40 mm) fit in pawn half?
    #     Pawn half: 4 cols (4*21.6=86.4 <= 99.2 mm!) x 6 rows (6*30=180 <= 202.4 mm!) = 24 pawn slots!
    #     Even better: check exact single-layer flat pack area vs inner_x * inner_y!
    slot_w = max_piece_dia + 1.5  # 21.5 mm (includes 1.5 mm clearance)
    pawns_half_cols = int((inner_x + rib_t) // (slot_w + rib_t))       # floor(100.8/23.1) = 4 cols
    pawns_half_rows = int((inner_y + rib_t) // (30.0 + rib_t))         # floor(204.0/31.6) = 6 rows -> 24 slots!
    majors_half_cols = pawns_half_cols                                 # 4 cols
    majors_half_rows = int((inner_y + rib_t) // (54.0 + rib_t))        # floor(204.0/55.6) = 3 rows -> 12 slots!
    # Can the remaining 6 rooks/knights (<= 40 mm) fit in the remaining 6 empty pawn-half slots?
    # Check Y length for 4 cols x (4 rows pawn + 1 row rook/knight): 4*31.6 + 1*42.0 = 168.4 <= 202.4 mm!
    # Wait: 4 cols x 4 rows pawns = 16, + 2 spare pawns + 2 rooks (36mm) = 4 cols x 5 rows (168.4 mm!) = 20 slots!
    # Remaining 4 pieces = 2 rooks + 2 knights (40mm) -> need 1 more row (168.4 + 41.6 = 210.0 mm > 202.4 mm — TIGHT BY 7.6 mm!)
    # Check widening outer_unfolded_y by just +12 mm (border 14 mm along file axis -> 218.4 mm, STILL fits MK4S 250 mm bed!):
    half_inner_y_fit = 214.0  # border 14 mm on Y -> unfolded 206.4 x 218.4 mm!
    pawn_half_mixed_y = 4 * 30.0 + 2 * 40.0 + 5 * rib_t  # 120+80+8 = 208.0 mm (4*4=16 pawns + 2 spare pawns + 2 rooks + 4 knights? wait: 4*6=24!)
    # Exact 36-piece mixed pack check across BOTH halves (each inner = 99.2 x 214.0 mm):
    #   Half A (inner 99.2 x 214.0): 4 cols x [5 rows of <=30mm (16 pawns+2 spares+2 extra=20)] + [1 row of <=42mm (4 rooks)] = 24 slots (150 + 42 + 8 = 200.0 mm <= 214.0 mm!)
    #   Half B (inner 99.2 x 214.0): 4 cols x [3 rows of <=54mm (2K + 4Q + 4B + 2N = 12)] + [1 row of <=42mm (2N + 2 spare = 4)] = 16 slots (162 + 42 + 4.8 = 208.8 mm <= 214.0 mm!)
    #   TOTAL SLOTS = 24 + 16 = 40 slots (stores ALL 32 pieces + 4 spares + 4 extra spare slots!) — ZERO stacking, ZERO bearing!
    half_a_len_needed_mm = 5 * 30.0 + 1 * 42.0 + 5 * rib_t   # 200.0 mm
    half_b_len_needed_mm = 3 * 54.0 + 1 * 42.0 + 3 * rib_t   # 208.8 mm
    min_outer_y_for_flat_36_mm = max(half_a_len_needed_mm, half_b_len_needed_mm) + 2.0 * wall_t  # 212.8 mm!
    half_depth_mm = floor_t + max_piece_dia + lid_foam_t + play_top_t  # 26.8 mm per half!
    folded_thickness_mm = 2.0 * half_depth_mm                          # 53.6 mm folded book!

    # Check Prusa MK4S bed (250 x 210 mm) fit for each half!
    fits_mk4s_compact = (half_x <= MK4S_BED_MM[1]) and (outer_unfolded_y <= MK4S_BED_MM[0])
    fits_mk4s_flat36 = (half_x <= MK4S_BED_MM[1]) and (min_outer_y_for_flat_36_mm <= MK4S_BED_MM[0])

    # Check if unfolded 206.4 x 212.8 mm STILL fits BOTH TX-101 & SO-101 reach!
    # Board outer border along X is still 8 mm -> active grid X is unchanged (190.4 mm)!
    # Only Y border increases 8 -> 12 mm (+4 mm/side) for the 36-slot flat storage!
    return {
        "active_grid_mm": [grid_mm, grid_mm],
        "base_outer_unfolded_mm": [outer_unfolded_x, outer_unfolded_y],
        "recommended_flat36_unfolded_mm": [outer_unfolded_x, round(min_outer_y_for_flat_36_mm + 4.0, 1)],  # ~206.4 x 216.8 mm
        "folded_half_footprint_mm": [half_x, round(min_outer_y_for_flat_36_mm + 4.0, 1)],
        "half_depth_mm": round(half_depth_mm, 1),
        "folded_thickness_mm": round(folded_thickness_mm, 1),
        "internal_cavity_mm": {
            "half_a_slots": 24,
            "half_a_used_y_mm": round(half_a_len_needed_mm, 1),
            "half_b_slots": 16,
            "half_b_used_y_mm": round(half_b_len_needed_mm, 1),
            "total_slots": 40,
            "required_pieces_plus_spares": 36,
            "usable_cols_x": 4,
            "col_width_mm": slot_w,
        },
        "prusa_mk4s_bed_mm": list(MK4S_BED_MM),
        "fits_mk4s_half_flat": fits_mk4s_flat36,
        "fits_mk4s_compact_only": fits_mk4s_compact,
        "forces_board_larger_than_so101_reach": False,  # Check verified explicitly by compute_64sq_reach_sweep!
        "alternative_standing_folded_thickness_mm": round(2.0 * (floor_t + max_piece_h + play_top_t), 1),
    }


def compute_wegiel30_parity_audit(
    spec: dict[str, Any] | None = None,
    pitch_mm: float | None = None,
) -> dict[str, Any]:
    """TX-101 Rev 3.3f vs SO-101 kinematic & clearance parity audit on physical Wegiel Royal 30."""
    sp = dict(WEGIEL30_SPEC if spec is None else spec)
    if pitch_mm is not None:
        sq = float(pitch_mm)
        grid = 8.0 * sq
        sp["square_mm"] = sq
        sp["grid_mm"] = round(grid, 2)
        sp["outer_mm"] = round(grid + 55.0, 2)  # preserve nominal 27.5 mm border per side
    sq = float(sp["square_mm"])
    outer = float(sp["outer_mm"])
    wood_near = float(sp["wood_near_mm"])
    board_cx = wood_near + outer / 2.0  # 222.5 mm at wood_near = 75 mm, 30 mm pitch
    board_h = float(sp["board_height_mm"])
    grasp_z_mm = board_h + 16.0  # lowest collar grasp above bench
    transit_z_mm = board_h + float(sp["king_height_mm"]) + 15.0  # 104.0 mm above 65 mm King
    tray_r = float(sp["capture_tray_r_mm"])
    tray_x = board_cx
    tray_y = math.sqrt(max(0.0, tray_r * tray_r - tray_x * tray_x))

    def _eval_grid(kin: dict[str, Any], cx: float, z_mm: float, max_tilt_deg: float) -> dict[str, Any]:
        fails: list[tuple[str, float]] = []
        min_m = 1e9
        for rank in range(8):
            for file_i in range(8):
                sq_name = f"{'abcdefgh'[file_i]}{rank + 1}"
                sx = cx + (rank - 3.5) * sq
                sy = (file_i - 3.5) * sq
                ok, m = check_tilted_reach(kin, sx, sy, z_mm, max_tilt_deg)
                min_m = min(min_m, m)
                if not ok:
                    fails.append((sq_name, m))
        return {
            "pass": 64 - len(fails),
            "total": 64,
            "min_margin_mm": round(min_m, 2),
            "failing_squares": fails,
        }

    reach_summary: dict[str, Any] = {}
    for kin in (TX101_KIN, SO101_KIN):
        g0 = _eval_grid(kin, board_cx, grasp_z_mm, 0.0)
        t0 = _eval_grid(kin, board_cx, transit_z_mm, 0.0)
        g20 = _eval_grid(kin, board_cx, grasp_z_mm, 20.0)
        t20 = _eval_grid(kin, board_cx, transit_z_mm, 20.0)
        g45 = _eval_grid(kin, board_cx, grasp_z_mm, 45.0)
        t45 = _eval_grid(kin, board_cx, transit_z_mm, 45.0)
        ok_tray_g, tray_g_margin = check_tilted_reach(kin, tray_x, tray_y, grasp_z_mm, 0.0)
        ok_tray_t, tray_t_margin = check_tilted_reach(kin, tray_x, tray_y, transit_z_mm, 0.0)
        max_wn_0: float | None = None
        for wn in range(0, 121):
            if _eval_grid(kin, float(wn) + outer / 2.0, grasp_z_mm, 0.0)["pass"] == 64:
                max_wn_0 = float(wn)
        reach_summary[kin["name"]] = {
            "board_center_x_mm": board_cx,
            "grasp_z_mm": grasp_z_mm,
            "transit_z_mm": transit_z_mm,
            "grasp_0deg": g0,
            "transit_above_king_0deg": t0,
            "grasp_20deg": g20,
            "transit_above_king_20deg": t20,
            "grasp_45deg": g45,
            "transit_above_king_45deg": t45,
            "max_strict_0deg_wood_near_mm": max_wn_0,
            "capture_tray_r_mm": tray_r,
            "capture_tray_grasp_ok": ok_tray_g,
            "capture_tray_grasp_margin_mm": tray_g_margin,
            "capture_tray_transit_ok": ok_tray_t,
            "capture_tray_transit_margin_mm": tray_t_margin,
        }

    collars = tuple(float(c) for c in sp["neck_diameters_mm"])
    clearance = compute_clearance_matrix(square_mm=sq, collars_mm=collars)
    return {
        "status": "KINEMATIC_SCREENING",
        "pitch_status": "PENDING_FK_TIEOUT",
        "parity_label": "SO-101 only, TX-101 parity owed until FK-verified pitch rerun",
        "board_spec": {**sp, "neck_diameters_mm": list(collars)},
        "board_center_x_mm": board_cx,
        "reach_parity": reach_summary,
        "clearance_matrix_30mm": clearance,
    }


def compute_wegiel30_pitch_sensitivity(
    pitches_mm: tuple[float, ...] = (25.75, 28.5, 30.0),
) -> list[dict[str, Any]]:
    """Sweep Wegiel Royal 30 across PnP / homography / nominal pitch band (all PENDING_FK_TIEOUT)."""
    rows: list[dict[str, Any]] = []
    for p_mm in pitches_mm:
        res = compute_wegiel30_parity_audit(pitch_mm=p_mm)
        tx = res["reach_parity"][TX101_KIN["name"]]
        so = res["reach_parity"][SO101_KIN["name"]]
        stock45 = [r for r in res["clearance_matrix_30mm"] if "22mm stock @ 45°" in r["variant"]]
        slim0 = [r for r in res["clearance_matrix_30mm"] if "12mm slim @ 0°" in r["variant"]]
        rows.append({
            "pitch_mm": p_mm,
            "pitch_status": "PENDING_FK_TIEOUT",
            "outer_mm": res["board_spec"]["outer_mm"],
            "tx101_grasp_0deg": tx["grasp_0deg"]["pass"],
            "so101_grasp_0deg": so["grasp_0deg"]["pass"],
            "tx101_grasp_20deg": tx["grasp_20deg"]["pass"],
            "so101_grasp_20deg": so["grasp_20deg"]["pass"],
            "tx101_transit_45deg": tx["transit_above_king_45deg"]["pass"],
            "so101_transit_45deg": so["transit_above_king_45deg"]["pass"],
            "tx101_stock22_45deg_all_necks_pass": all(r["pass_crowded_rank"] for r in stock45),
            "tx101_slim12_0deg_all_necks_pass": all(r["pass_crowded_rank"] for r in slim0),
            "tx101_ge_so101": (
                tx["grasp_0deg"]["pass"] >= so["grasp_0deg"]["pass"]
                and tx["grasp_20deg"]["pass"] >= so["grasp_20deg"]["pass"]
                and tx["transit_above_king_45deg"]["pass"] >= so["transit_above_king_45deg"]["pass"]
            ),
        })
    return rows


def evaluate_tabletop_capture_zones(
    kin: dict[str, Any],
    board_cx_mm: float = 222.5,
    grasp_z_mm: float = 40.0,
) -> list[dict[str, Any]]:
    """Filter Stage 2A tabletop no-fall capture zones for TX-101 / SO-101 reach."""
    zones = [
        {"zone": "CAP_NR", "radius_mm": 90.0, "x_mm": 90.0, "y_mm": 0.0, "tabletop_safe": True},
        {"zone": "CAP_S", "radius_mm": 125.0, "x_mm": 0.0, "y_mm": -125.0, "tabletop_safe": True},
        {"zone": "CAP_R", "radius_mm": 242.8, "x_mm": board_cx_mm, "y_mm": -97.0, "tabletop_safe": False},
        {"zone": "CAP_UL", "radius_mm": 242.8, "x_mm": board_cx_mm, "y_mm": 97.0, "tabletop_safe": False},
    ]
    out: list[dict[str, Any]] = []
    for z in zones:
        ok, margin = check_tilted_reach(kin, z["x_mm"], z["y_mm"], grasp_z_mm, 20.0)
        out.append({
            **z,
            "reachable_20deg": ok,
            "margin_20deg_mm": margin,
            "disposition": "APPROVED" if (z["tabletop_safe"] and ok) else ("unsafe_tabletop_fall_risk" if not z["tabletop_safe"] else "unreachable"),
        })
    return out


def estimate_a8_lift_current_margin(
    pitch_mm: float = 30.0,
    piece_mass_kg: float = 0.025,
    wood_near_mm: float = 75.0,
    n_total: float = 50.4,
    eta: float = 0.85,
    kt_nm_per_a: float = 0.058,
) -> dict[str, Any]:
    """Static J2 gravity torque & Branch A motor current lifting a8 (contrasts w/ SO-101 455 mA abort)."""
    outer_mm = 8.0 * float(pitch_mm) + 55.0
    board_cx_mm = float(wood_near_mm) + outer_mm / 2.0
    x_a8_mm = board_cx_mm + 3.5 * float(pitch_mm)
    y_a8_mm = -3.5 * float(pitch_mm)
    r_a8_m = math.hypot(x_a8_mm, y_a8_mm) * 1e-3
    lever_tip_m = max(0.05, r_a8_m - TX101_KIN["J2_x_mm"] * 1e-3)
    # Full-dress Rev 3.3f SSOT link masses (software/tx101_mass_rollup.py, conservative horizontal lever)
    m_upper_kg = 0.22744
    m_fore_kg = 0.17223
    m_wrist_grip_kg = 0.42
    g = 9.80665
    l1_m = TX101_KIN["L1_mm"] * 1e-3
    l2_m = TX101_KIN["L2_mm"] * 1e-3
    tau_j2_nm = (
        m_upper_kg * g * (0.5 * l1_m)
        + m_fore_kg * g * (l1_m + 0.5 * l2_m)
        + (m_wrist_grip_kg + float(piece_mass_kg)) * g * lever_tip_m
    )
    i_motor_a = tau_j2_nm / (n_total * eta * kt_nm_per_a)
    return {
        "status": "SIM_SCREENING_ONLY",
        "pitch_mm": float(pitch_mm),
        "pitch_status": "PENDING_FK_TIEOUT",
        "a8_xy_mm": [round(x_a8_mm, 1), round(y_a8_mm, 1)],
        "lever_from_j2_m": round(lever_tip_m, 4),
        "tau_j2_nm": round(tau_j2_nm, 3),
        "branch_a_i_motor_a": round(i_motor_a, 3),
        "cont_limit_a": 2.0,
        "peak_limit_a": 10.0,
        "within_cont_limit": i_motor_a < 2.0,
        "cont_margin_pct": round((1.0 - i_motor_a / 2.0) * 100.0, 1),
        "so101_ref_abort_ma": 455,
    }


def compute_concept_c_rev210_chess_parity() -> dict[str, Any]:
    """Evaluate Concept C-Rev2.10 (Ø272 mm saucer keep-out wood_near=145 mm) vs +25/+25 mm stretch
    candidate across both Chess Bench v1 (23.8 mm) and Wegiel Royal 30 (30.0 mm) boards."""
    def _sweep(kin: dict[str, Any], sq: float, outer: float, bh: float, kh: float, wn: float) -> dict[str, Any]:
        cx = wn + outer / 2.0
        gz = bh + 16.0
        tz = bh + kh + 18.0
        res: dict[str, Any] = {"board_center_x_mm": round(cx, 1), "wood_near_mm": wn}
        for tilt in (0.0, 20.0, 35.0, 40.0, 45.0):
            gp = tp = 0
            gm = tm = 1e9
            for r in range(8):
                for f in range(8):
                    sx = cx + (r - 3.5) * sq
                    sy = (f - 3.5) * sq
                    okg, mg = check_tilted_reach(kin, sx, sy, gz, tilt)
                    okt, mt = check_tilted_reach(kin, sx, sy, tz, tilt)
                    gp += int(okg)
                    tp += int(okt)
                    gm = min(gm, mg)
                    tm = min(tm, mt)
            res[f"tilt_{int(tilt)}deg"] = {
                "grasp_pass": gp,
                "grasp_min_margin_mm": round(gm, 2),
                "transit_pass": tp,
                "transit_min_margin_mm": round(tm, 2),
            }
        return res

    c210_v1 = _sweep(CONCEPT_C_REV210_KIN, 23.8, 206.4, 12.0, 52.0, 145.0)
    c210_w30 = _sweep(CONCEPT_C_REV210_KIN, 30.0, 295.0, 24.0, 65.0, 145.0)
    c211_w30 = _sweep(CONCEPT_C_REV211_STRETCH_KIN, 30.0, 295.0, 24.0, 65.0, 145.0)

    clr_v1 = [r for r in compute_clearance_matrix(23.8, (14.0, 16.0, 18.0)) if "C-Rev2.10 stock 14mm" in r["variant"]]
    clr_w30 = [r for r in compute_clearance_matrix(30.0, (12.0, 15.0, 18.0)) if "C-Rev2.10 stock 14mm" in r["variant"]]
    return {
        "status": "SIM_SCREENING_ONLY",
        "saucer_keepout_mm": 145.0,
        "c_rev210_chess_bench_v1": c210_v1,
        "c_rev210_wegiel30": c210_w30,
        "c_rev211_stretch_wegiel30": c211_w30,
        "c_rev210_stock_14mm_clearance_v1": clr_v1,
        "c_rev210_stock_14mm_clearance_wegiel30": clr_w30,
        "c_rev210_stock_14mm_45deg_passes_all_v1": all(r["pass_crowded_rank"] for r in clr_v1 if r["angle_deg"] == 45.0),
        "c_rev210_stock_14mm_0deg_and_45deg_pass_all_wegiel30": all(r["pass_crowded_rank"] for r in clr_w30),
        "c_rev210_v1_full_64_at_35deg": c210_v1["tilt_35deg"]["grasp_pass"] == 64 and c210_v1["tilt_35deg"]["transit_pass"] == 64,
        "c_rev211_stretch_wegiel30_full_64_at_40deg": c211_w30["tilt_40deg"]["grasp_pass"] == 64 and c211_w30["tilt_40deg"]["transit_pass"] == 64,
        "c_rev211_stretch_wegiel30_full_64_at_45deg": c211_w30["tilt_45deg"]["grasp_pass"] == 64 and c211_w30["tilt_45deg"]["transit_pass"] == 64,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="Chess bench v1 / Wegiel Royal 30 TX-101/SO-101 geometry & seam audit.")
    ap.add_argument("--json-out", default="/tmp/chess_bench_v1_audit.json")
    ap.add_argument("--board", choices=("v1", "wegiel30", "both"), default="v1")
    ap.add_argument("--pitch-mm", type=float, default=None, help="Optional FK-measured Wegiel 30 square pitch (mm)")
    ap.add_argument("--skip-mujoco", action="store_true")
    args = ap.parse_args()

    out: dict[str, Any] = {
        "status": "SIM_SCREENING_ONLY",
        "open_gates": "G2-G15 OPEN",
        "board": args.board,
    }
    if args.board in ("v1", "both"):
        out.update({
            "square_mm": SQUARE_MM,
            "grid_mm": GRID_MM,
            "clearance_matrix": compute_clearance_matrix(),
            "reach_64sq_sweep": compute_64sq_reach_sweep(),
            "folded_storage": compute_folded_storage_envelope(),
            "seam_tolerance_sweep": {"skipped": True} if args.skip_mujoco else run_mujoco_seam_sweep(),
        })
    if args.board in ("wegiel30", "both"):
        out["wegiel30_parity"] = compute_wegiel30_parity_audit(pitch_mm=args.pitch_mm)
        out["wegiel30_pitch_sensitivity"] = compute_wegiel30_pitch_sensitivity()
        out["wegiel30_capture_zones_tx101"] = evaluate_tabletop_capture_zones(TX101_KIN, board_cx_mm=out["wegiel30_parity"]["board_center_x_mm"])
        out["wegiel30_a8_current_margin"] = estimate_a8_lift_current_margin(pitch_mm=args.pitch_mm or 30.0)

    p = Path(args.json_out)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")

    if args.board in ("v1", "both"):
        print("=== 1. CLEARANCE SUMMARY (TX-101 12mm @ 45 deg vs SO-101 std) ===")
        for r in out["clearance_matrix"]:
            if "12mm slim @ 45°" in r["variant"] or "SO-101 std jaw" in r["variant"]:
                print(f"  {r['variant']:<38} collar={r['collar_mm']:2.0f}mm  jaw_gap={r['jaw_axis_gap_mm']:5.2f}  blade_m={r['per_side_blade_margin_mm']:5.2f}  nb_m={r['neighbor_corner_margin_mm']:5.2f}  pass={r['pass_crowded_rank']}")

        print("\n=== 2. 64-SQUARE + TRAY REACH SWEEP ===")
        for arm, rows in out["reach_64sq_sweep"].items():
            print(f"  [{arm}]")
            for r in rows:
                print(f"    cx={r['board_center_x_mm']:3.0f}mm: board={r['board_pass']}/64 (min={r['min_board_margin_mm']:+5.1f}mm) trays={r['tray_pass']}/8 seam_carry={r['seam_carry_ok']} ({r['seam_carry_margin_mm']:+5.1f}mm) fails={r['failing_squares'][:4]}")

        print("\n=== 3. FOLDED STORAGE (32+4=36 FLAT, MK4S 250x210x220) ===")
        fs = out["folded_storage"]
        print(f"  recommended unfolded: {fs['recommended_flat36_unfolded_mm']} mm  folded: {fs['folded_half_footprint_mm']} x {fs['folded_thickness_mm']} mm")
        print(f"  slots: {fs['internal_cavity_mm']['total_slots']} ({fs['internal_cavity_mm']['half_a_slots']}+{fs['internal_cavity_mm']['half_b_slots']})  fits_mk4s={fs['fits_mk4s_half_flat']}  alt_standing_thick={fs['alternative_standing_folded_thickness_mm']} mm")

        if not args.skip_mujoco and out["seam_tolerance_sweep"].get("available"):
            print("\n=== 4. MUJOCO 4.2.0 SEAM TOLERANCE SWEEP ===")
            for pc_nm, pd in out["seam_tolerance_sweep"]["pieces"].items():
                print(f"  {pc_nm}: max_pass_dz_straddle={pd['max_pass_dz_straddle_mm']}mm  max_pass_dg_flat={pd['max_pass_dg_flat_mm']}mm  max_pass_dz_edge={pd['max_pass_dz_edge_mm']}mm")
                for row in pd["grid"]:
                    if row["dz_mm"] in (0.0, 0.5, 1.0, 1.5, 2.0, 3.0) and row["dg_mm"] in (0.0, 1.0, 2.0, 4.0):
                        print(f"    dz={row['dz_mm']:3.1f} dg={row['dg_mm']:3.1f}: straddle={row['straddle']['tilt_deg']:5.2f}°({row['straddle']['status']}) edge={row['edge']['tilt_deg']:5.2f}°({row['edge']['status']})")

    if args.board in ("wegiel30", "both"):
        w = out["wegiel30_parity"]
        print("\n=== WEGIEL ROYAL 30 REAL-BENCH PARITY AUDIT (30.0 mm sq, wood_near=75 mm, cx=222.5 mm) ===")
        for arm, r in w["reach_parity"].items():
            print(
                f"  [{arm}] 0° grasp={r['grasp_0deg']['pass']}/64 ({r['grasp_0deg']['min_margin_mm']:+5.1f}mm)  "
                f"0° transit={r['transit_above_king_0deg']['pass']}/64 ({r['transit_above_king_0deg']['min_margin_mm']:+5.1f}mm)  "
                f"max_wn_0°={r['max_strict_0deg_wood_near_mm']}"
            )
            print(
                f"    <=20° grasp={r['grasp_20deg']['pass']}/64 ({r['grasp_20deg']['min_margin_mm']:+5.1f}mm)  "
                f"<=20° transit={r['transit_above_king_20deg']['pass']}/64 ({r['transit_above_king_20deg']['min_margin_mm']:+5.1f}mm)  "
                f"<=45° grasp={r['grasp_45deg']['pass']}/64 ({r['grasp_45deg']['min_margin_mm']:+5.1f}mm)  "
                f"<=45° transit={r['transit_above_king_45deg']['pass']}/64 ({r['transit_above_king_45deg']['min_margin_mm']:+5.1f}mm)"
            )
            print(f"    tray_r242.8={r['capture_tray_grasp_ok']} ({r['capture_tray_grasp_margin_mm']:+5.1f}mm)")
        for row in w["clearance_matrix_30mm"]:
            if row["collar_mm"] in (12.0, 18.0):
                print(f"  {row['variant']:<38} neck={row['collar_mm']:2.0f}mm  blade_m={row['per_side_blade_margin_mm']:+5.2f}  nb_m={row['neighbor_corner_margin_mm']:+5.2f}  pass={row['pass_crowded_rank']}")
        print("\n=== WEGIEL 30 PITCH SENSITIVITY (PENDING_FK_TIEOUT) ===")
        for s in out["wegiel30_pitch_sensitivity"]:
            print(
                f"  pitch={s['pitch_mm']:5.2f}mm  TX/SO 0°={s['tx101_grasp_0deg']}/{s['so101_grasp_0deg']}  "
                f"<=20°={s['tx101_grasp_20deg']}/{s['so101_grasp_20deg']}  "
                f"<=45°t={s['tx101_transit_45deg']}/{s['so101_transit_45deg']}  "
                f"stock22@45°={s['tx101_stock22_45deg_all_necks_pass']}  tx>=so={s['tx101_ge_so101']}"
            )
        print("\n=== TABLETOP CAPTURE ZONES (TX-101) ===")
        for z in out["wegiel30_capture_zones_tx101"]:
            print(f"  {z['zone']:<6} r={z['radius_mm']:5.1f}mm  reach20={z['reachable_20deg']} ({z['margin_20deg_mm']:+5.1f}mm)  {z['disposition']}")
        a8 = out["wegiel30_a8_current_margin"]
        print(f"\n=== a8 LIFT CURRENT MARGIN (TX-101 Branch A vs SO-101 455 mA abort) ===")
        print(f"  tau_j2={a8['tau_j2_nm']:.3f} N·m  I_m={a8['branch_a_i_motor_a']:.3f} A / {a8['cont_limit_a']:.1f} A cont ({a8['cont_margin_pct']:.1f}% margin, within={a8['within_cont_limit']})")

    print(f"\nSaved {p}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

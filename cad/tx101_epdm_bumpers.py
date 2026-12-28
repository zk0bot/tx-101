#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 RC2 — Parametric Gate G12/G9 EPDM Bulb-Trim Edge-Guard CAD (Pre-G9 Draft).

Models clip-on hollow-bulb EPDM edge guards covering exposed 0.100" (2.54 mm)
5052-H32 flanges and 0.187" (4.75 mm) 6061-T6 turret cheek edges, consuming
structural dimensions directly from ``tx101_rc2_g6_proto.PARAMS`` as the single
source of truth (zero duplicated literals, zero invented vendor SKUs/prices).

WARNING — PRE_G9_CAD_SCREENING ONLY:
  Geometric compressed-chord contact area (A_eff >= 1.20 cm^2 vs. 287.60 N
  screening peak / 240 N/cm^2 ISO/TS 15066 chest transient ceiling) is NOT a
  substitute for physical >= 1 kHz biofidelic impact testing. Exact EPDM
  durometer, retention under repeated strikes, and attenuation remain OPEN
  GATE G9.

Usage:
    python cad/tx101_epdm_bumpers.py --out /tmp/tx101_epdm_out
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

from build123d import (
    Align,
    Axis,
    BuildPart,
    BuildSketch,
    Circle,
    Compound,
    Cylinder,
    Locations,
    Mode,
    Plane,
    Pos,
    Rectangle,
    Rot,
    export_step,
    export_stl,
    extrude,
    fillet,
)

# Support both `python cad/tx101_epdm_bumpers.py` and module imports
_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

from tx101_rc2_g6_proto import (  # noqa: E402
    PARAMS as G6_PARAMS,
    build_base_turret_plate,
    build_bent_u_channel,
    build_j4_dorsal_bridge_cap,
    build_j4_wrist_clevis_120deg,
    build_turret_side_plate,
    build_wrist_cam_cradle_fdm,
)

# ---------------------------------------------------------------------------
# Parametric EPDM Bulb-Trim Constants (Single Source of Truth)
# ---------------------------------------------------------------------------
EPDM_PARAMS = {
    "status": "PRE_G9_CAD_SCREENING",
    "fit_clear_mm": 0.15,          # Slip-fit clearance per side (0.0 mm^3 assembly overlap)
    "t_clip_wall_mm": 1.50,        # U-clip wall thickness
    "bulb_od_mm": 10.0,            # Hollow top/leading EPDM bulb outer diameter
    "bulb_wall_mm": 2.0,           # Hollow bulb wall thickness (ID = 6.0 mm)
    "bulb_center_offset_mm": 3.5,  # Bulb center above outer spine top (fuses cleanly, >= 2.0 mm neck)
    "leg_depth_5052_mm": 5.0,      # Default U-clip leg engagement on 0.100" edges
    "leg_depth_upper_mm": 5.5,     # Slightly deeper grip on upper-arm flange (clears Ø16 bore)
    "leg_depth_6061_mm": 6.0,      # Deeper grip on 0.187" turret cheek top edge
    "f2_screw_scallop_r_mm": 3.6,  # Access relief for F2 split-window M3 SHCS heads
    "rho_epdm_kg_m3": 1150.0,      # Typical solid EPDM extrusion density (kg/m^3)
    # Guard span lengths (derived strictly to avoid F3/F2/bridge/fillet collisions)
    "len_upper_arm_guard_mm": 134.0,   # X_upper in [-16.0, +118.0] (stops before F3 relief X>=120)
    "len_forearm_guard_mm": 99.0,      # X_fore  in [+20.0, +119.0] (clears upper arm & J4 clevis)
    "len_j4_cheek_guard_mm": 24.0,     # X_clev  in [-7.0, +17.0]   (clears relief & bridge cap)
    "len_j4_distal_nose_mm": 37.6,     # Y_clev  in [-18.8, +18.8]  (stays inside flat web between bends)
    "len_turret_cheek_guard_mm": 88.0, # X_tur   in [-44.0, +44.0]  (2 mm inside 92 mm plate ends)
    # ISO/TS 15066 screening constants (DESIGN.md §§4, 7; analysis/materials.md §5)
    "screening_peak_force_n": 287.60,
    "iso_chest_pressure_limit_n_cm2": 240.0,
    "a_eff_min_cm2": 1.20,
}

MM3_TO_G_EPDM = EPDM_PARAMS["rho_epdm_kg_m3"] * 1e-6  # kg/m^3 -> g/mm^3


def _build_bulb_trim_extrusion(
    *,
    length_mm: float,
    plate_thickness_mm: float,
    leg_depth_mm: float,
    bulb_y_offset_mm: float = 0.0,
    scallops: list[tuple[float, float, float]] | None = None,
):
    """Build a straight clip-on EPDM hollow-bulb edge guard along +X.

    Local frame before optional placement rotation:
      - X: [0, length_mm]
      - Y: centered on plate centerline (throat centered at Y = 0)
      - Z: Z = 0 sits at the structural sheet edge being protected;
           clip legs extend down to Z = -leg_depth_mm;
           hollow bulb sits above Z = 0 (up to Z = fit_clear + t_wall + bulb_center_offset + R).

    Uses implicit ``extrude(...)`` immediately after each ``BuildSketch`` and
    asserts ``len(bp.pending_faces) == 0`` to prevent stale pending-face bugs.
    """
    c = EPDM_PARAMS["fit_clear_mm"]
    tw = EPDM_PARAMS["t_clip_wall_mm"]
    r_out = EPDM_PARAMS["bulb_od_mm"] / 2.0
    r_in = r_out - EPDM_PARAMS["bulb_wall_mm"]
    w_throat = plate_thickness_mm + 2.0 * c
    w_outer = w_throat + 2.0 * tw
    spine_top = c + tw
    bulb_cy = spine_top + EPDM_PARAMS["bulb_center_offset_mm"]

    # Build 2D cross-section in Plane.XY: X = width (maps to Y_arm), Y = height (maps to Z_arm)
    with BuildPart() as bp:
        # Outer U-clip spine + legs
        with BuildSketch(Plane.XY) as sk_clip:
            with Locations((0.0, -leg_depth_mm)):
                Rectangle(w_outer, leg_depth_mm + spine_top, align=(Align.CENTER, Align.MIN))
                fillet(sk_clip.vertices().group_by(Axis.Y)[0], radius=0.45)
        extrude(amount=length_mm)
        assert len(bp.pending_faces) == 0, "pending_faces must be empty after clip outer extrude"

        # Add hollow bulb outer cylinder fused seamlessly onto top spine
        # (optional bulb_y_offset_mm shifts bulb outward to clear telescoping links)
        with BuildSketch(Plane.XY):
            with Locations((bulb_y_offset_mm, bulb_cy)):
                Circle(radius=r_out)
        extrude(amount=length_mm)
        assert len(bp.pending_faces) == 0, "pending_faces must be empty after bulb outer extrude"

        # Subtract inner throat slot (clear slip-fit over sheet edge)
        with BuildSketch(Plane.XY):
            with Locations((0.0, -leg_depth_mm - 1.0)):
                Rectangle(w_throat, leg_depth_mm + c + 1.0, align=(Align.CENTER, Align.MIN))
        extrude(amount=length_mm, mode=Mode.SUBTRACT)
        assert len(bp.pending_faces) == 0, "pending_faces must be empty after throat subtract"

        # Subtract hollow bulb bore (leaves 2.0 mm compliant bulb wall, >= 2.0 mm neck above throat)
        with BuildSketch(Plane.XY):
            with Locations((bulb_y_offset_mm, bulb_cy)):
                Circle(radius=r_in)
        extrude(amount=length_mm, mode=Mode.SUBTRACT)
        assert len(bp.pending_faces) == 0, "pending_faces must be empty after bulb bore subtract"

        # Map (width=X, height=Y, len=Z) -> (len=X, width=Y, height=Z)
        # Same verified rotation as tx101_rc2_g6_proto: Rot(90, 0, 0) * Rot(0, 90, 0)
        bp.part = bp.part.moved(Rot(90, 0, 0) * Rot(0, 90, 0))

        # Optional semi-circular fastener access scallops on the outer (-Y) leg
        if scallops:
            for sx, sz, sr in scallops:
                with Locations(Pos(sx, -w_outer / 2.0, sz) * Rot(90, 0, 0)):
                    Cylinder(
                        radius=sr,
                        height=tw + 1.5,
                        mode=Mode.SUBTRACT,
                        align=(Align.CENTER, Align.CENTER, Align.CENTER),
                    )
    return bp.part


def build_epdm_upper_arm_top_guard():
    """Clip-on EPDM bulb guard for upper_arm_u_channel_5052 top 0.100" flange edges (x2)."""
    return _build_bulb_trim_extrusion(
        length_mm=EPDM_PARAMS["len_upper_arm_guard_mm"],
        plate_thickness_mm=G6_PARAMS["t_5052_sheet_mm"],
        leg_depth_mm=EPDM_PARAMS["leg_depth_upper_mm"],
    )


def build_epdm_forearm_top_guard():
    """Clip-on EPDM bulb guard for forearm_u_channel_5052 top 0.100" flange edges (x2).

    Includes two symmetric R=3.6 mm fastener scallops on the -Y clip leg so the
    F2 split side-access M3 cover screws remain accessible without guard removal.
    """
    L2 = G6_PARAMS["L2_forearm_mm"]
    flange = G6_PARAMS["fore_flange_mm"]
    x_start = 20.0
    sr = EPDM_PARAMS["f2_screw_scallop_r_mm"]
    z_local = flange * 0.82 - flange  # relative to top flange edge at Z = 0
    scallops = [
        (L2 * 0.26 - x_start, z_local, sr),
        (L2 * 0.74 - x_start, z_local, sr),
    ]
    return _build_bulb_trim_extrusion(
        length_mm=EPDM_PARAMS["len_forearm_guard_mm"],
        plate_thickness_mm=G6_PARAMS["t_5052_sheet_mm"],
        leg_depth_mm=EPDM_PARAMS["leg_depth_5052_mm"],
        scallops=scallops,
    )


def build_epdm_j4_clevis_cheek_guard():
    """Clip-on EPDM bulb guard for proximal j4_wrist_clevis_120deg_5052 top edges (x2).

    Shifts hollow bulb 1.2 mm outward (-Y local) so the telescoping forearm
    u-channel (|Y| = 18.5 mm, Z = 106.6 mm) clears with >= 0.43 mm margin.
    """
    return _build_bulb_trim_extrusion(
        length_mm=EPDM_PARAMS["len_j4_cheek_guard_mm"],
        plate_thickness_mm=G6_PARAMS["t_5052_sheet_mm"],
        leg_depth_mm=EPDM_PARAMS["leg_depth_5052_mm"],
        bulb_y_offset_mm=-1.2,
    )


def build_epdm_j4_distal_nose_guard():
    """Clip-on EPDM bulb guard protecting distal leading bottom edge of J4 clevis (x1)."""
    return _build_bulb_trim_extrusion(
        length_mm=EPDM_PARAMS["len_j4_distal_nose_mm"],
        plate_thickness_mm=G6_PARAMS["t_5052_sheet_mm"],
        leg_depth_mm=EPDM_PARAMS["leg_depth_5052_mm"],
    )


def build_epdm_turret_cheek_top_guard():
    """Clip-on EPDM bulb guard for turret_side_plate_6061 top 0.187" edges (x2)."""
    return _build_bulb_trim_extrusion(
        length_mm=EPDM_PARAMS["len_turret_cheek_guard_mm"],
        plate_thickness_mm=G6_PARAMS["t_6061_plate_mm"],
        leg_depth_mm=EPDM_PARAMS["leg_depth_6061_mm"],
    )


def _contact_area_screening(guard_lengths_mm: dict[str, float]) -> dict:
    """Geometric compressed-bulb contact area screening (PRE_G9_CAD_SCREENING)."""
    R = EPDM_PARAMS["bulb_od_mm"] / 2.0
    F_peak = EPDM_PARAMS["screening_peak_force_n"]
    p_lim = EPDM_PARAMS["iso_chest_pressure_limit_n_cm2"]
    a_min = EPDM_PARAMS["a_eff_min_cm2"]

    scenarios = {}
    for label, frac, patch_mm in (
        ("25pct_15mm_patch", 0.25, 15.0),
        ("30pct_20mm_patch", 0.30, 20.0),
    ):
        delta = EPDM_PARAMS["bulb_od_mm"] * frac
        chord_mm = 2.0 * math.sqrt(max(0.0, 2.0 * R * delta - delta * delta))
        per_guard = {}
        all_pass = True
        for name, g_len in guard_lengths_mm.items():
            eff_len = min(g_len, patch_mm)
            a_cm2 = (eff_len * chord_mm) / 100.0
            p_n_cm2 = F_peak / a_cm2
            ok = a_cm2 >= a_min
            if not ok:
                all_pass = False
            per_guard[name] = {
                "guard_len_mm": g_len,
                "effective_patch_len_mm": eff_len,
                "compressed_chord_mm": round(chord_mm, 2),
                "a_eff_cm2": round(a_cm2, 2),
                "pressure_at_287p6N_n_cm2": round(p_n_cm2, 1),
                "pass_a_eff_ge_1p20_cm2": ok,
                "pass_p_le_240_n_cm2": bool(p_n_cm2 <= p_lim),
            }
        scenarios[label] = {
            "compression_fraction": frac,
            "compression_mm": round(delta, 2),
            "patch_len_mm": patch_mm,
            "chord_mm": round(chord_mm, 2),
            "all_guards_pass_a_eff": all_pass,
            "guards": per_guard,
        }
    return {
        "note": (
            "PRE_G9_CAD_SCREENING geometric chord estimate only — NOT real-validated. "
            "Exact EPDM durometer, clip retention under repeated impact, and >= 1 kHz "
            "biofidelic attenuation remain OPEN GATE G9."
        ),
        "screening_peak_force_n": F_peak,
        "iso_chest_pressure_limit_n_cm2": p_lim,
        "a_eff_min_cm2": a_min,
        "scenarios": scenarios,
    }


def build_assembly_with_bumpers(g6_parts: dict, epdm_parts: dict) -> tuple[Compound, list[str]]:
    """Assemble 8 G6 structural solids + 9 placed EPDM edge guards (17 solids total)."""
    t_pl = G6_PARAMS["t_6061_plate_mm"]
    t_sh = G6_PARAMS["t_5052_sheet_mm"]
    y_side = G6_PARAMS["turret_side_y_mm"]
    j4_x = 14.0 + G6_PARAMS["L1_upper_mm"] + G6_PARAMS["L2_forearm_mm"]
    bore_z = 59.0 + t_pl + 30.0  # 93.75 mm exact J2 bore height of turret_side_plate
    z_upper = bore_z - G6_PARAMS["upper_flange_mm"] * 0.56
    z_fore = bore_z - G6_PARAMS["fore_flange_mm"] * 0.56
    z_clevis = bore_z - G6_PARAMS["j4_clevis_flange_mm"] * 0.56
    clevis_top_z = z_clevis + G6_PARAMS["j4_clevis_flange_mm"]

    # G6 structural baseline (identical transforms to tx101_rc2_g6_proto.main)
    placed = [
        g6_parts["base_turret_plate_6061"],
        g6_parts["turret_side_plate_6061"].moved(Pos(0.0, -y_side, 59.0 + t_pl) * Rot(90, 0, 0)),
        g6_parts["turret_side_plate_6061"].moved(Pos(0.0, y_side + t_pl, 59.0 + t_pl) * Rot(90, 0, 0)),
        g6_parts["upper_arm_u_channel_5052"].moved(Pos(14.0, 0.0, z_upper)),
        g6_parts["forearm_u_channel_5052"].moved(Pos(14.0 + G6_PARAMS["L1_upper_mm"], 0.0, z_fore)),
        g6_parts["j4_wrist_clevis_120deg_5052"].moved(Pos(j4_x, 0.0, z_clevis)),
        g6_parts["j4_dorsal_bridge_cap_5052"].moved(
            Pos(j4_x + G6_PARAMS["j4_bridge_x_center_mm"], 0.0, clevis_top_z - G6_PARAMS["j4_bridge_flange_mm"])
        ),
        g6_parts["wrist_cam_cradle_fdm"].moved(
            Pos(j4_x + G6_PARAMS["j4_bridge_x_center_mm"], 0.0, clevis_top_z)
        ),
    ]
    names = [
        "base_turret_plate_6061",
        "turret_side_plate_6061_L",
        "turret_side_plate_6061_R",
        "upper_arm_u_channel_5052",
        "forearm_u_channel_5052",
        "j4_wrist_clevis_120deg_5052",
        "j4_dorsal_bridge_cap_5052",
        "wrist_cam_cradle_fdm",
    ]

    # Upper arm top flanges (x2): local X in [-16, +118] -> assy X in [-2, +132]
    upper_y = G6_PARAMS["upper_web_mm"] / 2.0 - t_sh / 2.0
    upper_top_z = z_upper + G6_PARAMS["upper_flange_mm"]
    placed.append(epdm_parts["epdm_upper_arm_top_guard"].moved(Pos(-2.0, -upper_y, upper_top_z)))
    placed.append(epdm_parts["epdm_upper_arm_top_guard"].moved(Pos(-2.0, upper_y, upper_top_z)))
    names.extend(["epdm_upper_arm_top_guard_L", "epdm_upper_arm_top_guard_R"])

    # Forearm top flanges (x2): local X in [20, 119] derived dynamically from L1_upper_mm
    fore_x0 = 14.0 + G6_PARAMS["L1_upper_mm"] + 20.0
    fore_x1 = fore_x0 + EPDM_PARAMS["len_forearm_guard_mm"]
    fore_y = G6_PARAMS["fore_web_mm"] / 2.0 - t_sh / 2.0
    fore_top_z = z_fore + G6_PARAMS["fore_flange_mm"]
    placed.append(epdm_parts["epdm_forearm_top_guard"].moved(Pos(fore_x0, -fore_y, fore_top_z)))
    # Rotate +Y guard 180 deg around Z so scallops face +Y (outer side)!
    placed.append(epdm_parts["epdm_forearm_top_guard"].moved(Pos(fore_x1, fore_y, fore_top_z) * Rot(0, 0, 180)))
    names.extend(["epdm_forearm_top_guard_L", "epdm_forearm_top_guard_R"])

    # J4 wrist clevis proximal top flanges (x2): local X in [-7, +17] -> assy X in [258, 282]
    # Rotate +Y copy 180 deg around Z so the -1.2 mm outward bulb offset faces +Y (clear of forearm!)
    clev_y = G6_PARAMS["j4_clevis_web_mm"] / 2.0 - t_sh / 2.0
    placed.append(epdm_parts["epdm_j4_clevis_cheek_guard"].moved(Pos(j4_x - 7.0, -clev_y, clevis_top_z)))
    placed.append(
        epdm_parts["epdm_j4_clevis_cheek_guard"].moved(Pos(j4_x + 17.0, clev_y, clevis_top_z) * Rot(0, 0, 180))
    )
    names.extend(["epdm_j4_clevis_cheek_guard_L", "epdm_j4_clevis_cheek_guard_R"])

    # J4 distal nose bottom leading edge (x1): bulb points +X, centered on Z = z_clevis + t_sh/2
    # Guard local: X in [0, 37.6], Z_bulb = +height, throat centered at Y=0.
    # Transform: Rot(0, 90, 0) maps (x,y,z)->(z,y,-x); then Rot(0,0,90) maps (z,y,-x)->(-y,z,-x)?
    # Easier: Rot(0, 0, 90) * Rot(90, 0, 0) -> let's trace carefully:
    #   Start (x=len, y=thickness, z=bulb_up)
    #   Rot(0, 90, 0): (z, y, -x)  -> bulb points +X, thickness along Y, len along -Z
    #   Rot(90, 0, 0) * Rot(0, 90, 0): (z, x, y) -> bulb points +X, len along +Y, thickness along +Z!
    nose_len = EPDM_PARAMS["len_j4_distal_nose_mm"]
    nose_x = j4_x + (G6_PARAMS["j4_clevis_len_mm"] - 14.0)
    nose_z = z_clevis + t_sh / 2.0
    placed.append(
        epdm_parts["epdm_j4_distal_nose_guard"].moved(
            Pos(nose_x, -nose_len / 2.0, nose_z) * Rot(90, 0, 0) * Rot(0, 90, 0)
        )
    )
    names.append("epdm_j4_distal_nose_guard")

    # Turret cheek top edges (x2, 0.187" = 4.75 mm): Z_top = 122.75 mm
    # Symmetric inner faces Y = +/-y_side -> plates span [-y_side-t_pl, -y_side] and [+y_side, +y_side+t_pl]
    tur_top_z = 59.0 + t_pl + 59.0  # 122.75 mm
    tur_len = EPDM_PARAMS["len_turret_cheek_guard_mm"]
    placed.append(epdm_parts["epdm_turret_cheek_top_guard"].moved(Pos(-tur_len / 2.0, -y_side - t_pl / 2.0, tur_top_z)))
    placed.append(epdm_parts["epdm_turret_cheek_top_guard"].moved(Pos(-tur_len / 2.0, y_side + t_pl / 2.0, tur_top_z)))
    names.extend(["epdm_turret_cheek_top_guard_L", "epdm_turret_cheek_top_guard_R"])

    return Compound(children=placed), names


def main() -> int:
    parser = argparse.ArgumentParser(description="Build TX-101 G12/G9 parametric EPDM bulb-trim edge guards.")
    parser.add_argument("--out", type=Path, required=True, help="Output directory for STEP/STL/JSON")
    args = parser.parse_args()
    out_dir: Path = args.out
    out_dir.mkdir(parents=True, exist_ok=True)

    epdm_parts = {
        "epdm_upper_arm_top_guard": build_epdm_upper_arm_top_guard(),
        "epdm_forearm_top_guard": build_epdm_forearm_top_guard(),
        "epdm_j4_clevis_cheek_guard": build_epdm_j4_clevis_cheek_guard(),
        "epdm_j4_distal_nose_guard": build_epdm_j4_distal_nose_guard(),
        "epdm_turret_cheek_top_guard": build_epdm_turret_cheek_top_guard(),
    }
    meta = {
        "epdm_upper_arm_top_guard": (2, "0.100\"", EPDM_PARAMS["len_upper_arm_guard_mm"]),
        "epdm_forearm_top_guard": (2, "0.100\"", EPDM_PARAMS["len_forearm_guard_mm"]),
        "epdm_j4_clevis_cheek_guard": (2, "0.100\"", EPDM_PARAMS["len_j4_cheek_guard_mm"]),
        "epdm_j4_distal_nose_guard": (1, "0.100\"", EPDM_PARAMS["len_j4_distal_nose_mm"]),
        "epdm_turret_cheek_top_guard": (2, "0.187\"", EPDM_PARAMS["len_turret_cheek_guard_mm"]),
    }

    report: dict = {"params": EPDM_PARAMS, "parts": {}, "linear_trim_totals": {}, "coverage_screening": {}}
    total_0100_mm = 0.0
    total_0187_mm = 0.0
    total_mass_g = 0.0
    guard_lengths: dict[str, float] = {}

    for name, solid in epdm_parts.items():
        valid = bool(solid.is_valid)
        assert valid, f"Invalid B-Rep generated for {name}"
        vol = float(solid.volume)
        mass_g = vol * MM3_TO_G_EPDM
        bb = solid.bounding_box()
        qty, gauge, g_len = meta[name]
        if gauge == '0.100"':
            total_0100_mm += qty * g_len
        else:
            total_0187_mm += qty * g_len
        total_mass_g += qty * mass_g
        guard_lengths[name] = g_len

        export_step(solid, str(out_dir / f"{name}.step"))
        export_stl(solid, str(out_dir / f"{name}.stl"))
        report["parts"][name] = {
            "qty": qty,
            "grip_gauge": gauge,
            "length_mm": g_len,
            "is_valid_brep": valid,
            "volume_mm3": round(vol, 1),
            "est_mass_g_ea": round(mass_g, 1),
            "est_mass_g_total": round(qty * mass_g, 1),
            "bbox_mm": [round(bb.size.X, 2), round(bb.size.Y, 2), round(bb.size.Z, 2)],
        }

    report["linear_trim_totals"] = {
        "gauge_0p100in_mm": round(total_0100_mm, 1),
        "gauge_0p100in_ft": round(total_0100_mm / 304.8, 2),
        "gauge_0p187in_mm": round(total_0187_mm, 1),
        "gauge_0p187in_ft": round(total_0187_mm / 304.8, 2),
        "total_installed_mass_g": round(total_mass_g, 1),
        "recommended_order_note": "Add >= 20% spare cut/service margin when sourcing bulk EPDM bulb-trim.",
    }
    report["coverage_screening"] = _contact_area_screening(guard_lengths)
    for sc_name, sc in report["coverage_screening"]["scenarios"].items():
        assert sc["all_guards_pass_a_eff"], f"A_eff >= 1.20 cm^2 screening failed in {sc_name}"

    g6_parts = {
        "base_turret_plate_6061": build_base_turret_plate(),
        "turret_side_plate_6061": build_turret_side_plate(),
        "upper_arm_u_channel_5052": build_bent_u_channel(
            G6_PARAMS["L1_upper_mm"], G6_PARAMS["upper_web_mm"], G6_PARAMS["upper_flange_mm"], False
        ),
        "forearm_u_channel_5052": build_bent_u_channel(
            G6_PARAMS["L2_forearm_mm"], G6_PARAMS["fore_web_mm"], G6_PARAMS["fore_flange_mm"], True
        ),
        "j4_wrist_clevis_120deg_5052": build_j4_wrist_clevis_120deg(),
        "j4_dorsal_bridge_cap_5052": build_j4_dorsal_bridge_cap(),
        "wrist_cam_cradle_fdm": build_wrist_cam_cradle_fdm(),
    }
    assy, assy_names = build_assembly_with_bumpers(g6_parts, epdm_parts)
    assy_path = out_dir / "tx101_g6_with_epdm_bumpers_assembly.step"
    export_step(assy, str(assy_path))
    report["assembly"] = {
        "step_file": assy_path.name,
        "solid_count": len(assy_names),
        "solids": assy_names,
        "total_volume_mm3": round(float(assy.volume), 1),
    }

    (out_dir / "epdm_coverage_report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

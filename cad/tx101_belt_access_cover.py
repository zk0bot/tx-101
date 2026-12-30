#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 RC2 — F2 / G12 Split Side-Access Belt-Service Cover & Dust Gasket CAD.

Zero-CNC removable belt-inspection & replacement cover mating directly with
`forearm_u_channel_5052` (split_access=True) in cad/tx101_rc2_g6_proto.py:

  1. f2_belt_access_cover_5052 — Flat laser-cut 0.100" (2.54 mm) 5052-H32
     removable cover plate (zero bends; DXF exported in Unit.MM)
  2. f2_belt_dust_gasket_fdm   — Flat-printed 1.60 mm TPU 95A (or soft EPDM/neoprene
     sheet alternative) perimeter dust gasket clearing the exact rounded
     56.70 x 11.76 mm F2 belt-access window with 0.50 mm radial setback
  3. tx101_belt_access_cover_assembly.step — Mated assembly importing the real
     `forearm_u_channel_5052` from tx101_rc2_g6_proto.py for B-Rep interference,
     connectivity, and M3 clamp-stack verification

Key check encoded directly from G6 geometry:
  - Window center: X = 67.50 mm, Z = 15.68 mm (Y outer wall = -18.50 mm)
  - 4x M3 hole pattern: X = (35.10, 99.90 mm), Z = (8.40, 22.96 mm), Ø3.40 mm
  - Cover vertical span: Z = [5.10, 26.26 mm] (21.16 mm tall, symmetric ±3.30 mm
    around screw row, clears forearm lower r_out=5.08 mm bend tangent AND stays
    1.74 mm below top edge)
  - Clamp stack: 2.54 (wall) + 1.60 (gasket) + 2.54 (cover) = 6.68 mm -> mandates
    M3 x 12 mm SHCS + DIN 985 nyloc nut (M3 x 10 mm leaves only 3.32 mm < 4.0 mm nut)

NOTE: PRE_G6_CAD_SCREENING — Do NOT send DXFs for production cutting until
G2/G3/G6/G12 freeze final forearm & Viton V-ring seal datums.

Usage:
    python cad/tx101_belt_access_cover.py --out /tmp/tx101_belt_cover_out
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from build123d import (
    Align,
    BuildPart,
    BuildSketch,
    Circle,
    Compound,
    Cylinder,
    ExportDXF,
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

_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

from tx101_rc2_g6_proto import PARAMS as G6_PARAMS, build_bent_u_channel  # noqa: E402

# Derived directly from build_bent_u_channel(L2, fore_web, fore_flange, split_access=True)
L2_MM = G6_PARAMS["L2_forearm_mm"]          # 155.0 mm (Rev 3.3f SSOT)
WEB_MM = G6_PARAMS["fore_web_mm"]           # 37.0 mm
FLANGE_MM = G6_PARAMS["fore_flange_mm"]     # 28.0 mm
T_SHEET_MM = G6_PARAMS["t_5052_sheet_mm"]   # 2.54 mm (0.100" 5052-H32)
BEND_R_OUT_MM = G6_PARAMS["bend_r_inner_mm"] + T_SHEET_MM  # 5.08 mm

WIN_CX_MM = L2_MM * 0.50                    # 67.50 mm
WIN_CZ_MM = FLANGE_MM * 0.56                # 15.68 mm
WIN_W_MM = L2_MM * 0.42                     # 56.70 mm
WIN_H_MM = FLANGE_MM * 0.42                 # 11.76 mm
WIN_CORNER_R_MM = 2.5

SCREW_DX_HALF_MM = L2_MM * (0.74 - 0.50)    # 32.40 mm (pitch = 64.80 mm)
SCREW_DZ_HALF_MM = FLANGE_MM * (0.82 - 0.56)  # 7.28 mm (pitch = 14.56 mm)
SCREW_HOLE_D_MM = 3.40                      # M3 clearance (r = 1.70 mm)

# Symmetric margins clearing both lower outer bend tangent (5.08 mm) and the
# forearm q=0 Ø3.2 mm witness hole (X = 29.70 mm, right edge = 31.30 mm).
COVER_X_MARGIN_MM = 3.30
COVER_Z_MARGIN_MM = 3.30
COVER_W_MM = 2.0 * (SCREW_DX_HALF_MM + COVER_X_MARGIN_MM)  # 71.40 mm (+0.50 mm witness clear)
COVER_H_MM = 2.0 * (SCREW_DZ_HALF_MM + COVER_Z_MARGIN_MM)  # 21.16 mm
COVER_CORNER_R_MM = 2.5

WITNESS_HOLE_RIM_X_MM = L2_MM * 0.22 + G6_PARAMS["witness_m3_d_mm"] / 2.0  # 31.30 mm
COVER_X_MIN_MM = WIN_CX_MM - COVER_W_MM / 2.0                              # 31.80 mm
WITNESS_HOLE_CLEARANCE_MM = COVER_X_MIN_MM - WITNESS_HOLE_RIM_X_MM         # +0.50 mm

GASKET_T_MM = 1.60                          # TPU 95A FDM or cut EPDM/neoprene dust gasket
GASKET_WIN_SETBACK_MM = 0.50                # Radial setback outward from belt window edge

# Densities (kg/m^3 -> g/mm^3 = 1e-6)
RHO_5052_G_MM3 = G6_PARAMS["rho_5052_kg_m3"] * 1e-6
RHO_TPU_G_MM3 = 1210.0 * 1e-6

CLAMP_STACK_MM = T_SHEET_MM + GASKET_T_MM + T_SHEET_MM  # 6.68 mm

COVER_PARAMS = {
    "status": "PRE_G6_CAD_SCREENING",
    "alloy": "5052-H32",
    "t_cover_mm": T_SHEET_MM,
    "t_gasket_mm": GASKET_T_MM,
    "cover_w_mm": round(COVER_W_MM, 2),
    "cover_h_mm": round(COVER_H_MM, 2),
    "window_w_mm": round(WIN_W_MM, 2),
    "window_h_mm": round(WIN_H_MM, 2),
    "screw_pitch_x_mm": round(2.0 * SCREW_DX_HALF_MM, 2),
    "screw_pitch_z_mm": round(2.0 * SCREW_DZ_HALF_MM, 2),
    "screw_hole_d_mm": SCREW_HOLE_D_MM,
    "cover_x_min_mm": round(COVER_X_MIN_MM, 2),
    "witness_hole_clearance_mm": round(WITNESS_HOLE_CLEARANCE_MM, 2),
    "cover_z_min_mm": round(WIN_CZ_MM - COVER_H_MM / 2.0, 2),
    "cover_z_max_mm": round(WIN_CZ_MM + COVER_H_MM / 2.0, 2),
    "lower_bend_tangent_mm": round(BEND_R_OUT_MM, 2),
    "top_edge_clearance_mm": round(FLANGE_MM - (WIN_CZ_MM + COVER_H_MM / 2.0), 2),
    "clamp_stack_mm": round(CLAMP_STACK_MM, 2),
    "recommended_fastener": "4x ISO 4762 M3 x 12 mm SHCS + DIN 985 nyloc nut",
}


def build_access_cover_5052():
    """Flat 0.100" 5052-H32 belt-service cover (bed/sheet flat in Plane.XY, z=0..t)."""
    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk:
            Rectangle(COVER_W_MM, COVER_H_MM)
            fillet(sk.vertices(), radius=COVER_CORNER_R_MM)
            hole_pts = [
                (sx, sz)
                for sx in (-SCREW_DX_HALF_MM, SCREW_DX_HALF_MM)
                for sz in (-SCREW_DZ_HALF_MM, SCREW_DZ_HALF_MM)
            ]
            with Locations(*hole_pts):
                Circle(radius=SCREW_HOLE_D_MM / 2.0, mode=Mode.SUBTRACT)
        extrude(amount=T_SHEET_MM)
        assert len(bp.pending_faces) == 0
    return bp.part


def build_dust_gasket_fdm():
    """Flat 1.60 mm TPU 95A perimeter dust gasket clearing F2 belt window."""
    gw = WIN_W_MM + 2.0 * GASKET_WIN_SETBACK_MM
    gh = WIN_H_MM + 2.0 * GASKET_WIN_SETBACK_MM
    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk:
            Rectangle(COVER_W_MM, COVER_H_MM)
            fillet(sk.vertices(), radius=COVER_CORNER_R_MM)
        extrude(amount=GASKET_T_MM)
        # Subtract inner belt window cutout & 4x M3 clearance holes cleanly
        with Locations(Pos(0.0, 0.0, -0.5)):
            with BuildSketch(Plane.XY) as sk_w:
                Rectangle(gw, gh)
                fillet(sk_w.vertices(), radius=WIN_CORNER_R_MM)
            extrude(amount=GASKET_T_MM + 1.0, mode=Mode.SUBTRACT)
        for sx in (-SCREW_DX_HALF_MM, SCREW_DX_HALF_MM):
            for sz in (-SCREW_DZ_HALF_MM, SCREW_DZ_HALF_MM):
                with Locations(Pos(sx, sz, -0.5)):
                    Cylinder(
                        radius=SCREW_HOLE_D_MM / 2.0,
                        height=GASKET_T_MM + 1.0,
                        mode=Mode.SUBTRACT,
                        align=(Align.CENTER, Align.CENTER, Align.MIN),
                    )
        assert len(bp.pending_faces) == 0
    return bp.part


def build_cover_dxf_sketch():
    """2D XY face profile for ExportDXF ($INSUNITS = mm)."""
    with BuildSketch(Plane.XY) as sk:
        Rectangle(COVER_W_MM, COVER_H_MM)
        fillet(sk.vertices(), radius=COVER_CORNER_R_MM)
        hole_pts = [
            (sx, sz)
            for sx in (-SCREW_DX_HALF_MM, SCREW_DX_HALF_MM)
            for sz in (-SCREW_DZ_HALF_MM, SCREW_DZ_HALF_MM)
        ]
        with Locations(*hole_pts):
            Circle(radius=SCREW_HOLE_D_MM / 2.0, mode=Mode.SUBTRACT)
    return sk.sketch


def build_assembly(forearm, gasket, cover):
    """Seat gasket & cover flush onto forearm -Y outer face (zero overlap)."""
    y_outer = -WEB_MM / 2.0  # -18.50 mm
    # Local XY (normal +Z) rotated Rot(90, 0, 0) maps +Z -> -Y, +Y -> +Z, +X -> +X!
    gasket_placed = gasket.moved(Pos(WIN_CX_MM, y_outer, WIN_CZ_MM) * Rot(90.0, 0.0, 0.0))
    cover_placed = cover.moved(Pos(WIN_CX_MM, y_outer - GASKET_T_MM, WIN_CZ_MM) * Rot(90.0, 0.0, 0.0))
    return Compound(children=[forearm, gasket_placed, cover_placed])


def _part_metrics(solid, rho: float, name: str) -> dict:
    bb = solid.bounding_box()
    vol = float(solid.volume)
    return {
        "name": name,
        "volume_mm3": round(vol, 2),
        "mass_g": round(vol * rho, 2),
        "bbox_mm": [
            round(float(bb.size.X), 2),
            round(float(bb.size.Y), 2),
            round(float(bb.size.Z), 2),
        ],
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Build TX-101 F2 belt-access cover & dust gasket CAD.")
    parser.add_argument("--out", type=Path, default=Path("/tmp/tx101_belt_cover_out"), help="Output directory")
    args = parser.parse_args()
    out_dir: Path = args.out
    out_dir.mkdir(parents=True, exist_ok=True)

    cover = build_access_cover_5052()
    gasket = build_dust_gasket_fdm()
    forearm = build_bent_u_channel(L2_MM, WEB_MM, FLANGE_MM, split_access=True)

    # Export individual parts BEFORE attaching into Compound (build123d sets .parent)
    parts = [
        ("f2_belt_access_cover_5052", cover, RHO_5052_G_MM3),
        ("f2_belt_dust_gasket_fdm", gasket, RHO_TPU_G_MM3),
        ("forearm_u_channel_ref", forearm, RHO_5052_G_MM3),
    ]
    summary_parts = []
    for name, solid, rho in parts:
        export_step(solid, str(out_dir / f"{name}.step"))
        export_stl(solid, str(out_dir / f"{name}.stl"))
        summary_parts.append(_part_metrics(solid, rho, name))

    # Export 2D flat DXF for laser cutting (Unit.MM -> $INSUNITS = 4)
    dxf_path = out_dir / "flat_5052_f2_belt_access_cover.dxf"
    dxf_exp = ExportDXF(version="R2010", unit="mm")
    dxf_exp.add_shape(build_cover_dxf_sketch())
    dxf_exp.write(str(dxf_path))

    asm = build_assembly(forearm, gasket, cover)
    asm_step = out_dir / "tx101_belt_access_cover_assembly.step"
    export_step(asm, str(asm_step))

    summary = {
        "params": COVER_PARAMS,
        "parts": summary_parts,
        "added_mass_g": round(
            summary_parts[0]["mass_g"] + summary_parts[1]["mass_g"], 2
        ),
        "dxf_path": str(dxf_path),
        "assembly_step": str(asm_step),
        "assembly_volume_mm3": round(float(asm.volume), 2),
    }
    (out_dir / "belt_access_cover_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

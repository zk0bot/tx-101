#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 RC2 — Modular B6 18-20 V Garage Tool-Battery UPS Dock Prototype (Pre-G15 Draft).

Per the TX-101 v1 Architecture Decision Record (Decision #3):
  - Baseline v1 runs on 24 V wall DC + mandatory G15 active brake-chopper (3.3 ohm HS25).
  - This modular clip-on dock provides an OPTIONAL 18-20 V garage tool-battery UPS /
    hot-swap feed over a keyed XT60 auxiliary header (target ideal-diode OR-ing gap <= 2.0 ms).

Parts generated (zero CNC milling, SendCutSend + FDM PETG):
  1. b6_base_plate_6061        — 0.187" (4.75 mm) flat 6061-T6 base plate (same stock as turret)
  2. b6_dock_riser_5052        — 0.100" (2.54 mm) 5052-H32 inverted-U electronics shroud/riser
                                 housing the ideal-diode OR-ing / 18->24 V boost PCB underneath
  3. b6_tool_battery_shoe_fdm  — Brand-swappable FDM PETG slide-on battery shoe envelope
                                 (swap ONLY this printed shoe for different 18-20 V tool brands)

Exported DXF:
  - flat_6061_b6_base_plate.dxf (2D laser-cut outline, Unit.MM)

NOTE (OPEN_G15 & IP/TRADEMARK BOUNDARY):
  b6_tool_battery_shoe_fdm is intentionally a GENERIC blank mounting carrier
  for a keyed XT60 pigtail with mandatory external BMS / low-voltage cutoff
  (LVC). Do NOT commit proprietary OEM power-tool slide-rail, latch, contour
  (design-patent), logo, or color trade-dress geometry into this repository.
  Prefer open standard 18-24 V XT60 packs (e.g., BMS-protected LiFePO4) or
  user-sourced third-party adapters. See docs/ip_legal_and_fto_screening.md.

Usage:
    python cad/tx101_b6_battery_dock.py --out /tmp/tx101_b6_out
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

from build123d import (
    Align,
    Axis,
    Box,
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
    SlotOverall,
    export_step,
    export_stl,
    extrude,
    fillet,
)

PARAMS = {
    "status": "PRE_G15_MODULAR_DRAFT",
    "t_6061_plate_mm": 4.75,      # 0.187" flat 6061-T6 (shares stock with base_turret_plate_6061)
    "t_5052_sheet_mm": 2.54,      # 0.100" press-brake bent 5052-H32
    "bend_r_inner_mm": 2.54,      # 1.0t inner bend radius
    # Base plate footprint (compact beside TX-101 turret)
    "base_len_mm": 136.0,
    "base_w_mm": 108.0,
    # Inverted-U riser enclosing ideal-diode OR-ing + boost PCB (<= 2.0 ms switchover gap)
    "riser_len_mm": 104.0,
    "riser_w_mm": 88.0,
    "riser_h_mm": 30.0,           # Internal clearance under web = 27.46 mm
    # Ideal-diode carrier PCB mounting hole pattern (shared on base plate)
    "pcb_hole_dx_mm": 64.0,
    "pcb_hole_dy_mm": 48.0,
    # Brand-swappable FDM PETG battery shoe envelope (OPEN_G15 generic)
    "shoe_len_mm": 90.0,
    "shoe_w_mm": 74.0,
    "shoe_h_mm": 12.0,
    "shoe_wall_mm": 2.5,
    # Densities (kg/m^3 -> g/mm^3 = 1e-6)
    "rho_6061_kg_m3": 2700.0,
    "rho_5052_kg_m3": 2680.0,
    "rho_petg_kg_m3": 1270.0,
}


def build_b6_base_plate_6061():
    """Flat 6061-T6 (0.187") dock base: 4x M5 desk slots, 4x M3 PCB standoffs, 4x M3 riser tie-down."""
    t = PARAMS["t_6061_plate_mm"]
    L, W = PARAMS["base_len_mm"], PARAMS["base_w_mm"]
    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk:
            Rectangle(L, W)
            fillet(sk.vertices(), radius=6.0)
        extrude(amount=t)
        assert len(bp.pending_faces) == 0
        # 4x M5 desk-mounting slots in outer corners
        for sx in (-L / 2.0 + 11.0, L / 2.0 - 11.0):
            for sy in (-W / 2.0 + 11.0, W / 2.0 - 11.0):
                with Locations(Pos(sx, sy, -0.5)):
                    with BuildSketch(Plane.XY):
                        SlotOverall(10.0, 5.5)
                    extrude(amount=t + 2.0, mode=Mode.SUBTRACT)
        # 4x M3 standoff holes for ideal-diode OR-ing / boost carrier PCB
        pdx, pdy = PARAMS["pcb_hole_dx_mm"] / 2.0, PARAMS["pcb_hole_dy_mm"] / 2.0
        for sx in (-pdx, pdx):
            for sy in (-pdy, pdy):
                with Locations(Pos(sx, sy, -0.5)):
                    Cylinder(radius=1.65, height=t + 2.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # Asymmetric poka-yoke cable-exit notch on +X edge (keyed XT60 auxiliary header side, rounded corners)
        with Locations(Pos(L / 2.0 - 2.0, 0.0, -0.5)):
            with BuildSketch(Plane.XY) as sk_notch:
                Rectangle(8.0, 16.0)
                fillet(sk_notch.vertices().group_by(Axis.X)[0], radius=2.0)
            extrude(amount=t + 2.0, mode=Mode.SUBTRACT)
    return bp.part


def build_b6_dock_riser_5052():
    """5052-H32 (0.100") inverted-U electronics shroud & battery shoe platform."""
    t = PARAMS["t_5052_sheet_mm"]
    r_in = PARAMS["bend_r_inner_mm"]
    r_out = r_in + t
    L = PARAMS["riser_len_mm"]
    W = PARAMS["riser_w_mm"]
    H = PARAMS["riser_h_mm"]
    with BuildPart() as bp:
        # Inverted-U cross-section built in Plane.XY: X=W, Y=H, top web at Y=H
        with BuildSketch(Plane.XY) as sk_o:
            Rectangle(W, H, align=(Align.CENTER, Align.MIN))
            fillet(sk_o.vertices().group_by(Axis.Y)[-1], radius=r_out)
        extrude(amount=L)
        with BuildSketch(Plane.XY) as sk_i:
            with Locations((0.0, -1.0)):
                Rectangle(W - 2.0 * t, H - t + 1.0, align=(Align.CENTER, Align.MIN))
            fillet(sk_i.vertices().group_by(Axis.Y)[-1], radius=r_in)
        extrude(amount=L, mode=Mode.SUBTRACT)
        assert len(bp.pending_faces) == 0, "pending_faces must be empty after riser extrude"
        # Rotate into dock frame: X=length (centered), Y=width, Z=height (bottom edges at Z=0)
        bp.part = bp.part.moved(Pos(-L / 2.0, 0.0, 0.0) * Rot(90, 0, 0) * Rot(0, 90, 0))
        # Passive convection slots on BOTH side walls (+/-Y) for ideal-diode & boost cooling
        for sy in (-1, 1):
            for vx in (-26.0, 0.0, 26.0):
                with Locations(Pos(vx, sy * (W / 2.0 - t / 2.0), H * 0.45) * Rot(90, 0, 0)):
                    with BuildSketch(Plane.XY):
                        SlotOverall(16.0, 5.5)
                    extrude(amount=t + 4.0, both=True, mode=Mode.SUBTRACT)
        # 4x M4 mounting holes on flat top web matching b6_tool_battery_shoe_fdm
        for sx in (-34.0, 34.0):
            for sy in (-26.0, 26.0):
                with Locations(Pos(sx, sy, H - t - 0.5)):
                    Cylinder(radius=2.2, height=t + 2.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # Keyed XT60 panel-mount auxiliary output cutout on +Y front skirt? Better: top rear notch on +X side wall
        # Use side-skirt M3 tie-down holes (2 per side) near bottom edge for L-brackets to base plate
        for sx in (-38.0, 38.0):
            with Locations(Pos(sx, 0.0, 6.0) * Rot(90, 0, 0)):
                Cylinder(radius=1.7, height=W + 6.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    return bp.part


def build_b6_tool_battery_shoe_fdm():
    """Brand-swappable FDM PETG slide-on shoe plate (OPEN_G15 generic envelope)."""
    L = PARAMS["shoe_len_mm"]
    W = PARAMS["shoe_w_mm"]
    H = PARAMS["shoe_h_mm"]
    tw = PARAMS["shoe_wall_mm"]
    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk:
            Rectangle(L, W)
            fillet(sk.vertices(), radius=4.0)
        extrude(amount=H)
        assert len(bp.pending_faces) == 0
        # Recessed slide-channel bay leaving uniform floor (tw) and side rails
        with Locations(Pos(-4.0, 0.0, tw)):
            with BuildSketch(Plane.XY) as sk_bay:
                Rectangle(L - 2.0 * tw + 8.0, W - 2.0 * tw - 8.0)
                fillet(sk_bay.vertices(), radius=2.0)
            extrude(amount=H, mode=Mode.SUBTRACT)
        # Keyed XT60 bulkhead wire exit slot through +X end wall
        with Locations(Pos(L / 2.0 - tw / 2.0, 0.0, tw + 4.5) * Rot(0, 90, 0)):
            with BuildSketch(Plane.XY):
                SlotOverall(16.0, 6.0)
            extrude(amount=tw + 4.0, both=True, mode=Mode.SUBTRACT)
        # 2x generic blade-terminal pass-through pockets (OPEN_G15: verify pack spacing)
        for sy in (-12.0, 12.0):
            with Locations(Pos(18.0, sy, -0.5)):
                with BuildSketch(Plane.XY):
                    SlotOverall(12.0, 3.0)
                extrude(amount=tw + 2.0, mode=Mode.SUBTRACT)
        # 4x M4 bolt holes matching b6_dock_riser_5052 top web (spacing +/-34 x +/-26 mm)
        for sx in (-34.0, 34.0):
            for sy in (-26.0, 26.0):
                with Locations(Pos(sx, sy, -0.5)):
                    Cylinder(radius=2.2, height=H + 2.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return bp.part


def export_base_dxf(out_dir: Path) -> str:
    L, W = PARAMS["base_len_mm"], PARAMS["base_w_mm"]
    with BuildSketch(Plane.XY) as sk:
        Rectangle(L, W)
        fillet(sk.vertices(), radius=6.0)
        for sx in (-L / 2.0 + 11.0, L / 2.0 - 11.0):
            for sy in (-W / 2.0 + 11.0, W / 2.0 - 11.0):
                with Locations(Pos(sx, sy)):
                    SlotOverall(10.0, 5.5, mode=Mode.SUBTRACT)
        pdx, pdy = PARAMS["pcb_hole_dx_mm"] / 2.0, PARAMS["pcb_hole_dy_mm"] / 2.0
        for sx in (-pdx, pdx):
            for sy in (-pdy, pdy):
                with Locations(Pos(sx, sy)):
                    Circle(1.65, mode=Mode.SUBTRACT)
        with Locations(Pos(L / 2.0 - 2.0, 0.0)):
            SlotOverall(16.0, 8.0, rotation=90, mode=Mode.SUBTRACT)
    p = out_dir / "flat_6061_b6_base_plate.dxf"
    dxf = ExportDXF()
    dxf.add_shape(sk.sketch)
    dxf.write(str(p))
    return p.name


def main() -> int:
    parser = argparse.ArgumentParser(description="Build TX-101 modular B6 battery dock CAD.")
    parser.add_argument("--out", type=Path, required=True, help="Output directory for STEP/STL/DXF/JSON")
    args = parser.parse_args()
    out_dir: Path = args.out
    out_dir.mkdir(parents=True, exist_ok=True)

    parts = {
        "b6_base_plate_6061": (build_b6_base_plate_6061(), PARAMS["rho_6061_kg_m3"] * 1e-9),
        "b6_dock_riser_5052": (build_b6_dock_riser_5052(), PARAMS["rho_5052_kg_m3"] * 1e-9),
        "b6_tool_battery_shoe_fdm": (build_b6_tool_battery_shoe_fdm(), PARAMS["rho_petg_kg_m3"] * 1e-9),
    }

    report = {"params": PARAMS, "parts": {}, "dxfs": []}
    for name, (solid, rho) in parts.items():
        valid = bool(solid.is_valid)
        vol = float(solid.volume)
        bb = solid.bounding_box()
        export_step(solid, str(out_dir / f"{name}.step"))
        export_stl(solid, str(out_dir / f"{name}.stl"))
        report["parts"][name] = {
            "is_valid_brep": valid,
            "volume_mm3": round(vol, 1),
            "est_mass_g": round(vol * rho * 1000.0, 1),
            "bbox_mm": [round(bb.size.X, 2), round(bb.size.Y, 2), round(bb.size.Z, 2)],
        }
        assert valid, f"Invalid B-Rep generated for {name}"

    t_base = PARAMS["t_6061_plate_mm"]
    h_riser = PARAMS["riser_h_mm"]
    assy = Compound(
        children=[
            parts["b6_base_plate_6061"][0],
            parts["b6_dock_riser_5052"][0].moved(Pos(0.0, 0.0, t_base)),
            parts["b6_tool_battery_shoe_fdm"][0].moved(Pos(0.0, 0.0, t_base + h_riser)),
        ]
    )
    export_step(assy, str(out_dir / "tx101_b6_dock_assembly.step"))
    report["dxfs"] = [export_base_dxf(out_dir)]
    (out_dir / "b6_metrology_report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

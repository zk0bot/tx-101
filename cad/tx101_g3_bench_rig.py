#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 RC2 — Single-Axis G3 + G15 Bench Test Fixture CAD (Pre-G6 Draft).

Zero-CNC, SendCutSend-compatible test stand for closing Gates G3 (motor/thermal/
torque), G8 (DRV8873HPWPR R_thetaJA), G10 (AMT21 rear-shaft absolute encoder),
G12 (HTD-3M-324 acoustic belt run-in), and G15 (24 V active brake-chopper
oscilloscope proof) BEFORE cutting full 6-DOF production metal.

Uses the exact same stock thicknesses as tx101_rc2_g6_proto.py and
tx101_b6_battery_dock.py so all flat plates can nest onto one laser-cut sheet:
  1. g3_bench_base_plate_6061     — 0.187" (4.75 mm) flat 6061-T6 (heatsink for
                                    HS25 3.3 ohm resistor + DRV8873/G15 PCB bay)
  2. g3_bench_cheek_6061          — 0.187" (4.75 mm) flat 6061-T6 (116.0 mm
                                    HTD-3M-324 centers, asymmetric D3 idler slot,
                                    open front face for acoustic pluck tuning)
  3. g3_amt21_encoder_bracket_5052 — 0.100" (2.54 mm) 5052-H32 single-bend
                                    L-bracket coaxial with output shaft (OPEN_G10)
  4. g3_bench_inertia_arm_5052    — 0.100" (2.54 mm) flat 5052-H32 135 mm test
                                    lever with M5 dead-weight holes & q=0 witness

Exported DXFs (Unit.MM):
  - flat_6061_g3_bench_base_plate.dxf
  - flat_6061_g3_bench_cheek.dxf
  - flat_5052_g3_inertia_arm.dxf

NOTE: Motor pilot/bolt circles (OPEN_G3) and AMT21 mounting holes (OPEN_G10) are
symbolic placeholders. Freeze exact vendor datums before ordering final metal.

Usage:
    python cad/tx101_g3_bench_rig.py --out /tmp/tx101_g3_rig_out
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
    Box,
    BuildLine,
    BuildPart,
    BuildSketch,
    Circle,
    Cylinder,
    Compound,
    ExportDXF,
    Line,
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
    make_face,
)

# Support both `python cad/tx101_g3_bench_rig.py` and module imports
_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

from tx101_rc2_g6_proto import PARAMS as G6_PARAMS  # noqa: E402

RIG_PARAMS = {
    "status": "PRE_G3_BENCH_FIXTURE_DRAFT",
    # Stock thicknesses (shared with G6 & B6!)
    "t_6061_plate_mm": G6_PARAMS["t_6061_plate_mm"],   # 4.75 mm (0.187")
    "t_5052_sheet_mm": G6_PARAMS["t_5052_sheet_mm"],   # 2.54 mm (0.100")
    "bend_r_inner_mm": G6_PARAMS["bend_r_inner_mm"],   # 2.54 mm (1.0t)
    # Base plate footprint (doubles as HS25 heatsink + G15/DRV8873 PCB deck)
    "base_len_mm": 220.0,
    "base_w_mm": 120.0,
    "base_corner_r_mm": 6.0,
    # Upright cheek plate positioning (back side = -Y, open pluck face = +Y)
    "cheek_len_mm": 196.0,
    "cheek_h_mm": 104.0,
    "cheek_y_center_mm": -30.0,
    "tab_w_mm": 18.0,
    "tab_x_mm": 50.0,
    "tab_clear_mm": G6_PARAMS["tab_clear_mm"],
    # Belt centers (single source of truth: G6 L1_upper_mm = 116.0 mm)
    "belt_center_mm": G6_PARAMS["L1_upper_mm"],        # 116.0 mm -> axes at X = -58, +58
    "axis_local_y_mm": 8.0,                            # Z_assy = 4.75 + 52.0 + 8.0 = 64.75 mm
    # HS25 3.3 ohm 25 W dump resistor mount (on flat base plate heatsink)
    "hs25_x_mm": 66.0,
    "hs25_y_mm": 28.0,
    "hs25_spacing_mm": G6_PARAMS["hs25_mount_spacing_mm"],
    # G15 / DRV8873 evaluation PCB standoff pattern (64 x 40 mm)
    "pcb_x_mm": -30.0,
    "pcb_y_mm": 22.0,
    "pcb_dx_mm": 64.0,
    "pcb_dy_mm": 40.0,
    # AMT21 rear-shaft L-bracket (single-bend 5052-H32, OPEN_G10)
    "enc_w_mm": 48.0,
    "enc_foot_len_mm": 22.0,                           # Y in [-56.0, -34.0]
    "enc_wall_h_mm": 80.0,                             # Z in [4.75, 84.75] (axis at 64.75)
    "enc_y_back_mm": -56.0,
    "enc_foot_bolt_dx_mm": 14.0,                       # X = 58 +/- 14 = 44, 72
    "enc_foot_bolt_y_mm": -43.0,
    # Test inertia lever (135.0 mm = G6 L2_forearm_mm)
    "arm_len_mm": G6_PARAMS["L2_forearm_mm"],          # 135.0 mm center-to-tip
    "arm_w_mm": 32.0,
    "arm_hub_standoff_mm": 12.0,                       # Clearance in front of cheek for pulley
    # Densities (kg/m^3 -> g/mm^3 = 1e-6)
    "rho_6061_kg_m3": G6_PARAMS["rho_6061_kg_m3"],
    "rho_5052_kg_m3": G6_PARAMS["rho_5052_kg_m3"],
}

MM3_TO_G_6061 = RIG_PARAMS["rho_6061_kg_m3"] * 1e-6
MM3_TO_G_5052 = RIG_PARAMS["rho_5052_kg_m3"] * 1e-6


def build_g3_bench_base_plate_6061():
    """Flat 6061-T6 (0.187") base plate: desk slots, cheek mortises, HS25 & PCB mounts."""
    t = RIG_PARAMS["t_6061_plate_mm"]
    L, W = RIG_PARAMS["base_len_mm"], RIG_PARAMS["base_w_mm"]
    slot_len = RIG_PARAMS["tab_w_mm"] + 2.0 * RIG_PARAMS["tab_clear_mm"]
    slot_w = t + 2.0 * RIG_PARAMS["tab_clear_mm"]
    cheek_y = RIG_PARAMS["cheek_y_center_mm"]
    axis_x = RIG_PARAMS["belt_center_mm"] / 2.0

    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk:
            Rectangle(L, W)
            fillet(sk.vertices(), radius=RIG_PARAMS["base_corner_r_mm"])
        extrude(amount=t)
        assert len(bp.pending_faces) == 0, "pending_faces must be empty after base plate extrude"

        # 4x M5 desk C-clamp / mounting slots near corners
        for sx in (-94.0, 94.0):
            for sy in (-45.0, 45.0):
                with Locations(Pos(sx, sy, -0.5)):
                    with BuildSketch(Plane.XY):
                        SlotOverall(14.0, 5.5)
                    extrude(amount=t + 2.0, mode=Mode.SUBTRACT)

        # 2x mortise slots for upright cheek poka-yoke tabs (0.15 mm/side fit clearance)
        for tx in (-RIG_PARAMS["tab_x_mm"], RIG_PARAMS["tab_x_mm"]):
            with Locations(Pos(tx, cheek_y, -0.5)):
                Box(slot_len, slot_w, t + 2.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))

        # HS25 3.3 ohm 25 W brake-chopper dump resistor M3 mounting holes (18 mm spacing)
        hx = RIG_PARAMS["hs25_x_mm"]
        hy_c = RIG_PARAMS["hs25_y_mm"]
        hdy = RIG_PARAMS["hs25_spacing_mm"] / 2.0
        for hy in (hy_c - hdy, hy_c + hdy):
            with Locations(Pos(hx, hy, -0.5)):
                Cylinder(radius=1.6, height=t + 2.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))

        # 4x M3 PCB standoffs for DRV8873 / G15 chopper evaluation board (64 x 40 mm)
        px, py = RIG_PARAMS["pcb_x_mm"], RIG_PARAMS["pcb_y_mm"]
        pdx, pdy = RIG_PARAMS["pcb_dx_mm"] / 2.0, RIG_PARAMS["pcb_dy_mm"] / 2.0
        for dx in (-pdx, pdx):
            for dy in (-pdy, pdy):
                with Locations(Pos(px + dx, py + dy, -0.5)):
                    Cylinder(radius=1.6, height=t + 2.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))

        # 2x M3 tie-down holes for AMT21 rear-shaft L-bracket foot
        for fx in (axis_x - RIG_PARAMS["enc_foot_bolt_dx_mm"], axis_x + RIG_PARAMS["enc_foot_bolt_dx_mm"]):
            with Locations(Pos(fx, RIG_PARAMS["enc_foot_bolt_y_mm"], -0.5)):
                Cylinder(radius=1.7, height=t + 2.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))

        # Supply / RS-485 harness zip-tie strain-relief slot
        with Locations(Pos(86.0, 8.0, -0.5) * Rot(0, 0, 90)):
            with BuildSketch(Plane.XY):
                SlotOverall(16.0, 5.5)
            extrude(amount=t + 2.0, mode=Mode.SUBTRACT)

    return bp.part


def build_g3_bench_cheek_6061():
    """Flat 6061-T6 (0.187") upright cheek: 116 mm HTD-3M-324 centers + D3 idler slot."""
    t = RIG_PARAMS["t_6061_plate_mm"]
    L, H = RIG_PARAMS["cheek_len_mm"], RIG_PARAMS["cheek_h_mm"]
    ax = RIG_PARAMS["belt_center_mm"] / 2.0
    ay = RIG_PARAMS["axis_local_y_mm"]

    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk:
            Rectangle(L, H)
            fillet(sk.vertices().group_by(Axis.Y)[-1], radius=6.0)
        extrude(amount=t)
        assert len(bp.pending_faces) == 0, "pending_faces must be empty after cheek extrude"

        # Motor pilot bore + 4x placeholder mounting holes (OPEN_G3, 42 mm bolt circle)
        with Locations(Pos(-ax, ay, -0.5)):
            Cylinder(radius=14.0, height=t + 2.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
            for ang in (0, 90, 180, 270):
                rad = math.radians(ang)
                with Locations(Pos(21.0 * math.cos(rad), 21.0 * math.sin(rad), 0.0)):
                    Cylinder(radius=2.1, height=t + 2.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))

        # Output joint F688-2RS flanged bearing bore (116.0 mm centers!)
        with Locations(Pos(ax, ay, -0.5)):
            Cylinder(radius=G6_PARAMS["brg_f688_od_mm"] / 2.0, height=t + 2.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))

        # Asymmetric D3 locked jackscrew idler slot (1.72 mm take-up, open-belt routing)
        with Locations(Pos(0.0, ay + G6_PARAMS["idler_asym_offset_mm"], -0.5) * Rot(0, 0, 90)):
            with BuildSketch(Plane.XY):
                SlotOverall(G6_PARAMS["idler_slot_len_mm"], G6_PARAMS["idler_slot_w_mm"])
            extrude(amount=t + 2.0, mode=Mode.SUBTRACT)

        # q = 0 M3 hex-key witness hole aligned above output axis
        with Locations(Pos(ax, ay + 20.0, -0.5)):
            Cylinder(radius=G6_PARAMS["witness_m3_d_mm"] / 2.0, height=t + 2.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))

        # Motor lead / thermocouple routing slot below motor axis
        with Locations(Pos(-ax, -28.0, -0.5)):
            with BuildSketch(Plane.XY):
                SlotOverall(14.0, 5.5)
            extrude(amount=t + 2.0, mode=Mode.SUBTRACT)

        # Poka-yoke bottom tabs dropping cleanly into base plate mortise slots
        for tx in (-RIG_PARAMS["tab_x_mm"], RIG_PARAMS["tab_x_mm"]):
            with Locations(Pos(tx, -H / 2.0 - t / 2.0, t / 2.0)):
                Box(RIG_PARAMS["tab_w_mm"], t, t, mode=Mode.ADD)

    return bp.part


def build_g3_amt21_encoder_bracket_5052():
    """Single-bend 5052-H32 (0.100") L-bracket coaxial with output shaft (OPEN_G10)."""
    t = RIG_PARAMS["t_5052_sheet_mm"]
    r_in = RIG_PARAMS["bend_r_inner_mm"]
    r_out = r_in + t
    w = RIG_PARAMS["enc_w_mm"]
    foot = RIG_PARAMS["enc_foot_len_mm"]
    h = RIG_PARAMS["enc_wall_h_mm"]
    # Axis height above base plate (foot bottom Z = 0 -> axis Z = 64.75 - 4.75 = 60.0 mm)
    axis_z_local = (RIG_PARAMS["cheek_h_mm"] / 2.0) + RIG_PARAMS["axis_local_y_mm"]

    with BuildPart() as bp:
        # 2D L-profile in Plane.XY: X = Y_depth ([0, foot]), Y = Z_height ([0, h])
        # Vertical wall sits at X in [0, t], horizontal foot at Y in [0, t]
        with BuildSketch(Plane.XY):
            with BuildLine():
                l1 = Line((0.0, r_out), (0.0, h))
                l2 = Line((0.0, h), (t, h))
                l3 = Line((t, h), (t, t + r_in))
                l4 = Line((t + r_in, t), (foot, t))
                l5 = Line((foot, t), (foot, 0.0))
                l6 = Line((foot, 0.0), (r_out, 0.0))
                from build123d import CenterArc
                a_out = CenterArc((r_out, r_out), r_out, 180.0, 90.0)
                a_in = CenterArc((t + r_in, t + r_in), r_in, 180.0, 90.0)
                _ = (l1, l2, l3, l4, l5, l6, a_out, a_in)
            make_face()
        extrude(amount=w)
        assert len(bp.pending_faces) == 0, "pending_faces must be empty after L-bracket extrude"

        # Map (depth=X, height=Y, width=Z) -> (width=X, depth=Y, height=Z)
        # Rot(90, 0, 0) * Rot(0, 90, 0): (x, y, z) -> (z, x, y)
        bp.part = bp.part.moved(Pos(-w / 2.0, 0.0, 0.0) * Rot(90, 0, 0) * Rot(0, 90, 0))

        # AMT21 shaft bore + 4x M2.5 mounting holes (OPEN_G10 symbolic ±12 mm square)
        with Locations(Pos(0.0, t / 2.0, axis_z_local) * Rot(90, 0, 0)):
            Cylinder(radius=G6_PARAMS["brg_f688_od_mm"] / 2.0, height=t + 4.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.CENTER))
            for dx in (-12.0, 12.0):
                for dz in (-12.0, 12.0):
                    with Locations(Pos(dx, dz, 0.0)):
                        Cylinder(radius=1.35, height=t + 4.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.CENTER))

        # 2x M3 base-plate tie-down holes in horizontal foot (aligned to enc_foot_bolt_y_mm = -43 -> local y = 13)
        foot_hole_y = RIG_PARAMS["enc_foot_bolt_y_mm"] - RIG_PARAMS["enc_y_back_mm"]  # -43 - (-56) = 13.0 mm
        for dx in (-RIG_PARAMS["enc_foot_bolt_dx_mm"], RIG_PARAMS["enc_foot_bolt_dx_mm"]):
            with Locations(Pos(dx, foot_hole_y, -0.5)):
                Cylinder(radius=1.7, height=t + 2.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))

    return bp.part


def build_g3_bench_inertia_arm_5052():
    """Flat 5052-H32 (0.100") 135 mm test lever with M5 dead-weight holes & q=0 witness."""
    t = RIG_PARAMS["t_5052_sheet_mm"]
    L = RIG_PARAMS["arm_len_mm"]
    W = RIG_PARAMS["arm_w_mm"]

    with BuildPart() as bp:
        # Rounded lever spanning X in [0, L] (hub centered at X = 0)
        with BuildSketch(Plane.XY):
            with Locations((L / 2.0, 0.0)):
                SlotOverall(L + W, W)
        extrude(amount=t)
        assert len(bp.pending_faces) == 0, "pending_faces must be empty after inertia arm extrude"

        # Output hub bore (Ø16.0 mm) + 4x M3 hub bolts (Ø24 mm BC)
        with Locations(Pos(0.0, 0.0, -0.5)):
            Cylinder(radius=G6_PARAMS["brg_f688_od_mm"] / 2.0, height=t + 2.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
            for ang in (0, 90, 180, 270):
                rad = math.radians(ang)
                with Locations(Pos(12.0 * math.cos(rad), 12.0 * math.sin(rad), 0.0)):
                    Cylinder(radius=1.6, height=t + 2.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))

        # q = 0 M3 hex-key witness hole matching cheek plate datum (r = 20 mm)
        with Locations(Pos(20.0, 0.0, -0.5)):
            Cylinder(radius=G6_PARAMS["witness_m3_d_mm"] / 2.0, height=t + 2.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))

        # 3x M5 calibrated test-mass holes along lever arm (60, 100, 135 mm)
        for mx in (60.0, 100.0, L):
            with Locations(Pos(mx, 0.0, -0.5)):
                Cylinder(radius=2.6, height=t + 2.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))

    return bp.part


def build_dxfs(out_dir: Path) -> list[str]:
    """Export 3 clean 2D laser-cut DXF outlines (Unit.MM)."""
    t = RIG_PARAMS["t_6061_plate_mm"]
    L, W = RIG_PARAMS["base_len_mm"], RIG_PARAMS["base_w_mm"]
    slot_len = RIG_PARAMS["tab_w_mm"] + 2.0 * RIG_PARAMS["tab_clear_mm"]
    slot_w = t + 2.0 * RIG_PARAMS["tab_clear_mm"]
    cheek_y = RIG_PARAMS["cheek_y_center_mm"]
    ax = RIG_PARAMS["belt_center_mm"] / 2.0
    ay = RIG_PARAMS["axis_local_y_mm"]
    dxfs = []

    # 1. Base plate DXF
    with BuildSketch(Plane.XY) as sk_base:
        Rectangle(L, W)
        fillet(sk_base.vertices(), radius=RIG_PARAMS["base_corner_r_mm"])
        for sx in (-94.0, 94.0):
            for sy in (-45.0, 45.0):
                with Locations(Pos(sx, sy)):
                    SlotOverall(14.0, 5.5, mode=Mode.SUBTRACT)
        for tx in (-RIG_PARAMS["tab_x_mm"], RIG_PARAMS["tab_x_mm"]):
            with Locations(Pos(tx, cheek_y)):
                Rectangle(slot_len, slot_w, mode=Mode.SUBTRACT)
        hx, hy_c, hdy = RIG_PARAMS["hs25_x_mm"], RIG_PARAMS["hs25_y_mm"], RIG_PARAMS["hs25_spacing_mm"] / 2.0
        for hy in (hy_c - hdy, hy_c + hdy):
            with Locations(Pos(hx, hy)):
                Circle(1.6, mode=Mode.SUBTRACT)
        px, py = RIG_PARAMS["pcb_x_mm"], RIG_PARAMS["pcb_y_mm"]
        pdx, pdy = RIG_PARAMS["pcb_dx_mm"] / 2.0, RIG_PARAMS["pcb_dy_mm"] / 2.0
        for dx in (-pdx, pdx):
            for dy in (-pdy, pdy):
                with Locations(Pos(px + dx, py + dy)):
                    Circle(1.6, mode=Mode.SUBTRACT)
        for fx in (ax - RIG_PARAMS["enc_foot_bolt_dx_mm"], ax + RIG_PARAMS["enc_foot_bolt_dx_mm"]):
            with Locations(Pos(fx, RIG_PARAMS["enc_foot_bolt_y_mm"])):
                Circle(1.7, mode=Mode.SUBTRACT)
        with Locations(Pos(86.0, 8.0) * Rot(0, 0, 90)):
            SlotOverall(16.0, 5.5, mode=Mode.SUBTRACT)
    p = out_dir / "flat_6061_g3_bench_base_plate.dxf"
    d = ExportDXF()
    d.add_shape(sk_base.sketch)
    d.write(str(p))
    dxfs.append(p.name)

    # 2. Cheek plate DXF
    cL, cH = RIG_PARAMS["cheek_len_mm"], RIG_PARAMS["cheek_h_mm"]
    with BuildSketch(Plane.XY) as sk_cheek:
        Rectangle(cL, cH)
        fillet(sk_cheek.vertices().group_by(Axis.Y)[-1], radius=6.0)
        for tx in (-RIG_PARAMS["tab_x_mm"], RIG_PARAMS["tab_x_mm"]):
            with Locations(Pos(tx, -cH / 2.0 - t / 2.0)):
                Rectangle(RIG_PARAMS["tab_w_mm"], t)
        with Locations(Pos(-ax, ay)):
            Circle(14.0, mode=Mode.SUBTRACT)
            for ang in (0, 90, 180, 270):
                rad = math.radians(ang)
                with Locations(Pos(21.0 * math.cos(rad), 21.0 * math.sin(rad))):
                    Circle(2.1, mode=Mode.SUBTRACT)
        with Locations(Pos(ax, ay)):
            Circle(G6_PARAMS["brg_f688_od_mm"] / 2.0, mode=Mode.SUBTRACT)
        with Locations(Pos(0.0, ay + G6_PARAMS["idler_asym_offset_mm"]) * Rot(0, 0, 90)):
            SlotOverall(G6_PARAMS["idler_slot_len_mm"], G6_PARAMS["idler_slot_w_mm"], mode=Mode.SUBTRACT)
        with Locations(Pos(ax, ay + 20.0)):
            Circle(G6_PARAMS["witness_m3_d_mm"] / 2.0, mode=Mode.SUBTRACT)
        with Locations(Pos(-ax, -28.0)):
            SlotOverall(14.0, 5.5, mode=Mode.SUBTRACT)
    p = out_dir / "flat_6061_g3_bench_cheek.dxf"
    d = ExportDXF()
    d.add_shape(sk_cheek.sketch)
    d.write(str(p))
    dxfs.append(p.name)

    # 3. Inertia arm DXF
    aL, aW = RIG_PARAMS["arm_len_mm"], RIG_PARAMS["arm_w_mm"]
    with BuildSketch(Plane.XY) as sk_arm:
        with Locations((aL / 2.0, 0.0)):
            SlotOverall(aL + aW, aW)
        Circle(G6_PARAMS["brg_f688_od_mm"] / 2.0, mode=Mode.SUBTRACT)
        for ang in (0, 90, 180, 270):
            rad = math.radians(ang)
            with Locations(Pos(12.0 * math.cos(rad), 12.0 * math.sin(rad))):
                Circle(1.6, mode=Mode.SUBTRACT)
        with Locations(Pos(20.0, 0.0)):
            Circle(G6_PARAMS["witness_m3_d_mm"] / 2.0, mode=Mode.SUBTRACT)
        for mx in (60.0, 100.0, aL):
            with Locations(Pos(mx, 0.0)):
                Circle(2.6, mode=Mode.SUBTRACT)
    p = out_dir / "flat_5052_g3_inertia_arm.dxf"
    d = ExportDXF()
    d.add_shape(sk_arm.sketch)
    d.write(str(p))
    dxfs.append(p.name)

    return dxfs


def main() -> int:
    parser = argparse.ArgumentParser(description="Build TX-101 single-axis G3+G15 bench test fixture CAD.")
    parser.add_argument("--out", type=Path, required=True, help="Output directory for STEP/STL/DXF/JSON")
    args = parser.parse_args()
    out_dir: Path = args.out
    out_dir.mkdir(parents=True, exist_ok=True)

    parts = {
        "g3_bench_base_plate_6061": (build_g3_bench_base_plate_6061(), MM3_TO_G_6061),
        "g3_bench_cheek_6061": (build_g3_bench_cheek_6061(), MM3_TO_G_6061),
        "g3_amt21_encoder_bracket_5052": (build_g3_amt21_encoder_bracket_5052(), MM3_TO_G_5052),
        "g3_bench_inertia_arm_5052": (build_g3_bench_inertia_arm_5052(), MM3_TO_G_5052),
    }

    report: dict = {"params": RIG_PARAMS, "parts": {}, "dxfs": []}
    for name, (solid, g_per_mm3) in parts.items():
        valid = bool(solid.is_valid)
        assert valid, f"Invalid B-Rep generated for {name}"
        vol = float(solid.volume)
        mass_g = vol * g_per_mm3
        bb = solid.bounding_box()
        export_step(solid, str(out_dir / f"{name}.step"))
        export_stl(solid, str(out_dir / f"{name}.stl"))
        report["parts"][name] = {
            "is_valid_brep": valid,
            "volume_mm3": round(vol, 1),
            "est_mass_g": round(mass_g, 1),
            "bbox_mm": [round(bb.size.X, 2), round(bb.size.Y, 2), round(bb.size.Z, 2)],
        }

    # Assemble bench rig (q = 0, inertia arm vertical +Z aligning M3 witness holes!)
    t_pl = RIG_PARAMS["t_6061_plate_mm"]
    cheek_y = RIG_PARAMS["cheek_y_center_mm"]
    cheek_h = RIG_PARAMS["cheek_h_mm"]
    ax = RIG_PARAMS["belt_center_mm"] / 2.0
    axis_z = t_pl + cheek_h / 2.0 + RIG_PARAMS["axis_local_y_mm"]
    arm_y = cheek_y + t_pl / 2.0 + RIG_PARAMS["arm_hub_standoff_mm"]

    placed = [
        parts["g3_bench_base_plate_6061"][0],
        parts["g3_bench_cheek_6061"][0].moved(
            Pos(0.0, cheek_y + t_pl / 2.0, cheek_h / 2.0 + t_pl) * Rot(90, 0, 0)
        ),
        parts["g3_amt21_encoder_bracket_5052"][0].moved(
            Pos(ax, RIG_PARAMS["enc_y_back_mm"], t_pl)
        ),
        parts["g3_bench_inertia_arm_5052"][0].moved(
            Pos(ax, arm_y, axis_z) * Rot(90, 0, 0) * Rot(0, 0, 90)
        ),
    ]
    assy = Compound(children=placed)
    assy_path = out_dir / "tx101_g3_bench_rig_assembly.step"
    export_step(assy, str(assy_path))
    report["dxfs"] = build_dxfs(out_dir)
    report["assembly"] = {
        "step_file": assy_path.name,
        "solid_count": len(placed),
        "total_volume_mm3": round(float(assy.volume), 1),
    }

    (out_dir / "g3_bench_rig_report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

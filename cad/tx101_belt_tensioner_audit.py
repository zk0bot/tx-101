# SPDX-License-Identifier: Apache-2.0
"""G6 / D2 Zero-CNC Locked-Jackscrew HTD-3M-324 Belt Tensioner & Tooth-Mesh Audit.

Parametric Build123d prototype (Apache-2.0) sharing canonical TX-101 sheet-metal
stock thicknesses:
  - 0.187" (4.75 mm) 6061-T6 flat base plate (laser-cut, zero CNC)
  - 0.100" (2.54 mm) 5052-H32 press-brake bent L-brackets (r_in = 2.54 mm = 1.0t)

Strict D2/F2 rule: RIGID LOCKED JACKSCREW ONLY (zero passive spring idlers).
Verifies exact HTD-3M-324 loop geometry (`DESIGN.md` §2: 36T/24T @ 116.0 mm
centers = 322.283 mm loop, +1.717 mm nominal slack, >= 11.6 teeth in mesh vs.
6-tooth HTD minimum across 0-3.0 mm post-run-in belt stretch).

Outputs (generated into `--out`, never committed to git):
  - tensioner_base_plate_6061.step / flat_6061_tensioner_base_plate.dxf
  - tensioner_slider_5052.step
  - tensioner_end_stop_5052.step
  - tx101_belt_tensioner_assembly.step
  - tensioner_audit.json

Usage:
    python cad/tx101_belt_tensioner_audit.py --out /tmp/tx101_tensioner_out
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

from build123d import (
    Align,
    Axis,
    Box,
    BuildLine,
    BuildPart,
    BuildSketch,
    Circle,
    Locations,
    Mode,
    Plane,
    RectangleRounded,
    SlotOverall,
    Unit,
    Compound,
    ExportDXF,
    Line,
    TangentArc,
    export_step,
    extrude,
    fillet,
    make_face,
)

# Canonical shared SendCutSend stock thicknesses (mm)
T_6061 = 4.75   # 0.187" flat 6061-T6 (NEVER bent)
T_5052 = 2.54   # 0.100" 5052-H32 (r_in = 1.0t = 2.54 mm)
R_BEND = T_5052

# HTD-3M-324 drivetrain geometry (DESIGN.md §2)
BELT_PITCH_MM = 3.0
BELT_NOMINAL_MM = 324.0
CENTER_NOMINAL_MM = 116.0
Z_LARGE = 36
Z_SMALL = 24
MIN_HTD_TEETH_MESH = 6.0


def belt_length_mm(center_mm: float, z1: int = Z_LARGE, z2: int = Z_SMALL, pitch_mm: float = BELT_PITCH_MM) -> float:
    d_lg = max(z1, z2) * pitch_mm / math.pi
    d_sm = min(z1, z2) * pitch_mm / math.pi
    return 2.0 * center_mm + 0.5 * math.pi * (d_lg + d_sm) + ((d_lg - d_sm) ** 2) / (4.0 * center_mm)


def solve_center_for_length_mm(target_len_mm: float, z1: int = Z_LARGE, z2: int = Z_SMALL) -> float:
    lo, hi = 80.0, 150.0
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        if belt_length_mm(mid, z1, z2) < target_len_mm:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def teeth_in_mesh_small(center_mm: float, z1: int = Z_LARGE, z2: int = Z_SMALL, pitch_mm: float = BELT_PITCH_MM) -> tuple[float, float]:
    d_lg = max(z1, z2) * pitch_mm / math.pi
    d_sm = min(z1, z2) * pitch_mm / math.pi
    wrap_rad = math.pi - 2.0 * math.asin((d_lg - d_sm) / (2.0 * center_mm))
    return min(z1, z2) * wrap_rad / (2.0 * math.pi), math.degrees(wrap_rad)


def run_belt_mesh_audit() -> dict:
    len_at_116 = belt_length_mm(CENTER_NOMINAL_MM)
    cases = []
    for label, stretch_mm in (
        ("tight_loop_at_116mm", len_at_116 - BELT_NOMINAL_MM),
        ("nominal_htd_3m_324", 0.0),
        ("run_in_plus_1p5mm", 1.5),
        ("end_of_life_plus_3p0mm", 3.0),
    ):
        total_len = BELT_NOMINAL_MM + stretch_mm
        c_mm = solve_center_for_length_mm(total_len)
        t_mesh, wrap_deg = teeth_in_mesh_small(c_mm)
        cases.append(
            {
                "case": label,
                "belt_length_mm": round(total_len, 3),
                "center_distance_mm": round(c_mm, 3),
                "center_takeup_from_116_mm": round(c_mm - CENTER_NOMINAL_MM, 3),
                "small_pulley_teeth_in_mesh": round(t_mesh, 2),
                "small_pulley_wrap_deg": round(wrap_deg, 1),
                "passes_6t_min": t_mesh >= MIN_HTD_TEETH_MESH,
            }
        )
    return {
        "belt_spec": "HTD-3M-324 (108T, p=3.0 mm)",
        "pulley_pair": f"{Z_LARGE}T / {Z_SMALL}T (ratio {Z_LARGE / Z_SMALL:.2f}:1)",
        "loop_at_116mm": round(len_at_116, 3),
        "nominal_slack_mm": round(BELT_NOMINAL_MM - len_at_116, 3),
        "jackscrew_stroke_available_mm": 8.0,  # 11.4 mm slot - 3.4 mm M3 bolt
        "cases": cases,
    }


def _make_l_bracket_5052(
    *,
    x_start: float,
    x_corner: float,
    width_y: float,
    flange_h: float,
    flange_dir_x: int,
    t: float = T_5052,
    r_in: float = R_BEND,
):
    """Build a press-brake bent 5052-H32 L-bracket resting flush on Z=0.0.

    `flange_dir_x = +1` rises at the +X end (facing -X); `-1` rises at the -X end.
    Uses clean constant-thickness outer/inner arcs (`r_out = r_in + t`).
    """
    r_out = r_in + t
    with BuildPart() as bp:
        with BuildSketch(Plane.XZ) as sk:
            if flange_dir_x > 0:
                p_bl = (x_start, 0.0)
                p_bot_t = (x_corner - r_out, 0.0)
                p_arc_o = (x_corner, r_out)
                p_top_o = (x_corner, flange_h)
                p_top_i = (x_corner - t, flange_h)
                p_arc_i = (x_corner - t, r_out)
                p_in_b = (x_corner - r_out, t)
                p_tl = (x_start, t)
                with BuildLine():
                    Line(p_bl, p_bot_t)
                    TangentArc(p_bot_t, p_arc_o, tangent=(1, 0))
                    Line(p_arc_o, p_top_o)
                    Line(p_top_o, p_top_i)
                    Line(p_top_i, p_arc_i)
                    TangentArc(p_arc_i, p_in_b, tangent=(0, -1))
                    Line(p_in_b, p_tl)
                    Line(p_tl, p_bl)
                make_face()
            else:
                p_br = (x_start, 0.0)
                p_bot_t = (x_corner + r_out, 0.0)
                p_arc_o = (x_corner, r_out)
                p_top_o = (x_corner, flange_h)
                p_top_i = (x_corner + t, flange_h)
                p_arc_i = (x_corner + t, r_out)
                p_in_b = (x_corner + r_out, t)
                p_tr = (x_start, t)
                with BuildLine():
                    Line(p_br, p_bot_t)
                    TangentArc(p_bot_t, p_arc_o, tangent=(-1, 0))
                    Line(p_arc_o, p_top_o)
                    Line(p_top_o, p_top_i)
                    Line(p_top_i, p_arc_i)
                    TangentArc(p_arc_i, p_in_b, tangent=(0, -1))
                    Line(p_in_b, p_tr)
                    Line(p_tr, p_br)
                make_face()
        extrude(amount=width_y / 2.0, both=True)
    return bp.part


def build_base_plate_6061():
    """0.187" 6061-T6 flat base plate (76 x 38 mm, Z in [-4.75, 0.0])."""
    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk:
            RectangleRounded(76.0, 38.0, radius=4.0)
            # Center clearance slot for M8 F688-2RS idler bolt + DIN 985 locknut (8.0 mm stroke)
            with Locations((-10.0, 0.0)):
                SlotOverall(16.6, 8.6, mode=Mode.SUBTRACT)
            # 2x M3 locked-travel slots (8.0 mm stroke = 0..16.0 mm belt length take-up!)
            with Locations((-4.0, 12.0), (-4.0, -12.0)):
                SlotOverall(11.4, 3.4, mode=Mode.SUBTRACT)
            # 2x M4 frame anchor holes on -X end
            with Locations((-30.0, 12.0), (-30.0, -12.0)):
                Circle(2.25, mode=Mode.SUBTRACT)
            # 2x M4 anchor holes for fixed end-stop bracket on +X end
            with Locations((25.0, 12.0), (25.0, -12.0)):
                Circle(2.25, mode=Mode.SUBTRACT)
        extrude(amount=-T_6061)
    part = bp.part
    part.label = "tensioner_base_plate_6061"
    return part


def build_slider_5052():
    """0.100" 5052-H32 sliding F688-2RS idler bracket (Z >= 0.0, flange at X=+16.0)."""
    part = _make_l_bracket_5052(
        x_start=-18.0,
        x_corner=16.0,
        width_y=34.0,
        flange_h=22.0,
        flange_dir_x=1,
    )
    # Use clean Sketch-based subtractive extrusions
    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk:
            with Locations((-10.0, 0.0)):
                Circle(4.1)  # Ø8.2 mm F688-2RS idler shoulder bolt bore
            with Locations((-4.0, 12.0), (-4.0, -12.0)):
                Circle(1.7)  # Ø3.4 mm M3 lock bolts (aligned with base travel slots)
        cut_z = extrude(sk.sketch, amount=T_5052 + 2.0)
    part = part - cut_z.translate((0.0, 0.0, -1.0))

    with BuildPart() as bp_m4:
        with BuildSketch(Plane.YZ.offset(16.0 + 1.0)) as sk2:
            with Locations((0.0, 13.0)):
                Circle(2.25)  # Ø4.5 mm M4 jackscrew bearing dimple / through-hole
        cut_x = extrude(sk2.sketch, amount=-(T_5052 + 2.0))
    part = part - cut_x
    part.label = "tensioner_slider_5052"
    return part


def build_end_stop_5052():
    """0.100" 5052-H32 fixed jackscrew reaction bracket (X in [19.0, 34.0], flange at X=+34.0)."""
    # Reaction flange at X=+34.0 leaves 15.46 mm chamber between X=16.0 (slider) and X=31.46 (stop inner face)
    part = _make_l_bracket_5052(
        x_start=19.0,
        x_corner=34.0,
        width_y=34.0,
        flange_h=22.0,
        flange_dir_x=1,
    )
    with BuildPart() as bp_z:
        with BuildSketch(Plane.XY) as sk:
            with Locations((25.0, 12.0), (25.0, -12.0)):
                Circle(2.25)  # Ø4.5 mm M4 anchor bolts into base plate
        cut_z = extrude(sk.sketch, amount=T_5052 + 2.0)
    part = part - cut_z.translate((0.0, 0.0, -1.0))

    with BuildPart() as bp_x:
        with BuildSketch(Plane.YZ.offset(34.0 + 1.0)) as sk2:
            with Locations((0.0, 13.0)):
                Circle(2.25)  # Ø4.5 mm M4 locked jackscrew pass-through
        cut_x = extrude(sk2.sketch, amount=-(T_5052 + 2.0))
    part = part - cut_x
    part.label = "tensioner_end_stop_5052"
    return part


def export_base_plate_dxf(out_path: Path) -> None:
    with BuildSketch(Plane.XY) as sk:
        RectangleRounded(76.0, 38.0, radius=4.0)
        with Locations((-10.0, 0.0)):
            SlotOverall(16.6, 8.6, mode=Mode.SUBTRACT)
        with Locations((-4.0, 12.0), (-4.0, -12.0)):
            SlotOverall(11.4, 3.4, mode=Mode.SUBTRACT)
        with Locations((-30.0, 12.0), (-30.0, -12.0)):
            Circle(2.25, mode=Mode.SUBTRACT)
        with Locations((25.0, 12.0), (25.0, -12.0)):
            Circle(2.25, mode=Mode.SUBTRACT)
    exporter = ExportDXF(unit=Unit.MM)
    exporter.add_shape(sk.sketch)
    exporter.write(str(out_path))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    out: Path = args.out
    out.mkdir(parents=True, exist_ok=True)

    base = build_base_plate_6061()
    slider = build_slider_5052()
    stop = build_end_stop_5052()

    # Export single parts
    export_step(base, str(out / "tensioner_base_plate_6061.step"))
    export_step(slider, str(out / "tensioner_slider_5052.step"))
    export_step(stop, str(out / "tensioner_end_stop_5052.step"))
    export_base_plate_dxf(out / "flat_6061_tensioner_base_plate.dxf")

    # Export 3-solid assembly
    asm = Compound(label="tx101_belt_tensioner_assembly", children=[base, slider, stop])
    export_step(asm, str(out / "tx101_belt_tensioner_assembly.step"))

    # Densities (g/mm^3): 6061-T6 = 2.70e-3, 5052-H32 = 2.68e-3
    parts_meta = [
        {"name": base.label, "material": "6061-T6 0.187in", "volume_mm3": round(base.volume, 1), "mass_g": round(base.volume * 2.70e-3, 2)},
        {"name": slider.label, "material": "5052-H32 0.100in", "volume_mm3": round(slider.volume, 1), "mass_g": round(slider.volume * 2.68e-3, 2)},
        {"name": stop.label, "material": "5052-H32 0.100in", "volume_mm3": round(stop.volume, 1), "mass_g": round(stop.volume * 2.68e-3, 2)},
    ]
    report = {
        "note": "PRE_G3_CAD_SCREENING — zero-CNC locked-jackscrew HTD-3M-324 tensioner (no spring idlers).",
        "mesh_audit": run_belt_mesh_audit(),
        "parts": parts_meta,
        "total_mass_g": round(sum(p["mass_g"] for p in parts_meta), 2),
        "jackscrew_chamber_mm": round(34.0 - T_5052 - 16.0, 2),
    }
    (out / "tensioner_audit.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

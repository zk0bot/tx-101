#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 Optional Bolt-On 12 mm Slim Precision Fingertips (PETG FDM).

Drops directly onto the existing 2x M3 distal holes (X = 88.0, 108.0 mm) of
`cad/tx101_g11_fto_strain_finger.py` with ZERO changes to frozen PO-2 sheet metal.

Purpose (from MuJoCo 4.2.0 3D crowded-rank chess sweep, 2026-12-27):
  - Standard G11-FTO waffle pad stack is 11.44 mm thick x 30 mm wide.
  - These slim bolt-on tips extend 30 mm distally at 12.0 mm width x 5.0 mm nominal
    blade thickness (3.8 mm PETG spine - 0.8 mm recess + 2.0 mm silicone strip;
    up to 5.8 mm worst-case with VHB tape), giving:
      * 0 deg orthogonal clearance on 7.5-in (23.8 mm) grid w/ 16 mm collars:
        7.80 mm gap - 5.00 mm blade = +2.80 mm nominal (+2.00 mm w/ 0.8 mm tape).
      * 45 deg diagonal clearance on 7.5-in grid w/ 16 mm collars:
        17.66 mm gap - 5.00 mm blade = +12.66 mm nominal (+11.86 mm w/ tape; 0.2 mm max NB shift).

Status: SIM_SCREENING_ONLY (G2-G15 OPEN). Prints flat with zero supports.

Usage:
    python cad/tx101_slim_chess_fingertips.py --out /tmp/tx101_slim_tips_out
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

from build123d import (
    Align,
    BuildPart,
    BuildSketch,
    Cylinder,
    Mode,
    Plane,
    Polygon,
    Pos,
    Rectangle,
    export_step,
    extrude,
    fillet,
)

SLIM_TIP_PARAMS = {
    "status": "PRE_G11_FTO_OPTIONAL_ACCESSORY",
    "material": "PETG (matte charcoal or warm amber)",
    "distal_hole_xs_mm": (88.0, 108.0),
    "hole_spacing_mm": 20.0,
    "m3_clearance_r_mm": 1.65,
    "base_len_mm": 30.0,          # spans X = 83..113 mm (covers both M3 holes)
    "base_w_mm": 22.0,            # matches G11-FTO beam width flush
    "base_t_mm": 3.8,             # rigid spine thickness (no sag under 5 N pinch)
    "tip_ext_mm": 30.0,           # extends past base to X = 143 mm
    "tip_w_mm": 12.0,             # 12 mm slim width for crowded-rank 45 deg grasps
    "tip_t_mm": 3.8,              # PETG spine at tip
    "pad_strip_t_mm": 2.0,        # bonded 2 mm Dragon Skin / silicone grip strip
    "pad_pocket_depth_mm": 0.8,   # shallow alignment recess (keeps 3.0 mm solid spine)
    "pad_pocket_len_mm": 22.0,
    "pad_pocket_w_mm": 9.6,
    "total_blade_t_mm": 5.0,      # 3.8 - 0.8 + 2.0 = 5.0 mm (<= 5.8 mm worst-case w/ tape!)
    "rho_petg_kg_m3": 1270.0,
}


def compute_chess_clearance(square_mm: float = 23.8, collar_mm: float = 16.0) -> dict:
    """First-principles clearance check for 12 mm slim fingertips on a chess grid."""
    blade_mm = SLIM_TIP_PARAMS["total_blade_t_mm"]
    ortho_gap = square_mm - collar_mm
    diag_gap = square_mm * (2.0 ** 0.5) - collar_mm
    return {
        "square_mm": square_mm,
        "collar_mm": collar_mm,
        "blade_t_mm": blade_mm,
        "tip_w_mm": SLIM_TIP_PARAMS["tip_w_mm"],
        "ortho_gap_mm": round(ortho_gap, 2),
        "ortho_margin_mm": round(ortho_gap - blade_mm, 2),
        "diag45_gap_mm": round(diag_gap, 2),
        "diag45_margin_mm": round(diag_gap - blade_mm, 2),
    }


def build_slim_chess_fingertip():
    """Single-piece flat-printable 12 mm tapered precision fingertip (zero overhangs)."""
    p = SLIM_TIP_PARAMS
    tb = p["base_t_mm"]
    bw = p["base_w_mm"] / 2.0
    tw = p["tip_w_mm"] / 2.0
    x0 = 0.0
    x_base = p["base_len_mm"]
    x_tip = x_base + p["tip_ext_mm"]

    # Tapered 2D outer silhouette (base 22 mm -> slim 12 mm precision tip)
    outline_pts = [
        (x0, -bw),
        (x_base, -bw),
        (x_base + 10.0, -tw),
        (x_tip, -tw),
        (x_tip, tw),
        (x_base + 10.0, tw),
        (x_base, bw),
        (x0, bw),
    ]

    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk:
            Polygon(*outline_pts, align=None)
            fillet(sk.vertices(), radius=2.0)
        extrude(amount=tb)
        assert len(bp.pending_faces) == 0

        # 2x M3 through-holes aligned to G11-FTO beam distal holes (spacing 20.0 mm)
        for hx in (5.0, 5.0 + p["hole_spacing_mm"]):
            with Locations_pos(hx, 0.0, -0.5):
                Cylinder(
                    radius=p["m3_clearance_r_mm"],
                    height=tb + 1.0,
                    mode=Mode.SUBTRACT,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                )

        # Shallow 0.8 mm grip-strip pocket on top (+Z) face near distal tip
        px = x_tip - 2.5 - p["pad_pocket_len_mm"] / 2.0
        with Locations_pos(px, 0.0, tb - p["pad_pocket_depth_mm"]):
            with BuildSketch(Plane.XY) as sk_p:
                Rectangle(p["pad_pocket_len_mm"], p["pad_pocket_w_mm"])
                fillet(sk_p.vertices(), radius=1.0)
            extrude(amount=p["pad_pocket_depth_mm"] + 0.5, mode=Mode.SUBTRACT)
        assert len(bp.pending_faces) == 0

    return bp.part


def Locations_pos(x: float, y: float, z: float):
    from build123d import Locations
    return Locations(Pos(x, y, z))


def main() -> int:
    ap = argparse.ArgumentParser(description="Export TX-101 12 mm slim chess fingertip STEP.")
    ap.add_argument("--out", default="/tmp/tx101_slim_tips_out")
    args = ap.parse_args()
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)

    part = build_slim_chess_fingertip()
    assert part.is_valid, "Fingertip solid must be B-Rep valid"
    step_path = out_dir / "slim_chess_fingertip_fdm.step"
    export_step(part, str(step_path))
    vol_mm3 = float(part.volume)
    mass_g = vol_mm3 * 1e-9 * SLIM_TIP_PARAMS["rho_petg_kg_m3"] * 1000.0
    rep = {
        "step": str(step_path),
        "is_valid": bool(part.is_valid),
        "volume_mm3": round(vol_mm3, 1),
        "mass_each_g": round(mass_g, 2),
        "chess_7p5in_clearance": compute_chess_clearance(),
    }
    (out_dir / "slim_chess_fingertip_report.json").write_text(json.dumps(rep, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(rep, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
